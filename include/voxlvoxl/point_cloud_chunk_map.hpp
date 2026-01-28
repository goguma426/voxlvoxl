// clang-format off
#pragma once

#include "bonxai_map/probabilistic_map.hpp"
#include "voxlvoxl.hpp"
// clang-format on

namespace voxlvoxl {

static constexpr int32_t unknown_prob = Bonxai::ProbabilisticMap::logods(0.5);
struct CellT {
  uint32_t raytrace_id{0};
  int32_t prob_log{unknown_prob};
  std::array<P3D, 20> points;
  int32_t num_points{0};
};

class PointCloudChunkMap : public ChunkMap<CellT> {
 public:
  template <typename Functor>
  void RayIterator(const Bonxai::CoordT& key_origin,
                   const Bonxai::CoordT& key_end, const Functor& func) {
    if (key_origin == key_end) {
      return;
    }
    if (!func(key_origin)) {
      return;
    }

    Bonxai::CoordT error = {0, 0, 0};
    Bonxai::CoordT coord = key_origin;
    Bonxai::CoordT delta = (key_end - coord);
    const Bonxai::CoordT step = {delta.x < 0 ? -1 : 1, delta.y < 0 ? -1 : 1,
                                 delta.z < 0 ? -1 : 1};

    delta = {delta.x < 0 ? -delta.x : delta.x, delta.y < 0 ? -delta.y : delta.y,
             delta.z < 0 ? -delta.z : delta.z};

    const int max = std::max(std::max(delta.x, delta.y), delta.z);

    // maximum change of any coordinate
    for (int i = 0; i < max - 1; ++i) {
      // update errors
      error = error + delta;
      // manual loop unrolling
      if ((error.x << 1) >= max) {
        coord.x += step.x;
        error.x -= max;
      }
      if ((error.y << 1) >= max) {
        coord.y += step.y;
        error.y -= max;
      }
      if ((error.z << 1) >= max) {
        coord.z += step.z;
        error.z -= max;
      }
      if (!func(coord)) {
        return;
      }
    }
  }

  inline void ComputeRay(const Bonxai::CoordT& key_origin,
                         const Bonxai::CoordT& key_end,
                         std::vector<Bonxai::CoordT>& ray) {
    ray.clear();
    RayIterator(key_origin, key_end, [&ray](const Bonxai::CoordT& coord) {
      ray.push_back(coord);
      return true;
    });
  };

  [[nodiscard]] static constexpr int32_t logods(float prob) {
    return int32_t(1e6 * std::log(prob / (1.0 - prob)));
  }

  [[nodiscard]] static constexpr float prob(int32_t logods_fixed) {
    float logods = float(logods_fixed) * 1e-6;
    return (1.0 - 1.0 / (1.0 + std::exp(logods)));
  }

 public:
  struct Config {
    CommonConfig chunk_map_config;

    bool do_raytracing = false;
    int32_t occupancy_min_threshold = logods(0.12);
    int32_t occupancy_max_threshold = logods(0.97);
    int32_t occupancy_threshold = logods(0.5);
    int32_t prob_hit = logods(0.7);
    int32_t prob_miss = logods(0.4);
  };

  PointCloudChunkMap() = delete;
  PointCloudChunkMap(const PointCloudChunkMap&) = delete;
  PointCloudChunkMap& operator=(const PointCloudChunkMap&) = delete;

  explicit PointCloudChunkMap(const Config& config)
      : ChunkMap(config.chunk_map_config), cfg_(config) {}
  ~PointCloudChunkMap() {}

  bool initialize(const V3D& here) {
    // unique lock for write operation
    std::unique_lock<std::shared_mutex> lock(chunk_mtx_);

    loadWindowAt(getCorrespondingChunkIdx(V3DToVoxelCoord(here)));

    for (const auto& [idx, chunk] : chunk_map_) {
      while (!chunk->ready) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }

    return true;
  }

  const std::vector<Bonxai::CoordT> forEachActiveChunk(
      std::function<void(const Bonxai::CoordT&, ChunkPtr)> visitor) {
    std::shared_lock<std::shared_mutex> lock(chunk_mtx_);
    std::vector<Bonxai::CoordT> coords;
    for (const auto& [idx, chunk] : chunk_map_) {
      if (chunk->state == Chunk::State::UNINITIALIZED or !chunk->ready) {
        continue;
      }
      coords.push_back(idx);
      visitor(idx, chunk);
    }

    return coords;
  }

  std::vector<std::vector<V3D>> radiusSearch(const std::vector<V3D>& points,
                                             const double radius) {
    // shared lock for read operation
    std::shared_lock<std::shared_mutex> lock(chunk_mtx_);

    std::vector<std::vector<V3D>> results(points.size());

    // Sort points into chunk bins to ensure thread safety
    std::unordered_map<Bonxai::CoordT, std::vector<std::pair<size_t, V3D>>,
                       CoordTHash>
        bins;
    for (size_t i = 0; i < points.size(); ++i) {
      const auto& p = points[i];
      if (!p.allFinite()) {
        continue;
      }
      const Bonxai::CoordT voxel_coord = V3DToVoxelCoord(p);
      const Bonxai::CoordT chunk_idx = getCorrespondingChunkIdx(voxel_coord);
      bins[chunk_idx].emplace_back(i, p);
    }

    std::vector<std::pair<Bonxai::CoordT, std::vector<std::pair<size_t, V3D>>>>
        bin_vec;
    bin_vec.reserve(bins.size());
    for (auto& kv : bins) {
      bin_vec.emplace_back(kv.first, std::move(kv.second));
    }

    const int32_t search_range = (radius * inv_resolution_) + 1;

#pragma omp parallel for schedule(dynamic)
    for (size_t i = 0; i < bin_vec.size(); ++i) {
      const auto& chunk_idx = bin_vec[i].first;
      const auto& points_in_chunk = bin_vec[i].second;

      if (chunk_map_.find(chunk_idx) == chunk_map_.end()) {
        continue;
      }

      const auto& chunk = chunk_map_.at(chunk_idx);
      const auto wait_start = std::chrono::steady_clock::now();
      bool timeout = false;
      while (!chunk->ready) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if (std::chrono::steady_clock::now() - wait_start >
            std::chrono::milliseconds(10)) {
          spdlog::error("ERROR: chunk load timeout");
          timeout = true;
          break;
        }
      }
      if (timeout) {
        continue;
      }

      for (const auto& [idx, point] : points_in_chunk) {
        const Bonxai::CoordT query_voxel_coord = V3DToVoxelCoord(point);
        auto& point_results = results[idx];

        for (int32_t x = -search_range; x <= search_range; ++x) {
          for (int32_t y = -search_range; y <= search_range; ++y) {
            for (int32_t z = -search_range; z <= search_range; ++z) {
              // WARN: accessor->value is NOT thread-safe
              const auto* val = chunk->accessor->value(query_voxel_coord +
                                                       Bonxai::CoordT{x, y, z});
              if (val) {
                for (int32_t k = 0; k < val->num_points; ++k) {
                  V3D p{val->points[k][0], val->points[k][1],
                        val->points[k][2]};
                  if ((p - point).norm() < radius) {
                    point_results.push_back(p);
                  }
                }
              }
            }
          }
        }
      }
    }

    return results;
  }

  std::vector<V3D> radiusSearch(const V3D& point, const double radius) {
    // shared lock for read operation
    std::shared_lock<std::shared_mutex> lock(chunk_mtx_);

    const Bonxai::CoordT query_voxel_coord = V3DToVoxelCoord(point);
    const Bonxai::CoordT query_chunk_idx =
        getCorrespondingChunkIdx(query_voxel_coord);
    if (chunk_map_.find(query_chunk_idx) == chunk_map_.end()) {
      return {};
    }

    const auto& query_chunk = chunk_map_.at(query_chunk_idx);
    const auto wait_start = std::chrono::steady_clock::now();
    while (!query_chunk->ready) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      if (std::chrono::steady_clock::now() - wait_start >
          std::chrono::milliseconds(10)) {
        spdlog::error("ERROR: chunk load timeout");
        return {};
      }
    }

    const int32_t search_range = (radius * inv_resolution_) + 1;
    std::vector<V3D> results;
    for (int32_t x = -search_range; x <= search_range; ++x) {
      for (int32_t y = -search_range; y <= search_range; ++y) {
        for (int32_t z = -search_range; z <= search_range; ++z) {
          // TODO: add chunk edge check?
          // WARN: accessor->value is NOT thread-safe
          const auto* val = query_chunk->accessor->value(
              query_voxel_coord + Bonxai::CoordT{x, y, z});
          if (val) {
            // something is here!!
            for (int32_t i = 0; i < val->num_points; ++i) {
              V3D p{val->points[i][0], val->points[i][1], val->points[i][2]};
              if ((p - point).norm() < radius) {
                results.push_back(p);
              }
            }
          }
        }
      }
    }

    return results;
  }

  bool update(const std::vector<V3D>& points, const V3D& origin) {
    // unique lock for write operation
    std::unique_lock<std::shared_mutex> lock(chunk_mtx_);

    if (const auto new_source_chunk_idx =
            getCorrespondingChunkIdx(V3DToVoxelCoord(origin));
        new_source_chunk_idx != current_source_chunk_idx_) {
      moveWindow(new_source_chunk_idx);
      current_source_chunk_idx_ = new_source_chunk_idx;
      spdlog::info("Source chunk updated: {} {} {}", new_source_chunk_idx.x,
                   new_source_chunk_idx.y, new_source_chunk_idx.z);
    }

    size_t insert_count = 0;
    size_t out_of_range_count = 0;
    size_t rejected_count = 0;

    // WIP: parallelize somehow
    for (const auto& p : points) {
      // safety check
      if (!std::isfinite(p.x()) or !std::isfinite(p.y()) or
          !std::isfinite(p.z())) {
        continue;
      }
      const Bonxai::CoordT voxel_coord = V3DToVoxelCoord(p);
      if (cfg_.do_raytracing) {
        raytrace_hits_.push_back(voxel_coord);
      }
      const Bonxai::CoordT point_chunk_idx =
          getCorrespondingChunkIdx(voxel_coord);
      if (!isNeighborChunk(current_source_chunk_idx_, point_chunk_idx)) {
        // point not inside window
        ++out_of_range_count;
        continue;
      }
      auto& point_chunk = chunk_map_.at(point_chunk_idx);
      const auto wait_start = std::chrono::steady_clock::now();
      while (!point_chunk->ready) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if (std::chrono::steady_clock::now() - wait_start >
            std::chrono::milliseconds(10)) {
          spdlog::error("ERROR: chunk load timeout");
          return false;
        }
      }
      auto* val = point_chunk->accessor->value(voxel_coord);
      if (val) {
        if (val->num_points < common_cfg_.max_points_per_voxel) {
          val->points[val->num_points] = {p.x(), p.y(), p.z()};
          val->num_points += 1;
          point_chunk->state = Chunk::State::MODIFIED;
          ++insert_count;
        } else {
          ++rejected_count;
        }
      } else {
        CellT cell;
        cell.points[0] = {p.x(), p.y(), p.z()};
        cell.num_points = 1;
        point_chunk->accessor->setValue(voxel_coord, cell);
        point_chunk->state = Chunk::State::MODIFIED;
        ++insert_count;
      }
    }

    // not intended for real-time performance
    if (cfg_.do_raytracing) {
      auto clear = [this](const Bonxai::CoordT& coord) {
        const auto chunk_idx = getCorrespondingChunkIdx(coord);
        if (isNeighborChunk(current_source_chunk_idx_, chunk_idx)) {
          // only raytrace neighbor chunks
          auto& chunk = chunk_map_.at(chunk_idx);
          auto* val = chunk->accessor->value(coord);
          if (val) {
            if (val->raytrace_id != raytrace_iter_id_) {
              val->raytrace_id = raytrace_iter_id_;
              val->prob_log = std::max(val->prob_log + cfg_.prob_miss,
                                       cfg_.occupancy_min_threshold);
              chunk->state = Chunk::State::MODIFIED;
            }
          } else {
            // TODO: add cell and mark it?
            // will increase memory usage
          }
        }

        return true;
      };

      const auto from = V3DToVoxelCoord(origin);
      for (const auto& to : raytrace_hits_) {
        const auto chunk_idx = getCorrespondingChunkIdx(to);
        // increase cell occupancy probability
        if (isNeighborChunk(current_source_chunk_idx_, chunk_idx)) {
          // only raytrace neighbor chunks
          auto& chunk = chunk_map_.at(chunk_idx);
          auto* val = chunk->accessor->value(to);
          if (val) {
            if (val->raytrace_id != raytrace_iter_id_) {
              val->raytrace_id = raytrace_iter_id_;
              val->prob_log = std::min(val->prob_log + cfg_.prob_hit,
                                       cfg_.occupancy_max_threshold);
              chunk->state = Chunk::State::MODIFIED;
            }
          } else {
            // should not happen...
            spdlog::error("Cell missing during raytracing");
          }
        }
        // decrease cell occupancy probability
        RayIterator(from, to, clear);
      }
      raytrace_hits_.clear();
      ++raytrace_iter_id_;
    }

    // spdlog::info("Inserted {} points", insert_count);
    // spdlog::info("Rejected {} points", rejected_count);
    // spdlog::info("Out of range {} points", out_of_range_count);

    return true;
  }

 private:
  std::vector<Bonxai::CoordT> miss_coords_;
  std::vector<Bonxai::CoordT> raytrace_hits_;

  uint32_t raytrace_iter_id_ = 1;

  Config cfg_;
};

}  // namespace voxlvoxl