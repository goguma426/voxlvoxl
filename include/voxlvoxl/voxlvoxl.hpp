// clang-format off
#pragma once

#include <spdlog/spdlog.h>
#include <Eigen/Core>

#include <array>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include "bonxai/bonxai.hpp"
#include "bonxai/serialization.hpp"
// clang-format on

namespace voxlvoxl {

using P3D = std::array<double, 3>;
using V3D = Eigen::Vector3d;

// https://niessnerlab.org/papers/2013/4hashing/niessner2013hashing.pdf
struct CoordTHash {
  std::size_t operator()(const Bonxai::CoordT& coord) const noexcept {
    return ((1 << 20) - 1) &
           (coord.x * 73856093 ^ coord.y * 19349663 ^ coord.z * 83492791);
  }
};

struct Vector3iHash {
  std::size_t operator()(const Eigen::Vector3i& vec) const noexcept {
    return ((1 << 20) - 1) &
           (vec.x() * 73856093 ^ vec.y() * 19349663 ^ vec.z() * 83492791);
  }
};

template <typename CellT>
class ChunkMap {
 public:
  struct CommonConfig {
    double resolution = 0.2;

    uint16_t max_points_per_voxel = 10;

    uint16_t sliding_window_size = 3;  // must be odd number
    uint16_t chunk_size = 128;         // must be a power of two
    uint16_t chunk_life = 3;

    bool perform_io = false;
    bool update_files = false;
    std::string chunk_directory = "";
  };

  ChunkMap() = delete;
  ChunkMap(const ChunkMap&) = delete;
  ChunkMap& operator=(const ChunkMap&) = delete;

  explicit ChunkMap(const CommonConfig& config)
      : common_cfg_(config), quit_(false) {
    try {
      std::filesystem::create_directories(config.chunk_directory);
    } catch (const std::filesystem::filesystem_error& e) {
      spdlog::error("Could not create directory: {}", e.what());
      throw e;
    }

    const int chunk_size = config.chunk_size;
    if (!((chunk_size > 0) && ((chunk_size & (chunk_size - 1)) == 0))) {
      throw std::runtime_error("chunk_size must be a power of two");
    }

    inv_resolution_ = 1.0 / config.resolution;
    chunk_bits_ = static_cast<int32_t>(std::log2(chunk_size));

    window_threshold_ = config.sliding_window_size / 2;

    summon_worker_ = std::thread(&ChunkMap<CellT>::summonLoop, this);
    dismiss_worker_ = std::thread(&ChunkMap<CellT>::dismissLoop, this);
  }

  ~ChunkMap() {
    for (const auto& [idx, chunk] : chunk_map_) {
      dismissRequest(chunk);
    }

    while (true) {
      if (dismiss_dq_.empty()) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    quit_ = true;
    summon_flag_.notify_all();
    dismiss_flag_.notify_all();
    while (!summon_worker_.joinable() or !dismiss_worker_.joinable()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    summon_worker_.join();
    dismiss_worker_.join();
  }

  virtual bool initialize(const V3D& here) = 0;

  /*
  void loadAllChunksFromFilesystem() {
    for (const auto& entry :
         std::filesystem::directory_iterator(common_cfg_.chunk_directory)) {
      if (!entry.is_regular_file()) {
        continue;
      }
      const std::string filename = entry.path().filename().string();
      const size_t first = filename.find('_');
      const size_t second = filename.find('_', first + 1);
      const size_t dot = filename.find('.', second + 1);
      if (first == std::string::npos or second == std::string::npos or
          dot == std::string::npos) {
        continue;
      }
      const Bonxai::CoordT idx = filenameToChunkIdx(filename);
      if (chunk_map_.find(idx) == chunk_map_.end()) {
        auto chunk = std::make_shared<Chunk>();
        chunk->idx = idx;
        chunk->filename = filename;
        chunk_map_.emplace(idx, chunk);
        summonRequest(chunk);
      }
    }
  }
  */

  virtual std::vector<V3D> radiusSearch(const V3D& point,
                                        const double radius) = 0;

  using Map = Bonxai::VoxelGrid<CellT>;
  using MapPtr = std::unique_ptr<Map>;
  struct Chunk {
    // A chunk spans over (chunk_size * chunk_size * chunk_size) voxels,
    // starting from voxel (idx * chunk_size).
    // UNINITIALIZED: map and accessor is null.
    // UNTOUCHED: map is unmodified since initial load/creation.
    // MODIFIED: map is updated from initial loaded/created state.
    enum class State { UNINITIALIZED, UNTOUCHED, MODIFIED };
    std::atomic<State> state{State::UNINITIALIZED};
    // chunk index
    Bonxai::CoordT idx{0, 0, 0};
    // file name to be used for serialization and deserialization.
    std::string filename{""};
    // Bonxai VDB structure
    MapPtr map{nullptr};
    // map data can be accessed using this accessor.
    std::unique_ptr<typename Map::Accessor> accessor{nullptr};
    // if false, this chunk is undergoing a disk I/O operation(load/save).
    // hang on till it's over!!
    std::atomic<bool> ready{false};
    // if this counter reaches zero, this chunk is dismissed
    // the count is decremented when a window slide is performed
    // and this chunk is not inside the new window
    uint16_t countdown{3};
  };
  using ChunkPtr = std::shared_ptr<Chunk>;

 protected:
  void loadWindowAt(const Bonxai::CoordT& new_source_chunk_idx) {
    const auto half = common_cfg_.sliding_window_size / 2;

    for (int32_t x = -half; x <= half; ++x) {
      for (int32_t y = -half; y <= half; ++y) {
        for (int32_t z = -half; z <= half; ++z) {
          Bonxai::CoordT chunk_idx =
              new_source_chunk_idx + Bonxai::CoordT{x, y, z};
          if (chunk_map_.find(chunk_idx) == chunk_map_.end()) {
            // load chunk if not loaded yet
            auto rst = chunk_map_.emplace(chunk_idx, std::make_shared<Chunk>());
            rst.first->second->idx = chunk_idx;
            rst.first->second->filename = chunkIdxToFilename(chunk_idx);
            summonRequest(chunk_map_.at(chunk_idx));
          } else {
            // reset chunk countdown
            chunk_map_.at(chunk_idx)->countdown = common_cfg_.chunk_life;
          }
        }
      }
    }
  }

  void moveWindow(const Bonxai::CoordT& new_source_chunk_idx) {
    // summon new chunks
    loadWindowAt(new_source_chunk_idx);

    // dismiss old chunks
    for (const auto& [idx, chunk] : chunk_map_) {
      if (!isNeighborChunk(idx, new_source_chunk_idx)) {
        chunk->countdown -= 1;
        if (chunk->countdown == 0) {
          dismissRequest(chunk);
        }
      }
    }

    // finally, update current source chunk
    current_source_chunk_idx_ = new_source_chunk_idx;
  }

  bool isNeighborChunk(const Bonxai::CoordT& src,
                       const Bonxai::CoordT& tgt) const {
    return (std::abs(src.x - tgt.x) <= window_threshold_) and
           (std::abs(src.y - tgt.y) <= window_threshold_) and
           (std::abs(src.z - tgt.z) <= window_threshold_);
  }

  Bonxai::CoordT V3DToVoxelCoord(const V3D& p) const {
    // this allows SIMD operations such as _mm_floor_ps
    // MUCH faster than std::floor()
    Eigen::Vector3i coord =
        (p * inv_resolution_).array().floor().template cast<int32_t>();

    return {coord.x(), coord.y(), coord.z()};
  }

  Bonxai::CoordT getCorrespondingChunkIdx(const Bonxai::CoordT& coord) const {
    // bitshift operations to calculate chunk index
    // the downside is that chunk_size must be a power of two
    return {coord.x >> chunk_bits_, coord.y >> chunk_bits_,
            coord.z >> chunk_bits_};
  }

  std::string chunkIdxToFilename(const Bonxai::CoordT& idx) const {
    std::string filename = "";
    filename += std::to_string(idx.x);
    filename += "_";
    filename += std::to_string(idx.y);
    filename += "_";
    filename += std::to_string(idx.z);
    filename += ".bin";
    return filename;
  }

  /*
  Bonxai::CoordT filenameToChunkIdx(const std::string& filename) const {
    Bonxai::CoordT idx;
    const size_t first = filename.find('_');
    const size_t second = filename.find('_', first + 1);
    const size_t dot = filename.find('.', second + 1);
    idx.x = std::stoi(filename.substr(0, first));
    idx.y = std::stoi(filename.substr(first + 1, second - first - 1));
    idx.z = std::stoi(filename.substr(second + 1, dot - second - 1));
    return idx;
  }
  */

  void summonRequest(ChunkPtr chunk) {
    std::unique_lock<std::mutex> lock(summon_mtx_);
    chunk->ready = false;
    summon_dq_.push_back(chunk);
    summon_flag_.notify_one();
  }

  void dismissRequest(ChunkPtr chunk) {
    std::unique_lock<std::mutex> lock(dismiss_mtx_);
    chunk->ready = false;
    dismiss_dq_.push_back(chunk);
    dismiss_flag_.notify_one();
  }

  void summonLoop() {
    while (true) {
      std::unique_lock<std::mutex> lock(summon_mtx_);
      summon_flag_.wait(lock, [&] { return !summon_dq_.empty() or quit_; });
      if (quit_) {
        break;
      }

      spdlog::info("Summon processing {} chunks", summon_dq_.size());

      while (!summon_dq_.empty()) {
        auto& chunk = summon_dq_.front();
        if (common_cfg_.perform_io) {
          if (chunkFileExists(chunk->filename)) {
            chunk->ready = false;
            loadChunk(chunk);
          }
        }
        if (!chunk->map) {
          // no file or no I/O
          chunk->map = std::make_unique<Map>(common_cfg_.resolution);
        }
        chunk->accessor = std::make_unique<typename Map::Accessor>(
            chunk->map->createAccessor());
        chunk->state = Chunk::State::UNTOUCHED;
        chunk->countdown = common_cfg_.chunk_life;
        chunk->ready = true;
        summon_dq_.pop_front();  // GO GO GO
      }
    }
  }

  void dismissLoop() {
    while (true) {
      std::unique_lock<std::mutex> lock(dismiss_mtx_);
      dismiss_flag_.wait(lock, [&] { return !dismiss_dq_.empty() or quit_; });
      if (quit_) {
        break;
      }

      spdlog::info("Dismiss processing {} chunks", dismiss_dq_.size());

      while (!dismiss_dq_.empty()) {
        auto& chunk = dismiss_dq_.front();
        if (common_cfg_.perform_io and common_cfg_.update_files and
            chunk->state == Chunk::State::MODIFIED) {
          if (chunkFileExists(chunk->filename)) {
            removeChunkFile(chunk->filename);
          }
          saveChunk(chunk);
        }
        // chunk->map.reset();
        // chunk->accessor.reset();
        // chunk->state = Chunk::State::UNINITIALIZED;
        // chunk->ready = true;
        dismiss_dq_.pop_front();  // BYE
        chunk_map_.erase(chunk->idx);
      }
    }
  }

  bool chunkFileExists(const std::string& filename) const {
    std::filesystem::path path = common_cfg_.chunk_directory;
    path /= filename;
    return std::filesystem::exists(path);
  }

  void removeChunkFile(const std::string& filename) const {
    std::filesystem::path path = common_cfg_.chunk_directory;
    path /= filename;
    std::filesystem::remove(path);
  }

  void loadChunk(const ChunkPtr& chunk) {
    if (!chunk) {
      spdlog::error("WARN: cannot load into null chunk...");
      return;
    }

    std::unique_lock<std::mutex> lock(io_mtx_);

    std::filesystem::path path = common_cfg_.chunk_directory;
    path /= chunk->filename;
    std::ifstream istr(path, std::ios::binary);
    if (istr.is_open()) {
      char header[256];
      istr.getline(header, 256);
      auto map =
          Bonxai::Deserialize<CellT>(istr, Bonxai::GetHeaderInfo(header));
      chunk->map = std::make_unique<Map>(std::move(map));
      spdlog::info("Loaded chunk {}", chunk->filename);
      return;
    }

    spdlog::error("Could not open file: {}", chunk->filename);
  }

  void saveChunk(const ChunkPtr& chunk) {
    if (!chunk) {
      spdlog::error("WARN: cannot save null chunk...");
      return;
    }

    std::unique_lock<std::mutex> lock(io_mtx_);

    if (!chunk->map) {
      spdlog::error("WARN: chunk map is null...");
      return;
    }
    std::filesystem::path path = common_cfg_.chunk_directory;
    path /= chunk->filename;
    std::ofstream ostr(path, std::ios::binary);
    if (ostr.is_open()) {
      Bonxai::Serialize(ostr, *(chunk->map));
      spdlog::info("Saved chunk {}", chunk->filename);
      return;
    }

    spdlog::error("Could not open file: {}", chunk->filename);
  }

  std::atomic<bool> quit_;

  std::unordered_map<Bonxai::CoordT, ChunkPtr, CoordTHash> chunk_map_;
  Bonxai::CoordT current_source_chunk_idx_;

  int32_t window_threshold_;
  double inv_resolution_ = 0.0;
  int32_t chunk_bits_ = 0;

  std::deque<ChunkPtr> summon_dq_, dismiss_dq_;
  mutable std::mutex summon_mtx_, dismiss_mtx_, io_mtx_;
  mutable std::shared_mutex chunk_mtx_;
  std::condition_variable summon_flag_, dismiss_flag_;

  std::thread summon_worker_, dismiss_worker_;

  const CommonConfig common_cfg_;
};
}  // namespace voxlvoxl