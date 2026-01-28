cmake_minimum_required(VERSION 3.20)

project(voxlvoxl
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(LIBRARY_NAME voxlvoxl)

add_library(${LIBRARY_NAME} INTERFACE)

install(
    DIRECTORY external/Bonxai/bonxai_core/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/bonxai_core
)

install(
    DIRECTORY external/Bonxai/bonxai_map/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/bonxai_map
)

target_include_directories(${LIBRARY_NAME} INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/external/Bonxai/bonxai_core/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/external/Bonxai/bonxai_map/include>

    $<INSTALL_INTERFACE:include>
    $<INSTALL_INTERFACE:include/bonxai_core>
    $<INSTALL_INTERFACE:include/bonxai_map>
)

find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)

target_link_libraries(${LIBRARY_NAME}
    INTERFACE Eigen3::Eigen
    INTERFACE spdlog::spdlog
)

install(
    TARGETS ${LIBRARY_NAME}
    RUNTIME DESTINATION lib
)

# ---------- Installation ----------

include(GNUInstallDirs)

install(
    TARGETS ${LIBRARY_NAME}
    EXPORT ${LIBRARY_NAME}Targets
)

install(
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(
    EXPORT ${LIBRARY_NAME}Targets
    FILE ${LIBRARY_NAME}Targets.cmake
    NAMESPACE ${LIBRARY_NAME}::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${LIBRARY_NAME}
)

include(CMakePackageConfigHelpers)

write_basic_package_version_file(
    ${LIBRARY_NAME}ConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/${LIBRARY_NAME}Config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/${LIBRARY_NAME}Config.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${LIBRARY_NAME}
)

install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/${LIBRARY_NAME}Config.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/${LIBRARY_NAME}ConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${LIBRARY_NAME}
)