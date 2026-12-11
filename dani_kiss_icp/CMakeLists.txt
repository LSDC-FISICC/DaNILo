cmake_minimum_required(VERSION 3.16)
project(dani_kiss_icp LANGUAGES CXX)

# KISS-ICP (https://github.com/PRBonn/kiss-icp, MIT). The official ROS 2 wrapper needs Humble or
# newer and CMake >= 3.24 (Sophus 1.24), so this package compiles the KISS-ICP C++ core itself
# against the Ubuntu 20.04 / Foxy toolchain: CMake 3.16, GCC 7 to 9, Eigen 3.3 and TBB 2020.
# Sources are fetched with git at configure time. To build offline, pass the checkouts with
#   -DFETCHCONTENT_SOURCE_DIR_KISS_ICP=... -DFETCHCONTENT_SOURCE_DIR_SOPHUS=...
#   -DFETCHCONTENT_SOURCE_DIR_ROBIN_MAP=...
set(KISS_ICP_TAG "v1.3.0" CACHE STRING "KISS-ICP release")
set(SOPHUS_TAG "1.24.6" CACHE STRING "Sophus release (header only)")
set(ROBIN_MAP_TAG "v1.4.0" CACHE STRING "tsl::robin_map release (header only)")

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(TBB REQUIRED)

include(FetchContent)
FetchContent_Declare(kiss_icp GIT_REPOSITORY https://github.com/PRBonn/kiss-icp.git
                     GIT_TAG ${KISS_ICP_TAG} GIT_SHALLOW TRUE)
FetchContent_Declare(sophus GIT_REPOSITORY https://github.com/strasdat/Sophus.git
                     GIT_TAG ${SOPHUS_TAG} GIT_SHALLOW TRUE)
FetchContent_Declare(robin_map GIT_REPOSITORY https://github.com/Tessil/robin-map.git
                     GIT_TAG ${ROBIN_MAP_TAG} GIT_SHALLOW TRUE)
# Populate only (no add_subdirectory): their CMake projects need newer CMake than Foxy has.
foreach(dep kiss_icp sophus robin_map)
  FetchContent_GetProperties(${dep})
  if(NOT ${dep}_POPULATED)
    FetchContent_Populate(${dep})
  endif()
endforeach()

set(KISS_CORE ${kiss_icp_SOURCE_DIR}/cpp/kiss_icp)

# GCC < 9.1 (e.g. the Jetson's GCC 7/8) has no std::transform_reduce, which Registration.cpp
# uses once. In that case compile a copy that calls an equivalent sequential helper.
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_FLAGS "-std=c++17")
check_cxx_source_compiles("
#include <numeric>
#include <vector>
int main() {
  std::vector<int> v{1, 2};
  return std::transform_reduce(v.begin(), v.end(), 0, [](int a, int b) { return a + b; },
                               [](int x) { return x; });
}" DANI_HAVE_STD_TRANSFORM_REDUCE)
unset(CMAKE_REQUIRED_FLAGS)
set(REGISTRATION_SRC ${KISS_CORE}/core/Registration.cpp)
if(NOT DANI_HAVE_STD_TRANSFORM_REDUCE)
  message(STATUS "std::transform_reduce missing (${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}): "
                 "building KISS-ICP Registration.cpp with dani_compat::transform_reduce")
  file(READ ${REGISTRATION_SRC} _registration)
  string(REPLACE "std::transform_reduce(" "dani_compat::transform_reduce(" _registration "${_registration}")
  set(REGISTRATION_SRC ${CMAKE_CURRENT_BINARY_DIR}/kiss_icp_compat/Registration.cpp)
  file(WRITE ${REGISTRATION_SRC}
       "#include \"dani_kiss_icp/transform_reduce_compat.hpp\"\n${_registration}")
endif()

add_library(kiss_icp_core STATIC
  ${KISS_CORE}/core/Preprocessing.cpp
  ${REGISTRATION_SRC}
  ${KISS_CORE}/core/Threshold.cpp
  ${KISS_CORE}/core/VoxelHashMap.cpp
  ${KISS_CORE}/core/VoxelUtils.cpp
  ${KISS_CORE}/pipeline/KissICP.cpp)
set_target_properties(kiss_icp_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(kiss_icp_core PUBLIC ${kiss_icp_SOURCE_DIR}/cpp)
# core/ for the quoted includes of the patched copy, include/ for the compat header
target_include_directories(kiss_icp_core PRIVATE ${KISS_CORE}/core ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(kiss_icp_core SYSTEM PUBLIC ${sophus_SOURCE_DIR} ${robin_map_SOURCE_DIR}/include)
target_compile_definitions(kiss_icp_core PUBLIC SOPHUS_USE_BASIC_LOGGING)
target_link_libraries(kiss_icp_core PUBLIC Eigen3::Eigen TBB::tbb)

add_executable(kiss_icp_2d_node src/kiss_icp_2d_node.cpp)
target_link_libraries(kiss_icp_2d_node kiss_icp_core)
ament_target_dependencies(kiss_icp_2d_node rclcpp sensor_msgs nav_msgs geometry_msgs std_srvs tf2_ros)

install(TARGETS kiss_icp_2d_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
