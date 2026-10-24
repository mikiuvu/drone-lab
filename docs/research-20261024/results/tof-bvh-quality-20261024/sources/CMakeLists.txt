cmake_minimum_required(VERSION 3.20)
project(tof_bvh_quality LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")

# 诊断构建：估计器与回放主程序用仓库源码，仅 terrain 换成计数副本。
add_library(bvh_core STATIC
  terrain_bvhprobe.cpp
  "${REPO}/simulation/companion/src/estimator.cpp"
  "${REPO}/simulation/companion/src/vision.cpp"
)
target_include_directories(bvh_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(bvh_core PUBLIC Eigen3::Eigen Threads::Threads)

add_executable(bvh_replay "${REPO}/simulation/research/board_localization_replay.cpp")
target_include_directories(bvh_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(bvh_replay PRIVATE bvh_core nlohmann_json::nlohmann_json)
