cmake_minimum_required(VERSION 3.20)
project(tof_tail_probe LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")

# estimator_tail.cpp / terrain_tail.cpp 是仓库 HEAD 源码的计数副本，仅追加计数。
add_library(tail_core STATIC
  estimator_tail.cpp
  terrain_tail.cpp
  "${REPO}/simulation/companion/src/vision.cpp"
)
target_include_directories(tail_core PUBLIC "${REPO}/simulation/companion/include" "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(tail_core PUBLIC Eigen3::Eigen)

add_executable(tail_replay "${REPO}/simulation/research/board_localization_replay.cpp")
target_include_directories(tail_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(tail_replay PRIVATE tail_core nlohmann_json::nlohmann_json)

# 归档的 --trace 驱动副本，链接同一计数 tail_core，用于逐条 core 对照。
add_executable(tail_trace_replay
  "${REPO}/docs/research-20261024/results/tof-ray-prefilter-20261024/sources/trace/replay_trace.cpp")
target_include_directories(tail_trace_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(tail_trace_replay PRIVATE tail_core nlohmann_json::nlohmann_json)
