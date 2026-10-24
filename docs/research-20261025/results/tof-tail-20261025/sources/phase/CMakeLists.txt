cmake_minimum_required(VERSION 3.20)
project(tof_phase_probe LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")

# 估计器与地形使用仓库 HEAD 源码。
add_library(phase_core STATIC
  "${REPO}/simulation/companion/src/estimator.cpp"
  "${REPO}/simulation/companion/src/terrain.cpp"
  "${REPO}/simulation/companion/src/vision.cpp"
)
target_include_directories(phase_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(phase_core PUBLIC Eigen3::Eigen)

# 生产参照：归档的 --trace 驱动副本，等于仓库 HEAD 驱动加 --trace 输出。
add_executable(production_replay
  "${REPO}/docs/research-20261024/results/tof-ray-prefilter-20261024/sources/trace/replay_trace.cpp")
target_include_directories(production_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(production_replay PRIVATE phase_core nlohmann_json::nlohmann_json)

# 相位实验克隆：同一驱动加可选三路采集相位。
add_executable(phase_replay board_localization_replay_phase.cpp)
target_include_directories(phase_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(phase_replay PRIVATE phase_core nlohmann_json::nlohmann_json)

# 相位克隆 + 计数探针：估计器与地形换成 work/tof-tail-20261025/diag 的计数副本，
# 用于比较同步与错相每次 fuseTof 的缓存帧数、线性化轮数与 raycast 次数。
add_library(phase_tail_core STATIC
  "${CMAKE_CURRENT_SOURCE_DIR}/../diag/estimator_tail.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/../diag/terrain_tail.cpp"
  "${REPO}/simulation/companion/src/vision.cpp"
)
target_include_directories(phase_tail_core PUBLIC
  "${REPO}/simulation/companion/include" "${CMAKE_CURRENT_SOURCE_DIR}/../diag")
target_link_libraries(phase_tail_core PUBLIC Eigen3::Eigen)

add_executable(phase_tail_replay board_localization_replay_phase.cpp)
target_include_directories(phase_tail_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(phase_tail_replay PRIVATE phase_tail_core nlohmann_json::nlohmann_json)
