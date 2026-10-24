cmake_minimum_required(VERSION 3.20)
project(tof_ray_prefilter_diag LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")
set(REPO_SRC "${REPO}/simulation/companion/src")
set(REPO_INC "${REPO}/simulation/companion/include")
set(HERE "${CMAKE_CURRENT_SOURCE_DIR}")

# 计数构建：terrain_probe.cpp 是候选实现加叶子三角形判定计数，结果不用于性能比较。
add_library(diag_core STATIC
  "${REPO_SRC}/estimator.cpp"
  "${HERE}/terrain_probe.cpp"
  "${REPO_SRC}/vision.cpp"
)
target_include_directories(diag_core PUBLIC "${REPO_INC}")
target_link_libraries(diag_core PUBLIC Eigen3::Eigen)

add_executable(diag_trace "${HERE}/../trace/replay_trace.cpp")
target_include_directories(diag_trace PRIVATE "${REPO}/simulation/research")
target_link_libraries(diag_trace PRIVATE diag_core nlohmann_json::nlohmann_json)

add_executable(diag_replay "${REPO}/simulation/research/board_localization_replay.cpp")
target_include_directories(diag_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(diag_replay PRIVATE diag_core nlohmann_json::nlohmann_json)
