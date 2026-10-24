cmake_minimum_required(VERSION 3.20)
project(tof_bvh_sah LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")

# 离线构建器：独立读取紧凑格式、重建 SAH、写出同格式新地图，不依赖生产代码。
add_executable(sah_builder sah_builder.cpp)

# 比较驱动：链接仓库生产 terrain.cpp，baseline 与 candidate 走同一份 raycast。
add_library(sah_core STATIC "${REPO}/simulation/companion/src/terrain.cpp")
target_include_directories(sah_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(sah_core PUBLIC Eigen3::Eigen)

add_executable(corpus_compare corpus_compare.cpp)
target_link_libraries(corpus_compare PRIVATE sah_core nlohmann_json::nlohmann_json)

add_executable(corpus_timing corpus_timing.cpp)
target_link_libraries(corpus_timing PRIVATE sah_core nlohmann_json::nlohmann_json)

# 工作量计数副本（与 terrain.cpp 逐行一致的计数版本，仅用于计数，不用于计时）。
add_library(probe_core STATIC bvhprobe_count.cpp)
target_include_directories(probe_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(probe_core PUBLIC Eigen3::Eigen)

add_executable(probe_count probe_count_main.cpp)
target_link_libraries(probe_count PRIVATE probe_core nlohmann_json::nlohmann_json)

# 主机 full trace：链接仓库生产 estimator/terrain/vision，同一二进制仅用 --map 切换地图。
set(TRACE_SRC "/mnt/d/Robomaster code/drone/docs/research-20261024/results/tof-fusion-host-20261024/sources/trace")
add_library(trace_core STATIC
  "${REPO}/simulation/companion/src/estimator.cpp"
  "${REPO}/simulation/companion/src/terrain.cpp"
  "${REPO}/simulation/companion/src/vision.cpp")
target_include_directories(trace_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(trace_core PUBLIC Eigen3::Eigen)

add_executable(trace_variant "${TRACE_SRC}/replay_trace.cpp")
target_include_directories(trace_variant PRIVATE "${REPO}/simulation/research")
target_link_libraries(trace_variant PRIVATE trace_core nlohmann_json::nlohmann_json)
