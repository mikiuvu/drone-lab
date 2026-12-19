cmake_minimum_required(VERSION 3.20)
project(tof_fusion_ab LANGUAGES CXX)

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

# 同一份回放与 trace 源码分别链接 baseline / candidate 的 estimator 实现，
# 两次构建的输入、随机序列与 trace 输出格式完全一致。
function(add_variant name est_dir)
  add_library(${name}_core STATIC
    "${est_dir}/estimator.cpp"
    "${REPO_SRC}/terrain.cpp"
    "${REPO_SRC}/vision.cpp"
  )
  target_include_directories(${name}_core PUBLIC "${est_dir}" "${REPO_INC}")
  target_link_libraries(${name}_core PUBLIC Eigen3::Eigen)

  add_executable(${name}_trace "${HERE}/replay_trace.cpp")
  target_include_directories(${name}_trace PRIVATE "${REPO}/simulation/research")
  target_link_libraries(${name}_trace PRIVATE ${name}_core nlohmann_json::nlohmann_json)

  add_executable(${name}_replay "${REPO}/simulation/research/board_localization_replay.cpp")
  target_include_directories(${name}_replay PRIVATE "${REPO}/simulation/research")
  target_link_libraries(${name}_replay PRIVATE ${name}_core nlohmann_json::nlohmann_json)
endfunction()

add_variant(baseline "${REPO_SRC}")
add_variant(candidate "${HERE}/../candidate")
