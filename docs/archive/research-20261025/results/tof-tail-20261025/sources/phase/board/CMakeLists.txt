cmake_minimum_required(VERSION 3.20)
project(drone_phase_riscv64 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(REPO "/mnt/d/Robomaster code/drone")

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

# 与 build/board-coexistence-riscv64/loc 同一份估计器与地形源码。
add_library(phase_core_riscv STATIC
  "${REPO}/simulation/companion/src/estimator.cpp"
  "${REPO}/simulation/companion/src/terrain.cpp"
  "${REPO}/simulation/companion/src/vision.cpp"
)
target_include_directories(phase_core_riscv PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(phase_core_riscv PUBLIC Eigen3::Eigen)
# 与 build/board-coexistence-riscv64/loc 的 companion_core 相同告警选项。
target_compile_options(phase_core_riscv PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>)

# 板端定位二进制：相位为 0 时与生产回放逐条一致，相位非 0 时启用三路采集错相。
add_executable(phase_replay_riscv "${CMAKE_CURRENT_SOURCE_DIR}/../board_localization_replay_phase.cpp")
target_include_directories(phase_replay_riscv PRIVATE "${REPO}/simulation/research")
target_link_libraries(phase_replay_riscv PRIVATE phase_core_riscv nlohmann_json::nlohmann_json)
target_compile_features(phase_replay_riscv PRIVATE cxx_std_17)
target_compile_options(phase_replay_riscv PRIVATE -Wall -Wextra -Wpedantic)
