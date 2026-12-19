cmake_minimum_required(VERSION 3.20)
project(tof_fusion_probe LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")

add_library(diag_core STATIC
  estimator_probe.cpp
  terrain_probe.cpp
  "${REPO}/simulation/companion/src/vision.cpp"
)
target_include_directories(diag_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(diag_core PUBLIC Eigen3::Eigen)

add_executable(diag_replay "${REPO}/simulation/research/board_localization_replay.cpp")
target_include_directories(diag_replay PRIVATE "${REPO}/simulation/research")
target_link_libraries(diag_replay PRIVATE diag_core nlohmann_json::nlohmann_json)
