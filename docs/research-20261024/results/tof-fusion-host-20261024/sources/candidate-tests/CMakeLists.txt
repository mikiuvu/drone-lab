cmake_minimum_required(VERSION 3.20)
project(tof_candidate_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")
set(REPO_SRC "${REPO}/simulation/companion/src")
set(REPO_INC "${REPO}/simulation/companion/include")
set(TESTS "${REPO}/simulation/tests")

# 边界、无效传感器、陈旧与恢复用例各链接 baseline 与候选估计器实现，用于比较同一组用例的判定。
function(add_variant name est_dir)
  add_library(${name}_core STATIC
    "${est_dir}/estimator.cpp"
    "${REPO_SRC}/terrain.cpp"
    "${REPO_SRC}/vision.cpp"
  )
  target_include_directories(${name}_core PUBLIC "${est_dir}" "${REPO_INC}")
  target_link_libraries(${name}_core PUBLIC Eigen3::Eigen)

  add_library(${name}_protocol STATIC "${REPO_SRC}/protocol.cpp")
  target_include_directories(${name}_protocol PUBLIC "${REPO_INC}")
  target_link_libraries(${name}_protocol PUBLIC ${name}_core nlohmann_json::nlohmann_json)

  foreach(test tof_bounded_recovery estimator_stability)
    add_executable(${name}_${test} "${TESTS}/test_${test}.cpp")
    target_compile_options(${name}_${test} PRIVATE -UNDEBUG)
    target_link_libraries(${name}_${test} PRIVATE ${name}_core)
  endforeach()

  foreach(test flow_cooperation companion)
    add_executable(${name}_${test} "${TESTS}/test_${test}.cpp")
    target_compile_options(${name}_${test} PRIVATE -UNDEBUG)
    target_include_directories(${name}_${test} SYSTEM PRIVATE "${REPO}/vendor/mavlink")
    target_link_libraries(${name}_${test} PRIVATE ${name}_protocol ${name}_core)
  endforeach()
endfunction()

add_variant(baseline "${REPO_SRC}")
add_variant(candidate "${CMAKE_CURRENT_SOURCE_DIR}/../candidate")
