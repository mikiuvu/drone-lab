cmake_minimum_required(VERSION 3.20)
project(tof_sah_leaf LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(nlohmann_json REQUIRED)

set(REPO "/mnt/d/Robomaster code/drone")

# 原样链接生产 terrain.cpp：候选地图与 baseline 走同一份 raycast 与同一份 loader。
add_library(leaf_core STATIC "${REPO}/simulation/companion/src/terrain.cpp")
target_include_directories(leaf_core PUBLIC "${REPO}/simulation/companion/include")
target_link_libraries(leaf_core PUBLIC Eigen3::Eigen)

# 同一份 builder 源码，分别以构建叶子上限 8（对照）、4、2 编译；SAH 参数与切分顺序不变。
foreach(cap IN ITEMS 8 4 2)
  add_executable(sah_leaf${cap} src/terrain_sah_tool_leaf.cpp)
  target_compile_definitions(sah_leaf${cap} PRIVATE SAH_LEAF_CAP=${cap})
  target_link_libraries(sah_leaf${cap} PRIVATE leaf_core nlohmann_json::nlohmann_json)
endforeach()
