# 独立构建片段：板端 runner 或测试可直接 include 本文件，无需改动 research/CMakeLists.txt。
# 用法：include("${CMAKE_SOURCE_DIR}/simulation/research/npu_armor_decode.cmake")
set(NPU_ARMOR_DECODE_ROOT "${CMAKE_CURRENT_LIST_DIR}")

add_library(npu_armor_decode STATIC "${NPU_ARMOR_DECODE_ROOT}/npu_armor_decode.cpp")
target_include_directories(npu_armor_decode PUBLIC "${NPU_ARMOR_DECODE_ROOT}")
target_compile_features(npu_armor_decode PUBLIC cxx_std_17)
target_compile_options(npu_armor_decode PRIVATE -Wall -Wextra -Wpedantic)

option(NPU_ARMOR_DECODE_BUILD_TESTS "Build npu_armor_decode tests" ON)
if(NPU_ARMOR_DECODE_BUILD_TESTS)
  enable_testing()
  add_executable(test_npu_armor_decode
    "${NPU_ARMOR_DECODE_ROOT}/../tests/test_npu_armor_decode.cpp")
  target_link_libraries(test_npu_armor_decode PRIVATE npu_armor_decode)
  target_compile_options(test_npu_armor_decode PRIVATE -Wall -Wextra -Wpedantic -UNDEBUG)
  add_test(NAME npu_armor_decode COMMAND test_npu_armor_decode)
endif()
