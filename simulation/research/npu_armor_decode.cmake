# 独立构建片段：板端 runner 或测试可直接 include 本文件，无需改动 research/CMakeLists.txt。
# 用法：include("${CMAKE_SOURCE_DIR}/simulation/research/npu_armor_decode.cmake")
set(NPU_ARMOR_DECODE_ROOT "${CMAKE_CURRENT_LIST_DIR}")

add_library(npu_armor_decode STATIC "${NPU_ARMOR_DECODE_ROOT}/npu_armor_decode.cpp")
target_include_directories(npu_armor_decode PUBLIC "${NPU_ARMOR_DECODE_ROOT}")
target_compile_features(npu_armor_decode PUBLIC cxx_std_17)
target_compile_options(npu_armor_decode PRIVATE -Wall -Wextra -Wpedantic)

option(NPU_ARMOR_DECODE_C906_RVV07
  "Use the C906FDV RVV 0.7 BF16 preprocessing fast path" OFF)
if(NPU_ARMOR_DECODE_C906_RVV07)
  if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^riscv64")
    message(FATAL_ERROR
      "NPU_ARMOR_DECODE_C906_RVV07=ON requires a riscv64 target")
  endif()
  if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR
      "NPU_ARMOR_DECODE_C906_RVV07=ON requires the GNU C906FDV toolchain")
  endif()
  include(CheckCXXSourceCompiles)
  function(_npu_armor_check_c906_rvv07 result_variable)
    set(CMAKE_REQUIRED_FLAGS "${CMAKE_REQUIRED_FLAGS} -mcpu=c906fdv")
    set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
    check_cxx_source_compiles([=[
      #include <stdint.h>
      #include <riscv_vector.h>
      #if !defined(__riscv_v) || __riscv_v != 7000
      #error "requires Xuantie RVV 0.7"
      #endif
      int check_c906_rvv07(const uint8_t *source, uint16_t *destination,
                           const uint16_t *lut) {
        const word_type vl = vsetvl_e8m2(8);
        const vuint8m2_t samples = vlse8_v_u8m2(source, 3, vl);
        const vuint16m4_t indexes = vwcvtu_x_x_v_u16m4(samples, vl);
        const vuint16m4_t offsets = vsll_vx_u16m4(indexes, 1, vl);
        const vuint16m4_t converted = vloxei16_v_u16m4(lut, offsets, vl);
        vse16_v_u16m4(destination, converted, vl);
        return 0;
      }
    ]=] _npu_armor_has_c906_rvv07)
    set(${result_variable} "${_npu_armor_has_c906_rvv07}" PARENT_SCOPE)
  endfunction()
  _npu_armor_check_c906_rvv07(NPU_ARMOR_DECODE_HAS_C906_RVV07)
  if(NOT NPU_ARMOR_DECODE_HAS_C906_RVV07)
    message(FATAL_ERROR
      "NPU_ARMOR_DECODE_C906_RVV07=ON requires Xuantie RVV 0.7 "
      "(__riscv_v == 7000) and its legacy vector intrinsics")
  endif()
  target_compile_definitions(npu_armor_decode PRIVATE
    NPU_ARMOR_DECODE_C906_RVV07=1)
  target_compile_options(npu_armor_decode PRIVATE -mcpu=c906fdv)
endif()

option(NPU_ARMOR_DECODE_BUILD_TESTS "Build npu_armor_decode tests" ON)
if(NPU_ARMOR_DECODE_BUILD_TESTS)
  enable_testing()
  add_executable(test_npu_armor_decode
    "${NPU_ARMOR_DECODE_ROOT}/../tests/test_npu_armor_decode.cpp")
  target_link_libraries(test_npu_armor_decode PRIVATE npu_armor_decode)
  target_compile_options(test_npu_armor_decode PRIVATE -Wall -Wextra -Wpedantic -UNDEBUG)
  add_test(NAME npu_armor_decode COMMAND test_npu_armor_decode)
endif()
