# 独立构建片段：NPU 运行时 RAII 库、逐帧检测适配器与宿主 mock 测试。
# 用法：include("<repo>/simulation/research/npu_runtime.cmake")
# SDK 头文件目录用 NPU_RUNTIME_SDK_INCLUDE_DIR 指定（需含 cviruntime.h），默认取本仓库下载目录。
# 本片段不被 simulation/research/CMakeLists.txt 引用，纯定位构建不依赖板端 SDK。
include_guard(GLOBAL)
set(NPU_RUNTIME_ROOT "${CMAKE_CURRENT_LIST_DIR}")

set(NPU_RUNTIME_SDK_INCLUDE_DIR "${NPU_RUNTIME_ROOT}/../../build/npu-handoff/tpumlir/include"
    CACHE PATH "Directory containing cviruntime.h for the CVI NPU runtime")

if(NOT EXISTS "${NPU_RUNTIME_SDK_INCLUDE_DIR}/cviruntime.h")
  message(FATAL_ERROR
    "cviruntime.h not found under NPU_RUNTIME_SDK_INCLUDE_DIR=${NPU_RUNTIME_SDK_INCLUDE_DIR}; "
    "set it to the directory holding the CVITEK runtime header")
endif()

if(NOT TARGET npu_armor_decode)
  include("${NPU_RUNTIME_ROOT}/npu_armor_decode.cmake")
endif()

add_library(npu_runtime STATIC "${NPU_RUNTIME_ROOT}/npu_runtime.cpp")
target_include_directories(npu_runtime PUBLIC "${NPU_RUNTIME_ROOT}"
                          PRIVATE "${NPU_RUNTIME_SDK_INCLUDE_DIR}")
target_compile_features(npu_runtime PUBLIC cxx_std_17)
target_compile_options(npu_runtime PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(npu_runtime PRIVATE npu_armor_decode ${CMAKE_DL_LIBS})

add_library(npu_armor_detector STATIC "${NPU_RUNTIME_ROOT}/npu_armor_detector.cpp")
target_include_directories(npu_armor_detector PUBLIC "${NPU_RUNTIME_ROOT}")
target_compile_features(npu_armor_detector PUBLIC cxx_std_17)
target_compile_options(npu_armor_detector PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(npu_armor_detector PUBLIC npu_runtime npu_armor_decode)

option(NPU_RUNTIME_BUILD_TESTS "Build npu_runtime host mock tests" ON)
if(NPU_RUNTIME_BUILD_TESTS)
  enable_testing()
  find_package(Threads REQUIRED)

  add_library(mock_cviruntime SHARED "${NPU_RUNTIME_ROOT}/mock_cviruntime.cpp")
  target_include_directories(mock_cviruntime PRIVATE "${NPU_RUNTIME_SDK_INCLUDE_DIR}")
  target_compile_features(mock_cviruntime PRIVATE cxx_std_17)
  target_link_libraries(mock_cviruntime PRIVATE Threads::Threads)
  target_compile_options(mock_cviruntime PRIVATE -Wall -Wextra -Wpedantic)

  add_library(mock_cviruntime_incomplete SHARED "${NPU_RUNTIME_ROOT}/mock_cviruntime.cpp")
  target_include_directories(mock_cviruntime_incomplete PRIVATE "${NPU_RUNTIME_SDK_INCLUDE_DIR}")
  target_compile_features(mock_cviruntime_incomplete PRIVATE cxx_std_17)
  target_compile_definitions(mock_cviruntime_incomplete PRIVATE MOCK_CVIRUNTIME_OMIT_FORWARD=1)
  target_link_libraries(mock_cviruntime_incomplete PRIVATE Threads::Threads)
  target_compile_options(mock_cviruntime_incomplete PRIVATE -Wall -Wextra -Wpedantic)

  add_executable(test_npu_runtime "${NPU_RUNTIME_ROOT}/test_npu_runtime.cpp")
  target_link_libraries(test_npu_runtime PRIVATE npu_runtime)
  # 被 dlopen 的两个伪库不是链接依赖，单独构建该 target 时也要产出。
  add_dependencies(test_npu_runtime mock_cviruntime mock_cviruntime_incomplete)
  target_compile_definitions(test_npu_runtime PRIVATE
    MOCK_CVIRUNTIME_PATH="$<TARGET_FILE:mock_cviruntime>"
    MOCK_CVIRUNTIME_INCOMPLETE_PATH="$<TARGET_FILE:mock_cviruntime_incomplete>")
  target_compile_options(test_npu_runtime PRIVATE -Wall -Wextra -Wpedantic -UNDEBUG)
  add_test(NAME npu_runtime
           COMMAND test_npu_runtime "${CMAKE_CURRENT_BINARY_DIR}/npu_runtime_mock_trace.log")

  add_executable(test_npu_armor_detector "${NPU_RUNTIME_ROOT}/test_npu_armor_detector.cpp")
  target_link_libraries(test_npu_armor_detector PRIVATE npu_armor_detector Threads::Threads)
  add_dependencies(test_npu_armor_detector mock_cviruntime)
  target_compile_definitions(test_npu_armor_detector PRIVATE
    MOCK_CVIRUNTIME_PATH="$<TARGET_FILE:mock_cviruntime>")
  target_compile_options(test_npu_armor_detector PRIVATE -Wall -Wextra -Wpedantic -UNDEBUG)
  add_test(NAME npu_armor_detector
           COMMAND test_npu_armor_detector "${CMAKE_CURRENT_BINARY_DIR}/npu_detector_mock_trace.log")
endif()
