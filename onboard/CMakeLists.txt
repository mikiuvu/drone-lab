# ===================== 工程与编译开关 =====================
# 像 Keil 的工程配置：先选用哪些语言、编译选项和源码，再指定最后要链接哪些库。
cmake_minimum_required(VERSION 3.20) # 低于 3.20 的 CMake 不受本工程支持。
project(drone_onboard LANGUAGES C CXX) # 建立 drone_onboard 工程，同时使用 C 和 C++。

set(CMAKE_C_STANDARD 11) # 项目 C 源码按 C11 编译。
set(CMAKE_C_STANDARD_REQUIRED ON) # 编译器不支持 C11 就报错，不换成更旧的标准。
set(CMAKE_C_EXTENSIONS OFF) # 项目 C 源默认使用标准 C，不自动切到 GNU 方言。
set(CMAKE_CXX_STANDARD 17) # C++ 源码使用 C++17，例如 std::filesystem。
set(CMAKE_CXX_STANDARD_REQUIRED ON) # 不支持 C++17 时停止配置。
set(CMAKE_CXX_EXTENSIONS OFF) # 项目 C++ 源默认不使用 GNU 方言。

option(STATIC_BUILD "Link a static executable when ONBOARD_WITH_VISION is OFF" OFF) # 无视觉版可选静态链接。
option(ONBOARD_WITH_VISION "Enable NanoArmorVision NPU detection and AprilTag PnP modules" ON) # 默认编译相机、NPU 和 AprilTag。
option(ONBOARD_STRICT "Treat warnings as errors" OFF) # 本地排查时可打开，将警告当错误。
option(ONBOARD_UBSAN "Enable UndefinedBehaviorSanitizer" OFF) # 主机测试可打开，运行时检查未定义行为。
if(CMAKE_CROSSCOMPILING) # 在电脑上为另一种 CPU 编译时，生成的程序不能直接在编译机运行。
  option(ONBOARD_BUILD_TESTS "Build host integration tests" OFF) # 交叉编译默认只构建板端程序。
else() # 程序将运行在当前编译机上。
  option(ONBOARD_BUILD_TESTS "Build host integration tests" ON) # 主机构建默认附带自动化测试。
endif() # 生成测试的默认值选定，仍可用 -D 显式覆盖。

find_package(Threads REQUIRED) # 找到 Linux 线程库和编译器需要的线程选项。

set(ONBOARD_HEADER_ROOT "" CACHE PATH "Root containing Eigen and nlohmann header directories") # 可直接指定这两套头文件所在目录。
if(ONBOARD_HEADER_ROOT) # 已提供头文件路径，例如交叉编译时由脚本准备。
  add_library(onboard_headers INTERFACE) # 建一个只传递配置、不生成 .a 的目标。
  target_include_directories(onboard_headers SYSTEM INTERFACE "${ONBOARD_HEADER_ROOT}") # 使用方自动看到两套第三方头文件。
else() # 没给自定义目录时，走本机安装的 CMake 包。
  find_package(Eigen3 3.3 REQUIRED NO_MODULE) # 矩阵运算用 Eigen，自 3.3 起可用。
  find_package(nlohmann_json 3.10 REQUIRED) # JSON 配置及日志用 nlohmann_json，自 3.10 起可用。
  add_library(onboard_headers INTERFACE) # 使用方还是链接同一个配置目标，不必区分头文件来源。
  target_link_libraries(onboard_headers INTERFACE Eigen3::Eigen nlohmann_json::nlohmann_json) # 继承两个包声明的头文件路径。
endif() # 项目自用头文件与第三方头文件的来源已确定。

if(ONBOARD_UBSAN) # 仅在打开运行时检查时增加下面的选项。
  add_compile_options(-fsanitize=undefined -fno-sanitize-recover=undefined) # 给代码加检查点，发现 UB 就停。
  add_link_options(-fsanitize=undefined -fno-sanitize-recover=undefined) # 把检查所需的运行库一起链接进去。
endif() # 默认构建不引入这套检查。

set(ONBOARD_WARN_FLAGS -Wall -Wextra) # 为自有代码开启常见和额外警告。
if(ONBOARD_STRICT) # 严格构建不允许新增警告。
  list(APPEND ONBOARD_WARN_FLAGS -Werror) # 警告与错误一样中止编译。
endif() # 下文的自有目标共用这组警告选项。

# ===================== AprilTag 第三方静态库 =====================
if(ONBOARD_WITH_VISION) # 关闭视觉时不编译 AprilTag。
  set(APRILTAG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/apriltag") # AprilRobotics 源码随工程保存。
  file(GLOB APRILTAG_COMMON_SRCS "${APRILTAG_DIR}/common/*.c") # 收集图像、矩阵、线程等公共 C 源文件。
  add_library(onboard_apriltag STATIC # 像 Keil 把一组可复用源文件编成独立库，这里生成 .a。
    "${APRILTAG_DIR}/apriltag.c" # 识别器的主入口和码字判断。
    "${APRILTAG_DIR}/apriltag_pose.c" # 标签姿态相关计算。
    "${APRILTAG_DIR}/apriltag_quad_thresh.c" # 从图像找出可能是标签的四边形。
    "${APRILTAG_DIR}/tag36h11.c" # 注册 tag36h11 码族。
    "${APRILTAG_DIR}/tag25h9.c" # 注册 tag25h9 码族。
    ${APRILTAG_COMMON_SRCS} # 一并编入共用代码。
  ) # 结束源码清单。
  set_target_properties(onboard_apriltag PROPERTIES C_STANDARD 99 C_EXTENSIONS ON) # 此库按 GNU C99 编译，不改变项目的 C11 默认值。
  target_compile_definitions(onboard_apriltag PRIVATE _GNU_SOURCE _DEFAULT_SOURCE) # 让本库看见 GNU/Linux 需要的接口声明。
  target_compile_options(onboard_apriltag PRIVATE # 这些选项只用于第三方识别库。
    -O3 # 优先提高检测循环的运行速度。
    -funroll-loops # 允许展开循环来减少反复跳转。
    -ftree-vectorize # 允许把多次相同运算合并成向量指令。
    -fno-math-errno # 数学运算不为了维护 errno 而限制优化。
    -fno-trapping-math # 优化时不要求浮点运算触发硬件陷阱。
    -w # 不把第三方源码的警告混进工程自有代码的警告检查。
  ) # 以上选项只进 onboard_apriltag。
  if(CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_PROCESSOR STREQUAL "riscv64" AND ONBOARD_WITH_VISION) # 仅 RISC-V 板端视觉版使用玄铁指令设置。
    target_compile_options(onboard_apriltag PRIVATE -mcpu=c906fdv -march=rv64imafdcv0p7xthead) # 按 C906 调优，允许硬件浮点和玄铁 RVV 0.7 向量指令。
  endif() # WSL 原生测试不会拿到 RISC-V 选项。
  target_include_directories(onboard_apriltag SYSTEM PUBLIC "${APRILTAG_DIR}") # 使用库的目标也能找到 AprilTag 头文件。
  target_link_libraries(onboard_apriltag PUBLIC Threads::Threads m) # 识别器需要线程和数学库，链接依赖传给使用方。
endif() # 纯测距定位构建不需要这套库。

# ===================== 定位算法与板端业务静态库 =====================
add_library(onboard_localization STATIC # 单独打包定位模块，供主控和测试共用。
  modules/localization/localization.cpp # 把观测整理成定位模块的输入。
  modules/localization/estimator.cpp # 维护并更新位置、速度和偏航估计。
  modules/localization/terrain.cpp # 读取并查询场地图。
) # 结束定位库源文件清单。
target_compile_options(onboard_localization PRIVATE ${ONBOARD_WARN_FLAGS}) # 自有定位代码按工程警告规则编译。
target_include_directories(onboard_localization PUBLIC .) # 允许按 modules/localization/... 引用定位头文件。
target_link_libraries(onboard_localization PUBLIC onboard_headers) # 定位库和它的调用者继承 Eigen、JSON 头文件路径。

add_library(onboard_core STATIC # 把 BSP、业务模块和任务组织打成主控库。
  platform.c # 提供本机单调计时和毫秒休眠。
  bsp/bsp_serial.cpp # 把 Linux 串口封成业务可用的接口。
  bsp/bsp_runtime_io.cpp # 封装日志等运行期输入输出。
  bsp/bsp_camera.cpp # 从共享内存或 P6 PPM 读取相机图像。
  modules/tof_array.cpp # 管理多颗 ToF，汇总最新测距数据。
  modules/timesync_filter.cpp # 维护主控与飞控的时间对应。
  modules/fc_mavlink.cpp # 收发飞控 MAVLink 消息。
  modules/vision_obs.cpp # 提交 NPU 图像并读取视觉观测。
  modules/apriltag_obs.cpp # 识别标签并生成姿态观测。
  app/rtos_task.cpp # 在线程上封装周期任务以及停止、等待等操作。
  app/vision_scheduler.cpp # 处理两路视觉的开关、频率和线程优先级。
  app/onboard_app.cpp # 连接设备、任务及任务之间的最新值邮箱。
) # 结束主控库源文件清单。
target_compile_options(onboard_core PRIVATE ${ONBOARD_WARN_FLAGS}) # 主控库使用工程统一的警告设置。
target_include_directories(onboard_core PUBLIC .) # 项目头文件对上层公开。
target_include_directories(onboard_core SYSTEM PUBLIC ../vendor/mavlink) # 主控和调用方都能找到第三方 MAVLink 头文件。
target_link_libraries(onboard_core PUBLIC onboard_localization Threads::Threads rt) # 带上定位库、线程和 POSIX 实时接口。

if(ONBOARD_WITH_VISION) # 选中视觉版时才查找和链接外部视觉依赖。
  find_package(NanoArmorVision CONFIG REQUIRED) # 找到已构建安装的 NPU 视觉库。
  find_package(OpenCV REQUIRED COMPONENTS core calib3d) # 用矩阵和位姿求解模块。
  target_compile_definitions(onboard_core PUBLIC ONBOARD_WITH_VISION=1) # 库及调用方都用同一宏展开视觉接口。
  target_include_directories(onboard_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS}) # 让库及调用方找到 OpenCV 头文件。
  target_link_libraries(onboard_core PUBLIC # 将视觉模块的三个链接依赖一并传给调用者。
    NanoArmorVision::nano_armor_vision # NPU 推理、装甲板解析和位姿求解。
    onboard_apriltag # 本工程编出的 AprilTag 检测器静态库。
    ${OpenCV_LIBS} # 实际找到的 OpenCV 核心和标定库。
  ) # 结束视觉依赖清单。
endif() # 无视觉版保留测距、串口和定位功能。

# ===================== 板端程序与主机测试 =====================
add_executable(drone-onboard main.cpp) # 相当于从 main.c 建立最终应用，产物是 Linux 可执行文件。
target_compile_options(drone-onboard PRIVATE ${ONBOARD_WARN_FLAGS}) # 入口代码也检查同一组警告。
target_link_libraries(drone-onboard PRIVATE onboard_core) # 把主控库和它传递的依赖链接进程序。
if(STATIC_BUILD AND NOT ONBOARD_WITH_VISION) # 静态链接入口只给不带视觉依赖的版本用。
  target_link_options(drone-onboard PRIVATE -static) # 把所需库并入可执行文件，不在目标机上找相应动态库。
endif() # 视觉版保留常规链接方式。

if(ONBOARD_BUILD_TESTS) # 只在启用测试时生成下面的目标和运行规则。
  enable_testing() # 让 CTest 能发现本工程注册的用例。
  add_executable(onboard_tests tests/onboard_tests.cpp) # 用独立入口构建主机测试程序。
  target_compile_options(onboard_tests PRIVATE ${ONBOARD_WARN_FLAGS} -UNDEBUG) # 即使 Release 构建也保留 assert 检查。
  target_link_libraries(onboard_tests PRIVATE onboard_core util) # 测真实主控库，并用 util 的伪终端模拟串口。
  if(ONBOARD_WITH_VISION AND MOCK_CVIRUNTIME_PATH) # 配有模拟 NPU 库时，在电脑上也能测视觉路径。
    target_compile_definitions(onboard_tests PRIVATE MOCK_CVIRUNTIME_PATH="${MOCK_CVIRUNTIME_PATH}") # 把模拟库路径交给测试源码。
    find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc) # 测试额外需要图像处理接口。
    target_include_directories(onboard_tests SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS}) # 只给测试补齐 OpenCV 头文件路径。
    target_link_libraries(onboard_tests PRIVATE ${OpenCV_LIBS}) # 链接测试使用的 OpenCV 模块。
  endif() # 没有模拟库时，不为这些用例追加依赖。
  add_test(NAME onboard_tests COMMAND onboard_tests) # 注册集成测试，ctest 会运行它。
  set_tests_properties(onboard_tests PROPERTIES TIMEOUT 45) # 最多允许 45 秒，防止线程或伪串口挂住。
  add_test(NAME onboard_example_config COMMAND drone-onboard --check-config # 让 CTest 跑一次基本配置体检。
    --config "${CMAKE_CURRENT_SOURCE_DIR}/config/onboard_example.json") # 从源码目录读取基础示例，不依赖当前工作目录。
  if(ONBOARD_WITH_VISION) # 只有视觉构建才校验带视觉参数的模板。
    add_test(NAME onboard_vision_example_config COMMAND drone-onboard --check-config # 只检查配置，不接板子或打开相机。
      --config "${CMAKE_CURRENT_SOURCE_DIR}/config/onboard_vision_example.json") # 输入带 NPU、相机和 AprilTag 字段的示例。
  endif() # 结束视觉专用测试。
endif() # CTest 注册结束。
