cmake_minimum_required(VERSION 3.16)
project(drone_nano C)

# ===================== C 语言标准设置 =====================
# 使用严格的标准 C11，关闭 GNU 编译器方言扩展，保证在宿主机与 RISC-V 交叉工具链下行为一致
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# ===================== 采集程序源码装配 =====================
# 分层结构：
#   - main.c / platform.c : 进程信号入口与 ST 官方驱动要求的底层 I2C/时钟适配
#   - bsp/                : Linux 串口与标准输出管道/文件锁的板级封装
#   - modules/            : VL53L5CX 测距模块、MAVLink 接收解析模块、JSONL 打包模块
#   - app/                : 命令行配置解析与 Init / Task / DeInit 应用调度主控
add_executable(drone-nano
  main.c
  platform.c
  bsp/bsp_uart.c
  bsp/bsp_output.c
  modules/jsonl_packer.c
  modules/tof_vl53l5cx.c
  modules/mavlink_rx.c
  app/collector_app.c
  ../vendor/stm32-vl53l5cx/modules/vl53l5cx_api.c
)

# 本工程头文件与 ST VL53L5CX ULD 驱动头文件路径（需要能够直接找到 platform.h）
target_include_directories(drone-nano PRIVATE . ../vendor/stm32-vl53l5cx/modules)
# 第三方纯头文件库 MAVLink 标记为 SYSTEM，避免第三方宏触发本工程编译警告
target_include_directories(drone-nano SYSTEM PRIVATE ../vendor/mavlink)

# 开启常用警告、O2 优化，并保留 -g 调试符号以便崩溃定位或 gdbserver 远程调试
target_compile_options(drone-nano PRIVATE -Wall -Wextra -O2 -g)
# 链接标准数学库 libm（用于 isfinite 等浮点检查）
target_link_libraries(drone-nano PRIVATE m)

# 交叉编译上板时开启 STATIC_BUILD=ON，将 musl C 库静态打入单一可执行文件，
# 拷入 LicheeRV Nano 即可直接运行，不依赖板端系统的动态库版本
if(STATIC_BUILD)
  target_link_options(drone-nano PRIVATE -static)
endif()