cmake_minimum_required(VERSION 3.16)
project(drone_nano C)

# ===================== C 语言标准设置 =====================
# 使用严格的标准 C11，关闭 GNU 编译器方言扩展，保证在宿主机与 RISC-V 交叉工具链下行为一致
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# ===================== 局域网 UDP 发现信标守护程序 =====================
add_executable(drone-beacon
  beacon_daemon.c
)
target_compile_options(drone-beacon PRIVATE -Wall -Wextra -Werror -O2)
if(STATIC_BUILD)
  target_link_options(drone-beacon PRIVATE -static)
endif()
