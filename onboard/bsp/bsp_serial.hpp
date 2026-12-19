/**
 * @file bsp_serial.hpp
 * @brief 飞控 MAVLink 串口的配置与收发接口。
 * @note 相当于步兵的 USART BSP：上层处理协议，BSP 只管打开设备、收发原始字节和关串口。
 */
#pragma once

#include "bsp_runtime_io.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace onboard { // 命名空间把机载端的类型和其他模块的同名类型分开。

/* ===================== 串口配置与实例 ===================== */

/** @brief 打开串口所需的设备路径、波特率和跨进程锁路径。 */
struct Serial_Init_Config_s {
    std::string device;     ///< Linux 串口设备路径，例如 /dev/ttyS1。
    unsigned baud{115200};  ///< 收发共用的波特率，bit/s；必须与飞控串口设置一致。
    std::string lock_path;  ///< 排他锁文件；留空时用解析符号链接后的设备路径加 `.lock`。
};

/**
 * @brief 以原始字节方式读写 Linux 串口，像持有一个专用的 UART 外设句柄。
 * @note 初始化、收发和关闭由同一线程调用；进程锁防的是其他遵守同一锁规则的进程，不是本线程的并发保护。
 */
class SerialInstance {
public:
    /** @brief 建立尚未打开串口的实例。 */
    SerialInstance() = default;
    /** @brief 实例离开作用域时自动关串口、释放进程锁。 */
    ~SerialInstance();
    /** @brief 禁止复制，避免两个实例以为同一个串口都归自己关。 */
    SerialInstance(const SerialInstance&) = delete;
    /** @brief 禁止复制赋值，避免覆盖当前持有的串口和锁。 */
    SerialInstance& operator=(const SerialInstance&) = delete;

    /**
     * @brief 取得串口锁、打开设备并配置原始模式和波特率。
     * @param config 串口路径、波特率和锁路径。
     * @param error 失败时输出原因。
     * @return 配置成功为 true，失败为 false；失败时不保留已打开的串口。
     */
    bool Init(const Serial_Init_Config_s& config, std::string& error);

    /**
     * @brief 像查 RXNE 一样，先看看串口有没有字节可读，不等下一批字节。
     * @param data 调用方提供的接收缓冲区。
     * @param capacity 缓冲区可写的字节数，应大于 0。
     * @return 正数为实读字节数，0 为这次没拿到字节，-1 为未打开、挂断或错误。
     */
    int PollRead(uint8_t* data, std::size_t capacity);

    /**
     * @brief 尝试把整帧交给内核发送，遇到串口暂不可写时只短等。
     * @param data 调用期间有效的待发送帧缓冲区。
     * @param size 帧长度，字节。
     * @return 整帧交给内核为 true，不保证物理线路已经发完；失败为 false 并关闭串口、释放锁。
     */
    bool WriteAll(const uint8_t* data, std::size_t size);
    /** @brief 先关闭串口，再释放进程锁；可重复调用。 */
    void DeInit();

private:
    ProcessLock lock_; ///< 一把系统级互斥锁，防止两个机载进程同时使用同一个串口。
    int fd_{-1}; ///< Linux 给串口的整数句柄，类似 UART_HandleTypeDef*；-1 表示没打开。
};

}
