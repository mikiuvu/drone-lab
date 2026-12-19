/**
 * @file bsp_serial.cpp
 * @brief 配置 Linux UART，给飞控 MAVLink 提供原始字节收发。
 * @note 类似步兵在 CubeMX 配串口再查 RXNE/TXE；Linux 上改用 termios 配置、poll 查可读可写状态。
 */
#include "bsp_serial.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace onboard {
namespace { // 匿名命名空间把这些名字留在本 .cpp 内，作用类似 C 的 static 函数。

/* ===================== Linux termios 配置 ===================== */

/** @brief 把实际波特率换成 termios 认识的档位，0 表示不支持。 */
speed_t baudRate(unsigned baud) {
    switch (baud) { // termios 接收 Bxxxx 档位，不直接接任意 bit/s 数值。
        case 57600: return B57600; // 57 600 bit/s 档。
        case 115200: return B115200; // 默认的 115 200 bit/s 档。
        case 230400: return B230400; // 230 400 bit/s 档。
        case 460800: return B460800; // 460 800 bit/s 档。
        case 921600: return B921600; // 921 600 bit/s 档。
        default: return 0; // 不猜临近档位，避免与飞控速率对不上。
    }
}

}

SerialInstance::~SerialInstance() {
    DeInit(); // 对象销毁时把串口和锁一并归还。
}

bool SerialInstance::Init(const Serial_Init_Config_s& config, std::string& error) {
    DeInit(); // 如果是重新配置，先关掉旧设备，避免把旧串口和锁留在进程里。
    const speed_t baud = baudRate(config.baud); // 先校验速率，避免为无效配置去打开设备。
    if (!baud) { // 飞控与本机需要选同一个可用档位。
        error = "unsupported serial baud rate"; // 上层可直接提示波特率不受支持。
        return false; // 还没打开串口，不需要额外清理。
    }
    std::error_code path_error; // 用错误码接住设备路径问题，而不是让异常打断启动。
    const auto device = std::filesystem::canonical(config.device, path_error); // 解析符号链接，让同一设备的别名用同一把默认锁。
    if (path_error) { // 路径不存在或无法解析时就不能打开这个串口。
        error = config.device + ": " + path_error.message(); // 保留用户填的路径，便于定位接线对应的设备名。
        return false; // 路径尚未确定，不占任何串口资源。
    }
    const std::string lock_path = config.lock_path.empty() ? device.string() + ".lock" : config.lock_path; // 未指定时在实际设备路径后加 .lock。
    if (!lock_.Init(lock_path, error)) { // 先拿系统级互斥锁，避免开重了两个进程都抢飞控串口。
        return false; // 拿不到锁就不碰设备；错误已包含锁路径。
    }
    fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC); // 双向打开，不把飞控口当控制终端；没数据不等，exec 后不带走句柄。
    termios options{}; // 保存随后要调给这个串口的终端参数。
    if (fd_ >= 0 && tcgetattr(fd_, &options) == 0) { // 先取设备当前配置，再改本链路需要的选项。
        // 类似 CubeMX 配 8N1 时选 8 位数据、无校验；这里沿用设备原有的停止位设置。
        // 原始模式还关掉回显和把 0x0D 改成 0x0A 等终端处理，避免 MAVLink 二进制包被改坏。
        cfmakeraw(&options);
        options.c_cflag &= ~CRTSCTS; // 飞控链路不靠 RTS/CTS 两根额外的线控制收发。
        options.c_cflag |= CLOCAL | CREAD; // 不依赖调制解调器信号，并打开串口接收。
        if (cfsetispeed(&options, baud) == 0 && cfsetospeed(&options, baud) == 0 && // 收发两端使用同一波特率。
            tcsetattr(fd_, TCSANOW, &options) == 0) { // 立即应用参数，不等旧的发送队列排空。
            return true; // 锁、设备句柄和串口配置都就绪，上层可以开始收发。
        }
    }
    error = config.device + ": " + std::strerror(errno); // 在清理前取走刚才打开或配置失败的系统原因。
    DeInit(); // 打开到一半也要释放资源，让下一次初始化能重试。
    return false; // 不把未配好的串口交给上层。
}

/* ===================== 不等待的串口接收 ===================== */

int SerialInstance::PollRead(uint8_t* data, std::size_t capacity) {
    if (fd_ < 0) { // 还没有可用的 UART 句柄。
        return -1; // 这是串口不可用，不是暂时没数据。
    }
    pollfd port{fd_, POLLIN, 0}; // 只询问这个串口是否可读，结果放进 revents。
    const int result = poll(&port, 1, 0); // 像检查 RXNE，0 ms 等待，有没有数据都立即回来。
    if (result < 0) { // 没能取得当前串口状态。
        return errno == EINTR ? 0 : -1; // 信号打断就留给下一轮；其他错误交给上层处理。
    }
    if (port.revents & (POLLERR | POLLHUP | POLLNVAL)) { // 设备报错、断开或句柄已经不能用了。
        return -1; // 即使同时收到可读事件，也先报告设备异常。
    }
    if (!(port.revents & POLLIN)) { // 这次查询没有发现可取的字节。
        return 0; // 让主循环去做别的事，不等下一次串口接收。
    }
    const auto count = read(fd_, data, capacity); // O_NONBLOCK 保证即使可读状态变了，也不在这里死等。
    if (count < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) { // 信号打断或真正读时已经没有数据。
        return 0; // 这几种情况都可以在下一轮照常再读。
    }
    return count > 0 ? static_cast<int>(count) : -1; // 上层按实读长度解包；read 返回 0 或其他错误都按链路异常处理。
}

/* ===================== 有期限的串口帧写入 ===================== */

bool SerialInstance::WriteAll(const uint8_t* data, std::size_t size) {
    using Clock = std::chrono::steady_clock; // 像用 DWT 量间隔，系统校时不会让发送等待预算突变。
    const auto deadline = Clock::now() + std::chrono::milliseconds(4); // 队列暂不可写时，按从调用开始计算的 4 ms 期限重试。
    while (fd_ >= 0 && size != 0) { // 还有字节且串口在打开状态，继续提交帧的剩余部分。
        const auto written = write(fd_, data, size); // 非阻塞提交；内核发送队列可能只能接收一部分。
        if (written > 0) { // 先消化这次已被内核接收的字节。
            data += written; // 下次从未发送的字节开始，不能重复写帧头。
            size -= static_cast<std::size_t>(written); // 以后只尝试提交帧尾剩下的长度，单位字节。
            continue; // 队列刚才还能接收，直接试着接着写，不主动等。
        }
        if (written < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) { // 排除可重试的信号打断和队列暂满。
            break; // 真正的发送错误直接走清理，不再尝试补帧。
        }
        if (Clock::now() >= deadline) { // 写不动时先看这帧的等待时间是否已经用完。
            break; // 不让一个卡住的串口持续拖住主循环。
        }
        pollfd port{fd_, POLLOUT, 0}; // 类似等 TXE，但这里看的是内核发送队列有没有空间。
        if (poll(&port, 1, 1) < 0 && errno != EINTR) { // 每次最多请求等 1 ms；被信号打断仍可重试 write。
            break; // 等待系统调用本身报错，只能放弃这一帧。
        }
    }
    if (size == 0) { // 每个字节都进了内核队列；空帧也没有待提交的数据。
        return true; // 表示已经交给系统，不表示最后一个停止位已经发出。
    }
    DeInit(); // 已经上总线的半帧收不回来；关闭串口，不在本次失败的链路上继续发下一帧。
    return false; // 上层知道本帧没有完整提交。
}

void SerialInstance::DeInit() {
    if (fd_ >= 0) { // 只归还实际打开过的句柄。
        close(fd_); // 让内核关闭这个串口连接。
        fd_ = -1; // 后续读写会认出串口已关闭，析构时也不会再关一次。
    }
    lock_.DeInit(); // 设备关好后再让其他进程拿锁打开它。
}

}
