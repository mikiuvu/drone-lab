/**
 * @file bsp_runtime_io.cpp
 * @brief 实现跨进程排他锁和运行日志写入。
 * @note flock 像跨进程的 FreeRTOS 互斥锁；日志尽量不等管道接收方，但普通文件写入仍可能被存储拖慢。
 */
#include "bsp_runtime_io.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace onboard {

/* ===================== 保持文件节点的排他锁 ===================== */

ProcessLock::~ProcessLock() {
    DeInit(); // 对象离开作用域时，进程不再占着这把锁。
}

bool ProcessLock::Init(const std::string& path, std::string& error) {
    DeInit(); // 切换锁文件前先归还原来的锁。
    fd_ = open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0660); // 打开或创建文件，不跟随末尾的符号链接；exec 不继承句柄，创建权限为 0660 再按 umask 扣除。
    if (fd_ < 0 || flock(fd_, LOCK_EX | LOCK_NB) != 0) { // 像 xSemaphoreTake(lock, 0)：要独占，别人占着就立刻失败，不在启动时排队。
        error = path + ": " + std::strerror(errno); // 告诉调用方是哪个锁文件出错、权限不足还是已经被占用。
        DeInit(); // 如果文件打开了但没拿到锁，也把文件句柄还给内核。
        return false; // 没拿到锁不能开始使用对应的串口或主控资源。
    }
    return true; // 别的参与进程在当前句柄关闭之前拿不到同一把排他锁。
}

void ProcessLock::DeInit() {
    if (fd_ >= 0) { // 只清理实际打开过的锁文件。
        close(fd_); // 关句柄就能释放锁；保留锁文件，避免旧进程锁住旧文件而新进程锁住新文件。
        fd_ = -1; // 标记成未打开，下一次清理不会误关被内核复用的句柄。
    }
}

RuntimeLog::~RuntimeLog() {
    DeInit(); // 保证对象销毁后不留下打开的日志文件或改过的标准输出状态。
}

/* ===================== JSONL 输出 ===================== */

bool RuntimeLog::Init(const std::string& path, std::string& error) {
    DeInit(); // 重配日志前先还原前一个输出通道。
    if (path.empty()) { // 配置留空表示不记录日志。
        return true; // 这是正常配置，不是文件打开失败。
    }
    stdout_ = path == "-"; // 和常见 Linux 命令一样，"-" 把输出交给终端或下游管道。
    fd_ = stdout_ ? STDOUT_FILENO // 直接借用进程已有的标准输出，不另开句柄。
                  : open(path.c_str(), O_WRONLY | O_CREAT | O_APPEND | O_NONBLOCK | O_CLOEXEC, 0640); // 写入追加到末尾；打开时不等管道读端，exec 不继承，权限 0640 再应用 umask。
    if (fd_ >= 0 && stdout_) { // 新打开的文件已经带上 O_NONBLOCK，只有借来的标准输出要补设。
        original_flags_ = fcntl(fd_, F_GETFL); // 先记住旧标志，退出时要原样还给调用进程。
        if (original_flags_ < 0 || fcntl(fd_, F_SETFL, original_flags_ | O_NONBLOCK) != 0) { // 保留现有选项并加非阻塞，避免管道满时卡住测距轮询。
            error = path + ": " + std::strerror(errno); // 在后续系统调用改写 errno 前保存原因。
            DeInit(); // 清掉借用状态；如果读到旧标志则尝试恢复，不关标准输出。
            return false; // 未能按要求配置日志通道。
        }
    }
    if (fd_ < 0) { // 日志文件未能打开或创建。
        error = path + ": " + std::strerror(errno); // 把路径和系统原因一起交给上层。
        return false; // 不把无效句柄留给写入路径使用。
    }
    return true; // 日志输出已配置好，可以接收格式化后的文本行。
}

void RuntimeLog::Write(std::string_view line) {
    if (fd_ >= 0 && line.size() <= 4096) { // 关闭日志时不写；单条最多 4096 字节，对应 Linux 管道的 PIPE_BUF。
        const auto written = write(fd_, line.data(), line.size()); // 一次提交原文本；string_view 只借用外部缓冲区，不复制也不附加换行。
        (void)written; // 写失败或落下半行也不重试，以免日志挤占传感器轮询的时间。
    }
}

void RuntimeLog::DeInit() {
    if (fd_ >= 0) { // 没有打开输出时跳过文件操作。
        if (stdout_) { // 标准输出属于整个进程，不能当成本实例的文件关闭。
            if (original_flags_ >= 0) { // 成功读过旧标志才有可以恢复的值。
                fcntl(fd_, F_SETFL, original_flags_); // 把标准输出恢复到日志启用前的状态。
            }
        } else { // 文件由当前实例打开，当前实例负责关闭。
            close(fd_); // 释放本次使用的日志文件句柄。
        }
        fd_ = -1; // 日志已经停用，下一次 Write 不再使用旧通道。
    }
    original_flags_ = -1; // 丢弃旧通道的设置，不能拿来恢复下一次输出。
    stdout_ = false; // 清掉借用记录，下次打开时重新判定归谁所有。
}

}
