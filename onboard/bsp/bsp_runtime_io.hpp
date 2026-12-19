/**
 * @file bsp_runtime_io.hpp
 * @brief 机载进程与串口使用的排他锁，以及运行记录输出。
 * @note 像把 FreeRTOS 互斥锁扩展到不同 Linux 进程之间；日志则交给文件或标准输出，不走飞控串口。
 */
#pragma once

#include <string>
#include <string_view>

namespace onboard { // 让机载 BSP 的名字和其他库的类型分开。

/* ===================== 实例锁与运行日志 ===================== */

/**
 * @brief 给共用同一个锁文件的进程提供互斥，防止串口或主程序重复占用。
 * @note 内核按文件节点加锁；关句柄就能放锁，不能趁有人用锁时删除再重建文件。
 */
class ProcessLock {
public:
    /** @brief 创建尚未持锁的对象。 */
    ProcessLock() = default;
    /** @brief 对象销毁时自动归还锁。 */
    ~ProcessLock();
    /** @brief 不允许复制锁的所有权。 */
    ProcessLock(const ProcessLock&) = delete;
    /** @brief 不允许用另一个对象覆盖当前持有的锁。 */
    ProcessLock& operator=(const ProcessLock&) = delete;

    /**
     * @brief 打开或创建锁文件，立即尝试拿排他锁。
     * @param path 与其他参与互斥的进程共用的锁文件路径。
     * @param error 失败时输出路径和系统原因。
     * @return 拿到锁为 true；打开失败或已被占用为 false，不排队等待。
     */
    bool Init(const std::string& path, std::string& error);
    /** @brief 关掉持锁句柄，不删除锁文件；可重复调用。 */
    void DeInit();

private:
    int fd_{-1}; ///< 持有排他锁的文件句柄；-1 表示没有打开锁文件。
};

/**
 * @brief 把上层排好的一行 JSON 追加到日志文件或写入标准输出。
 * @note 每行只写一次；如果接收方来不及读，允许丢失或只写进一部分，不在轮询里补写。
 */
class RuntimeLog {
public:
    /** @brief 创建尚未启用日志的对象。 */
    RuntimeLog() = default;
    /** @brief 对象销毁时关闭自有文件，或恢复借用的标准输出。 */
    ~RuntimeLog();
    /** @brief 禁止复制，避免两个对象重复关闭文件或恢复同一个标准输出。 */
    RuntimeLog(const RuntimeLog&) = delete;
    /** @brief 禁止用复制赋值跳过当前日志通道的清理。 */
    RuntimeLog& operator=(const RuntimeLog&) = delete;

    /**
     * @brief 配置日志的去向，并尝试启用非阻塞写入。
     * @param path 普通路径追加到文件；空字符串禁用日志；"-" 使用标准输出。
     * @param error 失败时输出路径和系统原因。
     * @return 配置成功或禁用日志为 true，配置失败为 false。
     */
    bool Init(const std::string& path, std::string& error);
    /**
     * @brief 提交一行已编码的 JSONL；最多 4096 字节，过长或禁用日志时跳过。
     * @param line 调用方保管的文本视图；换行由调用方提供，函数不缓存它。
     */
    void Write(std::string_view line);
    /** @brief 关闭自有日志文件；借用标准输出时只恢复原状态，不关标准输出。 */
    void DeInit();

private:
    int fd_{-1};             ///< 日志文件或标准输出的整数句柄；-1 表示不写日志。
    int original_flags_{-1};///< 切换非阻塞前记下的标准输出状态；-1 表示没读到原状态。
    bool stdout_{false};    ///< 为 true 时借用进程的标准输出，清理时不关闭它。
};

}
