#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 读取本机单调时间，单位 us；读取失败返回 0。 */
uint64_t monotonic_us(void);

/** @brief 让当前线程休眠指定毫秒数，收到信号时可以提前返回。 */
void sleep_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif
