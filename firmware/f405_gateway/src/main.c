// SPDX-License-Identifier: MIT
//
// STM32F405 网关主循环：50 Hz；>40 ms 无下行则安全停。
// Host 联编：-DF405_HOST_SIM 跑若干 tick 后退出。
// 真机：接 Cube 启动代码，或在 USER CODE 中调用 gateway_init/tick。

#include "board_hal.h"
#include "gateway.h"

#ifdef F405_HOST_SIM
#include <stdio.h>
#endif

int main(void)
{
    if (!board_hal_init()) {
#ifdef F405_HOST_SIM
        /* host 桩总成功 */
#else
        for (;;) {
        }
#endif
    }
    if (!gateway_init()) {
#ifdef F405_HOST_SIM
        return 1;
#else
        for (;;) {
        }
#endif
    }

#ifdef F405_HOST_SIM
    for (int i = 0; i < 5; ++i) {
        gateway_tick();
        board_delay_ms(20);
    }
    printf("f405_gateway host smoke: OK (5 ticks)\n");
    return 0;
#else
    for (;;) {
        const uint32_t t0 = board_millis();
        gateway_tick();
        while ((board_millis() - t0) < 20u) {
            /* busy-wait 凑 50 Hz；可改 TIM 中断 */
        }
    }
#endif
}
