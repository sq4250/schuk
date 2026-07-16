#include "zf_common_headfile.h"
#include "app/car_master/car_master.h"
#include "hal/uart/hal_uart.h"
#include "hal/ipc_beacon/ipc_beacon.h"
#include "zf_driver_pit.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    /* IPC: 初始化读端 cache */
    ipc_beacon_init();

    /* ⚠️  UART2 TX 跨核共享:
     *    CM7_0: uart_init_ch() 初始化 UART2 硬件 + 注册 RX ISR (car_feed)
     *    CM7_1: uart_ch_bind() 仅设置本核 s_ch[CH_CAR].idx = UART_2
     *    CM7_1 只能 TX, 不能 RX.
     *    如果 CM7_0 未初始化 UART2 就调用 car_send_cmd_action → TX 无输出.
     *    hal_uart.c 的 s_ch[] 是每核私有 BSS: 两核的 s_ch[idx] 独立, 不共享. */
    uart_ch_bind(UART_CH_CAR, UART_2);

    pit_ms_init(PIT_CH10, 50);  /* 20Hz → car_master_update */

    printf("M1\r\n");  /* 诊断: CM7_1 main 完成 */

    while (true) {
        /* CM7_1: 20Hz 车控规划由 PIT_CH10 ISR 驱动 */
    }
}
 