#include "hal_tof.h"
#include "config.h"
#include "platform.h"
#include "vl53lmz_api.h"
#include "zf_driver_soft_iic.h"
#include "zf_driver_gpio.h"
#include "zf_driver_delay.h"
#include "zf_common_headfile.h"

/* ── 全局 poll flag (cm7_0_isr.c / main_cm7_0.c 引用) ── */
volatile uint8 tof_poll_req;

/* ── 软 I2C 句柄 ── */
static soft_iic_info_struct s_iic;

/* ── VL53LMZ ULD 对象 ── */
static VL53LMZ_Configuration s_dev;
static VL53LMZ_ResultsData   s_results;

/* ── 原始帧缓存 (main ↔ ISR 共享, SeqLock: 写者s_seq++, 读者seq1→拷贝→seq2) ── */
static volatile int16  s_dist[TOF_ZONES];
static volatile uint8  s_status[TOF_ZONES];
static volatile uint32 s_seq;
static          uint32 s_last_seq;
static          bool   s_init;

/* ═══════════════════════════════════════════════════════
 *  平台层: ST ULD 要求的 6 个函数
 * ═══════════════════════════════════════════════════════ */

static void sync_addr(const VL53LMZ_Platform *p)
{
    s_iic.addr = (uint8)(p->address >> 1);
}

uint8 RdByte(VL53LMZ_Platform *p, uint16 reg, uint8 *val)
{
    uint8 w[2] = {(uint8)(reg >> 8), (uint8)(reg & 0xFF)};
    sync_addr(p);
    soft_iic_transfer_8bit_array(&s_iic, w, 2, val, 1);
    return 0;
}

uint8 WrByte(VL53LMZ_Platform *p, uint16 reg, uint8 val)
{
    uint8 w[3] = {(uint8)(reg >> 8), (uint8)(reg & 0xFF), val};
    sync_addr(p);
    soft_iic_write_8bit_array(&s_iic, w, 3);
    return 0;
}

uint8 WrMulti(VL53LMZ_Platform *p, uint16 reg, uint8 *data, uint32 size)
{
    sync_addr(p);
    soft_iic_write_16bit_reg_8bit_array(&s_iic, reg, data, size);
    return 0;
}

uint8 RdMulti(VL53LMZ_Platform *p, uint16 reg, uint8 *data, uint32 size)
{
    uint8 w[2] = {(uint8)(reg >> 8), (uint8)(reg & 0xFF)};
    sync_addr(p);
    soft_iic_transfer_8bit_array(&s_iic, w, 2, data, size);
    return 0;
}

void SwapBuffer(uint8 *buf, uint16 size)
{
    for (uint32 i = 0; (i + 3U) < size; i += 4U) {
        uint8 t0 = buf[i], t1 = buf[i + 1U];
        buf[i]     = buf[i + 3U];
        buf[i + 3U] = t0;
        buf[i + 1U] = buf[i + 2U];
        buf[i + 2U] = t1;
    }
}

uint8 WaitMs(VL53LMZ_Platform *p, uint32 ms)
{
    (void)p;
    system_delay_ms((uint32)ms);
    return 0;
}

/* ═══════════════════════════════════════════════════════
 *  hal_tof_init: GPIO + 软 I2C + VL53LMZ 完整初始化
 * ═══════════════════════════════════════════════════════ */

void hal_tof_init(void)
{
    if (s_init) return;

    /* 1. GPIO */
    gpio_init(HW_TOF_XSHUT, GPO, GPIO_LOW, GPO_PUSH_PULL);
    soft_iic_init(&s_iic, VL53LMZ_DEFAULT_I2C_ADDRESS >> 1,
                  HW_TOF_I2C_DELAY, HW_TOF_I2C_SCL, HW_TOF_I2C_SDA);

    system_delay_ms(10);
    gpio_high(HW_TOF_XSHUT);
    system_delay_ms(100);

    /* 2. 检测传感器 */
    s_dev.platform.address = VL53LMZ_DEFAULT_I2C_ADDRESS;
    uint8 alive = 0;
    if (vl53lmz_is_alive(&s_dev, &alive) || !alive) return;

    /* 3. 初始化 (固件下载, ~数秒) */
    if (vl53lmz_init(&s_dev) != VL53LMZ_STATUS_OK) return;

    /* 4. 4x4 @ 60Hz */
    vl53lmz_set_resolution(&s_dev, VL53LMZ_RESOLUTION_4X4);
    vl53lmz_set_ranging_frequency_hz(&s_dev, 60);
    vl53lmz_set_sharpener_percent(&s_dev, 15);
    vl53lmz_set_target_order(&s_dev, VL53LMZ_TARGET_ORDER_STRONGEST);

    /* 5. 启动测距 */
    vl53lmz_create_output_config(&s_dev);
    vl53lmz_send_output_config_and_start(&s_dev);

    s_seq      = 0;
    s_last_seq = 0;
    s_init     = true;
}

/* ═══════════════════════════════════════════════════════
 *  hal_tof_callback: I2C 轮询 → 原始数据缓存
 *  主循环调用, 50Hz
 * ═══════════════════════════════════════════════════════ */

void hal_tof_callback(void)
{
    uint8 ready = 0;
    if (vl53lmz_check_data_ready(&s_dev, &ready) != VL53LMZ_STATUS_OK
        || !ready) return;

    if (vl53lmz_get_ranging_data(&s_dev, &s_results) != VL53LMZ_STATUS_OK)
        return;

    /* 纯数据搬运: VL53LMZ → s_dist/s_status */
    for (uint8 i = 0; i < TOF_ZONES; i++) {
        s_dist[i]   = s_results.distance_mm[i];
        s_status[i] = s_results.target_status[i];
    }
    s_seq++;
}

/* ═══════════════════════════════════════════════════════
 *  hal_tof_read: 读取原始 zone 数据 (ISR 安全, 微秒级)
 *  不做任何处理: 不投影、不滤波、不融合
 * ═══════════════════════════════════════════════════════ */

void hal_tof_read(tof_data_t *out)
{
    /* SeqLock: seq1→拷贝→seq2, 不等则重试 (不spin, 防ISR死锁) */
    uint32 seq1, seq2;
    uint8  retry;
    for (retry = 0; retry < 4; retry++) {
        seq1 = s_seq;
        for (uint8 i = 0; i < TOF_ZONES; i++) {
            out->dist_mm[i] = s_dist[i];
            out->status[i]  = s_status[i];
        }
        seq2 = s_seq;
        if (seq1 == seq2) break;
    }
    out->seq   = seq2;
    out->fresh = (s_last_seq != seq2);
    s_last_seq = seq2;
}
