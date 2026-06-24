#include "hal_flow.h"
#include "zf_driver_delay.h"
#include <string.h>

/* ── 寄存器地址 ── */
#define REG_PRODUCT_ID         0x00
#define REG_MOTION             0x02
#define REG_DELTA_X_L          0x03
#define REG_DELTA_X_H          0x04
#define REG_DELTA_Y_L          0x05
#define REG_DELTA_Y_H          0x06
#define REG_SQUAL              0x07
#define REG_INVERSE_PRODUCT_ID 0x5F
#define REG_POWER_UP_RESET     0x3A
#define REG_REVISION_ID        0x01

#define PRODUCT_ID      0x49
#define INVERSE_PID     0xB6
#define PMW3901_TIMEOUT 0xFF

/* ── SPI 模式 ── */
#define PMW3901_SPI_MODE  SPI_MODE3
#define PMW3901_SPI_SPEED (2 * 1000 * 1000)

/* ── 时序常量 (us) ── */
#define TSRAD_US         35
#define TSRW_US          20
#define TS_SETUP_US      1
#define TSCLK_NCS_WR_US  35

/* ── 上电初始化序列 {寄存器, 值} ── */
static const uint8 init_seq[][2] = {
    {0x7F,0x00},{0x61,0xAD},{0x7F,0x03},{0x40,0x00},{0x7F,0x05},{0x41,0xB3},{0x43,0xF1},
    {0x45,0x14},{0x5B,0x32},{0x5F,0x34},{0x7B,0x08},{0x7F,0x06},{0x44,0x1B},{0x40,0xBF},
    {0x4E,0x3F},{0x7F,0x08},{0x65,0x20},{0x6A,0x18},{0x7F,0x09},{0x4F,0xAF},{0x5F,0x40},
    {0x48,0x80},{0x49,0x80},{0x57,0x77},{0x60,0x78},{0x61,0x78},{0x62,0x08},{0x63,0x50},
    {0x7F,0x0A},{0x45,0x60},{0x7F,0x00},{0x4D,0x11},{0x55,0x80},{0x74,0x1F},{0x75,0x1F},
    {0x4A,0x78},{0x4B,0x78},{0x44,0x08},{0x45,0x50},{0x64,0xFF},{0x65,0x1F},{0x7F,0x14},
    {0x65,0x60},{0x66,0x08},{0x63,0x78},{0x7F,0x15},{0x48,0x58},{0x7F,0x07},{0x41,0x0D},
    {0x43,0x14},{0x4B,0x0E},{0x45,0x0F},{0x44,0x42},{0x4C,0x80},{0x7F,0x10},{0x5B,0x02},
    {0x7F,0x07},{0x40,0x41},{0x70,0x00},{0x32,0x44},{0x7F,0x07},{0x40,0x40},{0x7F,0x06},
    {0x62,0xF0},{0x63,0x00},{0x7F,0x0D},{0x48,0xC0},{0x6F,0xD5},{0x7F,0x00},{0x5B,0xA0},
    {0x4E,0xA8},{0x5A,0x50},{0x40,0x80},
};

/* ── 内部单例 ── */
typedef struct {
    spi_index_enum    spi;
    gpio_pin_enum     cs;
    uint8             ok;
    int16             dx, dy;
    int32             total_x, total_y;
    uint8             squal;
    uint8             fresh;
} pmw3901_t;

static pmw3901_t s_flow;

/* ── SPI 底层操作 ── */
static inline void cs_set(const pmw3901_t *s, uint8 lv)
{
    lv ? gpio_high(s->cs) : gpio_low(s->cs);
}

static void reg_write(const pmw3901_t *s, uint8 reg, uint8 val)
{
    cs_set(s, 0);
    system_delay_us(TS_SETUP_US);
    spi_write_8bit(s->spi, reg | 0x80);
    spi_write_8bit(s->spi, val);
    system_delay_us(TSCLK_NCS_WR_US);
    cs_set(s, 1);
    system_delay_us(TSRW_US);
}

static uint8 reg_read(const pmw3901_t *s, uint8 reg)
{
    uint8 v;
    cs_set(s, 0);
    system_delay_us(TS_SETUP_US);
    spi_write_8bit(s->spi, reg & 0x7F);
    system_delay_us(TSRAD_US);
    v = spi_read_8bit(s->spi);
    system_delay_us(TS_SETUP_US);
    cs_set(s, 1);
    system_delay_us(TSRW_US);
    return v;
}

/* ── 自检 ── */
static uint8 self_check(const pmw3901_t *s)
{
    uint16 n = 0;
    uint8 pid, inv;
    do {
        if (++n > PMW3901_TIMEOUT) return 1;
        pid = reg_read(s, REG_PRODUCT_ID);
        inv = reg_read(s, REG_INVERSE_PRODUCT_ID);
        system_delay_ms(1);
    } while (pid != PRODUCT_ID || inv != INVERSE_PID);
    return 0;
}

/* ── 读一次测量 ── */
static void snapshot(pmw3901_t *s)
{
    uint8 xl, xh, yl, yh;
    if (!s || s->ok != 1) return;

    reg_write(s, 0x7F, 0x00);
    reg_read(s, REG_MOTION);

    xl = reg_read(s, REG_DELTA_X_L);
    xh = reg_read(s, REG_DELTA_X_H);
    yl = reg_read(s, REG_DELTA_Y_L);
    yh = reg_read(s, REG_DELTA_Y_H);

    s->dx = (int16)((xh << 8) | xl);
    s->dy = (int16)((yh << 8) | yl);
    s->total_x += s->dx;
    s->total_y += s->dy;
    s->squal = reg_read(s, REG_SQUAL);
    s->fresh = 1;
}

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void hal_flow_init(spi_index_enum    spi,
                   spi_clk_pin_enum  sck,
                   spi_mosi_pin_enum mosi,
                   spi_miso_pin_enum miso,
                   gpio_pin_enum     cs)
{
    pmw3901_t *s = &s_flow;
    memset(s, 0, sizeof(*s));
    s->spi = spi;
    s->cs  = cs;

    system_delay_ms(50);
    spi_init(spi, PMW3901_SPI_MODE, PMW3901_SPI_SPEED, sck, mosi, miso, SPI_CS_NULL);
    gpio_init(cs, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    system_delay_ms(50);

    reg_write(s, REG_POWER_UP_RESET, 0x5A);
    system_delay_ms(50);

    if (self_check(s)) { s->ok = 2; return; }

    reg_read(s, REG_REVISION_ID);

    for (uint32 i = 0; i < sizeof(init_seq) / sizeof(init_seq[0]); i++) {
        reg_write(s, init_seq[i][0], init_seq[i][1]);
        system_delay_us(10);
        if (init_seq[i][0] == 0x70 && init_seq[i][1] == 0x00)
            system_delay_ms(100);
    }

    reg_write(s, 0x7F, 0x00);
    reg_read(s, REG_MOTION);
    reg_read(s, REG_DELTA_X_L);
    reg_read(s, REG_DELTA_X_H);
    reg_read(s, REG_DELTA_Y_L);
    reg_read(s, REG_DELTA_Y_H);

    s->ok = 1;
}

void hal_flow_update(void)
{
    if (s_flow.ok != 1) return;
    snapshot(&s_flow);
}

flow_data_t hal_flow_read(void)
{
    flow_data_t d = {0};
    if (s_flow.ok != 1) return d;

    d.dx       = s_flow.dx;
    d.dy       = s_flow.dy;
    d.total_x  = s_flow.total_x;
    d.total_y  = s_flow.total_y;
    d.squal    = s_flow.squal;
    d.fresh    = s_flow.fresh;
    d.ok       = s_flow.ok;
    s_flow.fresh = 0;
    return d;
}

void hal_flow_reset_total(void)
{
    s_flow.total_x = 0;
    s_flow.total_y = 0;
}
