#include "system/log/system_log.h"
#include "key.h"

// 内部状态机定义
typedef enum
{
    FSM_IDLE,
    FSM_DEBOUNCE_PRESS,
    FSM_PRESS,
    FSM_LONG_PRESS,
    FSM_WAIT_RELEASE_SHORT,
    FSM_WAIT_RELEASE_LONG
} key_fsm_enum;

static uint32 scanner_period = 0;              // 扫描周期(ms)
static volatile key_state_enum key_state[KEY_NUMBER]; // 当前按键状态 (供 key_get_state 使用)
static key_fsm_enum key_fsm[KEY_NUMBER];       // 状态机状态
static uint32 key_debounce_timer[KEY_NUMBER];  // 消抖计时器
static uint32 key_press_timer[KEY_NUMBER];     // 按下时长计时器

// FIFO 环形缓冲区
static vuint16 key_event_buffer[KEY_FIFO_SIZE]; // 高8位存key_index，低8位存key_state
static vuint16 key_fifo_head = 0;               // 写指针
static vuint16 key_fifo_tail = 0;               // 读指针

// 按键GPIO列表
static gpio_pin_enum key_pin_list[KEY_NUMBER];

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按键状态扫描
// 参数说明     void
// 返回参数     void
// 使用示例     key_scanner();
// 备注信息     周期性调用 (推荐 10ms)
//-------------------------------------------------------------------------------------------------------------------
void key_scanner(void)
{
    uint8 i;
    uint8 current_level;
    uint32 debounce_cycles;
    uint32 long_press_cycles;

    // 参数检查
    if (scanner_period == 0)
        return;

    // 计算阈值
    debounce_cycles = KEY_MAX_SHOCK_PERIOD / scanner_period;
    long_press_cycles = KEY_LONG_PRESS_PERIOD / scanner_period;

    // 避免除0或过小
    if (debounce_cycles == 0)
        debounce_cycles = 1;

    for (i = 0; i < KEY_NUMBER; i++)
    {
        current_level = gpio_get_level(key_pin_list[i]);

        switch (key_fsm[i])
        {
        case FSM_IDLE:
            if (current_level != KEY_RELEASE_LEVEL)
            {
                key_fsm[i] = FSM_DEBOUNCE_PRESS;
                key_debounce_timer[i] = 0;
            }
            break;

        case FSM_DEBOUNCE_PRESS:
            if (current_level == KEY_RELEASE_LEVEL)
            {
                // 抖动 -> 回到空闲
                key_fsm[i] = FSM_IDLE;
            }
            else
            {
                key_debounce_timer[i]++;
                if (key_debounce_timer[i] >= debounce_cycles)
                {
                    // 消抖通过 -> 进入按下状态
                    key_fsm[i] = FSM_PRESS;
                    key_press_timer[i] = key_debounce_timer[i]; // 继承已过时间
                }
            }
            break;

        case FSM_PRESS:
            key_press_timer[i]++;
            if (current_level == KEY_RELEASE_LEVEL)
            {
                // 疑似释放 -> 等待确认
                key_fsm[i] = FSM_WAIT_RELEASE_SHORT;
                key_debounce_timer[i] = 0;
            }
            else
            {
                // 检查长按
                if (key_press_timer[i] >= long_press_cycles)
                {
                    key_fsm[i] = FSM_LONG_PRESS;
                    key_state[i] = KEY_LONG_PRESS; // 更新瞬时状态

                    // 压入 FIFO (长按事件)
                    uint16 next_head = (key_fifo_head + 1) % KEY_FIFO_SIZE;
                    if (next_head != key_fifo_tail)
                    {
                        key_event_buffer[key_fifo_head] = (i << 8) | KEY_LONG_PRESS;
                        key_fifo_head = next_head;
                    }
                }
            }
            break;

        case FSM_LONG_PRESS:
            if (current_level == KEY_RELEASE_LEVEL)
            {
                // 长按释放 -> 等待确认
                key_fsm[i] = FSM_WAIT_RELEASE_LONG;
                key_debounce_timer[i] = 0;
            }
            else
            {
                // 持续保持长按状态
                key_state[i] = KEY_LONG_PRESS;
            }
            break;

        case FSM_WAIT_RELEASE_SHORT:
            if (current_level != KEY_RELEASE_LEVEL)
            {
                // 抖动 -> 回到按下
                key_fsm[i] = FSM_PRESS;
                key_press_timer[i] += key_debounce_timer[i];
            }
            else
            {
                key_debounce_timer[i]++;
                if (key_debounce_timer[i] >= debounce_cycles)
                {
                    // 确认释放 -> 触发短按事件
                    key_fsm[i] = FSM_IDLE;
                    key_state[i] = KEY_SHORT_PRESS;

                    // 压入 FIFO (短按事件)
                    uint16 next_head = (key_fifo_head + 1) % KEY_FIFO_SIZE;
                    if (next_head != key_fifo_tail)
                    {
                        key_event_buffer[key_fifo_head] = (i << 8) | KEY_SHORT_PRESS;
                        key_fifo_head = next_head;
                    }
                }
            }
            break;

        case FSM_WAIT_RELEASE_LONG:
            if (current_level != KEY_RELEASE_LEVEL)
            {
                // 抖动 -> 回到长按
                key_fsm[i] = FSM_LONG_PRESS;
            }
            else
            {
                key_debounce_timer[i]++;
                if (key_debounce_timer[i] >= debounce_cycles)
                {
                    // 确认释放 -> 触发释放事件
                    key_fsm[i] = FSM_IDLE;
                    key_state[i] = KEY_RELEASE;

                    // 压入 FIFO (释放事件)
                    uint16 next_head = (key_fifo_head + 1) % KEY_FIFO_SIZE;
                    if (next_head != key_fifo_tail)
                    {
                        key_event_buffer[key_fifo_head] = (i << 8) | KEY_RELEASE;
                        key_fifo_head = next_head;
                    }
                }
            }
            break;
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取按键瞬时状态(读取后自动清除)
// 参数说明     key_idx         按键索引
// 返回参数     key_state_enum  按键状态
//-------------------------------------------------------------------------------------------------------------------
key_state_enum key_get_state(key_index_enum key_idx)
{
    key_state_enum state = key_state[key_idx];
    if (state != KEY_NONE)
    {
        key_state[key_idx] = KEY_NONE;
    }
    return state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     检查按键事件 (FIFO)
// 参数说明     *key            返回的按键索引
// 参数说明     *state          返回的事件类型
// 返回参数     uint8            1=有事件, 0=无事件
//-------------------------------------------------------------------------------------------------------------------
uint8 key_check_event(key_index_enum *key, key_state_enum *state)
{
    if (key_fifo_head == key_fifo_tail)
    {
        return 0; // FIFO 空
    }

    uint16 data = key_event_buffer[key_fifo_tail];
    key_fifo_tail = (key_fifo_tail + 1) % KEY_FIFO_SIZE;

    *key = (key_index_enum)(data >> 8);
    *state = (key_state_enum)(data & 0xFF);

    return 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     按键初始化
// 参数说明     period          扫描周期(ms)
// 参数说明     pin_list        按键引脚列表(必须传入)
//-------------------------------------------------------------------------------------------------------------------
void key_init(uint32 period, const gpio_pin_enum pin_list[KEY_NUMBER])
{
    uint8 i;
    zf_assert(period > 0);
    zf_assert(pin_list != NULL);

    scanner_period = period;

    // 复位 FIFO
    key_fifo_head = 0;
    key_fifo_tail = 0;

    for (i = 0; i < KEY_NUMBER; i++)
    {
        key_pin_list[i] = pin_list[i];
        gpio_init(key_pin_list[i], GPI, GPIO_HIGH, GPI_PULL_UP);

        // 状态复位
        key_state[i] = KEY_NONE;
        key_fsm[i] = FSM_IDLE;
        key_debounce_timer[i] = 0;
        key_press_timer[i] = 0;
    }
}
