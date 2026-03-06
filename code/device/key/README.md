# 按键驱动 (Key Driver)

支持**消抖**、**短按/长按**检测，内置 **FIFO 事件队列**，高频按键不丢帧。

---

## 快速配置

在 `key.h` 中修改以下宏：

| 宏                      | 默认值      | 说明                       |
| ----------------------- | ----------- | -------------------------- |
| `KEY_RELEASE_LEVEL`     | `GPIO_HIGH` | 按键释放时的电平           |
| `KEY_MAX_SHOCK_PERIOD`  | `10` ms     | 消抖时长，低于此值视为抖动 |
| `KEY_LONG_PRESS_PERIOD` | `1000` ms   | 长按判断阈值               |
| `KEY_FIFO_SIZE`         | `20`        | 事件队列深度               |

**新增按键**时，需同步在 `key_index_enum` 中添加对应枚举项，并在 `key_init()` 传入对应长度的引脚列表。

---

## API 说明

```c
// 初始化（必须传入扫描周期和按键引脚列表）
void key_init(uint32 period, const uint32 pin_list[KEY_NUMBER]);

// 状态机扫描核心，需周期性调用（推荐 10ms）
void key_scanner(void);

// 从 FIFO 取出一个事件，返回 1 表示成功，0 表示队列为空
uint8 key_check_event(key_index_enum *key, key_state_enum *state);

// 直接获取指定按键的当前状态（读取后自动清除）
key_state_enum key_get_state(key_index_enum key_n);
```

> **推荐使用 `key_check_event`**，它能从队列中逐一取出事件，不会因处理不及时而丢失按键。  
> `key_get_state` 适合逻辑简单、无需感知历史事件的场景。

> 如果你希望像其他外设一样在外部指定引脚，直接 `key_init(my_keys)` 即可。

### 按键状态枚举 `key_state_enum`

| 值                | 含义                         |
| ----------------- | ---------------------------- |
| `KEY_NONE`        | 无事件                       |
| `KEY_SHORT_PRESS` | 短按（松手后触发）           |
| `KEY_LONG_PRESS`  | 长按（持续按压超过阈值触发） |
| `KEY_RELEASE`     | 按键释放                     |

---

## 使用示例

### 典型用法：事件循环（推荐）

```c
#include "key.h"

void app_init(void)
{
    static const uint32 my_keys[KEY_NUMBER] = {P20_6, P20_7, P11_2, P11_3, P13_3};
    key_init(10, my_keys);
}

// 在主循环或定时器中调用
void app_loop(void)
{
    key_scanner(); // 若已在中断中调用，此行可省略

    key_index_enum key_idx;
    key_state_enum key_s;

    while (key_check_event(&key_idx, &key_s))
    {
        if (key_s == KEY_SHORT_PRESS || key_s == KEY_LONG_PRESS)
        {
            switch (key_idx)
            {
                case KEY_1: /* 向上 */ break;
                case KEY_2: /* 向下 */ break;
                case KEY_3: /* 确认 */ break;
                default: break;
            }
        }
    }
}
```

### 简单用法：直接查询状态

```c
// 适合简单场景，不需要处理历史事件
if (key_get_state(KEY_1) == KEY_SHORT_PRESS)
{
    // 处理 KEY_1 短按
}
```

---

## 调用时序

```
系统初始化            主循环 / 定时器中断
     │                      │
key_init(10, my_keys)   key_scanner()  ← 每 10ms 调用一次
                             │
                    key_check_event() ← 取出并处理事件
```
