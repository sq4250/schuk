# 蜂鸣器驱动 (Beep Driver)

GPIO 驱动蜂鸣器，支持开/关/翻转/持续鸣响。

---

## API 说明

```c
// 初始化，传入控制引脚，返回蜂鸣器对象
beep_obj_t beep_init(gpio_pin_enum pin);

void beep_on(beep_obj_t *beep);               // 开启
void beep_off(beep_obj_t *beep);              // 关闭
void beep_toggle(beep_obj_t *beep);           // 翻转状态
void beep_keep(beep_obj_t *beep, uint32 ms);  // 鸣响指定毫秒后自动关闭（阻塞）
```

> `beep_keep` 内部使用 `system_delay_ms`，会阻塞当前任务，请勿在中断中调用。

---

## 使用示例

```c
#include "beep.h"

// 初始化
beep_obj_t buzzer = beep_init(P15_0);

// 短鸣 100ms（初始化完成提示音）
beep_keep(&buzzer, 100);

// 手动控制
beep_on(&buzzer);
system_delay_ms(500);
beep_off(&buzzer);

// 翻转（用于周期性闪鸣）
beep_toggle(&buzzer);
```
