#include "beep.h"
#include "zf_driver_delay.h"

beep_obj_t beep_init(gpio_pin_enum pin)
{
    beep_obj_t beep;
    beep.pin = pin;
    gpio_init(beep.pin, GPO, 0, GPO_PUSH_PULL); // 初始化为推挽输出，默认关闭
    return beep;
}

void beep_on(beep_obj_t *beep)
{
    gpio_high(beep->pin);
}

void beep_off(beep_obj_t *beep)
{
    gpio_low(beep->pin);
}

void beep_keep(beep_obj_t *beep, vuint32 ms)
{
    beep_on(beep);
    system_delay_ms(ms);
    beep_off(beep);
}
void beep_toggle(beep_obj_t *beep)
{
    gpio_toggle_level(beep->pin);
}