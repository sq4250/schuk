#ifndef _ALGO_PILOT_PILOT_H_
#define _ALGO_PILOT_PILOT_H_

typedef struct
{
    float hover_duty;
    float disarm_duty;
} pilot_config_t;

void pilot_init(void);
void pilot_control_loop(void);
void pilot_set_hover_duty(float hover_duty);
float pilot_get_hover_duty(void);

#endif

