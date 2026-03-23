#ifndef _ALGO_PID_H_
#define _ALGO_PID_H_

#include "zf_common_typedef.h"

/******************************************************************************
 * PID参数配置结构体
 * 包含调试参数与限幅设置
 ******************************************************************************/
typedef struct
{
    volatile float kp;
    volatile float ki;
    volatile float kd;

    // 限幅参数
    volatile float output_max;               // 输出限幅
    volatile float integrate_max;            // 积分限幅
    volatile float integrate_separation_err; // 积分分离阈值
    volatile float err_max;                  // 误差限幅

    // 功能标志位
    vuint8 output_limit_flag;
    vuint8 integrate_flag;                   // 积分累加标志，0表示完全关闭积分项，1表示正常积分
    vuint8 integrate_limit_flag;
    vuint8 integrate_separation_flag;
    vuint8 err_limit_flag;
    vuint8 loop_enabled;

    // 极性: 1.0 或 -1.0
    volatile float polarity;

    // 执行周期 (ms)
    // 用于分频控制与积分项dt计算
    vint32 period;

} pid_param_t;

/******************************************************************************
 * PID主运行时结构体
 * 包含运行时状态、输出值及内部私有参数
 ******************************************************************************/
typedef struct
{
    // 无需在外部管理config指针，避免悬空指针引发硬错误，
    // 随时可用专用函数修改该结构体以动态调参。
    pid_param_t param;

    // 运行误差
    float error;
    float last_error;
    float pre_last_error;

    // 积分累加
    float integrate;

    // 各项独立输出 - 暴露中间变量，便于通过上位机观察和分析哪一部分输出异常
    float p_out;
    float i_out;
    float d_out;

    // 最终总输出值
    float output;
    float last_output;
} pid_t;

/******************************************************************************
 * API 接口
 ******************************************************************************/

/**
 * @brief 初始化PID控制器
 * @param pid 状态结构体指针
 * @param param 配置结构体指针（直接进行值拷贝），传NULL则全清零
 */
void pid_init(volatile pid_t *pid, const pid_param_t *param);

/**
 * @brief 在线修改 PID 三项参数，不改变历史积分与误差
 */
void pid_tune(volatile pid_t *pid, float kp, float ki, float kd);

/**
 * @brief 动态调节限幅参数
 *        非 0 限幅值表示启用对应限幅，0 表示关闭对应限幅。
 */
void pid_set_limits(volatile pid_t *pid, float output_max, float integrate_max, float err_max);

/**
 * @brief 复位PID内部状态 (清空历史误差、积分等)
 */
void pid_reset(volatile pid_t *pid);

/**
 * @brief PID核心计算函数
 *        完全解耦了PID运算与输入数据获取、滤波的逻辑。
 *        外部先计算 err = expect - feedback 或相应变体，进行低通/滑窗等滤波后，
 *        再传入此函数进行最终计算。
 *
 * @param pid 状态结构体指针
 * @param err 当前误差 (可以是被滤波处理后的)
 * @param d_err 当前误差微分 (可以是被滤波处理后的)
 * @return 控制输出
 */
float pid_calculate(volatile pid_t *pid, float err, float d_err);

/**
 * @brief 抗积分饱和（Anti-Windup）
 *        当PID输出接近限幅值时，自动关闭积分累加，防止积分项继续增大导致系统响应迟缓。
 *        通常在每次调用 pid_calculate() 后立即调用此函数。
 *
 * @param pid 状态结构体指针
 *
 * @note 工作原理：
 *       - 当输出绝对值 < 限幅值的99%时，允许积分（integrate_flag = 1）
 *       - 当输出绝对值 >= 限幅值的99%时，禁止积分（integrate_flag = 0）
 *       - 仅在启用输出限幅（output_limit_flag = 1）时生效
 */
void pid_anti_windup(volatile pid_t *pid);

#endif
