/*********************************************************************************************************************
 * CYT4BB Opensourec Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
 * Copyright (c) 2022 SEEKFREE 逐飞科技
 *
 * 本文件是 CYT4BB 开源库的一部分
 *
 * CYT4BB 开源库 是免费软件
 * 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
 * 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
 *
 * 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
 * 甚至没有隐含的适销性或适合特定用途的保证
 * 更多细节请参见 GPL
 *
 * 您应该在收到本开源库的同时收到一份 GPL 的副本
 * 如果没有，请参阅<https://www.gnu.org/licenses/>
 *
 * 额外注明：
 * 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
 * 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
 * 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
 * 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
 *
 * 文件名称          main_cm7_0
 * 公司名称          成都逐飞科技有限公司
 * 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
 * 开发环境          IAR 9.40.1
 * 适用平台          CYT4BB
 * 店铺链接          https://seekfree.taobao.com/
 *
 * 修改记录
 * 日期              作者                备注
 * 2024-1-4       pudding            first version
 ********************************************************************************************************************/

#include "../code/system/platform.h"

#if defined(ZF_PLATFORM_CYT4BB7) && defined(CY_CORE_CM7_0)

#include "zf_common_headfile.h"
#include "receiver.h"
#include "init.h"
#include "image_process.h"
#include "filter.h"
#include "device_manager.h"
#include "pmw3901.h"
#include "marker_detection.h"
#include "attitude.h"
#include "rotate_comp.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    system_log_init();

    system_init_cm7_0();

    SYS_LOGI("CM7_0", "init done");

    target_point_t target_point = {0};
    quaternion_t quat = {0};

    // 二阶巴特沃斯滤波器：先滤位移，再差分求速度
    filter_bw2_t bw2_x = {0};
    filter_bw2_t bw2_y = {0};
    const float sample_freq_hz = 50.0f;   // 20ms循环频率
    const float cutoff_freq_hz = 5.0f;    // 位移截止频率，先用 5Hz 作为折中值
    const float dt_s = 0.02f;
    float last_x_f = 0.0f;
    float last_y_f = 0.0f;
    static uint32 last_frame_tick = 0;

    filter_bw2_init(&bw2_x, sample_freq_hz, cutoff_freq_hz);
    filter_bw2_init(&bw2_y, sample_freq_hz, cutoff_freq_hz);

    timer_init(TC_TIME2_CH0, TIMER_MS);
    timer_start(TC_TIME2_CH0);

    while (true)
    {
        receiver_service_all();

        if (shared_target_point_read(&target_point))
        {
            uint32 now_tick = timer_get(TC_TIME2_CH0);
            uint32 frame_dt_tick = now_tick - last_frame_tick;
            float frame_dt_ms = (last_frame_tick == 0) ? 0.0f : (float)frame_dt_tick;
            last_frame_tick = now_tick;

            if (target_point.valid)
            {
                quat = *attitude_get_quaternion();
                float out_x = 0.0f;
                float out_y = 0.0f;
                transform_and_extract(quat, (float)target_point.x, (float)target_point.y, &out_x, &out_y);

                float x_f = filter_bw2_calc(&bw2_x, out_x);
                float y_f = filter_bw2_calc(&bw2_y, out_y);
                float vx = (x_f - last_x_f) / dt_s;
                float vy = (y_f - last_y_f) / dt_s;
                last_x_f = x_f;
                last_y_f = y_f;

                // 输出：帧间隔(ms) + 滤波位移 + 差分速度
                printf("%.2f,%d,%d,%.2f,%.2f,%.2f,%.2f\n", frame_dt_ms, target_point.x, target_point.y, x_f, y_f, vx, vy);
            }
            else
            {
                // 丢失目标时重置滤波状态，防止恢复目标时速度突跳
                filter_bw2_init(&bw2_x, sample_freq_hz, cutoff_freq_hz);
                filter_bw2_init(&bw2_y, sample_freq_hz, cutoff_freq_hz);
                last_x_f = 0.0f;
                last_y_f = 0.0f;
                printf("%.2f,0,0,0,0,0,0\n", frame_dt_ms);
            }
        }

        // 修改调用频率为20ms
        system_delay_ms(20);
    }
}

#endif
