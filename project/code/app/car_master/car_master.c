#include "car_master.h"
#include "app/car_comm/car_comm.h"
#include "core/car_state.h"
#include "core/kinematics/kinematics.h"
#include "core/nn_inference/nn_inference.h"
#include "core/waypoint_gen/waypoint_gen.h"
#include "config.h"
#include <string.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════
 *  虚拟小车 vst (世界系, 米制, SI)
 *
 *  ⚠️  vst 是开环积分: θ, v, δ 无真实测量反馈.
 *     - x,y 可用 car IPC 位置校正 (当前未接入)
 *     - θ 完全依赖 car_bicycle_curvature 积分, 侧滑角未建模
 *     - NN 用 vst 的 θ 做 world→body 变换 → θ 误差导致航点 body 坐标偏移
 *     - 车端 LQR 用自己的 θ 跟踪, 不受此影响; vst 偏差影响的是 NN 输入, 不是最终控制
 *     - 如果航点始终在视野内 (beacon_mgr matched), 视觉兜底
 * ═══════════════════════════════════════════════════════ */
static vst_state_t      s_vst;
static vst_state_t      s_vst_prev;
static planner_action_t s_action;

/* ═══════════════════════════════════════════════════════
 *  car_master_update — 20Hz, CM7_1 PIT_CH10 ISR
 * ═══════════════════════════════════════════════════════ */

void car_master_update(void) {
    /* 2s 启动延迟: 等待 CM7_0 完成外设初始化 + 首帧 IPC 到达
       ⚠️  只等了 2s. 如果 CM7_0 侧 beacon_mgr 需要更长时间初始化
       (如 camera 预热), 首帧 IPC 可能全零 → pool_build 只生成外推点.
       车会朝前方直线移动直到 IPC 有数据. */
    static uint32 s_delay = 0;
    if (s_delay < 40) { s_delay++; return; }   /* 40 × 50ms = 2000ms */

    /* 首次 / 故障恢复: 初始化 vst
       ⚠️  vst 从 (0,0,0,0,0) 开始, 不依赖车的真实位置.
       这意味着 NN 的第一个 world→body 变换假设车在原点.
       解决方法 (后续): 从 IPC 的 car_world_n/w 初始化 vst.x/y. */
    static bool s_first = true;
    if (s_first || !(s_vst.x >= -500.0f && s_vst.x <= 500.0f
                  && s_vst.y >= -500.0f && s_vst.y <= 500.0f)) {
        s_first = false;
        memset(&s_vst,      0, sizeof(s_vst));
        memset(&s_vst_prev, 0, sizeof(s_vst_prev));
        memset(&s_action,   0, sizeof(s_action));
    }

    /* ── 获取 3 航点窗口 (world, m, NWU) ── */
    waypoint_t g1, g2, g3;
    waypoint_t g[3];
    waypoint_gen_get_window(g);
    g1 = g[0]; g2 = g[1]; g3 = g[2];

    /* ── NN 推理: world→body → 8D → [a, omega] ── */
    float inp[8];
    car_world_to_body_8d(inp, &s_vst, &g1, &g2, &g3);
    car_nn_forward((float *)&s_action, inp);
    /* ⚠️  a 单位: NN输出 m/s², car_send_cmd_action 期望 cm/s² (小车端 ÷100).
     *    如果小车端改为直接收 m/s², 删掉此处的 ×100.0f. */
    car_send_cmd_action(s_action.a * 100.0f, s_action.omega);  /* m/s² → cm/s² */

    /* ── vst 推进 (10子步 × 5ms = 50ms) ── */
    s_vst_prev = s_vst;
    for (uint32 i = 0; i < CAR_PLANNER_SUBSTEPS; i++) {
        car_kinematics_step(&s_vst, s_action.a, s_action.omega);
    }

    /* ── 到达检测 (内部做窗口推进 + 确认延时) ── */
    waypoint_gen_check_hit(&s_vst_prev, &s_vst);

    /* ── 周期诊断: 每 500ms ── */
    {
        static uint32 tick;
        if (++tick >= 10) {
            tick = 0;
            printf("T|vst=%.1f,%.1f|th=%.2f|v=%.2f|d=%.2f|a=%.2f|o=%.2f|g0=%.1f,%.1f\r\n",
                   (double)s_vst.x, (double)s_vst.y,
                   (double)s_vst.theta, (double)s_vst.v, (double)s_vst.delta,
                   (double)s_action.a, (double)s_action.omega,
                   (double)g1.x, (double)g1.y);
        }
    }
}
