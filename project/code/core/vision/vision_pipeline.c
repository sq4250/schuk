#include "zf_common_headfile.h"
#include "image_detect.h"
#include "hal/ipc_vision/ipc_vision.h"
#include "config.h"
#include <string.h>

/* ═══════════════════════════════════════════════════════════════
 *  Core 1 视觉管线
 *
 *  mt9v03x DMA → 快照拷贝(关中断) → 二值化 → 检测
 *  → IPC 发送 → TFT 灰度图(mt9v03x_image原图) + 叠加可视化
 * ═══════════════════════════════════════════════════════════════ */

/* ── 二值化/检测用快照 ── */
static uint8 s_img[IMG_H][IMG_W];

/* ── 像素坐标 → TFT 坐标: 暂未使用, TFT 叠加由 Python 上位机完成 ── */
#if 0
static inline int16 to_tft_x(int16 px) {
    int16 x = (int16)((int32)px * 160 / IMG_W);
    if (x < 0) x = 0; if (x >= 160) x = 159;
    return x;
}
static inline int16 to_tft_y(int16 py) {
    int16 y = (int16)((int32)py * 128 / IMG_H);
    if (y < 0) y = 0; if (y >= 128) y = 127;
    return y;
}
#endif

void vision_pipeline_init(void) {
    vision_share_init();
}

bool vision_pipeline_run(void) {
    if (!mt9v03x_finish_flag) return false;

    /* ── 1. 临界区: 只做快照 ── */
    __disable_irq();
    memcpy(s_img, mt9v03x_image, IMG_W * IMG_H);
    mt9v03x_finish_flag = 0;
    __enable_irq();

    /* ── 2. 二值化 + 检测 ── */
    image_binary((uint8 *)s_img, IMG_W, IMG_H, BINARY_THRESHOLD);
    detect_result_t det = image_detect(s_img);

    /* ── 3. IPC 发送 (Core 0 即刻拿到数据) ── */
    vision_share_t vs;
    vs.v_found      = det.v_found;
    vs.v_center_px  = det.v_center_px;
    vs.v_center_py  = det.v_center_py;
    vs.v_dir_px     = det.v_dir_px;
    vs.v_dir_py     = det.v_dir_py;
    vs.circle_count = det.circle_count;
    uint8 nc = det.circle_count;
    if (nc > VISION_MAX_CIRCLES) nc = VISION_MAX_CIRCLES;
    for (uint8 i = 0; i < nc; i++) {
        vs.circles[i].x = det.circles[i].x;
        vs.circles[i].y = det.circles[i].y;
    }
    vision_share_write(&vs);

    /* ── 4. TFT 可视化 (以下全慢路径, 不影响飞控) ── */

    /* 灰度图背景 — mt9v03x_image 是 DMA 原始灰度, 未被修改 */
    tft180_displayimage03x((const uint8 *)mt9v03x_image, 160, 128);

    // if (det.v_found) {
    //     /* V 凸包 — 蓝色 */
    //     if (g_hull_len >= 3) {
    //         for (uint16 i = 0; i < g_hull_len; i++) {
    //             uint16 j = (i + 1) % g_hull_len;
    //             int16 x1 = to_tft_x(g_hull[i].x), y1 = to_tft_y(g_hull[i].y);
    //             int16 x2 = to_tft_x(g_hull[j].x), y2 = to_tft_y(g_hull[j].y);
    //             tft180_draw_line((uint16)x1, (uint16)y1, (uint16)x2, (uint16)y2, RGB565_BLUE);
    //         }
    //     }

    //     /* V 轮廓 — 红色 */
    //     if (g_contour_len >= 2) {
    //         for (uint16 i = 0; i < g_contour_len; i++) {
    //             uint16 j = (i + 1) % g_contour_len;
    //             int16 x1 = to_tft_x(g_contour[i].x), y1 = to_tft_y(g_contour[i].y);
    //             int16 x2 = to_tft_x(g_contour[j].x), y2 = to_tft_y(g_contour[j].y);
    //             tft180_draw_line((uint16)x1, (uint16)y1, (uint16)x2, (uint16)y2, RGB565_RED);
    //         }
    //     }

    //     /* V 中心 + 方向线 — 绿色 */
    //     {
    //         int16 cx = to_tft_x((int16)det.v_center_px);
    //         int16 cy = to_tft_y((int16)det.v_center_py);
    //         tft180_draw_point((uint16)cx, (uint16)cy, RGB565_GREEN);

    //         int16 ex = to_tft_x((int16)(det.v_center_px + det.v_dir_px * 15.0f));
    //         int16 ey = to_tft_y((int16)(det.v_center_py + det.v_dir_py * 15.0f));
    //         tft180_draw_line((uint16)cx, (uint16)cy, (uint16)ex, (uint16)ey, RGB565_GREEN);
    //     }
    // }

    // /* 圆形目标 — 青色十字 */
    // for (uint16 i = 0; i < det.circle_count; i++) {
    //     int16 cx = to_tft_x(det.circles[i].x);
    //     int16 cy = to_tft_y(det.circles[i].y);
    //     tft180_draw_line((uint16)cx, 0,         (uint16)cx, 127, RGB565_CYAN);
    //     tft180_draw_line(0,         (uint16)cy, 159,         (uint16)cy, RGB565_CYAN);
    // }

    return true;
}
