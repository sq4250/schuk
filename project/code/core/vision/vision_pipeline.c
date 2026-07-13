#include "zf_common_headfile.h"
#include "image_detect.h"
#include "hal/ipc_vision/ipc_vision.h"
#include "config.h"
#include <string.h>

/* ═══════════════════════════════════════════════════════════════
 *  Core 1 视觉管线 — 参照 schuck-dual-cam/cam1/main_cm4.c
 *
 *  mt9v03x DMA → 拷贝 → 二值化 → 检测 → IPC 发像素坐标
 *  不做投影 (Core 0 有 attitude/height, 本地做)
 * ═══════════════════════════════════════════════════════════════ */

void vision_pipeline_init(void) {
    vision_share_init();
}

bool vision_pipeline_run(void) {
    if (!mt9v03x_finish_flag) return false;
    __disable_irq();
    /* 检测 */
    image_binary((uint8 *)mt9v03x_image, IMG_W, IMG_H, BINARY_THRESHOLD);
    // tft180_displayimage03x((const uint8 *)mt9v03x_image, 160, 128);
    detect_result_t det = image_detect(mt9v03x_image);
    mt9v03x_finish_flag = 0;
    __enable_irq();
    
    /* 打包 → 共享内存 */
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
    
    
    return true;
}
