#ifndef __EKF_Platform_H
#define __EKF_Platform_H

#include "zf_common_headfile.h"
#include "math.h"

/* 平台选择：仅根据底层设备宏自动识别 */
#if defined(CYT4BB7CES) || defined(CYT4BB7CEE) || defined(CY_IP_M7CPUSS) || defined(CY_IP_M4CPUSS) || defined(CY_DEVICE_SERIES_CYT3DL) || defined(CY_DEVICE_TVIIC2D4M) || defined(tviibh4m) || defined(tviibh8m) || defined(tviibh16m) || defined(tviic2d4m) || defined(tviic2d6m) || defined(tviic2d6mddr) || defined(tviice4m)
    #define EKF_PLATFORM_CYT4BB7 (1)
#elif defined(IFXGLOBAL_DERIVATIVE_TC26xB) || defined(DERIVATIVE_TC26xB) || defined(DERIVATIVE_TC26x)
    #define EKF_PLATFORM_TC264   (1)
#else
    // 设备宏不可见时，保守回退到 TC264
    #define EKF_PLATFORM_TC264   (1)
#endif

// 矩阵后端：TC264 用本地实现，CYT4BB7 用 CMSIS-DSP
#if defined(EKF_PLATFORM_TC264)
    #include "matrix.h"
#endif

/* 余弦后端：TC264 用 iLLD，CYT4BB7 优先 CMSIS，缺失时回退 cosf */
#if defined(EKF_PLATFORM_TC264)
    #include "Ifx_LutLSincosF32.h"
    #define arm_cos_f32 Ifx_LutLSincosF32_cos
#else
    // 非 TC264 平台：CMSIS 不可用时回退到 cosf
    #ifndef arm_cos_f32
        static inline float ekf_arm_cos_f32_compat(float x)
        {
            return cosf(x);
        }
        #define arm_cos_f32 ekf_arm_cos_f32_compat
    #endif
#endif

/* EKF 统一矩阵接口别名 */
#define mat             arm_matrix_instance_f32
#define Matrix_Init     arm_mat_init_f32
#define Matrix_Add      arm_mat_add_f32
#define Matrix_Subtract arm_mat_sub_f32
#define Matrix_Multiply arm_mat_mult_f32
#define Matrix_Transpose arm_mat_trans_f32
#define Matrix_Inverse  arm_mat_inverse_f32

#endif // __EKF_Platform_H