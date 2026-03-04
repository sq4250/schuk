#include "attitude.h"
#include "QuaternionEKF.h"
#include "Madgwick.h"
#include "Mahony.h"
#include "device_manager.h"

euler_angle_t g_euler_angle;
euler_angle_t g_euler_angle_bias = {0.0f, 0.0f, 0.0f};

static const attitude_ops_t *current_ops = NULL;
static imu_data_t cached_imu_data = {0};

// ============================================
// EKF Operations
// ============================================
static void ekf_init_op(void) {
    IMU_QuaternionEKF_Init(5, 20, 100, 0.9, 0.001f, 0);
}
static void ekf_update_op(imu_data_t data) {
    IMU_QuaternionEKF_Update(data);
}
static float ekf_get_roll_op(void) { return EKF_get_roll(); }
static float ekf_get_pitch_op(void) { return EKF_get_pitch(); }
static float ekf_get_yaw_op(void) { return EKF_get_yaw(); }

static const attitude_ops_t ekf_ops = {
    .init = ekf_init_op,
    .update = ekf_update_op,
    .get_roll = ekf_get_roll_op,
    .get_pitch = ekf_get_pitch_op,
    .get_yaw = ekf_get_yaw_op
};

// ============================================
// Madgwick Operations
// ============================================
static void madgwick_init_op(void) {
    MadgwickAHRS_init();
}
static void madgwick_update_op(imu_data_t data) {
    MadgwickAHRS_update(data);
}
static float madgwick_get_roll_op(void) { return MadgwickAHRS_get_roll(); }
static float madgwick_get_pitch_op(void) { return MadgwickAHRS_get_pitch(); }
static float madgwick_get_yaw_op(void) { return MadgwickAHRS_get_yaw(); }

static const attitude_ops_t madgwick_ops = {
    .init = madgwick_init_op,
    .update = madgwick_update_op,
    .get_roll = madgwick_get_roll_op,
    .get_pitch = madgwick_get_pitch_op,
    .get_yaw = madgwick_get_yaw_op
};

// ============================================
// Mahony Operations
// ============================================
static void mahony_init_op(void) {
    MahonyAHRS_init();
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (imu_dev) {
        // Mahony can take an initial accel frame to speed up convergence
        imu_data_t data = imu_get_data(imu_dev);
        MahonyAHRS_calibrate(data);
    }
}
static void mahony_update_op(imu_data_t data) {
    MahonyAHRS_update(data);
}
static float mahony_get_roll_op(void) { return MahonyAHRS_get_roll(); }
static float mahony_get_pitch_op(void) { return MahonyAHRS_get_pitch(); }
static float mahony_get_yaw_op(void) { return MahonyAHRS_get_yaw(); }

static const attitude_ops_t mahony_ops = {
    .init = mahony_init_op,
    .update = mahony_update_op,
    .get_roll = mahony_get_roll_op,
    .get_pitch = mahony_get_pitch_op,
    .get_yaw = mahony_get_yaw_op
};

// ============================================
// Main Logic
// ============================================

void attitude_init(Attitude_algorithm algo)
{
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev) return;

    // 1. 初始化 IMU 零漂 (这是耗时2秒的阻塞操作，必须在算法初始化前完成，以保证喂给算法的第一帧数据是去除零漂的干净数据)
    imu_init_offset(imu_dev);

    // 2. 绑定算法操作接口 (默认使用 EKF)
    switch (algo)
    {
    case ATTITUDE_EKF:
        current_ops = &ekf_ops;
        break;
    case ATTITUDE_MADGWICK:
        current_ops = &madgwick_ops;
        break;
    case ATTITUDE_MAHONY:
        current_ops = &mahony_ops;
        break;
    default:
        current_ops = &ekf_ops; // 修复了不一致的 default
        break;
    }

    // 3. 执行具体的算法初始化
    if (current_ops && current_ops->init) {
        current_ops->init();
    }
}

void attitude_calibrate_bias(void)
{
    if (!current_ops) return;
    
    // 多次采样求平均，此处简单通过读取当前解算值
    // 由于解算是持续进行的，直接读取当前稳定的角度并记录进 bias
    
    // 如果系统尚未稳定，建议由外部业务层确保静置后再调用
    g_euler_angle_bias.roll = current_ops->get_roll();
    g_euler_angle_bias.pitch = current_ops->get_pitch();
    g_euler_angle_bias.yaw = 0.0f; // 相对 yaw 通常无需记录安装误差，视情况而定
}

void attitude_cal()
{
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev || !current_ops) return;

    imu_data_t data = imu_get_data(imu_dev);
    imu_remove_offset(imu_dev, &data);
    cached_imu_data = data;

    // 1. 算法更新
    current_ops->update(data);

    // 2. 角度读取 (尚未包含 bias)
    g_euler_angle.roll = current_ops->get_roll();
    g_euler_angle.pitch = current_ops->get_pitch();
    g_euler_angle.yaw = current_ops->get_yaw();
}

float attitude_get_yaw()
{
    return g_euler_angle.yaw - g_euler_angle_bias.yaw;
}

float attitude_get_pitch()
{
    return g_euler_angle.pitch - g_euler_angle_bias.pitch;
}

float attitude_get_roll()
{
    return g_euler_angle.roll - g_euler_angle_bias.roll;
}

imu_data_t attitude_get_imu_data(void)
{
    return cached_imu_data;
}