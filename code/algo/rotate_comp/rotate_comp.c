#include "rotate_comp.h"
#include "attitude.h"
#include "phys_const.h"
#include "common.h"
#include "system_log.h"
#include <math.h>
#include <string.h>

#define ROTATE_COMP_CENTER_OFFSET_X (94)
#define ROTATE_COMP_CENTER_OFFSET_Y (60)
#define ROTATE_COMP_DIR_PROJ_PIX    (20)

rotate_comp_t rotate_comp;
static volatile uint8 s_publish_enable = 0U;
static volatile uint8 s_target_visible = 0U;

static void rotate_comp_seed_median(volatile filter_median_t *filter, float value)
{
    uint8 i;

    if (filter == NULL)
    {
        return;
    }

    for (i = 0U; i < 8U; ++i)
    {
        filter->buffer[i] = value;
    }

    filter->index = 0U;
    filter->count = filter->size;
}

static void rotate_comp_seed_bw2(volatile filter_bw2_t *filter, float value)
{
    if (filter == NULL)
    {
        return;
    }

    filter->x1 = value;
    filter->x2 = value;
    filter->y1 = value;
    filter->y2 = value;
}

static void rotate_comp_reset_tracking_filters(float center_x, float center_y, float comp_x, float comp_y)
{
    rotate_comp_seed_median(&rotate_comp.median_x, center_x);
    rotate_comp_seed_median(&rotate_comp.median_y, center_y);

    rotate_comp_seed_bw2(&rotate_comp.bw2_x, comp_x);
    rotate_comp_seed_bw2(&rotate_comp.bw2_y, comp_y);

    rotate_comp.ab_x.pos = comp_x;
    rotate_comp.ab_x.vel = 0.0f;
    rotate_comp.ab_y.pos = comp_y;
    rotate_comp.ab_y.vel = 0.0f;

    rotate_comp.comp_point.x = comp_x;
    rotate_comp.comp_point.y = comp_y;
    rotate_comp.lst_comp_point = rotate_comp.comp_point;
    rotate_comp.comp_vel.x = 0.0f;
    rotate_comp.comp_vel.y = 0.0f;
}

static void transform_and_extract(quaternion_t q, int16_t x, int16_t y, float *out_x, float *out_y)
{
    float r = sqrtf((float)x * x + (float)y * y);
    const float k = 0.7933f;
    float theta_deg = k * r;
    float rad = theta_deg * (PI_F / 180.0f);

    float q0 = q.q0;
    float q1 = q.q1;
    float q2 = q.q2;
    float q3 = q.q3;

    float A = q0 * q2 - q3 * q1;
    float B = q0 * q1 + q3 * q2;
    float C = q1 * q1 + q2 * q2;
    float denom = q0 * q0 + q3 * q3;

    float ray_x;
    float ray_y;
    float ray_z;

    if (r < 1e-6f)
    {
        ray_x = 0.0f;
        ray_y = 0.0f;
        ray_z = 1.0f;
    }
    else
    {
        float inv_r = 1.0f / r;
        float sin_theta = sinf(rad);

        ray_x = sin_theta * y * inv_r;
        ray_y = sin_theta * x * inv_r;
        ray_z = cosf(rad);
    }

    if (denom < 1e-6f)
    {
        *out_x = 0.0f;
        *out_y = 0.0f;
        return;
    }

    {
        float inv_denom = 1.0f / denom;
        float m00 = 1.0f - 2.0f * A * A * inv_denom;
        float m01 = 2.0f * B * A * inv_denom;
        float m02 = 2.0f * A;
        float m10 = m01;
        float m11 = 1.0f - 2.0f * B * B * inv_denom;
        float m12 = -2.0f * B;
        float m20 = -2.0f * A;
        float m21 = 2.0f * B;
        float m22 = 1.0f - 2.0f * C;
        float new_x = m00 * ray_x + m01 * ray_y + m02 * ray_z;
        float new_y = m10 * ray_x + m11 * ray_y + m12 * ray_z;
        float new_z = m20 * ray_x + m21 * ray_y + m22 * ray_z;
        float inv_z = 1.0f / (new_z + 1e-6f);

        *out_x = new_y * inv_z;
        *out_y = new_x * inv_z;
    }
}

static void compensate_image_point(quaternion_t q, int16 raw_x, int16 raw_y, float *out_x, float *out_y)
{
    int16 centered_x = (int16)(raw_x - ROTATE_COMP_CENTER_OFFSET_X);
    int16 centered_y = (int16)(raw_y - ROTATE_COMP_CENTER_OFFSET_Y);

    transform_and_extract(q, centered_x, centered_y, out_x, out_y);
}

void rotate_comp_set_publish_enable(uint8 enable)
{
    uint8 next_enable = (enable != 0U) ? 1U : 0U;

    if ((s_publish_enable != 0U) && (next_enable == 0U))
    {
        car_comm_t *comm = car_comm_get_default();
        car_msg_t stop_msg;

        memset(&stop_msg, 0, sizeof(stop_msg));
        (void)memset(&rotate_comp.car_msg, 0, sizeof(rotate_comp.car_msg));

        if (NULL != comm)
        {
            (void)car_comm_send_msg(comm, &stop_msg);
        }
    }

    s_publish_enable = next_enable;
}

void target_point_update(void)
{
    uint16 i;
    uint16 point_n;
    int16 dir_end_x;
    int16 dir_end_y;
    tuple_f_t comp_center_raw = {0.0f, 0.0f};
    tuple_f_t comp_dir_end = {0.0f, 0.0f};
    car_comm_t *comm;
    quaternion_t quat;
    uint8 found_now;

    if (!shared_detection_result_read(&rotate_comp.detection_result))
    {
        s_target_visible = 0U;
        rotate_comp.comp_vel.x = 0.0f;
        rotate_comp.comp_vel.y = 0.0f;
        return;
    }

    quat = *attitude_get_quaternion();
    memset(&rotate_comp.car_msg, 0, sizeof(rotate_comp.car_msg));

    found_now = rotate_comp.detection_result.v_found ? 1U : 0U;
    if (found_now != 0U)
    {
        int16 center_x = (int16)(rotate_comp.detection_result.v_center_x - ROTATE_COMP_CENTER_OFFSET_X);
        int16 center_y = (int16)(rotate_comp.detection_result.v_center_y - ROTATE_COMP_CENTER_OFFSET_Y);

        compensate_image_point(quat,
                               rotate_comp.detection_result.v_center_x,
                               rotate_comp.detection_result.v_center_y,
                               &comp_center_raw.x,
                               &comp_center_raw.y);

        if (s_target_visible == 0U)
        {
            rotate_comp_reset_tracking_filters((float)center_x,
                                               (float)center_y,
                                               comp_center_raw.x,
                                               comp_center_raw.y);
        }
        else
        {
            float comp_x;
            float comp_y;

            center_x = (int16)filter_median_calc(&rotate_comp.median_x, (float)center_x);
            center_y = (int16)filter_median_calc(&rotate_comp.median_y, (float)center_y);

            transform_and_extract(quat, center_x, center_y, &comp_x, &comp_y);
            comp_x = filter_bw2_calc(&rotate_comp.bw2_x, comp_x);
            comp_y = filter_bw2_calc(&rotate_comp.bw2_y, comp_y);
            rotate_comp.comp_point.x = filter_ab_calc(&rotate_comp.ab_x, comp_x);
            rotate_comp.comp_point.y = filter_ab_calc(&rotate_comp.ab_y, comp_y);

            rotate_comp.comp_vel.x = filter_ab_get_vel(&rotate_comp.ab_x);
            rotate_comp.comp_vel.y = filter_ab_get_vel(&rotate_comp.ab_y);
            rotate_comp.lst_comp_point = rotate_comp.comp_point;
        }

        rotate_comp.car_msg.pos = rotate_comp.comp_point;

        dir_end_x = (int16)(rotate_comp.detection_result.v_center_x +
                    rotate_comp.detection_result.v_dir_x * ROTATE_COMP_DIR_PROJ_PIX);
        dir_end_y = (int16)(rotate_comp.detection_result.v_center_y +
                    rotate_comp.detection_result.v_dir_y * ROTATE_COMP_DIR_PROJ_PIX);
        compensate_image_point(quat, dir_end_x, dir_end_y, &comp_dir_end.x, &comp_dir_end.y);
        rotate_comp.car_msg.dir.x = comp_dir_end.x - comp_center_raw.x;
        rotate_comp.car_msg.dir.y = comp_dir_end.y - comp_center_raw.y;
    }
    else
    {
        rotate_comp.comp_vel.x = 0.0f;
        rotate_comp.comp_vel.y = 0.0f;
    }

    s_target_visible = found_now;

    point_n = rotate_comp.detection_result.circle_count;
    if (point_n > CAR_MSG_POINT_MAX)
    {
        point_n = CAR_MSG_POINT_MAX;
    }
    rotate_comp.car_msg.point_n = (uint8)point_n;

    for (i = 0; i < point_n; i++)
    {
        compensate_image_point(quat,
                               rotate_comp.detection_result.circles[i].x,
                               rotate_comp.detection_result.circles[i].y,
                               &rotate_comp.car_msg.points[i].x,
                               &rotate_comp.car_msg.points[i].y);
    }

    if (s_publish_enable != 0U)
    {
        comm = car_comm_get_default();
        if (NULL != comm)
        {
            (void)car_comm_send_msg(comm, &rotate_comp.car_msg);
        }
    }
}

void rotate_comp_init(void)
{
    filter_bw2_init(&rotate_comp.bw2_x, 50, 5);
    filter_bw2_init(&rotate_comp.bw2_y, 50, 5);

    filter_ab_init(&rotate_comp.ab_x, 0.7, 0.1, 0.015f);
    filter_ab_init(&rotate_comp.ab_y, 0.7, 0.1, 0.015f);

    filter_median_init(&rotate_comp.median_x, 3);
    filter_median_init(&rotate_comp.median_y, 3);

    filter_bw2_init(&rotate_comp.bw2_vel_x, 50, 5);
    filter_bw2_init(&rotate_comp.bw2_vel_y, 50, 5);

    rotate_comp.dt = 0.02f;
    s_publish_enable = 0U;
    s_target_visible = 0U;
}

float rotate_comp_get_x(void)
{
    return rotate_comp.comp_point.x;
}

float rotate_comp_get_y(void)
{
    return rotate_comp.comp_point.y;
}

float rotate_comp_get_vx(void)
{
    return rotate_comp.comp_vel.x;
}

float rotate_comp_get_vy(void)
{
    return rotate_comp.comp_vel.y;
}
