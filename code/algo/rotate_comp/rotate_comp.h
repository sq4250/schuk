#ifndef ROTATE_COMP_H
#define ROTATE_COMP_H

#include "attitude.h"
#include "marker_detection.h"
#include "filter.h"
#include "car_comm.h"

typedef struct {
	float x;
	float y;
	float z;
} vec3_f_t;

typedef struct {
	detection_result_t detection_result;
	tuple_f_t comp_point;
	tuple_f_t lst_comp_point;
	tuple_f_t comp_vel;
	car_msg_t car_msg;

	filter_bw2_t bw2_x;
	filter_bw2_t bw2_y;

	filter_ab_t ab_x;
	filter_ab_t ab_y;

	filter_median_t median_x;
	filter_median_t median_y;

	filter_bw2_t bw2_vel_x;
	filter_bw2_t bw2_vel_y;
	float dt;
} rotate_comp_t;

void rotate_comp_init(float sample_freq_hz, float cutoff_freq_hz, float dt_s);
void rotate_comp_set_publish_enable(uint8 enable);
void target_point_update(void);
float rotate_comp_get_x(void);
float rotate_comp_get_y(void);
float rotate_comp_get_vx(void);
float rotate_comp_get_vy(void);

#endif
