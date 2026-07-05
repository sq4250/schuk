#pragma once

void bearing_init(void);

/* 每帧调用: 从 car + perception 计算航向观测, 输入 yaw_est */
void bearing_update(void);
