#ifndef APP_TRACK_H_
#define APP_TRACK_H_

#include "main.h"

/*
 * 遥控器断开时的人体跟踪。
 * 画面 224x224，把目标中心保持在水平中心，目标下边保持在画面下边。
 * speed_left / speed_right 取值 [-600, 600]。
 * 人在画面右边时左轮相对更快，和遥控右转时降低右轮速度一致。
 */
void app_track_reset(void);

void app_track_run(int16_t *speed_left, int16_t *speed_right);

#endif
