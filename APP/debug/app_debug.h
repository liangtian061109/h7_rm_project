#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdint.h>
#include "app_init.h"

extern const char *volatile g_assert_file;
extern volatile int g_assert_line;
extern const char *volatile g_overflow_task;

void vAssertCalled(const char *file, int line);

/* ==================== 姿态（BMI088 任务写） ==================== */
extern volatile float g_att_roll;
extern volatile float g_att_pitch;
extern volatile float g_att_yaw;
extern volatile float g_att_bias[3];
extern volatile uint8_t g_att_rest;

extern volatile float g_att_roll_deg;
extern volatile float g_att_pitch_deg;
extern volatile float g_att_yaw_deg;
extern volatile float g_att_yaw_total_deg;

extern volatile float g_att_q[4];
extern volatile float g_yaw_rate_deg_s;

extern volatile uint32_t g_att_dt_clamped;
extern volatile float g_att_dt_lost_s;
extern volatile uint32_t g_att_rejected;

/* ==================== 零位标定 ==================== */
extern volatile float g_att_roll_zero_deg;
extern volatile float g_att_pitch_zero_deg;
extern volatile float g_att_yaw_zero_deg;
extern volatile uint8_t g_att_zero_ready;
extern volatile uint8_t g_att_zero_progress;

/* ==================== 复位原因 ==================== */
extern volatile uint32_t g_reset_flags;

/* ==================== C620 状态（C620 任务写） ==================== */
extern volatile float g_c620_angle_deg[APP_C620_MOTOR_NUM];
extern volatile float g_c620_speed_rpm[APP_C620_MOTOR_NUM];
extern volatile float g_c620_current_a[APP_C620_MOTOR_NUM];
extern volatile uint8_t g_c620_online[APP_C620_MOTOR_NUM];
extern volatile uint8_t g_c620_error_code[APP_C620_MOTOR_NUM];
extern volatile uint32_t g_c620_send_fail;

extern volatile float g_c620_pid_err[APP_C620_MOTOR_NUM];
extern volatile float g_c620_pid_out[APP_C620_MOTOR_NUM];
extern volatile float g_c620_pid_integral[APP_C620_MOTOR_NUM];
extern volatile float g_c620_target_ramped[APP_C620_MOTOR_NUM];
extern volatile uint8_t g_c620_blocked[APP_C620_MOTOR_NUM];

#endif
