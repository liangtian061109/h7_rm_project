#ifndef GAMEPAD_CONTROL_H
#define GAMEPAD_CONTROL_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

extern TaskHandle_t g_gamepad_control_task_handle;
extern volatile uint8_t g_gamepad_control_enable;

extern float g_gamepad_control_max_vx_mm_s;
extern float g_gamepad_control_max_vy_mm_s;
extern float g_gamepad_control_max_wz_rad_s;
extern float g_gamepad_control_expo;



void Gamepad_Control_Task(void *argument);

#endif /* GAMEPAD_CONTROL_H */
