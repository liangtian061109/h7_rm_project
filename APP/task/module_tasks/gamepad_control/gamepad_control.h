#ifndef GAMEPAD_CONTROL_H
#define GAMEPAD_CONTROL_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

/* 手柄控制任务：把 g_gamepad_data 翻译成 g_chassis_* 三个速度指令。
 * 不碰 CAN、不碰电机，也不参与 1 kHz 速度环 —— 只写底盘模块的输入。 */

/* 任务句柄。app_task.c 建任务时写入。 */
extern TaskHandle_t g_gamepad_control_task_handle;

/* 控制总开关，初值见 .c。写 0 等于彻底断开遥控输入，车会按 ramp 减速停住。 */
extern volatile uint8_t g_gamepad_control_enable;

/* 满量程速度。第一次上车先降到 300 / 200 / 1.0 跑通再往上加。 */
extern float g_gamepad_control_max_vx_mm_s;  /* 前进/后退，+ 车头 */
extern float g_gamepad_control_max_vy_mm_s;  /* 左右横移，+ 车身左侧 */
extern float g_gamepad_control_max_wz_rad_s; /* 自转，+ 逆时针 */

/* 摇杆指数曲线：0 = 完全线性，0.3 = 中心稍钝，1.0 = 纯三次方。
 * 线性映射在中心附近太灵敏，车会一顿一顿的。 */
extern float g_gamepad_control_expo;

/** @brief 手柄控制任务入口。由 app_task.c 的任务表统一创建，不要在别处直接调。 */
void Gamepad_Control_Task(void *argument);

#endif /* GAMEPAD_CONTROL_H */
