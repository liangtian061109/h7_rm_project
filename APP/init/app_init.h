#ifndef APP_INIT_H
#define APP_INIT_H

#include <stdbool.h>

#include "bmi088.h"
#include "bsp_uart.h"
#include "c620.h"
#include "ws2812.h"
#include "power_meter.h"
#include "gimbal_link.h"

#define APP_C620_MOTOR_NUM 4

#define APP_CAN_ENABLE 1
#define APP_PAD_ENABLE 1
#define APP_GAMEPAD_CONTROL_ENABLE 1

typedef enum {
  APP_NOT_INITIALIZED = 0,
  APP_DEVICES_READY,
  APP_WS2812_INIT_FAILED,
  APP_IMU_INIT_FAILED,
  APP_CAN_INIT_FAILED,
  APP_UART_INIT_FAILED,
  APP_GAMEPAD_CONTROL_INIT_FAILED,
  APP_POWER_METER_INIT_FAILED,
  APP_GIMBAL_LINK_INIT_FAILED,
  APP_TASK_CREATE_FAILED,
  APP_READY,
} App_Status_t;

extern volatile App_Status_t g_app_status;

bool App_Init_Devices(void);
BMI088_Instance *App_Get_BMI088(void);
C620_Instance *App_Get_C620(uint8_t index);
UART_Instance *App_Get_Gamepad_Uart(void);
Power_Meter_Instance *App_Get_Power_Meter(void);
Gimbal_Link_Instance *App_Get_Gimbal_Link(void);
#endif
