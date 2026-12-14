#include "app_init.h"

#include "app_debug.h"
#include "bsp_can.h"
#include "fdcan.h"
#include "gimbal_link.h"
#include "main.h"
#include "spi.h"
#include "stm32h723xx.h"
#include "stm32h7xx_hal_def.h"
#include "usart.h"
#include <stdbool.h>
#include <sys/_types.h>

volatile App_Status_t g_app_status = APP_NOT_INITIALIZED;

BMI088_Instance *g_bmi088 = NULL;
C620_Instance *g_c620[APP_C620_MOTOR_NUM] = {NULL};
Power_Meter_Instance *g_power_meter = NULL;
Gimbal_Link_Instance *g_gimbal_link = NULL;

static const BMI088_Init_Config_s bmi088_config = {
    .handle = &hspi2,
    .acc_cs_port = BMI088_ACCEL_SPI_CS_GPIO_Port,
    .acc_cs_pin = BMI088_ACCEL_SPI_CS_Pin,
    .gyro_cs_port = BMI088_GYRO_SPI_CS_GPIO_Port,
    .gyro_cs_pin = BMI088_GYRO_SPI_CS_Pin,
    .callback = NULL,
    .id = NULL,
};

/* 电机安装方向：false 正装，true 反装 */
static const bool c620_reversed[APP_C620_MOTOR_NUM] = {
    false, /* ID 1 */
    true,  /* ID 2 */
    false, /* ID 3 */
    true,  /* ID 4 */
};

static const UART_Init_Config Gamepad_uart_config = {
    .handle = &huart7,
    .id = NULL,
};

static UART_Instance *g_gamepad_uart = NULL;

static bool App_Init_WS2812(SPI_HandleTypeDef *hspi) {
  return WS2812_Init(hspi);
}

static bool App_Init_IMU(void) {
  g_bmi088 = BMI088_Register(&bmi088_config);
  if (g_bmi088 == NULL || BMI088_Init(g_bmi088) == 0) {
    return false;
  }

  HAL_Delay(300);
  (void)BMI088_Calibrate_Gyro(g_bmi088);
  return true;
}

/* 必须先 C620_Init 配过滤器，再 CAN_Init 启动总线 */
static bool App_Init_CAN(void) {
  for (uint8_t i = 0; i < APP_C620_MOTOR_NUM; i++) {
    g_c620[i] = C620_Init((uint8_t)(i + 1), &hfdcan1, c620_reversed[i]);
    if (g_c620[i] == NULL) {
      return false;
    }
  }

  return CAN_Init(&hfdcan1) == HAL_OK;
}

static bool App_Init_Gamepad_UART(void) {
  g_gamepad_uart = UART_Register(&Gamepad_uart_config);
  if (g_gamepad_uart == NULL) {
    return false;
  }

  return UART_Rx_Start(g_gamepad_uart);
}
static bool App_Init_Power_Meter(void) {
  g_power_meter = POWER_Init(&hfdcan2);
  if (g_power_meter == NULL) {
    return false;
  }

  return CAN_Init(&hfdcan2) == HAL_OK;
}

static bool App_Init_Gimbal_Link(void)
{
  g_gimbal_link = Gimbal_Link_Init(&hfdcan3);
  if(g_gimbal_link == NULL)
  {
    return false;
  }
  return CAN_Init(&hfdcan3) == HAL_OK;
}

bool App_Init_Devices(void) {
  if (g_app_status != APP_NOT_INITIALIZED) {
    return (g_app_status == APP_DEVICES_READY) || (g_app_status == APP_READY);
  }

  g_reset_flags = RCC->RSR;
  RCC->RSR |= RCC_RSR_RMVF;

  if (!App_Init_WS2812(&hspi6)) {
    g_app_status = APP_WS2812_INIT_FAILED;
    return false;
  }

  if (!App_Init_IMU()) {
    g_app_status = APP_IMU_INIT_FAILED;
    return false;
  }

#if APP_CAN_ENABLE
  if (!App_Init_CAN()) {
    g_app_status = APP_CAN_INIT_FAILED;
    return false;
  }
#else
  (void)App_Init_CAN;
#endif

#if APP_PAD_ENABLE
  if (!App_Init_Gamepad_UART()) {
    g_app_status = APP_UART_INIT_FAILED;
    return false;
  }
#else
  (void)App_Init_Gamepad_UART;
#endif

 if(!App_Init_Power_Meter())
 {
  g_app_status = APP_POWER_METER_INIT_FAILED;
  return false;
 }
  if(!App_Init_Gimbal_Link())
 {
    g_app_status = APP_GIMBAL_LINK_INIT_FAILED;
    return false;
 }



  g_app_status = APP_DEVICES_READY;
  return true;
}

BMI088_Instance *App_Get_BMI088(void) { return g_bmi088; }

C620_Instance *App_Get_C620(uint8_t index) {
  if (index >= APP_C620_MOTOR_NUM) {
    return NULL;
  }

  return g_c620[index];
}

UART_Instance *App_Get_Gamepad_Uart(void) { return g_gamepad_uart; }

Power_Meter_Instance *App_Get_Power_Meter(void){return g_power_meter;}

Gimbal_Link_Instance *App_Get_Gimbal_Link(void){return g_gimbal_link;}