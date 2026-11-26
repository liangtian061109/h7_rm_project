#include "led_task.h"
#include "robot_msg_bus.h"
#include "ws2812.h"

#define LED_TASK_PERIOD_MS 100

TaskHandle_t g_led_task_handle = NULL;

void Led_Task(void *argument) {
  (void)argument;

  TickType_t last_wake = xTaskGetTickCount();
  uint8_t blink = 0;

  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LED_TASK_PERIOD_MS));
    blink = !blink;

    Bus_IMU_State imu = {0};
    Bus_Motor_State motor = {0};
    Bus_Gamepad_Data pad = {0};

    BUS_SUBSCRIBE(g_robot_bus.imu_state, &imu);
    BUS_SUBSCRIBE(g_robot_bus.motor_state, &motor);
    BUS_SUBSCRIBE(g_robot_bus.gamepad_data, &pad);

    if (!imu.zero_ready) {
      /* 1. 陀螺仪未标定完：黄灯闪烁 */
      if (blink != 0) {
        WS2812_SendColor(30, 20, 0);
      } else {
        WS2812_SendColor(0, 0, 0);
      }
    } else if (!motor.all_online) {
      /* 2. 有电机掉线或故障：红灯闪烁 */
      if (blink != 0) {
        WS2812_SendColor(40, 0, 0);
      } else {
        WS2812_SendColor(0, 0, 0);
      }
    } else if (!pad.online) {
      /* 3. 手柄未连接：蓝灯常亮 */
      WS2812_SendColor(0, 0, 30);
    } else {
      /* 4. 全部正常：绿灯常亮 */
      WS2812_SendColor(0, 30, 0);
    }
  }
}
