#include "led_task.h"
#include "robot_msg_bus.h"
#include "ws2812.h"

#define LED_TASK_PERIOD_MS 100

TaskHandle_t g_led_task_handle = NULL;

static void Led_SendAtomicTask(uint8_t r, uint8_t g, uint8_t b) {
  /* 挂起任务切换约 100us（不关硬件中断），防止低优先级轮询喂 SPI6 8字节浅 FIFO 时被高优先级任务抢占断流导致灯珠跳杂色 */
  vTaskSuspendAll();
  WS2812_SendColor(r, g, b);
  (void)xTaskResumeAll();
}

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
        Led_SendAtomicTask(30, 20, 0);
      } else {
        Led_SendAtomicTask(0, 0, 0);
      }
    } else if (!motor.all_online) {
      /* 2. 有电机掉线或故障：红灯闪烁 */
      if (blink != 0) {
        Led_SendAtomicTask(40, 0, 0);
      } else {
        Led_SendAtomicTask(0, 0, 0);
      }
    } else if (!pad.online) {
      /* 3. 手柄未连接：蓝灯常亮 */
      Led_SendAtomicTask(0, 0, 30);
    } else {
      /* 4. 全部正常：绿灯常亮 */
      Led_SendAtomicTask(0, 30, 0);
    }
  }
}
