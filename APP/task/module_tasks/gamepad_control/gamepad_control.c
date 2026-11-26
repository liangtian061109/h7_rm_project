#include "gamepad_control.h"
#include "robot_msg_bus.h"
#include <stddef.h>

#define GAMEPAD_CONTROL_PERIOD_MS 10

TaskHandle_t g_gamepad_control_task_handle = NULL;

volatile uint8_t g_gamepad_control_enable = 0;

float g_gamepad_control_max_vx_mm_s = 1500.0f;
float g_gamepad_control_max_vy_mm_s = 1000.0f;
float g_gamepad_control_max_wz_rad_s = 4.0f;
float g_gamepad_control_expo = 0.30f;

/* 摇杆原始值 → [-1, 1] 指数曲线：out = (1-k)·x + k·x³ */
static float Gamepad_Control_Curve(float raw) {
  float x = raw / 32767.0f;

  if (x > 1.0f) {
    x = 1.0f;
  } else if (x < -1.0f) {
    x = -1.0f;
  }

  return ((1.0f - g_gamepad_control_expo) * x) +
         (g_gamepad_control_expo * x * x * x);
}

/* 摇杆轴 → 车体速度（+x 车头，+y 车左，+wz 逆时针） */
static void Gamepad_Control_Apply(const Bus_Gamepad_Data *pad) {
  Bus_Chassis_Cmd cmd = {0};

  cmd.vx_mm_s = Gamepad_Control_Curve(pad->ly) * g_gamepad_control_max_vx_mm_s;
  cmd.vy_mm_s = -Gamepad_Control_Curve(pad->lx) * g_gamepad_control_max_vy_mm_s;
  cmd.wz_rad_s =
      -Gamepad_Control_Curve(pad->rx) * g_gamepad_control_max_wz_rad_s;

  BUS_Publish(g_robot_bus.chassis_cmd, &cmd);
}

static void Gamepad_Control_Stop(void) {
  const Bus_Chassis_Cmd cmd = {0};
  BUS_Publish(g_robot_bus.chassis_cmd, &cmd);
}

void Gamepad_Control_Task(void *argument) {
  (void)argument;

  TickType_t last = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(GAMEPAD_CONTROL_PERIOD_MS));

    Bus_Gamepad_Data pad = {0};
    BUS_SUBSCRIBE(g_robot_bus.gamepad_data, &pad);

    if ((g_gamepad_control_enable == 0) || (!pad.online)) {
      Gamepad_Control_Stop();
      continue;
    }

    Gamepad_Control_Apply(&pad);
  }
}
