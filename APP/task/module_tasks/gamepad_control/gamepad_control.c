#include "gamepad_control.h"

#include <stddef.h>

#include "gamepad_task.h"
#include "chassis.h"

/* 10 ms 一次：手柄 250 Hz 来帧，真正的 1 kHz 在 C620 速度环里。 */
#define GAMEPAD_CONTROL_PERIOD_MS 10

TaskHandle_t g_gamepad_control_task_handle = NULL;

/* 总开关。默认开：上电后摇杆立刻影响 g_chassis_* 和 g_c620_target_rpm。
 * 现在 c620_task 里已经没有模式闸了，电机通不通电只由这里 + 手柄 valid 决定。
 * 想"上电绝不动车"，把初值改回 0，需要时在调试器里写 1。 */
volatile uint8_t g_gamepad_control_enable = 0;
/* 初值按"四个 M3508 + 85mm 轮"估的：1.5 m/s 约需 560 rpm，余量充足。
 * 实际按车重和电池电压再调。 */
float g_gamepad_control_max_vx_mm_s = 1500.0f;
float g_gamepad_control_max_vy_mm_s = 1000.0f;
float g_gamepad_control_max_wz_rad_s = 4.0f;
float g_gamepad_control_expo = 0.30f;

/* 摇杆原始值 → [-1, 1]，再套指数曲线。
 * out = (1-k)·x + k·x³ ：k=0 线性；k=1 时中心极钝、末端斜率 3 倍。 */
static float Gamepad_Control_Curve(float raw)
{
  float x = raw / 32767.0f;

  if (x > 1.0f)
  {
    x = 1.0f;
  }
  else if (x < -1.0f)
  {
    x = -1.0f;
  }

  return ((1.0f - g_gamepad_control_expo) * x) +
         (g_gamepad_control_expo * x * x * x);
}

/* 三个摇杆轴 → 车体速度。坐标系见 chassis.h：+x 车头，+y 车身左侧，+wz 逆时针。 */
static void Gamepad_Control_Apply(const Gamepad_Data_s *pad)
{
  /* 左摇杆前后 → 车头方向。推上 ly 为正（F407 的 XBOX_INVERT_Y 已改 0）。 */
  g_chassis_vx_mm_s = Gamepad_Control_Curve(pad->ly) *
                      g_gamepad_control_max_vx_mm_s;

  /* 左摇杆左右 → 横移。推右 lx 为正，但 vy 的正方向是车身左侧，所以取反。 */
  g_chassis_vy_mm_s = -Gamepad_Control_Curve(pad->lx) *
                      g_gamepad_control_max_vy_mm_s;

  /* 右摇杆左右 → 自转。推右要顺时针，而 wz 正方向是逆时针，所以取反。 */
  g_chassis_wz_rad_s = -Gamepad_Control_Curve(pad->rx) *
                       g_gamepad_control_max_wz_rad_s;
}

static void Gamepad_Control_Stop(void)
{
  g_chassis_vx_mm_s = 0.0f;
  g_chassis_vy_mm_s = 0.0f;
  g_chassis_wz_rad_s = 0.0f;
}

void Gamepad_Control_Task(void *argument)
{
  (void)argument;

  TickType_t last = xTaskGetTickCount();

  for (;;)
  {
    /* 用 vTaskDelayUntil 而不是 vTaskDelay：前者补偿本帧耗时，周期严格 10 ms */
    vTaskDelayUntil(&last, pdMS_TO_TICKS(GAMEPAD_CONTROL_PERIOD_MS));

    Gamepad_Data_s pad;

    /* 总开关关、拿不到数据、手柄 valid=0 —— 任一条件都停车。
     * 只清目标速度，实际停车由 c620 按 ramp_dec 减速完成，不是瞬间断电。 */
    if ((g_gamepad_control_enable == 0U) || (!Gamepad_Get_Data(&pad)) ||
        (pad.valid == 0U))
    {
      Gamepad_Control_Stop();
      continue;
    }

    Gamepad_Control_Apply(&pad);
  }
}
