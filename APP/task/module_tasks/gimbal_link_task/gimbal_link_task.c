#include "gimbal_link_task.h"

#include <math.h>
#include <stdbool.h>

#include "app_init.h"
#include "gimbal_link.h"
#include "robot_msg_bus.h"

#define DEG2RAD (3.14159265f / 180.0f)

TaskHandle_t g_gimbal_link_task_handle = NULL;

volatile float g_follow_kp           = 0.24f; /* 底盘跟随 P 增益：(rad/s)/deg */
volatile float g_follow_brake_acc    = 6.5f;  /* BMI088 陀螺仪制动距离预测减速度 (rad/s²)：提前按 ω²/(2a) 刹车，0=关闭 */
volatile float g_follow_kd           = 0.22f; /* 低速微阻尼（配合制动距离预测，收尾不拖沓不回摆） */
volatile float g_follow_deadband_deg = 1.8f;  /* 滞回启动死区 (°)，追到 0.5 倍 (0.9°) 且停稳立即退出，防收尾微抖 */
volatile float g_follow_max_wz       = 4.5f;  /* 跟随最大角速度限幅 (rad/s) */
volatile float g_link_spin_wz        = 3.0f;  /* 小陀螺角速度 (rad/s) */

void Gimbal_Link_Task(void *argument) {
  (void)argument;
  Gimbal_Link_Instance *link = App_Get_Gimbal_Link();
  TickType_t wake = xTaskGetTickCount();
  bool was_online = false;
  bool follow_active = false;

  for (;;) {
    /* 1. 每 10 ms 把底盘实测角速度和在线状态发给云台 (0x402) */
    Bus_Motor_State motor = {0};
    Bus_Power_Meter_State pm = {0};
    Bus_IMU_State imu = {0};
    BUS_SUBSCRIBE(g_robot_bus.motor_state, &motor);
    BUS_SUBSCRIBE(g_robot_bus.power_meter_state, &pm);
    BUS_SUBSCRIBE(g_robot_bus.imu_state, &imu);

    uint8_t status = 0x01;
    if (motor.all_online) status |= 0x02;
    if (pm.online)        status |= 0x04;
    Gimbal_Link_Send_Status(link, motor.wz_real_rad_s, status);

    /* 2. 检查云台是否在线 (0x401) */
    if (Gimbal_Link_IsOnline(link)) {
      was_online = true;
      Gimbal_Link_Cmd gcmd = link->cmd;
      Bus_Chassis_Cmd cmd = {0};

      if (gcmd.mode != 0) {
        /* 把“枪口视角速度”旋到“底盘车体坐标系”
         * 约定：yaw_deg 为云台相对底盘偏角（左偏/逆时针为正） */
        float theta = gcmd.yaw_deg * DEG2RAD;
        float c = cosf(theta);
        float s = sinf(theta);
        cmd.vx_mm_s = gcmd.vx_mm * c - gcmd.vy_mm * s;
        cmd.vy_mm_s = gcmd.vx_mm * s + gcmd.vy_mm * c;

        if (gcmd.mode == 1) {
          /* 模式 1：底盘跟随云台（滞回死区 + BMI088 真实陀螺仪阻尼，抗打滑不甩尾） */
          const float abs_yaw = fabsf(gcmd.yaw_deg);
          const float gyro_rad_s =
              imu.zero_ready ? (imu.yaw_rate_dps * DEG2RAD) : motor.wz_real_rad_s;
          if (!follow_active) {
            if (abs_yaw > g_follow_deadband_deg) {
              follow_active = true;
            }
          } else {
            /* 进 0.5 倍死区（~0.9°）且车身真实角速度停稳立即关闭，避免微偏角反复敲击 ±kc 静摩擦导致收尾抖动 */
            if (abs_yaw < g_follow_deadband_deg * 0.5f && fabsf(gyro_rad_s) < 0.35f) {
              follow_active = false;
            }
          }
          if (follow_active) {
            /* 基于 BMI088 真实角速度预测物理刹停角：θ_stop = ω|ω|/(2*a_brake)
             * 起步 ω=0 时全速冲刺不限速；高速接近 0° 时自动提前 ABS 反向轻刹；低速 ω²≈0 不拖尾 */
            float stop_deg = 0.0f;
            if (g_follow_brake_acc > 0.5f) {
              stop_deg = (gyro_rad_s * fabsf(gyro_rad_s)) /
                         (2.0f * g_follow_brake_acc) * (1.0f / DEG2RAD);
            }
            float wz = g_follow_kp * (gcmd.yaw_deg - stop_deg) - g_follow_kd * gyro_rad_s;
            if (fabsf(wz) < 0.15f) {
              /* 屏蔽 <0.15 rad/s (~8 rpm) 的微指令，避免在 0 速附近正负翻转触发 ±kc 抖动 */
              wz = 0.0f;
            } else if (wz > g_follow_max_wz) {
              wz = g_follow_max_wz;
            } else if (wz < -g_follow_max_wz) {
              wz = -g_follow_max_wz;
            }
            cmd.wz_rad_s = wz;
          }
        } else {
          follow_active = false;
          if (gcmd.mode == 2) {
            /* 模式 2：真·云台视角小陀螺 */
            cmd.wz_rad_s = g_link_spin_wz;
          }
        }
      } else {
        follow_active = false;
      }

      BUS_Publish(g_robot_bus.chassis_cmd, &cmd);
    } else if (was_online) {
      /* 刚从在线变离线：发一次全 0 急停，之后把控制权还给本地手柄 */
      Bus_Chassis_Cmd stop = {0};
      BUS_Publish(g_robot_bus.chassis_cmd, &stop);
      was_online = false;
      follow_active = false;
    }

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
  }
}
