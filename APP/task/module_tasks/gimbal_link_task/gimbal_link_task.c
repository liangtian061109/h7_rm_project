#include "gimbal_link_task.h"

#include <math.h>
#include <stdbool.h>

#include "app_init.h"
#include "gimbal_link.h"
#include "robot_msg_bus.h"

#define DEG2RAD (3.14159265f / 180.0f)

TaskHandle_t g_gimbal_link_task_handle = NULL;

volatile float g_follow_kp                = 0.18f; /* 近距柔顺比例增益：(rad/s)/deg（1.1°处 0.20 rad/s ≈ 6 rpm，绝不卡死攒积分） */
volatile float g_follow_brake_acc         = 4.8f;  /* 平方根平滑减速加速度 (rad/s²)：适配满弹大惯量，一步柔和刹停 */
volatile float g_follow_kd                = 0.35f; /* 静止跟随时超速柔顺阻尼（仅当实测角速度超目标时压低，绝不反向猛刹） */
volatile float g_follow_deadband_deg      = 2.2f;  /* 静止滞回启动死区 (°)：超 2.2° 唤醒，追进 1.1° 立刻关零停稳 */
volatile float g_follow_move_deadband_deg = 0.3f;  /* 平移中连续航向死区 (°)：轮子已转动无静摩擦，从 0 连续纠偏不扭尾 */
volatile float g_follow_move_kd           = 0.12f; /* 平移中航向角速度阻尼（抑制直行跑偏趋势） */
volatile float g_follow_max_wz            = 4.8f;  /* 跟随最大角速度限幅 (rad/s，已按 153mm 真实轮径标定) */
volatile float g_link_spin_wz             = 8.0f;  /* 小陀螺角速度 (rad/s，≈ 1.27 圈/秒，实测 115W 限功率原地极限) */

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
          /* 模式 1：动静分离跟随
           * - 平移中：4 轮已在转动无静摩擦，用 0.3° 起步的连续无阶跃航向保持 + 角速度阻尼，
           *   杜绝直行攒到 2.2° 后突然猛扭车尾；
           * - 静止时：滞回死区 (2.2°唤醒/1.1°关零) + 平方根单调减速，彻底消除静摩擦攒积分抽动。 */
          const float abs_yaw = fabsf(gcmd.yaw_deg);
          const float gyro_rad_s =
              imu.zero_ready ? (imu.yaw_rate_dps * DEG2RAD) : motor.wz_real_rad_s;
          const bool moving =
              (fabsf(gcmd.vx_mm) > 30.0f) || (fabsf(gcmd.vy_mm) > 30.0f);

          if (moving && g_follow_kp > 0.0f) {
            follow_active = false; /* 切回静止时按静止滞回门限重新判定，防止残留 */
            const float move_db =
                (g_follow_move_deadband_deg > 0.0f) ? g_follow_move_deadband_deg : 0.0f;
            float wz_ref = 0.0f;
            if (abs_yaw > move_db) {
              const float eff_yaw = abs_yaw - move_db;
              const float eff_rad = eff_yaw * DEG2RAD;
              float w_mag = g_follow_kp * eff_yaw;
              if (g_follow_brake_acc > 0.5f) {
                const float w_sqrt = sqrtf(2.0f * g_follow_brake_acc * eff_rad);
                if (w_sqrt < w_mag) {
                  w_mag = w_sqrt;
                }
              }
              if (w_mag > g_follow_max_wz) {
                w_mag = g_follow_max_wz;
              }
              const float sgn = (gcmd.yaw_deg >= 0.0f) ? 1.0f : -1.0f;
              wz_ref = sgn * w_mag;
            }
            float wz_cmd = wz_ref;
            if (g_follow_move_kd > 0.0f) {
              wz_cmd -= g_follow_move_kd * (gyro_rad_s - wz_ref);
            }
            if (wz_cmd > g_follow_max_wz) {
              wz_cmd = g_follow_max_wz;
            } else if (wz_cmd < -g_follow_max_wz) {
              wz_cmd = -g_follow_max_wz;
            }
            cmd.wz_rad_s = wz_cmd;
          } else {
            const float enter_db = (g_follow_deadband_deg > 0.6f) ? g_follow_deadband_deg : 0.6f;
            const float exit_db  = enter_db * 0.5f;

            if (!follow_active) {
              if (abs_yaw > enter_db) {
                follow_active = true;
              }
            } else {
              if (abs_yaw <= exit_db) {
                follow_active = false;
              }
            }

            if (follow_active) {
              const float abs_rad = abs_yaw * DEG2RAD;
              float w_mag = g_follow_kp * abs_yaw;
              if (g_follow_brake_acc > 0.5f) {
                const float w_sqrt = sqrtf(2.0f * g_follow_brake_acc * abs_rad);
                if (w_sqrt < w_mag) {
                  w_mag = w_sqrt;
                }
              }
              /* 若真实角速度超过当前轨迹速度，柔和压低目标值制动，但始终保持 >=0 不反转抱死 */
              const float sgn = (gcmd.yaw_deg >= 0.0f) ? 1.0f : -1.0f;
              const float gyro_along = gyro_rad_s * sgn;
              if (g_follow_kd > 0.0f && gyro_along > w_mag) {
                w_mag -= g_follow_kd * (gyro_along - w_mag);
                if (w_mag < 0.0f) {
                  w_mag = 0.0f;
                }
              }
              if (w_mag > g_follow_max_wz) {
                w_mag = g_follow_max_wz;
              }
              cmd.wz_rad_s = sgn * w_mag;
            }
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
