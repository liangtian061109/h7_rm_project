#include "att_output.h"

#include <math.h>
#include <string.h>

#include "app_debug.h"
#include "robot_msg_bus.h"

#define ATT_RAD_TO_DEG 57.29578f
#define ATT_ZERO_WARMUP_FRAMES 3000 /* ≈2.5 s @1.2 kHz */
#define ATT_ZERO_CALIB_SAMPLES 200
#define ATT_ZERO_TRACK_TAU 10.0f

static float Att_Wrap180(float deg) {
  deg = fmodf(deg + 180.0f, 360.0f);
  if (deg < 0.0f) {
    deg += 360.0f;
  }
  return deg - 180.0f;
}

static void Att_Unwrap_Yaw(Att_Runtime *rt, float yaw_deg) {
  if (rt->yaw_started == 0) {
    rt->yaw_prev = yaw_deg;
    rt->yaw_unwrapped = yaw_deg;
    rt->yaw_started = 1;
    return;
  }

  float d = yaw_deg - rt->yaw_prev;
  if (d > 180.0f) {
    d -= 360.0f;
  } else if (d < -180.0f) {
    d += 360.0f;
  }

  rt->yaw_unwrapped += d;
  rt->yaw_prev = yaw_deg;
}

static void Att_Zero_Update(Att_Runtime *rt, float roll_deg, float pitch_deg,
                            uint8_t rest, float dt) {
  if (g_att_zero_ready == 0) {
    if (rt->frame_count >= ATT_ZERO_WARMUP_FRAMES && rest != 0) {
      rt->zero_sum[0] += roll_deg;
      rt->zero_sum[1] += pitch_deg;
      rt->zero_sum[2] += rt->yaw_unwrapped;
      rt->zero_count++;

      if (rt->zero_count >= ATT_ZERO_CALIB_SAMPLES) {
        const float inv = (float)rt->zero_count;
        g_att_roll_zero_deg = rt->zero_sum[0] / inv;
        g_att_pitch_zero_deg = rt->zero_sum[1] / inv;
        g_att_yaw_zero_deg = rt->zero_sum[2] / inv;
        g_att_zero_progress = 100;
        g_att_zero_ready = 1;
      } else {
        g_att_zero_progress =
            (uint8_t)((rt->zero_count * 100) / ATT_ZERO_CALIB_SAMPLES);
      }
    } else {
      rt->zero_count = 0;
      rt->zero_sum[0] = 0.0f;
      rt->zero_sum[1] = 0.0f;
      rt->zero_sum[2] = 0.0f;
      g_att_zero_progress = 0;
    }

    g_att_roll_deg = 0.0f;
    g_att_pitch_deg = 0.0f;
    g_att_yaw_deg = 0.0f;
    g_att_yaw_total_deg = 0.0f;
    return;
  }

  if (rest != 0) {
    const float alpha = dt / (ATT_ZERO_TRACK_TAU + dt);
    g_att_roll_zero_deg += alpha * (roll_deg - g_att_roll_zero_deg);
    g_att_pitch_zero_deg += alpha * (pitch_deg - g_att_pitch_zero_deg);
  }

  g_att_roll_deg = roll_deg - g_att_roll_zero_deg;
  g_att_pitch_deg = pitch_deg - g_att_pitch_zero_deg;
  g_att_yaw_total_deg = rt->yaw_unwrapped - g_att_yaw_zero_deg;
  g_att_yaw_deg = Att_Wrap180(g_att_yaw_total_deg);
}

void Att_Output_Init(Att_Runtime *rt) {
  if (rt == NULL) {
    return;
  }
  memset(rt, 0, sizeof(Att_Runtime));
}

void Att_Output_Update(Att_Runtime *rt, float roll_deg, float pitch_deg,
                       float yaw_deg, uint8_t rest, float dt) {
  if (rt == NULL) {
    return;
  }

  rt->frame_count++;
  Att_Unwrap_Yaw(rt, yaw_deg);
  Att_Zero_Update(rt, roll_deg, pitch_deg, rest, dt);
}

void Att_Output_Publish(const Attitude_VQF *att, const float gyro[3]) {
  if (att == NULL || gyro == NULL) {
    return;
  }

  float q[4];
  float bias[3];

  Attitude_Get_Quaternion(att, q);
  g_att_q[0] = q[0];
  g_att_q[1] = q[1];
  g_att_q[2] = q[2];
  g_att_q[3] = q[3];

  g_yaw_rate_deg_s = gyro[2] * ATT_RAD_TO_DEG;

  g_att_dt_clamped = att->dt_clamped_count;
  g_att_dt_lost_s = att->dt_lost_time;
  g_att_rejected = att->rejected_count;

  Attitude_Get_Bias(att, bias);
  g_att_bias[0] = bias[0];
  g_att_bias[1] = bias[1];
  g_att_bias[2] = bias[2];

  const Bus_IMU_State imu_state = {
      .roll_deg = g_att_roll_deg,
      .pitch_deg = g_att_pitch_deg,
      .yaw_deg = g_att_yaw_deg,
      .yaw_total_deg = g_att_yaw_total_deg,
      .yaw_rate_dps = g_yaw_rate_deg_s,
      .zero_ready = (g_att_zero_ready != 0),
  };
  BUS_Publish(g_robot_bus.imu_state, &imu_state);
}
