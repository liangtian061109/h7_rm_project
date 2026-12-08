#ifndef POWER_METER_H
#define POWER_METER_H

#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>

#define POWER_METER_ID_VI 0x300u  /* 电压、电流、状态反馈 ID */
#define POWER_METER_ID_PE 0x301u  /* 功率、电能反馈 ID */
#define POWER_METER_ID_CMD 0x310u /* 控制命令 ID */
#define POWER_METER_TIMEOUT_MS 300u /* 10 Hz 发送，超过 300 ms 判掉线 */

#define POWER_METER_STATUS_VALID_BIT (1u << 0) /* Bit0: INA226 数据有效 */

typedef struct {
  float voltage;   /* 母线电压 (V) */
  float current;   /* 电流 (A)，正负号表示方向 */
  float power;     /* 瞬时功率 (W)，正负号表示方向 */
  float energy;    /* 本次上电累计电能 (Wh) */
  uint16_t status; /* 状态位 */
} PowerMeter_Measure_s;

typedef struct {
  FDCAN_HandleTypeDef *handle;
  CAN_Instance *can_vi; /* 电压电流反馈 CAN 实例 (0x300) */
  CAN_Instance *can_pe; /* 功率电能反馈 CAN 实例 (0x301) */
  PowerMeter_Measure_s measure;
  uint32_t rx_count;
  uint32_t last_rx_tick;
} Power_Meter_Instance;

Power_Meter_Instance *POWER_Init(FDCAN_HandleTypeDef *handle);
bool POWER_IsOnline(const Power_Meter_Instance *pm);
bool POWER_DataValid(const Power_Meter_Instance *pm);

#endif /* POWER_METER_H */
