#ifndef GIMBAL_LINK_H
#define GIMBAL_LINK_H

#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>

#define BOARD_LINK_ID_RX      0x401 /* 收云台指令 */
#define BOARD_LINK_ID_TX      0x402 /* 发底盘状态 */
#define BOARD_LINK_TIMEOUT_MS 50    /* 50ms 没收到判离线急停 */

typedef struct {
  float vx_mm;
  float vy_mm;
  float yaw_deg;
  uint8_t mode;
  uint8_t seq;
} Gimbal_Link_Cmd;

typedef struct {
  FDCAN_HandleTypeDef *handle;
  CAN_Instance *can_rx;
  Gimbal_Link_Cmd cmd;
  uint32_t rx_count;
  uint32_t last_rx_tick;
  uint8_t tx_seq;
} Gimbal_Link_Instance;

Gimbal_Link_Instance *Gimbal_Link_Init(FDCAN_HandleTypeDef *handle);
bool Gimbal_Link_IsOnline(const Gimbal_Link_Instance *link);
HAL_StatusTypeDef Gimbal_Link_Send_Status(Gimbal_Link_Instance *link,
                                          float wz_real_rad_s,
                                          uint8_t status);

#endif
