#ifndef GAMEPAD_H
#define GAMEPAD_H

#include <stdint.h>
#include  "bsp_uart.h"

/* F407 发送端（Lib_Mid/Src/gamepad.c）的 36 字节帧，逐字节对应，
 * 改这里要同步改那边。
 *
 *   偏移 0   : AA 55
 *   偏移 2   : 8 个 float32 小端 —— LX LY RX RY LT RT buttons valid
 *   偏移 34  : CRC16-CCITT（poly 0x1021 / init 0xFFFF / 不反射 / 不异或输出）
 *              覆盖范围是 [0, 34)，含帧头这两字节
 *
 */

#define Gamepad_CHANNELS 8
#define Gamepad_PAYLOAD_SIZE (Gamepad_CHANNELS * 4)
#define Gamepad_FRAME_SIZE (2 + Gamepad_PAYLOAD_SIZE + 2) /* 36 */

#define Gamepad_HEAD0 0xAA
#define Gamepad_HEAD1 0x55
#define Gamepad_CRC_INIT 0xFFFF
#define Gamepad_CRC_POLY 0x1021

typedef struct {
  float lx;
  float ly;
  float rx;
  float ry;
  float lt;
  float rt;
  uint16_t buttons; /* 16 位按键位图 */
  uint8_t valid;    /* 1 = 发送端 USB 在线且收到过报告 */
} Gamepad_Frame_s;

typedef struct {
  uint8_t buf[Gamepad_FRAME_SIZE];
  uint8_t fill;
  uint32_t frames;     /* 累计有效帧 */
  uint32_t crc_errors; /* CRC 失败次数，正常为 0 */
} Gamepad_Parser_s;

/* 收到一整帧且 CRC 通过时回调，在调用 Gamepad_Feed 的任务上下文里执行 */
typedef void (*Gamepad_Frame_Cb)(const Gamepad_Frame_s *frame, void *user);

uint16_t Gamepad_Crc(const uint8_t *data, uint16_t len);

void Gamepad_Init(Gamepad_Parser_s *parser);

/* 喂任意长度的字节流，返回本次解出的有效帧数。
 * 内部带重同步：CRC 失败时左移一字节重新找 AA55，
 * 丢一两个字节后 1~2 帧内自愈，不会永久错位。 */
uint32_t Gamepad_Feed(Gamepad_Parser_s *parser, const uint8_t *data, uint32_t len,
                      Gamepad_Frame_Cb cb, void *user);

#endif /* GAMEPAD_H */
