#include "Gamepad.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 发送端用小端发 float，这里按字节拼回 uint32 再 memcpy 到 float，
 * 避免直接对 uint8_t* 强转 float*（会踩非对齐访问）。 */
static float Gamepad_Read_Float(const uint8_t *p)
{
  const uint32_t bit = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  float value;
  memcpy(&value, &bit, sizeof(value));
  return value;
}

uint16_t Gamepad_Crc(const uint8_t *data, uint16_t len)
{
  uint16_t crc = Gamepad_CRC_INIT;

  if (data == NULL || len == 0)
  {
    return crc;
  }

  /* 位运算版：34 字节 × 8 次 = 272 次循环/帧，250 Hz 下约 7 万次/秒，
   * 480 MHz 的 M7 上可以忽略，不值得为它加 512 字节查表。 */
  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);

    for (uint8_t bit = 0; bit < 8; bit++)
    {
      crc = (crc & 0x8000) ? (uint16_t)((uint16_t)(crc << 1) ^ Gamepad_CRC_POLY)
                            : (uint16_t)(crc << 1);
    }
  }

  return crc;
}

/* CRC 失败说明这个 AA55 是数据里的巧合，不是真帧头。
 * 左移一字节重新找下一个 AA55，而不是清空重来 ——
 * 清空的话丢一个字节就要等 36 字节才能恢复。 */
static void Gamepad_Resync(uint8_t *buf, uint8_t len, uint8_t *fill)
{
  for (uint8_t i = 1; (uint8_t)(i + 1) < len; i++)
  {
    if (buf[i] == Gamepad_HEAD0 && buf[i + 1] == Gamepad_HEAD1)
    {
      memmove(buf, &buf[i], (size_t)(len - i));
      *fill = (uint8_t)(len - i);
      return;
    }
  }

  *fill = 0;
}

static uint8_t Gamepad_Deliver(Gamepad_Parser_s *parser, Gamepad_Frame_Cb cb,
                               void *user)
{
  const uint8_t *p = parser->buf;

  /* CRC 覆盖 [0, 34)：帧头 2 + 8 个 float 共 34 字节。
   * 校验值本身在 p[34] / p[35]，不能算进 CRC 里。 */
  const uint16_t crc = Gamepad_Crc(p, (uint16_t)(Gamepad_FRAME_SIZE - 2));
  const uint16_t stored =
      (uint16_t)((uint16_t)p[Gamepad_FRAME_SIZE - 2] |
                 ((uint16_t)p[Gamepad_FRAME_SIZE - 1] << 8));

  if (crc != stored)
  {
    parser->crc_errors++;
    Gamepad_Resync(parser->buf, (uint8_t)Gamepad_FRAME_SIZE, &parser->fill);
    return 0;
  }

  Gamepad_Frame_s frame;
  frame.lx = Gamepad_Read_Float(&p[2]);
  frame.ly = Gamepad_Read_Float(&p[6]);
  frame.rx = Gamepad_Read_Float(&p[10]);
  frame.ry = Gamepad_Read_Float(&p[14]);
  frame.lt = Gamepad_Read_Float(&p[18]);
  frame.rt = Gamepad_Read_Float(&p[22]);
  frame.buttons = (uint16_t)Gamepad_Read_Float(&p[26]);
  frame.valid = (Gamepad_Read_Float(&p[30]) != 0.0f) ? 1 : 0;

  parser->frames++;
  parser->fill = 0;

  if (cb != NULL)
  {
    cb(&frame, user);
  }

  return 1;
}

void Gamepad_Init(Gamepad_Parser_s *parser)
{
  if (parser == NULL)
  {
    return;
  }

  memset(parser, 0, sizeof(Gamepad_Parser_s));
}

uint32_t Gamepad_Feed(Gamepad_Parser_s *parser, const uint8_t *data, uint32_t len,
                      Gamepad_Frame_Cb cb, void *user)
{
  uint32_t frames = 0;

  if (parser == NULL || data == NULL || len == 0)
  {
    return 0;
  }

  for (uint32_t i = 0; i < len; i++)
  {
    const uint8_t byte = data[i];

    if (parser->fill == 0)
    {
      if (byte == Gamepad_HEAD0)
      {
        parser->buf[0] = byte;
        parser->fill = 1;
      }
      continue;
    }

    if (parser->fill == 1U)
    {
      if (byte == Gamepad_HEAD1)
      {
        parser->buf[1] = byte;
        parser->fill = 2;
      }
      /* AA AA 55 这种情况：第二个 AA 才是真帧头的开始，所以要把它
       * 留在 buf[0] 继续等 55。只有既不是 55 也不是 AA 的字节才清零。 */
      else if (byte != Gamepad_HEAD0)
      {
        parser->fill = 0;
      }
      continue;
    }

    parser->buf[parser->fill] = byte;
    parser->fill++;

    /* 攒够一整帧才交付，这里是 FRAME_SIZE(36) 不是 PAYLOAD_SIZE(32) */
    if (parser->fill < Gamepad_FRAME_SIZE)
    {
      continue;
    }

    frames += Gamepad_Deliver(parser, cb, user);
  }

  return frames;
}
