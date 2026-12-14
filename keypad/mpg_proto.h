/*
  mpg_proto.h - 串口手轮协议, 发送端 (STM32F030) 与接收端 (PI_CNC) 共用

  !! 两边各有一份, 内容必须逐字一致 !!
     PI_CNC:  pico/keypad/mpg_proto.h
     F030:    F030_MPG/Core/Inc/mpg_proto.h

  物理层: RS232 单向, 手轮 -> 控制器, 38400 8N1。
  发送端每 10ms 定时发一帧, 不管有没有变化, 兼作心跳。

  帧格式, 8 字节:

    [0]    0xA5         同步
    [1]    0x02         协议版本, 兼作第二个同步字节
    [2]    SEQ          帧序号, 每帧 +1, 回绕
    [3][4] COUNT        手轮累计格数, uint16 小端, 回绕; 只在 ON 档累加
    [5]    STATE        bit0-2 轴      0=无 1=X 2=Y 3=Z 4=A 5=B
                        bit3-4 倍率档  0=x1 1=x10 2=x100 3=没读到
                        bit5   ON      手轮开关在 ON 档
                        bit6   BOOT    发送端刚启动: 开始发帧后的前 500ms 为 1
                        bit7   保留, 恒为 0
    [6][7] CRC          CRC-16/CCITT-FALSE, 覆盖 [0]..[5], 小端

  发的是绝对计数而不是增量: 接收端用前后两帧相减, 丢帧不丢格。
  BOOT 期间接收端只把当前计数当作新基准、不产生运动 —— 否则发送端
  复位后计数从 0 重来, 会被当成一次反向大位移。
*/

#ifndef _MPG_PROTO_H_
#define _MPG_PROTO_H_

#include <stdint.h>

#define MPG_BAUDRATE        38400
#define MPG_FRAME_PERIOD_MS 10
#define MPG_BOOT_MS         500 // 开始发帧后 BOOT 位保持的时长

#define MPG_SYNC            0xA5
#define MPG_VERSION         0x02
#define MPG_FRAME_LEN       8

#define MPG_ST_AXIS_MASK    0x07
#define MPG_ST_MULT_SHIFT   3
#define MPG_ST_MULT_MASK    0x18
#define MPG_ST_ON           0x20
#define MPG_ST_BOOT         0x40
#define MPG_ST_RESERVED     0x80

#define MPG_AXIS_NONE       0 // 1..5 = X Y Z A B
#define MPG_AXIS_MAX        5
#define MPG_MULT_NONE       3 // 没读到倍率档

// CRC-16/CCITT-FALSE: 多项式 0x1021, 初值 0xFFFF, 不反射, 结果不异或。
// 标准校验值 "123456789" -> 0x29B1。
// 强制内联: 接收端在放进 RAM 的串口中断里调用它。
static inline __attribute__((always_inline)) uint16_t mpg_crc16 (const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFF;

    while(len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for(uint_fast8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }

    return crc;
}

#endif // _MPG_PROTO_H_
