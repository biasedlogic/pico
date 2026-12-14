/*
PI_CNC 头文件

引脚分配依据原理图 SCH_ENC_PI_2 "core" 页 (2026-08-15)
括号内为原理图网络名

本板有两种形态, 由 my_machine.h 的 PI_CNC_VARIANT 选择。
两者只有 GPIO0-GPIO5 这 6 个脚不同, 其余完全一致, 差异见文件末尾。
*/

#ifndef PI_CNC_VARIANT
#error "未定义 PI_CNC_VARIANT, 请在 my_machine.h 中选择板型"
#endif

#if PI_CNC_VARIANT == 1
#define BOARD_NAME "PI_CNC SD"   // 独立控制板, 烧错固件时 $I 能看出来
#else
#define BOARD_NAME "PI_CNC"
#endif

// MPG 串口定义 (MPG_RX) —— 手轮单向, 板端只收

#define SERIAL1_PORT 1
#define UART_1_RX_PIN 27

// 步进脉冲 PIO 17-21 (X_P/Y_P/Z_P/A_P/B_P)
#define STEP_PORT GPIO_PIO
#define STEP_PINS_BASE 17

// 轴方向 12-16 (X_D/Y_D/Z_D/A_D/B_D)
#define DIRECTION_PORT GPIO_OUTPUT
#define X_DIRECTION_PIN 12
#define Y_DIRECTION_PIN 13
#define Z_DIRECTION_PIN 14
#define M3_DIRECTION_PIN 15
#define M4_DIRECTION_PIN 16
#define DIRECTION_OUTMODE GPIO_SHIFT12

// 限位组 (X/Y/Z/A/B_XIANWEI)
#define X_LIMIT_PIN 23
#define Y_LIMIT_PIN 24
#define Z_LIMIT_PIN 25
#define M3_LIMIT_PIN 26
#if !Y_GANGED
#define M4_LIMIT_PIN 30
#endif
#define LIMIT_INMODE GPIO_MAP

#define M3_AVAILABLE
#define M4_AVAILABLE

// 双Y龙门: my_machine.h 打开 Y_GANGED (要回零找正再开 Y_AUTO_SQUARE)
// 仍是五轴 XYZAB, 第5口 (B_P/B_D/B_XIANWEI) 改接第二个 Y 电机, B 变成虚拟轴:
// 坐标照算照报, 但不出脉冲、没有限位, 回零循环 $44-$49 里不能有 B。
#if Y_GANGED
// grblHAL 按 N_ABC_MOTORS = 3 把 Y2 分到 M5, 这里把 M5 接到物理第5口
#define M5_AVAILABLE
#define M5_STEP_PIN      (STEP_PINS_BASE + 4) // GPIO21; 不写的话 driver.h 默认给 +5, 即 GPIO22 主轴 PWM
#define M5_DIRECTION_PIN 16
#define M5_LIMIT_PIN     30                   // 只有开了 Y_AUTO_SQUARE 才当 Y2 限位用
// motor_pins.h 要求 B 有 M4 引脚, 所以 B 仍占着第5口的 STEP/DIR 做样子,
// driver.c 在 B_AXIS_VIRTUAL 下保证 B 从不驱动这两个脚
#define B_AXIS_VIRTUAL
#endif

#if X_GANGED || Z_GANGED
#error "本板只有第5口能借出来, 只支持双Y (Y_GANGED)"
#endif
#if Y_GANGED && STEP_INJECT_ENABLE
#error "STEP_INJECT 输出路径没有屏蔽虚拟 B, 双Y时不能打开"
#endif

// 主轴  正转=M3  反转=M4  调速=PWM
#define SPINDLE_PORT GPIO_OUTPUT
#define SPINDLE_ENABLE_PIN 46
#define SPINDLE_DIRECTION_PORT GPIO_OUTPUT
#define SPINDLE_DIRECTION_PIN 45
#define SPINDLE_PWM_PIN 22

// 主轴编码器 (ZHUZHOU_SUOYIN_IN / ZHUZHOU_MAICHONG_IN)
#if SPINDLE_ENCODER_ENABLE
#define SPINDLE_PULSE_PIN 29 // Must be an odd pin
#define SPINDLE_INDEX_PIN 28
#endif

// 冷却液  M8=FLOOD  M7=MIST
#define COOLANT_PORT GPIO_OUTPUT
#define COOLANT_FLOOD_PIN 43
#define COOLANT_MIST_PIN 44

// 辅助输出 AUX_O1-AUX_O6 => 37-42
#define AUXOUTPUT0_PORT GPIO_OUTPUT
#define AUXOUTPUT0_PIN 37

#define AUXOUTPUT1_PORT GPIO_OUTPUT
#define AUXOUTPUT1_PIN 38

#define AUXOUTPUT2_PORT GPIO_OUTPUT
#define AUXOUTPUT2_PIN 39

#define AUXOUTPUT3_PORT GPIO_OUTPUT
#define AUXOUTPUT3_PIN 40

#define AUXOUTPUT4_PORT GPIO_OUTPUT
#define AUXOUTPUT4_PIN 41

#define AUXOUTPUT5_PORT GPIO_OUTPUT
#define AUXOUTPUT5_PIN 42

// 控制输入 急停/暂停/探测

#define ESTOP_PIN AUXINPUT16_PIN     //急停 JITING

#define FEED_HOLD_PIN AUXINPUT17_PIN //暂停 ZANTING

#define PROBE_PIN AUXINPUT18_PIN     //探测 TANCE

#define AUXINPUT16_PIN 35
#define AUXINPUT17_PIN 34
#define AUXINPUT18_PIN 31

#define CYCLE_START_PIN AUXINPUT23_PIN
#define RESET_PIN AUXINPUT22_PIN

#define AUXINPUT23_PIN 33  //启动 QIDO
#define AUXINPUT22_PIN 32  //复位 FUWEI

// 通用输入 INPUT_0, INPUT_1-INPUT_6  (INPUT_1-6 对应 GPIO11 递减至 GPIO6)
// 这一段两种板型都一样

#define AUXINPUT0_PIN 36

#define AUXINPUT1_PIN 11
#define AUXINPUT2_PIN 10
#define AUXINPUT3_PIN 9
#define AUXINPUT4_PIN 8
#define AUXINPUT5_PIN 7
#define AUXINPUT6_PIN 6

// ============ 以下 GPIO0-GPIO5 是两种板型唯一的差异 ============

#if PI_CNC_VARIANT == 1

// ---- 独立控制板: 普通串口 + SD 卡 ----

// 主串口 UART0 (UART0_TX / UART0_RX)
// 用它还是 USB 收发 G 代码, 由 my_machine.h 的 USB_SERIAL_CDC 决定
#define UART_TX_PIN 0    // GPIO0 (UART0_TX)
#define UART_RX_PIN 1    // GPIO1 (UART0_RX)

// SD 卡, SPI 模式接线。GPIO2-5 正好是 SPI0 的 SCK/TX/RX/CSn 复用脚。
// 注意别照丝印名对: SD 卡的 CMD 线就是 MOSI, DATA0 线就是 MISO, 反了读不出卡。
#define SPI_PORT      0
#define SPI_SCK_PIN   2  // GPIO2 (SD_SCK)
#define SPI_MOSI_PIN  3  // GPIO3 (SD_CMD)
#define SPI_MISO_PIN  4  // GPIO4 (SD_DATA0)
#define SD_CS_PIN     5  // GPIO5 (SD_CS), 软件片选, 不走 SPI0_CSn 硬件功能

#if !SDCARD_ENABLE
#error "独立控制板必须启用 SD 卡, 请在 my_machine.h 中设置 SDCARD_ENABLE 1"
#endif

#else

// ---- 控制器内置板: GPIO0-5 全部作通用输入 ----
// INPUT_7-12 对应 GPIO5 递减至 GPIO0

#define AUXINPUT7_PIN  5
#define AUXINPUT8_PIN  4
#define AUXINPUT9_PIN  3
#define AUXINPUT10_PIN 2
#define AUXINPUT11_PIN 1
#define AUXINPUT12_PIN 0

// GPIO0/1 已经作输入了, 没有普通串口可用
#if !USB_SERIAL_CDC
#error "控制器内置板没有普通串口引脚, 必须用 USB 通讯 (USB_SERIAL_CDC 1)"
#endif
#if SDCARD_ENABLE
#error "控制器内置板没有 SD 卡, 请关掉 my_machine.h 中的 SDCARD_ENABLE"
#endif

#endif // PI_CNC_VARIANT
