/*
  PI_CNC_RP2354B.h - PI_CNC 自制控制板的 Pico SDK 板卡定义

  MCU: RP2354B = RP2350B 内核 + 封装内堆叠 2MB flash, QFN-80, 48 个 GPIO

  用法: CMakeLists.txt 中 set(PICO_BOARD PI_CNC_RP2354B),
        并把本目录加入 PICO_BOARD_HEADER_DIRS。

  这里是 Pico SDK 的板卡定义, 跟 boards/PI_CNC_map.h(grblHAL 的引脚
  映射)是两回事, 所以单独放一个目录: VSCode 插件会把 PICO_BOARD_HEADER_DIRS
  下的所有 .h 都列进 Board 下拉框, 混在一起会被误选。
*/

// -----------------------------------------------------
// NOTE: THIS HEADER IS ALSO INCLUDED BY ASSEMBLER SO
//       SHOULD ONLY CONSIST OF PREPROCESSOR DIRECTIVES
// -----------------------------------------------------

// pico_cmake_set PICO_PLATFORM=rp2350

#ifndef _BOARDS_PI_CNC_RP2354B_H
#define _BOARDS_PI_CNC_RP2354B_H

// 板卡识别
#define PI_CNC_RP2354B

/* 这里不定义 PICO_RP2350A。
   SDK 用它决定 NUM_BANK0_GPIOS: 定义了是 30, 不定义是 48。
   本板主轴使能在 GPIO46、方向在 GPIO45, 一旦定义会全部编不过。*/

/* 这里也不定义任何 PICO_DEFAULT_* 引脚。
   全部 GPIO 由 boards/PI_CNC_map.h 分配, SDK 的默认引脚定义只会
   被 stdio 之类的模块拿去初始化, 反而抢引脚 —— 例如官方板把
   GPIO0/1 当默认 UART, 而本板这两脚是 AUXINPUT12/AUXINPUT11。*/

// 封装内 2MB flash。CMake 侧同步设置, 链接脚本的 FLASH LENGTH 由它决定
// pico_cmake_set_default PICO_FLASH_SIZE_BYTES = (2 * 1024 * 1024)
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)
#endif

#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1

#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 2
#endif

// RP2354 均为 A2 之后的硅片版本
// pico_cmake_set_default PICO_RP2350_A2_SUPPORTED = 1
#ifndef PICO_RP2350_A2_SUPPORTED
#define PICO_RP2350_A2_SUPPORTED 1
#endif

// 无板载 LED / SMPS 模式脚 / VBUS 检测 / VSYS 分压

#endif
