# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.3.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
cmake_minimum_required(VERSION 3.13)

 # Note: WiFi and Ethernet cannot be enabled at the same time!
option(ADD_WIFI "Add WiFi networking" OFF)
option(ADD_ETHERNET "Add Ethernet networking" OFF)
option(ADD_BLUETOOTH "Add Bluetooth" OFF)
# Set LWIP_DIR below to the root path of lwIP sources when the following is set ON!
option(ADD_mDNS "Add mDNS service" OFF) 
option(ADD_MQTT "Add MQTT client API" OFF)
#
option(AddMyPlugin "Add my_plugin.c to build" on)

# 自制板 RP2354B(RP2350B + 封装内 2MB flash), 定义在 pico_board/PI_CNC_RP2354B.h
#
# 单独放在 pico_board/ 而不是 boards/: VSCode 插件会把 PICO_BOARD_HEADER_DIRS
# 下的所有 .h 都列进 Board 下拉框, 跟 grblHAL 的引脚映射 boards/PI_CNC_map.h
# 混在一起会被误选。
list(APPEND PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/pico_board)
list(REMOVE_DUPLICATES PICO_BOARD_HEADER_DIRS) # 该变量会被 SDK 写回缓存, 不去重则每次配置累积一份

# 本工程只能编 RP2354B。VSCode 插件切板时, 用正则 ^set\(PICO_BOARD\s+([^)]+)\)$
# 替换文件中第一处匹配的行(该正则没有 g 标志, 只替换一处), 并删掉 build/ 目录。
# 下面这行就是留给它改的, 改了也不生效 —— 末尾那句会强制锁回来。
set(PICO_BOARD PI_CNC_RP2354B CACHE STRING "Board type")

if(NOT PICO_BOARD STREQUAL "PI_CNC_RP2354B")
    message(WARNING
        "板卡被改成了 '${PICO_BOARD}', 已强制改回 PI_CNC_RP2354B。"
        " 本工程只支持 RP2354B(封装内 2MB flash), 换成别的板会让 flash 布局出错。"
        " 上面那行 set(PICO_BOARD ...) 可以顺手改回来。")
endif()

# 故意断行书写, 让插件的正则匹配不到这里, 于是无论上面被改成什么都锁定 RP2354B
set(PICO_BOARD
    PI_CNC_RP2354B CACHE STRING "Board type" FORCE)

include(pico_sdk_import.cmake)

if(ADD_WIFI OR ADD_ETHERNET)
    include(networking/CMakeLists.txt)
    include(webui/CMakeLists.txt)
    if(ADD_mDNS OR ADD_MQTT)
        set(LWIP_DIR ${PICO_SDK_PATH}/lib/lwip)
        include(${LWIP_DIR}/src/Filelists.cmake)
    endif()
endif()

include(grbl/CMakeLists.txt)
include(fatfs/CMakeLists.txt)
include(motors/CMakeLists.txt)
include(trinamic/CMakeLists.txt)
include(spindle/CMakeLists.txt)
include(sdcard/CMakeLists.txt)
include(keypad/CMakeLists.txt)
include(eeprom/CMakeLists.txt)
include(fans/CMakeLists.txt)
include(bluetooth/CMakeLists.txt)
include(embroidery/CMakeLists.txt)
include(plasma/CMakeLists.txt)
include(laser/CMakeLists.txt)
include(plugins/CMakeLists.txt)

project(5X)
pico_sdk_init()

if(AddMyPlugin)
    add_executable(5X
    main.c
    driver.c
    serial.c
    usb_serial.c
    stdio_usb_descriptors.c
    flash.c
    i2c.c
    spi.c
    sr16_out.c
    ioports.c
    ioports_analog.c
    tmc_uart.c
    my_plugin.c
    littlefs/lfs.c
    littlefs/lfs_util.c
    littlefs_hal.c
    )
else()
    add_executable(5X
    main.c
    driver.c
    serial.c
    usb_serial.c
    stdio_usb_descriptors.c
    flash.c
    i2c.c
    spi.c
    sr16_out.c
    ioports.c
    ioports_analog.c
    tmc_uart.c
    littlefs/lfs.c
    littlefs/lfs_util.c
    littlefs_hal.c
    )
endif()


# 在这里添加编译日期定义
string(TIMESTAMP BUILD_DATE "%Y%m%d")
target_compile_definitions(5X PUBLIC BUILD_DATE="${BUILD_DATE}")
## 添加编译日期

pico_generate_pio_header(5X ${CMAKE_CURRENT_LIST_DIR}/driverPIO.pio)

if(PICO_BOARD STREQUAL "pico" OR PICO_BOARD STREQUAL "pico_w")
target_compile_definitions(5X PUBLIC RP_MCU=2040)
if(PICO_SDK_VERSION_STRING VERSION_GREATER_EQUAL "2.1.1")
target_compile_definitions(5X PUBLIC PICO_USE_FASTEST_SUPPORTED_CLOCK=1)
endif()
else()
target_compile_definitions(5X PUBLIC RP_MCU=2350)
# 晶振启动延迟乘数，解决慢起振晶振问题（默认值6，增大可延长等待时间）
target_compile_definitions(5X PUBLIC PICO_XOSC_STARTUP_DELAY_MULTIPLIER=64)
endif()
target_compile_definitions(5X PUBLIC RP2040)
target_compile_definitions(5X PUBLIC NEW_FATFS)
#target_compile_definitions(5X PUBLIC LITTLEFS_ENABLE=1)

if(ADD_WIFI)
    target_compile_definitions(5X PUBLIC WIFI_ENABLE=1)
    target_compile_definitions(5X PUBLIC NDEBUG)
    target_sources(5X PRIVATE
     wifi.c
     dhcpserver.c
    )
    target_link_libraries(5X PRIVATE
     pico_cyw43_arch_lwip_poll
    )
endif()

if(ADD_ETHERNET)
    target_compile_definitions(5X PUBLIC ETHERNET_ENABLE=1)
    target_compile_definitions(5X PUBLIC CYW43_LWIP=0)
    target_compile_definitions(5X PUBLIC LWIP_NOASSERT)
    include(networking/wiznet/CMakeLists.txt)
    target_sources(5X PRIVATE
     w5x00_ll_driver.c
    )
    target_link_libraries(5X PRIVATE
     wiznet
     pico_lwip
     pico_lwip_nosys
    )
endif()

if(ADD_WIFI OR ADD_ETHERNET)
    target_compile_definitions(5X PUBLIC WEBUI_AUTO_REPORT_INTERVAL=0)
    if(ADD_mDNS)
        target_compile_definitions(5X PUBLIC LWIP_IGMP=1)
        target_compile_definitions(5X PUBLIC LWIP_NUM_NETIF_CLIENT_DATA=1)
        target_compile_definitions(5X PUBLIC LWIP_MDNS_RESPONDER=1)
        target_compile_definitions(5X PUBLIC MDNS_MAX_SERVICES=8)
        target_compile_definitions(5X PUBLIC MDNS_ENABLE=1)
        target_sources(5X PRIVATE
         ${lwipmdns_SRCS}
        )
    endif()
    if(ADD_MQTT)
        target_compile_definitions(5X PUBLIC MQTT_ENABLE=1)
        target_sources(5X PRIVATE
         ${lwipmqtt_SRCS}
        )
        target_link_libraries(5X PRIVATE
            pico_lwip_mqtt
        )
    endif()
    target_link_libraries(5X PRIVATE
     networking
     webui
    )
endif()

if(ADD_BLUETOOTH)
    target_compile_definitions(5X PUBLIC BLUETOOTH_ENABLE=1)
    target_compile_definitions(5X PUBLIC NDEBUG)
    target_sources(5X PRIVATE
     bt_native.c
    )
    target_include_directories(5X PRIVATE ${PICO_SDK_PATH}/lib/btstack/src)
    target_link_libraries(5X PRIVATE
     pico_btstack_classic 
     pico_btstack_ble
     pico_btstack_cyw43
    )
    if(NOT ADD_WIFI)
        target_compile_definitions(5X PUBLIC CYW43_LWIP=0)
        target_link_libraries(5X PRIVATE
         pico_cyw43_arch_poll
        )
    endif()
endif()

if(AddMyPlugin)
    target_sources(5X PRIVATE
     my_plugin.c
    )
endif()


target_include_directories(5X PRIVATE ${CMAKE_CURRENT_LIST_DIR})
if(PICO_PLATFORM STREQUAL "rp2040" OR PICO_BOARD STREQUAL "pico" OR PICO_BOARD STREQUAL "pico_w")
target_compile_definitions(5X PUBLIC RP_MCU=2040)
target_link_libraries(5X PRIVATE
 hardware_rtc
)
else()
target_compile_definitions(5X PUBLIC RP_MCU=2350)
endif()

target_link_libraries(5X PRIVATE
 grbl
 fatfs
 sdcard
 motors
 trinamic
 spindle
 keypad
 fans
 laser
 bluetooth
 eeprom
 plasma
 misc_plugins
 embroidery
 tinyusb_device_unmarked
 pico_stdlib
 pico_unique_id
 hardware_dma
 hardware_uart
 hardware_pio
 hardware_i2c
 hardware_spi
 hardware_gpio
 hardware_pwm
 hardware_clocks
 hardware_flash
 pico_multicore
)

pico_add_extra_outputs(5X)

unset(PICO_BOARD CACHE)
unset(ADD_WIFI CACHE)
unset(ADD_ETHERNET CACHE)
unset(ADD_BLUETOOTH CACHE)
unset(ADD_mDNS CACHE)
unset(AddMyPlugin CACHE)
