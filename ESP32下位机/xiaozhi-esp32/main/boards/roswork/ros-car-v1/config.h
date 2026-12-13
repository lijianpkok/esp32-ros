#pragma once

#include <stdint.h>

#include <driver/gpio.h>
#include <sdkconfig.h>

inline constexpr gpio_num_t AudioI2cSda = GPIO_NUM_1;
inline constexpr gpio_num_t AudioI2cScl = GPIO_NUM_2;
inline constexpr gpio_num_t AudioMclk = GPIO_NUM_38;
inline constexpr gpio_num_t AudioBclk = GPIO_NUM_13;
inline constexpr gpio_num_t AudioWs = GPIO_NUM_14;
inline constexpr gpio_num_t AudioDin = GPIO_NUM_12;
inline constexpr gpio_num_t AudioDout = GPIO_NUM_21;
inline constexpr int AudioSampleRate = 24000;
inline constexpr uint8_t Es8311Address = 0x18;
inline constexpr uint8_t Es7210Address = 0x40;
inline constexpr uint16_t DiagnosticsHttpPort = 8080;

#ifdef CONFIG_ROS_CAR_V1_AUDIO_RX_ONLY
inline constexpr bool AudioRxOnly = true;
#else
inline constexpr bool AudioRxOnly = false;
#endif

#ifdef CONFIG_ROS_CAR_V1_MCLK_TEST
inline constexpr bool AudioMclkTest = true;
#else
inline constexpr bool AudioMclkTest = false;
#endif
inline constexpr unsigned AudioMclkMultiplier = 256;

#ifdef CONFIG_ROS_CAR_V1_AUDIO_PATH_TEST
inline constexpr bool AudioPathTest = true;
#else
inline constexpr bool AudioPathTest = false;
#endif
inline constexpr unsigned AudioTdmSlots = 4;

inline constexpr gpio_num_t BootButtonPin = GPIO_NUM_0;
inline constexpr gpio_num_t MotorOutputPins[] = {
    GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_6, GPIO_NUM_7, GPIO_NUM_9, GPIO_NUM_10,
};
inline constexpr gpio_num_t LidarEnablePin = GPIO_NUM_40;
