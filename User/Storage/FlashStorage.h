/**
  ******************************************************************************
  * @file    FlashStorage.h
  * @brief   Non-volatile motor parameters and node configuration.
  *
  * The STM32F103C6T6 has 32 KB of flash organised in 1 KB pages.  The last
  * two pages are reserved:
  *   page 30 (0x08007800) : MotorParams
  *   page 31 (0x08007C00) : DeviceConfig
  * The linker script therefore limits the application to 30 KB.
  ******************************************************************************
  */
#ifndef __FLASH_STORAGE_H
#define __FLASH_STORAGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "app_config.h"

#define FLASH_PARAM_VERSION     0x00010002u
#define FLASH_CONFIG_VERSION    0x00010001u

/** Calibration and control parameters. */
typedef struct
{
    uint32_t magic;
    uint32_t version;
    int32_t  pole_pairs;
    float    zero_electric_angle;
    int32_t  sensor_direction;
    float    sensor_offset;
    float    voltage_limit;
    float    velocity_limit;
    float    ratchet_step;
    float    ratchet_stiffness;
    float    ratchet_damping;
    float    vel_kp;
    float    vel_ki;
    float    pos_kp;
    uint32_t checksum;
} MotorParams;

/** Node identity and default operating mode. */
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint8_t  node_id;
    uint8_t  default_mode;
    uint8_t  legacy_enable;
    uint8_t  reserved;
    uint32_t checksum;
} DeviceConfig;

/** @brief Fill both structures with the compile-time defaults. */
void Flash_LoadDefaults(MotorParams *params, DeviceConfig *config);

/** @return 0 if a valid parameter block was read, -1 otherwise. */
int  Flash_ReadMotorParams(MotorParams *params);
int  Flash_SaveMotorParams(const MotorParams *params);
int  Flash_SaveSettings(const MotorParams *params, const DeviceConfig *config);

int  Flash_ReadDeviceConfig(DeviceConfig *config);
int  Flash_SaveDeviceConfig(const DeviceConfig *config);
#ifdef __cplusplus
}
#endif

#endif /* __FLASH_STORAGE_H */
