/** AS5600 status and multi-turn angle tracking. */
#include "MagneticSensor.h"
#include "foc_utils.h"
#include "app_config.h"
#include "i2c.h"

#define AS5600_STATUS_REGISTER  0x0Bu
#define AS5600_MAGNET_PRESENT   0x20u
#define AS5600_MAGNET_RANGE     0x18u

long cpr = AS5600_CPR;
float full_rotation_offset;
float angle_prev;
uint8_t magnetic_sensor_ok;

static uint16_t previous_raw;
static uint8_t have_sample;
static uint32_t last_update_ms;

void MagneticSensor_Init(void)
{
    have_sample = 0u;
    magnetic_sensor_ok = 0u;
    full_rotation_offset = 0.0f;
    angle_prev = 0.0f;
    (void)MagneticSensor_Update();
}

int MagneticSensor_Update(void)
{
    uint8_t sample[3];
    magnetic_sensor_ok = 0u;
    if ((I2C_Soft_Read(AS5600_I2C_ADDR, AS5600_STATUS_REGISTER,
                       sample, sizeof(sample)) != 0) ||
        ((sample[0] & (AS5600_MAGNET_PRESENT | AS5600_MAGNET_RANGE)) !=
          AS5600_MAGNET_PRESENT))
    {
        return -1;
    }

    uint16_t raw = (uint16_t)(((uint16_t)(sample[1] & 0x0Fu) << 8) | sample[2]);
    uint32_t now = HAL_GetTick();
    int32_t delta = (int32_t)raw - (int32_t)previous_raw;
    if (have_sample == 0u)
    {
        delta = raw;
        have_sample = 1u;
    }
    else
    {
        if (delta > (AS5600_CPR / 2))
        {
            delta -= AS5600_CPR;
        }
        else if (delta < -(AS5600_CPR / 2))
        {
            delta += AS5600_CPR;
        }

        if (((now - last_update_ms) <= 20u) && ((delta > 1024) || (delta < -1024)))
        {
            return -1;
        }
    }

    full_rotation_offset += (float)delta * (_2PI / (float)AS5600_CPR);
    previous_raw = raw;
    last_update_ms = now;
    angle_prev = full_rotation_offset;
    magnetic_sensor_ok = 1u;
    return 0;
}

float getAngle(void)
{
    return angle_prev;
}

uint8_t MagneticSensor_IsOk(void)
{
    return magnetic_sensor_ok;
}
