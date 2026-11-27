/** Open-drain software I2C master on PB6/PB7. */
#include "i2c.h"
#include "main.h"

#define I2C_PORT GPIOB
#define SCL_PIN  GPIO_PIN_6
#define SDA_PIN  GPIO_PIN_7
#define SCL_LOW()  (I2C_PORT->BRR = SCL_PIN)
#define SDA_LOW()  (I2C_PORT->BRR = SDA_PIN)
#define SDA_HIGH() (I2C_PORT->BSRR = SDA_PIN)
#define SDA_READ() ((I2C_PORT->IDR & SDA_PIN) != 0u)

static void i2c_delay(void)
{
    for (volatile uint32_t i = 0u; i < 40u; i++)
    {
        __NOP();
    }
}

static int i2c_clock_high(void)
{
    I2C_PORT->BSRR = SCL_PIN;
    for (uint8_t attempt = 0u; attempt < 8u; attempt++)
    {
        i2c_delay();
        if ((I2C_PORT->IDR & SCL_PIN) != 0u)
        {
            return 0;
        }
    }
    return -1;
}

static int i2c_start(void)
{
    SDA_HIGH();
    i2c_delay();
    if ((i2c_clock_high() != 0) || !SDA_READ())
    {
        return -1;
    }
    SDA_LOW();
    i2c_delay();
    SCL_LOW();
    i2c_delay();
    return 0;
}

static int i2c_stop(void)
{
    SCL_LOW();
    SDA_LOW();
    i2c_delay();
    int result = i2c_clock_high();
    SDA_HIGH();
    i2c_delay();
    return ((result == 0) && SDA_READ()) ? 0 : -1;
}

/* Drive a bit or release SDA, then sample during the actual SCL high period. */
static int i2c_bit(uint8_t release)
{
    if (release != 0u)
    {
        SDA_HIGH();
    }
    else
    {
        SDA_LOW();
    }
    i2c_delay();
    if (i2c_clock_high() != 0)
    {
        return -1;
    }

    int sample = SDA_READ() ? 1 : 0;
    SCL_LOW();
    i2c_delay();
    return sample;
}

static int i2c_write_byte(uint8_t value)
{
    for (uint8_t i = 0u; i < 8u; i++)
    {
        uint8_t bit = value >> 7;
        if (i2c_bit(bit) != (int)bit)
        {
            return -1;
        }
        value = (uint8_t)(value << 1);
    }
    return (i2c_bit(1u) == 0) ? 0 : -1;
}

static int i2c_read_byte(uint8_t last, uint8_t *result)
{
    uint8_t value = 0u;
    for (uint8_t i = 0u; i < 8u; i++)
    {
        int bit = i2c_bit(1u);
        if (bit < 0)
        {
            return -1;
        }
        value = (uint8_t)(((uint32_t)value << 1) | (uint32_t)bit);
    }
    if (i2c_bit(last) != (int)last)
    {
        return -1;
    }
    *result = value;
    return 0;
}

static void i2c_recover(void)
{
    SDA_HIGH();
    for (uint8_t i = 0u; i < 9u && !SDA_READ(); i++)
    {
        SCL_LOW();
        i2c_delay();
        if (i2c_clock_high() != 0)
        {
            break;
        }
    }
    (void)i2c_stop();
}

void I2C_Soft_Init(void)
{
    GPIO_InitTypeDef pins = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    I2C_PORT->BSRR = SCL_PIN | SDA_PIN;
    pins.Pin = SCL_PIN | SDA_PIN;
    pins.Mode = GPIO_MODE_OUTPUT_OD;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(I2C_PORT, &pins);
    i2c_recover();
}

int I2C_Soft_Read(uint8_t address, uint8_t reg, uint8_t *data, uint8_t length)
{
    if ((address > 0x7Fu) || (data == NULL) || (length == 0u))
    {
        return -1;
    }

    uint8_t write_address = (uint8_t)(address << 1);
    int result = -1;
    if ((i2c_start() == 0) &&
        (i2c_write_byte(write_address) == 0) &&
        (i2c_write_byte(reg) == 0) &&
        (i2c_start() == 0) &&
        (i2c_write_byte((uint8_t)(write_address | 1u)) == 0))
    {
        result = 0;
        for (uint8_t i = 0u; i < length; i++)
        {
            uint8_t last = (i == (length - 1u)) ? 1u : 0u;
            if (i2c_read_byte(last, &data[i]) != 0)
            {
                result = -1;
                break;
            }
        }
    }

    if (i2c_stop() != 0)
    {
        i2c_recover();
        result = -1;
    }
    return result;
}
