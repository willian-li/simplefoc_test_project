#include <Arduino.h>
#include "bus.h"

#define SOFT_I2C_SCL_PIN GPIO_PIN_2
#define SOFT_I2C_SDA_PIN GPIO_PIN_3
#define SOFT_I2C_HALF_PERIOD_US 5U
#define SOFT_I2C_CLOCK_STRETCH_TIMEOUT_US 25000U

static bool cycleCounterEnabled;

static void enable_cycle_counter(void)
{
    if (!cycleCounterEnabled) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        cycleCounterEnabled = true;
    }
}

static uint32_t cycles_per_us(void)
{
    uint32_t cycles = SystemCoreClock / 1000000U;
    return cycles == 0 ? 1U : cycles;
}

static void delay_us(uint32_t microseconds)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = cycles_per_us() * microseconds;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
    }
}

static void set_scl(bool release)
{
    HAL_GPIO_WritePin(GPIOA, SOFT_I2C_SCL_PIN,
                     release ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void set_sda(bool release)
{
    HAL_GPIO_WritePin(GPIOA, SOFT_I2C_SDA_PIN,
                     release ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool release_scl(void)
{
    uint32_t start;
    uint32_t timeout;

    set_scl(true);
    start = DWT->CYCCNT;
    timeout = cycles_per_us() * SOFT_I2C_CLOCK_STRETCH_TIMEOUT_US;
    while (HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SCL_PIN) != GPIO_PIN_SET) {
        if ((uint32_t)(DWT->CYCCNT - start) >= timeout) {
            return false;
        }
    }

    return true;
}

I2C_Status SoftI2C_ClearBus(void)
{
    enable_cycle_counter();
    set_sda(true);
    if (!release_scl()) return I2C_STATUS_TIMEOUT;
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    if (HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SDA_PIN) == GPIO_PIN_SET)
        return I2C_STATUS_OK;

    // Finish a slave read interrupted by an MCU reset. SDA remains released
    // so the slave sees a NACK when it reaches the acknowledgement clock.
    for (uint8_t pulse = 0; pulse < 9; ++pulse) {
        set_scl(false);
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        if (!release_scl()) return I2C_STATUS_TIMEOUT;
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        if (HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SDA_PIN) == GPIO_PIN_SET) break;
    }

    // Form STOP with SDA falling while SCL is LOW, then rising with SCL HIGH.
    set_scl(false);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    const I2C_Status status = SoftI2C_Stop();
    if (status != I2C_STATUS_OK) return status;
    return HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SDA_PIN) == GPIO_PIN_SET
        ? I2C_STATUS_OK : I2C_STATUS_BUS_BUSY;
}

I2C_Status SoftI2C_Start(void)
{
    enable_cycle_counter();
    set_sda(true);
    if (!release_scl()) {
        return I2C_STATUS_TIMEOUT;
    }
    delay_us(SOFT_I2C_HALF_PERIOD_US);

    if (HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SDA_PIN) != GPIO_PIN_SET) {
        set_scl(false);
        return I2C_STATUS_BUS_BUSY;
    }

    set_sda(false);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    set_scl(false);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    return I2C_STATUS_OK;
}

I2C_Status SoftI2C_WriteByte(uint8_t byte)
{
    uint8_t bit;

    for (bit = 0; bit < 8; ++bit) {
        set_sda((byte & 0x80U) != 0);
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        if (!release_scl()) {
            set_scl(false);
            set_sda(true);
            return I2C_STATUS_TIMEOUT;
        }
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        set_scl(false);
        byte <<= 1;
    }

    set_sda(true);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    if (!release_scl()) {
        set_scl(false);
        return I2C_STATUS_TIMEOUT;
    }
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    bit = HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SDA_PIN) == GPIO_PIN_RESET;
    set_scl(false);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    return bit != 0 ? I2C_STATUS_OK : I2C_STATUS_NACK;
}

I2C_Status SoftI2C_ReadByte(uint8_t *data, bool sendAck)
{
    uint8_t value = 0;
    uint8_t bit;

    if (data == 0) {
        return I2C_STATUS_INVALID_ARGUMENT;
    }

    set_sda(true);
    for (bit = 0; bit < 8; ++bit) {
        if (!release_scl()) {
            set_scl(false);
            set_sda(true);
            return I2C_STATUS_TIMEOUT;
        }
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        value = (uint8_t)((value << 1) |
                 (HAL_GPIO_ReadPin(GPIOA, SOFT_I2C_SDA_PIN) == GPIO_PIN_SET));
        set_scl(false);
        delay_us(SOFT_I2C_HALF_PERIOD_US);
    }

    set_sda(!sendAck);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    if (!release_scl()) {
        set_scl(false);
        set_sda(true);
        return I2C_STATUS_TIMEOUT;
    }
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    set_scl(false);
    set_sda(true);
    delay_us(SOFT_I2C_HALF_PERIOD_US);

    *data = value;
    return I2C_STATUS_OK;
}

I2C_Status SoftI2C_Stop(void)
{
    enable_cycle_counter();
    set_sda(false);
    delay_us(SOFT_I2C_HALF_PERIOD_US);
    if (release_scl()) {
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        set_sda(true);
        delay_us(SOFT_I2C_HALF_PERIOD_US);
        return I2C_STATUS_OK;
    } else {
        set_sda(true);
        return I2C_STATUS_TIMEOUT;
    }
}


// Arduino entry point; open-drain lines require external pull-ups.
void SoftI2C_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    enable_cycle_counter();
}
