#ifndef BUS_H
#define BUS_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    I2C_STATUS_OK = 0,
    I2C_STATUS_NACK,
    I2C_STATUS_TIMEOUT,
    I2C_STATUS_BUS_BUSY,
    I2C_STATUS_INVALID_ARGUMENT,
    I2C_STATUS_BUS_ERROR,
    I2C_STATUS_ARBITRATION_LOST,
    I2C_STATUS_NOT_INITIALIZED
} I2C_Status;

typedef I2C_Status (*I2C_RegisterReader)(uint8_t deviceAddress,
                                      uint8_t registerAddress,
                                      uint8_t *data, uint16_t length);
typedef I2C_Status (*I2C_RegisterWriter)(uint8_t deviceAddress,
                                      uint8_t registerAddress,
                                      const uint8_t *data, uint16_t length);

/* Select once before reading, or between transactions in single-threaded code.
 * NULL restores the default software I2C. Does not initialize any hardware.
 * Selection applies to all callers of I2C_RegisterRead, including AS5600. */
void I2C_SetRegisterReader(I2C_RegisterReader reader);
/* NULL restores software I2C for register writes. */
void I2C_SetRegisterWriter(I2C_RegisterWriter writer);

/* Seven-bit address. On failure data may contain a partial read.
 * Callers must publish data only after OK, including STOP success.
 * Software cleanup errors never replace the original transaction error.
 * Uses software I2C unless I2C_SetRegisterReader selects another backend. */
I2C_Status I2C_RegisterRead(uint8_t deviceAddress, uint8_t registerAddress,
                          uint8_t *data, uint16_t length);
/* Seven-bit address. Uses software I2C unless a writer backend is selected. */
I2C_Status I2C_RegisterWrite(uint8_t deviceAddress, uint8_t registerAddress,
                           const uint8_t *data, uint16_t length);

void SoftI2C_Init(void);
// Startup only, after SoftI2C_Init; assumes this is the only bus controller.
I2C_Status SoftI2C_ClearBus(void);
I2C_Status SoftI2C_Start(void);
I2C_Status SoftI2C_WriteByte(uint8_t byte);
/* Requires a successful START; does not update *data on failure. */
I2C_Status SoftI2C_ReadByte(uint8_t *data, bool sendAck);
I2C_Status SoftI2C_Stop(void);

#endif
