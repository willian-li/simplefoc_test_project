#include "bus.h"

static I2C_RegisterReader selectedReader;
static I2C_RegisterWriter selectedWriter;

void I2C_SetRegisterReader(I2C_RegisterReader reader)
{
    selectedReader = reader;
}

void I2C_SetRegisterWriter(I2C_RegisterWriter writer)
{
    selectedWriter = writer;
}

I2C_Status I2C_RegisterRead(uint8_t deviceAddress, uint8_t registerAddress,
                          uint8_t *data, uint16_t length)
{
    uint16_t i;
    I2C_Status status;
    I2C_Status stopStatus;

    if (data == 0 || length == 0 || deviceAddress > 0x7FU) {
        return I2C_STATUS_INVALID_ARGUMENT;
    }

    if (selectedReader != 0) {
        return selectedReader(deviceAddress, registerAddress, data, length);
    }

    status = SoftI2C_Start();
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    status = SoftI2C_WriteByte((uint8_t)(deviceAddress << 1));
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    status = SoftI2C_WriteByte(registerAddress);
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    status = SoftI2C_Start();
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    status = SoftI2C_WriteByte((uint8_t)((deviceAddress << 1) | 1U));
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }

    for (i = 0; i < length; ++i) {
        bool sendAck = (i + 1U) < length;
        status = SoftI2C_ReadByte(&data[i], sendAck);
        if (status != I2C_STATUS_OK) {
            goto cleanup;
        }
    }

cleanup:
    stopStatus = SoftI2C_Stop();
    return status != I2C_STATUS_OK ? status : stopStatus;
}

I2C_Status I2C_RegisterWrite(uint8_t deviceAddress, uint8_t registerAddress,
                           const uint8_t *data, uint16_t length)
{
    uint16_t i;
    I2C_Status status;
    I2C_Status stopStatus;

    if (data == 0 || length == 0 || deviceAddress > 0x7FU) {
        return I2C_STATUS_INVALID_ARGUMENT;
    }

    if (selectedWriter != 0) {
        return selectedWriter(deviceAddress, registerAddress, data, length);
    }

    status = SoftI2C_Start();
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    status = SoftI2C_WriteByte((uint8_t)(deviceAddress << 1));
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    status = SoftI2C_WriteByte(registerAddress);
    if (status != I2C_STATUS_OK) {
        goto cleanup;
    }
    for (i = 0; i < length; ++i) {
        status = SoftI2C_WriteByte(data[i]);
        if (status != I2C_STATUS_OK) {
            goto cleanup;
        }
    }

cleanup:
    stopStatus = SoftI2C_Stop();
    return status != I2C_STATUS_OK ? status : stopStatus;
}
