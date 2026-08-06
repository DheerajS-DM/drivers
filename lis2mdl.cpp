#include "lis2mdl.h"

bool CustomLIS2MDL::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == LIS2MDL_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = LIS2MDL_ERROR_I2C_NACK;
            return false;
        }
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(reg & ~0x80);
        spiObj->transfer(data);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }
    return true;
}

uint8_t CustomLIS2MDL::readRegister(uint8_t reg) {
    if (iface == LIS2MDL_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = LIS2MDL_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)1);
        if (wireObj->available()) return wireObj->read();
        lastError = LIS2MDL_ERROR_TIMEOUT;
        return 0;
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(reg | 0x80);
        uint8_t val = spiObj->transfer(0x00);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
        return val;
    }
}

bool CustomLIS2MDL::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = LIS2MDL_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = LIS2MDL_ERROR_NONE;
    return begin_common();
}

bool CustomLIS2MDL::beginSPI(uint8_t cs_pin, SPIClass *spi) {
    iface = LIS2MDL_IF_SPI;
    csPin = cs_pin;
    spiObj = spi;
    lastError = LIS2MDL_ERROR_NONE;
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    return begin_common();
}

bool CustomLIS2MDL::begin_common() {
    uint8_t whoami = readRegister(LIS2MDL_REG_WHO_AM_I);
    if (lastError != LIS2MDL_ERROR_NONE) return false;

    if (whoami != 0x40) {
        lastError = LIS2MDL_ERROR_WRONG_DEVICE;
        return false;
    }

    // Set to continuous mode
    writeRegister(LIS2MDL_REG_CFG_A, 0x00);
    // BDU enable
    writeRegister(LIS2MDL_REG_CFG_C, 0x10);

    return true;
}

bool CustomLIS2MDL::readData() {
    lastError = LIS2MDL_ERROR_NONE;

    uint8_t xl, xh, yl, yh, zl, zh;

    if (iface == LIS2MDL_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(LIS2MDL_REG_OUTX_L);
        if (wireObj->endTransmission(false) != 0) {
            lastError = LIS2MDL_ERROR_I2C_NACK;
            return false;
        }

        uint8_t bytesReceived = wireObj->requestFrom(address, (uint8_t)6);
        if (bytesReceived != 6) {
            lastError = LIS2MDL_ERROR_TIMEOUT;
            return false;
        }

        xl = wireObj->read(); xh = wireObj->read();
        yl = wireObj->read(); yh = wireObj->read();
        zl = wireObj->read(); zh = wireObj->read();
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(LIS2MDL_REG_OUTX_L | 0xC0); // Read bit + Auto-increment
        xl = spiObj->transfer(0x00); xh = spiObj->transfer(0x00);
        yl = spiObj->transfer(0x00); yh = spiObj->transfer(0x00);
        zl = spiObj->transfer(0x00); zh = spiObj->transfer(0x00);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }

    int16_t x = (int16_t)(((uint16_t)xh << 8) | xl);
    int16_t y = (int16_t)(((uint16_t)yh << 8) | yl);
    int16_t z = (int16_t)(((uint16_t)zh << 8) | zl);

    magX = (float)x * 1.5f / 1000.0f;
    magY = (float)y * 1.5f / 1000.0f;
    magZ = (float)z * 1.5f / 1000.0f;

    return true;
}
