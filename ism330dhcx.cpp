#include "ism330dhcx.h"

bool CustomISM330DHCX::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == ISM330DHCX_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = ISM330DHCX_ERROR_I2C_NACK;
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

uint8_t CustomISM330DHCX::readRegister(uint8_t reg) {
    if (iface == ISM330DHCX_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = ISM330DHCX_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)1);
        if (wireObj->available()) return wireObj->read();
        lastError = ISM330DHCX_ERROR_TIMEOUT;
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

bool CustomISM330DHCX::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = ISM330DHCX_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = ISM330DHCX_ERROR_NONE;
    return begin_common();
}

bool CustomISM330DHCX::beginSPI(uint8_t cs_pin, SPIClass *spi) {
    iface = ISM330DHCX_IF_SPI;
    csPin = cs_pin;
    spiObj = spi;
    lastError = ISM330DHCX_ERROR_NONE;
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    return begin_common();
}

bool CustomISM330DHCX::begin_common() {
    uint8_t whoami = readRegister(ISM330DHCX_WHO_AM_I);
    if (lastError != ISM330DHCX_ERROR_NONE) return false;

    if (whoami != 0x6B) {
        lastError = ISM330DHCX_ERROR_WRONG_DEVICE;
        return false;
    }

    // CTRL3_C: BDU=1, IF_INC=1
    writeRegister(ISM330DHCX_CTRL3_C, 0x44);

    // Accel config (CTRL1_XL): 104Hz, 4g
    writeRegister(ISM330DHCX_CTRL1_XL, 0x48);
    accScale = 32768.0 / 4.0;

    // Gyro config (CTRL2_G): 104Hz, 2000dps
    writeRegister(ISM330DHCX_CTRL2_G, 0x4C);
    gyroScale = 32768.0 / 2000.0;

    return true;
}

bool CustomISM330DHCX::readData() {
    lastError = ISM330DHCX_ERROR_NONE;
    uint8_t buf[12];

    if (iface == ISM330DHCX_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(ISM330DHCX_OUTX_L_G);
        if (wireObj->endTransmission(false) != 0) {
            lastError = ISM330DHCX_ERROR_I2C_NACK;
            return false;
        }

        uint8_t bytesReceived = wireObj->requestFrom(address, (uint8_t)12);
        if (bytesReceived != 12) {
            lastError = ISM330DHCX_ERROR_TIMEOUT;
            return false;
        }

        for (int i = 0; i < 12; i++) {
            buf[i] = wireObj->read();
        }
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(ISM330DHCX_OUTX_L_G | 0x80);
        for (int i = 0; i < 12; i++) {
            buf[i] = spiObj->transfer(0x00);
        }
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }

    int16_t gx = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
    int16_t gy = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
    int16_t gz = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

    int16_t ax = (int16_t)(((uint16_t)buf[7] << 8) | buf[6]);
    int16_t ay = (int16_t)(((uint16_t)buf[9] << 8) | buf[8]);
    int16_t az = (int16_t)(((uint16_t)buf[11] << 8) | buf[10]);

    accelX = ax / accScale;
    accelY = ay / accScale;
    accelZ = az / accScale;

    gyroX = gx / gyroScale;
    gyroY = gy / gyroScale;
    gyroZ = gz / gyroScale;

    return true;
}
