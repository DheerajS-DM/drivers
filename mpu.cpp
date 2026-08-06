#include "mpu.h"

bool CustomMPU::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == MPU_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = MPU_ERROR_I2C_NACK;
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

uint8_t CustomMPU::readRegister(uint8_t reg) {
    if (iface == MPU_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = MPU_ERROR_I2C_NACK; 
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)1);
        if (wireObj->available()) return wireObj->read();
        
        lastError = MPU_ERROR_READ_TIMEOUT; 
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

bool CustomMPU::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = MPU_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = MPU_ERROR_NONE;
    return begin_common();
}

bool CustomMPU::beginSPI(uint8_t cs_pin, SPIClass *spi) {
    iface = MPU_IF_SPI;
    csPin = cs_pin;
    spiObj = spi;
    lastError = MPU_ERROR_NONE;
    
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    return begin_common();
}

bool CustomMPU::begin_common() {
    accelScale = 16384.0;
    gyroScale = 131.0;

    uint8_t whoAmI = readRegister(MPU6050_RA_WHO_AM_I);
    if (lastError != MPU_ERROR_NONE) return false;
    
    if (whoAmI != 0x68 && whoAmI != 0x70 && whoAmI != 0x71 && whoAmI != 0x73) {
        lastError = MPU_ERROR_WRONG_DEVICE;
        return false;
    }

    if (!writeRegister(MPU6050_RA_PWR_MGMT_1, 0x01)) return false;
    if (!writeRegister(MPU6050_RA_CONFIG, 0x05)) return false;

    setGyroRange(0); 
    setAccelRange(0); 

    return true;
}

void CustomMPU::setGyroRange(uint8_t range) {
    if (range > 3) range = 3;
    writeRegister(MPU6050_RA_GYRO_CONFIG, range << 3);
    switch (range) {
        case 0: gyroScale = 131.0; break;
        case 1: gyroScale = 65.5; break;
        case 2: gyroScale = 32.8; break;
        case 3: gyroScale = 16.4; break;
    }
}

void CustomMPU::setAccelRange(uint8_t range) {
    if (range > 3) range = 3;
    writeRegister(MPU6050_RA_ACCEL_CONFIG, range << 3);
    switch (range) {
        case 0: accelScale = 16384.0; break;
        case 1: accelScale = 8192.0; break;
        case 2: accelScale = 4096.0; break;
        case 3: accelScale = 2048.0; break;
    }
}

bool CustomMPU::readData() {
    lastError = MPU_ERROR_NONE;

    uint8_t ax_h, ax_l, ay_h, ay_l, az_h, az_l;
    uint8_t t_h, t_l;
    uint8_t gx_h, gx_l, gy_h, gy_l, gz_h, gz_l;

    if (iface == MPU_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(MPU6050_RA_ACCEL_XOUT_H);
        if (wireObj->endTransmission(false) != 0) {
            lastError = MPU_ERROR_I2C_NACK;
            return false;
        }

        uint8_t bytesReceived = wireObj->requestFrom(address, (uint8_t)14);
        if (bytesReceived != 14) {
            lastError = MPU_ERROR_READ_TIMEOUT;
            return false;
        }
        
        ax_h = wireObj->read(); ax_l = wireObj->read();
        ay_h = wireObj->read(); ay_l = wireObj->read();
        az_h = wireObj->read(); az_l = wireObj->read();
        t_h  = wireObj->read(); t_l  = wireObj->read();
        gx_h = wireObj->read(); gx_l = wireObj->read();
        gy_h = wireObj->read(); gy_l = wireObj->read();
        gz_h = wireObj->read(); gz_l = wireObj->read();
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(MPU6050_RA_ACCEL_XOUT_H | 0x80);
        ax_h = spiObj->transfer(0x00); ax_l = spiObj->transfer(0x00);
        ay_h = spiObj->transfer(0x00); ay_l = spiObj->transfer(0x00);
        az_h = spiObj->transfer(0x00); az_l = spiObj->transfer(0x00);
        t_h  = spiObj->transfer(0x00); t_l  = spiObj->transfer(0x00);
        gx_h = spiObj->transfer(0x00); gx_l = spiObj->transfer(0x00);
        gy_h = spiObj->transfer(0x00); gy_l = spiObj->transfer(0x00);
        gz_h = spiObj->transfer(0x00); gz_l = spiObj->transfer(0x00);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }

    int16_t ax = (int16_t)(((uint16_t)ax_h << 8) | ax_l);
    int16_t ay = (int16_t)(((uint16_t)ay_h << 8) | ay_l);
    int16_t az = (int16_t)(((uint16_t)az_h << 8) | az_l);
    int16_t tempRaw = (int16_t)(((uint16_t)t_h << 8) | t_l);
    int16_t gx = (int16_t)(((uint16_t)gx_h << 8) | gx_l);
    int16_t gy = (int16_t)(((uint16_t)gy_h << 8) | gy_l);
    int16_t gz = (int16_t)(((uint16_t)gz_h << 8) | gz_l);

    accelX = ax / accelScale;
    accelY = ay / accelScale;
    accelZ = az / accelScale;
    gyroX = gx / gyroScale;
    gyroY = gy / gyroScale;
    gyroZ = gz / gyroScale;
    temperature = (tempRaw / 340.0) + 36.53;
    
    return true;
}