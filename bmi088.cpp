#include "bmi088.h"

bool CustomBMI088::writeRegister(uint8_t addr, uint8_t cs, uint8_t reg, uint8_t data) {
    if (iface == BMI088_IF_I2C) {
        wireObj->beginTransmission(addr);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = BMI088_ERROR_I2C_NACK;
            return false;
        }
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(cs, LOW);
        spiObj->transfer(reg & ~0x80);
        spiObj->transfer(data);
        digitalWrite(cs, HIGH);
        spiObj->endTransaction();
    }
    return true;
}

uint8_t CustomBMI088::readRegister(uint8_t addr, uint8_t cs, uint8_t reg, bool isAccelSPI) {
    if (iface == BMI088_IF_I2C) {
        wireObj->beginTransmission(addr);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = BMI088_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(addr, (uint8_t)1);
        if (wireObj->available()) return wireObj->read();
        lastError = BMI088_ERROR_TIMEOUT;
        return 0;
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(cs, LOW);
        spiObj->transfer(reg | 0x80);
        if (isAccelSPI) {
            spiObj->transfer(0x00);
        }
        uint8_t val = spiObj->transfer(0x00);
        digitalWrite(cs, HIGH);
        spiObj->endTransaction();
        return val;
    }
}

bool CustomBMI088::beginI2C(uint8_t acc_addr, uint8_t gyro_addr, TwoWire *wire) {
    iface = BMI088_IF_I2C;
    accAddr = acc_addr;
    gyroAddr = gyro_addr;
    wireObj = wire;
    lastError = BMI088_ERROR_NONE;
    return begin_common();
}

bool CustomBMI088::beginSPI(uint8_t acc_cs, uint8_t gyro_cs, SPIClass *spi) {
    iface = BMI088_IF_SPI;
    accCsPin = acc_cs;
    gyroCsPin = gyro_cs;
    spiObj = spi;
    lastError = BMI088_ERROR_NONE;
    
    pinMode(accCsPin, OUTPUT);
    digitalWrite(accCsPin, HIGH);
    pinMode(gyroCsPin, OUTPUT);
    digitalWrite(gyroCsPin, HIGH);
    
    return begin_common();
}

bool CustomBMI088::begin_common() {
    accScale = 32768.0 / 6.0; // Assume 6G range
    gyroScale = 32768.0 / 2000.0; // Assume 2000 dps range

    if (iface == BMI088_IF_SPI) {
        // Dummy read to switch accel to SPI mode
        readRegister(accAddr, accCsPin, BMI088_ACC_CHIP_ID_REG, false);
    }
    delay(10);

    uint8_t accId = readRegister(accAddr, accCsPin, BMI088_ACC_CHIP_ID_REG, iface == BMI088_IF_SPI);
    uint8_t gyroId = readRegister(gyroAddr, gyroCsPin, BMI088_GYRO_CHIP_ID_REG, false); // gyro SPI doesn't need dummy
    
    if (accId != BMI088_ACC_CHIP_ID || gyroId != BMI088_GYRO_CHIP_ID) {
        lastError = BMI088_ERROR_WRONG_DEVICE;
        return false;
    }

    // Turn on Accel
    writeRegister(accAddr, accCsPin, BMI088_ACC_PWR_CTRL, 0x04);
    delay(50);
    writeRegister(accAddr, accCsPin, BMI088_ACC_PWR_CONF, 0x00);
    delay(50);
    
    // Configure Accel (Range 6G: 0x01)
    writeRegister(accAddr, accCsPin, BMI088_ACC_RANGE, 0x01);

    // Configure Gyro (Range 2000 dps: 0x00)
    writeRegister(gyroAddr, gyroCsPin, BMI088_GYRO_RANGE_REG, 0x00);

    return true;
}

bool CustomBMI088::readData() {
    lastError = BMI088_ERROR_NONE;
    
    uint8_t ax_l, ax_h, ay_l, ay_h, az_l, az_h;
    
    if (iface == BMI088_IF_I2C) {
        wireObj->beginTransmission(accAddr);
        wireObj->write(BMI088_ACC_DATA_X_LSB);
        if (wireObj->endTransmission(false) != 0) {
            lastError = BMI088_ERROR_I2C_NACK;
            return false;
        }
        uint8_t bytesReceived = wireObj->requestFrom(accAddr, (uint8_t)6);
        if (bytesReceived != 6) return false;
        ax_l = wireObj->read(); ax_h = wireObj->read();
        ay_l = wireObj->read(); ay_h = wireObj->read();
        az_l = wireObj->read(); az_h = wireObj->read();
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(accCsPin, LOW);
        spiObj->transfer(BMI088_ACC_DATA_X_LSB | 0x80);
        spiObj->transfer(0x00); // dummy byte
        ax_l = spiObj->transfer(0x00); ax_h = spiObj->transfer(0x00);
        ay_l = spiObj->transfer(0x00); ay_h = spiObj->transfer(0x00);
        az_l = spiObj->transfer(0x00); az_h = spiObj->transfer(0x00);
        digitalWrite(accCsPin, HIGH);
        spiObj->endTransaction();
    }
    
    uint8_t gx_l, gx_h, gy_l, gy_h, gz_l, gz_h;
    
    if (iface == BMI088_IF_I2C) {
        wireObj->beginTransmission(gyroAddr);
        wireObj->write(BMI088_GYRO_RATE_X_LSB);
        if (wireObj->endTransmission(false) != 0) {
            lastError = BMI088_ERROR_I2C_NACK;
            return false;
        }
        uint8_t bytesReceived = wireObj->requestFrom(gyroAddr, (uint8_t)6);
        if (bytesReceived != 6) return false;
        gx_l = wireObj->read(); gx_h = wireObj->read();
        gy_l = wireObj->read(); gy_h = wireObj->read();
        gz_l = wireObj->read(); gz_h = wireObj->read();
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(gyroCsPin, LOW);
        spiObj->transfer(BMI088_GYRO_RATE_X_LSB | 0x80);
        gx_l = spiObj->transfer(0x00); gx_h = spiObj->transfer(0x00);
        gy_l = spiObj->transfer(0x00); gy_h = spiObj->transfer(0x00);
        gz_l = spiObj->transfer(0x00); gz_h = spiObj->transfer(0x00);
        digitalWrite(gyroCsPin, HIGH);
        spiObj->endTransaction();
    }

    int16_t ax = (int16_t)(((uint16_t)ax_h << 8) | ax_l);
    int16_t ay = (int16_t)(((uint16_t)ay_h << 8) | ay_l);
    int16_t az = (int16_t)(((uint16_t)az_h << 8) | az_l);

    int16_t gx = (int16_t)(((uint16_t)gx_h << 8) | gx_l);
    int16_t gy = (int16_t)(((uint16_t)gy_h << 8) | gy_l);
    int16_t gz = (int16_t)(((uint16_t)gz_h << 8) | gz_l);

    accelX = ax / accScale;
    accelY = ay / accScale;
    accelZ = az / accScale;
    
    gyroX = gx / gyroScale;
    gyroY = gy / gyroScale;
    gyroZ = gz / gyroScale;

    return true;
}
