#include "ms5611.h"

void CustomMS5611::writeCommand(uint8_t cmd) {
    if (iface == MS5611_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(cmd);
        wireObj->endTransmission();
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(cmd);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }
}

uint16_t CustomMS5611::readPROM(uint8_t reg) {
    uint16_t val = 0;
    if (iface == MS5611_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = MS5611_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)2);
        if (wireObj->available() == 2) {
            val = ((uint16_t)wireObj->read() << 8) | wireObj->read();
        } else {
            lastError = MS5611_ERROR_TIMEOUT;
        }
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(reg);
        val = ((uint16_t)spiObj->transfer(0x00) << 8) | spiObj->transfer(0x00);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }
    return val;
}

uint32_t CustomMS5611::readADC() {
    uint32_t val = 0;
    if (iface == MS5611_IF_I2C) {
        wireObj->beginTransmission(address);
        wireObj->write(MS5611_CMD_ADC_READ);
        if (wireObj->endTransmission(false) != 0) {
            lastError = MS5611_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)3);
        if (wireObj->available() == 3) {
            val = ((uint32_t)wireObj->read() << 16) | ((uint32_t)wireObj->read() << 8) | wireObj->read();
        } else {
            lastError = MS5611_ERROR_TIMEOUT;
        }
    } else {
        spiObj->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
        digitalWrite(csPin, LOW);
        spiObj->transfer(MS5611_CMD_ADC_READ);
        val = ((uint32_t)spiObj->transfer(0x00) << 16) | ((uint32_t)spiObj->transfer(0x00) << 8) | spiObj->transfer(0x00);
        digitalWrite(csPin, HIGH);
        spiObj->endTransaction();
    }
    return val;
}

bool CustomMS5611::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = MS5611_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = MS5611_ERROR_NONE;
    return begin_common();
}

bool CustomMS5611::beginSPI(uint8_t cs_pin, SPIClass *spi) {
    iface = MS5611_IF_SPI;
    csPin = cs_pin;
    spiObj = spi;
    lastError = MS5611_ERROR_NONE;
    pinMode(csPin, OUTPUT);
    digitalWrite(csPin, HIGH);
    return begin_common();
}

bool CustomMS5611::begin_common() {
    writeCommand(MS5611_CMD_RESET);
    delay(3);
    for (uint8_t i = 0; i < 8; i++) {
        C[i] = readPROM(MS5611_CMD_PROM_RD + (i * 2));
    }
    if (C[1] == 0 || C[1] == 0xFFFF) return false;
    return true;
}

bool CustomMS5611::readData() {
    lastError = MS5611_ERROR_NONE;

    writeCommand(MS5611_CMD_CONV_D1);
    delay(10);
    uint32_t D1 = readADC();
    if (lastError != MS5611_ERROR_NONE) return false;

    writeCommand(MS5611_CMD_CONV_D2);
    delay(10);
    uint32_t D2 = readADC();
    if (lastError != MS5611_ERROR_NONE) return false;

    int32_t dT = D2 - ((uint32_t)C[5] << 8);
    int32_t TEMP = 2000 + (((int64_t)dT * C[6]) >> 23);

    int64_t OFF = ((int64_t)C[2] << 16) + (((int64_t)C[4] * dT) >> 7);
    int64_t SENS = ((int64_t)C[1] << 15) + (((int64_t)C[3] * dT) >> 8);

    if (TEMP < 2000) {
        int32_t T2 = (dT * dT) >> 31;
        int64_t OFF2 = 5 * ((TEMP - 2000) * (TEMP - 2000)) / 2;
        int64_t SENS2 = 5 * ((TEMP - 2000) * (TEMP - 2000)) / 4;
        if (TEMP < -1500) {
            OFF2 = OFF2 + 7 * ((TEMP + 1500) * (TEMP + 1500));
            SENS2 = SENS2 + 11 * ((TEMP + 1500) * (TEMP + 1500)) / 2;
        }
        TEMP -= T2;
        OFF -= OFF2;
        SENS -= SENS2;
    }

    int32_t P = (((D1 * SENS) >> 21) - OFF) >> 15;

    temperature = TEMP / 100.0f;
    pressure = P / 100.0f;

    return true;
}
