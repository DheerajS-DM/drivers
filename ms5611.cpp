#include "ms5611.h"

CustomMS5611::CustomMS5611() :
    temperature(0.0f), pressure(0.0f),
    lastError(MS5611_ERROR_NONE),
    iface(MS5611_IF_I2C), address(0x77),
    csPort(NULL), csPin(0),
    wireObj(NULL), spiObj(NULL) {
    for (int i = 0; i < 8; i++) {
        C[i] = 0;
    }
}

void CustomMS5611::writeCommand(uint8_t cmd) {
    if (iface == MS5611_IF_I2C) {
        if (!wireObj) return;
        wireObj->beginTransmission(address);
        wireObj->write(cmd);
        wireObj->endTransmission();
    } else {
        if (!spiObj) return;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        spiObj->transfer(cmd);
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
    }
}

uint16_t CustomMS5611::readPROM(uint8_t reg) {
    uint16_t val = 0;
    if (iface == MS5611_IF_I2C) {
        if (!wireObj) return 0;
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = MS5611_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)2);
        if (wireObj->available() == 2) {
            uint8_t msb = wireObj->read();
            uint8_t lsb = wireObj->read();
            val = ((uint16_t)msb << 8) | lsb; // Fixed: sequenced reads
        } else {
            lastError = MS5611_ERROR_TIMEOUT;
        }
    } else {
        if (!spiObj) return 0;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[3] = { reg, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[3] = {0};
        spiObj->transfer(txBuf, rxBuf, 3);
        
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        val = ((uint16_t)rxBuf[1] << 8) | rxBuf[2];
    }
    return val;
}

uint32_t CustomMS5611::readADC() {
    uint32_t val = 0;
    if (iface == MS5611_IF_I2C) {
        if (!wireObj) return 0;
        wireObj->beginTransmission(address);
        wireObj->write(MS5611_CMD_ADC_READ);
        if (wireObj->endTransmission(false) != 0) {
            lastError = MS5611_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)3);
        if (wireObj->available() == 3) {
            uint8_t b1 = wireObj->read();
            uint8_t b2 = wireObj->read();
            uint8_t b3 = wireObj->read();
            val = ((uint32_t)b1 << 16) | ((uint32_t)b2 << 8) | b3; // Fixed: sequenced reads
        } else {
            lastError = MS5611_ERROR_TIMEOUT;
        }
    } else {
        if (!spiObj) return 0;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[4] = { MS5611_CMD_ADC_READ, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[4] = {0};
        spiObj->transfer(txBuf, rxBuf, 4);
        
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        val = ((uint32_t)rxBuf[1] << 16) | ((uint32_t)rxBuf[2] << 8) | rxBuf[3];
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

bool CustomMS5611::beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi) {
    iface = MS5611_IF_SPI;
    csPort = cs_port;
    csPin = cs_pin;
    spiObj = spi;
    lastError = MS5611_ERROR_NONE;
    
    // Initialize SPI CS GPIO
    if (csPort) {
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET); // Set latch first to avoid boot glitch (HW-04)
        enableGPIOClock(csPort); // Enable GPIO Port Clock dynamically (HW-01)
        
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = csPin;
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        
        HAL_GPIO_Init(csPort, &GPIO_InitStruct);
    }
    return begin_common();
}

bool CustomMS5611::begin_common() {
    HAL_Delay(15); // MS5611 boot settling time after power-up (HW-07)
    writeCommand(MS5611_CMD_RESET);
    HAL_Delay(3);
    for (uint8_t i = 0; i < 8; i++) {
        C[i] = readPROM(MS5611_CMD_PROM_RD + (i * 2));
    }
    if (C[1] == 0 || C[1] == 0xFFFF) return false;
    return true;
}

bool CustomMS5611::readData() {
    lastError = MS5611_ERROR_NONE;

    writeCommand(MS5611_CMD_CONV_D1);
    HAL_Delay(10);
    uint32_t D1 = readADC();
    if (lastError != MS5611_ERROR_NONE) return false;

    writeCommand(MS5611_CMD_CONV_D2);
    HAL_Delay(10);
    uint32_t D2 = readADC();
    if (lastError != MS5611_ERROR_NONE) return false;

    int32_t dT = D2 - ((uint32_t)C[5] << 8);
    int32_t TEMP = 2000 + (((int64_t)dT * C[6]) >> 23);

    int64_t OFF = ((int64_t)C[2] << 16) + (((int64_t)C[4] * dT) >> 7);
    int64_t SENS = ((int64_t)C[1] << 15) + (((int64_t)C[3] * dT) >> 8);

    if (TEMP < 2000) {
        int32_t T2 = ((int64_t)dT * dT) >> 31; // Fixed: cast dT to int64_t to prevent overflow
        int64_t temp_diff = (int64_t)TEMP - 2000;
        int64_t OFF2 = 5 * (temp_diff * temp_diff) / 2; // Fixed: promote to int64_t to prevent overflow
        int64_t SENS2 = 5 * (temp_diff * temp_diff) / 4;
        if (TEMP < -1500) {
            int64_t temp_diff_15 = (int64_t)TEMP + 1500;
            OFF2 = OFF2 + 7 * (temp_diff_15 * temp_diff_15);
            SENS2 = SENS2 + 11 * (temp_diff_15 * temp_diff_15) / 2;
        }
        TEMP -= T2;
        OFF -= OFF2;
        SENS -= SENS2;
    }

    int32_t P = (int32_t)(((((int64_t)D1 * SENS) >> 21) - OFF) >> 15); // Fixed: cast D1 to int64_t to prevent overflow

    temperature = TEMP / 100.0f;
    pressure = P / 100.0f;

    return true;
}
