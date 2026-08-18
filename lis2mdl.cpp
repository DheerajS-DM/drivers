#include "lis2mdl.h"

CustomLIS2MDL::CustomLIS2MDL() :
    magX(0.0f), magY(0.0f), magZ(0.0f),
    lastError(LIS2MDL_ERROR_NONE),
    iface(LIS2MDL_IF_I2C), address(0x1E),
    csPort(NULL), csPin(0),
    wireObj(NULL), spiObj(NULL) {}

bool CustomLIS2MDL::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == LIS2MDL_IF_I2C) {
        if (!wireObj) return false;
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = LIS2MDL_ERROR_I2C_NACK;
            return false;
        }
    } else {
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        spiObj->transfer(reg & ~0x80);
        spiObj->transfer(data);
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
    }
    return true;
}

uint8_t CustomLIS2MDL::readRegister(uint8_t reg) {
    if (iface == LIS2MDL_IF_I2C) {
        if (!wireObj) return 0;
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
        if (!spiObj) return 0;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        spiObj->transfer(reg | 0x80);
        uint8_t val = spiObj->transfer(0x00);
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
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

bool CustomLIS2MDL::beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi) {
    iface = LIS2MDL_IF_SPI;
    csPort = cs_port;
    csPin = cs_pin;
    spiObj = spi;
    lastError = LIS2MDL_ERROR_NONE;
    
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

bool CustomLIS2MDL::begin_common() {
    HAL_Delay(20); // LIS2MDL boot settling time (HW-07)
    
    // Perform Soft Reset (HW-08)
    writeRegister(LIS2MDL_REG_CFG_A, 0x20); // SOFT_RST = bit 5
    HAL_Delay(5); // Wait for device to reset
    
    uint8_t whoami = readRegister(LIS2MDL_REG_WHO_AM_I);
    if (lastError != LIS2MDL_ERROR_NONE) return false;

    if (whoami != 0x40) {
        lastError = LIS2MDL_ERROR_WRONG_DEVICE;
        return false;
    }

    // Set to continuous mode
    if (!writeRegister(LIS2MDL_REG_CFG_A, 0x00)) return false;
    // BDU enable
    if (!writeRegister(LIS2MDL_REG_CFG_C, 0x10)) return false;

    return true;
}

bool CustomLIS2MDL::readData() {
    lastError = LIS2MDL_ERROR_NONE;

    uint8_t xl, xh, yl, yh, zl, zh;

    if (iface == LIS2MDL_IF_I2C) {
        if (!wireObj) return false;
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
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[7] = { (uint8_t)(LIS2MDL_REG_OUTX_L | 0xC0), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[7] = {0};
        spiObj->transfer(txBuf, rxBuf, 7);
        
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        
        xl = rxBuf[1]; xh = rxBuf[2];
        yl = rxBuf[3]; yh = rxBuf[4];
        zl = rxBuf[5]; zh = rxBuf[6];
    }

    int16_t x = (int16_t)(((uint16_t)xh << 8) | xl);
    int16_t y = (int16_t)(((uint16_t)yh << 8) | yl);
    int16_t z = (int16_t)(((uint16_t)zh << 8) | zl);

    magX = (float)x * 1.5f / 1000.0f;
    magY = (float)y * 1.5f / 1000.0f;
    magZ = (float)z * 1.5f / 1000.0f;

    return true;
}
