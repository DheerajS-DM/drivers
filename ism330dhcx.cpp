#include "ism330dhcx.h"

CustomISM330DHCX::CustomISM330DHCX() :
    accelX(0.0f), accelY(0.0f), accelZ(0.0f),
    gyroX(0.0f), gyroY(0.0f), gyroZ(0.0f),
    lastError(ISM330DHCX_ERROR_NONE),
    iface(ISM330DHCX_IF_I2C), address(0x6A),
    csPort(NULL), csPin(0),
    wireObj(NULL), spiObj(NULL),
    accScale(1.0f), gyroScale(1.0f) {}

bool CustomISM330DHCX::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == ISM330DHCX_IF_I2C) {
        if (!wireObj) return false;
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = ISM330DHCX_ERROR_I2C_NACK;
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

uint8_t CustomISM330DHCX::readRegister(uint8_t reg) {
    if (iface == ISM330DHCX_IF_I2C) {
        if (!wireObj) return 0;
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

bool CustomISM330DHCX::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = ISM330DHCX_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = ISM330DHCX_ERROR_NONE;
    return begin_common();
}

bool CustomISM330DHCX::beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi) {
    iface = ISM330DHCX_IF_SPI;
    csPort = cs_port;
    csPin = cs_pin;
    spiObj = spi;
    lastError = ISM330DHCX_ERROR_NONE;
    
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

bool CustomISM330DHCX::begin_common() {
    HAL_Delay(35); // ISM330DHCX boot settling time (HW-07)
    
    // Perform Soft Reset (HW-08)
    writeRegister(ISM330DHCX_CTRL3_C, 0x01);
    HAL_Delay(10); // Wait for device to reset
    
    uint8_t whoami = readRegister(ISM330DHCX_WHO_AM_I);
    if (lastError != ISM330DHCX_ERROR_NONE) return false;

    if (whoami != 0x6B) {
        lastError = ISM330DHCX_ERROR_WRONG_DEVICE;
        return false;
    }

    // CTRL3_C: BDU=1, IF_INC=1
    if (!writeRegister(ISM330DHCX_CTRL3_C, 0x44)) return false;

    // Accel config (CTRL1_XL): 104Hz, 4g
    if (!writeRegister(ISM330DHCX_CTRL1_XL, 0x48)) return false;
    accScale = 32768.0 / 4.0;

    // Gyro config (CTRL2_G): 104Hz, 2000dps
    if (!writeRegister(ISM330DHCX_CTRL2_G, 0x4C)) return false;
    gyroScale = 32768.0 / 2000.0;

    return true;
}

bool CustomISM330DHCX::readData() {
    lastError = ISM330DHCX_ERROR_NONE;
    uint8_t buf[12];

    if (iface == ISM330DHCX_IF_I2C) {
        if (!wireObj) return false;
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
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[13] = { (uint8_t)(ISM330DHCX_OUTX_L_G | 0x80), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[13] = {0};
        spiObj->transfer(txBuf, rxBuf, 13);
        
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        
        for (int i = 0; i < 12; i++) {
            buf[i] = rxBuf[i + 1];
        }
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
