#include "mpu.h"

CustomMPU::CustomMPU() :
    accelX(0.0f), accelY(0.0f), accelZ(0.0f),
    gyroX(0.0f), gyroY(0.0f), gyroZ(0.0f),
    temperature(0.0f),
    lastError(MPU_ERROR_NONE),
    iface(MPU_IF_I2C), address(0x68),
    csPort(NULL), csPin(0),
    wireObj(NULL), spiObj(NULL),
    accelScale(16384.0f), gyroScale(131.0f) {}

bool CustomMPU::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == MPU_IF_I2C) {
        if (!wireObj) return false;
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = MPU_ERROR_I2C_NACK;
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

uint8_t CustomMPU::readRegister(uint8_t reg) {
    if (iface == MPU_IF_I2C) {
        if (!wireObj) return 0;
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

bool CustomMPU::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = MPU_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = MPU_ERROR_NONE;
    return begin_common();
}

bool CustomMPU::beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi) {
    iface = MPU_IF_SPI;
    csPort = cs_port;
    csPin = cs_pin;
    spiObj = spi;
    lastError = MPU_ERROR_NONE;
    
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

bool CustomMPU::begin_common() {
    accelScale = 16384.0f;
    gyroScale = 131.0f;

    HAL_Delay(30); // MPU6050 cold-start boot settling time (HW-07)
    
    // Perform Soft Reset (HW-08)
    if (!writeRegister(MPU6050_RA_PWR_MGMT_1, 0x80)) return false;
    HAL_Delay(100); // Wait for sensor to complete reset
    
    uint8_t whoAmI = readRegister(MPU6050_RA_WHO_AM_I);
    if (lastError != MPU_ERROR_NONE) return false;
    
    if (whoAmI != 0x68 && whoAmI != 0x70 && whoAmI != 0x71 && whoAmI != 0x73) {
        lastError = MPU_ERROR_WRONG_DEVICE;
        return false;
    }

    // Wake up and select PLL clock (CLKSEL = 1)
    if (!writeRegister(MPU6050_RA_PWR_MGMT_1, 0x01)) return false;
    HAL_Delay(100); // Wait for PLL and analog circuitry to stabilize (HW-07)
    
    if (!writeRegister(MPU6050_RA_CONFIG, 0x05)) return false;

    setGyroRange(0); 
    setAccelRange(0); 

    return true;
}

void CustomMPU::setGyroRange(uint8_t range) {
    if (range > 3) range = 3;
    writeRegister(MPU6050_RA_GYRO_CONFIG, range << 3);
    switch (range) {
        case 0: gyroScale = 131.0f; break;
        case 1: gyroScale = 65.5f; break;
        case 2: gyroScale = 32.8f; break;
        case 3: gyroScale = 16.4f; break;
    }
}

void CustomMPU::setAccelRange(uint8_t range) {
    if (range > 3) range = 3;
    writeRegister(MPU6050_RA_ACCEL_CONFIG, range << 3);
    switch (range) {
        case 0: accelScale = 16384.0f; break;
        case 1: accelScale = 8192.0f; break;
        case 2: accelScale = 4096.0f; break;
        case 3: accelScale = 2048.0f; break;
    }
}

bool CustomMPU::readData() {
    lastError = MPU_ERROR_NONE;

    uint8_t ax_h, ax_l, ay_h, ay_l, az_h, az_l;
    uint8_t t_h, t_l;
    uint8_t gx_h, gx_l, gy_h, gy_l, gz_h, gz_l;

    if (iface == MPU_IF_I2C) {
        if (!wireObj) return false;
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
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[15] = { (uint8_t)(MPU6050_RA_ACCEL_XOUT_H | 0x80), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[15] = {0};
        spiObj->transfer(txBuf, rxBuf, 15);
        
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        
        ax_h = rxBuf[1]; ax_l = rxBuf[2];
        ay_h = rxBuf[3]; ay_l = rxBuf[4];
        az_h = rxBuf[5]; az_l = rxBuf[6];
        t_h  = rxBuf[7]; t_l  = rxBuf[8];
        gx_h = rxBuf[9]; gx_l = rxBuf[10];
        gy_h = rxBuf[11]; gy_l = rxBuf[12];
        gz_h = rxBuf[13]; gz_l = rxBuf[14];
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
    temperature = (tempRaw / 340.0f) + 36.53f;
    
    return true;
}