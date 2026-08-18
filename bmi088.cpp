#include "bmi088.h"

CustomBMI088::CustomBMI088() :
    accelX(0.0f), accelY(0.0f), accelZ(0.0f),
    gyroX(0.0f), gyroY(0.0f), gyroZ(0.0f),
    lastError(BMI088_ERROR_NONE),
    iface(BMI088_IF_I2C),
    accAddr(0x18), gyroAddr(0x68),
    accCsPort(NULL), accCsPin(0),
    gyroCsPort(NULL), gyroCsPin(0),
    wireObj(NULL), spiObj(NULL),
    accScale(1.0f), gyroScale(1.0f) {}

bool CustomBMI088::writeRegister(uint8_t addr, GPIO_TypeDef* csPort, uint16_t csPin, uint8_t reg, uint8_t data) {
    if (iface == BMI088_IF_I2C) {
        if (!wireObj) return false;
        wireObj->beginTransmission(addr);
        wireObj->write(reg);
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = BMI088_ERROR_I2C_NACK;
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

uint8_t CustomBMI088::readRegister(uint8_t addr, GPIO_TypeDef* csPort, uint16_t csPin, uint8_t reg, bool isAccelSPI) {
    if (iface == BMI088_IF_I2C) {
        if (!wireObj) return 0;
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
        if (!spiObj) return 0;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        spiObj->transfer(reg | 0x80);
        if (isAccelSPI) {
            spiObj->transfer(0x00);
        }
        uint8_t val = spiObj->transfer(0x00);
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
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

bool CustomBMI088::beginSPI(GPIO_TypeDef* acc_cs_port, uint16_t acc_cs_pin, GPIO_TypeDef* gyro_cs_port, uint16_t gyro_cs_pin, SPIClass *spi) {
    iface = BMI088_IF_SPI;
    accCsPort = acc_cs_port;
    accCsPin = acc_cs_pin;
    gyroCsPort = gyro_cs_port;
    gyroCsPin = gyro_cs_pin;
    spiObj = spi;
    lastError = BMI088_ERROR_NONE;
    
    // Initialize Accel CS GPIO
    if (accCsPort) {
        HAL_GPIO_WritePin(accCsPort, accCsPin, GPIO_PIN_SET); // Set latch first to avoid boot glitch (HW-04)
        enableGPIOClock(accCsPort); // Enable GPIO Port Clock dynamically (HW-01)
        
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = accCsPin;
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        
        HAL_GPIO_Init(accCsPort, &GPIO_InitStruct);
    }
    
    // Initialize Gyro CS GPIO
    if (gyroCsPort) {
        HAL_GPIO_WritePin(gyroCsPort, gyroCsPin, GPIO_PIN_SET); // Set latch first to avoid boot glitch (HW-04)
        enableGPIOClock(gyroCsPort); // Enable GPIO Port Clock dynamically (HW-01)
        
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = gyroCsPin;
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        
        HAL_GPIO_Init(gyroCsPort, &GPIO_InitStruct);
    }
    
    return begin_common();
}

bool CustomBMI088::begin_common() {
    accScale = 32768.0 / 6.0; // Assume 6G range
    gyroScale = 32768.0 / 2000.0; // Assume 2000 dps range

    if (iface == BMI088_IF_SPI) {
        // Dummy read to switch accel to SPI mode
        readRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_CHIP_ID_REG, false);
    }
    HAL_Delay(10);

    uint8_t accId = readRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_CHIP_ID_REG, iface == BMI088_IF_SPI);
    uint8_t gyroId = readRegister(gyroAddr, gyroCsPort, gyroCsPin, BMI088_GYRO_CHIP_ID_REG, false); // gyro SPI doesn't need dummy
    
    if (accId != BMI088_ACC_CHIP_ID || gyroId != BMI088_GYRO_CHIP_ID) {
        lastError = BMI088_ERROR_WRONG_DEVICE;
        return false;
    }

    // Turn on Accel
    if (!writeRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_PWR_CTRL, 0x04)) return false;
    HAL_Delay(50);
    uint8_t pwrCtrl = readRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_PWR_CTRL, iface == BMI088_IF_SPI);
    if (pwrCtrl != 0x04) {
        lastError = BMI088_ERROR_WRONG_DEVICE;
        return false;
    }

    if (!writeRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_PWR_CONF, 0x00)) return false;
    HAL_Delay(50);
    uint8_t pwrConf = readRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_PWR_CONF, iface == BMI088_IF_SPI);
    if (pwrConf != 0x00) {
        lastError = BMI088_ERROR_WRONG_DEVICE;
        return false;
    }
    
    // Configure Accel (Range 6G: 0x01)
    if (!writeRegister(accAddr, accCsPort, accCsPin, BMI088_ACC_RANGE, 0x01)) return false;

    // Configure Gyro (Range 2000 dps: 0x00)
    if (!writeRegister(gyroAddr, gyroCsPort, gyroCsPin, BMI088_GYRO_RANGE_REG, 0x00)) return false;

    return true;
}

bool CustomBMI088::readData() {
    lastError = BMI088_ERROR_NONE;
    
    uint8_t ax_l, ax_h, ay_l, ay_h, az_l, az_h;
    
    if (iface == BMI088_IF_I2C) {
        if (!wireObj) return false;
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
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(accCsPort, accCsPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[8] = { (uint8_t)(BMI088_ACC_DATA_X_LSB | 0x80), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[8] = {0};
        spiObj->transfer(txBuf, rxBuf, 8);
        
        HAL_GPIO_WritePin(accCsPort, accCsPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        
        ax_l = rxBuf[2]; ax_h = rxBuf[3];
        ay_l = rxBuf[4]; ay_h = rxBuf[5];
        az_l = rxBuf[6]; az_h = rxBuf[7];
    }
    
    uint8_t gx_l, gx_h, gy_l, gy_h, gz_l, gz_h;
    
    if (iface == BMI088_IF_I2C) {
        if (!wireObj) return false;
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
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(gyroCsPort, gyroCsPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[7] = { (uint8_t)(BMI088_GYRO_RATE_X_LSB | 0x80), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[7] = {0};
        spiObj->transfer(txBuf, rxBuf, 7);
        
        HAL_GPIO_WritePin(gyroCsPort, gyroCsPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        
        gx_l = rxBuf[1]; gx_h = rxBuf[2];
        gy_l = rxBuf[3]; gy_h = rxBuf[4];
        gz_l = rxBuf[5]; gz_h = rxBuf[6];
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
