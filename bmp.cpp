#include "bmp.h"

CustomBMP::CustomBMP() :
    temperature(0.0f), pressure(0.0f),
    lastError(BMP_ERROR_NONE),
    iface(BMP_IF_I2C), address(0x76),
    csPort(NULL), csPin(0),
    wireObj(NULL), spiObj(NULL),
    t_fine(0) {
    calib.dig_T1 = 0; calib.dig_T2 = 0; calib.dig_T3 = 0;
    calib.dig_P1 = 0; calib.dig_P2 = 0; calib.dig_P3 = 0;
    calib.dig_P4 = 0; calib.dig_P5 = 0; calib.dig_P6 = 0;
    calib.dig_P7 = 0; calib.dig_P8 = 0; calib.dig_P9 = 0;
}

bool CustomBMP::writeRegister(uint8_t reg, uint8_t data) {
    if (iface == BMP_IF_I2C) {
        if (!wireObj) return false;
        wireObj->beginTransmission(address);
        wireObj->write(reg); // Fixed: do not mask register on I2C
        wireObj->write(data);
        if (wireObj->endTransmission() != 0) {
            lastError = BMP_ERROR_I2C_NACK;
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

uint8_t CustomBMP::readRegister(uint8_t reg) {
    if (iface == BMP_IF_I2C) {
        if (!wireObj) return 0;
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = BMP_ERROR_I2C_NACK; 
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)1);
        if (wireObj->available()) return wireObj->read();
        
        lastError = BMP_ERROR_READ_TIMEOUT; 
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

uint16_t CustomBMP::read16_LE(uint8_t reg) {
    if (iface == BMP_IF_I2C) {
        if (!wireObj) return 0;
        wireObj->beginTransmission(address);
        wireObj->write(reg);
        if (wireObj->endTransmission(false) != 0) {
            lastError = BMP_ERROR_I2C_NACK;
            return 0;
        }
        wireObj->requestFrom(address, (uint8_t)2);
        if (wireObj->available() == 2) {
            uint8_t lsb = wireObj->read();
            uint8_t msb = wireObj->read();
            return ((uint16_t)msb << 8) | lsb;
        }
        lastError = BMP_ERROR_READ_TIMEOUT;
        return 0;
    } else {
        if (!spiObj) return 0;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        alignas(32) uint8_t txBuf[3] = { (uint8_t)(reg | 0x80), 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[3] = {0};
        spiObj->transfer(txBuf, rxBuf, 3);
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        return ((uint16_t)rxBuf[2] << 8) | rxBuf[1];
    }
}

bool CustomBMP::beginI2C(uint8_t i2c_addr, TwoWire *wire) {
    iface = BMP_IF_I2C;
    address = i2c_addr;
    wireObj = wire;
    lastError = BMP_ERROR_NONE;
    return begin_common();
}

bool CustomBMP::beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi) {
    iface = BMP_IF_SPI;
    csPort = cs_port;
    csPin = cs_pin;
    spiObj = spi;
    lastError = BMP_ERROR_NONE;
    
    // Initialize SPI CS pin as Output Push-Pull and enable GPIO clock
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

bool CustomBMP::begin_common() {
    HAL_Delay(5); // BMP280 boot settling time (HW-07)
    
    // Perform Soft Reset (HW-08)
    writeRegister(0xE0, 0xB6);
    HAL_Delay(10); // Wait for device to reset
    
    uint8_t chipId = readRegister(BMP280_REG_CHIPID);
    if (lastError != BMP_ERROR_NONE) return false;
    if (chipId != 0x58) {
        lastError = BMP_ERROR_WRONG_DEVICE; return false;
    }

    calib.dig_T1 = read16_LE(0x88);
    calib.dig_T2 = (int16_t)read16_LE(0x8A);
    calib.dig_T3 = (int16_t)read16_LE(0x8C);
    
    calib.dig_P1 = read16_LE(0x8E);
    calib.dig_P2 = (int16_t)read16_LE(0x90);
    calib.dig_P3 = (int16_t)read16_LE(0x92);
    calib.dig_P4 = (int16_t)read16_LE(0x94);
    calib.dig_P5 = (int16_t)read16_LE(0x96);
    calib.dig_P6 = (int16_t)read16_LE(0x98);
    calib.dig_P7 = (int16_t)read16_LE(0x9A);
    calib.dig_P8 = (int16_t)read16_LE(0x9C);
    calib.dig_P9 = (int16_t)read16_LE(0x9E);
    
    if (lastError != BMP_ERROR_NONE) return false;

    if (!writeRegister(BMP280_REG_CONFIG, 0x14)) return false; 
    if (!writeRegister(BMP280_REG_CONTROL, 0x2F)) return false; 

    return true;
}

bool CustomBMP::readData() {
    lastError = BMP_ERROR_NONE;
    
    uint8_t p_msb, p_lsb, p_xlsb, t_msb, t_lsb, t_xlsb;
    
    if (iface == BMP_IF_I2C) {
        if (!wireObj) return false;
        wireObj->beginTransmission(address);
        wireObj->write(BMP280_REG_PRESS_MSB);
        if (wireObj->endTransmission(false) != 0) {
            lastError = BMP_ERROR_I2C_NACK;
            return false;
        }
        
        wireObj->requestFrom(address, (uint8_t)6);
        if (wireObj->available() != 6) {
            lastError = BMP_ERROR_READ_TIMEOUT;
            return false;
        }
        
        p_msb = wireObj->read();
        p_lsb = wireObj->read();
        p_xlsb = wireObj->read();
        t_msb = wireObj->read();
        t_lsb = wireObj->read();
        t_xlsb = wireObj->read();
    } else {
        if (!spiObj) return false;
        spiObj->beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
        
        alignas(32) uint8_t txBuf[7] = { (uint8_t)(BMP280_REG_PRESS_MSB | 0x80), 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
        alignas(32) uint8_t rxBuf[7] = {0};
        spiObj->transfer(txBuf, rxBuf, 7);
        
        HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
        spiObj->endTransaction();
        
        p_msb = rxBuf[1];
        p_lsb = rxBuf[2];
        p_xlsb = rxBuf[3];
        t_msb = rxBuf[4];
        t_lsb = rxBuf[5];
        t_xlsb = rxBuf[6];
    }
    
    int32_t adc_P = (int32_t)(((uint32_t)p_msb << 12) | ((uint32_t)p_lsb << 4) | (p_xlsb >> 4));
    int32_t adc_T = (int32_t)(((uint32_t)t_msb << 12) | ((uint32_t)t_lsb << 4) | (t_xlsb >> 4));

    int32_t var1, var2;
    var1 = ((((adc_T >> 3) - ((int32_t)calib.dig_T1 << 1))) * ((int32_t)calib.dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)calib.dig_T1)) * ((adc_T >> 4) - ((int32_t)calib.dig_T1))) >> 12) * ((int32_t)calib.dig_T3)) >> 14;
    t_fine = var1 + var2;
    
    int32_t T_int = (t_fine * 5 + 128) >> 8;
    temperature = (float)T_int / 100.0f;

    int64_t var1_p, var2_p, p;
    var1_p = ((int64_t)t_fine) - 128000;
    var2_p = var1_p * var1_p * (int64_t)calib.dig_P6;
    var2_p = var2_p + ((var1_p * (int64_t)calib.dig_P5) << 17);
    var2_p = var2_p + (((int64_t)calib.dig_P4) << 35);
    var1_p = ((var1_p * var1_p * (int64_t)calib.dig_P3) >> 8) + ((var1_p * (int64_t)calib.dig_P2) << 12);
    
    var1_p = ((((((int64_t)1) << 47) + var1_p)) * ((int64_t)calib.dig_P1)) >> 33;

    if (var1_p == 0) {
        pressure = 0;
        return true;
    }
    
    p = 1048576 - adc_P;
    p = (((p << 31) - var2_p) * 3125) / var1_p;
    var1_p = (((int64_t)calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2_p = (((int64_t)calib.dig_P8) * p) >> 19;

    p = ((p + var1_p + var2_p) >> 8) + (((int64_t)calib.dig_P7) << 4);
    
    pressure = (float)p / 256.0f / 100.0f;

    return true;
}
