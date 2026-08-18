#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../bmi088.h"
#include "../bmi088.cpp"

bool isClose(float a, float b, float eps = 0.01f) {
    return std::fabs(a - b) < eps;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] BMI088 STM32 HAL Driver\n";
    std::cout << "========================================\n";

    CustomBMI088 bmi;

    // Test 1: I2C Init and Data Read Check
    std::cout << "\n[TEST 1] Testing I2C Initialization & Read...\n";
    halSimEnv.clear();
    // Set Accel ID 0x1E at dev 0x18 reg 0x00
    halSimEnv.i2c_memories[0x18][0x00] = 0x1E;
    // Set Gyro ID 0x0F at dev 0x68 reg 0x00
    halSimEnv.i2c_memories[0x68][0x00] = 0x0F;
    
    // Set readback expectations for power setup
    halSimEnv.i2c_memories[0x18][BMI088_ACC_PWR_CTRL] = 0x04;
    halSimEnv.i2c_memories[0x18][BMI088_ACC_PWR_CONF] = 0x00;

    // Raw accel data (1.0g X, 0g Y, -1.0g Z)
    int16_t rawAx = 5461;
    halSimEnv.i2c_memories[0x18][0x12] = rawAx & 0xFF;
    halSimEnv.i2c_memories[0x18][0x13] = (rawAx >> 8) & 0xFF;
    halSimEnv.i2c_memories[0x18][0x14] = 0; halSimEnv.i2c_memories[0x18][0x15] = 0;
    int16_t rawAz = -5461;
    halSimEnv.i2c_memories[0x18][0x16] = rawAz & 0xFF;
    halSimEnv.i2c_memories[0x18][0x17] = (rawAz >> 8) & 0xFF;

    // Raw gyro data (0 gx, 0 gy, 100dps gz)
    int16_t rawGz = 1638;
    halSimEnv.i2c_memories[0x68][0x02] = 0; halSimEnv.i2c_memories[0x68][0x03] = 0;
    halSimEnv.i2c_memories[0x68][0x04] = 0; halSimEnv.i2c_memories[0x68][0x05] = 0;
    halSimEnv.i2c_memories[0x68][0x06] = rawGz & 0xFF;
    halSimEnv.i2c_memories[0x68][0x07] = (rawGz >> 8) & 0xFF;

    bool initI2C = bmi.beginI2C(0x18, 0x68);
    assert(initI2C == true);
    std::cout << "  > beginI2C result: SUCCESS\n";

    bool readI2C = bmi.readData();
    assert(readI2C == true);
    std::cout << "  > readData (I2C) result: SUCCESS\n";
    std::cout << "  > Accel X: " << bmi.accelX << " g (Expected ~1.0g)\n";
    std::cout << "  > Accel Z: " << bmi.accelZ << " g (Expected ~-1.0g)\n";
    std::cout << "  > Gyro Z:  " << bmi.gyroZ  << " dps (Expected ~100.0 dps)\n";
    assert(isClose(bmi.accelX, 1.0f, 0.05f));
    assert(isClose(bmi.accelZ, -1.0f, 0.05f));
    assert(isClose(bmi.gyroZ, 100.0f, 2.0f));

    // Test 2: SPI Init and Data Read Check
    std::cout << "\n[TEST 2] Testing SPI Initialization & Read...\n";
    halSimEnv.clear();
    
    GpioPinKey accCs = { GPIOA, GPIO_PIN_0 };
    GpioPinKey gyroCs = { GPIOB, GPIO_PIN_1 };
    
    // Configure CS pin dummy delay
    halSimEnv.spi_dummy_delay[accCs] = true;
    
    // Set IDs
    halSimEnv.spi_memories[accCs][0x00] = 0x1E;
    halSimEnv.spi_memories[gyroCs][0x00] = 0x0F;
    
    // Set power registers expectations
    halSimEnv.spi_memories[accCs][BMI088_ACC_PWR_CTRL] = 0x04;
    halSimEnv.spi_memories[accCs][BMI088_ACC_PWR_CONF] = 0x00;

    // Raw accel data
    halSimEnv.spi_memories[accCs][0x12] = rawAx & 0xFF;
    halSimEnv.spi_memories[accCs][0x13] = (rawAx >> 8) & 0xFF;
    halSimEnv.spi_memories[accCs][0x14] = 0; halSimEnv.spi_memories[accCs][0x15] = 0;
    halSimEnv.spi_memories[accCs][0x16] = rawAz & 0xFF;
    halSimEnv.spi_memories[accCs][0x17] = (rawAz >> 8) & 0xFF;

    // Raw gyro data
    halSimEnv.spi_memories[gyroCs][0x02] = 0; halSimEnv.spi_memories[gyroCs][0x03] = 0;
    halSimEnv.spi_memories[gyroCs][0x04] = 0; halSimEnv.spi_memories[gyroCs][0x05] = 0;
    halSimEnv.spi_memories[gyroCs][0x06] = rawGz & 0xFF;
    halSimEnv.spi_memories[gyroCs][0x07] = (rawGz >> 8) & 0xFF;

    bool initSPI = bmi.beginSPI(GPIOA, GPIO_PIN_0, GPIOB, GPIO_PIN_1);
    assert(initSPI == true);
    std::cout << "  > beginSPI result: SUCCESS\n";

    bool readSPI = bmi.readData();
    assert(readSPI == true);
    std::cout << "  > readData (SPI) result: SUCCESS\n";
    assert(isClose(bmi.accelX, 1.0f, 0.05f));
    assert(isClose(bmi.accelZ, -1.0f, 0.05f));
    assert(isClose(bmi.gyroZ, 100.0f, 2.0f));

    std::cout << "\n========================================\n";
    std::cout << "BMI088 TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
