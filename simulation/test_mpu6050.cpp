#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../mpu.h"
#include "../mpu.cpp"

bool isClose(float a, float b, float eps = 0.05f) {
    return std::fabs(a - b) < eps;
}

void setupMockMPU6050_I2C(uint16_t devAddr) {
    // WHO_AM_I = 0x68 at 0x75
    halSimEnv.i2c_memories[devAddr][0x75] = 0x68;

    // Raw Accel X: 16384 (1.0g), Accel Y: -8192 (-0.5g), Accel Z: 0
    halSimEnv.i2c_memories[devAddr][0x3B] = 0x40; halSimEnv.i2c_memories[devAddr][0x3C] = 0x00;
    halSimEnv.i2c_memories[devAddr][0x3D] = 0xE0; halSimEnv.i2c_memories[devAddr][0x3E] = 0x00;
    halSimEnv.i2c_memories[devAddr][0x3F] = 0x00; halSimEnv.i2c_memories[devAddr][0x40] = 0x00;

    // Temp Raw: 0
    halSimEnv.i2c_memories[devAddr][0x41] = 0x00; halSimEnv.i2c_memories[devAddr][0x42] = 0x00;

    // Gyro X: 131 (1.0 dps), Gyro Y: -1310 (-10.0 dps)
    halSimEnv.i2c_memories[devAddr][0x43] = 0x00; halSimEnv.i2c_memories[devAddr][0x44] = 0x83;
    halSimEnv.i2c_memories[devAddr][0x45] = 0xFA; halSimEnv.i2c_memories[devAddr][0x46] = 0xDE;
    halSimEnv.i2c_memories[devAddr][0x47] = 0x00; halSimEnv.i2c_memories[devAddr][0x48] = 0x00;
}

void setupMockMPU6050_SPI(GpioPinKey csKey) {
    // WHO_AM_I = 0x68 at 0x75
    halSimEnv.spi_memories[csKey][0x75] = 0x68;

    // Raw Accel
    halSimEnv.spi_memories[csKey][0x3B] = 0x40; halSimEnv.spi_memories[csKey][0x3C] = 0x00;
    halSimEnv.spi_memories[csKey][0x3D] = 0xE0; halSimEnv.spi_memories[csKey][0x3E] = 0x00;
    halSimEnv.spi_memories[csKey][0x3F] = 0x00; halSimEnv.spi_memories[csKey][0x40] = 0x00;

    // Temp Raw
    halSimEnv.spi_memories[csKey][0x41] = 0x00; halSimEnv.spi_memories[csKey][0x42] = 0x00;

    // Gyro
    halSimEnv.spi_memories[csKey][0x43] = 0x00; halSimEnv.spi_memories[csKey][0x44] = 0x83;
    halSimEnv.spi_memories[csKey][0x45] = 0xFA; halSimEnv.spi_memories[csKey][0x46] = 0xDE;
    halSimEnv.spi_memories[csKey][0x47] = 0x00; halSimEnv.spi_memories[csKey][0x48] = 0x00;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] MPU6050 STM32 HAL Driver\n";
    std::cout << "========================================\n";

    // Test 1: I2C mode
    std::cout << "\n[TEST 1] Testing I2C Mode...\n";
    halSimEnv.clear();
    setupMockMPU6050_I2C(0x68);

    CustomMPU mpu;
    bool initI2C = mpu.beginI2C(0x68);
    std::cout << "  > beginI2C(): " << (initI2C ? "SUCCESS" : "FAILED") << "\n";
    assert(initI2C == true);

    bool readI2C = mpu.readData();
    std::cout << "  > readData(): " << (readI2C ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Accel X: " << mpu.accelX << " g (Expected ~1.0 g)\n";
    std::cout << "  > Accel Y: " << mpu.accelY << " g (Expected ~-0.5 g)\n";
    std::cout << "  > Gyro X:  " << mpu.gyroX  << " dps (Expected ~1.0 dps)\n";
    std::cout << "  > Gyro Y:  " << mpu.gyroY  << " dps (Expected ~-10.0 dps)\n";
    std::cout << "  > Temp:    " << mpu.temperature << " C (Expected ~36.53 C)\n";

    assert(readI2C == true);
    assert(isClose(mpu.accelX, 1.0f));
    assert(isClose(mpu.accelY, -0.5f));
    assert(isClose(mpu.gyroX, 1.0f));
    assert(isClose(mpu.gyroY, -10.0f));
    assert(isClose(mpu.temperature, 36.53f));

    // Test 2: SPI mode
    std::cout << "\n[TEST 2] Testing SPI Mode...\n";
    halSimEnv.clear();
    GpioPinKey csKey = { GPIOA, GPIO_PIN_3 };
    setupMockMPU6050_SPI(csKey);

    CustomMPU mpuSpi;
    bool initSpi = mpuSpi.beginSPI(GPIOA, GPIO_PIN_3);
    std::cout << "  > beginSPI(): " << (initSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(initSpi == true);

    bool readSpi = mpuSpi.readData();
    std::cout << "  > readData(): " << (readSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(readSpi == true);
    assert(isClose(mpuSpi.accelX, 1.0f));
    assert(isClose(mpuSpi.accelY, -0.5f));
    assert(isClose(mpuSpi.gyroX, 1.0f));
    assert(isClose(mpuSpi.gyroY, -10.0f));
    assert(isClose(mpuSpi.temperature, 36.53f));

    std::cout << "\n========================================\n";
    std::cout << "MPU6050 TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
