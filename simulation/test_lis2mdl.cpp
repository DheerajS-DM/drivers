#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../lis2mdl.h"
#include "../lis2mdl.cpp"

bool isClose(float a, float b, float eps = 0.05f) {
    return std::fabs(a - b) < eps;
}

void setupMockLIS2MDL_I2C(uint16_t devAddr) {
    // WHO_AM_I reg 0x4F = 0x40
    halSimEnv.i2c_memories[devAddr][0x4F] = 0x40;

    // X = 1000 => 1.5 Gauss
    int16_t rawX = 1000;
    halSimEnv.i2c_memories[devAddr][0x68] = rawX & 0xFF;
    halSimEnv.i2c_memories[devAddr][0x69] = (rawX >> 8) & 0xFF;
    // Y = -500 => -0.75 Gauss
    int16_t rawY = -500;
    halSimEnv.i2c_memories[devAddr][0x6A] = rawY & 0xFF;
    halSimEnv.i2c_memories[devAddr][0x6B] = (rawY >> 8) & 0xFF;
    // Z = 2000 => 3.0 Gauss
    int16_t rawZ = 2000;
    halSimEnv.i2c_memories[devAddr][0x6C] = rawZ & 0xFF;
    halSimEnv.i2c_memories[devAddr][0x6D] = (rawZ >> 8) & 0xFF;
}

void setupMockLIS2MDL_SPI(GpioPinKey csKey) {
    // WHO_AM_I reg 0x4F = 0x40
    halSimEnv.spi_memories[csKey][0x4F] = 0x40;

    // X = 1000
    int16_t rawX = 1000;
    halSimEnv.spi_memories[csKey][0x68] = rawX & 0xFF;
    halSimEnv.spi_memories[csKey][0x69] = (rawX >> 8) & 0xFF;
    // Y = -500
    int16_t rawY = -500;
    halSimEnv.spi_memories[csKey][0x6A] = rawY & 0xFF;
    halSimEnv.spi_memories[csKey][0x6B] = (rawY >> 8) & 0xFF;
    // Z = 2000
    int16_t rawZ = 2000;
    halSimEnv.spi_memories[csKey][0x6C] = rawZ & 0xFF;
    halSimEnv.spi_memories[csKey][0x6D] = (rawZ >> 8) & 0xFF;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] LIS2MDL STM32 HAL Driver\n";
    std::cout << "========================================\n";

    // Test 1: I2C mode
    std::cout << "\n[TEST 1] Testing I2C Mode...\n";
    halSimEnv.clear();
    setupMockLIS2MDL_I2C(0x1E);

    CustomLIS2MDL lis;
    bool initI2C = lis.beginI2C(0x1E);
    std::cout << "  > beginI2C(): " << (initI2C ? "SUCCESS" : "FAILED") << "\n";
    assert(initI2C == true);

    bool readI2C = lis.readData();
    std::cout << "  > readData(): " << (readI2C ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Mag X: " << lis.magX << " Gauss (Expected 1.5 G)\n";
    std::cout << "  > Mag Y: " << lis.magY << " Gauss (Expected -0.75 G)\n";
    std::cout << "  > Mag Z: " << lis.magZ << " Gauss (Expected 3.0 G)\n";
    assert(readI2C == true);
    assert(isClose(lis.magX, 1.5f));
    assert(isClose(lis.magY, -0.75f));
    assert(isClose(lis.magZ, 3.0f));

    // Test 2: SPI mode
    std::cout << "\n[TEST 2] Testing SPI Mode...\n";
    halSimEnv.clear();
    GpioPinKey csKey = { GPIOA, GPIO_PIN_2 };
    setupMockLIS2MDL_SPI(csKey);

    CustomLIS2MDL lisSpi;
    bool initSpi = lisSpi.beginSPI(GPIOA, GPIO_PIN_2);
    std::cout << "  > beginSPI(): " << (initSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(initSpi == true);

    bool readSpi = lisSpi.readData();
    std::cout << "  > readData(): " << (readSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(readSpi == true);
    assert(isClose(lisSpi.magX, 1.5f));
    assert(isClose(lisSpi.magY, -0.75f));
    assert(isClose(lisSpi.magZ, 3.0f));

    std::cout << "\n========================================\n";
    std::cout << "LIS2MDL TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
