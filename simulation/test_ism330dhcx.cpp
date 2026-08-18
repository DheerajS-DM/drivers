#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../ism330dhcx.h"
#include "../ism330dhcx.cpp"

bool isClose(float a, float b, float eps = 0.05f) {
    return std::fabs(a - b) < eps;
}

void setupMockISM330DHCX_I2C(uint16_t devAddr) {
    // WHO_AM_I reg 0x0F = 0x6B
    halSimEnv.i2c_memories[devAddr][0x0F] = 0x6B;

    // Gyro Z = 16 => ~1.0 dps
    int16_t rawGx = 16;
    halSimEnv.i2c_memories[devAddr][0x22] = rawGx & 0xFF;
    halSimEnv.i2c_memories[devAddr][0x23] = (rawGx >> 8) & 0xFF;
    halSimEnv.i2c_memories[devAddr][0x24] = 0; halSimEnv.i2c_memories[devAddr][0x25] = 0;
    halSimEnv.i2c_memories[devAddr][0x26] = 0; halSimEnv.i2c_memories[devAddr][0x27] = 0;

    // Accel Z = 8192 => 1.0 g
    int16_t rawAz = 8192;
    halSimEnv.i2c_memories[devAddr][0x28] = 0; halSimEnv.i2c_memories[devAddr][0x29] = 0;
    halSimEnv.i2c_memories[devAddr][0x2A] = 0; halSimEnv.i2c_memories[devAddr][0x2B] = 0;
    halSimEnv.i2c_memories[devAddr][0x2C] = rawAz & 0xFF;
    halSimEnv.i2c_memories[devAddr][0x2D] = (rawAz >> 8) & 0xFF;
}

void setupMockISM330DHCX_SPI(GpioPinKey csKey) {
    // WHO_AM_I reg 0x0F = 0x6B
    halSimEnv.spi_memories[csKey][0x0F] = 0x6B;

    // Gyro Z = 16
    int16_t rawGx = 16;
    halSimEnv.spi_memories[csKey][0x22] = rawGx & 0xFF;
    halSimEnv.spi_memories[csKey][0x23] = (rawGx >> 8) & 0xFF;
    halSimEnv.spi_memories[csKey][0x24] = 0; halSimEnv.spi_memories[csKey][0x25] = 0;
    halSimEnv.spi_memories[csKey][0x26] = 0; halSimEnv.spi_memories[csKey][0x27] = 0;

    // Accel Z = 8192 => 1.0 g
    int16_t rawAz = 8192;
    halSimEnv.spi_memories[csKey][0x28] = 0; halSimEnv.spi_memories[csKey][0x29] = 0;
    halSimEnv.spi_memories[csKey][0x2A] = 0; halSimEnv.spi_memories[csKey][0x2B] = 0;
    halSimEnv.spi_memories[csKey][0x2C] = rawAz & 0xFF;
    halSimEnv.spi_memories[csKey][0x2D] = (rawAz >> 8) & 0xFF;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] ISM330DHCX STM32 HAL Driver\n";
    std::cout << "========================================\n";

    // Test 1: I2C mode
    std::cout << "\n[TEST 1] Testing I2C Mode...\n";
    halSimEnv.clear();
    setupMockISM330DHCX_I2C(0x6A);

    CustomISM330DHCX ism;
    bool initI2C = ism.beginI2C(0x6A);
    std::cout << "  > beginI2C(): " << (initI2C ? "SUCCESS" : "FAILED") << "\n";
    assert(initI2C == true);

    bool readI2C = ism.readData();
    std::cout << "  > readData(): " << (readI2C ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Accel Z: " << ism.accelZ << " g (Expected ~1.0 g)\n";
    assert(readI2C == true);
    assert(isClose(ism.accelZ, 1.0f));

    // Test 2: SPI mode
    std::cout << "\n[TEST 2] Testing SPI Mode...\n";
    halSimEnv.clear();
    GpioPinKey csKey = { GPIOA, GPIO_PIN_1 };
    setupMockISM330DHCX_SPI(csKey);

    CustomISM330DHCX ismSpi;
    bool initSpi = ismSpi.beginSPI(GPIOA, GPIO_PIN_1);
    std::cout << "  > beginSPI(): " << (initSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(initSpi == true);

    bool readSpi = ismSpi.readData();
    std::cout << "  > readData(): " << (readSpi ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Accel Z: " << ismSpi.accelZ << " g (Expected ~1.0 g)\n";
    assert(readSpi == true);
    assert(isClose(ismSpi.accelZ, 1.0f));

    std::cout << "\n========================================\n";
    std::cout << "ISM330DHCX TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
