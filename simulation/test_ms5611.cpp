#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../ms5611.h"
#include "../ms5611.cpp"

bool isClose(float a, float b, float eps = 1.0f) {
    return std::fabs(a - b) < eps;
}

void setupMockMS5611_I2C(uint16_t devAddr) {
    uint16_t prom[8] = {0, 40114, 36706, 23070, 26501, 32427, 28686, 0};
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t reg = 0xA0 + (i * 2);
        halSimEnv.i2c_memories[devAddr][reg] = (prom[i] >> 8) & 0xFF;
        halSimEnv.i2c_memories[devAddr][reg + 1] = prom[i] & 0xFF;
    }
    halSimEnv.i2c_memories[devAddr][0x00] = 0x80;
    halSimEnv.i2c_memories[devAddr][0x01] = 0x00;
    halSimEnv.i2c_memories[devAddr][0x02] = 0x00;
}

void setupMockMS5611_SPI(GpioPinKey csKey) {
    uint16_t prom[8] = {0, 40114, 36706, 23070, 26501, 32427, 28686, 0};
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t reg = 0xA0 + (i * 2);
        // SPI mock masks with & 0x7F
        halSimEnv.spi_memories[csKey][reg & 0x7F] = (prom[i] >> 8) & 0xFF;
        halSimEnv.spi_memories[csKey][(reg + 1) & 0x7F] = prom[i] & 0xFF;
    }
    // ADC read command 0x00
    halSimEnv.spi_memories[csKey][0x00] = 0x80;
    halSimEnv.spi_memories[csKey][0x01] = 0x00;
    halSimEnv.spi_memories[csKey][0x02] = 0x00;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] MS5611 STM32 HAL Driver\n";
    std::cout << "========================================\n";

    // Test 1: I2C mode
    std::cout << "\n[TEST 1] Testing I2C Mode...\n";
    halSimEnv.clear();
    setupMockMS5611_I2C(0x77);

    CustomMS5611 ms;
    bool initI2C = ms.beginI2C(0x77);
    std::cout << "  > beginI2C(): " << (initI2C ? "SUCCESS" : "FAILED") << "\n";
    assert(initI2C == true);

    bool readI2C = ms.readData();
    std::cout << "  > readData(): " << (readI2C ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Calculated Temperature: " << ms.temperature << " C\n";
    std::cout << "  > Calculated Pressure:    " << ms.pressure << " hPa\n";
    assert(readI2C == true);

    // Test 2: SPI mode
    std::cout << "\n[TEST 2] Testing SPI Mode...\n";
    halSimEnv.clear();
    GpioPinKey csKey = { GPIOA, GPIO_PIN_5 };
    setupMockMS5611_SPI(csKey);

    CustomMS5611 msSpi;
    bool initSpi = msSpi.beginSPI(GPIOA, GPIO_PIN_5);
    std::cout << "  > beginSPI(): " << (initSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(initSpi == true);

    bool readSpi = msSpi.readData();
    std::cout << "  > readData(): " << (readSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(readSpi == true);

    std::cout << "\n========================================\n";
    std::cout << "MS5611 TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
