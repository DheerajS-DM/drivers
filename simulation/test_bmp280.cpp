#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../bmp.h"
#include "../bmp.cpp"

bool isClose(float a, float b, float eps = 0.1f) {
    return std::fabs(a - b) < eps;
}

void setupMockBMP280_I2C(uint16_t devAddr) {
    // CHIP ID 0x58 at 0xD0
    halSimEnv.i2c_memories[devAddr][0xD0] = 0x58;
    
    // Calibration Coefficients (Little Endian)
    // T1=27504, T2=26435, T3=-1000
    halSimEnv.i2c_memories[devAddr][0x88] = 0x70; halSimEnv.i2c_memories[devAddr][0x89] = 0x6B;
    halSimEnv.i2c_memories[devAddr][0x8A] = 0x43; halSimEnv.i2c_memories[devAddr][0x8B] = 0x67;
    halSimEnv.i2c_memories[devAddr][0x8C] = 0x18; halSimEnv.i2c_memories[devAddr][0x8D] = 0xFC;
    // P1=36477, P2=-10685, P3=3024, P4=2855, P5=140, P6=-7, P7=15500, P8=-14600, P9=6000
    halSimEnv.i2c_memories[devAddr][0x8E] = 0x7D; halSimEnv.i2c_memories[devAddr][0x8F] = 0x8E;
    halSimEnv.i2c_memories[devAddr][0x90] = 0x43; halSimEnv.i2c_memories[devAddr][0x91] = 0xD6;
    halSimEnv.i2c_memories[devAddr][0x92] = 0xD0; halSimEnv.i2c_memories[devAddr][0x93] = 0x0B;
    halSimEnv.i2c_memories[devAddr][0x94] = 0x27; halSimEnv.i2c_memories[devAddr][0x95] = 0x0B;
    halSimEnv.i2c_memories[devAddr][0x96] = 0x8C; halSimEnv.i2c_memories[devAddr][0x97] = 0x00;
    halSimEnv.i2c_memories[devAddr][0x98] = 0xF9; halSimEnv.i2c_memories[devAddr][0x99] = 0xFF;
    halSimEnv.i2c_memories[devAddr][0x9A] = 0x8C; halSimEnv.i2c_memories[devAddr][0x9B] = 0x3C;
    halSimEnv.i2c_memories[devAddr][0x9C] = 0xF8; halSimEnv.i2c_memories[devAddr][0x9D] = 0xC6;
    halSimEnv.i2c_memories[devAddr][0x9E] = 0x70; halSimEnv.i2c_memories[devAddr][0x9F] = 0x17;

    // Raw ADC Data
    // Press MSB, LSB, XLSB = 0x65, 0x5A, 0xC0 (415148)
    halSimEnv.i2c_memories[devAddr][0xF7] = 0x65;
    halSimEnv.i2c_memories[devAddr][0xF8] = 0x5A;
    halSimEnv.i2c_memories[devAddr][0xF9] = 0xC0;
    // Temp MSB, LSB, XLSB = 0x7E, 0xE9, 0x00 (519888)
    halSimEnv.i2c_memories[devAddr][0xFA] = 0x7E;
    halSimEnv.i2c_memories[devAddr][0xFB] = 0xE9;
    halSimEnv.i2c_memories[devAddr][0xFC] = 0x00;
}

void setupMockBMP280_SPI(GpioPinKey csKey) {
    // SPI masks register addresses with & 0x7F to handle R/W bit
    // CHIP ID 0x58 at 0xD0 (0xD0 & 0x7F = 0x50)
    halSimEnv.spi_memories[csKey][0xD0 & 0x7F] = 0x58;
    
    // Calibration Coefficients (LE)
    halSimEnv.spi_memories[csKey][0x88 & 0x7F] = 0x70; halSimEnv.spi_memories[csKey][0x89 & 0x7F] = 0x6B;
    halSimEnv.spi_memories[csKey][0x8A & 0x7F] = 0x43; halSimEnv.spi_memories[csKey][0x8B & 0x7F] = 0x67;
    halSimEnv.spi_memories[csKey][0x8C & 0x7F] = 0x18; halSimEnv.spi_memories[csKey][0x8D & 0x7F] = 0xFC;
    
    halSimEnv.spi_memories[csKey][0x8E & 0x7F] = 0x7D; halSimEnv.spi_memories[csKey][0x8F & 0x7F] = 0x8E;
    halSimEnv.spi_memories[csKey][0x90 & 0x7F] = 0x43; halSimEnv.spi_memories[csKey][0x91 & 0x7F] = 0xD6;
    halSimEnv.spi_memories[csKey][0x92 & 0x7F] = 0xD0; halSimEnv.spi_memories[csKey][0x93 & 0x7F] = 0x0B;
    halSimEnv.spi_memories[csKey][0x94 & 0x7F] = 0x27; halSimEnv.spi_memories[csKey][0x95 & 0x7F] = 0x0B;
    halSimEnv.spi_memories[csKey][0x96 & 0x7F] = 0x8C; halSimEnv.spi_memories[csKey][0x97 & 0x7F] = 0x00;
    halSimEnv.spi_memories[csKey][0x98 & 0x7F] = 0xF9; halSimEnv.spi_memories[csKey][0x99 & 0x7F] = 0xFF;
    halSimEnv.spi_memories[csKey][0x9A & 0x7F] = 0x8C; halSimEnv.spi_memories[csKey][0x9B & 0x7F] = 0x3C;
    halSimEnv.spi_memories[csKey][0x9C & 0x7F] = 0xF8; halSimEnv.spi_memories[csKey][0x9D & 0x7F] = 0xC6;
    halSimEnv.spi_memories[csKey][0x9E & 0x7F] = 0x70; halSimEnv.spi_memories[csKey][0x9F & 0x7F] = 0x17;

    // Raw ADC Data
    halSimEnv.spi_memories[csKey][0xF7 & 0x7F] = 0x65;
    halSimEnv.spi_memories[csKey][0xF8 & 0x7F] = 0x5A;
    halSimEnv.spi_memories[csKey][0xF9 & 0x7F] = 0xC0;
    halSimEnv.spi_memories[csKey][0xFA & 0x7F] = 0x7E;
    halSimEnv.spi_memories[csKey][0xFB & 0x7F] = 0xE9;
    halSimEnv.spi_memories[csKey][0xFC & 0x7F] = 0x00;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] BMP280 STM32 HAL Driver\n";
    std::cout << "========================================\n";

    // Test 1: I2C mode
    std::cout << "\n[TEST 1] Testing I2C Mode...\n";
    halSimEnv.clear();
    setupMockBMP280_I2C(0x76);

    CustomBMP bmp;
    bool initStatus = bmp.beginI2C(0x76);
    std::cout << "  > beginI2C(): " << (initStatus ? "SUCCESS" : "FAILED") << "\n";
    assert(initStatus == true);

    bool readStatus = bmp.readData();
    std::cout << "  > readData(): " << (readStatus ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Calculated Temperature: " << bmp.temperature << " C (Expected ~25.08 C)\n";
    std::cout << "  > Calculated Pressure:    " << bmp.pressure << " hPa (Expected ~1006.53 hPa)\n";

    assert(readStatus == true);
    assert(isClose(bmp.temperature, 25.08f));
    assert(isClose(bmp.pressure, 1006.53f));

    // Test 2: SPI mode
    std::cout << "\n[TEST 2] Testing SPI Mode...\n";
    halSimEnv.clear();
    GpioPinKey csKey = { GPIOA, GPIO_PIN_4 };
    setupMockBMP280_SPI(csKey);

    CustomBMP bmpSpi;
    bool initSpi = bmpSpi.beginSPI(GPIOA, GPIO_PIN_4);
    std::cout << "  > beginSPI(): " << (initSpi ? "SUCCESS" : "FAILED") << "\n";
    assert(initSpi == true);

    bool readSpi = bmpSpi.readData();
    std::cout << "  > readData(): " << (readSpi ? "SUCCESS" : "FAILED") << "\n";
    std::cout << "  > Calculated Temperature: " << bmpSpi.temperature << " C (Expected ~25.08 C)\n";
    std::cout << "  > Calculated Pressure:    " << bmpSpi.pressure << " hPa (Expected ~1006.53 hPa)\n";

    assert(readSpi == true);
    assert(isClose(bmpSpi.temperature, 25.08f));
    assert(isClose(bmpSpi.pressure, 1006.53f));

    std::cout << "\n========================================\n";
    std::cout << "BMP280 TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
