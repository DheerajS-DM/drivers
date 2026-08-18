#include <iostream>
#include <iomanip>
#include "Arduino.h"
#include "Wire.h"

// Define globals
HAL_SimulationEnvironment halSimEnv;
SerialMock Serial;

// Include the drivers directly (dirty but works perfectly for testing)
#include "../bmp.cpp"
#include "../mpu.cpp"

void setupMockBMP() {
    uint8_t addr = 0x76;
    halSimEnv.i2c_memories[addr].clear();
    halSimEnv.i2c_memories[addr][0xD0] = 0x58; // CHIP ID
    
    // Mock Calibration Data (Little Endian)
    // T1=27504, T2=26435, T3=-1000
    halSimEnv.i2c_memories[addr][0x88] = 0x70; halSimEnv.i2c_memories[addr][0x89] = 0x6B;
    halSimEnv.i2c_memories[addr][0x8A] = 0x43; halSimEnv.i2c_memories[addr][0x8B] = 0x67;
    halSimEnv.i2c_memories[addr][0x8C] = 0x18; halSimEnv.i2c_memories[addr][0x8D] = 0xFC;
    // P1=36477, P2=-10685, P3=3024, P4=2855, P5=140, P6=-7, P7=15500, P8=-14600, P9=6000
    halSimEnv.i2c_memories[addr][0x8E] = 0x7D; halSimEnv.i2c_memories[addr][0x8F] = 0x8E;
    halSimEnv.i2c_memories[addr][0x90] = 0x43; halSimEnv.i2c_memories[addr][0x91] = 0xD6;
    halSimEnv.i2c_memories[addr][0x92] = 0xD0; halSimEnv.i2c_memories[addr][0x93] = 0x0B;
    halSimEnv.i2c_memories[addr][0x94] = 0x27; halSimEnv.i2c_memories[addr][0x95] = 0x0B;
    halSimEnv.i2c_memories[addr][0x96] = 0x8C; halSimEnv.i2c_memories[addr][0x97] = 0x00;
    halSimEnv.i2c_memories[addr][0x98] = 0xF9; halSimEnv.i2c_memories[addr][0x99] = 0xFF;
    halSimEnv.i2c_memories[addr][0x9A] = 0x8C; halSimEnv.i2c_memories[addr][0x9B] = 0x3C;
    halSimEnv.i2c_memories[addr][0x9C] = 0xF8; halSimEnv.i2c_memories[addr][0x9D] = 0xC6;
    halSimEnv.i2c_memories[addr][0x9E] = 0x70; halSimEnv.i2c_memories[addr][0x9F] = 0x17;

    // Mock Raw Data 
    // Temp ADC: 519888 (0x07EE90) -> yields ~25.08 C with above calib
    halSimEnv.i2c_memories[addr][0xFA] = 0x7E; // Temp MSB
    halSimEnv.i2c_memories[addr][0xFB] = 0xE9; // Temp LSB
    halSimEnv.i2c_memories[addr][0xFC] = 0x00; // Temp XLSB
    
    // Press ADC: 415148 (0x0655AC) -> yields ~1006.53 hPa
    halSimEnv.i2c_memories[addr][0xF7] = 0x65; // Press MSB
    halSimEnv.i2c_memories[addr][0xF8] = 0x5A; // Press LSB
    halSimEnv.i2c_memories[addr][0xF9] = 0xC0; // Press XLSB
}

void setupMockMPU() {
    uint8_t addr = 0x68;
    halSimEnv.i2c_memories[addr].clear();
    halSimEnv.i2c_memories[addr][0x75] = 0x68; // WHO_AM_I
    
    // Mock Raw Data (Big Endian)
    // AccelX: 16384 (1g) => 0x4000
    halSimEnv.i2c_memories[addr][0x3B] = 0x40; halSimEnv.i2c_memories[addr][0x3C] = 0x00;
    // AccelY: -8192 (-0.5g) => 0xE000
    halSimEnv.i2c_memories[addr][0x3D] = 0xE0; halSimEnv.i2c_memories[addr][0x3E] = 0x00;
    // AccelZ: 0 (0g) => 0x0000
    halSimEnv.i2c_memories[addr][0x3F] = 0x00; halSimEnv.i2c_memories[addr][0x40] = 0x00;
    
    // TempRaw: 0 (36.53C)
    halSimEnv.i2c_memories[addr][0x41] = 0x00; halSimEnv.i2c_memories[addr][0x42] = 0x00;
    
    // GyroX: 131 (1 deg/s) => 0x0083
    halSimEnv.i2c_memories[addr][0x43] = 0x00; halSimEnv.i2c_memories[addr][0x44] = 0x83;
    // GyroY: -1310 (-10 deg/s) => 0xFADE
    halSimEnv.i2c_memories[addr][0x45] = 0xFA; halSimEnv.i2c_memories[addr][0x46] = 0xDE;
    // GyroZ: 0
    halSimEnv.i2c_memories[addr][0x47] = 0x00; halSimEnv.i2c_memories[addr][0x48] = 0x00;
}

int main() {
    std::cout << "====================================\n";
    std::cout << "RUNNING C++ HARDWARE DRIVER SIMULATION\n";
    std::cout << "====================================\n";

    // --- TEST 1: BMP280 ---
    std::cout << "\n[TEST 1] BMP280 INITIALIZATION & MATH VALIDATION...\n";
    setupMockBMP();
    CustomBMP bmp;
    if (bmp.beginI2C(0x76)) {
        std::cout << "  > beginI2C() returned TRUE (Success)\n";
    } else {
        std::cout << "  > beginI2C() returned FALSE (Error: " << bmp.lastError << ")\n";
    }
    
    if (bmp.readData()) {
        std::cout << "  > readData() returned TRUE\n";
        std::cout << "  > Calculated Temp: " << std::fixed << std::setprecision(2) << bmp.temperature << " C (Expected ~25.08)\n";
        std::cout << "  > Calculated Pres: " << std::fixed << std::setprecision(2) << bmp.pressure << " hPa (Expected ~1006.53)\n";
    } else {
        std::cout << "  > readData() returned FALSE (Error: " << bmp.lastError << ")\n";
    }

    // --- TEST 2: MPU6050 ---
    std::cout << "\n[TEST 2] MPU-6050 INITIALIZATION & SIGN EXTENSION VALIDATION...\n";
    setupMockMPU();
    CustomMPU mpu;
    if (mpu.beginI2C(0x68)) {
        std::cout << "  > beginI2C() returned TRUE (Success)\n";
    } else {
        std::cout << "  > beginI2C() returned FALSE (Error: " << mpu.lastError << ")\n";
    }
    
    if (mpu.readData()) {
        std::cout << "  > readData() returned TRUE\n";
        std::cout << "  > Accel [X,Y,Z] (g):      " << mpu.accelX << ", " << mpu.accelY << ", " << mpu.accelZ << " (Expected 1.0, -0.5, 0.0)\n";
        std::cout << "  > Gyro  [X,Y,Z] (deg/s):  " << mpu.gyroX << ", " << mpu.gyroY << ", " << mpu.gyroZ << " (Expected 1.0, -10.0, 0.0)\n";
        std::cout << "  > Temp  (C):              " << mpu.temperature << " (Expected 36.53)\n";
    } else {
        std::cout << "  > readData() returned FALSE (Error: " << mpu.lastError << ")\n";
    }
    
    // --- TEST 3: I2C ERROR HANDLING ---
    std::cout << "\n[TEST 3] FAIL-SAFE / TIMEOUT VALIDATION...\n";
    // Simulate unplugged sensor
    halSimEnv.clear(); 
    CustomBMP badBmp;
    if (!badBmp.beginI2C(0x76)) {
        std::cout << "  > badBmp.beginI2C() returned FALSE as expected when CHIP_ID is missing.\n";
    }

    std::cout << "\n====================================\n";
    std::cout << "SIMULATION COMPLETE.\n";
    std::cout << "====================================\n";
    
    return 0;
}
