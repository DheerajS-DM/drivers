#pragma once
#include <stdint.h>
#include <iostream>
#include <map>
#include <iomanip>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1

class SerialMock {
public:
    void begin(unsigned long baud) {}
    explicit operator bool() const { return true; }
    void print(const char* str) { std::cout << str; }
    void print(float val) { std::cout << val; }
    void println(const char* str) { std::cout << str << std::endl; }
    void println(float val) { std::cout << val << std::endl; }
};

class TwoWire {
public:
    void begin() {}
    void setClock(uint32_t clock) {}
    void beginTransmission(uint8_t address) {
        writingReg = false; // Reset state
    }
    
    void write(uint8_t data) {
        if (!writingReg) {
            currentReg = data;
            writingReg = true; // We received the register address
        } else {
            // Write to mock memory
            memMap[currentReg++] = data;
        }
    }
    
    int endTransmission(bool stop = true) { 
        return 0; // 0 = Success
    }
    
    uint8_t requestFrom(uint8_t address, uint8_t quantity) {
        bytesAvailable = quantity;
        readIndex = 0;
        return quantity;
    }
    
    int available() {
        return bytesAvailable - readIndex;
    }
    
    uint8_t read() {
        if (readIndex < bytesAvailable) {
            uint8_t val = memMap[currentReg++];
            readIndex++;
            return val;
        }
        return 0;
    }

    uint8_t currentReg = 0;
    bool writingReg = false;
    int bytesAvailable = 0;
    int readIndex = 0;
    
    // MOCK MEMORY MAP
    std::map<uint8_t, uint8_t> memMap;
};

extern TwoWire Wire;
extern SerialMock Serial;

inline unsigned long millis() { return 1000; }
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}
inline void pinMode(uint8_t pin, uint8_t mode) {}
inline void digitalWrite(uint8_t pin, uint8_t val) {}
inline unsigned long pulseIn(uint8_t pin, uint8_t value, unsigned long timeout) { return 1000; } 
