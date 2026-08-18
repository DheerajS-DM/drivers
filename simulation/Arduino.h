#pragma once
#include <stdint.h>
#include <iostream>
#include <map>
#include <iomanip>
#include <vector>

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

#define SIMULATION 1
#include "../baremetal_wire.h"

extern SerialMock Serial;

inline unsigned long millis() { return 1000; }
inline void delay(unsigned long) {}
inline void delayMicroseconds(unsigned int) {}
inline void pinMode(uint8_t pin, uint8_t mode) {}
inline void digitalWrite(uint8_t pin, uint8_t val) {}
inline unsigned long pulseIn(uint8_t pin, uint8_t value, unsigned long timeout) { return 1000; } 
