#ifndef PYRO_H
#define PYRO_H

#include <Arduino.h>

class CustomPyro {
public:
    CustomPyro();

    void begin(uint8_t firePin, int sensePin = -1);
    
    void arm();
    void disarm();
    bool isArmed();

    void fire(uint32_t duration_ms = 1000);
    
    int checkContinuity();

private:
    uint8_t _firePin;
    int _sensePin;
    bool _armed;
};

#endif
