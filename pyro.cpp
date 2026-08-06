#include "pyro.h"

CustomPyro::CustomPyro() : _firePin(255), _sensePin(-1), _armed(false) {}

void CustomPyro::begin(uint8_t firePin, int sensePin) {
    _firePin = firePin;
    _sensePin = sensePin;
    _armed = false;

    pinMode(_firePin, OUTPUT);
    digitalWrite(_firePin, LOW);

    if (_sensePin >= 0) {
        pinMode(_sensePin, INPUT);
    }
}

void CustomPyro::arm() {
    _armed = true;
}

void CustomPyro::disarm() {
    _armed = false;
    digitalWrite(_firePin, LOW);
}

bool CustomPyro::isArmed() {
    return _armed;
}

void CustomPyro::fire(uint32_t duration_ms) {
    if (_armed && _firePin != 255) {
        digitalWrite(_firePin, HIGH);
        delay(duration_ms);
        digitalWrite(_firePin, LOW);
        _armed = false; // Auto-disarm after firing for safety
    }
}

int CustomPyro::checkContinuity() {
    if (_sensePin >= 0) {
        return analogRead(_sensePin);
    }
    return -1;
}
