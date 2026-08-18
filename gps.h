#ifndef GPS_H
#define GPS_H

#include "baremetal_uart.h"

class CustomGPS {
public:
    double latitude;
    double longitude;
    double altitude;
    double speedKnots;
    double courseDegrees;
    uint8_t fixQuality;
    uint8_t satellites;

    CustomGPS();

    void begin();
    bool encode(char c);

private:
    char buffer[120];
    uint8_t bufIdx;

    bool parseNMEA();
    double parseDegrees(const char *term);
};

#endif
