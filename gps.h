#ifndef GPS_H
#define GPS_H

#include <Arduino.h>
#include <Stream.h>

class CustomGPS {
public:
    float latitude;
    float longitude;
    float altitude;
    uint8_t fixQuality;
    uint8_t satellites;

    CustomGPS();

    void begin(Stream *streamObj);
    bool readData();

private:
    Stream *stream;
    char buffer[120];
    uint8_t bufIdx;

    bool parseNMEA();
    float parseDegrees(const char *term);
};

#endif
