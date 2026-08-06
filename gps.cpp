#include "gps.h"
#include <string.h>
#include <stdlib.h>

CustomGPS::CustomGPS() : latitude(0.0), longitude(0.0), altitude(0.0), fixQuality(0), satellites(0), stream(nullptr), bufIdx(0) {}

void CustomGPS::begin(Stream *streamObj) {
    stream = streamObj;
    bufIdx = 0;
}

bool CustomGPS::readData() {
    if (!stream) return false;
    bool parsed = false;

    while (stream->available()) {
        char c = stream->read();
        
        if (c == '\n') {
            buffer[bufIdx] = '\0';
            if (parseNMEA()) {
                parsed = true;
            }
            bufIdx = 0;
        } else if (c != '\r' && bufIdx < sizeof(buffer) - 1) {
            buffer[bufIdx++] = c;
        }
    }
    return parsed;
}

float CustomGPS::parseDegrees(const char *term) {
    if (!term || term[0] == '\0') return 0.0;
    float val = atof(term);
    int degrees = (int)(val / 100.0);
    float minutes = val - (degrees * 100.0);
    return (float)degrees + (minutes / 60.0);
}

bool CustomGPS::parseNMEA() {
    if (strncmp(buffer, "$GPGGA", 6) != 0 && strncmp(buffer, "$GNGGA", 6) != 0) {
        return false;
    }

    char *token;
    char *rest = buffer;
    int field = 0;

    while ((token = strtok_r(rest, ",", &rest))) {
        switch (field) {
            case 2: // Latitude
                latitude = parseDegrees(token);
                break;
            case 3: // N/S
                if (token[0] == 'S') latitude = -latitude;
                break;
            case 4: // Longitude
                longitude = parseDegrees(token);
                break;
            case 5: // E/W
                if (token[0] == 'W') longitude = -longitude;
                break;
            case 6: // Fix quality
                fixQuality = atoi(token);
                break;
            case 7: // Satellites
                satellites = atoi(token);
                break;
            case 9: // Altitude
                altitude = atof(token);
                break;
        }
        field++;
    }
    
    return true;
}
