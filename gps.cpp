#include "gps.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

CustomGPS::CustomGPS() : 
    latitude(0.0), longitude(0.0), altitude(0.0), 
    speedKnots(0.0), courseDegrees(0.0), 
    fixQuality(0), satellites(0), bufIdx(0) {}

void CustomGPS::begin() {
    bufIdx = 0;
    latitude = 0.0;
    longitude = 0.0;
    altitude = 0.0;
    speedKnots = 0.0;
    courseDegrees = 0.0;
    fixQuality = 0;
    satellites = 0;
}

bool CustomGPS::encode(char c) {
    if (c == '\n') {
        buffer[bufIdx] = '\0';
        bool parsed = parseNMEA();
        bufIdx = 0;
        return parsed;
    } else if (c != '\r' && bufIdx < sizeof(buffer) - 1) {
        buffer[bufIdx++] = c;
    }
    return false;
}

double CustomGPS::parseDegrees(const char *term) {
    if (!term || term[0] == '\0') return 0.0;
    double val = atof(term);
    int degrees = (int)(val / 100.0);
    double minutes = val - (degrees * 100.0);
    return (double)degrees + (minutes / 60.0);
}

bool CustomGPS::parseNMEA() {
    // 1. Verify Checksum first
    char *asterisk = strchr(buffer, '*');
    if (!asterisk) return false;
    
    unsigned int receivedChecksum = 0;
    if (sscanf(asterisk + 1, "%2x", &receivedChecksum) != 1 &&
        sscanf(asterisk + 1, "%2X", &receivedChecksum) != 1) {
        return false;
    }
    
    uint8_t calculatedChecksum = 0;
    char *p = buffer;
    if (*p == '$') p++;
    while (p < asterisk) {
        calculatedChecksum ^= *p++;
    }
    
    if (calculatedChecksum != receivedChecksum) {
        return false;
    }
    
    // 2. Identify sentence type
    bool isGGA = (strncmp(buffer, "$GPGGA", 6) == 0 || strncmp(buffer, "$GNGGA", 6) == 0);
    bool isRMC = (strncmp(buffer, "$GPRMC", 6) == 0 || strncmp(buffer, "$GNRMC", 6) == 0);
    
    if (!isGGA && !isRMC) {
        return false;
    }
    
    // Make a copy of the buffer because strtok_r modifies it
    char tempBuf[128];
    strncpy(tempBuf, buffer, sizeof(tempBuf));
    tempBuf[sizeof(tempBuf) - 1] = '\0';
    
    char *token;
    char *rest = tempBuf;
    int field = 0;
    
    // Double buffer
    double tempLat = latitude;
    double tempLon = longitude;
    double tempAlt = altitude;
    double tempSpeed = speedKnots;
    double tempCourse = courseDegrees;
    uint8_t tempFix = fixQuality;
    uint8_t tempSats = satellites;
    
    bool rmcValid = false;
    
    while ((token = strtok_r(rest, ",", &rest))) {
        char *ast = strchr(token, '*');
        if (ast) {
            *ast = '\0';
        }
        
        if (isGGA) {
            switch (field) {
                case 2: // Latitude
                    tempLat = parseDegrees(token);
                    break;
                case 3: // N/S
                    if (token[0] == 'S') tempLat = -tempLat;
                    break;
                case 4: // Longitude
                    tempLon = parseDegrees(token);
                    break;
                case 5: // E/W
                    if (token[0] == 'W') tempLon = -tempLon;
                    break;
                case 6: // Fix quality
                    tempFix = (uint8_t)atoi(token);
                    break;
                case 7: // Satellites
                    tempSats = (uint8_t)atoi(token);
                    break;
                case 9: // Altitude
                    tempAlt = atof(token);
                    break;
            }
        } else if (isRMC) {
            switch (field) {
                case 2: // Status (A=active, V=void)
                    rmcValid = (token[0] == 'A');
                    if (rmcValid) {
                        if (tempFix == 0) tempFix = 1;
                    } else {
                        tempFix = 0;
                    }
                    break;
                case 3: // Latitude
                    tempLat = parseDegrees(token);
                    break;
                case 4: // N/S
                    if (token[0] == 'S') tempLat = -tempLat;
                    break;
                case 5: // Longitude
                    tempLon = parseDegrees(token);
                    break;
                case 6: // E/W
                    if (token[0] == 'W') tempLon = -tempLon;
                    break;
                case 7: // Speed in knots
                    tempSpeed = atof(token);
                    break;
                case 8: // Course in degrees
                    tempCourse = atof(token);
                    break;
            }
        }
        field++;
    }
    
    // Commit only if fix is valid
    if (tempFix > 0) {
        latitude = tempLat;
        longitude = tempLon;
        altitude = tempAlt;
        speedKnots = tempSpeed;
        courseDegrees = tempCourse;
        fixQuality = tempFix;
        satellites = tempSats;
        return true;
    } else {
        fixQuality = 0;
        return false;
    }
}
