#include <iostream>
#include <iomanip>
#include <cassert>
#include <cmath>
#include <cstring>
#include "Arduino.h"
#include "../gps.cpp"

// Instantiate mock globals
SerialMock Serial;

// Helper to check floats within epsilon
bool isClose(float a, float b, float epsilon = 0.0001f) {
    return std::fabs(a - b) < epsilon;
}

int main() {
    std::cout << "====================================\n";
    std::cout << "RUNNING C++ GPS PARSER SIMULATION\n";
    std::cout << "====================================\n";

    CustomGPS gps;
    
    // --- TEST 1: Basic Initialization ---
    std::cout << "[TEST 1] Initialization Verification...\n";
    gps.begin();
    assert(gps.fixQuality == 0);
    assert(gps.satCount == 0);
    assert(isClose(gps.latitude, 0.0f));
    assert(isClose(gps.longitude, 0.0f));
    assert(strcmp(gps.utcTime, "N/A") == 0);
    assert(strcmp(gps.utcDate, "N/A") == 0);
    std::cout << "  > Passed.\n\n";

    // --- TEST 2: Valid GPGGA Sentence ---
    std::cout << "[TEST 2] Parsing Valid GPGGA Sentence...\n";
    const char* gpgga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\n";
    bool encodedGga = false;
    for (int i = 0; gpgga[i] != '\0'; i++) {
        if (gps.encode(gpgga[i])) {
            encodedGga = true;
        }
    }
    
    assert(encodedGga == true);
    assert(gps.fixQuality == 1);
    assert(gps.satCount == 8);
    // 48 deg 07.038 min = 48 + 7.038/60 = 48.1173
    assert(isClose(gps.latitude, 48.1173f));
    // 11 deg 31.000 min = 11 + 31/60 = 11.516667
    assert(isClose(gps.longitude, 11.516667f));
    assert(isClose(gps.altitudeVal, 545.4f));
    assert(strcmp(gps.utcTime, "12:35:19") == 0);
    assert(gps.hasNewFix == true);
    
    gps.displayTelemetry();
    std::cout << "  > Passed.\n\n";

    // --- TEST 3: Valid GPRMC Sentence ---
    std::cout << "[TEST 3] Parsing Valid GPRMC Sentence...\n";
    gps.hasNewFix = false; // Reset flag to check if RMC sets it (it shouldn't set hasNewFix = true, only updates date/speed)
    const char* gprmc = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230726,003.1,W*67\n";
    bool encodedRmc = false;
    for (int i = 0; gprmc[i] != '\0'; i++) {
        if (gps.encode(gprmc[i])) {
            encodedRmc = true;
        }
    }
    
    assert(encodedRmc == true);
    assert(isClose(gps.speedKnots, 22.4f));
    assert(strcmp(gps.utcDate, "23/07/2026") == 0);
    assert(gps.hasNewFix == false); // hasNewFix is updated by GGA (has coordinate fix)
    
    gps.displayTelemetry();
    std::cout << "  > Passed.\n\n";

    // --- TEST 4: Invalid Checksum ---
    std::cout << "[TEST 4] Invalid Checksum Rejection...\n";
    // Modified *47 to *48 (incorrect checksum)
    const char* corruptGga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\n";
    bool encodedCorrupt = false;
    for (int i = 0; corruptGga[i] != '\0'; i++) {
        if (gps.encode(corruptGga[i])) {
            encodedCorrupt = true;
        }
    }
    assert(encodedCorrupt == false);
    std::cout << "  > Passed (corrupted sentence rejected).\n\n";

    // --- TEST 5: Buffer Overflow Protection ---
    std::cout << "[TEST 5] Buffer Overflow Prevention...\n";
    // Feed 150 'A' characters without a newline
    for (int i = 0; i < 150; i++) {
        gps.encode('A');
    }
    // Now feed a valid sentence to check if parser has self-recovered
    bool recovered = false;
    for (int i = 0; gpgga[i] != '\0'; i++) {
        if (gps.encode(gpgga[i])) {
            recovered = true;
        }
    }
    assert(recovered == true);
    std::cout << "  > Passed (system self-recovered after buffer reset).\n\n";

    std::cout << "====================================\n";
    std::cout << "SIMULATION SUCCESSFUL! ALL TESTS PASSED.\n";
    std::cout << "====================================\n";

    return 0;
}
