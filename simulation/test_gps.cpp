#include <iostream>
#include <iomanip>
#include <cmath>
#include <cassert>

#define SIMULATION 1
#include "stmsim.h"
HAL_SimulationEnvironment halSimEnv;

#include "../gps.h"
#include "../gps.cpp"

bool isClose(double a, double b, double eps = 0.00001) {
    return std::fabs(a - b) < eps;
}

int main() {
    std::cout << "========================================\n";
    std::cout << "[SIMULATION TEST] GPS NMEA STM32 HAL Driver\n";
    std::cout << "========================================\n";

    CustomGPS gps;
    gps.begin();

    // Test 1: Valid GPGGA Sentence (Checksum = 0x47)
    std::cout << "\n[TEST 1] Testing GGA Sentence Parsing...\n";
    const char* gga_nmea = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\n";
    bool gga_parsed = false;
    for (int i = 0; gga_nmea[i] != '\0'; i++) {
        if (gps.encode(gga_nmea[i])) {
            gga_parsed = true;
        }
    }
    
    std::cout << "  > GGA Parsed: " << (gga_parsed ? "TRUE" : "FALSE") << "\n";
    std::cout << "  > Latitude:   " << std::fixed << std::setprecision(6) << gps.latitude << " deg (Expected ~48.117300)\n";
    std::cout << "  > Longitude:  " << std::fixed << std::setprecision(6) << gps.longitude << " deg (Expected ~11.516667)\n";
    std::cout << "  > Altitude:   " << gps.altitude << " m (Expected 545.4)\n";
    std::cout << "  > Satellites: " << (int)gps.satellites << " (Expected 8)\n";

    assert(gga_parsed == true);
    assert(isClose(gps.latitude, 48.117300));
    assert(isClose(gps.longitude, 11.516667));
    assert(isClose(gps.altitude, 545.4));
    assert(gps.satellites == 8);

    // Test 2: Valid GPRMC Sentence (Checksum = 0x6A)
    std::cout << "\n[TEST 2] Testing RMC Sentence Parsing...\n";
    const char* rmc_nmea = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\n";
    bool rmc_parsed = false;
    for (int i = 0; rmc_nmea[i] != '\0'; i++) {
        if (gps.encode(rmc_nmea[i])) {
            rmc_parsed = true;
        }
    }
    
    std::cout << "  > RMC Parsed: " << (rmc_parsed ? "TRUE" : "FALSE") << "\n";
    std::cout << "  > Latitude:   " << std::fixed << std::setprecision(6) << gps.latitude << " deg\n";
    std::cout << "  > Longitude:  " << std::fixed << std::setprecision(6) << gps.longitude << " deg\n";
    std::cout << "  > Speed:      " << gps.speedKnots << " knots (Expected 22.4)\n";
    std::cout << "  > Course:     " << gps.courseDegrees << " deg (Expected 84.4)\n";

    assert(rmc_parsed == true);
    assert(isClose(gps.speedKnots, 22.4));
    assert(isClose(gps.courseDegrees, 84.4));

    // Test 3: Corrupted Checksum Check
    std::cout << "\n[TEST 3] Testing Checksum Rejection...\n";
    const char* bad_nmea = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*99\n"; // Bad Checksum
    bool bad_parsed = false;
    for (int i = 0; bad_nmea[i] != '\0'; i++) {
        if (gps.encode(bad_nmea[i])) {
            bad_parsed = true;
        }
    }
    std::cout << "  > Bad Checksum Parsed: " << (bad_parsed ? "TRUE" : "FALSE (Correct)") << "\n";
    assert(bad_parsed == false);

    // Test 4: Invalid/No Fix Check
    std::cout << "\n[TEST 4] Testing No Fix Rejection...\n";
    const char* no_fix_nmea = "$GPGGA,123519,4807.038,N,01131.000,E,0,08,0.9,545.4,M,46.9,M,,*46\n"; // Fix = 0, Checksum = 46
    bool no_fix_parsed = false;
    for (int i = 0; no_fix_nmea[i] != '\0'; i++) {
        if (gps.encode(no_fix_nmea[i])) {
            no_fix_parsed = true;
        }
    }
    std::cout << "  > No Fix Parsed: " << (no_fix_parsed ? "TRUE" : "FALSE (Correct)") << "\n";
    assert(no_fix_parsed == false);

    std::cout << "\n========================================\n";
    std::cout << "GPS NMEA TEST PASSED SUCCESSFULLY!\n";
    std::cout << "========================================\n";
    return 0;
}
