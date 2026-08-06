# Minimal GPS Driver: Complete Line-by-Line Code & Build Guide

This document presents the complete codebase for the minimal GPS UART driver and simulation suite. Each code block is accompanied by an in-depth line-by-line explanation detailing the mathematical models, type layouts, and runtime state machines.

---

## 1. Class Interface: [gps.h](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/gps.h)

The header defines configuration constants, protocol structure mappings ("registers"), and class interfaces.

```cpp
#ifndef GPS_H
#define GPS_H
```
* **Explanation**: Preprocessor guards to prevent duplicate definitions of the `CustomGPS` class if the header is included in multiple translation units.

```cpp
#include <Arduino.h>
```
* **Explanation**: Pulls in standard Arduino type definitions (`int32_t`, `uint8_t`, `boolean`) and serial methods.

### Register Mapping Definitions
```cpp
// NMEA Sentence Identifiers
#define NMEA_REG_SENTENCE_TYPE      0
```
* **Explanation**: Declares register `0` as the offset containing the NMEA sentence type identifier (e.g. `GPGGA` or `GPRMC`).

```cpp
// GPGGA/GNGGA Sentence Field Registers
#define NMEA_REG_GGA_UTC_TIME       1
#define NMEA_REG_GGA_LATITUDE       2
#define NMEA_REG_GGA_NS_INDICATOR   3
#define NMEA_REG_GGA_LONGITUDE      4
#define NMEA_REG_GGA_EW_INDICATOR   5
#define NMEA_REG_GGA_FIX_QUALITY    6
#define NMEA_REG_GGA_SATELLITES     7
#define NMEA_REG_GGA_HDOP           8
#define NMEA_REG_GGA_ALTITUDE       9
```
* **Explanation**: Maps GGA sentence indices to abstract "field registers". This enables configuration of term positions without using magic numbers, facilitating easy modification if the NMEA message format changes.

```cpp
// GPRMC/GNRMC Sentence Field Registers
#define NMEA_REG_RMC_UTC_TIME       1
#define NMEA_REG_RMC_STATUS         2
#define NMEA_REG_RMC_LATITUDE       3
#define NMEA_REG_RMC_NS_INDICATOR   4
#define NMEA_REG_RMC_LONGITUDE      5
#define NMEA_REG_RMC_EW_INDICATOR   6
#define NMEA_REG_RMC_SPEED_KNOTS    7
#define NMEA_REG_RMC_COURSE_DEG     8
#define NMEA_REG_RMC_DATE           9
```
* **Explanation**: Maps RMC sentence field indexes to configuration constants.

```cpp
// UBX Protocol Frame Header
#define UBX_SYNC_CHAR_1             0xB5
#define UBX_SYNC_CHAR_2             0x62
```
* **Explanation**: Defines the standard Sync characters for u-blox UBX configuration frames.

```cpp
// UBX Configuration Class Register
#define UBX_CLASS_CFG               0x06
```
* **Explanation**: Maps the UBX `CFG` class identifier.

```cpp
// UBX Configuration ID Registers
#define UBX_CFG_PRT                 0x00  // Port Configuration (UART, DDC)
#define UBX_CFG_MSG                 0x01  // Message Rate Configuration
#define UBX_CFG_RATE                0x08  // Navigation Rate Configuration
#define UBX_CFG_RXM                 0x11  // Power Management Setup (Continuous vs. Power Save)
```
* **Explanation**: Maps standard configuration IDs to registers as documented in the NEO-7 Receiver Description. Used when generating configuration packets to change serial speeds or toggle Power Save Mode.

### Class Declaration
```cpp
class CustomGPS {
public:
    // GPS Telemetry using strict, explicit C integer types
    int32_t latitude;   // millionths of a degree (scaled by 1,000,000)
    int32_t longitude;  // millionths of a degree (scaled by 1,000,000)
    int32_t altitudeVal; // centimeters (scaled by 100)
    int32_t speedKnots;  // 100ths of a knot (scaled by 100)
    int16_t satCount;
    uint8_t fixQuality;
    bool hasNewFix;
```
* **Explanation**: Declares public telemetry variables. By using `int32_t` and `int16_t` values scaled by specific multipliers instead of floating-point `float` or `double`, we avoid precision loss (critical for GPS coordinates) and eliminate hardware float dependency.

```cpp
    CustomGPS();
    void begin();
    bool encode(char c);
    void displayTelemetry();
```
* **Explanation**: Public methods for constructing, initializing, stream parsing, and reporting data.

```cpp
    // Constant definitions for invalid age/data
    enum {
        GPS_INVALID_AGE = 0xFFFFFFFF,
        GPS_INVALID_ANGLE = 999999999,
        GPS_INVALID_ALTITUDE = 999999999,
        GPS_INVALID_SPEED = 999999999,
        GPS_INVALID_SATELLITES = 0xFF
    };
```
* **Explanation**: Out-of-bounds constants used to indicate uninitialized or invalid telemetry data.

```cpp
private:
    enum { _GPS_SENTENCE_GPGGA, _GPS_SENTENCE_GPRMC, _GPS_SENTENCE_OTHER };
```
* **Explanation**: Enum representing internally supported sentence parser modes.

```cpp
    // Parsing state variables
    uint8_t _parity;
    bool _is_checksum_term;
    char _term[16];
    uint8_t _sentence_type;
    uint8_t _term_number;
    uint8_t _term_offset;
    bool _gps_data_good;
```
* **Explanation**: Internal tracking variables:
  * `_parity`: Running XOR checksum calculation byte.
  * `_is_checksum_term`: Flag set once `*` is hit, marking the start of checksum bytes.
  * `_term[16]`: Static term buffer (max 15 chars + null). TinyGPS logic only requires storing the *current comma-separated field* rather than the whole line, saving significant RAM.
  * `_sentence_type`: Active parsed packet mode.
  * `_term_number`: Count of fields parsed in the current sentence.
  * `_term_offset`: Character index in the current field buffer.
  * `_gps_data_good`: Verification indicator for sentence integrity.

```cpp
    // Temporary variables for double buffering
    int32_t _new_latitude;
    int32_t _new_longitude;
    int32_t _new_altitude;
    int32_t _new_speed;
    int16_t _new_satCount;
    uint8_t _new_fixQuality;
```
* **Explanation**: **Double Buffering**: Prevents corrupt packets from polluting the public API. Values are parsed here first, and only copied to active variables upon checksum confirmation.

```cpp
    // Parsing utility methods
    int from_hex(char a);
    int32_t parse_decimal();
    int32_t parse_degrees();
    bool term_complete();
    bool gpsisdigit(char c) { return c >= '0' && c <= '9'; }
    int32_t gpsatol(const char *str);
    int gpsstrcmp(const char *str1, const char *str2);
};

#endif // GPS_H
```
* **Explanation**: Private utilities for string conversions, digit validation, and comparing characters.

---

## 2. Implementation: [gps.cpp](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/gps.cpp)

### Constructor & Setup
```cpp
#include "gps.h"
#include <string.h>
#include <stdlib.h>

CustomGPS::CustomGPS() {
    begin();
}
```
* **Explanation**: Binds header and structures, invoking `begin()` to reset variables.

```cpp
void CustomGPS::begin() {
    latitude = GPS_INVALID_ANGLE;
    longitude = GPS_INVALID_ANGLE;
    altitudeVal = GPS_INVALID_ALTITUDE;
    speedKnots = GPS_INVALID_SPEED;
    satCount = 0;
    fixQuality = 0;
    hasNewFix = false;
    
    _parity = 0;
    _is_checksum_term = false;
    _sentence_type = _GPS_SENTENCE_OTHER;
    _term_number = 0;
    _term_offset = 0;
    _gps_data_good = false;
    _term[0] = '\0';

    _new_latitude = GPS_INVALID_ANGLE;
    _new_longitude = GPS_INVALID_ANGLE;
    _new_altitude = GPS_INVALID_ALTITUDE;
    _new_speed = GPS_INVALID_SPEED;
    _new_satCount = 0;
    _new_fixQuality = 0;
}
```
* **Explanation**: Resets internal registers and public properties to default, invalid states.

### Stream Parser State Machine
```cpp
bool CustomGPS::encode(char c) {
    bool valid_sentence = false;
    
    switch (c) {
        case ',':
            _parity ^= c;
            // Fallthrough
        case '\r':
        case '\n':
        case '*':
            if (_term_offset < sizeof(_term)) {
                _term[_term_offset] = '\0';
                valid_sentence = term_complete();
            }
            _term_number++;
            _term_offset = 0;
            _is_checksum_term = (c == '*');
            return valid_sentence;
```
* **Explanation**: Detects NMEA term terminators:
  * `,`: End of term. Accumulates checksum XOR, processes the term, and increments the offset index.
  * `*`: Signals start of checksum bytes. Sets `_is_checksum_term = true`.
  * `\r` / `\n`: Concludes the line. Null-terminates the buffer and calls `term_complete()` to check calculations.

```cpp
        case '$':
            _term_number = 0;
            _term_offset = 0;
            _parity = 0;
            _sentence_type = _GPS_SENTENCE_OTHER;
            _is_checksum_term = false;
            _gps_data_good = false;
            return valid_sentence;
    }
```
* **Explanation**: On finding `$`, reset the index, wipe checksum accumulation, and align to the start of the next packet.

```cpp
    // Ordinary characters
    if (_term_offset < sizeof(_term) - 1) {
        _term[_term_offset++] = c;
    }
    if (!_is_checksum_term) {
        _parity ^= c;
    }
    
    return valid_sentence;
}
```
* **Explanation**: Append current character to the term buffer. If the checksum delimiter has not been hit, XOR the character with `_parity`.

### Utilities and Mathematical Converters
```cpp
int CustomGPS::from_hex(char a) {
    if (a >= 'A' && a <= 'F')
        return a - 'A' + 10;
    else if (a >= 'a' && a <= 'f')
        return a - 'a' + 10;
    else
        return a - '0';
}
```
* **Explanation**: Converts an ASCII character representing a hex digit to its corresponding numeric value.

```cpp
int32_t CustomGPS::parse_decimal() {
    char *p = _term;
    bool isneg = *p == '-';
    if (isneg) ++p;
    int32_t ret = 100 * gpsatol(p);
    while (gpsisdigit(*p)) ++p;
    if (*p == '.') {
        if (gpsisdigit(p[1])) {
            ret += 10 * (p[1] - '0');
            if (gpsisdigit(p[2]))
                ret += p[2] - '0';
        }
    }
    return isneg ? -ret : ret;
}
```
* **Explanation**: Extracts general floats (like altitude) into integers scaled by 100:
  * Multiplies the integer part of the string by 100.
  * Adds the first decimal place multiplied by 10 and the second decimal place directly.

```cpp
int32_t CustomGPS::parse_degrees() {
    char *p;
    int32_t left_of_decimal = gpsatol(_term);
    int32_t hundred1000ths_of_minute = (left_of_decimal % 100) * 100000;
    for (p = _term; gpsisdigit(*p); ++p);
    if (*p == '.') {
        int32_t mult = 10000;
        while (gpsisdigit(*++p)) {
            hundred1000ths_of_minute += mult * (*p - '0');
            mult /= 10;
        }
    }
    return (left_of_decimal / 100) * 1000000 + (hundred1000ths_of_minute + 3) / 6;
}
```
* **Explanation**: Converts NMEA coordinate representation `DDMM.MMMM` (Degrees & Minutes) to decimal degrees scaled by $10^6$:
  * Extracts the raw integer portion `DDMM`.
  * Computes the minutes fraction scaled by 100,000.
  * Divides the minutes fraction by 6 (since converting minutes to degrees requires dividing by 60, i.e., `(min_fraction / 60) * 1,000,000 = min_fraction * 100,000 / 6`).
  * Adds `3` before dividing by `6` to perform rounding instead of truncation.

### Term Parsing & State Machine Logic
```cpp
bool CustomGPS::term_complete() {
    if (_is_checksum_term) {
        uint8_t checksum = 16 * from_hex(_term[0]) + from_hex(_term[1]);
        if (checksum == _parity) {
            if (_gps_data_good) {
                // Commit double buffered fields
                latitude = _new_latitude;
                longitude = _new_longitude;
                satCount = _new_satCount;
                fixQuality = _new_fixQuality;
                altitudeVal = _new_altitude;
                speedKnots = _new_speed;
                hasNewFix = true;
                return true;
            }
        }
#ifndef ARDUINO
        else {
            std::cout << "[GPS Checksum Debug] Calculated: 0x" << std::hex << (int)_parity 
                      << ", Received: 0x" << (int)checksum << std::dec << " for checksum term" << std::endl;
        }
#endif
        return false;
    }
```
* **Explanation**: At the end of the sentence (the checksum field), parses the checksum value. If the checksum matches `_parity` and the fix is valid, commits the temporary buffered values to the public variables.

```cpp
    // First term determines the sentence type
    if (_term_number == NMEA_REG_SENTENCE_TYPE) {
        if (gpsstrcmp(_term, "GPGGA") == 0 || gpsstrcmp(_term, "GNGGA") == 0) {
            _sentence_type = _GPS_SENTENCE_GPGGA;
        } else if (gpsstrcmp(_term, "GPRMC") == 0 || gpsstrcmp(_term, "GNRMC") == 0) {
            _sentence_type = _GPS_SENTENCE_GPRMC;
        } else {
            _sentence_type = _GPS_SENTENCE_OTHER;
        }
        return false;
    }
```
* **Explanation**: Parses the NMEA sentence identifier (term 0) to determine which parsing routing to apply.

```cpp
    if (_sentence_type != _GPS_SENTENCE_OTHER && _term[0]) {
        // Combined sentence type and term number
        uint16_t combined = ((uint16_t)_sentence_type << 8) | _term_number;
        
        switch (combined) {
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_LATITUDE):
            case (((uint16_t)_GPS_SENTENCE_GPRMC << 8) | NMEA_REG_RMC_LATITUDE):
                _new_latitude = parse_degrees();
                break;
```
* **Explanation**: Uses a bit-packed 16-bit key (`_sentence_type` in the MSB, `_term_number` in the LSB) to route NMEA values inside a single, fast `switch` block. This reduces code size and removes nested if-statements.

```cpp
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_NS_INDICATOR):
            case (((uint16_t)_GPS_SENTENCE_GPRMC << 8) | NMEA_REG_RMC_NS_INDICATOR):
                if (_term[0] == 'S') {
                    _new_latitude = -_new_latitude;
                }
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_LONGITUDE):
            case (((uint16_t)_GPS_SENTENCE_GPRMC << 8) | NMEA_REG_RMC_LONGITUDE):
                _new_longitude = parse_degrees();
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_EW_INDICATOR):
            case (((uint16_t)_GPS_SENTENCE_GPRMC << 8) | NMEA_REG_RMC_EW_INDICATOR):
                if (_term[0] == 'W') {
                    _new_longitude = -_new_longitude;
                }
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_FIX_QUALITY):
                _new_fixQuality = (uint8_t)gpsatol(_term);
                _gps_data_good = _new_fixQuality > 0;
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_SATELLITES):
                _new_satCount = (int16_t)gpsatol(_term);
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPGGA << 8) | NMEA_REG_GGA_ALTITUDE):
                _new_altitude = parse_decimal();
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPRMC << 8) | NMEA_REG_RMC_STATUS):
                _gps_data_good = _term[0] == 'A';
                break;
                
            case (((uint16_t)_GPS_SENTENCE_GPRMC << 8) | NMEA_REG_RMC_SPEED_KNOTS):
                _new_speed = parse_decimal();
                break;
        }
    }
    return false;
}
```
* **Explanation**: Computes variables based on the NMEA fields. Negative signs are applied for Southern or Western coordinates.

```cpp
int32_t CustomGPS::gpsatol(const char *str) {
    int32_t ret = 0;
    while (gpsisdigit(*str))
        ret = 10 * ret + *str++ - '0';
    return ret;
}

int CustomGPS::gpsstrcmp(const char *str1, const char *str2) {
    while (*str1 && *str1 == *str2)
        ++str1, ++str2;
    return *str1;
}
```
* **Explanation**: Re-implements safe, minimal variants of standard string lookup and conversion utilities.

---

## 3. Arduino Sketch: [gps_demo.ino](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/gps_demo.ino)

The sketch initializes hardware, feeds data to the parser class, and handles locks.

```cpp
#include <Arduino.h>
#include "gps.h"

// Define the ESP32 pins connected to the GPS
#define RXD2 16      // Connected to NEO-7M TxD
#define TXD2 17      // Connected to NEO-7M RxD
#define GPS_BAUD 9600 // Default baud rate for NEO-7M

// HardwareSerial 2 on ESP32
HardwareSerial gpsSerial(2);

// Custom GPS parser instance
CustomGPS gps;
```
* **Explanation**: Declares GPIO pins and UART mappings. Creates a `CustomGPS` instance.

```cpp
void setup() {
  // Initialize primary USB serial communication
  Serial.begin(115200);
  while (!Serial);
  
  // Initialize GPS parser state
  gps.begin();
  
  // Initialize UART communication with the NEO-7M module
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, RXD2, TXD2);
  
  Serial.println("=========================================");
  Serial.println("NEO-7M GPS Telemetry Reader - Started    ");
  Serial.println("Pins: RXD2 (GPIO 16) <-> TXD, TXD2 (GPIO 17) <-> RXD");
  Serial.println("=========================================");
}
```
* **Explanation**: Initializes the hardware UART ports.

```cpp
void loop() {
  // Read data while it is available on the serial port and feed to parser
  while (gpsSerial.available() > 0) {
    char incomingChar = gpsSerial.read();
    if (gps.encode(incomingChar)) {
      // If a sentence was successfully parsed and has a new fix, display it
      if (gps.hasNewFix) {
        gps.displayTelemetry();
        gps.hasNewFix = false;
      }
    }
  }
```
* **Explanation**: Fetches incoming characters from UART and feeds them to the state machine parser.

```cpp
  // Display a periodic search message if fix quality is 0
  if (gps.fixQuality == 0) {
    static unsigned long lastWaitMessage = 0;
    if (millis() - lastWaitMessage > 10000) {
      Serial.println("[GPS] Searching for satellites... (Requires open sky view)");
      lastWaitMessage = millis();
    }
  }
}
```
* **Explanation**: Outputs satellite search alerts if the fix status is not established.

---

## 4. Architecture Review & Known Flaws

The following is a comprehensive audit of the current implementation, highlighting areas of risk, potential bugs, and architectural deviations. These flaws provide a roadmap for future remediation.

| Flaw ID | Category | Description | Severity | Priority |
|---|---|---|---|---|
| F01 | 🐛 Bug | `gpsstrcmp()` prefix-match false positive. If corrupted NMEA delivers a truncated sentence ID, the parser misclassifies it. | 🔴 Critical | P0 |
| F02 | 🐛 Bug | `from_hex()` lacks input validation. Non-hex characters cause out-of-bounds calculations, poisoning checksums. | 🔴 Critical | P0 |
| F03 | 🐛 Bug | Checksum term buffer access is unchecked. `term_complete()` reads `_term[0]` and `_term[1]` unconditionally, risking stale/uninitialized memory reads on corrupted streams. | 🔴 Critical | P0 |
| F04 | 🐛 Bug | `_term_number` overflow. It's a `uint8_t` (max 255) and increments on every delimiter. | 🔴 Critical | P0 |
| F05 | 🏗️ Architecture | Public mutable state. Telemetry variables (e.g., `latitude`, `longitude`) can be modified externally. | 🟠 High | P1 |
| F06 | 🏗️ Architecture | No `volatile` / thread safety for dual-core ESP32 operation. Risk of data tearing on concurrent reads. | 🟠 High | P1 |
| F07 | 🐛 Bug | Sentinel inconsistency in `begin()`. Default values do not always match what is expected for invalid data. | 🟠 High | P1 |
| F08 | 🧹 Cleanup | Dead UBX defines. UBX configuration registers are defined but never actually used to send configuration packets. | 🟡 Medium | P2 |
| F09 | 🐛 Bug | Implicit fallthrough without compiler annotation in the parser switch statement. | 🟡 Medium | P2 |
| F10 | 🐛 Bug | `parse_decimal()` silently truncates beyond 2 decimal places, losing precision on fields like HDOP. | 🟠 High | P1 |
| F11 | 🐛 Bug | `displayTelemetry()` is declared in the header but never defined in `gps.cpp`. | 🔴 Critical | P0 |
| F12 | 🐛 Bug | `while (!Serial);` blocks forever if the serial interface is not connected. | 🟠 High | P1 |
| F13 | 🏗️ Architecture | No stale data or age tracking. `hasNewFix` indicates a new parse, but doesn't track how old the data is if no new data arrives. | 🟠 High | P1 |
| F14 | 🏗️ Architecture | No error counters or diagnostics to track dropped sentences, checksum failures, or buffer overruns. | 🟡 Medium | P2 |
| F15 | 🐛 Bug | `gpsatol()` cannot handle negative numbers. Coordinates use custom logic, but other fields might break. | 🟠 High | P1 |
| F16 | 🐛 Bug | HDOP field is defined and mapped but never actually parsed or stored in the telemetry state. | 🟠 High | P1 |
| F17 | 🧹 Cleanup | Redundant `begin()` call in constructor. | 🟢 Low | P3 |
| F18 | 🏗️ Architecture | `#define` macros used for constants instead of type-safe `constexpr` or `enum`. | 🟢 Low | P3 |
| F19 | 🏗️ Architecture | Bit-packing dispatch (`(sentence_type << 8) | term_number`) is fragile and assumes specific bit-widths. | 🟡 Medium | P2 |
| F20 | 📝 Docs | Documentation claims it "handles locks" but the code does no thread or hardware locking. | 🟡 Medium | P2 |
| F21 | 📝 Docs | Misuse of "register" terminology. The constants map to fields in an NMEA string, not actual hardware registers. | 🟢 Low | P3 |
| F22 | 🏗️ Architecture | Lack of `const` correctness on getter methods and buffer access. | 🟡 Medium | P2 |

---
**Note:** The code blocks provided in Sections 1-3 maintain the minimal register definitions and exact explicit integer constraints required for the implementation, while the list above tracks the necessary corrections to be applied in the next iteration.
