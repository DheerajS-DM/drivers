#ifndef ISM330DHCX_H
#define ISM330DHCX_H

#include "baremetal_wire.h"
#include "baremetal_spi.h"

#define ISM330DHCX_WHO_AM_I 0x0F
#define ISM330DHCX_CTRL1_XL 0x10
#define ISM330DHCX_CTRL2_G  0x11
#define ISM330DHCX_CTRL3_C  0x12
#define ISM330DHCX_OUTX_L_G 0x22
#define ISM330DHCX_OUTX_L_A 0x28

enum Ism330dhcxError {
    ISM330DHCX_ERROR_NONE = 0,
    ISM330DHCX_ERROR_I2C_NACK = 1,
    ISM330DHCX_ERROR_WRONG_DEVICE = 2,
    ISM330DHCX_ERROR_TIMEOUT = 3
};

enum Ism330dhcxInterface {
    ISM330DHCX_IF_I2C,
    ISM330DHCX_IF_SPI
};

class CustomISM330DHCX {
public:
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
    Ism330dhcxError lastError;

    CustomISM330DHCX();

    bool beginI2C(uint8_t i2c_addr = 0x6A, TwoWire *wire = &Wire);
    bool beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi = &SPI);
    bool readData();

private:
    Ism330dhcxInterface iface;
    uint8_t address;
    GPIO_TypeDef* csPort;
    uint16_t csPin;
    TwoWire *wireObj;
    SPIClass *spiObj;

    float accScale;
    float gyroScale;

    bool begin_common();
    bool writeRegister(uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t reg);
};

#endif
