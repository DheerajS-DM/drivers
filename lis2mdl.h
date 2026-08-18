#ifndef LIS2MDL_H
#define LIS2MDL_H

#include "baremetal_wire.h"
#include "baremetal_spi.h"

#define LIS2MDL_REG_WHO_AM_I 0x4F
#define LIS2MDL_REG_CFG_A    0x60
#define LIS2MDL_REG_CFG_B    0x61
#define LIS2MDL_REG_CFG_C    0x62
#define LIS2MDL_REG_OUTX_L   0x68

enum Lis2mdlError {
    LIS2MDL_ERROR_NONE = 0,
    LIS2MDL_ERROR_I2C_NACK = 1,
    LIS2MDL_ERROR_WRONG_DEVICE = 2,
    LIS2MDL_ERROR_TIMEOUT = 3
};

enum Lis2mdlInterface {
    LIS2MDL_IF_I2C,
    LIS2MDL_IF_SPI
};

class CustomLIS2MDL {
public:
    float magX, magY, magZ;
    Lis2mdlError lastError;

    CustomLIS2MDL();

    bool beginI2C(uint8_t i2c_addr = 0x1E, TwoWire *wire = &Wire);
    bool beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi = &SPI);
    bool readData();

private:
    Lis2mdlInterface iface;
    uint8_t address;
    GPIO_TypeDef* csPort;
    uint16_t csPin;
    TwoWire *wireObj;
    SPIClass *spiObj;

    bool begin_common();
    bool writeRegister(uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t reg);
};

#endif
