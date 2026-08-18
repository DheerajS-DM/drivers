#ifndef MS5611_H
#define MS5611_H

#include "baremetal_wire.h"
#include "baremetal_spi.h"

#define MS5611_CMD_RESET      0x1E
#define MS5611_CMD_ADC_READ   0x00
#define MS5611_CMD_CONV_D1    0x48 // OSR 4096
#define MS5611_CMD_CONV_D2    0x58 // OSR 4096
#define MS5611_CMD_PROM_RD    0xA0

enum Ms5611Error {
    MS5611_ERROR_NONE = 0,
    MS5611_ERROR_I2C_NACK = 1,
    MS5611_ERROR_TIMEOUT = 2
};

enum Ms5611Interface {
    MS5611_IF_I2C,
    MS5611_IF_SPI
};

class CustomMS5611 {
public:
    float temperature;
    float pressure;
    Ms5611Error lastError;

    CustomMS5611();

    bool beginI2C(uint8_t i2c_addr = 0x77, TwoWire *wire = &Wire);
    bool beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi = &SPI);
    bool readData();

private:
    Ms5611Interface iface;
    uint8_t address;
    GPIO_TypeDef* csPort;
    uint16_t csPin;
    TwoWire *wireObj;
    SPIClass *spiObj;

    uint16_t C[8];

    bool begin_common();
    void writeCommand(uint8_t cmd);
    uint16_t readPROM(uint8_t reg);
    uint32_t readADC();
};

#endif
