#ifndef BMP_H
#define BMP_H

#include "baremetal_wire.h"
#include "baremetal_spi.h"

#define BMP280_REG_CALIB_00 0x88
#define BMP280_REG_CHIPID   0xD0
#define BMP280_REG_SOFTRESET 0xE0
#define BMP280_REG_STATUS   0xF3
#define BMP280_REG_CONTROL  0xF4
#define BMP280_REG_CONFIG   0xF5
#define BMP280_REG_PRESS_MSB 0xF7
#define BMP280_REG_TEMP_MSB  0xFA

enum BmpError {
    BMP_ERROR_NONE = 0,
    BMP_ERROR_I2C_NACK = 1,
    BMP_ERROR_WRONG_DEVICE = 2,
    BMP_ERROR_READ_TIMEOUT = 3,
    BMP_ERROR_SPI_ERR = 4
};

enum BmpInterface {
    BMP_IF_I2C,
    BMP_IF_SPI
};

struct Bmp280Calib {
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;
  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
};

class CustomBMP {
  public:
    float temperature;
    float pressure;
    BmpError lastError;

    CustomBMP();

    bool beginI2C(uint8_t i2c_addr = 0x76, TwoWire *wire = &Wire);
    bool beginSPI(GPIO_TypeDef* cs_port, uint16_t cs_pin, SPIClass *spi = &SPI);
    bool readData();

  private:
    BmpInterface iface;
    uint8_t address;
    GPIO_TypeDef* csPort;
    uint16_t csPin;
    TwoWire *wireObj;
    SPIClass *spiObj;

    Bmp280Calib calib;
    int32_t t_fine;
    
    bool begin_common();
    bool writeRegister(uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t reg);
    uint16_t read16_LE(uint8_t reg);
};

#endif
