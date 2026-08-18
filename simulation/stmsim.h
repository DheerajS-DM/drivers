#ifndef STMSIM_H
#define STMSIM_H

#include <stdint.h>
#include <stddef.h>
#include <map>
#include <vector>
#include <iostream>
#include <cmath>
#include <thread>
#include <chrono>

typedef enum {
    HAL_OK       = 0x00U,
    HAL_ERROR    = 0x01U,
    HAL_BUSY     = 0x02U,
    HAL_TIMEOUT  = 0x03U
} HAL_StatusTypeDef;

typedef struct {
    uint8_t id;
} I2C_HandleTypeDef;

#define SPI_POLARITY_LOW 0
#define SPI_POLARITY_HIGH 1
#define SPI_PHASE_1EDGE 0
#define SPI_PHASE_2EDGE 1
#define SPI_FIRSTBIT_MSB 0
#define SPI_FIRSTBIT_LSB 1

#define SPI_BAUDRATEPRESCALER_2   0
#define SPI_BAUDRATEPRESCALER_4   1
#define SPI_BAUDRATEPRESCALER_8   2
#define SPI_BAUDRATEPRESCALER_16  3
#define SPI_BAUDRATEPRESCALER_32  4
#define SPI_BAUDRATEPRESCALER_64  5
#define SPI_BAUDRATEPRESCALER_128 6
#define SPI_BAUDRATEPRESCALER_256 7

typedef struct {
    uint32_t BaudRatePrescaler;
    uint32_t CLKPolarity;
    uint32_t CLKPhase;
    uint32_t FirstBit;
} SPI_InitTypeDef;

typedef struct {
    uint8_t id;
    SPI_InitTypeDef Init;
} SPI_HandleTypeDef;

typedef struct {
    uint8_t port;
} GPIO_TypeDef;

#define GPIOA ((GPIO_TypeDef*)0x01)
#define GPIOB ((GPIO_TypeDef*)0x02)
#define GPIOC ((GPIO_TypeDef*)0x03)
#define GPIOD ((GPIO_TypeDef*)0x04)
#define GPIOE ((GPIO_TypeDef*)0x05)
#define GPIOF ((GPIO_TypeDef*)0x06)
#define GPIOG ((GPIO_TypeDef*)0x07)
#define GPIOH ((GPIO_TypeDef*)0x08)

#define GPIO_PIN_0 0x0001
#define GPIO_PIN_1 0x0002
#define GPIO_PIN_2 0x0004
#define GPIO_PIN_3 0x0008
#define GPIO_PIN_4 0x0010
#define GPIO_PIN_5 0x0020
#define GPIO_PIN_6 0x0040
#define GPIO_PIN_7 0x0080

typedef struct {
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
} GPIO_InitTypeDef;

#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_NOPULL 0
#define GPIO_SPEED_FREQ_HIGH 2

typedef enum {
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET
} GPIO_PinState;

#define I2C_MEMADD_SIZE_8BIT 1

// Mock UART definitions
typedef struct {
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t CR1;
} USART_TypeDef;

#define USART_SR_RXNE (1U << 5)
#define USART_CR1_RXNEIE (1U << 5)

// Mock error flags
#define USART_SR_ORE (1U << 3)
#define USART_SR_NE  (1U << 2)
#define USART_SR_FE  (1U << 1)
#define USART_SR_PE  (1U << 0)

typedef enum {
    HAL_UART_STATE_RESET             = 0x00U,
    HAL_UART_STATE_READY             = 0x20U,
    HAL_UART_STATE_BUSY              = 0x24U,
    HAL_UART_STATE_BUSY_TX           = 0x21U,
    HAL_UART_STATE_BUSY_RX           = 0x22U,
    HAL_UART_STATE_BUSY_TX_RX        = 0x23U,
    HAL_UART_STATE_TIMEOUT           = 0xA0U,
    HAL_UART_STATE_ERROR             = 0xE0U
} HAL_UART_StateTypeDef;

typedef struct {
    USART_TypeDef *Instance;
    HAL_UART_StateTypeDef RxState;
    uint8_t Lock;
} UART_HandleTypeDef;

#define HAL_LOCK(h) (h)->Lock = 1
#define HAL_UNLOCK(h) (h)->Lock = 0
#define __HAL_LOCK(h) HAL_LOCK(h)
#define __HAL_UNLOCK(h) HAL_UNLOCK(h)

inline HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size) {
    if (!huart || !pData || Size == 0) return HAL_ERROR;
    if (huart->RxState == HAL_UART_STATE_BUSY_RX) return HAL_BUSY;
    huart->RxState = HAL_UART_STATE_BUSY_RX;
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    return HAL_OK;
}

struct GpioPinKey {
    GPIO_TypeDef* port;
    uint16_t pin;
    
    bool operator<(const GpioPinKey& o) const {
        if (port != o.port) return port < o.port;
        return pin < o.pin;
    }
};

class HAL_SimulationEnvironment;
extern HAL_SimulationEnvironment halSimEnv;

struct I2CMapProxy {
    uint8_t& operator[](uint32_t reg);
    void clear();
    std::map<uint32_t, uint8_t>::iterator begin();
    std::map<uint32_t, uint8_t>::iterator end();
};

struct SPIMapProxy {
    uint8_t& operator[](uint32_t reg);
    void clear();
    std::map<uint32_t, uint8_t>::iterator begin();
    std::map<uint32_t, uint8_t>::iterator end();
};

class HAL_SimulationEnvironment {
public:
    std::map<uint16_t, std::map<uint32_t, uint8_t>> i2c_memories;
    std::map<GpioPinKey, std::map<uint32_t, uint8_t>> spi_memories;
    std::map<GpioPinKey, GPIO_PinState> gpio_pins;
    std::map<GpioPinKey, bool> spi_dummy_delay;
    
    uint32_t last_spi_reg = 0;
    bool spi_reg_set = false;
    uint32_t spi_byte_count = 0;
    std::map<uint16_t, uint32_t> last_i2c_reg;

    I2CMapProxy i2c_memory;
    SPIMapProxy spi_memory;

    void clear() {
        i2c_memories.clear();
        spi_memories.clear();
        gpio_pins.clear();
        spi_dummy_delay.clear();
        last_spi_reg = 0;
        spi_reg_set = false;
        spi_byte_count = 0;
        last_i2c_reg.clear();
    }
};

inline uint8_t& I2CMapProxy::operator[](uint32_t reg) {
    return halSimEnv.i2c_memories[0][reg];
}
inline void I2CMapProxy::clear() {
    halSimEnv.i2c_memories[0].clear();
}
inline std::map<uint32_t, uint8_t>::iterator I2CMapProxy::begin() {
    return halSimEnv.i2c_memories[0].begin();
}
inline std::map<uint32_t, uint8_t>::iterator I2CMapProxy::end() {
    return halSimEnv.i2c_memories[0].end();
}

inline uint8_t& SPIMapProxy::operator[](uint32_t reg) {
    return halSimEnv.spi_memories[{nullptr, 0}][reg];
}
inline void SPIMapProxy::clear() {
    halSimEnv.spi_memories[{nullptr, 0}].clear();
}
inline std::map<uint32_t, uint8_t>::iterator SPIMapProxy::begin() {
    return halSimEnv.spi_memories[{nullptr, 0}].begin();
}
inline std::map<uint32_t, uint8_t>::iterator SPIMapProxy::end() {
    return halSimEnv.spi_memories[{nullptr, 0}].end();
}

inline void HAL_Delay(uint32_t Delay) {
    std::this_thread::sleep_for(std::chrono::milliseconds(Delay));
}

inline void HAL_GPIO_WritePin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState) {
    halSimEnv.gpio_pins[{GPIOx, GPIO_Pin}] = PinState;
    if (PinState == GPIO_PIN_SET) {
        halSimEnv.spi_reg_set = false;
        halSimEnv.last_spi_reg = 0;
        halSimEnv.spi_byte_count = 0;
    }
}

inline GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin) {
    auto it = halSimEnv.gpio_pins.find({GPIOx, GPIO_Pin});
    if (it != halSimEnv.gpio_pins.end()) {
        return it->second;
    }
    return GPIO_PIN_RESET;
}

inline void HAL_GPIO_Init(GPIO_TypeDef* GPIOx, GPIO_InitTypeDef* GPIO_Init) {}

#define __HAL_RCC_GPIOA_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOB_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOC_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOD_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOE_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOF_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOG_CLK_ENABLE() (void)0
#define __HAL_RCC_GPIOH_CLK_ENABLE() (void)0

inline void HAL_SPI_Init(SPI_HandleTypeDef *hspi) {}

inline uint32_t HAL_RCC_GetPCLK1Freq(void) {
    return 42000000; // 42 MHz
}
inline uint32_t HAL_RCC_GetPCLK2Freq(void) {
    return 84000000; // 84 MHz
}

inline HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    if (!pData || Size == 0) return HAL_ERROR;
    uint16_t addr = DevAddress >> 1;
    uint32_t reg = pData[0];
    halSimEnv.last_i2c_reg[addr] = reg;
    for (uint16_t i = 1; i < Size; i++) {
        halSimEnv.i2c_memories[addr][reg++] = pData[i];
    }
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    if (!pData || Size == 0) return HAL_ERROR;
    uint16_t addr = DevAddress >> 1;
    uint32_t reg = halSimEnv.last_i2c_reg[addr];
    auto it = halSimEnv.i2c_memories.find(addr);
    if (it == halSimEnv.i2c_memories.end()) {
        return HAL_ERROR;
    }
    
    auto& mem = it->second;
    for (uint16_t i = 0; i < Size; i++) {
        if (mem.find(reg) != mem.end()) {
            pData[i] = mem[reg];
        } else {
            pData[i] = 0x00;
        }
        reg++;
    }
    halSimEnv.last_i2c_reg[addr] = reg;
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    if (!pData || Size == 0) return HAL_ERROR;
    uint16_t addr = DevAddress >> 1;
    uint32_t reg = MemAddress;
    for (uint16_t i = 0; i < Size; i++) {
        halSimEnv.i2c_memories[addr][reg++] = pData[i];
    }
    halSimEnv.last_i2c_reg[addr] = reg;
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t *pData, uint16_t Size, uint32_t Timeout) {
    if (!pData || Size == 0) return HAL_ERROR;
    uint16_t addr = DevAddress >> 1;
    uint32_t reg = MemAddress;
    auto it = halSimEnv.i2c_memories.find(addr);
    if (it == halSimEnv.i2c_memories.end()) {
        return HAL_ERROR;
    }
    
    auto& mem = it->second;
    for (uint16_t i = 0; i < Size; i++) {
        if (mem.find(reg) != mem.end()) {
            pData[i] = mem[reg];
        } else {
            pData[i] = 0x00;
        }
        reg++;
    }
    halSimEnv.last_i2c_reg[addr] = reg;
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout) {
    if (!pTxData || !pRxData || Size == 0) return HAL_ERROR;
    
    GpioPinKey activeCS = {nullptr, 0};
    for (auto const& [key, val] : halSimEnv.gpio_pins) {
        if (val == GPIO_PIN_RESET) {
            activeCS = key;
            break;
        }
    }
    
    auto& mem = halSimEnv.spi_memories[activeCS];
    auto& def_mem = halSimEnv.spi_memories[{nullptr, 0}];
    
    bool requiresDummy = halSimEnv.spi_dummy_delay[activeCS];
    
    for (uint16_t i = 0; i < Size; i++) {
        uint8_t tx = pTxData[i];
        if (!halSimEnv.spi_reg_set) {
            halSimEnv.last_spi_reg = tx & 0x7F;
            halSimEnv.spi_reg_set = true;
            halSimEnv.spi_byte_count = 0;
            pRxData[i] = 0x00;
        } else {
            halSimEnv.spi_byte_count++;
            if (requiresDummy && halSimEnv.spi_byte_count == 1) {
                pRxData[i] = 0x00; // dummy delay byte
            } else {
                uint32_t reg = halSimEnv.last_spi_reg;
                if (mem.find(reg) != mem.end()) {
                    pRxData[i] = mem[reg];
                } else if (def_mem.find(reg) != def_mem.end()) {
                    pRxData[i] = def_mem[reg];
                } else {
                    pRxData[i] = 0x00;
                }
                halSimEnv.last_spi_reg++;
            }
        }
    }
    return HAL_OK;
}

#endif // STMSIM_H
