# SAM2 Flight Computer Drivers & Simulation Infrastructure

This repository contains the bare-metal STM32 HAL-compatible driver library and high-fidelity simulation test harness for the SAM2 flight computer. The architecture is designed to execute on STM32F4-series microcontrollers (operating at 168 MHz) under **STM32CubeIDE 1.19.0** while providing a decoupled C++ simulation test suite that runs natively on host machines.

---

## 1. System Architecture Overview

The codebase is structured into three distinct layers to ensure separation of concerns, hardware independence during testing, and strict real-time execution:

```mermaid
graph TD
    subgraph Application Layer
        SAM2_App[Flight Controller App / EKF]
    end

    subgraph Driver Layer
        BMI088[CustomBMI088 Driver]
        BMP[CustomBMP Driver]
        ISM330[CustomISM330DHCX Driver]
        LIS2MDL[CustomLIS2MDL Driver]
        MPU[CustomMPU Driver]
        MS5611[CustomMS5611 Driver]
        GPS[CustomGPS Driver]
    end

    subgraph Hardware Abstraction Layer
        Wire[TwoWire Wire Abstraction]
        SPI_Class[SPIClass SPI Abstraction]
        UART_Class[CustomUART Serial Abstraction]
        RCC_Config[SystemClock_Config Utility]
    end

    subgraph Hardware / Simulation Target
        STM32_HAL[STM32F4xx HAL Library]
        STMSim[Simulation Mock stmsim.h]
    end

    SAM2_App --> BMI088 & BMP & ISM330 & LIS2MDL & MPU & MS5611 & GPS
    BMI088 & BMP & ISM330 & LIS2MDL & MPU & MS5611 --> Wire & SPI_Class
    GPS --> UART_Class
    Wire & SPI_Class & UART_Class --> RCC_Config
    
    %% Target compilation switches
    RCC_Config -->|#ifndef SIMULATION| STM32_HAL
    RCC_Config -->|#ifdef SIMULATION| STMSim
```

### Module Directory Structure
* **Root Directory**: Contains the core driver files (`.h` and `.cpp` implementation files) and hardware abstraction wrappers.
* **[simulation/](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/simulation/)**: Contains the mock environment (`stmsim.h`), Arduino sketch compatibility layers (`Arduino.h`, `Wire.h`), and the comprehensive unit test suites.

---

## 2. Low-Level Abstraction Mechanics

### 2.1 RCC Clock & Voltage Scaling Utility
Located in [clock_config.h](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/clock_config.h) and [clock_config.cpp](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/clock_config.cpp):
* **Function**: `SystemClock_Config(void)`
* **Design Decision**: Operating the CPU at its maximum frequency (168 MHz) requires transitioning from the default 16 MHz HSI to a PLL driven by an external crystal oscillator (8 MHz HSE). 
* **HardFault Mitigation**: The utility explicitly enables power interface clocking, sets the regulator to `PWR_REGULATOR_VOLTAGE_SCALE1` (Scale 1 for high frequency), configures the Flash memory access wait states (`FLASH_LATENCY_5` required for 168 MHz SYSCLK), and sets the bus prescalers (AHB = 1, APB1 = 4 [42 MHz max], APB2 = 2 [84 MHz max]).

### 2.2 I2C Wrapper (Repeated-Starts & Multi-byte I/O)
Located in [baremetal_wire.h](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/baremetal_wire.h) and [baremetal_wire.cpp](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/baremetal_wire.cpp):
* **Architecture**: Implements the Arduino-like `beginTransmission()`, `write()`, `endTransmission(stopBit)`, and `requestFrom(addr, len)` interface.
* **Hardware Adaptation**: On real hardware, a call to `endTransmission(false)` does not execute an immediate bus transmission; instead, it sets `repeatedStart = true` and caches the target register in `pendingReg`. The actual transaction is deferred to the subsequent `requestFrom()` call, which executes an atomic `HAL_I2C_Mem_Read()` operation. This prevents bus release and race conditions in multi-master environments. 
* **Multi-byte Writes**: Calls to `endTransmission(true)` flush the buffer using `HAL_I2C_Mem_Write()` to write all buffered registers in a single transaction.

### 2.3 SPI Wrapper (Dynamic Baud Prescaling)
Located in [baremetal_spi.h](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/baremetal_spi.h) and [baremetal_spi.cpp](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/baremetal_spi.cpp):
* **Dynamic Prescaling**: Computes the required prescaler value at runtime during `beginTransaction()` to ensure SPI speeds do not exceed the sensor's maximum limit:
  $$\text{Ratio} = \frac{f_{\text{PCLK}}}{f_{\text{RequestedSPI}}}$$
  It automatically queries the correct bus clock: APB2 (via `HAL_RCC_GetPCLK2Freq()`) for SPI1/4/5/6, and APB1 (via `HAL_RCC_GetPCLK1Freq()`) for SPI2/3. It maps the result to the nearest power-of-two divider (`2` to `256`).
* **GPIO Port Clock Gating**: Exposes a unified `enableGPIOClock(GPIO_TypeDef* port)` utility that resolves STM32 peripheral clock gating for all ports from `GPIOA` through `GPIOH`.

### 2.4 Serial Wrapper (Overrun Recovery Ring Buffer)
Located in [baremetal_uart.h](file:///c:/Users/Dheeraj%20Sutram/Documents/Arduino/sam2/baremetal_uart.h):
* **Interrupt-Driven Ring Buffer**: Uses a 256-byte circular buffer with `volatile uint16_t` head/tail indices.
* **Overrun & Lockup Prevention**: Custom ISR `handleRxInterrupt()` reads the status register (`SR`) and data register (`DR`) sequentially to automatically clear Overrun (`ORE`), Framing (`FE`), Noise (`NE`), and Parity (`PE`) flags. If these flags are not cleared, the CPU enters an infinite interrupt loop, locking the main thread.
* **Lockout Recovery**: If the HAL state is locked and `HAL_UART_Receive_IT` returns `HAL_BUSY`, the wrapper resets `huart->RxState = HAL_UART_STATE_READY` and unlocks the control mutex (`__HAL_UNLOCK`) before retrying.
* **NVIC Configuration**: The `begin()` method dynamically deduces the NVIC interrupt vector (`USART1_IRQn` through `USART6_IRQn`) from the handle instance, configures preemption groups to moderate priority 5, and enables the interrupt.

---

## 3. Sensor Driver Implementations & Hardening

All sensor drivers inherit an object-oriented paradigm, encapsulating internal registers, bus scale factors, and communication interfaces.

### 3.1 BMI088 (Dual Accel & Gyro SPI/I2C)
- **Boot Glitch Prevention**: Latches CS pins HIGH (`HAL_GPIO_WritePin`) *prior* to switching the pin mode to output push-pull (`HAL_GPIO_Init`) to avoid transient active-low pulses.
- **Cache Line Alignment**: Applies `alignas(32)` to `txBuf` and `rxBuf` to ensure cache coherency when DMA is active.
- **Clock Utility Integration**: Uses the dynamic `enableGPIOClock()` helper.

### 3.2 BMP280 (High-Resolution Barometer)
- **Startup Delays**: Implements a mandatory 5 ms boot delay at the start of `begin_common()` to allow analog circuitry to stabilize.
- **Warm-Boot Soft Reset**: Triggers a soft reset by writing `0xB6` to the reset register `0xE0` followed by a 10 ms delay, ensuring the register maps are restored to default states on warm reboot.
- **Cache Alignment**: Aligns all SPI buffers to 32-byte boundaries.

### 3.3 MPU6050 (Legacy IMU)
- **Startup Settling Delay**: Pauses for 30 ms on boot. Wake-up is performed by writing `0x01` (to use the PLL clock) to `PWR_MGMT_1`, followed by a 100 ms delay for the PLL loop filter to stabilize.
- **Soft Reset**: Writes `0x80` to `PWR_MGMT_1` followed by a 100 ms delay before writing configurations.
- **Cache Alignment**: Aligns transaction buffers to 32-byte boundaries.

### 3.4 LIS2MDL (3-Axis Magnetometer)
- **Settling Delay & Reset**: Delays 20 ms for startup, triggers a soft reset by setting bit 5 (`SOFT_RST`) in `CFG_REG_A` (0x60), and waits 5 ms before chip ID verification.
- **Cache Alignment**: Aligns SPI transaction buffers.

### 3.5 ISM330DHCX (6-Axis Automotive IMU)
- **Settling Delay & Reset**: Delays 35 ms for startup, triggers a soft reset by setting bit 0 (`SW_RESET`) in `CTRL3_C` (0x12), and waits 10 ms before chip ID verification.
- **Cache Alignment**: Aligns SPI transaction buffers.

### 3.6 MS5611 (High-Precision Barometer)
- **Settling Delay**: Delays 15 ms at start.
- **Math Overflow Prevention**: Calculates the internal temperature and pressure offsets (`OFF`, `SENS`, `OFF2`, `SENS2`) in explicit `int64_t` precision. Casts `D1` to `int64_t` during the scaling step `(D1 * SENS) >> 21` to avoid 32-bit integer overflow.
- **Sequenced Reads**: Replaced unsequenced read statements like `((uint16_t)read() << 8) | read()` with temporary variables to guarantee compiler-independent byte order.

### 3.7 GPS (NMEA Parser)
- **Double Precision Coordinates**: Uses `double` precision floating-point values for latitude and longitude variables (preserving the sub-meter precision lost under standard 32-bit floats).
- **Checksum Verification**: Performs NMEA XOR checksum verification on all sentences before parsing.
- **Fix Quality Validation**: Only updates telemetry when fixQuality is greater than 0, rejecting bad or unacquired GPS feeds.

---

## 4. High-Fidelity Simulation Mechanics

The simulation architecture allows testing the driver code on host computers (GCC compiler) by compiling the unit tests with the `-DSIMULATION` preprocessor flag.

### 4.1 Mock Architecture (`stmsim.h`)
- **Strict I2C Address Validation**: Removed the default address 0 fallback. If a driver queries an address not registered in `halSimEnv.i2c_memories`, the simulation returns `HAL_ERROR` to verify addressing correctness.
- **Configurable SPI Dummy Delay CS Map**: SPI dummy byte insertion (required for the BMI088 accelerometer) is tracked via a map `halSimEnv.spi_dummy_delay[csKey]`, removing hardcoded CS pins.
- **Simulated Hardware Timing**: Mocked `HAL_Delay()` using standard `std::this_thread::sleep_for(std::chrono::milliseconds(Delay))` to test startup delays in simulation.
- **UART Simulation Data Injection**: Custom UART unit tests use `simFeedByte(uint8_t)` and `simTriggerError(uint32_t)` to feed characters and simulate error flags (e.g., `USART_SR_ORE`), triggering the interrupt-driven ring buffer logic.

### 4.2 Legacy Compatibility Proxy
For backwards compatibility with legacy tests that write to `Wire.memMap` directly, the proxy redirects writes to the default index `0` of the simulated environment:
```cpp
struct I2CMapProxy {
    uint8_t& operator[](uint32_t reg) {
        return halSimEnv.i2c_memories[0][reg];
    }
};
```

---

## 5. Architectural Decisions & Tradeoffs

### 5.1 Polling vs. DMA
* **Polling (Current Implementation)**: Uses synchronous polling for SPI/I2C transfers (`HAL_SPI_TransmitReceive`, `HAL_I2C_Mem_Read`).
  - *Tradeoff*: Block-based execution consumes CPU cycles during transfers. However, it simplifies the driver state machines and eliminates the interrupt latency and setup overhead of DMA for small, periodic telemetry reads.
* **DMA (Future Upgrade)**: Recommended for high-rate data logging. It will require placing buffers in non-cacheable SRAM blocks or calling cache flush operations (`SCB_CleanDCache`, `SCB_InvalidateDCache`).

### 5.2 Lightweight Error Clear vs. HAL UART IRQHandler
* **Direct Register Processing**: Bypasses the complex `HAL_UART_IRQHandler()` state machine in favor of directly reading and clearing the `SR` and `DR` status registers.
  - *Tradeoff*: Reduces execution overhead in the ISR, saving valuable clock cycles in high-frequency applications. However, it bypasses the HAL callback system, requiring the application to manage UART routing manually.

---

## 6. Missing Gaps & Future Roadmap

Despite resolving the active priority matrix, several low-level implementation details must be addressed before deployment:

### 6.1 EKF Execution Latency Verification
* **The Gap**: The EKF updates are timed using the default system timer loop. Because there is no real-time profiling or clock cycle counter configured (using DWT-CYCCNT), execution time variation (jitter) of the EKF covariance propagation is unmeasured.
* **Remedy**: Initialize the Debug Watchpoint and Trace (DWT) peripheral and read the `DWT->CYCCNT` register before and after EKF execution to verify update intervals remain within the 10 ms real-time deadline.

### 6.2 DMA Cache Invalidation / Flush Routines
* **The Gap**: The current buffers are cache-aligned using `alignas(32)`. However, if the project is built on Cortex-M7 cores (e.g., STM32F7 or STM32H7) with DMA enabled, hardware data caches will cause coherency errors.
* **Remedy**: Implement compiler macros to clean the cache before transmitting (`SCB_CleanDCache_by_Addr`) and invalidate the cache before reading received data (`SCB_InvalidateDCache_by_Addr`).

### 6.3 Real-Time Clock (RTC) Synchronization
* **The Gap**: Telemetry logs are timestamped using relative MCU uptime (`HAL_GetTick()`). Under power resets, timestamps reset, corrupting telemetry file alignment.
* **Remedy**: Initialize the STM32 hardware RTC peripheral using LSE (32.768 kHz external crystal) and synchronize it with GPS UTC time upon valid GGA/RMC fix acquisition.

### 6.4 MCU Power-Saving States Configuration
* **The Gap**: During inactive flight phases (e.g. on-rail standby), the MCU runs at full 168 MHz (consuming ~100 mA).
* **Remedy**: Configure PWR Sleep/Stop modes, scale down SYSCLK dynamically when standby is active, and configure wake-up triggers on the UART ring buffer interrupt pin.

### 6.5 UART TX DMA Ring Buffering
* **The Gap**: Telemetry output via `CustomUART::write` uses synchronous polling `HAL_UART_Transmit`, which blocks the main EKF execution thread during high-density logging.
* **Remedy**: Refactor UART transmission to use a DMA circular buffer, enabling non-blocking, interrupt-complete telemetry transmission.
