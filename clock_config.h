#ifndef CLOCK_CONFIG_H
#define CLOCK_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief Configures the system clock to 168 MHz using an 8 MHz HSE crystal.
  *        Sets flash wait states (latency = 5) and PWR voltage scaling Scale1.
  */
void SystemClock_Config(void);

#ifdef __cplusplus
}
#endif

#endif // CLOCK_CONFIG_H
