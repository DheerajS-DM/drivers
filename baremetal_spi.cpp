#include "baremetal_spi.h"

#ifdef SIMULATION
static SPI_HandleTypeDef default_sim_spi = {0};
SPIClass SPI(&default_sim_spi);
#else
SPIClass SPI;
#endif
