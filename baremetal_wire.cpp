#include "baremetal_wire.h"

#ifdef SIMULATION
static I2C_HandleTypeDef default_sim_i2c = {0};
TwoWire Wire(&default_sim_i2c);
#else
TwoWire Wire;
#endif
