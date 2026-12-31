// Pendant hardware support: 15 keys and a jog dial read by a Raspberry Pi Pico
// on the display's I2C socket. Built only with -DPENDANT (see platformio.ini).
#pragma once

#include <stdint.h>
#include "pendant/pendant_protocol.h"

namespace Pendant {
void loop();  // call from the main loop, after FluidNCClient::loop()

// Reads one raw report. pendant_i2c.cpp on the device, pendant_sim.cpp in the simulator.
bool readReport(uint8_t out[PENDANT_REPORT_SIZE]);
}
