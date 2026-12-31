#if defined(PENDANT) && !defined(FLUIDTOUCH_SIM)
#include "pendant/pendant.h"
#include "core/display_driver.h"  // LovyanGFX

// Goes through LovyanGFX's I2C code because that already runs this bus for the
// touch panel. Called from the main loop, the same task that reads the touch.
bool Pendant::readReport(uint8_t out[PENDANT_REPORT_SIZE]) {
    static constexpr int TOUCH_I2C_PORT = 0;  // cfg.i2c_port in display_driver.cpp
    return lgfx::i2c::transactionRead(TOUCH_I2C_PORT, PENDANT_I2C_ADDRESS, out, PENDANT_REPORT_SIZE, 100000).has_value();
}
#endif
