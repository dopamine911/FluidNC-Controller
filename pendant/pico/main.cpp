// FluidTouch pendant: key and dial reader for a Raspberry Pi Pico.
//
// Reads 15 keys and a 100-pulse jog dial and answers the display over I2C with
// the 8-byte report in include/pendant/pendant_protocol.h.

#include <initializer_list>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/watchdog.h"
#include "pendant/pendant_protocol.h"
#include "pendant_scan.h"
#include "pico/i2c_slave.h"
#include "pico/stdlib.h"

// ---- Wiring -----------------------------------------------------------------
static const uint PIN_SDA = 0;  // to display SDA (IO15)
static const uint PIN_SCL = 1;  // to display SCL (IO16)

// Each key connects its pin to GND when pressed. Same order as PendantKey.
static const uint KEY_PINS[PENDANT_KEY_COUNT] = {
    2,  3,  4,  5,  6,   // HOME  UP    AXIS   Z+  SPEED+
    7,  8,  9,  10, 11,  // LEFT  DOWN  RIGHT  Z-  SPEED-
    12, 13, 14, 15, 16,  // M1    M2    M3     M4  M5
};

// Dial A and B are 5 V signals: each needs a divider down to 3.3 V
static const uint PIN_DIAL_A = 17;
static const uint PIN_DIAL_B = 18;

// If turning clockwise moves the wrong way, swap the A and B wires or set this
static const bool DIAL_REVERSED = false;
// -----------------------------------------------------------------------------

static PendantKeys<PENDANT_KEY_COUNT> keys;
static PendantDial dial;
static uint8_t reply[PENDANT_REPORT_SIZE];
static volatile uint32_t reply_pos = 0;
static volatile uint32_t last_read_ms = 0;

static void sampleDial() {
    dial.sample(gpio_get(PIN_DIAL_A) != DIAL_REVERSED, gpio_get(PIN_DIAL_B));
}

static bool onTick(repeating_timer_t *) {
    static uint8_t divider = 0;
    sampleDial();
    if (++divider >= 10) {  // every 1 ms
        divider = 0;
        uint32_t pins = ~gpio_get_all();
        uint16_t raw = 0;
        for (int i = 0; i < PENDANT_KEY_COUNT; i++) {
            if (pins & (1u << KEY_PINS[i])) raw = (uint16_t)(raw | (1u << i));
        }
        keys.sample(raw);
    }
    return true;
}

static void onI2c(i2c_inst_t *i2c, i2c_slave_event_t event) {
    switch (event) {
        case I2C_SLAVE_RECEIVE:
            i2c_read_byte_raw(i2c);  // nothing to configure: ignore writes
            break;
        case I2C_SLAVE_REQUEST:
            if (reply_pos == 0) {
                PendantReport r;
                r.keys = keys.keys();
                r.edges = dial.edges();
                r.ticks = (uint16_t)(to_ms_since_boot(get_absolute_time()) / PENDANT_TICK_MS);
                pendantEncode(r, reply);
            }
            i2c_write_byte_raw(i2c, reply_pos < PENDANT_REPORT_SIZE ? reply[reply_pos] : 0xFF);
            reply_pos = reply_pos + 1;
            break;
        case I2C_SLAVE_FINISH:
            reply_pos = 0;
            last_read_ms = to_ms_since_boot(get_absolute_time());
            break;
    }
}

int main() {
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);

    for (uint pin : KEY_PINS) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_up(pin);
    }
    for (uint pin : {PIN_DIAL_A, PIN_DIAL_B}) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_disable_pulls(pin);  // the divider sets the level
    }
    sleep_ms(20);
    dial.begin(gpio_get(PIN_DIAL_A) != DIAL_REVERSED, gpio_get(PIN_DIAL_B));

    // The display board already pulls SDA and SCL up to 3.3 V
    for (uint pin : {PIN_SDA, PIN_SCL}) {
        gpio_init(pin);
        gpio_set_function(pin, GPIO_FUNC_I2C);
        gpio_disable_pulls(pin);
    }
    i2c_init(i2c0, 100 * 1000);
    i2c_slave_init(i2c0, PENDANT_I2C_ADDRESS, &onI2c);

    repeating_timer_t timer;
    add_repeating_timer_us(-100, onTick, nullptr, &timer);  // 10 kHz

    watchdog_enable(500, true);
    while (true) {
        watchdog_update();
        // LED: steady while the display is reading, blinking while it isn't
        uint32_t now = to_ms_since_boot(get_absolute_time());
        bool talking = last_read_ms != 0 && now - last_read_ms < 200;
        gpio_put(PICO_DEFAULT_LED_PIN, talking || (now / 250) % 2);
        sleep_ms(10);
    }
}
