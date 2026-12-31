// Pendant keys and dial for the simulator. The PC keyboard and mouse wheel
// (or --script) drive the Pico's own debounce and dial code, and the firmware
// reads the result as the same 8-byte report it gets over I2C on the device.

#include <Arduino.h>
#include <SDL2/SDL.h>

#include <string>

#include "../../pendant/pico/pendant_scan.h"
#include "pendant/pendant.h"

namespace sim {

namespace {

const char *const kNames[PENDANT_KEY_COUNT] = {"home", "up", "axis", "z+", "speed+", "left", "down", "right",
                                               "z-", "speed-", "m1", "m2", "m3", "m4", "m5"};

uint16_t g_raw = 0;
int g_edges_to_go = 0;
uint8_t g_phase = 0;
bool g_connected = true;
PendantKeys<PENDANT_KEY_COUNT> g_keys;
PendantDial g_dial;

int keyFor(SDL_Keycode code) {
    switch (code) {
        case SDLK_HOME: return PKEY_HOME;
        case SDLK_UP: return PKEY_UP;
        case SDLK_DOWN: return PKEY_DOWN;
        case SDLK_LEFT: return PKEY_LEFT;
        case SDLK_RIGHT: return PKEY_RIGHT;
        case SDLK_PAGEUP: return PKEY_Z_UP;
        case SDLK_PAGEDOWN: return PKEY_Z_DOWN;
        case SDLK_TAB: return PKEY_AXIS;
        case SDLK_EQUALS: case SDLK_KP_PLUS: return PKEY_SPEED_UP;
        case SDLK_MINUS: case SDLK_KP_MINUS: return PKEY_SPEED_DOWN;
        case SDLK_F1: return PKEY_M1;
        case SDLK_F2: return PKEY_M2;
        case SDLK_F3: return PKEY_M3;
        case SDLK_F4: return PKEY_M4;
        case SDLK_F5: return PKEY_M5;
        default: return -1;
    }
}

void setKey(int key, bool down) {
    if (key < 0) return;
    if (down) g_raw = (uint16_t)(g_raw | (1u << key));
    else g_raw = (uint16_t)(g_raw & ~(1u << key));
}

// Run the scanner for the time that has passed, as the Pico's timers would
void catchUp() {
    static uint32_t last = millis();
    static const uint8_t kGray[4] = {0, 1, 3, 2};
    uint32_t now = millis();
    for (; last != now; last++) {
        g_keys.sample(g_raw);
        if (g_edges_to_go != 0) {
            int dir = g_edges_to_go > 0 ? 1 : -1;
            g_phase = (uint8_t)((g_phase + dir) & 3);
            g_edges_to_go -= dir;
            g_dial.sample(kGray[g_phase] & 2, kGray[g_phase] & 1);
        }
    }
}

} // namespace

bool pcKeyboardOpen();  // pc_keyboard.cpp

void pendantOnSdlEvent(const SDL_Event *e) {
    if (e->type == SDL_KEYUP) setKey(keyFor(e->key.keysym.sym), false);
    else if (e->type == SDL_KEYDOWN && !e->key.repeat && !pcKeyboardOpen()) setKey(keyFor(e->key.keysym.sym), true);
    else if (e->type == SDL_MOUSEWHEEL) g_edges_to_go += 4 * e->wheel.y;
    else if (e->type == SDL_WINDOWEVENT && e->window.event == SDL_WINDOWEVENT_FOCUS_LOST) g_raw = 0;
}

bool pendantScriptKey(const std::string &name, bool down) {
    for (int i = 0; i < PENDANT_KEY_COUNT; i++) {
        if (name == kNames[i]) {
            catchUp();
            setKey(i, down);
            return true;
        }
    }
    return false;
}

void pendantScriptDial(int clicks) { catchUp(); g_edges_to_go += 4 * clicks; }
void pendantScriptPlug(bool in) { g_connected = in; }

} // namespace sim

bool Pendant::readReport(uint8_t out[PENDANT_REPORT_SIZE]) {
    sim::catchUp();
    if (!sim::g_connected) return false;
    PendantReport r;
    r.keys = sim::g_keys.keys();
    r.edges = sim::g_dial.edges();
    r.ticks = (uint16_t)(millis() / PENDANT_TICK_MS);
    pendantEncode(r, out);
    return true;
}
