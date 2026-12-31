// Turns the pendant's keys and dial into FluidNC commands.
//
// No Arduino, LVGL or network code here, so the same logic runs in the
// simulator's test (sim/test/pendant_test.cpp).
//
// Safety rules this class keeps:
//  - Motion is sent in short pieces with at most QUEUE_MS queued. FluidNC does
//    not cancel a jog when the pendant's radio link drops, so whatever is
//    queued is what still runs.
//  - If the machine falls behind the pieces sent (for example the jog feed is
//    above an axis' max rate), sending pauses until it catches up.
//  - Releasing a jog key sends a jog cancel. So does losing the key reader.
//  - A key that was already down when the reader connects, the machine becomes
//    ready or the screen wakes does nothing until it is released.
#pragma once

#include <stdint.h>
#include "pendant/pendant_protocol.h"

enum class PendantMode : uint8_t {
    Offline,  // not connected, or status reports stopped
    Idle,
    Jog,
    Alarm,
    Job,      // running or holding a job: speed keys change the feed override
    Busy,     // anything else (homing, door, sleep, upload)
};

struct PendantMachine {
    PendantMode mode = PendantMode::Offline;
    float mpos[3] = {0, 0, 0};
    uint32_t reportMs = 0;  // when the last status report arrived
    bool axisEnabled[3] = {true, true, true};
    float maxFeedXY = 0;    // mm/min, from Settings > Jog
    float maxFeedZ = 0;
    bool screenOff = false;
};

class PendantHost {
public:
    virtual ~PendantHost() {}
    virtual void send(const char *command) = 0;
    virtual void runMacro(int slot) = 0;
    virtual void activity() = 0;               // keep the screen awake
    virtual void notice(const char *text) = 0; // short on-screen message
};

class PendantController {
public:
    static constexpr uint32_t QUEUE_MS = 200;
    static constexpr uint32_t PIECE_MS = 100;
    static constexpr uint32_t BEHIND_MS = 600;       // includes up to 250 ms of report delay
    static constexpr uint32_t LINK_TIMEOUT_MS = 100;
    static constexpr uint32_t REPORT_TIMEOUT_MS = 1500;
    static constexpr uint32_t HOME_HOLD_MS = 1000;
    static constexpr uint32_t MACRO_HOLD_MS = 600;
    static constexpr int SPEED_LEVELS = 3;

    explicit PendantController(PendantHost &host) : host_(host) {}

    // A valid report was read
    void onReport(uint32_t now, const PendantReport &report);
    // Call every loop, after any onReport()
    void update(uint32_t now, const PendantMachine &machine);

    bool linked() const { return linked_; }
    int dialAxis() const { return axis_; }  // 0..2 = X, Y, Z
    int speedLevel() const { return level_; }
    float dialStep() const { return STEP[level_]; }

private:
    static const float STEP[SPEED_LEVELS];
    static const float FEED[SPEED_LEVELS];

    bool down(int key) const { return (keys_ & ~blocked_) >> key & 1; }
    bool pressed(int key) const { return down(key) && !(before_ >> key & 1); }
    void trackPosition(uint32_t now, const PendantMachine &m);
    void handleHolds(uint32_t now, const PendantMachine &m);
    void handleJogKeys(uint32_t now, const PendantMachine &m);
    void handleDial(uint32_t now, const PendantMachine &m);
    void cancelJog(uint32_t now);
    bool sendMove(uint32_t now, const float dist[3], float feed, uint32_t ms);
    bool behind(const PendantMachine &m, float feed) const;
    float maxFeed(const PendantMachine &m, int axis) const { return axis == 2 ? m.maxFeedZ : m.maxFeedXY; }
    uint32_t queued(uint32_t now) const { return (int32_t)(queueEnd_ - now) > 0 ? queueEnd_ - now : 0; }

    PendantHost &host_;

    // Reader link
    bool linked_ = false;
    bool haveReport_ = false;
    PendantReport last_ = {};
    uint32_t lastReportMs_ = 0;

    // Keys
    uint16_t keys_ = 0;     // held now
    uint16_t before_ = 0;   // usable keys held at the last update
    uint16_t blocked_ = 0;  // ignored until released
    int holdKey_ = -1;
    uint32_t holdStart_ = 0;
    bool holdFired_ = false;

    // Dial
    int edges_ = 0;
    int pending_ = 0;  // clicks not sent yet
    uint32_t lastEdgeMs_ = 0;
    bool dialSwallow_ = false;

    int axis_ = 0;
    int level_ = 1;
    bool ready_ = false;

    // Motion
    int8_t dir_[3] = {0, 0, 0};  // key jog under way
    bool jogging_ = false;
    bool synced_ = false;        // target_ is known
    float target_[3] = {0, 0, 0};
    uint32_t syncAfter_ = 0;
    uint32_t queueEnd_ = 0;
    uint32_t lastPollMs_ = 0;
};
