#include "pendant/pendant_controller.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

// Dial click size in mm, and key jog speed as a share of the max jog feed
const float PendantController::STEP[SPEED_LEVELS] = {0.01f, 0.1f, 1.0f};
const float PendantController::FEED[SPEED_LEVELS] = {0.05f, 0.30f, 1.0f};

static constexpr uint16_t bit(int key) { return (uint16_t)(1u << key); }
static constexpr uint16_t JOG_KEYS = bit(PKEY_UP) | bit(PKEY_DOWN) | bit(PKEY_LEFT) | bit(PKEY_RIGHT) |
                                     bit(PKEY_Z_UP) | bit(PKEY_Z_DOWN);
static constexpr int EDGES_PER_CLICK = 4;
static constexpr uint32_t DIAL_STILL_MS = 280;

void PendantController::onReport(uint32_t now, const PendantReport &report) {
    // Compare the reader's clock with ours: a restarted reader starts its dial
    // count from zero again, and that jump must not become a move
    bool continuous = false;
    if (haveReport_) {
        uint32_t elapsed = now - lastReportMs_;
        uint32_t reader = (uint32_t)(uint16_t)(report.ticks - last_.ticks) * PENDANT_TICK_MS;
        continuous = linked_ && elapsed <= 250 && reader <= elapsed + 100;
    }

    if (continuous) {
        int delta = (int16_t)(uint16_t)((uint16_t)report.edges - (uint16_t)last_.edges);
        if (delta != 0) {
            if (now - lastEdgeMs_ > DIAL_STILL_MS) {
                edges_ = 0;  // drop a leftover part-click
                pending_ = 0;
                dialSwallow_ = false;
            }
            lastEdgeMs_ = now;
            edges_ += delta;
            int clicks = edges_ / EDGES_PER_CLICK;
            edges_ -= clicks * EDGES_PER_CLICK;
            if ((clicks > 0 && pending_ < 0) || (clicks < 0 && pending_ > 0)) pending_ = 0;
            pending_ += clicks;
        }
    } else {
        blocked_ = report.keys;
        edges_ = 0;
        pending_ = 0;
    }

    keys_ = report.keys;
    blocked_ &= keys_;
    last_ = report;
    lastReportMs_ = now;
    haveReport_ = true;
    linked_ = true;
}

void PendantController::update(uint32_t now, const PendantMachine &machine) {
    PendantMachine m = machine;
    if (m.mode != PendantMode::Offline && now - m.reportMs > REPORT_TIMEOUT_MS) m.mode = PendantMode::Offline;

    if (linked_ && now - lastReportMs_ > LINK_TIMEOUT_MS) {
        linked_ = false;
        keys_ = 0;
        pending_ = 0;
        host_.notice("Pendant keys stopped responding");
    }

    uint16_t fresh = (uint16_t)(keys_ & ~blocked_ & ~before_);
    if (m.screenOff && (fresh || pending_)) {
        // The first touch only wakes the screen
        blocked_ |= keys_;
        pending_ = 0;
        dialSwallow_ = true;
        host_.activity();
    } else if ((keys_ & ~blocked_) || pending_) {
        host_.activity();
    }
    if (dialSwallow_) pending_ = 0;

    // Keys still held from before the machine was ready must not start it
    bool ready = m.mode == PendantMode::Idle || m.mode == PendantMode::Jog;
    if (!ready) {
        if (fresh & JOG_KEYS) {
            if (m.mode == PendantMode::Alarm) host_.notice("Alarm: home or unlock first");
            else if (m.mode == PendantMode::Offline) host_.notice("Not connected to the machine");
            else host_.notice("Can't jog while the machine is busy");
        }
        blocked_ |= keys_ & JOG_KEYS;
    }
    if (ready_ != ready) pending_ = 0;
    ready_ = ready;

    trackPosition(now, m);

    if (!m.axisEnabled[axis_] || pressed(PKEY_AXIS)) {
        for (int i = 1; i <= 3; i++) {
            int next = (axis_ + i) % 3;
            if (m.axisEnabled[next]) {
                axis_ = next;
                break;
            }
        }
        pending_ = 0;
    }

    for (int dir = -1; dir <= 1; dir += 2) {
        if (!pressed(dir > 0 ? PKEY_SPEED_UP : PKEY_SPEED_DOWN)) continue;
        if (m.mode == PendantMode::Job) {
            host_.send(dir > 0 ? "\x91" : "\x92");  // feed override +10% / -10%
            host_.notice(dir > 0 ? "Feed +10%" : "Feed -10%");
        } else {
            int level = level_ + dir;
            if (level >= 0 && level < SPEED_LEVELS) {
                level_ = level;
                pending_ = 0;
            }
        }
    }

    handleHolds(now, m);
    handleJogKeys(now, m);
    handleDial(now, m);

    before_ = (uint16_t)(keys_ & ~blocked_);
}

// Home and the macro keys start something big, so they need a hold with no
// other key down
void PendantController::handleHolds(uint32_t now, const PendantMachine &m) {
    static const uint8_t kHoldKeys[] = {PKEY_HOME, PKEY_M1, PKEY_M2, PKEY_M3, PKEY_M4, PKEY_M5};

    for (uint8_t key : kHoldKeys) {
        if (!pressed(key)) continue;
        holdKey_ = key;
        holdStart_ = now;
        holdFired_ = false;
        host_.notice(key == PKEY_HOME ? "Keep holding to home" : "Keep holding to run the macro");
    }
    if (holdKey_ < 0) return;
    if (!down(holdKey_) || keys_ != bit(holdKey_)) {
        holdKey_ = -1;
        return;
    }
    bool home = holdKey_ == PKEY_HOME;
    if (holdFired_ || now - holdStart_ < (home ? HOME_HOLD_MS : MACRO_HOLD_MS)) return;
    holdFired_ = true;

    if (home && (m.mode == PendantMode::Idle || m.mode == PendantMode::Alarm)) {
        host_.notice("Homing");
        host_.send("$H\n");
        synced_ = false;
        syncAfter_ = now + 50;
    } else if (!home && m.mode == PendantMode::Idle) {
        host_.runMacro(holdKey_ - PKEY_M1);
        synced_ = false;
        syncAfter_ = now + 50;
    } else {
        host_.notice(m.mode == PendantMode::Offline ? "Not connected to the machine" : "The machine is not ready");
    }
}

// Keep target_ equal to where the pieces sent so far will end
void PendantController::trackPosition(uint32_t now, const PendantMachine &m) {
    if (m.mode == PendantMode::Idle && (int32_t)(m.reportMs - syncAfter_) >= 0) {
        memcpy(target_, m.mpos, sizeof(target_));
        synced_ = true;
    } else if (m.mode == PendantMode::Jog) {
        // Still moving long after our own pieces should have ended: someone
        // else is jogging, so our idea of the position is wrong
        if ((int32_t)(now - queueEnd_) > 1000) synced_ = false;
    } else if (m.mode != PendantMode::Idle) {
        synced_ = false;
    }
    // Ask for a fresh report instead of waiting up to 250 ms for the next one
    if (!synced_ && ready_ && (keys_ & ~blocked_ & JOG_KEYS) && now - lastPollMs_ >= 60) {
        lastPollMs_ = now;
        host_.send("?");
    }
}

void PendantController::cancelJog(uint32_t now) {
    host_.send("\x85");
    jogging_ = false;
    memset(dir_, 0, sizeof(dir_));
    pending_ = 0;
    synced_ = false;
    syncAfter_ = now + 50;
    queueEnd_ = now;
}

bool PendantController::behind(const PendantMachine &m, float feed) const {
    float sum = 0;
    for (int i = 0; i < 3; i++) {
        float d = target_[i] - m.mpos[i];
        sum += d * d;
    }
    return sqrtf(sum) > feed / 60000.0f * BEHIND_MS + 0.05f;
}

bool PendantController::sendMove(uint32_t now, const float dist[3], float feed, uint32_t ms) {
    char cmd[96];
    int n = snprintf(cmd, sizeof(cmd), "$J=G91 G21");
    for (int i = 0; i < 3; i++) {
        if (dist[i] == 0) continue;
        n += snprintf(cmd + n, sizeof(cmd) - n, " %c%.3f", "XYZ"[i], dist[i]);
        target_[i] += dist[i];
    }
    snprintf(cmd + n, sizeof(cmd) - n, " F%.0f\n", feed);
    host_.send(cmd);
    queueEnd_ = now + queued(now) + ms;
    syncAfter_ = queueEnd_ + 100;
    return true;
}

void PendantController::handleJogKeys(uint32_t now, const PendantMachine &m) {
    int8_t want[3] = {
        (int8_t)(down(PKEY_RIGHT) - down(PKEY_LEFT)),
        (int8_t)(down(PKEY_UP) - down(PKEY_DOWN)),
        (int8_t)(down(PKEY_Z_UP) - down(PKEY_Z_DOWN)),
    };
    bool any = false, reversed = false;
    for (int i = 0; i < 3; i++) {
        if (!m.axisEnabled[i]) want[i] = 0;
        any |= want[i] != 0;
        reversed |= want[i] * dir_[i] < 0;
    }

    if (jogging_ && (!any || reversed)) cancelJog(now);
    if (!any || !ready_ || !synced_) return;

    // Each axis at its own speed, with a diagonal no faster than a straight line
    float v[3];
    float xy = (want[0] && want[1]) ? 0.70711f : 1.0f;
    float sum = 0;
    for (int i = 0; i < 3; i++) {
        v[i] = want[i] * maxFeed(m, i) * FEED[level_] * (i < 2 ? xy : 1.0f);
        sum += v[i] * v[i];
    }
    float feed = sqrtf(sum);
    if (feed < 1.0f) return;

    while (queued(now) + PIECE_MS <= QUEUE_MS && !behind(m, feed)) {
        float dist[3];
        for (int i = 0; i < 3; i++) dist[i] = v[i] / 60000.0f * PIECE_MS;
        sendMove(now, dist, feed, PIECE_MS);
        jogging_ = true;
        memcpy(dir_, want, sizeof(dir_));
    }
}

// Every click is worth exactly one step. Clicks that arrive faster than the
// machine can follow are dropped, so it stops soon after the dial does.
void PendantController::handleDial(uint32_t now, const PendantMachine &m) {
    if (pending_ == 0) return;
    if (!ready_ || !synced_ || jogging_) {
        pending_ = 0;
        return;
    }
    float feed = maxFeed(m, axis_);
    if (feed < 1.0f) return;
    float step = STEP[level_];
    float clickMs = step / feed * 60000.0f;

    uint32_t busy = queued(now);
    int room = busy < QUEUE_MS ? (int)((QUEUE_MS - busy) / clickMs) : 0;
    if (room == 0 && busy == 0) room = 1;
    if (behind(m, feed)) room = 0;
    int count = pending_ > 0 ? pending_ : -pending_;
    if (count > room) count = room;
    if (count > 0) {
        float dist[3] = {0, 0, 0};
        dist[axis_] = (pending_ > 0 ? step : -step) * count;
        sendMove(now, dist, feed, (uint32_t)ceilf(clickMs * count));
    }
    pending_ = 0;
}
