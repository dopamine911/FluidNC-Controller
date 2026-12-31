// Pendant tests: the Pico's key and dial code, the report format, and the jog
// logic against a small simulated FluidNC with acceleration, max rate, late
// status reports and a radio link that can drop.
//
//   sim/build/pendant_test
//
// Exits 0 if every case passes.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <deque>
#include <string>
#include <vector>

#include "pendant/pendant_controller.h"
#include "pendant_scan.h"

static int g_failed = 0, g_checks = 0;
static const char *g_case = "";
#define CHECK(cond, ...)                                      \
    do {                                                      \
        g_checks++;                                           \
        if (!(cond)) {                                        \
            g_failed++;                                       \
            printf("FAIL %s (line %d): ", g_case, __LINE__);  \
            printf(__VA_ARGS__);                              \
            printf("\n");                                     \
        }                                                     \
    } while (0)

// The whole chain in 1 ms steps: raw switches -> Pico code -> report bytes ->
// controller -> commands -> machine
struct Rig : PendantHost {
    struct Move { double d[3]; float feed; double left; };

    // machine
    double pos[3] = {0, 0, 0};
    std::deque<Move> queue;
    float speed = 0, accel = 250, maxRate = 1e9f;  // mm/s, mm/s2, mm/min
    bool braking = false;
    std::string state = "Idle";
    bool alarm = false, job = false;
    PendantMachine seen;
    uint32_t reportEvery = 250;
    bool radio = true;
    bool stall = false;  // display busy: no reads, no updates

    // pendant
    uint16_t raw = 0;
    int edgesToGo = 0, edgeEvery = 1;
    uint8_t phase = 0;
    bool plugged = true;
    uint32_t bootMs = 0;
    PendantKeys<PENDANT_KEY_COUNT> keys;
    PendantDial dial;
    PendantController ctl{*this};

    uint32_t now = 100000;
    std::vector<std::string> sent;
    std::vector<int> macros;
    int actives = 0, polls = 0;
    std::string lastNotice;
    float topSpeed = 0;

    Rig() {
        seen.maxFeedXY = 3000;
        seen.maxFeedZ = 1000;
        bootMs = now - 5000;
        run(600);
    }

    void send(const char *c) override {
        if (!strcmp(c, "?")) { polls++; if (radio) report(); return; }
        sent.push_back(c);
        if (!radio) return;
        if (!strcmp(c, "\x85")) { braking = !queue.empty(); return; }
        if (strncmp(c, "$J=", 3)) return;
        if (alarm || job || braking) return;  // FluidNC refuses or flushes these
        Move m = {{0, 0, 0}, 0, 0};
        CHECK(strstr(c, "G91") && strstr(c, "G21") && c[strlen(c) - 1] == '\n', "bad jog: %s", c);
        for (int i = 0; i < 3; i++) {
            const char *p = strstr(c + 10, i == 0 ? " X" : i == 1 ? " Y" : " Z");
            if (p) m.d[i] = atof(p + 2);
        }
        m.feed = (float)atof(strstr(c, " F") + 2);
        m.left = sqrt(m.d[0] * m.d[0] + m.d[1] * m.d[1] + m.d[2] * m.d[2]);
        CHECK(m.left > 0 && m.feed > 0, "empty jog: %s", c);
        queue.push_back(m);
    }
    void runMacro(int slot) override { macros.push_back(slot); }
    void activity() override { actives++; }
    void notice(const char *t) override { lastNotice = t; }

    void report() {
        for (int i = 0; i < 3; i++) seen.mpos[i] = (float)pos[i];
        seen.reportMs = now;
        seen.mode = alarm ? PendantMode::Alarm : job ? PendantMode::Job
                  : queue.empty() ? PendantMode::Idle : PendantMode::Jog;
    }

    float queuedMm() const { float s = 0; for (auto &m : queue) s += m.left; return s; }

    void machineStep() {
        if (queue.empty()) { speed = 0; braking = false; return; }
        Move &m = queue.front();
        float want = fminf(m.feed, maxRate) / 60;
        want = fminf(want, sqrtf(2 * accel * queuedMm()) + 0.05f);
        if (braking) want = 0;
        float dv = accel / 1000;
        speed = speed < want ? fminf(want, speed + dv) : fmaxf(want, speed - dv);
        topSpeed = fmaxf(topSpeed, speed);
        if (braking && speed <= 0) { queue.clear(); braking = false; return; }
        double go = speed / 1000;
        while (go > 0 && !queue.empty()) {
            Move &q = queue.front();
            double len = sqrt(q.d[0] * q.d[0] + q.d[1] * q.d[1] + q.d[2] * q.d[2]);
            double use = fmin(go, q.left);
            for (int i = 0; i < 3; i++) pos[i] += q.d[i] / len * use;
            q.left -= use;
            go -= use;
            if (q.left <= 1e-6f) queue.pop_front();
        }
    }

    void step() {
        static const uint8_t kGray[4] = {0, 1, 3, 2};
        now++;
        keys.sample(raw);
        if (edgesToGo && now % edgeEvery == 0) {
            int dir = edgesToGo > 0 ? 1 : -1;
            phase = (phase + dir) & 3;
            edgesToGo -= dir;
            dial.sample(kGray[phase] & 2, kGray[phase] & 1);
        }
        machineStep();
        if (radio && now % reportEvery == 0) report();
        if (stall || now % 5) return;
        if (now % 20 == 0 && plugged) {
            PendantReport r = {keys.keys(), dial.edges(), (uint16_t)((now - bootMs) / PENDANT_TICK_MS)}, back;
            uint8_t bytes[PENDANT_REPORT_SIZE];
            pendantEncode(r, bytes);
            if (pendantDecode(bytes, back)) ctl.onReport(now, back);
            else CHECK(false, "report did not decode");
        }
        ctl.update(now, seen);
    }
    void run(uint32_t ms) { while (ms--) step(); }
    void hold(int key) { raw |= 1u << key; }
    void let(int key) { raw &= ~(1u << key); }
    void tap(int key, uint32_t ms = 80) { hold(key); run(ms); let(key); run(60); }
    int count(const char *start) const { int n = 0; for (auto &s : sent) n += s.rfind(start, 0) == 0; return n; }
    void level(int want) { while (ctl.speedLevel() < want) tap(PKEY_SPEED_UP); while (ctl.speedLevel() > want) tap(PKEY_SPEED_DOWN); }
};

static bool near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

static void testScanner() {
    g_case = "scanner";
    PendantKeys<PENDANT_KEY_COUNT> k;
    for (int i = 0; i < 40; i++) k.sample(i % 3 ? 1 : 0);  // bounce shorter than 5 ms
    CHECK(k.keys() == 0, "bounce became a press");
    for (int i = 0; i < 5; i++) k.sample(0x4001);
    CHECK(k.keys() == 0x4001, "press not seen: %x", k.keys());
    for (int i = 0; i < 4; i++) k.sample(0);
    CHECK(k.keys() == 0x4001, "released too early");
    k.sample(0);
    CHECK(k.keys() == 0, "release not seen");

    PendantDial d;
    d.begin(false, false);
    const uint8_t gray[4] = {0, 1, 3, 2};
    for (int i = 1; i <= 400; i++) {
        d.sample(gray[i & 3] & 2, gray[i & 3] & 1);
        d.sample(gray[(i - 1) & 3] & 2, gray[(i - 1) & 3] & 1);  // contact bounce
        d.sample(gray[i & 3] & 2, gray[i & 3] & 1);
    }
    CHECK(d.edges() == 400, "one turn gave %d edges", d.edges());
    d.sample(true, true);  // both lines at once: noise
    CHECK(d.edges() == 400, "noise moved the dial");
}

static void testReport() {
    g_case = "report";
    PendantReport r = {0x5123, -12345, 65530}, back = {};
    uint8_t b[PENDANT_REPORT_SIZE];
    pendantEncode(r, b);
    CHECK(pendantDecode(b, back) && back.keys == r.keys && back.edges == r.edges && back.ticks == r.ticks, "round trip");
    for (int i = 0; i < PENDANT_REPORT_SIZE * 8; i++) {
        b[i / 8] ^= 1 << (i % 8);
        CHECK(!pendantDecode(b, back), "flipped bit %d accepted", i);
        b[i / 8] ^= 1 << (i % 8);
    }
    uint8_t ones[PENDANT_REPORT_SIZE], zeros[PENDANT_REPORT_SIZE] = {};
    memset(ones, 0xFF, sizeof(ones));
    CHECK(!pendantDecode(ones, back) && !pendantDecode(zeros, back), "dead bus accepted");
}

static void testHoldJog() {
    g_case = "hold jog";
    const float expect[3] = {2.5f, 15, 50};
    for (int lvl = 0; lvl < 3; lvl++) {
        Rig r;
        r.level(lvl);
        r.hold(PKEY_RIGHT);
        r.run(2000);
        CHECK(near(r.speed, expect[lvl], expect[lvl] * 0.1f), "level %d speed %.2f mm/s", lvl, r.speed);
        CHECK(near(r.pos[0], expect[lvl] * 2, expect[lvl] * 0.35f), "level %d travelled %.2f mm", lvl, r.pos[0]);
        r.let(PKEY_RIGHT);
        float at = r.pos[0];
        uint32_t t0 = r.now;
        while (r.speed > 0 && r.now - t0 < 2000) r.step();
        printf("  level %d: %.1f mm/s, stopped %.2f mm and %u ms after release\n", lvl, expect[lvl], r.pos[0] - at, r.now - t0);
        CHECK(r.now - t0 < 260, "took %u ms to stop", r.now - t0);
        CHECK(r.count("\x85") == 1, "%d cancels", r.count("\x85"));
        r.run(500);
        CHECK(r.speed == 0 && r.queue.empty(), "moved again after release");
    }
}

static void testLinkLoss() {
    g_case = "radio lost";
    for (int lvl = 0; lvl < 3; lvl++) {
        Rig r;
        r.level(lvl);
        r.hold(PKEY_RIGHT);
        r.run(1500);
        r.radio = false;
        float at = r.pos[0], v = r.speed;
        uint32_t t0 = r.now;
        while (!r.queue.empty() && r.now - t0 < 20000) r.step();
        printf("  level %d: radio lost at %.1f mm/s, stopped after %.2f mm, %u ms\n", lvl, v, r.pos[0] - at, r.now - t0);
        CHECK(r.now - t0 <= 500, "ran on for %u ms", r.now - t0);
        r.run(3000);
        size_t n = r.sent.size();
        r.radio = true;
        r.run(1500);
        CHECK(r.queue.empty() && r.count("$J") >= 0 && r.speed == 0, "moved by itself when the link came back");
        CHECK(r.sent.size() == n, "sent something with an old key press");
        r.let(PKEY_RIGHT);
        r.run(300);
        r.hold(PKEY_RIGHT);
        r.run(600);
        CHECK(r.speed > 0, "did not work again after a new press");
    }
}

static void testSlowAxis() {
    g_case = "axis slower than the jog feed";
    Rig r;
    r.maxRate = 600;
    r.level(2);
    r.hold(PKEY_RIGHT);
    float most = 0;
    for (int i = 0; i < 6000; i++) { r.step(); most = fmaxf(most, r.queuedMm()); }
    printf("  3000 mm/min asked, 600 possible: at most %.1f mm queued\n", most);
    CHECK(most < 40, "queue grew to %.1f mm", most);
    r.let(PKEY_RIGHT);
    r.run(200);
    CHECK(r.speed == 0, "release did not stop it");
}

static void testReaderLost() {
    g_case = "key reader lost";
    Rig r;
    r.level(2);
    r.hold(PKEY_UP);
    r.run(1000);
    r.plugged = false;
    r.run(400);
    CHECK(r.speed == 0 && r.count("\x85") == 1, "still moving without the reader");
    r.plugged = true;
    r.run(1000);
    CHECK(r.speed == 0, "a key held during reconnect started a jog");

    // The Pico restarts mid-turn: its count jumps back to zero
    Rig q;
    q.level(2);
    q.edgesToGo = 40;
    q.run(1500);
    float at = q.pos[0];
    q.dial = PendantDial();
    q.phase = 0;
    q.bootMs = q.now;
    q.run(1500);
    CHECK(near(q.pos[0], at, 1e-4f), "restart moved the machine %.2f mm", q.pos[0] - at);
}

static void testStall() {
    g_case = "display stalls";
    Rig r;
    r.level(2);
    r.hold(PKEY_RIGHT);
    r.run(1500);
    r.stall = true;
    float at = r.pos[0];
    r.run(800);
    CHECK(r.speed == 0, "kept moving while the display was stuck");
    CHECK(r.pos[0] - at < 20, "ran on %.1f mm", r.pos[0] - at);
}

static void testDirections() {
    g_case = "directions";
    const struct { int key; int axis; int sign; } t[] = {{PKEY_RIGHT, 0, 1}, {PKEY_LEFT, 0, -1}, {PKEY_UP, 1, 1},
                                                         {PKEY_DOWN, 1, -1}, {PKEY_Z_UP, 2, 1}, {PKEY_Z_DOWN, 2, -1}};
    for (auto &c : t) {
        Rig r;
        r.hold(c.key);
        r.run(700);
        for (int i = 0; i < 3; i++) {
            if (i == c.axis) CHECK(r.pos[i] * c.sign > 1, "key %d axis %d moved %.2f", c.key, i, r.pos[i]);
            else CHECK(r.pos[i] == 0, "key %d also moved axis %d", c.key, i);
        }
    }
    Rig d;
    d.level(2);
    d.hold(PKEY_RIGHT);
    d.hold(PKEY_UP);
    d.run(1500);
    CHECK(near(d.pos[0], d.pos[1], 0.1f) && d.topSpeed < 50.5f, "diagonal %.1f %.1f at %.1f mm/s", d.pos[0], d.pos[1], d.topSpeed);

    Rig o;
    o.hold(PKEY_LEFT);
    o.hold(PKEY_RIGHT);
    o.run(500);
    CHECK(o.count("$J") == 0, "opposite keys moved it");

    // Straight from right to left
    Rig v;
    v.hold(PKEY_RIGHT);
    v.run(1000);
    v.let(PKEY_RIGHT);
    v.hold(PKEY_LEFT);
    float peak = v.pos[0];
    v.run(1500);
    CHECK(v.pos[0] < peak - 5, "did not reverse: %.2f from %.2f", v.pos[0], peak);
    CHECK(v.count("\x85") == 1, "%d cancels", v.count("\x85"));

    Rig n;
    n.seen.axisEnabled[1] = false;
    n.hold(PKEY_UP);
    n.run(500);
    CHECK(n.count("$J") == 0, "moved an axis that is turned off");
    n.let(PKEY_UP);
    n.tap(PKEY_AXIS);
    CHECK(n.ctl.dialAxis() == 2, "axis key did not skip Y");
}

static void testDial() {
    g_case = "dial";
    const float steps[3] = {0.01f, 0.1f, 1.0f};
    for (int lvl = 0; lvl < 3; lvl++) {
        for (int axis = 0; axis < 3; axis++) {
            Rig r;
            r.level(lvl);
            for (int i = 0; i < axis; i++) r.tap(PKEY_AXIS);
            r.edgeEvery = 60;  // slow, about 4 clicks a second
            r.edgesToGo = 4 * 10;
            r.run(4000);
            CHECK(near(r.pos[axis], 10 * steps[lvl], 1e-3f), "10 clicks of %.2f on axis %d moved %.3f", steps[lvl], axis, r.pos[axis]);
            r.edgesToGo = -4 * 10;
            r.run(4000);
            CHECK(near(r.pos[axis], 0, 1e-3f), "did not come back to zero: %.4f", r.pos[axis]);
        }
    }
    // A hard spin: 5 turns a second for 2 seconds at 1 mm a click
    Rig r;
    r.level(2);
    r.edgeEvery = 1;
    r.edgesToGo = 2000;
    float most = 0;
    while (r.edgesToGo) { r.step(); most = fmaxf(most, r.queuedMm()); }
    float at = r.pos[0];
    uint32_t t0 = r.now;
    r.run(20);
    while (r.speed > 0 && r.now - t0 < 5000) r.step();
    printf("  fast spin: at most %.1f mm queued, stopped %.1f mm and %u ms after the dial\n", most, r.pos[0] - at, r.now - t0);
    CHECK(r.now - t0 < 900, "ran on for %u ms", r.now - t0);
    CHECK(near(r.pos[0], roundf(r.pos[0]), 1e-3f), "ended between clicks at %.4f", r.pos[0]);

    // One edge of vibration back and forth is not a click
    Rig j;
    for (int i = 0; i < 50; i++) { j.edgesToGo = i % 2 ? -1 : 1; j.run(30); }
    CHECK(j.count("$J") == 0, "vibration moved it");
}

static void testHoldsAndModes() {
    g_case = "home and macros";
    {
        Rig r;
        r.tap(PKEY_HOME, 700);
        CHECK(r.count("$H") == 0, "short press homed");
        r.hold(PKEY_HOME);
        r.run(3000);
        CHECK(r.count("$H\n") == 1, "%d homing commands", r.count("$H"));
        r.let(PKEY_HOME);
        r.run(100);
        r.tap(PKEY_M1, 300);
        CHECK(r.macros.empty(), "short press ran a macro");
        r.tap(PKEY_M5, 900);
        CHECK(r.macros == std::vector<int>{4}, "M5 did not run slot 5 once");
        r.hold(PKEY_M2);
        r.hold(PKEY_M3);
        r.run(1500);
        CHECK(r.macros.size() == 1, "two keys at once ran a macro");
    }
    g_case = "alarm";
    {
        Rig r;
        r.alarm = true;
        r.run(300);
        r.tap(PKEY_RIGHT, 500);
        r.edgesToGo = 40;
        r.run(500);
        CHECK(r.count("$J") == 0, "jogged in alarm");
        r.tap(PKEY_M1, 900);
        CHECK(r.macros.empty(), "ran a macro in alarm");
        r.tap(PKEY_HOME, 1200);
        CHECK(r.count("$H\n") == 1, "could not home from alarm");
    }
    g_case = "job running";
    {
        Rig r;
        int level = r.ctl.speedLevel();
        r.job = true;
        r.run(300);
        r.hold(PKEY_RIGHT);
        r.edgesToGo = 40;
        r.run(500);
        r.tap(PKEY_SPEED_UP);
        r.tap(PKEY_SPEED_DOWN);
        r.tap(PKEY_SPEED_DOWN);
        CHECK(r.count("\x91") == 1 && r.count("\x92") == 2 && r.ctl.speedLevel() == level, "override keys");
        CHECK(r.count("$J") == 0, "jogged during a job");
        r.job = false;
        r.run(1000);
        CHECK(r.count("$J") == 0, "a key held through the end of the job started a jog");
    }
    g_case = "screen off";
    {
        Rig r;
        r.seen.screenOff = true;
        r.hold(PKEY_RIGHT);
        r.run(40);
        CHECK(r.actives > 0, "did not wake");
        r.seen.screenOff = false;
        r.run(500);
        CHECK(r.count("$J") == 0, "the waking press moved it");
        r.let(PKEY_RIGHT);
        r.run(400);
        r.seen.screenOff = true;
        r.edgeEvery = 5;
        r.edgesToGo = 200;
        r.run(40);
        r.seen.screenOff = false;
        r.run(1500);
        CHECK(r.count("$J") == 0, "the waking turn moved it");
        r.edgesToGo = 8;
        r.run(500);
        CHECK(r.count("$J") > 0, "dial dead after waking");
    }
}

int main() {
    testScanner();
    testReport();
    testHoldJog();
    testLinkLoss();
    testSlowAxis();
    testReaderLost();
    testStall();
    testDirections();
    testDial();
    testHoldsAndModes();
    printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
