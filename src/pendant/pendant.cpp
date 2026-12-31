#ifdef PENDANT
#include "pendant/pendant.h"

#include <Arduino.h>
#include <lvgl.h>
#include "config.h"
#include "core/power_manager.h"
#include "debug_log.h"
#include "network/fluidnc_client.h"
#include "pendant/pendant_controller.h"
#include "ui/tabs/settings/ui_tab_settings_jog.h"
#include "ui/tabs/ui_tab_macros.h"
#include "ui/ui_common.h"
#include "ui/ui_theme.h"
#include "ui/upload_manager.h"

namespace {

constexpr uint32_t POLL_MS = 20;
constexpr uint32_t SEARCH_MS = 500;  // while no reader answers
constexpr uint32_t NOTICE_MS = 1500;

lv_obj_t *notice_box = nullptr;
lv_obj_t *notice_label = nullptr;
uint32_t notice_until = 0;

void showNotice(const char *text) {
    if (!notice_box) {
        notice_box = lv_obj_create(lv_layer_top());
        lv_obj_set_size(notice_box, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_align(notice_box, LV_ALIGN_BOTTOM_MID, 0, -(STATUS_BAR_HEIGHT + 12));
        lv_obj_set_style_bg_color(notice_box, UITheme::BG_DARK, 0);
        lv_obj_set_style_border_color(notice_box, UITheme::ACCENT_PRIMARY, 0);
        lv_obj_set_style_border_width(notice_box, 2, 0);
        lv_obj_set_style_pad_hor(notice_box, 20, 0);
        lv_obj_set_style_pad_ver(notice_box, 12, 0);
        lv_obj_remove_flag(notice_box, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
        notice_label = lv_label_create(notice_box);
        lv_obj_set_style_text_font(notice_label, &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(notice_label, UITheme::TEXT_LIGHT, 0);
    }
    lv_label_set_text(notice_label, text);
    lv_obj_remove_flag(notice_box, LV_OBJ_FLAG_HIDDEN);
    notice_until = millis() + NOTICE_MS;
}

class Host : public PendantHost {
public:
    void send(const char *command) override {
        if (command[0] == '?') FluidNCClient::requestStatusReport();
        else if (FluidNCClient::isConnected()) FluidNCClient::sendCommand(command);
    }
    void runMacro(int slot) override {
        char text[64];
        const char *name = UITabMacros::runSlot(slot);
        if (name) snprintf(text, sizeof(text), "Running %s", name);
        else snprintf(text, sizeof(text), "Macro %d is not set up", slot + 1);
        showNotice(text);
    }
    void activity() override { PowerManager::onUserActivity(); }
    void notice(const char *text) override { showNotice(text); }
};

Host host;
PendantController controller(host);

PendantMachine readMachine() {
    PendantMachine m;
    const FluidNCStatus &s = FluidNCClient::getStatus();
    m.mpos[0] = s.mpos_x;
    m.mpos[1] = s.mpos_y;
    m.mpos[2] = s.mpos_z;
    m.reportMs = s.last_update_ms;
    m.axisEnabled[0] = UICommon::isXAxisEnabled();
    m.axisEnabled[1] = UICommon::isYAxisEnabled();
    m.axisEnabled[2] = UICommon::isZAxisEnabled();
    m.maxFeedXY = UITabSettingsJog::getMaxXYFeed();
    m.maxFeedZ = UITabSettingsJog::getMaxZFeed();
    m.screenOff = PowerManager::getCurrentState() == PowerManager::SCREEN_OFF;

    if (!FluidNCClient::isConnected()) m.mode = PendantMode::Offline;
    else if (UploadManager::isUploading() || FluidNCClient::isXModemTransferActive()) m.mode = PendantMode::Busy;
    else if (s.state == STATE_ALARM) m.mode = PendantMode::Alarm;
    else if (s.is_sd_printing || s.state == STATE_RUN || s.state == STATE_HOLD) m.mode = PendantMode::Job;
    else if (s.state == STATE_IDLE) m.mode = PendantMode::Idle;
    else if (s.state == STATE_JOG) m.mode = PendantMode::Jog;
    else m.mode = PendantMode::Busy;
    return m;
}

// Box in the status bar that always shows what the dial will move and how far
void updateDialBox(bool show) {
    static lv_obj_t *bar = nullptr, *box = nullptr, *axis = nullptr, *step = nullptr;
    static int shown_axis = -1, shown_level = -1;

    if (UICommon::getStatusBar() != bar) {
        bar = UICommon::getStatusBar();
        box = nullptr;
        shown_axis = shown_level = -1;
    }
    if (!bar) return;
    if (!box) {
        box = lv_obj_create(bar);
        lv_obj_set_size(box, 62, 48);
        lv_obj_align(box, LV_ALIGN_LEFT_MID, 134, 0);
        lv_obj_set_style_pad_all(box, 0, 0);
        lv_obj_set_style_radius(box, 6, 0);
        lv_obj_set_style_border_width(box, 0, 0);
        lv_obj_remove_flag(box, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
        axis = lv_label_create(box);
        lv_obj_set_style_text_font(axis, &lv_font_montserrat_24, 0);
        lv_obj_align(axis, LV_ALIGN_TOP_MID, 0, 1);
        step = lv_label_create(box);
        lv_obj_set_style_text_font(step, &lv_font_montserrat_16, 0);
        lv_obj_align(step, LV_ALIGN_BOTTOM_MID, 0, -1);
        lv_obj_set_style_text_color(box, lv_color_white(), 0);
    }
    if (lv_obj_has_flag(box, LV_OBJ_FLAG_HIDDEN) == show) {
        if (show) lv_obj_remove_flag(box, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(box, LV_OBJ_FLAG_HIDDEN);
    }
    if (controller.dialAxis() != shown_axis) {
        shown_axis = controller.dialAxis();
        lv_label_set_text_fmt(axis, "%c", "XYZ"[shown_axis]);
        const lv_color_t colors[] = {UITheme::AXIS_X, UITheme::AXIS_Y, UITheme::AXIS_Z};
        lv_obj_set_style_bg_color(box, colors[shown_axis], 0);
    }
    if (controller.speedLevel() != shown_level) {
        shown_level = controller.speedLevel();
        static const char *names[] = {"0.01", "0.1", "1 mm"};
        lv_label_set_text(step, names[shown_level]);
    }
}

} // namespace

void Pendant::loop() {
    static uint32_t last_poll = 0;
    uint32_t now = millis();
    if (now - last_poll >= (controller.linked() ? POLL_MS : SEARCH_MS)) {
        last_poll = now;
        uint8_t raw[PENDANT_REPORT_SIZE];
        PendantReport report;
        bool was_linked = controller.linked();
        if (readReport(raw) && pendantDecode(raw, report)) controller.onReport(now, report);
        if (controller.linked() != was_linked) LOG_PRINTLN("[Pendant] Key reader found");
    }

    PendantMachine m = readMachine();
    controller.update(now, m);
    updateDialBox(controller.linked() && (m.mode == PendantMode::Idle || m.mode == PendantMode::Jog));

    if (notice_box && notice_until && (int32_t)(now - notice_until) >= 0) {
        notice_until = 0;
        lv_obj_add_flag(notice_box, LV_OBJ_FLAG_HIDDEN);
    }
}
#endif
