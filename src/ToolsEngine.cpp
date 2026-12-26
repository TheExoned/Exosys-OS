#include "ToolsEngine.h"
#include "KinEngine.h"
#include "TimeEngine.h"
#include <LilyGoLib.h>
#include <math.h>
#include <stdio.h>
#include "UiMorph.h"

extern LilyGoUltra&  instance;
extern lv_obj_t *    scr_selector;
extern float         current_soc_temp;
extern bool          thermal_throttle_active;
extern volatile bool req_haptic_flash;
extern int           hub_get_master_brightness();

// PALETA LIMPIA AMOLED (ALTA LEGIBILIDAD)
static constexpr uint32_t T_BLACK   = 0x000000;
static constexpr uint32_t T_PANEL   = 0x0A1014;
static constexpr uint32_t T_CHROME  = 0x243642;
static constexpr uint32_t T_MUTED   = 0x7A93A3;
static constexpr uint32_t T_LIME    = 0x5BFF1A;
static constexpr uint32_t T_LIME_DM = 0x163D0A;
static constexpr uint32_t T_CYAN    = 0x38E8FF;
static constexpr uint32_t T_RED     = 0xFF2828;
static constexpr uint32_t T_YELLOW  = 0xF2FF00;
static constexpr uint32_t T_WHITE   = 0xF0FFF5;

enum ActiveToolView : uint8_t {
    TOOL_NONE      = 0,
    TOOL_CLINO     = 1,
    TOOL_PEAKG     = 2,
    TOOL_METRONOME = 3
};

static lv_obj_t *     scr_tools_menu = NULL;
static lv_obj_t *     scr_tools_sub  = NULL;
static ActiveToolView active_tool    = TOOL_NONE;

// --- OVERLAY 1: LINTERNA (CICLO POR SACUDIDA CORTA O BOTONES) ---
static lv_obj_t * optic_overlay     = NULL;
static lv_obj_t * optic_slider      = NULL;
static lv_obj_t * optic_lbl_mode    = NULL;
static lv_obj_t * optic_lbl_hint    = NULL;
static lv_obj_t * optic_lbl_warn    = NULL;
static lv_obj_t * optic_mode_btn[4] = {NULL};
static OpticMode  optic_mode        = OPTIC_WHITE;
static uint32_t   optic_anim_ts     = 0;
static uint8_t    sos_step          = 0;
static bool       optic_strobe_on   = true;

// --- OVERLAY 2: BALIZA DE EMERGENCIA (AUDIO PCM REAL + ESTROBO) ---
static lv_obj_t * alert_overlay   = NULL;
static lv_obj_t * alert_lbl_title = NULL;
static lv_obj_t * alert_lbl_big   = NULL;
static lv_obj_t * alert_lbl_sub   = NULL;
static bool       alert_strobe    = false;
static uint32_t   alert_strobe_ts = 0;

// --- OVERLAY 3: ESCUDO TACTIL INVISIBLE (SWIPE 200px, AUTO-OCULTA 2.5s) ---
static lv_obj_t * shield_overlay      = NULL;
static lv_obj_t * shield_ui_box       = NULL;
static lv_obj_t * shield_bar          = NULL;
static int16_t    shield_start_x      = -1;
static bool       shield_revealed     = false;
static bool       shield_pressing     = false;
static uint32_t   shield_reveal_until = 0;

// --- WIDGETS DE SUB-HERRAMIENTAS ---
static lv_obj_t * clino_dot       = NULL;
static lv_obj_t * clino_lbl_p     = NULL;
static lv_obj_t * clino_lbl_r     = NULL;
static lv_obj_t * clino_lbl_st    = NULL;

static constexpr int PG_BARS      = 32;
static lv_obj_t * pg_lbl_peak     = NULL;
static lv_obj_t * pg_lbl_live     = NULL;
static lv_obj_t * pg_badge_clip   = NULL;
static lv_obj_t * pg_bars[PG_BARS]= {NULL};

static lv_obj_t * met_lbl_bpm     = NULL;
static lv_obj_t * met_lbl_state   = NULL;
static lv_obj_t * met_pulse_box   = NULL;
static bool       met_running     = false;
static int        met_bpm         = 100;
static uint32_t   met_last_ms     = 0;
static volatile bool manual_beacon = false;
static bool       beacon_audio_on  = false;

static inline float t_clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static lv_obj_t * t_rule(lv_obj_t * parent, int x, int y, int w, int h, uint32_t col, lv_opa_t opa = 255) {
    lv_obj_t * r = lv_obj_create(parent);
    lv_obj_set_size(r, w, h);
    lv_obj_set_pos(r, x, y);
    lv_obj_set_style_bg_color(r, lv_color_hex(col), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(r, opa, LV_PART_MAIN);
    lv_obj_set_style_border_width(r, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(r, 0, LV_PART_MAIN);
    lv_obj_clear_flag(r, LV_OBJ_FLAG_CLICKABLE);
    return r;
}

static lv_obj_t * t_btn(lv_obj_t * parent, int x, int y, int w, int h,
                        const char * txt, uint32_t col, bool solid,
                        lv_event_cb_t cb, void * user_data = NULL) {
    lv_obj_t * b = lv_obj_create(parent);
    lv_obj_set_size(b, w, h);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_style_bg_color(b, lv_color_hex(solid ? col : T_PANEL), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(b, 255, LV_PART_MAIN);
    lv_obj_set_style_border_color(b, lv_color_hex(col), LV_PART_MAIN);
    lv_obj_set_style_border_width(b, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(b, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(b, 0, LV_PART_MAIN);
    lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t * l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_color(l, lv_color_hex(solid ? T_BLACK : T_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_letter_space(l, 1, LV_PART_MAIN);
    lv_obj_center(l);

    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user_data);
    ui_attach_press_feel(b);
    return b;
}

static lv_obj_t * t_card(lv_obj_t * parent, int x, int y, int w, int h,
                         const char * title, const char * sub, uint32_t accent,
                         lv_event_cb_t cb) {
    lv_obj_t * c = lv_obj_create(parent);
    lv_obj_set_size(c, w, h);
    lv_obj_set_pos(c, x, y);
    lv_obj_set_style_bg_color(c, lv_color_hex(T_PANEL), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(c, 255, LV_PART_MAIN);
    lv_obj_set_style_border_color(c, lv_color_hex(T_CHROME), LV_PART_MAIN);
    lv_obj_set_style_border_width(c, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(c, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(c, 0, LV_PART_MAIN);
    lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(c, LV_OBJ_FLAG_CLICKABLE);

    t_rule(c, 0, 0, 5, h - 2, accent);

    lv_obj_t * lt = lv_label_create(c);
    lv_label_set_text(lt, title);
    lv_obj_set_style_text_color(lt, lv_color_hex(T_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(lt, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_letter_space(lt, 1, LV_PART_MAIN);
    lv_obj_set_pos(lt, 14, (h >= 100) ? 28 : 16);
    lv_obj_clear_flag(lt, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t * ls = lv_label_create(c);
    lv_label_set_text(ls, sub);
    lv_obj_set_style_text_color(ls, lv_color_hex(T_MUTED), LV_PART_MAIN);
    lv_obj_set_style_text_font(ls, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_pos(ls, 14, (h >= 100) ? 58 : 42);
    lv_obj_clear_flag(ls, LV_OBJ_FLAG_CLICKABLE);

    if (cb) lv_obj_add_event_cb(c, cb, LV_EVENT_CLICKED, NULL);
    ui_attach_press_feel(c);
    return c;
}

static void t_header(lv_obj_t * scr, const char * title, uint32_t col) {
    t_rule(scr, 86, 12, 238, 2, col);
    lv_obj_t * lbl = lv_label_create(scr);
    lv_label_set_text(lbl, title);
    lv_obj_set_style_text_color(lbl, lv_color_hex(col), LV_PART_MAIN);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_style_text_letter_space(lbl, 2, LV_PART_MAIN);
    lv_obj_align(lbl, LV_ALIGN_TOP_MID, 0, 20);
    t_rule(scr, 44, 50, 322, 1, T_CHROME);
}

static void leave_sub_tool() {
    if (active_tool == TOOL_PEAKG) kin_set_peakg_mode(false);
    met_running   = false;
    manual_beacon = false;
    if (beacon_audio_on && !is_alarm_active()) {
        stop_pcm_siren();
        beacon_audio_on = false;
    }
    active_tool = TOOL_NONE;
    if (scr_tools_menu != NULL) lv_scr_load(scr_tools_menu);
    else if (scr_selector != NULL) lv_scr_load(scr_selector);

    ui_morph_play_close();
}

static void sub_back_cb(lv_event_t * e)  { (void)e; req_haptic_flash = true; leave_sub_tool(); }
static void menu_back_cb(lv_event_t * e) {
    (void)e;
    req_haptic_flash = true;
    if (scr_selector) {
        lv_scr_load(scr_selector);
        ui_morph_play_close();
    }
}

// =====================================================================
// OVERLAY 1: LINTERNA (BLANCO -> ESTROBO -> ROJO -> SOS)
// =====================================================================
void tools_close_optic() {
    if (optic_overlay != NULL) {
        lv_obj_del(optic_overlay);
        optic_overlay  = NULL;
        optic_slider   = NULL;
        optic_lbl_mode = NULL;
        optic_lbl_hint = NULL;
        optic_lbl_warn = NULL;
        for (int i = 0; i < 4; i++) optic_mode_btn[i] = NULL;
        instance.setBrightness(hub_get_master_brightness());
    }
}

static void apply_optic_mode_style() {
    if (optic_overlay == NULL) return;
    static const char * names[4] = {"LUZ BLANCA", "ESTROBO", "LUZ ROJA", "SOS MORSE"};
    int brt = 255;

    if (optic_mode == OPTIC_WHITE) {
        lv_obj_set_style_bg_color(optic_overlay, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        brt = thermal_throttle_active ? 128 : 255;
        if (optic_slider) {
            lv_obj_clear_flag(optic_slider, LV_OBJ_FLAG_HIDDEN);
            lv_slider_set_value(optic_slider, brt, LV_ANIM_OFF);
        }
    } else if (optic_mode == OPTIC_RED) {
        lv_obj_set_style_bg_color(optic_overlay, lv_color_hex(0xD80000), LV_PART_MAIN);
        brt = 175;
        if (optic_slider) {
            lv_obj_clear_flag(optic_slider, LV_OBJ_FLAG_HIDDEN);
            lv_slider_set_value(optic_slider, brt, LV_ANIM_OFF);
        }
    } else {
        lv_obj_set_style_bg_color(optic_overlay, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        if (optic_slider) lv_obj_add_flag(optic_slider, LV_OBJ_FLAG_HIDDEN);
    }

    instance.setBrightness(brt);

    uint32_t fg_col = (optic_mode == OPTIC_RED) ? T_WHITE : T_BLACK;
    if (optic_lbl_mode) {
        lv_label_set_text(optic_lbl_mode, names[optic_mode]);
        lv_obj_set_style_text_color(optic_lbl_mode, lv_color_hex(fg_col), LV_PART_MAIN);
    }
    if (optic_lbl_hint) {
        lv_obj_set_style_text_color(optic_lbl_hint, lv_color_hex(optic_mode == OPTIC_RED ? 0xFFB8B8 : 0x3A3A3A), LV_PART_MAIN);
    }

    if (optic_lbl_warn) {
        if (optic_mode == OPTIC_WHITE && thermal_throttle_active) {
            char wb[40];
            snprintf(wb, sizeof(wb), "PROTECCION TERMICA %.1f C", current_soc_temp);
            lv_label_set_text(optic_lbl_warn, wb);
            lv_obj_clear_flag(optic_lbl_warn, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(optic_lbl_warn, LV_OBJ_FLAG_HIDDEN);
        }
    }

    for (int i = 0; i < 4; i++) {
        if (!optic_mode_btn[i]) continue;
        bool sel = (i == (int)optic_mode);
        lv_obj_set_style_bg_color(optic_mode_btn[i], lv_color_hex(sel ? T_YELLOW : T_BLACK), LV_PART_MAIN);
        lv_obj_t * lbl = lv_obj_get_child(optic_mode_btn[i], 0);
        if (lbl) lv_obj_set_style_text_color(lbl, lv_color_hex(sel ? T_BLACK : T_WHITE), LV_PART_MAIN);
    }

    sos_step        = 0;
    optic_strobe_on = true;
    optic_anim_ts   = millis();
}

static void optic_mode_btn_cb(lv_event_t * e) {
    uint8_t idx = (uint8_t)(uintptr_t)lv_event_get_user_data(e);
    req_haptic_flash = true;
    optic_mode = (OpticMode)idx;
    apply_optic_mode_style();
}

static void optic_slider_cb(lv_event_t * e) {
    lv_obj_t * sl = (lv_obj_t *)lv_event_get_target(e);
    instance.setBrightness((int)lv_slider_get_value(sl));
}

static void optic_bg_event_cb(lv_event_t * e) {
    if (lv_event_get_code(e) == LV_EVENT_GESTURE) {
        if (lv_indev_get_gesture_dir(lv_indev_get_act()) == LV_DIR_BOTTOM) {
            req_haptic_flash = true;
            tools_close_optic();
        }
    }
}

static void optic_close_cb(lv_event_t * e) {
    (void)e;
    req_haptic_flash = true;
    tools_close_optic();
}

void tools_launch_optic(OpticMode mode) {
    optic_mode = mode;
    if (optic_overlay != NULL) {
        apply_optic_mode_style();
        return;
    }

    optic_overlay = lv_obj_create(lv_layer_top());
    lv_obj_set_size(optic_overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_opa(optic_overlay, 255, LV_PART_MAIN);
    lv_obj_set_style_border_width(optic_overlay, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(optic_overlay, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(optic_overlay, 0, LV_PART_MAIN);
    lv_obj_clear_flag(optic_overlay, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(optic_overlay, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(optic_overlay, optic_bg_event_cb, LV_EVENT_ALL, NULL);

    optic_lbl_mode = lv_label_create(optic_overlay);
    lv_obj_set_style_text_font(optic_lbl_mode, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_align(optic_lbl_mode, LV_ALIGN_TOP_MID, 0, 26);
    lv_obj_clear_flag(optic_lbl_mode, LV_OBJ_FLAG_CLICKABLE);

    optic_lbl_hint = lv_label_create(optic_overlay);
    lv_label_set_text(optic_lbl_hint, "SACUDE PARA CAMBIAR MODO");
    lv_obj_set_style_text_font(optic_lbl_hint, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(optic_lbl_hint, LV_ALIGN_TOP_MID, 0, 54);
    lv_obj_clear_flag(optic_lbl_hint, LV_OBJ_FLAG_CLICKABLE);

    optic_lbl_warn = lv_label_create(optic_overlay);
    lv_obj_set_style_text_color(optic_lbl_warn, lv_color_hex(T_RED), LV_PART_MAIN);
    lv_obj_set_style_text_font(optic_lbl_warn, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(optic_lbl_warn, LV_ALIGN_CENTER, 0, -30);
    lv_obj_add_flag(optic_lbl_warn, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(optic_lbl_warn, LV_OBJ_FLAG_CLICKABLE);

    static const char * short_lbl[4] = {"LUZ", "ESTR", "ROJO", "SOS"};
    for (int i = 0; i < 4; i++) {
        optic_mode_btn[i] = t_btn(optic_overlay, 22 + (i * 93), 328, 86, 38,
                                  short_lbl[i], T_BLACK, false,
                                  optic_mode_btn_cb, (void*)(uintptr_t)i);
        lv_obj_set_style_border_color(optic_mode_btn[i], lv_color_hex(0x444444), LV_PART_MAIN);
    }

    optic_slider = lv_slider_create(optic_overlay);
    lv_obj_set_size(optic_slider, 280, 24);
    lv_obj_set_pos(optic_slider, 65, 382);
    lv_slider_set_range(optic_slider, 10, 255);
    lv_obj_set_style_bg_color(optic_slider, lv_color_hex(0x333333), LV_PART_MAIN);
    lv_obj_set_style_bg_color(optic_slider, lv_color_hex(0x111111), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(optic_slider, lv_color_hex(T_YELLOW), LV_PART_KNOB);
    lv_obj_set_style_radius(optic_slider, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(optic_slider, 0, LV_PART_INDICATOR);
    lv_obj_set_style_radius(optic_slider, 0, LV_PART_KNOB);
    lv_obj_add_event_cb(optic_slider, optic_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);

    t_btn(optic_overlay, 105, 426, 200, 42, "APAGAR", T_BLACK, false, optic_close_cb);

    apply_optic_mode_style();
}

void tools_toggle_quick_torch() {
    if (optic_overlay != NULL) tools_close_optic();
    else tools_launch_optic(OPTIC_WHITE);
}

void tools_cycle_optic_mode() {
    if (optic_overlay == NULL) return;
    optic_mode = (OpticMode)(((int)optic_mode + 1) % 4);
    apply_optic_mode_style();
}

// =====================================================================
// OVERLAY 2: BALIZA DE EMERGENCIA (CONECTADA A BOCINA I2S REAL)
// =====================================================================
static void alert_abort_cb(lv_event_t * e) {
    (void)e;
    req_haptic_flash = true;
    manual_beacon    = false;
    if (beacon_audio_on && !is_alarm_active()) {
        stop_pcm_siren();
        beacon_audio_on = false;
    }
}

static void sync_alert_overlay() {
    if (!manual_beacon) {
        if (alert_overlay != NULL) {
            lv_obj_del(alert_overlay);
            alert_overlay   = NULL;
            alert_lbl_title = NULL;
            alert_lbl_big   = NULL;
            alert_lbl_sub   = NULL;
            if (optic_overlay == NULL) instance.setBrightness(hub_get_master_brightness());
        }
        return;
    }

    if (alert_overlay == NULL) {
        alert_overlay = lv_obj_create(lv_layer_top());
        lv_obj_set_size(alert_overlay, LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_bg_color(alert_overlay, lv_color_hex(T_RED), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(alert_overlay, 255, LV_PART_MAIN);
        lv_obj_set_style_border_width(alert_overlay, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(alert_overlay, 0, LV_PART_MAIN);
        lv_obj_clear_flag(alert_overlay, LV_OBJ_FLAG_SCROLLABLE);

        alert_lbl_title = lv_label_create(alert_overlay);
        lv_obj_set_style_text_font(alert_lbl_title, &lv_font_montserrat_20, LV_PART_MAIN);
        lv_obj_align(alert_lbl_title, LV_ALIGN_TOP_MID, 0, 60);

        alert_lbl_big = lv_label_create(alert_overlay);
        lv_obj_set_style_text_font(alert_lbl_big, &lv_font_montserrat_28, LV_PART_MAIN);
        lv_obj_align(alert_lbl_big, LV_ALIGN_CENTER, 0, -24);

        alert_lbl_sub = lv_label_create(alert_overlay);
        lv_obj_set_style_text_font(alert_lbl_sub, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_set_style_text_align(alert_lbl_sub, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
        lv_obj_align(alert_lbl_sub, LV_ALIGN_CENTER, 0, 38);

        t_btn(alert_overlay, 75, 360, 260, 62, "DETENER BALIZA", T_BLACK, true, alert_abort_cb);
        instance.setBrightness(255);
    }

    uint32_t now = millis();
    if (now - alert_strobe_ts >= 180) {
        alert_strobe_ts = now;
        alert_strobe    = !alert_strobe;
        if (alert_strobe) req_haptic_flash = true;
    }
    uint32_t bg = alert_strobe ? T_RED : 0xFFFFFF;
    uint32_t fg = alert_strobe ? 0xFFFFFF : T_BLACK;
    lv_obj_set_style_bg_color(alert_overlay, lv_color_hex(bg), LV_PART_MAIN);
    lv_obj_set_style_text_color(alert_lbl_title, lv_color_hex(fg), LV_PART_MAIN);
    lv_obj_set_style_text_color(alert_lbl_big,   lv_color_hex(fg), LV_PART_MAIN);
    lv_obj_set_style_text_color(alert_lbl_sub,   lv_color_hex(fg), LV_PART_MAIN);

    lv_label_set_text(alert_lbl_title, "BALIZA DE EMERGENCIA");
    lv_label_set_text(alert_lbl_big,   "SIRENA ACTIVA");
    lv_label_set_text(alert_lbl_sub,   "BOCINA + ESTROBO");
}

void tools_audio_tick() {
    if (manual_beacon) {
        beacon_audio_on = true;
        trigger_pcm_siren(true);
    } else if (beacon_audio_on) {
        beacon_audio_on = false;
        if (!is_alarm_active()) stop_pcm_siren();
    }
}

// =====================================================================
// OVERLAY 3: ESCUDO TACTIL INVISIBLE (SOLO APARECE AL TOCAR, 2.5s)
// =====================================================================
static void set_shield_visuals(bool visible) {
    if (!shield_overlay || !shield_ui_box) return;
    shield_revealed = visible;
    if (visible) {
        lv_obj_set_style_bg_opa(shield_overlay, 200, LV_PART_MAIN);
        lv_obj_clear_flag(shield_ui_box, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_set_style_bg_opa(shield_overlay, 0, LV_PART_MAIN);
        lv_obj_add_flag(shield_ui_box, LV_OBJ_FLAG_HIDDEN);
        if (shield_bar) lv_bar_set_value(shield_bar, 0, LV_ANIM_OFF);
    }
}

static void shield_touch_cb(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    uint32_t now = millis();

    if (code == LV_EVENT_PRESSED || code == LV_EVENT_PRESSING) {
        shield_pressing     = true;
        shield_reveal_until = now + 2500U;
        if (!shield_revealed) set_shield_visuals(true);

        lv_indev_t * indev = lv_indev_get_act();
        if (indev) {
            lv_point_t pt;
            lv_indev_get_point(indev, &pt);
            if (code == LV_EVENT_PRESSED) shield_start_x = (int16_t)pt.x;
            int dx = abs((int)pt.x - (int)shield_start_x);
            if (shield_bar) {
                int pct = (dx * 100) / 200;
                if (pct > 100) pct = 100;
                lv_bar_set_value(shield_bar, pct, LV_ANIM_OFF);
            }
            kin_shield_feed_touch(true, (int16_t)pt.x, (int16_t)pt.y);
        }
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        shield_pressing     = false;
        shield_start_x      = -1;
        shield_reveal_until = now + 2500U;
        if (shield_bar) lv_bar_set_value(shield_bar, 0, LV_ANIM_OFF);
        kin_shield_feed_touch(false, 0, 0);
    }
}

static void sync_shield_overlay() {
    bool show = kin_touch_shield_active && (alert_overlay == NULL) && (optic_overlay == NULL);

    if (!show) {
        if (shield_overlay != NULL) {
            lv_obj_del(shield_overlay);
            shield_overlay  = NULL;
            shield_ui_box   = NULL;
            shield_bar      = NULL;
            shield_start_x  = -1;
            shield_revealed = false;
            shield_pressing = false;
        }
        return;
    }

    if (shield_overlay == NULL) {
        shield_overlay = lv_obj_create(lv_layer_top());
        lv_obj_set_size(shield_overlay, LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_bg_color(shield_overlay, lv_color_hex(T_BLACK), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(shield_overlay, 0, LV_PART_MAIN);
        lv_obj_set_style_border_width(shield_overlay, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(shield_overlay, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(shield_overlay, 0, LV_PART_MAIN);
        lv_obj_clear_flag(shield_overlay, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(shield_overlay, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(shield_overlay, shield_touch_cb, LV_EVENT_ALL, NULL);

        shield_ui_box = lv_obj_create(shield_overlay);
        lv_obj_set_size(shield_ui_box, 340, 176);
        lv_obj_center(shield_ui_box);
        lv_obj_set_style_bg_color(shield_ui_box, lv_color_hex(0x070C10), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(shield_ui_box, 240, LV_PART_MAIN);
        lv_obj_set_style_border_color(shield_ui_box, lv_color_hex(T_YELLOW), LV_PART_MAIN);
        lv_obj_set_style_border_width(shield_ui_box, 2, LV_PART_MAIN);
        lv_obj_set_style_radius(shield_ui_box, 0, LV_PART_MAIN);
        lv_obj_clear_flag(shield_ui_box, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_clear_flag(shield_ui_box, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t * l1 = lv_label_create(shield_ui_box);
        lv_label_set_text(l1, "PANTALLA PROTEGIDA");
        lv_obj_set_style_text_color(l1, lv_color_hex(T_YELLOW), LV_PART_MAIN);
        lv_obj_set_style_text_font(l1, &lv_font_montserrat_16, LV_PART_MAIN);
        lv_obj_align(l1, LV_ALIGN_TOP_MID, 0, 16);

        lv_obj_t * l2 = lv_label_create(shield_ui_box);
        lv_label_set_text(l2, "DESLIZAR PARA DESBLOQUEAR >>>");
        lv_obj_set_style_text_color(l2, lv_color_hex(T_LIME), LV_PART_MAIN);
        lv_obj_set_style_text_font(l2, &lv_font_montserrat_14, LV_PART_MAIN);
        lv_obj_align(l2, LV_ALIGN_CENTER, 0, -6);

        shield_bar = lv_bar_create(shield_ui_box);
        lv_obj_set_size(shield_bar, 286, 18);
        lv_obj_align(shield_bar, LV_ALIGN_CENTER, 0, 26);
        lv_bar_set_range(shield_bar, 0, 100);
        lv_bar_set_value(shield_bar, 0, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(shield_bar, lv_color_hex(T_BLACK), LV_PART_MAIN);
        lv_obj_set_style_border_color(shield_bar, lv_color_hex(T_LIME), LV_PART_MAIN);
        lv_obj_set_style_border_width(shield_bar, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(shield_bar, 0, LV_PART_MAIN);
        lv_obj_set_style_bg_color(shield_bar, lv_color_hex(T_LIME), LV_PART_INDICATOR);
        lv_obj_set_style_radius(shield_bar, 0, LV_PART_INDICATOR);
        lv_obj_clear_flag(shield_bar, LV_OBJ_FLAG_CLICKABLE);

        lv_obj_t * l3 = lv_label_create(shield_ui_box);
        lv_label_set_text(l3, "O GIRA LA MUNECA PARA LEER");
        lv_obj_set_style_text_color(l3, lv_color_hex(T_MUTED), LV_PART_MAIN);
        lv_obj_set_style_text_font(l3, &lv_font_montserrat_12, LV_PART_MAIN);
        lv_obj_align(l3, LV_ALIGN_BOTTOM_MID, 0, -10);

        set_shield_visuals(false);
    }

    uint32_t now = millis();
    if (kin_shield_reveal_req) {
        kin_shield_reveal_req = false;
        shield_reveal_until   = now + 3500U;
        set_shield_visuals(true);
    }

    if (shield_revealed && !shield_pressing && now >= shield_reveal_until) {
        set_shield_visuals(false);
    }
}

// =====================================================================
// SUB-HERRAMIENTA 1: NIVEL 2 EJES
// =====================================================================
static void clino_zero_cb(lv_event_t * e)  { (void)e; req_haptic_flash = true; kin_clinometer_zero(); }
static void clino_clear_cb(lv_event_t * e) { (void)e; req_haptic_flash = true; kin_clinometer_clear_zero(); }

static void open_clinometer_tool() {
    if (scr_tools_sub == NULL) {
        scr_tools_sub = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(scr_tools_sub, lv_color_hex(T_BLACK), LV_PART_MAIN);
        lv_obj_clear_flag(scr_tools_sub, LV_OBJ_FLAG_SCROLLABLE);
    }
    lv_obj_clean(scr_tools_sub);
    active_tool = TOOL_CLINO;

    t_header(scr_tools_sub, "NIVEL 2 EJES", T_LIME);

    lv_obj_t * box = lv_obj_create(scr_tools_sub);
    lv_obj_set_size(box, 212, 212);
    lv_obj_set_pos(box, 99, 64);
    lv_obj_set_style_bg_color(box, lv_color_hex(T_PANEL), LV_PART_MAIN);
    lv_obj_set_style_border_color(box, lv_color_hex(T_CHROME), LV_PART_MAIN);
    lv_obj_set_style_border_width(box, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(box, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(box, 0, LV_PART_MAIN);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    t_rule(box, 0, 104, 208, 1, T_CHROME);
    t_rule(box, 104, 0, 1, 208, T_CHROME);

    lv_obj_t * dead = lv_obj_create(box);
    lv_obj_set_size(dead, 28, 28);
    lv_obj_center(dead);
    lv_obj_set_style_bg_opa(dead, 0, LV_PART_MAIN);
    lv_obj_set_style_border_color(dead, lv_color_hex(T_LIME_DM), LV_PART_MAIN);
    lv_obj_set_style_border_width(dead, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(dead, 0, LV_PART_MAIN);

    clino_dot = lv_obj_create(box);
    lv_obj_set_size(clino_dot, 16, 16);
    lv_obj_set_pos(clino_dot, 96, 96);
    lv_obj_set_style_bg_color(clino_dot, lv_color_hex(T_LIME), LV_PART_MAIN);
    lv_obj_set_style_border_width(clino_dot, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(clino_dot, 0, LV_PART_MAIN);

    clino_lbl_p = lv_label_create(scr_tools_sub);
    lv_label_set_text(clino_lbl_p, "FRENTE: +0.0");
    lv_obj_set_style_text_color(clino_lbl_p, lv_color_hex(T_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(clino_lbl_p, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_pos(clino_lbl_p, 26, 294);

    clino_lbl_r = lv_label_create(scr_tools_sub);
    lv_label_set_text(clino_lbl_r, "LADO:   +0.0");
    lv_obj_set_style_text_color(clino_lbl_r, lv_color_hex(T_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(clino_lbl_r, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_pos(clino_lbl_r, 26, 324);

    clino_lbl_st = lv_label_create(scr_tools_sub);
    lv_label_set_text(clino_lbl_st, "NIVELADO");
    lv_obj_set_style_text_color(clino_lbl_st, lv_color_hex(T_LIME), LV_PART_MAIN);
    lv_obj_set_style_text_font(clino_lbl_st, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(clino_lbl_st, LV_ALIGN_TOP_RIGHT, -26, 308);

    t_btn(scr_tools_sub,  24, 368, 174, 44, "FIJAR 0.0", T_LIME,   true,  clino_zero_cb);
    t_btn(scr_tools_sub, 212, 368, 174, 44, "REINICIAR", T_CYAN,   false, clino_clear_cb);
    t_btn(scr_tools_sub, 105, 426, 200, 42, "< VOLVER",  T_CHROME, false, sub_back_cb);

    lv_scr_load(scr_tools_sub);
}

// =====================================================================
// SUB-HERRAMIENTA 2: IMPACTO PEAK-G (200Hz)
// =====================================================================
static void pg_reset_cb(lv_event_t * e) { (void)e; req_haptic_flash = true; kin_peakg_reset(); }

static void open_peakg_tool() {
    if (scr_tools_sub == NULL) {
        scr_tools_sub = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(scr_tools_sub, lv_color_hex(T_BLACK), LV_PART_MAIN);
        lv_obj_clear_flag(scr_tools_sub, LV_OBJ_FLAG_SCROLLABLE);
    }
    lv_obj_clean(scr_tools_sub);
    active_tool = TOOL_PEAKG;
    kin_set_peakg_mode(true);

    t_header(scr_tools_sub, "IMPACTO PEAK-G", T_YELLOW);

    pg_lbl_peak = lv_label_create(scr_tools_sub);
    lv_label_set_text(pg_lbl_peak, "PICO: 0.00 G [Z]");
    lv_obj_set_style_text_color(pg_lbl_peak, lv_color_hex(T_YELLOW), LV_PART_MAIN);
    lv_obj_set_style_text_font(pg_lbl_peak, &lv_font_montserrat_28, LV_PART_MAIN);
    lv_obj_align(pg_lbl_peak, LV_ALIGN_TOP_MID, 0, 64);

    pg_lbl_live = lv_label_create(scr_tools_sub);
    lv_label_set_text(pg_lbl_live, "ACTUAL: 0.00 G  |  200 Hz");
    lv_obj_set_style_text_color(pg_lbl_live, lv_color_hex(T_CYAN), LV_PART_MAIN);
    lv_obj_set_style_text_font(pg_lbl_live, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(pg_lbl_live, LV_ALIGN_TOP_MID, 0, 104);

    pg_badge_clip = lv_obj_create(scr_tools_sub);
    lv_obj_set_size(pg_badge_clip, 176, 24);
    lv_obj_align(pg_badge_clip, LV_ALIGN_TOP_MID, 0, 128);
    lv_obj_set_style_bg_color(pg_badge_clip, lv_color_hex(T_RED), LV_PART_MAIN);
    lv_obj_set_style_border_width(pg_badge_clip, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(pg_badge_clip, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(pg_badge_clip, 0, LV_PART_MAIN);
    lv_obj_t * lc = lv_label_create(pg_badge_clip);
    lv_label_set_text(lc, "LIMITE +-8G ALCANZADO");
    lv_obj_set_style_text_color(lc, lv_color_hex(T_BLACK), LV_PART_MAIN);
    lv_obj_set_style_text_font(lc, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_center(lc);
    lv_obj_add_flag(pg_badge_clip, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t * scope = lv_obj_create(scr_tools_sub);
    lv_obj_set_size(scope, 366, 176);
    lv_obj_set_pos(scope, 22, 160);
    lv_obj_set_style_bg_color(scope, lv_color_hex(T_PANEL), LV_PART_MAIN);
    lv_obj_set_style_border_color(scope, lv_color_hex(T_CHROME), LV_PART_MAIN);
    lv_obj_set_style_border_width(scope, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(scope, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scope, 0, LV_PART_MAIN);
    lv_obj_clear_flag(scope, LV_OBJ_FLAG_SCROLLABLE);

    t_rule(scope, 0, 44,  364, 1, T_CHROME, 90);
    t_rule(scope, 0, 88,  364, 1, T_CHROME, 90);
    t_rule(scope, 0, 132, 364, 1, T_CHROME, 90);

    for (int i = 0; i < PG_BARS; i++) {
        pg_bars[i] = lv_obj_create(scope);
        lv_obj_set_size(pg_bars[i], 8, 2);
        lv_obj_set_pos(pg_bars[i], 6 + (i * 11), 170);
        lv_obj_set_style_bg_color(pg_bars[i], lv_color_hex(T_LIME), LV_PART_MAIN);
        lv_obj_set_style_border_width(pg_bars[i], 0, LV_PART_MAIN);
        lv_obj_set_style_radius(pg_bars[i], 0, LV_PART_MAIN);
    }

    t_btn(scr_tools_sub,  30, 354, 350, 48, "REINICIAR PICO", T_YELLOW, true,  pg_reset_cb);
    t_btn(scr_tools_sub, 105, 422, 200, 42, "< VOLVER",       T_CHROME, false, sub_back_cb);

    lv_scr_load(scr_tools_sub);
}

// =====================================================================
// SUB-HERRAMIENTA 3: METRONOMO HAPTICO Y BALIZA SONORA
// =====================================================================
static void met_dn_cb(lv_event_t * e)     { (void)e; req_haptic_flash = true; if (met_bpm > 40)  met_bpm -= 5; }
static void met_up_cb(lv_event_t * e)     { (void)e; req_haptic_flash = true; if (met_bpm < 200) met_bpm += 5; }
static void met_toggle_cb(lv_event_t * e) { (void)e; req_haptic_flash = true; met_running = !met_running; met_last_ms = millis(); }
static void met_beacon_cb(lv_event_t * e) { (void)e; req_haptic_flash = true; manual_beacon = true; }

static void open_metronome_tool() {
    if (scr_tools_sub == NULL) {
        scr_tools_sub = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(scr_tools_sub, lv_color_hex(T_BLACK), LV_PART_MAIN);
        lv_obj_clear_flag(scr_tools_sub, LV_OBJ_FLAG_SCROLLABLE);
    }
    lv_obj_clean(scr_tools_sub);
    active_tool = TOOL_METRONOME;

    t_header(scr_tools_sub, "METRONOMO Y BALIZA", T_CYAN);

    met_pulse_box = lv_obj_create(scr_tools_sub);
    lv_obj_set_size(met_pulse_box, 140, 20);
    lv_obj_align(met_pulse_box, LV_ALIGN_TOP_MID, 0, 74);
    lv_obj_set_style_bg_color(met_pulse_box, lv_color_hex(T_LIME_DM), LV_PART_MAIN);
    lv_obj_set_style_border_width(met_pulse_box, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(met_pulse_box, 0, LV_PART_MAIN);

    met_lbl_bpm = lv_label_create(scr_tools_sub);
    lv_label_set_text(met_lbl_bpm, "100 BPM");
    lv_obj_set_style_text_color(met_lbl_bpm, lv_color_hex(T_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(met_lbl_bpm, &lv_font_montserrat_28, LV_PART_MAIN);
    lv_obj_align(met_lbl_bpm, LV_ALIGN_TOP_MID, 0, 114);

    met_lbl_state = lv_label_create(scr_tools_sub);
    lv_label_set_text(met_lbl_state, "DETENIDO");
    lv_obj_set_style_text_color(met_lbl_state, lv_color_hex(T_MUTED), LV_PART_MAIN);
    lv_obj_set_style_text_font(met_lbl_state, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(met_lbl_state, LV_ALIGN_TOP_MID, 0, 154);

    t_btn(scr_tools_sub,  24, 194,  90, 52, "-5",        T_CYAN, false, met_dn_cb);
    t_btn(scr_tools_sub, 124, 194, 162, 52, "INICIAR",   T_LIME, true,  met_toggle_cb);
    t_btn(scr_tools_sub, 296, 194,  90, 52, "+5",        T_CYAN, false, met_up_cb);

    t_rule(scr_tools_sub, 24, 272, 362, 1, T_CHROME);

    t_btn(scr_tools_sub,  24, 296, 362, 62, "DISPARAR BALIZA SOS", T_RED, true, met_beacon_cb);
    t_btn(scr_tools_sub, 105, 420, 200, 44, "< VOLVER", T_CHROME, false, sub_back_cb);

    lv_scr_load(scr_tools_sub);
}

// =====================================================================
// MENU PRINCIPAL: HERRAMIENTAS (CUADRICULA 2x2 LIMPIA)
// =====================================================================
static void open_optic_cb(lv_event_t * e) { (void)e; req_haptic_flash = true; tools_launch_optic(OPTIC_WHITE); }
static void open_clino_cb(lv_event_t * e) { req_haptic_flash = true; ui_morph_open((lv_obj_t*)lv_event_get_target(e), lv_color_hex(T_LIME), open_clinometer_tool); }
static void open_peakg_cb(lv_event_t * e) { req_haptic_flash = true; ui_morph_open((lv_obj_t*)lv_event_get_target(e), lv_color_hex(T_CYAN), open_peakg_tool); }
static void open_met_cb(lv_event_t * e)   { req_haptic_flash = true; ui_morph_open((lv_obj_t*)lv_event_get_target(e), lv_color_hex(T_RED),  open_metronome_tool); }

static void build_tools_menu() {
    scr_tools_menu = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_tools_menu, lv_color_hex(T_BLACK), LV_PART_MAIN);
    lv_obj_clear_flag(scr_tools_menu, LV_OBJ_FLAG_SCROLLABLE);

    t_header(scr_tools_menu, "HERRAMIENTAS", T_YELLOW);

    t_card(scr_tools_menu,  16,  78, 184, 118, "LINTERNA",  "Luz / Estrobo / SOS", T_YELLOW, open_optic_cb);
    t_card(scr_tools_menu, 210,  78, 184, 118, "NIVEL",     "Clinometro 2 ejes",   T_LIME,   open_clino_cb);

    t_card(scr_tools_menu,  16, 210, 184, 118, "IMPACTO G", "Pico maximo 200Hz",   T_CYAN,   open_peakg_cb);
    t_card(scr_tools_menu, 210, 210, 184, 118, "METRONOMO", "Pulso y baliza SOS",  T_RED,    open_met_cb);

    t_btn(scr_tools_menu, 105, 414, 200, 46, "< VOLVER", T_LIME, true, menu_back_cb);
}

void init_tools_engine() {
    active_tool     = TOOL_NONE;
    met_running     = false;
    manual_beacon   = false;
    beacon_audio_on = false;
}

void open_tools_menu() {
    if (scr_tools_menu == NULL) build_tools_menu();
    lv_scr_load(scr_tools_menu);
}

bool tools_back_router() {
    if (shield_overlay != NULL) {
        if (shield_revealed) {
            kin_shield_unlock(true);
            sync_shield_overlay();
            return true;
        }
        kin_shield_unlock(false);
        sync_shield_overlay();
    }

    if (alert_overlay != NULL) {
        alert_abort_cb(NULL);
        return true;
    }

    if (optic_overlay != NULL) {
        tools_close_optic();
        return true;
    }

    if (scr_tools_sub != NULL && lv_scr_act() == scr_tools_sub) {
        leave_sub_tool();
        return true;
    }

    if (scr_tools_menu != NULL && lv_scr_act() == scr_tools_menu) {
        if (scr_selector != NULL) {
            lv_scr_load(scr_selector);
            ui_morph_play_close();
        }
        return true;
    }

    return false;
}

bool tools_is_optic_active() { return optic_overlay != NULL; }
bool tools_is_alert_active() { return alert_overlay != NULL; }

bool tools_is_measuring_active() {
    if (scr_tools_sub != NULL && lv_scr_act() == scr_tools_sub) {
        if (active_tool == TOOL_CLINO || active_tool == TOOL_PEAKG) return true;
        if (active_tool == TOOL_METRONOME && met_running) return true;
    }
    return false;
}

void tools_ui_tick() {
    uint32_t now = millis();

    sync_alert_overlay();
    sync_shield_overlay();

    if (optic_overlay != NULL) {
        if (optic_mode == OPTIC_STROBE) {
            if (now - optic_anim_ts >= 75) {
                optic_anim_ts   = now;
                optic_strobe_on = !optic_strobe_on;
                lv_obj_set_style_bg_color(optic_overlay, lv_color_hex(optic_strobe_on ? 0xFFFFFF : T_BLACK), LV_PART_MAIN);
            }
        } else if (optic_mode == OPTIC_SOS) {
            static const uint16_t sos_dur[18] = {
                160,160, 160,160, 160,420,
                480,160, 480,160, 480,420,
                160,160, 160,160, 160,1100
            };
            if (now - optic_anim_ts >= sos_dur[sos_step]) {
                optic_anim_ts = now;
                sos_step      = (uint8_t)((sos_step + 1) % 18);
                bool lit      = (sos_step % 2 == 0);
                lv_obj_set_style_bg_color(optic_overlay, lv_color_hex(lit ? 0xFFFFFF : T_BLACK), LV_PART_MAIN);
            }
        }
    }

    if (scr_tools_sub == NULL || lv_scr_act() != scr_tools_sub) return;

    if (active_tool == TOOL_CLINO) {
        float p = kin_pitch_deg, r = kin_roll_deg;
        int dx  = (int)t_clampf((r / 45.0f) * 92.0f, -92.0f, 92.0f);
        int dy  = (int)t_clampf((p / 45.0f) * 92.0f, -92.0f, 92.0f);
        bool level = (fabsf(p) <= 1.5f && fabsf(r) <= 1.5f);

        if (clino_dot) {
            lv_obj_set_pos(clino_dot, 96 + dx, 96 + dy);
            lv_obj_set_style_bg_color(clino_dot, lv_color_hex(level ? T_LIME : T_YELLOW), LV_PART_MAIN);
        }

        static uint32_t c_ts = 0;
        if (now - c_ts >= 60) {
            c_ts = now;
            char pb[24], rb[24];
            snprintf(pb, sizeof(pb), "FRENTE: %+5.1f", p);
            snprintf(rb, sizeof(rb), "LADO:   %+5.1f", r);
            if (clino_lbl_p)  lv_label_set_text(clino_lbl_p, pb);
            if (clino_lbl_r)  lv_label_set_text(clino_lbl_r, rb);
            if (clino_lbl_st) {
                lv_label_set_text(clino_lbl_st, level ? "NIVELADO" : "INCLINADO");
                lv_obj_set_style_text_color(clino_lbl_st, lv_color_hex(level ? T_LIME : T_YELLOW), LV_PART_MAIN);
            }
        }
    } else if (active_tool == TOOL_PEAKG) {
        static uint32_t p_ts = 0;
        if (now - p_ts >= 40) {
            p_ts = now;
            char b1[32], b2[40];
            snprintf(b1, sizeof(b1), "PICO: %.2f G [%c]", kin_peak_g, kin_peak_axis);
            snprintf(b2, sizeof(b2), "ACTUAL: %.2f G  |  200 Hz", kin_live_g);
            if (pg_lbl_peak) lv_label_set_text(pg_lbl_peak, b1);
            if (pg_lbl_live) lv_label_set_text(pg_lbl_live, b2);
            if (pg_badge_clip) {
                if (kin_peak_clipped) lv_obj_clear_flag(pg_badge_clip, LV_OBJ_FLAG_HIDDEN);
                else                  lv_obj_add_flag(pg_badge_clip, LV_OBJ_FLAG_HIDDEN);
            }

            uint8_t head = kin_g_hist_head;
            for (int i = 0; i < PG_BARS; i++) {
                if (!pg_bars[i]) continue;
                int idx = ((int)head - PG_BARS + i + KIN_G_HIST_LEN) % KIN_G_HIST_LEN;
                float g = kin_g_history[idx];
                int h   = (int)t_clampf((g / 6.0f) * 166.0f, 2.0f, 168.0f);
                uint32_t col = (g >= 4.0f) ? T_RED : ((g >= 2.0f) ? T_YELLOW : T_LIME);
                lv_obj_set_size(pg_bars[i], 8, h);
                lv_obj_set_y(pg_bars[i], 172 - h);
                lv_obj_set_style_bg_color(pg_bars[i], lv_color_hex(col), LV_PART_MAIN);
            }
        }
    } else if (active_tool == TOOL_METRONOME) {
        if (met_running) {
            uint32_t period = (uint32_t)(60000 / met_bpm);
            if (now - met_last_ms >= period) {
                met_last_ms      = now;
                req_haptic_flash = true;
            }
            bool flash = (now - met_last_ms < 85);
            if (met_pulse_box) lv_obj_set_style_bg_color(met_pulse_box, lv_color_hex(flash ? T_LIME : T_LIME_DM), LV_PART_MAIN);
        } else if (met_pulse_box) {
            lv_obj_set_style_bg_color(met_pulse_box, lv_color_hex(T_CHROME), LV_PART_MAIN);
        }

        static uint32_t m_ts = 0;
        if (now - m_ts >= 100) {
            m_ts = now;
            char mb[20];
            snprintf(mb, sizeof(mb), "%d BPM", met_bpm);
            if (met_lbl_bpm)   lv_label_set_text(met_lbl_bpm, mb);
            if (met_lbl_state) lv_label_set_text(met_lbl_state, met_running ? "ACTIVO" : "DETENIDO");
        }
    }
}