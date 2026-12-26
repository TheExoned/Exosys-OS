// =====================================================================
// KERNEL MAESTRO - EXOSYS OS // SALA DE CONTROL PANORAMICA (410x502)
// =====================================================================
#include <Arduino.h>
#include "PowerEngine.h"
#include "TimeEngine.h"
#include "KinEngine.h"
#include "ToolsEngine.h"
#include "BackgroundEngine.h"
#include "ExoBoyEngine.h"
#include <LilyGoLib.h>
#include <LV_Helper.h>
#include <SPI.h>
#include <SdFat.h>
#include "esp_heap_caps.h"
#include <TinyGPS++.h>
#include "NetworkEngine.h"
#include <math.h>
#include <Preferences.h>
#include "UiMorph.h"

// --- DECLARACIONES EXTERNAS PARA SETTINGS Y TTW ---
extern void init_settings_screens();
extern bool settings_back_router();
extern lv_obj_t * scr_settings_main;
extern lv_obj_t * scr_settings_clock;
extern lv_obj_t * scr_screensaver;
extern lv_obj_t * scr_vision_menu;
extern volatile uint8_t ttw_mode;
extern volatile bool hub_auto_saver;
extern bool is_alarm_active();

// PROPIEDAD ABSOLUTA DEL HARDWARE
SemaphoreHandle_t lvgl_mutex = NULL;
SemaphoreHandle_t i2c_mutex  = NULL;
SdFs sd;
HardwareSerial GPSSerial(1);
TinyGPSPlus gps;

// PUNTEROS GRAFICOS GLOBALES
lv_obj_t * map_screen_ptr = NULL;
lv_obj_t * scr_selector   = NULL;

// PALETA JERARQUICA AMOLED (80% SILENCIO / ACENTOS FUNCIONALES)
static constexpr uint32_t COL_BLACK   = 0x000000;
static constexpr uint32_t COL_CHROME  = 0x1E2E24; // Bordes estructurales silenciosos
static constexpr uint32_t COL_MUTED   = 0x678270; // Etiquetas secundarias limpias
static constexpr uint32_t COL_LIME    = 0x5BFF1A; // Fosforo maestro
static constexpr uint32_t COL_CYAN    = 0x38E8FF; // Acento secundario (Carga / BLE / RF)
static constexpr uint32_t COL_YELLOW  = 0xF2FF00; // Precaucion / Campo
static constexpr uint32_t COL_RED     = 0xFF2424; // Alerta critica / Dead-Man / LoRa TX
static constexpr uint32_t COL_WHITE   = 0xEBFFE4; // Blanco fosforo crudo

// RELOJ CENTRADO SUPERIOR (CLICABLE -> AJUSTES DE RELOJ)
static lv_obj_t * lbl_hub_clock = NULL;
static lv_obj_t * lbl_hub_sub   = NULL;
static lv_obj_t * tag_time_src  = NULL;
static lv_obj_t * lbl_time_src  = NULL;

// STRIP HORIZONTAL DE RADIOS (0=BLE, 1=WIFI, 2=LORA, 3=AP)
static lv_obj_t * btn_rad[4] = {NULL, NULL, NULL, NULL};
static const char * rad_names[4] = {"BLE", "WIFI", "LORA", "AP"};
static const uint32_t rad_colors[4] = {COL_CYAN, COL_LIME, COL_RED, COL_YELLOW};
static bool ap_blink_phase = false;

// SLIDER UNICO DE BRILLO (BRT)
static lv_obj_t * slider_batt  = NULL;
static lv_obj_t * lbl_batt_val = NULL;

// ESTADO CONTEXTUAL DE LA SALA DE CONTROL EXOBOY
enum RunnerContext : uint8_t {
    CTX_AUTO = 0, // Estado automatico (actividad + salud)
    CTX_ODO  = 1, // Odometro / GNSS
    CTX_PMU  = 2, // Inspeccion energetica / Osciloscopio
    CTX_RF   = 3  // Inspeccion de enlaces RF
};
static RunnerContext runner_ctx    = CTX_AUTO;
static uint32_t      runner_ctx_ts = 0;

// SALA DE CONTROL PANORAMICA (386x182, CANVAS 372x160)
static lv_obj_t * w_kin         = NULL;
static lv_obj_t * eb_canvas     = NULL;
static lv_obj_t * w_kin_br[4]   = {NULL, NULL, NULL, NULL};
static lv_obj_t * lbl_k_tag     = NULL;
static lv_obj_t * lbl_kin_data  = NULL;
static lv_obj_t * lbl_kin_steps = NULL;
static int        last_tap_lx   = 186;
static int        last_tap_ly   = 80;

// Simbolos compartidos con ToolsEngine y ExoBoyEngine
float current_soc_temp         = 35.0f;
bool  thermal_throttle_active  = false;
volatile bool req_haptic_flash = false;

int hub_get_master_brightness() {
    return (slider_batt != NULL) ? (int)lv_slider_get_value(slider_batt) : 255;
}

extern void init_carto_engine();
extern void build_ui();
extern void carto_loop_handler();
extern bool hardware_back_router();
extern void actualizar_marcador_gps();

struct ModuleData {
    const char* title;
    const char* description;
    void (*exec_cb)();
    int id;
};

void run_carto_module()   { lv_scr_load(map_screen_ptr); }
void run_net_hub_module() {
    if (scr_settings_main == NULL) init_settings_screens();
    lv_scr_load(net_screen_ptr);
}
void run_tools_module()   { open_tools_menu(); }

ModuleData mod_carto   = {"CARTOGRAFIA", "", run_carto_module,   1};
ModuleData mod_net_hub = {"REDES RF",    "", run_net_hub_module, 2};
ModuleData mod_campo   = {"CAMPO",       "", run_tools_module,   4};

// =====================================================================
// CALLBACKS INTERACTIVOS DEL HUB Y SALA DE CONTROL
// =====================================================================
static void set_runner_context(RunnerContext ctx) {
    runner_ctx       = ctx;
    runner_ctx_ts    = millis();
    req_haptic_flash = true;
}

static void open_clock_settings_cb() {
    if (scr_settings_clock == NULL) init_settings_screens();
    lv_scr_load(scr_settings_clock);
}

static void hub_clock_click_cb(lv_event_t * e) {
    lv_obj_t * box = (lv_obj_t *)lv_event_get_target(e);
    req_haptic_flash = true;
    ui_morph_open(box, lv_color_hex(COL_LIME), open_clock_settings_cb);
}

static void capture_room_touch_coords() {
    lv_indev_t * indev = lv_indev_active();
    if (!indev) return;
    lv_point_t pt;
    lv_indev_get_point(indev, &pt);

    lv_area_t area;
    if (eb_canvas != NULL) {
        lv_obj_get_coords(eb_canvas, &area);
        last_tap_lx = (int)pt.x - (int)area.x1;
        last_tap_ly = (int)pt.y - (int)area.y1;
    } else if (w_kin != NULL) {
        lv_obj_get_coords(w_kin, &area);
        last_tap_lx = (int)pt.x - (int)area.x1 - 7;
        last_tap_ly = (int)pt.y - (int)area.y1 - 16;
    }
}

static void kin_chamber_cb(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_PRESSED) {
        capture_room_touch_coords();
    } else if (code == LV_EVENT_SHORT_CLICKED) {
        capture_room_touch_coords();
        uint8_t act = exoboy_handle_tap(last_tap_lx, last_tap_ly);
        switch (act) {
            case EXO_ACT_CTX_AUTO: set_runner_context(CTX_AUTO); break;
            case EXO_ACT_CTX_ODO:  set_runner_context(CTX_ODO);  break;
            case EXO_ACT_CTX_PMU:  set_runner_context(CTX_PMU);  break;
            case EXO_ACT_CTX_RF:   set_runner_context(CTX_RF);   break;
            case EXO_ACT_TORCH_ON:
            req_haptic_flash = true;
                tools_launch_optic(OPTIC_WHITE);
                break;
            default:
                req_haptic_flash = true;
                break;
        }
        
    } else if (code == LV_EVENT_LONG_PRESSED) {
        capture_room_touch_coords();
        req_haptic_flash = true;
        if (exoboy_handle_long_press(last_tap_lx, last_tap_ly) == EXO_ACT_OPEN_TOOLS) {
            open_tools_menu();
        }
    }
}


// =====================================================================
// STRIP RF LIMPIO (SIN LADRILLOS SOLIDOS / ALTO CONTRASTE EN AMOLED)
// =====================================================================
static void style_radio_btn(int idx, bool active, uint32_t color_hex, const char* custom_txt) {
    if (btn_rad[idx] == NULL) return;
    lv_obj_t * lbl = lv_obj_get_child(btn_rad[idx], 0);
    lv_obj_t * bar = lv_obj_get_child(btn_rad[idx], 1);
    if (lbl && custom_txt) lv_label_set_text(lbl, custom_txt);

    if (active) {
        lv_obj_set_style_bg_color(btn_rad[idx], lv_color_hex(color_hex), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(btn_rad[idx], 26, LV_PART_MAIN);
        lv_obj_set_style_border_color(btn_rad[idx], lv_color_hex(color_hex), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn_rad[idx], 1, LV_PART_MAIN);
        if (lbl) lv_obj_set_style_text_color(lbl, lv_color_hex(COL_WHITE), LV_PART_MAIN);
        if (bar) {
            lv_obj_set_style_bg_color(bar, lv_color_hex(color_hex), LV_PART_MAIN);
            lv_obj_set_style_bg_opa(bar, 255, LV_PART_MAIN);
        }
    } else {
        lv_obj_set_style_bg_color(btn_rad[idx], lv_color_hex(COL_BLACK), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(btn_rad[idx], 255, LV_PART_MAIN);
        lv_obj_set_style_border_color(btn_rad[idx], lv_color_hex(COL_CHROME), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn_rad[idx], 1, LV_PART_MAIN);
        if (lbl) lv_obj_set_style_text_color(lbl, lv_color_hex(COL_MUTED), LV_PART_MAIN);
        if (bar) {
            lv_obj_set_style_bg_color(bar, lv_color_hex(COL_CHROME), LV_PART_MAIN);
            lv_obj_set_style_bg_opa(bar, 160, LV_PART_MAIN);
        }
    }
}

static void update_radio_matrix_ui() {
    bool ble_on = net_ble_is_enabled();
    bool ble_lk = net_ble_is_linked();
    style_radio_btn(0, ble_on, ble_lk ? COL_LIME : rad_colors[0], ble_lk ? "BLE OK" : "BLE");

    bool wifi_on = net_wifi_is_connected();
    style_radio_btn(1, wifi_on, rad_colors[1], "WIFI");

    bool lora_on = net_lora_is_enabled();
    style_radio_btn(2, lora_on, rad_colors[2], lora_on ? "LORA ON" : "LORA");

    if (wifi_on) {
        bool app_lk = net_hotspot_is_app_linked();
        style_radio_btn(3, true, app_lk ? COL_LIME : rad_colors[3], app_lk ? "AP OK" : "AP ON");
    } else if (hotspot_bg_connecting || wifi_connecting) {
        style_radio_btn(3, ap_blink_phase, rad_colors[3], "LINK..");
    } else if (wifi_connection_failed) {
        uint32_t err_col = ap_blink_phase ? COL_RED : COL_YELLOW;
        style_radio_btn(3, ap_blink_phase, err_col, "SCAN!");
    } else {
        style_radio_btn(3, false, rad_colors[3], "AP");
    }
}

static void radio_btn_event_cb(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    uint8_t idx = (uint8_t)(uintptr_t)lv_event_get_user_data(e);

    if (code == LV_EVENT_SHORT_CLICKED) {
        req_haptic_flash = true;
        set_runner_context(CTX_RF);

        if (idx == 0) {
            net_ble_set_enabled(!net_ble_is_enabled());
        } else if (idx == 1) {
            if (net_wifi_is_connected() || wifi_connecting || hotspot_bg_connecting) {
                net_disconnect_hotspot();
            } else {
                net_open_hotspot_scanner_from_hub();
            }
        } else if (idx == 2) {
            net_lora_set_enabled(!net_lora_is_enabled());
        } else if (idx == 3) {
            if (wifi_connection_failed) {
                net_open_hotspot_scanner_from_hub();
            } else if (net_wifi_is_connected() || wifi_connecting || hotspot_bg_connecting) {
                net_disconnect_hotspot();
            } else {
                char ss[64];
                if (net_has_saved_hotspot(ss, sizeof(ss))) net_connect_saved_hotspot();
                else net_open_hotspot_scanner_from_hub();
            }
        }
        update_radio_matrix_ui();
        exoboy_inspect_station(EXO_ST_RF);
    } else if (code == LV_EVENT_LONG_PRESSED) {
        req_haptic_flash = true;
        if (scr_settings_main == NULL) init_settings_screens();

        if (idx == 0)      net_open_sub_from_hub(scr_settings_bt);
        else if (idx == 1) net_open_hotspot_scanner_from_hub();
        else if (idx == 2) lv_scr_load(net_screen_ptr);
        else if (idx == 3) net_open_sub_from_hub(scr_settings_hotspot);
    }
}

// =====================================================================
// MODULOS DE ACCION (5 BOTONES COMPLETOS, CROMO NEUTRO, INVERSION AL TOCAR)
// =====================================================================
void hub_module_event_cb(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t * btn = (lv_obj_t *)lv_event_get_target(e);
    lv_obj_t * tag = lv_obj_get_child(btn, 0);
    lv_obj_t * lbl = lv_obj_get_child(btn, 1);
    ModuleData * mod = (ModuleData *)lv_event_get_user_data(e);

    if (code == LV_EVENT_PRESSED) {
        lv_color_t accent = lv_obj_get_style_bg_color(tag, LV_PART_MAIN);
        lv_obj_set_style_bg_color(btn, accent, LV_PART_MAIN);
        lv_obj_set_style_border_color(btn, accent, LV_PART_MAIN);
        if (lbl) lv_obj_set_style_text_color(lbl, lv_color_hex(COL_BLACK), LV_PART_MAIN);
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        lv_obj_set_style_bg_color(btn, lv_color_hex(COL_BLACK), LV_PART_MAIN);
        lv_obj_set_style_border_color(btn, lv_color_hex(COL_CHROME), LV_PART_MAIN);
        if (lbl) lv_obj_set_style_text_color(lbl, lv_color_hex(COL_WHITE), LV_PART_MAIN);
    } else if (code == LV_EVENT_LONG_PRESSED) {
        req_haptic_flash = true;
    } else if (code == LV_EVENT_SHORT_CLICKED) {
        req_haptic_flash = true;
        if (mod && mod->exec_cb != NULL) {
            lv_color_t accent = lv_obj_get_style_bg_color(tag, LV_PART_MAIN);
            ui_morph_open(btn, accent, mod->exec_cb);
        }
    }
}

lv_obj_t * create_exoned_btn(lv_obj_t * parent, int x, int y, int w, int h,
                             const char * id_str, const char * text,
                             ModuleData * mod_data, uint32_t accent_hex, bool compact_font) {
    lv_obj_t * btn = lv_obj_create(parent);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_style_bg_color(btn, lv_color_hex(COL_BLACK), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(btn, 255, LV_PART_MAIN);
    lv_obj_set_style_border_color(btn, lv_color_hex(COL_CHROME), LV_PART_MAIN);
    lv_obj_set_style_border_width(btn, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(btn, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(btn, 0, LV_PART_MAIN);
    lv_obj_clear_flag(btn, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t * tag = lv_obj_create(btn);
    lv_obj_set_size(tag, 34, 14);
    lv_obj_set_pos(tag, 0, 0);
    lv_obj_set_style_bg_color(tag, lv_color_hex(accent_hex), LV_PART_MAIN);
    lv_obj_set_style_border_width(tag, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(tag, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(tag, 0, LV_PART_MAIN);
    lv_obj_clear_flag(tag, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(tag, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t * lbl_id = lv_label_create(tag);
    lv_label_set_text(lbl_id, id_str);
    lv_obj_set_style_text_color(lbl_id, lv_color_hex(COL_BLACK), LV_PART_MAIN);
    lv_obj_set_style_text_font(lbl_id, &lv_font_montserrat_10, LV_PART_MAIN);
    lv_obj_center(lbl_id);

    lv_obj_t * lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, lv_color_hex(COL_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(lbl, compact_font ? &lv_font_montserrat_14 : &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_letter_space(lbl, 1, LV_PART_MAIN);
    lv_obj_align(lbl, LV_ALIGN_BOTTOM_LEFT, 8, -6);

    lv_obj_add_flag(btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(btn, 5);
    lv_obj_add_event_cb(btn, hub_module_event_cb, LV_EVENT_ALL, mod_data);

    ui_attach_press_feel(btn);
    return btn;
}

lv_obj_t * create_funnel_slider(lv_obj_t * parent, const char * label_str,
                                int x_left, int total_w, int y_pos,
                                uint32_t color, lv_obj_t ** out_val_lbl) {
    lv_obj_t * lbl = lv_label_create(parent);
    lv_label_set_text(lbl, label_str);
    lv_obj_set_style_text_color(lbl, lv_color_hex(COL_MUTED), LV_PART_MAIN);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_letter_space(lbl, 1, LV_PART_MAIN);
    lv_obj_set_pos(lbl, x_left, y_pos - 1);

    int sl_x = x_left + 40;
    int sl_w = total_w - 88;

    lv_obj_t * slider = lv_slider_create(parent);
    lv_obj_set_size(slider, sl_w, 12);
    lv_obj_set_pos(slider, sl_x, y_pos);

    lv_obj_set_style_bg_color(slider, lv_color_hex(COL_BLACK), LV_PART_MAIN);
    lv_obj_set_style_border_color(slider, lv_color_hex(COL_CHROME), LV_PART_MAIN);
    lv_obj_set_style_border_width(slider, 1, LV_PART_MAIN);
    lv_obj_set_style_radius(slider, 0, LV_PART_MAIN);

    lv_obj_set_style_bg_color(slider, lv_color_hex(color), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(slider, 225, LV_PART_INDICATOR);
    lv_obj_set_style_radius(slider, 0, LV_PART_INDICATOR);

    lv_obj_set_style_bg_color(slider, lv_color_hex(COL_WHITE), LV_PART_KNOB);
    lv_obj_set_style_border_color(slider, lv_color_hex(COL_BLACK), LV_PART_KNOB);
    lv_obj_set_style_border_width(slider, 1, LV_PART_KNOB);
    lv_obj_set_style_pad_hor(slider, 2, LV_PART_KNOB);
    lv_obj_set_style_pad_ver(slider, 4, LV_PART_KNOB);
    lv_obj_set_style_radius(slider, 0, LV_PART_KNOB);

    lv_obj_set_ext_click_area(slider, 14);
    lv_slider_set_value(slider, 50, LV_ANIM_OFF);

    lv_obj_t * val = lv_label_create(parent);
    lv_label_set_text(val, "100%");
    lv_obj_set_style_text_color(val, lv_color_hex(COL_WHITE), LV_PART_MAIN);
    lv_obj_set_style_text_font(val, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_size(val, 44, 16);
    lv_obj_set_style_text_align(val, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    lv_obj_set_pos(val, x_left + total_w - 44, y_pos - 1);
    if (out_val_lbl) *out_val_lbl = val;

    return slider;
}

void global_back_router() {
    extern bool is_alarm_active();
    extern void abort_alarm();
    if (is_alarm_active()) {
        abort_alarm();
        return;
    }

    if (tools_back_router()) return;

    lv_obj_t * current_scr = lv_scr_act();
    if (current_scr == scr_screensaver) return;

    if (current_scr == scr_selector) {
        ui_morph_clear_stack();
        arrancar_motor_exnd(get_current_aw_index());
        lv_scr_load(scr_screensaver);
        ui_morph_play_close();
        return;
    }

    bool handled = false;
    if (scr_vision_menu != NULL && current_scr == scr_vision_menu) {
        lv_scr_load(scr_selector);
        handled = true;
    } else {
        extern bool vision_back_router();
        if      (vision_back_router())   handled = true;
        else if (hardware_back_router()) handled = true;
        else if (network_back_router())  handled = true;
        else if (settings_back_router()) handled = true;
        else {
            lv_scr_load(scr_selector);
            handled = true;
        }
    }

    if (handled && lv_scr_act() != current_scr) {
        ui_morph_play_close();
    }
}


static lv_obj_t * make_rule(lv_obj_t * parent, int x, int y, int w, int h, uint32_t col, lv_opa_t opa = 255) {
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

static volatile bool gpio0_click_pending = false;

#if defined(ESP_PLATFORM) && !defined(SIMULATOR)
static volatile TickType_t gpio0_last_isr_tick = 0;

static void IRAM_ATTR gpio0_isr() {
    TickType_t now = xTaskGetTickCountFromISR();
    if ((now - gpio0_last_isr_tick) >= pdMS_TO_TICKS(250)) {
        gpio0_last_isr_tick = now;
        gpio0_click_pending = true;
    }
}
#endif

// ---------------------------------------------------------------------
// KERNEL SETUP
// ---------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    pinMode(0, INPUT_PULLUP);
#if defined(ESP_PLATFORM) && !defined(SIMULATOR)
    attachInterrupt(digitalPinToInterrupt(0), gpio0_isr, FALLING);
#endif
    instance.setDisplayParams(true, false);

    if (!instance.begin()) { while (1) delay(100); }
    instance.setBrightness(255);
    delay(500);

    GPSSerial.setRxBufferSize(1024);
    GPSSerial.begin(38400, SERIAL_8N1, 44, 43);

    beginLvglHelper(instance);
    lvgl_mutex = xSemaphoreCreateRecursiveMutex();
    i2c_mutex  = xSemaphoreCreateMutex();

    init_pmu();
    init_time_engine();
    init_kin_engine();
    init_tools_engine();

    if (!sd.begin(21, SD_SCK_MHZ(40))) Serial.println("[!] SD Fallo en Overclock a 40MHz.");

    init_carto_engine();
    init_exoboy_engine();



    if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
        build_ui();
        map_screen_ptr = lv_scr_act();
        build_network_ui();

        // =============================================================
        // HUB EN EMBUDO: SALA PANORAMICA + DECK COMPLETO (410x502 AMOLED)
        // =============================================================
        scr_selector = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(scr_selector, lv_color_hex(COL_BLACK), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(scr_selector, 255, LV_PART_MAIN);
        lv_obj_clear_flag(scr_selector, LV_OBJ_FLAG_SCROLLABLE);

        // --- ZONA A (Y=6..62, X=68..342): RELOJ CENTRADO CLICABLE ---
        lv_obj_t * box_clk = lv_obj_create(scr_selector);
        lv_obj_set_size(box_clk, 274, 56);
        lv_obj_set_pos(box_clk, 68, 6);
        lv_obj_set_style_bg_opa(box_clk, 0, LV_PART_MAIN);
        lv_obj_set_style_border_width(box_clk, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(box_clk, 0, LV_PART_MAIN);
        lv_obj_clear_flag(box_clk, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(box_clk, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(box_clk, hub_clock_click_cb, LV_EVENT_CLICKED, NULL);

        make_rule(box_clk, 38, 0, 198, 2, COL_LIME);

        lbl_hub_clock = lv_label_create(box_clk);
        lv_label_set_text(lbl_hub_clock, "00:00:00");
        lv_obj_set_style_text_color(lbl_hub_clock, lv_color_hex(COL_WHITE), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_hub_clock, &lv_font_montserrat_28, LV_PART_MAIN);
        lv_obj_set_style_text_letter_space(lbl_hub_clock, 2, LV_PART_MAIN);
        lv_obj_align(lbl_hub_clock, LV_ALIGN_TOP_MID, 0, 4);

        make_rule(box_clk, 24, 36, 226, 1, COL_CHROME);

        tag_time_src = lv_obj_create(box_clk);
        lv_obj_set_size(tag_time_src, 44, 15);
        lv_obj_set_pos(tag_time_src, 66, 40);
        lv_obj_set_style_bg_color(tag_time_src, lv_color_hex(COL_CHROME), LV_PART_MAIN);
        lv_obj_set_style_border_width(tag_time_src, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(tag_time_src, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(tag_time_src, 0, LV_PART_MAIN);
        lv_obj_clear_flag(tag_time_src, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_clear_flag(tag_time_src, LV_OBJ_FLAG_SCROLLABLE);

        lbl_time_src = lv_label_create(tag_time_src);
        lv_label_set_text(lbl_time_src, "RTC");
        lv_obj_set_style_text_color(lbl_time_src, lv_color_hex(COL_WHITE), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_time_src, &lv_font_montserrat_10, LV_PART_MAIN);
        lv_obj_center(lbl_time_src);

        lbl_hub_sub = lv_label_create(box_clk);
        lv_label_set_text(lbl_hub_sub, "SATS:00");
        lv_obj_set_style_text_color(lbl_hub_sub, lv_color_hex(COL_MUTED), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_hub_sub, &lv_font_montserrat_12, LV_PART_MAIN);
        lv_obj_set_style_text_letter_space(lbl_hub_sub, 1, LV_PART_MAIN);
        lv_obj_set_pos(lbl_hub_sub, 120, 41);

        // --- ZONA B (X=12..398, Y=66..288): SALA PANORAMICA AMPLIADA (386x222) ---
        w_kin = lv_obj_create(scr_selector);
        lv_obj_set_size(w_kin, 386, 222);
        lv_obj_set_pos(w_kin, 12, 66);
        lv_obj_set_style_bg_color(w_kin, lv_color_hex(COL_BLACK), LV_PART_MAIN);
        lv_obj_set_style_border_width(w_kin, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(w_kin, 0, LV_PART_MAIN);
        lv_obj_clear_flag(w_kin, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(w_kin, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(w_kin, kin_chamber_cb, LV_EVENT_ALL, NULL);

        lv_align_t br_align[4] = {LV_ALIGN_TOP_LEFT, LV_ALIGN_TOP_RIGHT, LV_ALIGN_BOTTOM_LEFT, LV_ALIGN_BOTTOM_RIGHT};
        lv_border_side_t br_side[4] = {
            (lv_border_side_t)(LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_LEFT),
            (lv_border_side_t)(LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_RIGHT),
            (lv_border_side_t)(LV_BORDER_SIDE_BOTTOM | LV_BORDER_SIDE_LEFT),
            (lv_border_side_t)(LV_BORDER_SIDE_BOTTOM | LV_BORDER_SIDE_RIGHT)
        };
        for (int i = 0; i < 4; i++) {
            w_kin_br[i] = lv_obj_create(w_kin);
            lv_obj_set_size(w_kin_br[i], 10, 10);
            lv_obj_align(w_kin_br[i], br_align[i], 0, 0);
            lv_obj_set_style_bg_opa(w_kin_br[i], 0, LV_PART_MAIN);
            lv_obj_set_style_border_color(w_kin_br[i], lv_color_hex(COL_CHROME), LV_PART_MAIN);
            lv_obj_set_style_border_width(w_kin_br[i], 2, LV_PART_MAIN);
            lv_obj_set_style_border_side(w_kin_br[i], br_side[i], LV_PART_MAIN);
            lv_obj_set_style_radius(w_kin_br[i], 0, LV_PART_MAIN);
            lv_obj_clear_flag(w_kin_br[i], LV_OBJ_FLAG_CLICKABLE);
        }

        // Adjunta el framebuffer panoramico 372x200 de ExoBoy (pos 7, 16)
        eb_canvas = exoboy_attach_widget(w_kin);

        lbl_k_tag = lv_label_create(w_kin);
        lv_label_set_text(lbl_k_tag, "QUIETO");
        lv_obj_set_style_text_color(lbl_k_tag, lv_color_hex(COL_MUTED), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_k_tag, &lv_font_montserrat_10, LV_PART_MAIN);
        lv_obj_set_pos(lbl_k_tag, 13, 2);
        lv_obj_clear_flag(lbl_k_tag, LV_OBJ_FLAG_CLICKABLE);

        lbl_kin_data = lv_label_create(w_kin);
        lv_label_set_text(lbl_kin_data, "TODO EN ORDEN");
        lv_obj_set_style_text_color(lbl_kin_data, lv_color_hex(COL_MUTED), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_kin_data, &lv_font_montserrat_10, LV_PART_MAIN);
        lv_obj_set_style_text_letter_space(lbl_kin_data, 1, LV_PART_MAIN);
        lv_obj_align(lbl_kin_data, LV_ALIGN_TOP_MID, 0, 2);
        lv_obj_clear_flag(lbl_kin_data, LV_OBJ_FLAG_CLICKABLE);

        lbl_kin_steps = lv_label_create(w_kin);
        lv_label_set_text(lbl_kin_steps, "ANTITOQUE: ON");
        lv_obj_set_style_text_color(lbl_kin_steps, lv_color_hex(COL_MUTED), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl_kin_steps, &lv_font_montserrat_10, LV_PART_MAIN);
        lv_obj_align(lbl_kin_steps, LV_ALIGN_TOP_RIGHT, -13, 2);
        lv_obj_clear_flag(lbl_kin_steps, LV_OBJ_FLAG_CLICKABLE);

        // --- ZONA C: STRIP HORIZONTAL DE 4 RADIOS RF (Y=294..328) ---
        for (int i = 0; i < 4; i++) {
            btn_rad[i] = lv_obj_create(scr_selector);
            lv_obj_set_size(btn_rad[i], 92, 34);
            lv_obj_set_pos(btn_rad[i], 12 + (i * 98), 294);
            lv_obj_set_style_border_width(btn_rad[i], 1, LV_PART_MAIN);
            lv_obj_set_style_radius(btn_rad[i], 0, LV_PART_MAIN);
            lv_obj_set_style_pad_all(btn_rad[i], 0, LV_PART_MAIN);
            lv_obj_clear_flag(btn_rad[i], LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_add_flag(btn_rad[i], LV_OBJ_FLAG_CLICKABLE);

            lv_obj_t * lbl_r = lv_label_create(btn_rad[i]);
            lv_label_set_text(lbl_r, rad_names[i]);
            lv_obj_set_style_text_font(lbl_r, &lv_font_montserrat_14, LV_PART_MAIN);
            lv_obj_set_style_text_letter_space(lbl_r, 1, LV_PART_MAIN);
            lv_obj_align(lbl_r, LV_ALIGN_CENTER, 0, 2);

            make_rule(btn_rad[i], 0, 0, 90, 3, COL_CHROME, 160);
            lv_obj_add_event_cb(btn_rad[i], radio_btn_event_cb, LV_EVENT_ALL, (void*)(uintptr_t)i);
            ui_attach_press_feel(btn_rad[i]);
        }
        update_radio_matrix_ui();

        // --- ZONA D: DECK DE 5 MODULOS (Y=336..434) ---
        create_exoned_btn(scr_selector,  12, 336, 189, 46, "A01", "GNSS LINK", &mod_carto,   COL_LIME, false);
        create_exoned_btn(scr_selector, 209, 336, 189, 46, "A02", "REDES RF",  &mod_net_hub, COL_CYAN, false);

        ModuleData* mod_vision = new ModuleData{"SCREEN", "", [](){
            extern void build_vision_menu();
            build_vision_menu();
            lv_scr_load(scr_vision_menu);
        }, 3};
        create_exoned_btn(scr_selector,  12, 388, 124, 46, "V01", "SCREEN",  mod_vision, COL_LIME,   true);
        create_exoned_btn(scr_selector, 143, 388, 124, 46, "F01", "TOOLS",   &mod_campo, COL_YELLOW, true);

        ModuleData* mod_settings = new ModuleData{"AJUSTES", "", [](){
            if (scr_settings_main == NULL) init_settings_screens();
            lv_scr_load(scr_settings_main);
        }, 5};
        create_exoned_btn(scr_selector, 274, 388, 124, 46, "S01", "AJUSTES", mod_settings, COL_RED, true);

        // --- ZONA E: SLIDER UNICO BRT (SIN FOOTER, ZONA SEGURA DEL BISEL) ---
        make_rule(scr_selector, 52, 443, 306, 1, COL_CHROME);

        slider_batt = create_funnel_slider(scr_selector, "BRT", 56, 298, 456, COL_LIME, &lbl_batt_val);
        lv_slider_set_range(slider_batt, 10, 255);
        lv_slider_set_value(slider_batt, 255, LV_ANIM_OFF);

        // =============================================================
        // MOTOR GRAFICO MAESTRO (20ms / 50Hz)
        // =============================================================
        lv_timer_create([](lv_timer_t * t) {
            (void)t;

            tools_ui_tick();
            if (lv_scr_act() != scr_selector) return;

            uint32_t current_time = millis();

            // --- SLIDER BRT ---
            int brt_val = (int)lv_slider_get_value(slider_batt);
            static int last_brt = -1;
            if (brt_val != last_brt) {
                if (!tools_is_optic_active() && !tools_is_alert_active()) {
                    instance.setBrightness(brt_val);
                }
                if (lbl_batt_val) {
                    char bb[12];
                    snprintf(bb, sizeof(bb), "%d%%", (brt_val * 100) / 255);
                    lv_label_set_text(lbl_batt_val, bb);
                }
                last_brt = brt_val;
            }

            // --- AUTO-RETORNO DEL CONTEXTO (12s sin tocar) ---
            if (runner_ctx != CTX_AUTO && (current_time - runner_ctx_ts > 12000)) {
                runner_ctx = CTX_AUTO;
            }

            // --- CONSUMO UNICO DE LATCHES KIN + TICK SALA DE CONTROL 50Hz ---
            bool step_pulse = false;
            if (kin_event_latch > 0) {
                step_pulse = true;
                kin_event_latch = 0;
            }

            bool shock_pulse = false;
            if (kin_shock_latch > 0) {
                shock_pulse = true;
                kin_shock_latch = 0;
            }

            if (!ui_morph_is_active()) {
                exoboy_ui_tick((uint8_t)runner_ctx, step_pulse, shock_pulse);
            }

            // --- AUDITORIA TERMICA REAL (1000ms) ---
            static uint32_t thermal_update = 0;
            if (current_time - thermal_update > 1000) {
                current_soc_temp        = temperatureRead();
                thermal_throttle_active = (current_soc_temp >= 55.0f);
                thermal_update          = current_time;
            }

            extern volatile int  real_batt_pct;
            extern volatile bool is_charging;
            int batt_pct = constrain((int)real_batt_pct, 0, 100);
            uint8_t act  = current_activity;

            static uint32_t kin_txt_timer = 0;
            if (current_time - kin_txt_timer > 200) {
                char tag_b[20], mid_b[28], r_b[20];
                uint32_t status_col = COL_MUTED;
                uint32_t br_col     = COL_CHROME;

                if (runner_ctx == CTX_PMU) {
                    snprintf(tag_b, sizeof(tag_b), "BATERIA");
                    snprintf(mid_b, sizeof(mid_b), is_charging ? "CARGANDO %02d%%" : "CARGA %02d%%", batt_pct);
                    status_col = is_charging ? COL_CYAN : (batt_pct <= 20 ? COL_RED : COL_LIME);
                } else if (runner_ctx == CTX_ODO) {
                    snprintf(tag_b, sizeof(tag_b), "PASOS");
                    snprintf(mid_b, sizeof(mid_b), "%lu PASOS / %.1f KM", (unsigned long)kin_daily_steps, kin_daily_distance_m / 1000.0f);
                    status_col = COL_LIME;
                } else if (runner_ctx == CTX_RF) {
                    snprintf(tag_b, sizeof(tag_b), "RADIOS");
                    snprintf(mid_b, sizeof(mid_b), net_wifi_is_connected() ? "WIFI LISTO" : (net_lora_is_enabled() ? "LORA ACTIVO" : (net_ble_is_enabled() ? "BLUETOOTH ON" : "APAGADOS")));
                    status_col = net_lora_is_enabled() ? COL_RED : COL_CYAN;
                } else {
                    snprintf(tag_b, sizeof(tag_b), kin_gnss_zupt_active ? "QUIETO" : "ACTIVO");
                    if (act == 1) {
                        snprintf(mid_b, sizeof(mid_b), "CAMINANDO");
                        status_col = COL_LIME;
                    } else if (act == 2) {
                        snprintf(mid_b, sizeof(mid_b), "CORRIENDO");
                        status_col = COL_YELLOW;
                    } else if (thermal_throttle_active || current_soc_temp >= 48.0f) {
                        snprintf(mid_b, sizeof(mid_b), "CALOR %.0f C", current_soc_temp);
                        status_col = thermal_throttle_active ? COL_RED : COL_YELLOW;
                    } else if (batt_pct <= 20 && !is_charging) {
                        snprintf(mid_b, sizeof(mid_b), "BATERIA BAJA");
                        status_col = COL_RED;
                    } else if (is_charging) {
                        snprintf(mid_b, sizeof(mid_b), "CARGANDO %02d%%", batt_pct);
                        status_col = COL_CYAN;
                    } else if (kin_on_table_mode) {
                        snprintf(mid_b, sizeof(mid_b), "EN DESCANSO");
                        status_col = COL_MUTED;
                    } else {
                        snprintf(mid_b, sizeof(mid_b), "TODO EN ORDEN");
                        status_col = COL_MUTED;
                    }
                }

                if (thermal_throttle_active || (batt_pct <= 20 && !is_charging)) br_col = COL_RED;
                else if (current_soc_temp >= 46.0f) br_col = COL_YELLOW;
                else if (is_charging)               br_col = COL_CYAN;

                snprintf(r_b, sizeof(r_b), kin_touch_shield_enabled ? "ESCUDO: AUTO" : "ESCUDO: OFF");

                lv_label_set_text(lbl_k_tag,     tag_b);
                lv_label_set_text(lbl_kin_data,  mid_b);
                lv_label_set_text(lbl_kin_steps, r_b);
                lv_obj_set_style_text_color(lbl_kin_data,  lv_color_hex(status_col), LV_PART_MAIN);
                lv_obj_set_style_text_color(lbl_kin_steps, lv_color_hex(COL_MUTED),  LV_PART_MAIN);

                for (int i = 0; i < 4; i++) {
                    if (w_kin_br[i]) lv_obj_set_style_border_color(w_kin_br[i], lv_color_hex(br_col), LV_PART_MAIN);
                }
                kin_txt_timer = current_time;
            }

            // --- SINCRONIZADOR DE RADIOS, SATS Y RELOJ CENTRADO (250ms) ---
            static uint32_t last_osd_update = 0;
            if (current_time - last_osd_update > 250) {
                ap_blink_phase = !ap_blink_phase;
                update_radio_matrix_ui();

                char clk_buf[16];
                char sub_buf[24];
                extern volatile uint8_t sys_hour, sys_min, sys_sec;
                extern volatile bool time_is_gnss;
                int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
                exoboy_set_sats(sats);

                snprintf(clk_buf, sizeof(clk_buf), "%02d:%02d:%02d", sys_hour, sys_min, sys_sec);
                snprintf(sub_buf, sizeof(sub_buf), "SATS:%02d", sats);

                lv_label_set_text(lbl_hub_clock, clk_buf);
                lv_label_set_text(lbl_hub_sub, sub_buf);
                lv_obj_set_style_text_color(lbl_hub_sub, lv_color_hex((sats >= 4) ? COL_LIME : COL_MUTED), LV_PART_MAIN);

                if (time_is_gnss) {
                    lv_label_set_text(lbl_time_src, "GNSS");
                    lv_obj_set_style_bg_color(tag_time_src, lv_color_hex(COL_LIME), LV_PART_MAIN);
                    lv_obj_set_style_text_color(lbl_time_src, lv_color_hex(COL_BLACK), LV_PART_MAIN);
                } else {
                    lv_label_set_text(lbl_time_src, "RTC");
                    lv_obj_set_style_bg_color(tag_time_src, lv_color_hex(COL_CHROME), LV_PART_MAIN);
                    lv_obj_set_style_text_color(lbl_time_src, lv_color_hex(COL_WHITE), LV_PART_MAIN);
                }
                last_osd_update = current_time;
            }
        }, 20, NULL);

        // --- AUDITORIA DE MEMORIA ---
        Serial.println("\n[!] ========================================");
        Serial.printf("[!] SRAM Libre: %d / %d B | PSRAM Libre: %d B\n",
                      ESP.getFreeHeap(), ESP.getHeapSize(), ESP.getFreePsram());
        Serial.println("[!] ========================================\n");

        init_background_engine();

        Preferences prefs;
        prefs.begin("exoned", true);
        uint32_t saved_aw = prefs.getUInt("aw_idx", 1);
        prefs.end();

        set_current_aw_index(saved_aw);
        arrancar_motor_exnd(saved_aw);
        lv_scr_load(scr_screensaver);

        xSemaphoreGiveRecursive(lvgl_mutex);
    }
}

void loop() {
    static uint32_t ttw_wake_timer  = millis();
    static bool     screen_is_awake = true;
    static bool     screen_dimmed   = false;


#if !defined(ESP_PLATFORM) || defined(SIMULATOR)
    static bool     sim_btn_prev = HIGH;
    static uint32_t sim_btn_ms   = 0;
    bool sim_btn_now = digitalRead(0);
    if (sim_btn_prev == HIGH && sim_btn_now == LOW && (millis() - sim_btn_ms >= 250)) {
        sim_btn_ms          = millis();
        gpio0_click_pending = true;
    }
    sim_btn_prev = sim_btn_now;
#endif


    // --- GPIO 0 POR INTERRUPCION HARDWARE (CERO CLICS PERDIDOS) ---
    if (gpio0_click_pending) {
        gpio0_click_pending = false;
        uint32_t now_btn = millis();
        ttw_wake_timer   = now_btn;

        if (!screen_is_awake) {
            // Pantalla apagada: 1 clic solo despierta en la app actual (no hace Back)
            screen_is_awake = true;
            screen_dimmed   = false;
            kin_notify_screen_wake();
            instance.setBrightness(hub_get_master_brightness());
        } else if (screen_dimmed) {
            // Estaba en aviso 1:45: recupera brillo sin salir
            screen_dimmed = false;
            instance.setBrightness(hub_get_master_brightness());
        } else {
            // Cierra linterna/alerta o navega atras al instante
            req_haptic_flash = true;
            if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
                global_back_router();
                xSemaphoreGiveRecursive(lvgl_mutex);
            }
        }
    }

    static uint32_t backend_timer = 0;
    if (millis() - backend_timer > 40) {
        carto_loop_handler();
        network_loop_handler();
        pmu_loop_handler();
        time_loop_handler();
        tools_audio_tick();
        kin_loop_handler();
        background_transfer_loop();

        extern volatile uint8_t sys_hour, sys_min;
        kin_check_midnight_reset(sys_hour, sys_min);

        // ==============================================================
        // TILT-TO-WAKE + SACUDIDAS (2x / 6x) + GESTION DE ENERGIA AMOLED
        // ==============================================================
        static bool     ttw_armed          = false;
        static uint8_t  pose_confirm_ticks = 0;
        static uint8_t  out_of_pose_ticks  = 0;
        static int16_t  hist_gy = 0, hist_gz = 0;
        static uint32_t hist_timer         = 0;
        static uint32_t last_bosch_tilt_ms = 0;
        static bool     was_in_protector   = false;
        static bool     was_in_hub         = false;
        static uint32_t hub_last_act_ms    = 0;

        if (slider_batt != NULL) {
            uint32_t now_ms     = millis();
            int      master_brt = hub_get_master_brightness();
            bool     force_tactical = (ttw_mode == 2 && master_brt <= 10);
            uint8_t  effective_mode = force_tactical ? 1 : ttw_mode;

            extern bool is_transferring_bg();
            lv_obj_t * act_scr = lv_scr_act();
            bool in_protector  = (scr_screensaver != NULL && act_scr == scr_screensaver);
            bool in_hub        = (scr_selector    != NULL && act_scr == scr_selector);
            bool in_map        = (map_screen_ptr  != NULL && act_scr == map_screen_ptr);
            kin_set_in_screensaver(in_protector);

            if (in_protector && !was_in_protector) {
                ttw_wake_timer = now_ms;
                screen_dimmed  = false;
            }
            was_in_protector = in_protector;

            bool valid_touch = (lv_disp_get_inactive_time(NULL) < 200) && (!kin_touch_shield_active || screen_is_awake);

            // Lista blanca: nunca se apagan por inactividad
            bool keep_awake_whitelist = in_map ||
                                        tools_is_optic_active() ||
                                        tools_is_alert_active() ||
                                        tools_is_measuring_active() ||
                                        is_alarm_active() ||
                                        wifi_connecting ||
                                        hotspot_bg_connecting ||
                                        kin_high_rate_mode ||
                                        is_transferring_bg();

            if (valid_touch || keep_awake_whitelist) {
                ttw_wake_timer = now_ms;
                if (!screen_is_awake || screen_dimmed) {
                    screen_is_awake = true;
                    screen_dimmed   = false;
                    kin_notify_screen_wake();
                    if (!tools_is_optic_active() && !tools_is_alert_active()) {
                        instance.setBrightness(master_brt);
                    }
                }
            }

            if (kin_tilt_detected) {
                kin_tilt_detected  = false;
                last_bosch_tilt_ms = now_ms;
            }

            if (!kin_on_table_mode) {
                bool in_reading_zone   = kin_is_reading_pose();
                int32_t delta_motion   = abs(kin_raw_gy - hist_gy) + abs(kin_raw_gz - hist_gz);
                bool bosch_confirmed   = (now_ms - last_bosch_tilt_ms < 500);
                bool intentional_flick = bosch_confirmed || (delta_motion > 900);

                if (now_ms - hist_timer > 250 && pose_confirm_ticks == 0) {
                    hist_gy    = kin_raw_gy;
                    hist_gz    = kin_raw_gz;
                    hist_timer = now_ms;
                }

                if (!in_reading_zone) {
                    out_of_pose_ticks++;
                    if (out_of_pose_ticks > 4) {
                        ttw_armed          = true;
                        pose_confirm_ticks = 0;
                    }
                } else {
                    out_of_pose_ticks = 0;
                    if (ttw_armed && intentional_flick) {
                        pose_confirm_ticks++;
                        uint8_t req_ticks = bosch_confirmed ? 1 : 2;
                        if (pose_confirm_ticks >= req_ticks) {
                            ttw_armed          = false;
                            pose_confirm_ticks = 0;
                            ttw_wake_timer     = now_ms;
                            if (!screen_is_awake || screen_dimmed) {
                                screen_is_awake = true;
                                screen_dimmed   = false;
                                kin_notify_screen_wake();
                                if (!tools_is_optic_active() && !tools_is_alert_active()) {
                                    instance.setBrightness(master_brt);
                                }
                            } else if (kin_touch_shield_active) {
                                kin_shield_unlock(false);
                            }
                        }
                    }
                }
            }

            // --- SACUDIDA FUERTE (6+ HITS) -> ENCIENDE LINTERNA DESDE CUALQUIER PANTALLA ---
            if (kin_req_shake_6) {
                kin_req_shake_6  = false;
                req_haptic_flash = true;
                ttw_wake_timer   = now_ms;
                screen_is_awake  = true;
                screen_dimmed    = false;
                kin_shield_unlock(false);
                kin_notify_screen_wake();
                if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
                    if (!tools_is_optic_active()) tools_launch_optic(OPTIC_WHITE);
                    else                          tools_cycle_optic_mode();
                    xSemaphoreGiveRecursive(lvgl_mutex);
                }
            }

            // --- SACUDIDA CORTA (2-4 HITS) -> CICLAR LINTERNA O ABRIR MAIN MENU ---
            if (kin_req_shake_2) {
                kin_req_shake_2 = false;
                if (tools_is_optic_active()) {
                    req_haptic_flash = true;
                    ttw_wake_timer   = now_ms;
                    if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
                        tools_cycle_optic_mode();
                        xSemaphoreGiveRecursive(lvgl_mutex);
                    }
                } else if (in_protector && screen_is_awake && !kin_touch_shield_active) {
                    // Solo entra al Main Menu si desperto (TTW) o si quitaste el escudo manualmente
                    req_haptic_flash = true;
                    ttw_wake_timer   = now_ms;
                    kin_notify_screen_wake();
                    apagar_motor_exnd();
                    instance.setBrightness(master_brt);
                    if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
                        lv_scr_load(scr_selector);
                        xSemaphoreGiveRecursive(lvgl_mutex);
                    }
                }
            }

            // Limpiar banderas heredadas en desuso
            kin_req_open_hub        = false;
            kin_req_wrist_flick     = false;
            kin_req_double_flick    = false;
            kin_req_case_double_tap = false;
            kin_req_case_triple_tap = false;

            if (kin_req_haptic_pulse) {
                kin_req_haptic_pulse = false;
                req_haptic_flash     = true;
            }

            // --- AUTO-RETORNO AL PROTECTOR TRAS 30s EN MAIN MENU (CONFIGURABLE EN PANTALLA) ---
            if (in_hub) {
                if (!was_in_hub || valid_touch || keep_awake_whitelist) {
                    hub_last_act_ms = now_ms;
                } else if (hub_auto_saver && (now_ms - hub_last_act_ms >= 30000UL)) {
                    was_in_hub     = false;
                    ttw_wake_timer = now_ms;
                    screen_dimmed  = false;
                    if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
                        ui_morph_clear_stack();
                        arrancar_motor_exnd(get_current_aw_index());
                        lv_scr_load(scr_screensaver);
                        xSemaphoreGiveRecursive(lvgl_mutex);
                    }
                }
            }
            was_in_hub = in_hub;

            // --- GESTION DE APAGADO AMOLED ---
            uint32_t idle_ms = now_ms - ttw_wake_timer;
            if (in_protector) {
                if (screen_is_awake && idle_ms > 4000UL) {
                    screen_is_awake = false;
                    screen_dimmed   = false;
                    int dimmed_brt  = (master_brt * 50) / 100;
                    if (dimmed_brt < 20) dimmed_brt = 20;
                    instance.setBrightness((effective_mode == 1) ? 0 : dimmed_brt);
                }
            } else if (!keep_awake_whitelist && screen_is_awake) {
                // Otras pantallas (o Main Menu si desactivaste auto-protector):
                // 1:45 -> aviso al 30% | 2:00 -> pantalla OFF (se queda en la misma app)
                if (idle_ms >= 120000UL) {
                    screen_is_awake = false;
                    screen_dimmed   = false;
                    instance.setBrightness(0);
                } else if (!screen_dimmed && idle_ms >= 105000UL) {
                    screen_dimmed  = true;
                    int warn_brt   = (master_brt * 30) / 100;
                    if (warn_brt < 15) warn_brt = 15;
                    instance.setBrightness(warn_brt);
                }
            }
        }

        // Pulso haptico DRV2605 (con supresion en KinEngine)
        if (req_haptic_flash) {
            kin_notify_haptic();
            Wire.beginTransmission(0x5A); Wire.write(0x04); Wire.write(1); Wire.endTransmission();
            Wire.beginTransmission(0x5A); Wire.write(0x05); Wire.write(0); Wire.endTransmission();
            Wire.beginTransmission(0x5A); Wire.write(0x0C); Wire.write(1); Wire.endTransmission();
            req_haptic_flash = false;
        }

        if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
            actualizar_marcador_gps();
            xSemaphoreGiveRecursive(lvgl_mutex);
        }
        backend_timer = millis();
    }

    if (xSemaphoreTakeRecursive(lvgl_mutex, portMAX_DELAY)) {
        lv_timer_handler();
        xSemaphoreGiveRecursive(lvgl_mutex);
    }

    delay(5);
}