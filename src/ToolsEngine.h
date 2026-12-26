#pragma once
#include <Arduino.h>
#include <lvgl.h>

// =====================================================================
// TOOLS ENGINE - HERRAMIENTAS (LINTERNA CICLICA + AUDIO PCM REAL)
// =====================================================================

// Orden de ciclo con 1 toque: BLANCO -> ESTROBO -> ROJO -> SOS
enum OpticMode : uint8_t {
    OPTIC_WHITE  = 0,
    OPTIC_STROBE = 1,
    OPTIC_RED    = 2,
    OPTIC_SOS    = 3
};

void init_tools_engine();
void open_tools_menu();
void tools_ui_tick();           // Llamar a 50Hz desde timer LVGL
void tools_audio_tick();        // Llamar desde loop() fuera de lvgl_mutex
bool tools_back_router();

void tools_launch_optic(OpticMode mode);
void tools_close_optic();
void tools_launch_optic(OpticMode mode);
void tools_close_optic();
void tools_cycle_optic_mode();
void tools_toggle_quick_torch();
void tools_toggle_quick_torch();

bool tools_is_optic_active();
bool tools_is_alert_active();
bool tools_is_measuring_active();