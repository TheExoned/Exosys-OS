#pragma once
#include <Arduino.h>
#include <lvgl.h>

// Estaciones interactivas de la sala panoramica (372x200)
enum ExoStation : int8_t {
    EXO_ST_NONE = -1,
    EXO_ST_PWR  = 0, // Bateria
    EXO_ST_OSC  = 1, // Actividad / Osciloscopio
    EXO_ST_TEMP = 2, // Calor / Termometro SoC
    EXO_ST_GNSS = 3, // Radar satelital GPS + Pasos
    EXO_ST_RF   = 4  // Rack de radios + Antena
};

// Acciones devueltas a main.cpp
enum ExoAction : uint8_t {
    EXO_ACT_NONE       = 0,
    EXO_ACT_CTX_AUTO   = 1,
    EXO_ACT_CTX_ODO    = 2,
    EXO_ACT_CTX_PMU    = 3,
    EXO_ACT_CTX_RF     = 4,
    EXO_ACT_TORCH_ON   = 5,
    EXO_ACT_OPEN_TOOLS = 6
};

bool       init_exoboy_engine();
lv_obj_t * exoboy_attach_widget(lv_obj_t * parent_w_kin);
uint8_t    exoboy_handle_tap(int lx, int ly);
uint8_t    exoboy_handle_long_press(int lx, int ly);
void       exoboy_inspect_station(ExoStation station);
void       exoboy_poke();
void       exoboy_trigger_shock();
void       exoboy_set_sats(int sats);
void       exoboy_ui_tick(uint8_t runner_ctx, bool step_pulse, bool shock_pulse);