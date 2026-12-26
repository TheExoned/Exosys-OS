#pragma once
#include <Arduino.h>
#include <stdint.h>

// =====================================================================
// KIN ENGINE v2.3 - MOTOR INERCIAL, 2/3 GOLPES Y ESCUDO POR POSE
// =====================================================================

extern volatile uint32_t current_steps;
extern volatile uint8_t  current_activity;   // 0=Quieto, 1=Caminando, 2=Corriendo
extern volatile bool     is_moving;
extern volatile float    kin_actual_bpm;
extern volatile float    kin_target_walk;
extern volatile float    kin_target_run;
extern volatile uint8_t  kin_event_latch;    // Pulso real en cada paso
extern volatile uint8_t  kin_shock_latch;    // Impacto violento real (>= 3.8G)
extern volatile int16_t  kin_raw_gx;
extern volatile int16_t  kin_raw_gy;
extern volatile int16_t  kin_raw_gz;
#ifdef SIMULATOR
extern volatile int16_t  kin_sim_lx;
extern volatile int16_t  kin_sim_ly;
extern volatile int16_t  kin_sim_lz;
#endif
extern volatile bool     kin_tilt_detected;

// --- GRAVEDAD Y ACELERACION LINEAL (G) ---
extern volatile float    kin_grav_x_g;
extern volatile float    kin_grav_y_g;
extern volatile float    kin_grav_z_g;
extern volatile float    kin_lin_x_g;
extern volatile float    kin_lin_y_g;
extern volatile float    kin_lin_z_g;
extern volatile float    kin_live_g;
extern volatile float    kin_motion_rms_g;

// --- CLINOMETRO 2 EJES (Grados) ---
extern volatile float    kin_pitch_deg;
extern volatile float    kin_roll_deg;

// --- MEDIDOR PEAK-G (200Hz) ---
#define KIN_G_HIST_LEN 64
extern volatile float    kin_peak_g;
extern volatile char     kin_peak_axis;
extern volatile bool     kin_peak_clipped;
extern volatile bool     kin_high_rate_mode;
extern volatile float    kin_g_history[KIN_G_HIST_LEN];
extern volatile uint8_t  kin_g_hist_head;

// --- ODOMETRO DIARIO ---
extern volatile uint32_t kin_daily_steps;
extern volatile float    kin_daily_distance_m;
extern volatile uint32_t kin_active_seconds;
extern volatile float    kin_stride_m;
extern volatile uint8_t  kin_runner_tier;

// --- AUTOMATIZACION SILENCIOSA ---
extern volatile bool     kin_gnss_zupt_active;
extern volatile bool     kin_on_table_mode;

// --- ESCUDO TACTIL INVISIBLE ---
extern volatile bool     kin_touch_shield_enabled;
extern volatile bool     kin_touch_shield_active;
extern volatile bool     kin_shield_reveal_req;

// --- EVENTOS CONSUMIBLES POR main.cpp ---
extern volatile bool     kin_req_open_hub;
extern volatile bool     kin_req_wrist_flick;
extern volatile bool     kin_req_double_flick;
extern volatile bool     kin_req_case_double_tap; // 2 golpes -> Main Menu / cerrar linterna
extern volatile bool     kin_req_case_triple_tap; // 3 golpes -> Linterna directa
extern volatile bool     kin_req_haptic_pulse;

extern volatile bool     kin_req_shake_2;         // 2-4 hits (sacudida corta) -> Menu / Ciclar linterna
extern volatile bool     kin_req_shake_6;         // 6+ hits (sacudir como loco) -> Linterna directa

void init_kin_engine();
void kin_loop_handler();

bool kin_is_reading_pose();
bool kin_is_shield_safe_pose();
void kin_notify_screen_wake();
void kin_notify_haptic();
void kin_set_in_screensaver(bool active);

void kin_set_touch_shield_enabled(bool enabled);
bool kin_shield_feed_touch(bool pressed, int16_t x, int16_t y);
bool kin_shield_feed_button(bool btn_low);
void kin_shield_unlock(bool with_haptic = true);
void kin_shield_force_test();

void kin_set_peakg_mode(bool active);
void kin_peakg_reset();
void kin_clinometer_zero();
void kin_clinometer_clear_zero();

void kin_set_stride_m(float meters);
void kin_reset_daily_odometer();
void kin_check_midnight_reset(uint8_t hour, uint8_t minute);