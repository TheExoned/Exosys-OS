#include "KinEngine.h"
#include <LilyGoLib.h>
#include <Preferences.h>
#include <math.h>
#include <stdlib.h>

extern LilyGoUltra& instance;

#define FUSER_ID_GRAVITY   28
#define FUSER_ID_LACC      31
#define FUSER_ID_STEP_DET  50
#define FUSER_ID_STEP_CNT  52
#define FUSER_ID_SIG_MOT   55
#define FUSER_ID_ACTIVITY  63

static constexpr float    KIN_LSB_PER_G       = 4096.0f;
static constexpr float    KIN_CLIP_TOTAL_G    = 7.85f;
static constexpr float    KIN_RAD_TO_DEG      = 57.2957795f;

static constexpr uint32_t KIN_WAKE_GUARD_MS   = 500;
static constexpr uint32_t KIN_HAPTIC_BLANK_MS = 160;
static constexpr uint32_t KIN_ZUPT_STILL_MS   = 5000;
static constexpr uint32_t KIN_TABLE_STILL_MS  = 120000;
static constexpr int16_t  KIN_SWIPE_MIN_DX    = 200;
static constexpr int16_t  KIN_SWIPE_MAX_DY    = 100;
static constexpr uint32_t KIN_BTN_UNLOCK_MS   = 1000;

// Detector de sacudidas por inversion de signo en alta frecuencia (filtra correr y golpes secos)
static constexpr float    SHAKE_MIN_G         = 1.65f;  // Pico minimo por rebote
static constexpr uint32_t SHAKE_DEBOUNCE_MS   = 65;     // Minimo entre cambios de sentido (~7.5 Hz max)
static constexpr uint32_t SHAKE_MAX_GAP_MS    = 260;    // Maximo entre rebotes (filtra trote ~330-400ms)
static constexpr uint32_t SHAKE_WAIT_2_MS     = 320;    // Espera tras 2-4 hits antes de disparar Menu/Ciclo

volatile uint32_t current_steps       = 0;
volatile uint8_t  current_activity    = 0;
volatile bool     is_moving           = false;
volatile float    kin_actual_bpm      = 0.0f;
volatile float    kin_target_walk     = 110.0f;
volatile float    kin_target_run      = 150.0f;
volatile uint8_t  kin_event_latch     = 0;
volatile uint8_t  kin_shock_latch     = 0;
volatile int16_t  kin_raw_gx          = 0;
volatile int16_t  kin_raw_gy          = 0;
volatile int16_t  kin_raw_gz          = 4096;
#ifdef SIMULATOR
volatile int16_t  kin_sim_lx          = 0;
volatile int16_t  kin_sim_ly          = 0;
volatile int16_t  kin_sim_lz          = 0;
#endif
volatile bool     kin_tilt_detected   = false;

volatile float    kin_grav_x_g        = 0.0f;
volatile float    kin_grav_y_g        = 0.0f;
volatile float    kin_grav_z_g        = 1.0f;
volatile float    kin_lin_x_g         = 0.0f;
volatile float    kin_lin_y_g         = 0.0f;
volatile float    kin_lin_z_g         = 0.0f;
volatile float    kin_live_g          = 0.0f;
volatile float    kin_motion_rms_g    = 0.0f;

volatile float    kin_pitch_deg       = 0.0f;
volatile float    kin_roll_deg        = 0.0f;

volatile float    kin_peak_g          = 0.0f;
volatile char     kin_peak_axis       = 'Z';
volatile bool     kin_peak_clipped    = false;
volatile bool     kin_high_rate_mode  = false;
volatile float    kin_g_history[KIN_G_HIST_LEN] = {0};
volatile uint8_t  kin_g_hist_head     = 0;

volatile uint32_t kin_daily_steps      = 0;
volatile float    kin_daily_distance_m = 0.0f;
volatile uint32_t kin_active_seconds   = 0;
volatile float    kin_stride_m         = 0.74f;
volatile uint8_t  kin_runner_tier      = 0;

volatile bool     kin_gnss_zupt_active = false;
volatile bool     kin_on_table_mode    = false;

volatile bool     kin_touch_shield_enabled = true;
volatile bool     kin_touch_shield_active  = false;
volatile bool     kin_shield_reveal_req    = false;

volatile bool     kin_req_open_hub        = false;
volatile bool     kin_req_wrist_flick     = false;
volatile bool     kin_req_double_flick    = false;
volatile bool     kin_req_case_double_tap = false;
volatile bool     kin_req_case_triple_tap = false;
volatile bool     kin_req_shake_2         = false;
volatile bool     kin_req_shake_6         = false;
volatile bool     kin_req_haptic_pulse    = false;

static float    pitch_zero_offset     = 0.0f;
static float    roll_zero_offset      = 0.0f;

static uint32_t last_step_time_ms     = 0;
static uint32_t last_std_pulse_ms     = 0;
static uint32_t last_hw_steps         = 0;
static uint32_t active_sec_accum_ms   = 0;
static uint32_t last_loop_ms          = 0;
static bool     midnight_cleared      = false;
static uint8_t  hw_activity_hint      = 0;

static uint32_t last_table_move_ms    = 0;
static int16_t  table_ref_x           = 0;
static int16_t  table_ref_y           = 0;
static int16_t  table_ref_z           = 4096;
static bool     sig_motion_armed      = false;

static uint32_t wake_guard_until_ms   = 0;
static uint32_t haptic_blank_until_ms = 0;
static uint32_t shock_cooldown_until  = 0;
static bool     in_screensaver_flag   = false;

// Estado del detector unificado de sacudidas (2 hits vs 6 hits)
static uint8_t  shake_hits            = 0;
static uint32_t shk_last_ms           = 0;
static uint32_t shk_cooldown_until    = 0;
static float    shk_prev_x            = 0.0f;
static float    shk_prev_y            = 0.0f;
static float    shk_prev_z            = 0.0f;
static float    shk_prev_mag          = 1.0f;

// Escudo tactil invisible por postura
static uint32_t out_of_pose_since_ms  = 0;
static uint32_t shield_rearm_after_ms = 0;
static uint32_t shield_test_until_ms  = 0;
static bool     swipe_tracking        = false;
static int16_t  swipe_start_x         = 0;
static int16_t  swipe_start_y         = 0;
static bool     swipe_invalid         = false;
static uint32_t btn_hold_start_ms     = 0;
static bool     btn_hold_consumed     = false;

static inline float kin_clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void update_runner_tier() {
    uint32_t s = kin_daily_steps;
    if (s >= 10000)     kin_runner_tier = 3;
    else if (s >= 5000) kin_runner_tier = 2;
    else if (s >= 2000) kin_runner_tier = 1;
    else                kin_runner_tier = 0;
}

bool kin_is_reading_pose() {
    bool wrist_x_ok  = (abs((int)kin_raw_gx) < 2600);
    bool pose_normal = (kin_raw_gz > 2600) && (kin_raw_gy < -1200 && kin_raw_gy > -3600);
    bool pose_bed    = (kin_raw_gz < -700 && kin_raw_gz > -2600) && (kin_raw_gy < -2400);
    return wrist_x_ok && (pose_normal || pose_bed);
}

bool kin_is_shield_safe_pose() {
    if (kin_is_reading_pose()) return true;
    if (kin_raw_gz >  1700)    return true;
    if (kin_raw_gz < -2200)    return true;
    return false;
}

static void kin_process_gravity(int16_t gx, int16_t gy, int16_t gz) {
    kin_raw_gx = gx;
    kin_raw_gy = gy;
    kin_raw_gz = gz;

    float gx_g = (float)gx / KIN_LSB_PER_G;
    float gy_g = (float)gy / KIN_LSB_PER_G;
    float gz_g = (float)gz / KIN_LSB_PER_G;

    kin_grav_x_g = gx_g;
    kin_grav_y_g = gy_g;
    kin_grav_z_g = gz_g;

    float raw_pitch = atan2f(-gx_g, sqrtf((gy_g * gy_g) + (gz_g * gz_g))) * KIN_RAD_TO_DEG;
    float raw_roll  = atan2f(gy_g, gz_g) * KIN_RAD_TO_DEG;
    kin_pitch_deg   = raw_pitch - pitch_zero_offset;
    kin_roll_deg    = raw_roll  - roll_zero_offset;
}

static void kin_process_linear_accel(int16_t lx_raw, int16_t ly_raw, int16_t lz_raw) {
    uint32_t now_ms = millis();

    float lx = (float)lx_raw / KIN_LSB_PER_G;
    float ly = (float)ly_raw / KIN_LSB_PER_G;
    float lz = (float)lz_raw / KIN_LSB_PER_G;
    float mag_g = sqrtf((lx * lx) + (ly * ly) + (lz * lz));

    kin_lin_x_g = lx;
    kin_lin_y_g = ly;
    kin_lin_z_g = lz;
    kin_live_g  = mag_g;

    kin_motion_rms_g = (kin_motion_rms_g * 0.88f) + (mag_g * 0.12f);

    bool clipped = (fabsf(kin_grav_x_g + lx) >= KIN_CLIP_TOTAL_G) ||
                   (fabsf(kin_grav_y_g + ly) >= KIN_CLIP_TOTAL_G) ||
                   (fabsf(kin_grav_z_g + lz) >= KIN_CLIP_TOTAL_G);
    if (clipped) kin_peak_clipped = true;

    if (mag_g > kin_peak_g) {
        kin_peak_g = mag_g;
        float ax = fabsf(lx), ay = fabsf(ly), az = fabsf(lz);
        if (ax >= ay && ax >= az)      kin_peak_axis = 'X';
        else if (ay >= ax && ay >= az) kin_peak_axis = 'Y';
        else                           kin_peak_axis = 'Z';
    }

    static uint32_t hist_last_ms = 0;
    if (now_ms - hist_last_ms >= 20) {
        kin_g_history[kin_g_hist_head] = mag_g;
        kin_g_hist_head = (uint8_t)((kin_g_hist_head + 1) % KIN_G_HIST_LEN);
        hist_last_ms = now_ms;
    }

    if (now_ms < haptic_blank_until_ms) return;

    // 1. Detector unificado de sacudidas por inversion vectorial (2 hits vs 6 hits)
    if (now_ms >= shk_cooldown_until && mag_g >= SHAKE_MIN_G) {
        uint32_t dt = (shk_last_ms == 0) ? 9999U : (now_ms - shk_last_ms);

        if (shake_hits == 0 || dt > SHAKE_MAX_GAP_MS) {
            shake_hits   = 1;
            shk_last_ms  = now_ms;
            shk_prev_x   = lx;
            shk_prev_y   = ly;
            shk_prev_z   = lz;
            shk_prev_mag = mag_g;
        } else if (dt >= SHAKE_DEBOUNCE_MS) {
            // Exige cambio brusco de direccion (> ~107 grados) respecto al golpe previo
            float dot = (lx * shk_prev_x) + (ly * shk_prev_y) + (lz * shk_prev_z);
            if (dot < (-0.30f * mag_g * shk_prev_mag)) {
                shake_hits++;
                shk_last_ms  = now_ms;
                shk_prev_x   = lx;
                shk_prev_y   = ly;
                shk_prev_z   = lz;
                shk_prev_mag = mag_g;

                Serial.printf("[KIN] Shake #%u (mag=%.2fG dt=%lums)\n",
                              (unsigned)shake_hits, mag_g, (unsigned long)dt);

                if (shake_hits >= 12) {
                    kin_req_shake_6      = true;
                    shake_hits           = 0;
                    shk_last_ms          = 0;
                    shk_cooldown_until   = now_ms + 750;
                    shock_cooldown_until = now_ms + 1500;
                    Serial.println("[KIN] SACUDIDA x12 -> LINTERNA");
                }
            }
        }
    }

    // 2. Impacto aislado REAL para ExoBoy (>= 4.2G y fuera de rafaga de sacudida)
    if (now_ms >= shock_cooldown_until && now_ms >= shk_cooldown_until) {
        if (mag_g >= 4.2f && shake_hits <= 1) {
            kin_shock_latch      = 1;
            shock_cooldown_until = now_ms + 1500;
            Serial.printf("[KIN] IMPACTO AISLADO: %.2f G\n", mag_g);
        }
    }
}

static void gravity_callback(uint8_t sensor_id, uint8_t *data, uint32_t size, uint64_t *timestamp, void *user_data) {
    (void)sensor_id; (void)timestamp; (void)user_data;
    if (size >= 6) {
        int16_t gx = (int16_t)(data[0] | (data[1] << 8));
        int16_t gy = (int16_t)(data[2] | (data[3] << 8));
        int16_t gz = (int16_t)(data[4] | (data[5] << 8));
        kin_process_gravity(gx, gy, gz);
    }
}

static void lacc_callback(uint8_t sensor_id, uint8_t *data, uint32_t size, uint64_t *timestamp, void *user_data) {
    (void)sensor_id; (void)timestamp; (void)user_data;
    if (size >= 6) {
        int16_t lx = (int16_t)(data[0] | (data[1] << 8));
        int16_t ly = (int16_t)(data[2] | (data[3] << 8));
        int16_t lz = (int16_t)(data[4] | (data[5] << 8));
        kin_process_linear_accel(lx, ly, lz);
    }
}

static void step_detector_callback(uint8_t sensor_id, uint8_t *data, uint32_t size, uint64_t *timestamp, void *user_data) {
    (void)sensor_id; (void)data; (void)size; (void)timestamp; (void)user_data;
    kin_event_latch   = 1;
    last_std_pulse_ms = millis();
}

static void step_counter_callback(uint8_t sensor_id, uint8_t *data, uint32_t size, uint64_t *timestamp, void *user_data) {
    (void)sensor_id; (void)timestamp; (void)user_data;
    if (size >= 4) {
        current_steps = (uint32_t)(data[0] | (data[1] << 8) | (data[2] << 16) | (data[3] << 24));
    }
}

static void sig_motion_callback(uint8_t sensor_id, uint8_t *data, uint32_t size, uint64_t *timestamp, void *user_data) {
    (void)sensor_id; (void)data; (void)size; (void)timestamp; (void)user_data;
    last_table_move_ms = millis();
    kin_on_table_mode  = false;
    sig_motion_armed   = false;
}

static void activity_callback(uint8_t sensor_id, uint8_t *data, uint32_t size, uint64_t *timestamp, void *user_data) {
    (void)sensor_id; (void)timestamp; (void)user_data;
    if (size >= 2) {
        uint16_t mask = (uint16_t)(data[0] | (data[1] << 8));
        if (mask & 0x0200)      hw_activity_hint = 1;
        else if (mask & 0x0400) hw_activity_hint = 2;
        else if ((mask & 0x0002) || (mask & 0x0004) || (mask & 0x0100)) hw_activity_hint = 0;

        if (mask & 0x2000) {
            kin_tilt_detected = true;
            Serial.println("[KIN] TILT-TO-WAKE (0x2000)");
        }
    }
}

void init_kin_engine() {
    Preferences prefs;
    prefs.begin("kin_data", true);
    kin_stride_m    = kin_clampf(prefs.getFloat("stride_m", 0.74f), 0.40f, 1.30f);
    kin_target_walk = prefs.getFloat("tgt_w", 110.0f);
    kin_target_run  = prefs.getFloat("tgt_r", 150.0f);
    prefs.end();

    instance.sensor.onResultEvent((BoschVirtualSensor::BoschSensorID)FUSER_ID_GRAVITY,  gravity_callback,       nullptr);
    instance.sensor.onResultEvent((BoschVirtualSensor::BoschSensorID)FUSER_ID_LACC,     lacc_callback,          nullptr);
    instance.sensor.onResultEvent((BoschVirtualSensor::BoschSensorID)FUSER_ID_STEP_DET, step_detector_callback, nullptr);
    instance.sensor.onResultEvent((BoschVirtualSensor::BoschSensorID)FUSER_ID_STEP_CNT, step_counter_callback,  nullptr);
    instance.sensor.onResultEvent((BoschVirtualSensor::BoschSensorID)FUSER_ID_SIG_MOT,  sig_motion_callback,    nullptr);
    instance.sensor.onResultEvent((BoschVirtualSensor::BoschSensorID)FUSER_ID_ACTIVITY, activity_callback,      nullptr);

    instance.sensor.configure(FUSER_ID_GRAVITY,  50.0f, 0);
    instance.sensor.configure(FUSER_ID_LACC,     50.0f, 0);
    instance.sensor.configure(FUSER_ID_STEP_DET, 1.0f,  0);
    instance.sensor.configure(FUSER_ID_STEP_CNT, 1.0f,  0);
    instance.sensor.configure(FUSER_ID_ACTIVITY, 1.0f,  0);

    last_table_move_ms = millis();
    last_loop_ms       = millis();
    sig_motion_armed   = false;

    Serial.printf("[*] KinEngine v2.4 | Stride: %.2fm | Shake 2x/6x por inversion vectorial\n", kin_stride_m);
}

void kin_loop_handler() {
    instance.sensor.update();

    uint32_t now_ms  = millis();
    uint32_t loop_dt = (last_loop_ms != 0) ? (now_ms - last_loop_ms) : 40;
    last_loop_ms     = now_ms;

#ifdef SIMULATOR
    kin_process_gravity(kin_raw_gx, kin_raw_gy, kin_raw_gz);
    kin_process_linear_accel(kin_sim_lx, kin_sim_ly, kin_sim_lz);
#endif

    // 1. Resolucion de rafaga de sacudidas (si paro en 2..4 hits tras 320ms -> Shake x2)
    if (shake_hits > 0 && shk_last_ms != 0) {
        if (now_ms - shk_last_ms >= SHAKE_WAIT_2_MS) {
            if (shake_hits >= 2 && shake_hits <= 4) {
                kin_req_shake_2    = true;
                shk_cooldown_until = now_ms + 380;
                Serial.printf("[KIN] SACUDIDA CORTA (%u hits) -> MENU / CICLAR\n", (unsigned)shake_hits);
            }
            shake_hits  = 0;
            shk_last_ms = 0;
        }
    }

    // 2. Actividad y odometro
    uint32_t hw_now = current_steps;
    if (hw_now != last_hw_steps) {
        uint32_t diff = (hw_now > last_hw_steps) ? (hw_now - last_hw_steps) : hw_now;
        if (diff > 0 && diff < 200) {
            kin_daily_steps      = kin_daily_steps + diff;
            kin_daily_distance_m = (float)kin_daily_steps * kin_stride_m;
            if (now_ms - last_std_pulse_ms > 250) kin_event_latch = 1;
            update_runner_tier();

            if (last_step_time_ms != 0) {
                uint32_t delta_ms = now_ms - last_step_time_ms;
                float ms_per_step = (float)delta_ms / (float)diff;
                if (ms_per_step > 230.0f && ms_per_step < 2000.0f) {
                    float spm = 60000.0f / ms_per_step;
                    kin_actual_bpm = (kin_actual_bpm <= 1.0f) ? spm : (kin_actual_bpm * 0.70f) + (spm * 0.30f);
                }
            }
            last_step_time_ms = now_ms;
            is_moving         = true;
            current_activity  = (kin_actual_bpm >= 135.0f || hw_activity_hint == 2) ? 2 : 1;
        }
        last_hw_steps = hw_now;
    }

    if (last_step_time_ms == 0 || (now_ms - last_step_time_ms > 2500)) {
        kin_actual_bpm   = 0.0f;
        is_moving        = false;
        current_activity = 0;
    } else {
        active_sec_accum_ms += loop_dt;
        if (active_sec_accum_ms >= 1000) {
            kin_active_seconds  = kin_active_seconds + (active_sec_accum_ms / 1000);
            active_sec_accum_ms %= 1000;
        }
    }

    // 3. ZUPT y Modo Mesa
    bool no_recent_steps = (last_step_time_ms == 0) || (now_ms - last_step_time_ms > KIN_ZUPT_STILL_MS);
    kin_gnss_zupt_active = no_recent_steps && (kin_motion_rms_g < 0.06f);

    int32_t table_dg = abs((int)kin_raw_gx - (int)table_ref_x) +
                       abs((int)kin_raw_gy - (int)table_ref_y) +
                       abs((int)kin_raw_gz - (int)table_ref_z);
    if (kin_motion_rms_g > 0.04f || table_dg > 120 || is_moving) {
        last_table_move_ms = now_ms;
        table_ref_x = kin_raw_gx; table_ref_y = kin_raw_gy; table_ref_z = kin_raw_gz;
        kin_on_table_mode = false;
        if (sig_motion_armed) {
            instance.sensor.configure(FUSER_ID_SIG_MOT, 0.0f, 0);
            sig_motion_armed = false;
        }
    } else if (now_ms - last_table_move_ms >= KIN_TABLE_STILL_MS) {
        kin_on_table_mode = true;
        if (!sig_motion_armed) {
            instance.sensor.configure(FUSER_ID_SIG_MOT, 1.0f, 0);
            sig_motion_armed = true;
        }
    }

    // 4. Escudo tactil invisible laxo
    if (!kin_touch_shield_enabled) {
        kin_touch_shield_active = false;
        out_of_pose_since_ms    = 0;
    } else {
        bool safe_pose    = kin_is_shield_safe_pose();
        bool in_test_lock = (now_ms < shield_test_until_ms);

        if (kin_touch_shield_active) {
            if (!in_test_lock && safe_pose) kin_shield_unlock(false);
        } else {
#ifndef SIMULATOR
            if (!safe_pose && now_ms >= shield_rearm_after_ms) {
                if (out_of_pose_since_ms == 0) out_of_pose_since_ms = now_ms;
                if (now_ms - out_of_pose_since_ms >= 950) {
                    kin_touch_shield_active = true;
                    swipe_tracking          = false;
                }
            } else {
                out_of_pose_since_ms = 0;
            }
#endif
        }
    }
}

void kin_notify_screen_wake() {
    wake_guard_until_ms = millis() + KIN_WAKE_GUARD_MS;
    if (kin_touch_shield_active && millis() >= shield_test_until_ms) {
        kin_shield_unlock(false);
    }
}

void kin_notify_haptic() {
    haptic_blank_until_ms = millis() + KIN_HAPTIC_BLANK_MS;
}

void kin_set_in_screensaver(bool active) { in_screensaver_flag = active; }

void kin_set_touch_shield_enabled(bool enabled) {
    kin_touch_shield_enabled = enabled;
    if (!enabled) { kin_touch_shield_active = false; out_of_pose_since_ms = 0; }
}

bool kin_shield_feed_touch(bool pressed, int16_t x, int16_t y) {
    if (!kin_touch_shield_active) return false;
    if (pressed) {
        if (!swipe_tracking) {
            swipe_tracking = true; swipe_start_x = x; swipe_start_y = y; swipe_invalid = false;
        } else if (!swipe_invalid) {
            if (abs((int)(y - swipe_start_y)) > KIN_SWIPE_MAX_DY) swipe_invalid = true;
            else if (abs((int)(x - swipe_start_x)) >= KIN_SWIPE_MIN_DX) {
                kin_shield_unlock(true);
                return true;
            }
        }
    } else {
        swipe_tracking = false; swipe_invalid = false;
    }
    return false;
}

bool kin_shield_feed_button(bool btn_low) {
    if (!kin_touch_shield_active) { btn_hold_start_ms = 0; btn_hold_consumed = false; return false; }
    uint32_t now_ms = millis();
    if (btn_low) {
        if (btn_hold_start_ms == 0) btn_hold_start_ms = now_ms;
        if (!btn_hold_consumed && (now_ms - btn_hold_start_ms >= KIN_BTN_UNLOCK_MS)) {
            btn_hold_consumed = true;
            kin_shield_unlock(true);
            return true;
        }
    } else {
        btn_hold_start_ms = 0; btn_hold_consumed = false;
    }
    return false;
}

void kin_shield_unlock(bool with_haptic) {
    kin_touch_shield_active = false;
    kin_shield_reveal_req   = false;
    swipe_tracking          = false;
    out_of_pose_since_ms    = 0;
    shield_test_until_ms    = 0;
    shield_rearm_after_ms   = millis() + (with_haptic ? 8000U : 1200U);
    if (with_haptic) kin_req_haptic_pulse = true;
}

void kin_shield_force_test() {
    kin_touch_shield_active = true;
    kin_shield_reveal_req   = true;
    shield_test_until_ms    = millis() + 3000U;
    swipe_tracking          = false;
}

void kin_set_peakg_mode(bool active) {
    if (kin_high_rate_mode == active) return;
    kin_high_rate_mode = active;
    instance.sensor.configure(FUSER_ID_LACC, active ? 200.0f : 50.0f, 0);
    if (active) kin_peakg_reset();
}

void kin_peakg_reset() {
    kin_peak_g = 0.0f; kin_peak_axis = 'Z'; kin_peak_clipped = false;
    for (int i = 0; i < KIN_G_HIST_LEN; i++) kin_g_history[i] = 0.0f;
}

void kin_clinometer_zero() {
    pitch_zero_offset = atan2f(-kin_grav_x_g, sqrtf((kin_grav_y_g * kin_grav_y_g) + (kin_grav_z_g * kin_grav_z_g))) * KIN_RAD_TO_DEG;
    roll_zero_offset  = atan2f(kin_grav_y_g, kin_grav_z_g) * KIN_RAD_TO_DEG;
}

void kin_clinometer_clear_zero() { pitch_zero_offset = 0.0f; roll_zero_offset = 0.0f; }

void kin_set_stride_m(float meters) {
    kin_stride_m         = kin_clampf(meters, 0.40f, 1.30f);
    kin_daily_distance_m = (float)kin_daily_steps * kin_stride_m;
    Preferences prefs;
    prefs.begin("kin_data", false);
    prefs.putFloat("stride_m", kin_stride_m);
    prefs.end();
}

void kin_reset_daily_odometer() {
    kin_daily_steps = 0; kin_daily_distance_m = 0.0f; kin_active_seconds = 0; kin_runner_tier = 0;
}

void kin_check_midnight_reset(uint8_t hour, uint8_t minute) {
    if (hour == 0 && minute == 0) {
        if (!midnight_cleared) { kin_reset_daily_odometer(); midnight_cleared = true; }
    } else {
        midnight_cleared = false;
    }
}