#ifndef TIME_ENGINE_H
#define TIME_ENGINE_H

#include <Arduino.h>

extern volatile uint8_t sys_hour;
extern volatile uint8_t sys_min;
extern volatile uint8_t sys_sec;
extern volatile bool    time_is_gnss;

void init_time_engine();
void time_loop_handler();

// --- SISTEMA DE ALARMA Y AUDIO PCM COMPARTIDO ---
void trigger_alarm_test();
void abort_alarm();
bool is_alarm_active();
void process_alarm_state_machine();
void trigger_pcm_siren(bool max_volume);
void stop_pcm_siren();

#endif