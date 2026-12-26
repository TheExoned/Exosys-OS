#pragma once
#include <lvgl.h>
#include <stdint.h>

// Fase 1 + 2: Splash circular (nivel Hub) + Profundidad Z-Axis + Obturador AMOLED
void ui_morph_open(lv_obj_t * from_btn, lv_color_t accent,
                   void (*load_target_cb)(void), const char * splash_label = NULL);
void ui_morph_play_close();
void ui_morph_clear_stack();
bool ui_morph_is_active();

// Toque elastico (micro-compresion al presionar + rebote al soltar)
void ui_attach_press_feel(lv_obj_t * obj);

// Scroll Wear OS (compresion y atenuacion cuadratica en bordes)
void ui_attach_wear_scroll(lv_obj_t * scroll_cont);