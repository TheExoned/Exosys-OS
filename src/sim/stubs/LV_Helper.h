#pragma once
#include <lvgl.h>

static inline void beginLvglHelper(bool = false) {}
template <typename T>
static inline void beginLvglHelper(T&, bool = false) {}
