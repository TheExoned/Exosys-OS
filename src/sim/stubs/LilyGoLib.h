#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <lvgl.h>

#define POWER_SPEAK 1
#define I2S_MODE_STD 0
#define I2S_DATA_BIT_WIDTH_16BIT 16
#define I2S_SLOT_MODE_STEREO 2

struct BoschVirtualSensor {
    typedef uint8_t BoschSensorID;
    template <typename Cb>
    void onResultEvent(BoschSensorID, Cb, void* = nullptr) {}
    void configure(int, float, uint32_t = 0) {}
    void update() {}
};

struct SimAudioPlayer {
    bool begin(int = 0, int = 32000, int = 16, int = 2) { return true; }
    void end() {}
    size_t write(const uint8_t*, size_t n) { return n; }
};

class LilyGoUltra {
public:
    BoschVirtualSensor sensor;
    SimAudioPlayer player;
    int brightness = 255;

    void setDisplayParams(bool, bool) {}
    bool begin() { return true; }
    void setBrightness(int b) { brightness = b; }
    void powerControl(int, bool) {}

    template <typename T>
    uint8_t getPoint(T* x, T* y, uint8_t max_pts = 1) {
        int cnt = g_sim_touch_count;
        if (cnt <= 0) {
            if (!g_sim_mouse_down) return 0;
            if (x) x[0] = (T)g_sim_mouse_x;
            if (y) y[0] = (T)g_sim_mouse_y;
            return 1;
        }
        if (cnt > (int)max_pts) cnt = (int)max_pts;
        for (int i = 0; i < cnt; ++i) {
            if (x) x[i] = (T)g_sim_touch_x[i];
            if (y) y[i] = (T)g_sim_touch_y[i];
        }
        return (uint8_t)cnt;
    }
};

using LilyGoLib = LilyGoUltra;

inline LilyGoUltra _sim_lilygo_instance_obj;
inline LilyGoUltra& instance = _sim_lilygo_instance_obj;
