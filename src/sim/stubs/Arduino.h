#pragma once

#include <SDL2/SDL.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <math.h>
#include <ctype.h>
#include <time.h>

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#ifndef PROGMEM
#define PROGMEM
#endif
#ifndef F
#define F(x) (x)
#endif

#define HIGH 1
#define LOW  0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define SERIAL_8N1 0

typedef uint8_t byte;

// Puente de estado compartido con sim_main.cpp
extern volatile int  g_sim_mouse_x;
extern volatile int  g_sim_mouse_y;
extern volatile bool g_sim_mouse_down;
extern volatile bool g_sim_boot_btn_low;
extern volatile int  g_sim_touch_count;
extern volatile int  g_sim_touch_x[2];
extern volatile int  g_sim_touch_y[2];

static inline void pinMode(uint8_t, uint8_t) {}
static inline void digitalWrite(uint8_t, uint8_t) {}
static inline int  digitalRead(uint8_t pin) {
    if (pin == 0) return g_sim_boot_btn_low ? LOW : HIGH;
    return HIGH;
}

static inline uint32_t millis(void) { return SDL_GetTicks(); }
static inline uint32_t micros(void) {
    return (uint32_t)((SDL_GetPerformanceCounter() * 1000000ULL) / SDL_GetPerformanceFrequency());
}
static inline void delay(uint32_t ms) { SDL_Delay(ms); }
static inline void delayMicroseconds(uint32_t us) { if (us >= 1000) SDL_Delay(us / 1000); }
static inline float temperatureRead(void) { return 36.5f; }
static inline long random(long howbig) { return (howbig <= 0) ? 0 : (rand() % howbig); }
static inline long random(long howsmall, long howbig) {
    if (howsmall >= howbig) return howsmall;
    return howsmall + (rand() % (howbig - howsmall));
}

static inline void yield(void) {}

static inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
    if (in_max == in_min) return out_min;
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

// FreeRTOS provisto via <freertos/FreeRTOS.h>

#ifdef __cplusplus
#include <string>
#include <algorithm>

template <typename T, typename L>
static inline auto min(const T& a, const L& b) -> decltype((b < a) ? b : a) { return (b < a) ? b : a; }
template <typename T, typename L>
static inline auto max(const T& a, const L& b) -> decltype((a < b) ? b : a) { return (a < b) ? b : a; }

template <typename T, typename L, typename H>
static inline T constrain(T amt, L low, H high) {
    return (amt < (T)low) ? (T)low : ((amt > (T)high) ? (T)high : amt);
}

class String {
    std::string s;
public:
    String() = default;
    String(const char* c) : s(c ? c : "") {}
    String(const std::string& str) : s(str) {}
    String(char c) : s(1, c) {}
    String(int v) : s(std::to_string(v)) {}
    String(unsigned int v) : s(std::to_string(v)) {}
    String(long v) : s(std::to_string(v)) {}
    String(unsigned long v) : s(std::to_string(v)) {}
    String(float v, int dec = 2) { char b[32]; snprintf(b, sizeof(b), "%.*f", dec, v); s = b; }
    String(double v, int dec = 2) { char b[32]; snprintf(b, sizeof(b), "%.*f", dec, v); s = b; }

    const char* c_str() const { return s.c_str(); }
    size_t length() const { return s.length(); }
    bool isEmpty() const { return s.empty(); }
    char charAt(size_t i) const { return (i < s.size()) ? s[i] : 0; }
    char operator[](size_t i) const { return charAt(i); }

    bool startsWith(const String& p) const { return s.rfind(p.s, 0) == 0; }
    bool startsWith(const char* p) const { return p && s.rfind(p, 0) == 0; }
    bool endsWith(const String& suf) const {
        return s.size() >= suf.s.size() && s.compare(s.size() - suf.s.size(), suf.s.size(), suf.s) == 0;
    }
    bool endsWith(const char* suf) const { return suf && endsWith(String(suf)); }
    int indexOf(char c, size_t from = 0) const { size_t p = s.find(c, from); return p == std::string::npos ? -1 : (int)p; }
    int indexOf(const char* str, size_t from = 0) const { size_t p = str ? s.find(str, from) : std::string::npos; return p == std::string::npos ? -1 : (int)p; }
    int indexOf(const String& str, size_t from = 0) const { return indexOf(str.c_str(), from); }
    int lastIndexOf(char c) const { size_t p = s.rfind(c); return p == std::string::npos ? -1 : (int)p; }
    String substring(size_t from) const { return from >= s.size() ? String("") : String(s.substr(from)); }
    String substring(size_t from, size_t to) const {
        if (from >= s.size() || to <= from) return String("");
        return String(s.substr(from, to - from));
    }
    void trim() {
        while (!s.empty() && isspace((unsigned char)s.front())) s.erase(s.begin());
        while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back();
    }
    void toLowerCase() { for (auto& c : s) c = (char)tolower((unsigned char)c); }
    void toUpperCase() { for (auto& c : s) c = (char)toupper((unsigned char)c); }
    void replace(const String& find, const String& rep) {
        if (find.s.empty()) return;
        size_t pos = 0;
        while ((pos = s.find(find.s, pos)) != std::string::npos) {
            s.replace(pos, find.s.size(), rep.s);
            pos += rep.s.size();
        }
    }
    long toInt() const { return strtol(s.c_str(), nullptr, 10); }
    float toFloat() const { return strtof(s.c_str(), nullptr); }
    double toDouble() const { return strtod(s.c_str(), nullptr); }
    bool equalsIgnoreCase(const String& o) const {
        if (s.size() != o.s.size()) return false;
        for (size_t i = 0; i < s.size(); ++i)
            if (tolower((unsigned char)s[i]) != tolower((unsigned char)o.s[i])) return false;
        return true;
    }

    bool operator==(const char* rhs) const { return s == (rhs ? rhs : ""); }
    bool operator!=(const char* rhs) const { return !(*this == rhs); }
    bool operator==(const String& rhs) const { return s == rhs.s; }
    bool operator!=(const String& rhs) const { return s != rhs.s; }
    bool operator<(const String& rhs) const { return s < rhs.s; }
    String operator+(const String& rhs) const { return String(s + rhs.s); }
    String operator+(const char* rhs) const { return String(s + (rhs ? rhs : "")); }
    String& operator+=(const char* rhs) { if (rhs) s += rhs; return *this; }
    String& operator+=(const String& rhs) { s += rhs.s; return *this; }
    String& operator+=(char c) { s.push_back(c); return *this; }
    String& operator+=(int v) { s += std::to_string(v); return *this; }
};

static inline String operator+(const char* lhs, const String& rhs) {
    return String(lhs) + rhs;
}

class IPAddress {
    uint8_t oct[4];
public:
    IPAddress(uint8_t a = 0, uint8_t b = 0, uint8_t c = 0, uint8_t d = 0) { oct[0]=a; oct[1]=b; oct[2]=c; oct[3]=d; }
    uint8_t operator[](int i) const { return (i >= 0 && i < 4) ? oct[i] : 0; }
    uint8_t& operator[](int i) { return oct[i & 3]; }
    bool fromString(const char* addr) {
        int a,b,c,d;
        if (addr && sscanf(addr, "%d.%d.%d.%d", &a, &b, &c, &d) == 4) {
            oct[0]=a; oct[1]=b; oct[2]=c; oct[3]=d; return true;
        }
        return false;
    }
    String toString() const {
        char buf[24];
        snprintf(buf, sizeof(buf), "%u.%u.%u.%u", oct[0], oct[1], oct[2], oct[3]);
        return String(buf);
    }
    bool operator==(const IPAddress& o) const {
        return oct[0]==o.oct[0] && oct[1]==o.oct[1] && oct[2]==o.oct[2] && oct[3]==o.oct[3];
    }
    bool operator!=(const IPAddress& o) const { return !(*this == o); }
    explicit operator bool() const { return (oct[0] | oct[1] | oct[2] | oct[3]) != 0; }
};

class HardwareSerial {
    int port_num = 0;
    std::string rx_buf;
    size_t rx_pos = 0;
    uint32_t last_nmea_ms = 0;

    static void append_nmea(std::string& dst, const char* body) {
        uint8_t cs = 0;
        for (const char* p = body; *p; ++p) cs ^= (uint8_t)*p;
        char line[128];
        snprintf(line, sizeof(line), "$%s*%02X\r\n", body, cs);
        dst += line;
    }
public:
    HardwareSerial(int p = 0) : port_num(p) {}
    void setRxBufferSize(size_t) {}
    void begin(unsigned long, uint32_t = SERIAL_8N1, int = -1, int = -1) {}
    void end() {}
    size_t write(uint8_t) { return 1; }
    size_t write(const uint8_t*, size_t n) { return n; }
    void flush() {}
    int available() {
        if (port_num == 1) {
            uint32_t now = SDL_GetTicks();
            if (rx_pos >= rx_buf.size() && (last_nmea_ms == 0 || now - last_nmea_ms >= 1000)) {
                last_nmea_ms = now;
                time_t t = ::time(nullptr);
                struct tm* g = gmtime(&t);
                if (g) {
                    rx_buf.clear();
                    rx_pos = 0;
                    char b1[96], b2[96];
                    snprintf(b1, sizeof(b1),
                        "GPRMC,%02d%02d%02d.00,A,1932.6280,N,09654.6120,W,0.0,0.0,%02d%02d%02d,,,A",
                        g->tm_hour, g->tm_min, g->tm_sec,
                        g->tm_mday, g->tm_mon + 1, (g->tm_year + 1900) % 100);
                    snprintf(b2, sizeof(b2),
                        "GPGGA,%02d%02d%02d.00,1932.6280,N,09654.6120,W,1,12,0.9,1417.0,M,0.0,M,,",
                        g->tm_hour, g->tm_min, g->tm_sec);
                    append_nmea(rx_buf, b1);
                    append_nmea(rx_buf, b2);
                }
            }
            return (int)(rx_buf.size() - rx_pos);
        }
        return 0;
    }
    int read() {
        if (port_num == 1 && rx_pos < rx_buf.size()) return (unsigned char)rx_buf[rx_pos++];
        return -1;
    }
    void print(const char* s) { if (s) printf("%s", s); fflush(stdout); }
    void print(const String& s) { printf("%s", s.c_str()); fflush(stdout); }
    void print(int v) { printf("%d", v); fflush(stdout); }
    void println(const char* s = "") { printf("%s\n", s ? s : ""); fflush(stdout); }
    void println(const String& s) { printf("%s\n", s.c_str()); fflush(stdout); }
    void println(int v) { printf("%d\n", v); fflush(stdout); }
    void printf(const char* fmt, ...) {
        va_list args; va_start(args, fmt); vprintf(fmt, args); va_end(args); fflush(stdout);
    }
};

inline HardwareSerial Serial(0);

struct SimEspClass {
    uint32_t getHeapSize() const { return 320 * 1024; }
    uint32_t getFreeHeap() const { return 250000; }
    uint32_t getFreePsram() const { return 6 * 1024 * 1024; }
    uint32_t getPsramSize() const { return 8 * 1024 * 1024; }
    void restart() const {}
};
inline SimEspClass ESP;
#endif




