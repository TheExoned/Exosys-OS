#pragma once
#include <Arduino.h>

class TinyGPSPlus {
public:
    struct Location {
        bool updated = false;
        bool isValid() const { return true; }
        bool isUpdated() const { return updated; }
        double lat() const { return 19.5438; }
        double lng() const { return -96.9102; }
        uint32_t age() const { return 100; }
    } location;

    struct Altitude {
        bool isValid() const { return true; }
        double meters() const { return 1417.0; }
        uint32_t age() const { return 100; }
    } altitude;

    struct Speed {
        bool isValid() const { return true; }
        double kmph() const { return 0.0; }
        double mps() const { return 0.0; }
        uint32_t age() const { return 100; }
    } speed;

    struct HDOP {
        bool isValid() const { return true; }
        double hdop() const { return 0.9; }
        int32_t value() const { return 90; }
        uint32_t age() const { return 100; }
    } hdop;

    struct Satellites {
        bool isValid() const { return true; }
        uint32_t value() const { return 12; }
        uint32_t age() const { return 100; }
    } satellites;

    struct Time {
        bool updated = false;
        bool isValid() const { return true; }
        bool isUpdated() const { return updated; }
        uint32_t age() const { return 100; }
        uint8_t hour() const { time_t t = ::time(nullptr); struct tm* g = gmtime(&t); return g ? (uint8_t)g->tm_hour : 0; }
        uint8_t minute() const { time_t t = ::time(nullptr); struct tm* g = gmtime(&t); return g ? (uint8_t)g->tm_min : 0; }
        uint8_t second() const { time_t t = ::time(nullptr); struct tm* g = gmtime(&t); return g ? (uint8_t)g->tm_sec : 0; }
    } time;

    struct Date {
        bool updated = false;
        bool isValid() const { return true; }
        bool isUpdated() const { return updated; }
        uint32_t age() const { return 100; }
        uint16_t year() const { time_t t = ::time(nullptr); struct tm* g = gmtime(&t); return g ? (uint16_t)(g->tm_year + 1900) : 2026; }
        uint8_t month() const { time_t t = ::time(nullptr); struct tm* g = gmtime(&t); return g ? (uint8_t)(g->tm_mon + 1) : 1; }
        uint8_t day() const { time_t t = ::time(nullptr); struct tm* g = gmtime(&t); return g ? (uint8_t)g->tm_mday : 1; }
    } date;

    struct Course {
        bool isValid() const { return true; }
        double deg() const { return 0.0; }
        uint32_t age() const { return 100; }
    } course;

    bool encode(char c) {
        if (c == '\n') {
            location.updated = true;
            time.updated = true;
            date.updated = true;
            return true;
        }
        return false;
    }
};
