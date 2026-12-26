#pragma once
#include <Arduino.h>

class WiFiUDP {
public:
    uint8_t begin(uint16_t) { return 1; }
    void stop() {}
    int parsePacket() { return 0; }
    int available() { return 0; }
    int read() { return -1; }
    int read(uint8_t*, size_t) { return 0; }
    int read(char*, size_t) { return 0; }
    int beginPacket(IPAddress, uint16_t) { return 1; }
    int beginPacket(const char*, uint16_t) { return 1; }
    size_t write(uint8_t) { return 1; }
    size_t write(const uint8_t*, size_t n) { return n; }
    size_t print(const char* s) { return s ? strlen(s) : 0; }
    int endPacket() { return 1; }
    IPAddress remoteIP() const { return IPAddress(0,0,0,0); }
    uint16_t remotePort() const { return 0; }
    void flush() {}
};
