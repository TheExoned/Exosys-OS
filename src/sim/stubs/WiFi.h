#pragma once
#include <Arduino.h>

typedef enum { WL_IDLE_STATUS = 0, WL_NO_SSID_AVAIL, WL_SCAN_COMPLETED, WL_CONNECTED = 3, WL_CONNECT_FAILED, WL_CONNECTION_LOST, WL_DISCONNECTED = 6 } wl_status_t;
typedef enum { WIFI_OFF = 0, WIFI_STA = 1, WIFI_AP = 2, WIFI_AP_STA = 3 } wifi_mode_t;
typedef enum { WIFI_AUTH_OPEN = 0, WIFI_AUTH_WEP, WIFI_AUTH_WPA_PSK, WIFI_AUTH_WPA2_PSK, WIFI_AUTH_WPA_WPA2_PSK } wifi_auth_mode_t;
#define WIFI_SCAN_RUNNING -1
#define WIFI_SCAN_FAILED  -2

int16_t sim_wifi_scan_start(bool async, bool show_hidden);
int16_t sim_wifi_scan_complete();
void    sim_wifi_scan_delete();
void    sim_wifi_get_ssid(int idx, char* out, size_t max_len);
int32_t sim_wifi_get_rssi(int idx);
int     sim_wifi_get_auth(int idx);

class WiFiClient {
public:
    bool connected() { return false; }
    int available() { return 0; }
    int read() { return -1; }
    int read(uint8_t*, size_t) { return 0; }
    size_t readBytes(uint8_t*, size_t) { return 0; }
    size_t readBytes(char*, size_t) { return 0; }
    size_t write(const uint8_t*, size_t n) { return n; }
    size_t write(uint8_t) { return 1; }
    void print(const char*) {}
    void println(const char* = "") {}
    void setNoDelay(bool) {}
    void stop() {}
    void setTimeout(uint32_t) {}
    explicit operator bool() const { return false; }
};

class WiFiServer {
public:
    WiFiServer(uint16_t = 80) {}
    void begin(uint16_t = 0) {}
    void setNoDelay(bool) {}
    void stop() {}
    void end() {}
    WiFiClient available() { return WiFiClient(); }
    WiFiClient accept() { return WiFiClient(); }
};

class WiFiClass {
    wifi_mode_t cur_mode = WIFI_OFF;
public:
    bool mode(wifi_mode_t m) { cur_mode = m; return true; }
    wifi_mode_t getMode() const { return cur_mode; }
    wl_status_t begin(const char*, const char* = nullptr) { return WL_DISCONNECTED; }
    bool disconnect(bool = false, bool = false) { return true; }
    wl_status_t status() const { return WL_DISCONNECTED; }
    IPAddress localIP() const { return IPAddress(127, 0, 0, 1); }
    IPAddress gatewayIP() const { return IPAddress(127, 0, 0, 1); }
    String SSID() const { return String(""); }
    String SSID(int i) const {
        char buf[64];
        sim_wifi_get_ssid(i, buf, sizeof(buf));
        return String(buf);
    }
    int32_t RSSI() const { return -60; }
    int32_t RSSI(int i) const { return sim_wifi_get_rssi(i); }
    wifi_auth_mode_t encryptionType(int i) const { return (wifi_auth_mode_t)sim_wifi_get_auth(i); }
    int16_t scanNetworks(bool async = false, bool show_hidden = false, bool = false, uint32_t = 300, uint8_t = 0, const char* = nullptr) {
        return sim_wifi_scan_start(async, show_hidden);
    }
    int16_t scanComplete() const { return sim_wifi_scan_complete(); }
    void scanDelete() { sim_wifi_scan_delete(); }
    void persistent(bool) {}
    void setAutoReconnect(bool) {}
    void setSleep(bool) {}
};

inline WiFiClass WiFi;
