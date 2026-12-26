#pragma once
#include <Arduino.h>
#include <string>
#include <vector>

class NimBLEAddress {
public:
    std::string toString() const { return "00:00:00:00:00:00"; }
    explicit operator std::string() const { return toString(); }
};

class NimBLEUUID {
public:
    NimBLEUUID(const char* = "") {}
    NimBLEUUID(uint16_t) {}
    std::string toString() const { return ""; }
};

class NimBLEAdvertisedDevice {
public:
    std::string getName() const { return ""; }
    bool haveName() const { return false; }
    NimBLEAddress getAddress() const { return NimBLEAddress(); }
    int getRSSI() const { return -70; }
    bool haveManufacturerData() const { return false; }
    std::string getManufacturerData() const { return ""; }
    bool haveServiceData() const { return false; }
    std::string getServiceData(int = 0) const { return ""; }
    bool isAdvertisingService(const NimBLEUUID&) const { return false; }
    const uint8_t* getPayload() const { return nullptr; }
    size_t getPayloadLength() const { return 0; }
};

class NimBLEScanCallbacks {
public:
    virtual ~NimBLEScanCallbacks() = default;
    virtual void onResult(const NimBLEAdvertisedDevice*) {}
    virtual void onDiscovered(const NimBLEAdvertisedDevice*) {}
};

class NimBLEScan {
public:
    void setScanCallbacks(NimBLEScanCallbacks*, bool = false) {}
    void setActiveScan(bool) {}
    void setInterval(uint16_t) {}
    void setWindow(uint16_t) {}
    void setDuplicateFilter(bool) {}
    void setMaxResults(uint8_t) {}
    bool start(uint32_t, bool = false, bool = true) { return true; }
    bool stop() { return true; }
    bool isScanning() const { return false; }
    void clearResults() {}
};

class NimBLEDevice {
public:
    static void init(const std::string& = "") {}
    static void deinit(bool = false) {}
    static void setPower(int) {}
    static NimBLEScan* getScan() { static NimBLEScan s; return &s; }
};
