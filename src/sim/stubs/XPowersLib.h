#pragma once
#include <Arduino.h>
#include <Wire.h>

#define AXP2101_SLAVE_ADDRESS 0x34
#define XPOWERS_AXP2101_CHG_VOL_4V2 0

class XPowersAXP2101 {
public:
    bool begin(TwoWire&, uint8_t = AXP2101_SLAVE_ADDRESS, int = -1, int = -1) { return true; }
    void setChargeTargetVoltage(int) {}
    void disableTSPinMeasure() {}
    void enableBattDetection() {}
    void enableVbusVoltageMeasure() {}
    void enableBattVoltageMeasure() {}
    void enableSystemVoltageMeasure() {}
    int  getBatteryPercent() { return 88; }
    bool isVbusIn() { return false; }
    bool isCharging() { return false; }
    uint16_t getBattVoltage() { return 4120; }
    uint16_t getVbusVoltage() { return 0; }
    uint16_t getSystemVoltage() { return 4100; }
};
