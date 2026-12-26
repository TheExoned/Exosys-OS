#pragma once
#include <Arduino.h>
#include <string>
#include <unordered_map>
#include <vector>
#include <cstring>

class Preferences {
    std::string ns;
    static std::unordered_map<std::string, std::string>& strStore() {
        static std::unordered_map<std::string, std::string> m;
        return m;
    }
    static std::unordered_map<std::string, std::vector<uint8_t>>& binStore() {
        static std::unordered_map<std::string, std::vector<uint8_t>> m;
        return m;
    }
    std::string k(const char* key) const { return ns + ":" + (key ? key : ""); }
public:
    bool begin(const char* name, bool = false, const char* = nullptr) { ns = name ? name : ""; return true; }
    void end() {}
    bool clear() { return true; }
    bool remove(const char* key) { strStore().erase(k(key)); binStore().erase(k(key)); return true; }
    bool isKey(const char* key) { return strStore().count(k(key)) || binStore().count(k(key)); }

    template <typename T>
    size_t putVal(const char* key, T val) {
        std::vector<uint8_t> b(sizeof(T));
        memcpy(b.data(), &val, sizeof(T));
        binStore()[k(key)] = b;
        return sizeof(T);
    }
    template <typename T>
    T getVal(const char* key, T defVal) {
        auto it = binStore().find(k(key));
        if (it == binStore().end() || it->second.size() != sizeof(T)) return defVal;
        T v;
        memcpy(&v, it->second.data(), sizeof(T));
        return v;
    }

    size_t putBool(const char* key, bool v) { return putVal<uint8_t>(key, v ? 1 : 0); }
    bool   getBool(const char* key, bool d = false) { return getVal<uint8_t>(key, d ? 1 : 0) != 0; }
    size_t putChar(const char* key, int8_t v) { return putVal(key, v); }
    int8_t getChar(const char* key, int8_t d = 0) { return getVal(key, d); }
    size_t putUChar(const char* key, uint8_t v) { return putVal(key, v); }
    uint8_t getUChar(const char* key, uint8_t d = 0) { return getVal(key, d); }
    size_t putShort(const char* key, int16_t v) { return putVal(key, v); }
    int16_t getShort(const char* key, int16_t d = 0) { return getVal(key, d); }
    size_t putUShort(const char* key, uint16_t v) { return putVal(key, v); }
    uint16_t getUShort(const char* key, uint16_t d = 0) { return getVal(key, d); }
    size_t putInt(const char* key, int32_t v) { return putVal(key, v); }
    int32_t getInt(const char* key, int32_t d = 0) { return getVal(key, d); }
    size_t putUInt(const char* key, uint32_t v) { return putVal(key, v); }
    uint32_t getUInt(const char* key, uint32_t d = 0) { return getVal(key, d); }
    size_t putLong(const char* key, int32_t v) { return putVal(key, v); }
    int32_t getLong(const char* key, int32_t d = 0) { return getVal(key, d); }
    size_t putULong(const char* key, uint32_t v) { return putVal(key, v); }
    uint32_t getULong(const char* key, uint32_t d = 0) { return getVal(key, d); }
    size_t putFloat(const char* key, float v) { return putVal(key, v); }
    float  getFloat(const char* key, float d = 0.0f) { return getVal(key, d); }
    size_t putDouble(const char* key, double v) { return putVal(key, v); }
    double getDouble(const char* key, double d = 0.0) { return getVal(key, d); }

    size_t putString(const char* key, const char* v) { std::string s = v ? v : ""; strStore()[k(key)] = s; return s.size(); }
    size_t putString(const char* key, const String& v) { return putString(key, v.c_str()); }
    String getString(const char* key, const String& d = String("")) {
        auto it = strStore().find(k(key));
        return (it == strStore().end()) ? d : String(it->second);
    }
    size_t putBytes(const char* key, const void* value, size_t len) {
        const uint8_t* p = (const uint8_t*)value;
        binStore()[k(key)] = std::vector<uint8_t>(p, p + len);
        return len;
    }
    size_t getBytesLength(const char* key) {
        auto it = binStore().find(k(key));
        return (it == binStore().end()) ? 0 : it->second.size();
    }
    size_t getBytes(const char* key, void* buf, size_t maxLen) {
        auto it = binStore().find(k(key));
        if (it == binStore().end()) return 0;
        size_t n = (it->second.size() < maxLen) ? it->second.size() : maxLen;
        memcpy(buf, it->second.data(), n);
        return n;
    }
};

