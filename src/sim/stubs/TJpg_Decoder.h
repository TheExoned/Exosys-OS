#pragma once
#include <stdint.h>

typedef int JRESULT;
#define JDR_OK 0

class TJpg_Decoder {
public:
    void setJpgScale(uint8_t) {}
    void setSwapBytes(bool) {}
    template <typename Cb>
    void setCallback(Cb) {}
    JRESULT drawJpg(int32_t, int32_t, const uint8_t*, uint32_t) { return JDR_OK; }
};

inline TJpg_Decoder TJpgDec;
