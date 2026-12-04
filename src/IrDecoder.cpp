#include "IrDecoder.h"
#include <stdio.h>

namespace {

inline bool inUs(uint16_t val, uint16_t lo, uint16_t hi) {
    return val >= lo && val <= hi;
}

} // namespace

namespace IrDecoder {

bool decodePulseFrame(const uint16_t* dur, size_t count,
                      char* outLabel, size_t labelSize,
                      char* outCode,  size_t codeSize,
                      char* outProto, size_t protoSize,
                      bool& outIsRepeat) {
    outIsRepeat = false;
    if (!dur || count < 3) return false;

    // 1) NEC / NEC-Extended / NEC Repeat (9000 us Mark + 4500 us Space / 2250 us Repeat)
    if (inUs(dur[0], 7500, 10500)) {
        if (count >= 3 && inUs(dur[1], 1800, 2750) && inUs(dur[2], 350, 850)) {
            outIsRepeat = true;
            snprintf(outLabel, labelSize, "U002 NEC");
            snprintf(outCode,  codeSize,  "NEC REPEAT");
            snprintf(outProto, protoSize, "IR NEC Repeat");
            return true;
        }
        if (count >= 67 && inUs(dur[1], 3600, 5300)) {
            uint32_t bits = 0;
            bool ok = true;
            for (int b = 0; b < 32; ++b) {
                uint16_t mk = dur[2 + b * 2];
                uint16_t sp = dur[3 + b * 2];
                if (!inUs(mk, 300, 850)) { ok = false; break; }
                if (inUs(sp, 1150, 2250))      bits |= (1UL << b);
                else if (!inUs(sp, 280, 950))  { ok = false; break; }
            }
            if (ok) {
                uint8_t a0 = static_cast<uint8_t>(bits & 0xFFu);
                uint8_t a1 = static_cast<uint8_t>((bits >> 8) & 0xFFu);
                uint8_t c0 = static_cast<uint8_t>((bits >> 16) & 0xFFu);
                if ((a0 ^ a1) == 0xFFu) {
                    snprintf(outLabel, labelSize, "U002 NEC");
                    snprintf(outCode,  codeSize,  "NEC A:0x%02X C:0x%02X", a0, c0);
                    snprintf(outProto, protoSize, "IR NEC 38kHz");
                } else {
                    uint16_t addr16 = static_cast<uint16_t>(a0) | (static_cast<uint16_t>(a1) << 8);
                    snprintf(outLabel, labelSize, "U002 NEC-Ext");
                    snprintf(outCode,  codeSize,  "NECX %04X C:0x%02X", addr16, c0);
                    snprintf(outProto, protoSize, "IR NEC-Ext");
                }
                return true;
            }
        }
    }

    // 2) Samsung 32-bit (4500 us Mark + 4500 us Space + 32 bits LSB-first)
    if (count >= 67 && inUs(dur[0], 3800, 5300) && inUs(dur[1], 3800, 5300)) {
        uint32_t bits = 0;
        bool ok = true;
        for (int b = 0; b < 32; ++b) {
            uint16_t mk = dur[2 + b * 2];
            uint16_t sp = dur[3 + b * 2];
            if (!inUs(mk, 300, 850)) { ok = false; break; }
            if (inUs(sp, 1150, 2250))      bits |= (1UL << b);
            else if (!inUs(sp, 280, 950))  { ok = false; break; }
        }
        if (ok) {
            uint8_t addr = static_cast<uint8_t>(bits & 0xFFu);
            uint8_t cmd  = static_cast<uint8_t>((bits >> 16) & 0xFFu);
            snprintf(outLabel, labelSize, "U002 SAMSUNG");
            snprintf(outCode,  codeSize,  "SAM A:0x%02X C:0x%02X", addr, cmd);
            snprintf(outProto, protoSize, "IR Samsung");
            return true;
        }
    }

    // 3) Sony SIRC 12 / 15 / 20-bit (2400 us Header Mark + 600 us Space, pulse-width Marks)
    if (count >= 25 && inUs(dur[0], 1950, 2850) && inUs(dur[1], 350, 900)) {
        size_t availBits = (count - 1) / 2;
        uint8_t targetBits = (availBits >= 20) ? 20 : ((availBits >= 15) ? 15 : 12);
        uint32_t bits = 0;
        bool ok = true;
        for (uint8_t b = 0; b < targetBits; ++b) {
            uint16_t mk = dur[2 + b * 2];
            if (b + 1 < targetBits && !inUs(dur[3 + b * 2], 300, 950)) {
                ok = false;
                break;
            }
            if (inUs(mk, 950, 1650))       bits |= (1UL << b);
            else if (!inUs(mk, 350, 900))  { ok = false; break; }
        }
        if (ok) {
            uint8_t cmd  = static_cast<uint8_t>(bits & 0x7Fu);
            uint8_t addr = static_cast<uint8_t>((bits >> 7) & 0xFFu);
            snprintf(outLabel, labelSize, "U002 SONY");
            snprintf(outCode,  codeSize,  "SIRC%u A:%02X C:0x%02X", targetBits, addr, cmd);
            snprintf(outProto, protoSize, "IR Sony SIRC");
            return true;
        }
    }

    // 4) Philips RC5 (14-bit Manchester bi-phase, half-bit T ~ 889 us)
    if (count >= 13 && count <= 31 && inUs(dur[0], 550, 2150)) {
        uint8_t halfBits[36] = {0};
        size_t  hbLen = 0;
        // Prepend initial Space half-bit of Start Bit S1 (0 -> 1 transition = logic 1)
        halfBits[hbLen++] = 0;
        bool ok = true;
        for (size_t i = 0; i < count && hbLen < 32; ++i) {
            uint8_t level = (i % 2 == 0) ? 1 : 0; // 1 = Mark, 0 = Space
            if (inUs(dur[i], 550, 1320)) {
                halfBits[hbLen++] = level;
            } else if (inUs(dur[i], 1321, 2250) && hbLen + 1 < 34) {
                halfBits[hbLen++] = level;
                halfBits[hbLen++] = level;
            } else {
                ok = false;
                break;
            }
        }
        if (ok && hbLen == 27) {
            halfBits[hbLen++] = 0; // Trailing idle Space half-bit
        }
        if (ok && hbLen >= 28) {
            uint16_t rc5 = 0;
            for (int b = 0; b < 14; ++b) {
                uint8_t h0 = halfBits[b * 2];
                uint8_t h1 = halfBits[b * 2 + 1];
                if (h0 == 0 && h1 == 1)      rc5 = static_cast<uint16_t>((rc5 << 1) | 1u);
                else if (h0 == 1 && h1 == 0) rc5 = static_cast<uint16_t>(rc5 << 1);
                else { ok = false; break; }
            }
            if (ok && ((rc5 >> 13) & 1u) == 1u) {
                uint8_t field = static_cast<uint8_t>((rc5 >> 12) & 1u);
                uint8_t addr  = static_cast<uint8_t>((rc5 >> 6) & 0x1Fu);
                uint8_t cmd   = static_cast<uint8_t>((rc5 & 0x3Fu) | (field ? 0u : 0x40u));
                snprintf(outLabel, labelSize, "U002 RC5");
                snprintf(outCode,  codeSize,  "RC5 A:0x%02X C:0x%02X", addr, cmd);
                snprintf(outProto, protoSize, "IR Philips RC5");
                return true;
            }
        }
    }

    // 5) Fallback RAW 38 kHz burst telemetry
    uint32_t totalUs = 0;
    for (size_t i = 0; i < count; ++i) totalUs += dur[i];
    unsigned pulses = static_cast<unsigned>((count + 1) / 2);
    unsigned ms     = static_cast<unsigned>((totalUs + 500u) / 1000u);
    snprintf(outLabel, labelSize, "U002 IR 38k");
    snprintf(outCode,  codeSize,  "RAW %up %ums", pulses > 99u ? 99u : pulses, ms > 999u ? 999u : ms);
    snprintf(outProto, protoSize, "RAW 38kHz");
    return true;
}

} // namespace IrDecoder
