#pragma once
#include <stdint.h>

namespace UiTheme {

// Exact match to lgfx::color565(r, g, b): compile-time 16-bit RGB565 conversion
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

// Core Background & Surface Palette
constexpr uint16_t kBgCanvas       = rgb565(8, 10, 15);
constexpr uint16_t kBgHelp         = rgb565(8, 11, 17);
constexpr uint16_t kBgTopBar       = rgb565(10, 14, 21);
constexpr uint16_t kBgTabBar       = rgb565(13, 19, 28);
constexpr uint16_t kBgTabActive    = rgb565(22, 32, 46);
constexpr uint16_t kBgCard         = rgb565(12, 17, 24);
constexpr uint16_t kBgStrip        = rgb565(13, 20, 30);
constexpr uint16_t kBgToast        = rgb565(14, 21, 32);
constexpr uint16_t kBgRowSel       = rgb565(18, 28, 42);

// Borders & Dividers
constexpr uint16_t kBorderSubtle   = rgb565(24, 34, 48);
constexpr uint16_t kBorderCard     = rgb565(26, 36, 50);
constexpr uint16_t kBorderTab      = rgb565(28, 39, 54);
constexpr uint16_t kBorderSplash   = rgb565(36, 52, 74);

// Typography Hierarchy
constexpr uint16_t kTextBright     = rgb565(248, 250, 252);
constexpr uint16_t kTextPlatinum   = rgb565(226, 232, 240);
constexpr uint16_t kTextPrimary    = rgb565(203, 213, 225);
constexpr uint16_t kTextMuted      = rgb565(148, 163, 184);
constexpr uint16_t kTextDim        = rgb565(112, 128, 148);
constexpr uint16_t kTextDarkOnPill = rgb565(8, 10, 15);

// 8-Domain & Status Accents
constexpr uint16_t kCyan           = rgb565(56, 189, 248);  // SUB_GHZ / Primary Accent
constexpr uint16_t kSkyLight       = rgb565(125, 211, 252); // Hints / Badges
constexpr uint16_t kSkyBlue        = rgb565(96, 165, 250);  // GNSS_L1 / Scrollbars
constexpr uint16_t kMint           = rgb565(45, 212, 191);  // NFC_HF
constexpr uint16_t kEmerald        = rgb565(52, 211, 153);  // MW_2G4 / OK Status
constexpr uint16_t kLime           = rgb565(163, 230, 53);  // MW_24G
constexpr uint16_t kAmber          = rgb565(251, 146, 60);  // INFRARED
constexpr uint16_t kGold           = rgb565(251, 191, 36);  // Target Lock / Warning
constexpr uint16_t kViolet         = rgb565(192, 132, 252); // ULTRAVIOLET
constexpr uint16_t kRose           = rgb565(244, 114, 182); // ACOUSTIC
constexpr uint16_t kDanger         = rgb565(248, 113, 113); // Error / Critical Battery

// 4-step Display Brightness Table (cycled via 'V', auto-dims to kAutoDimBrightness after 45s)
constexpr uint8_t  kBrightnessLevels[4] = {48, 115, 195, 255};
constexpr uint8_t  kAutoDimBrightness   = 26;
constexpr uint32_t kAutoDimTimeoutMs    = 45000u;

// Fast integer-interpolated 5-stop RGB565 thermal/RF spectrogram LUT for 2D Waterfall (val: 0..100)
inline uint16_t waterfallColor(uint8_t val) {
    if (val <= 5u) {
        return rgb565(8, 12, 22);
    }
    if (val > 100u) val = 100u;

    uint8_t r = 0, g = 0, b = 0;
    if (val <= 28u) {
        // 6..28: Deep Navy -> Cobalt Blue
        uint16_t t = static_cast<uint16_t>(val - 6u) * 255u / 22u;
        r = static_cast<uint8_t>(10u + (20u * t) / 255u);
        g = static_cast<uint8_t>(24u + (86u * t) / 255u);
        b = static_cast<uint8_t>(68u + (148u * t) / 255u);
    } else if (val <= 54u) {
        // 29..54: Cobalt Blue -> Cyan / Emerald
        uint16_t t = static_cast<uint16_t>(val - 28u) * 255u / 26u;
        r = static_cast<uint8_t>(30u + (22u * t) / 255u);
        g = static_cast<uint8_t>(110u + (108u * t) / 255u);
        b = static_cast<uint8_t>(216u - (76u * t) / 255u);
    } else if (val <= 80u) {
        // 55..80: Emerald -> Gold / Amber
        uint16_t t = static_cast<uint16_t>(val - 54u) * 255u / 26u;
        r = static_cast<uint8_t>(52u + (200u * t) / 255u);
        g = static_cast<uint8_t>(218u - (48u * t) / 255u);
        b = static_cast<uint8_t>(140u - (108u * t) / 255u);
    } else {
        // 81..100: Amber -> Crimson / White-Hot Peak
        uint16_t t = static_cast<uint16_t>(val - 80u) * 255u / 20u;
        r = 252u;
        g = static_cast<uint8_t>(170u - (86u * t) / 255u + (t > 160u ? (t - 160u) : 0u));
        b = static_cast<uint8_t>(32u + (188u * t) / 255u);
    }
    return rgb565(r, g, b);
}

} // namespace UiTheme
