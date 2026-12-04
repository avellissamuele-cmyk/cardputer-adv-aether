#pragma once
#include <stdint.h>
#include "SpectrumTypes.h"

namespace ConfigStore {

struct PersistedPrefs {
    uint32_t magic;
    uint16_t version;
    uint8_t  wifiMode;          // Wifi24gMode (0..2)
    uint8_t  subGhzPreset;      // SubGhzPreset (0..3)
    uint8_t  autoSquelch;       // 0 or 1
    int8_t   squelchMarginDb;   // 4..28
    int8_t   rssiThresholdDbm;  // -105..-45
    uint8_t  audioClickEnabled; // 0 or 1
    uint8_t  sdLoggingEnabled;  // 0 or 1
    uint8_t  brightnessIdx;     // 0..3
    uint8_t  sortMode;          // SourceSortMode (0..2)
    uint8_t  waterfallExpanded; // 0 or 1 ('T' in 2:SPETTRO)
    float    pathLossExponent;  // 1.8..3.8
    float    radarMaxRangeM;    // 2.0, 5.0, 15.0, 50.0
    uint32_t crc32;
};

// Load validated preferences from NVS into ModuleConfig & FilterConfig.
// Returns true if valid persisted preferences were found and applied; false if defaults were kept.
bool load(ModuleConfig& ioMods, FilterConfig& ioFilt);

// Save current user preferences to NVS with CRC32 integrity protection (call from Core 0).
bool save(const ModuleConfig& mods, const FilterConfig& filt);

} // namespace ConfigStore
