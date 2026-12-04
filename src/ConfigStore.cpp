#include "ConfigStore.h"
#include <Preferences.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

constexpr uint32_t    kPrefsMagic   = 0xAE74E224u;
constexpr uint16_t    kPrefsVersion = 1u;
constexpr const char* kPrefsNs      = "aether_cfg";
constexpr const char* kPrefsKey     = "prefs_v1";

uint32_t computeCrc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (-(crc & 1u)));
        }
    }
    return ~crc;
}

bool isValidRangeM(float r) {
    return (fabsf(r - 2.0f) < 0.1f)  ||
           (fabsf(r - 5.0f) < 0.1f)  ||
           (fabsf(r - 15.0f) < 0.1f) ||
           (fabsf(r - 50.0f) < 0.1f);
}

} // namespace

namespace ConfigStore {

bool load(ModuleConfig& ioMods, FilterConfig& ioFilt) {
    Preferences prefs;
    if (!prefs.begin(kPrefsNs, true)) {
        return false;
    }

    PersistedPrefs blob{};
    size_t got = prefs.getBytes(kPrefsKey, &blob, sizeof(blob));
    prefs.end();

    if (got != sizeof(blob)) return false;
    if (blob.magic != kPrefsMagic || blob.version != kPrefsVersion) return false;

    uint32_t expectedCrc = computeCrc32(reinterpret_cast<const uint8_t*>(&blob),
                                        offsetof(PersistedPrefs, crc32));
    if (blob.crc32 != expectedCrc) return false;

    // Strict range validation against malformed or corrupted NVS entries
    if (blob.wifiMode > 2u) return false;
    if (blob.subGhzPreset >= static_cast<uint8_t>(SubGhzPreset::COUNT)) return false;
    if (blob.squelchMarginDb < 4 || blob.squelchMarginDb > 28) return false;
    if (blob.rssiThresholdDbm < -105 || blob.rssiThresholdDbm > -45) return false;
    if (blob.brightnessIdx > 3u) return false;
    if (blob.sortMode >= static_cast<uint8_t>(SourceSortMode::COUNT)) return false;
    if (!isfinite(blob.pathLossExponent) || blob.pathLossExponent < 1.8f || blob.pathLossExponent > 3.8f) return false;
    if (!isfinite(blob.radarMaxRangeM) || !isValidRangeM(blob.radarMaxRangeM)) return false;

    ioMods.wifiMode          = static_cast<Wifi24gMode>(blob.wifiMode);
    ioMods.audioClickEnabled = (blob.audioClickEnabled != 0);
    ioMods.sdLoggingEnabled  = (blob.sdLoggingEnabled != 0);
    ioMods.brightnessIdx     = blob.brightnessIdx;

    ioFilt.subGhzPreset      = static_cast<SubGhzPreset>(blob.subGhzPreset);
    switch (ioFilt.subGhzPreset) {
        case SubGhzPreset::BAND_315: ioFilt.subGhzFreqMHz = 315.00f; break;
        case SubGhzPreset::BAND_433: ioFilt.subGhzFreqMHz = 433.92f; break;
        case SubGhzPreset::BAND_868: ioFilt.subGhzFreqMHz = 868.35f; break;
        case SubGhzPreset::BAND_915: ioFilt.subGhzFreqMHz = 915.00f; break;
        default: break;
    }
    ioFilt.autoSquelch       = (blob.autoSquelch != 0);
    ioFilt.squelchMarginDb   = blob.squelchMarginDb;
    ioFilt.rssiThresholdDbm  = blob.rssiThresholdDbm;
    ioFilt.pathLossExponent  = blob.pathLossExponent;
    ioFilt.radarMaxRangeM    = blob.radarMaxRangeM;
    ioFilt.sortMode          = static_cast<SourceSortMode>(blob.sortMode);
    ioFilt.waterfallExpanded = (blob.waterfallExpanded != 0);
    return true;
}

bool save(const ModuleConfig& mods, const FilterConfig& filt) {
    PersistedPrefs blob{};
    blob.magic             = kPrefsMagic;
    blob.version           = kPrefsVersion;
    blob.wifiMode          = static_cast<uint8_t>(mods.wifiMode);
    blob.subGhzPreset      = static_cast<uint8_t>(filt.subGhzPreset);
    blob.autoSquelch       = filt.autoSquelch ? 1u : 0u;
    blob.squelchMarginDb   = filt.squelchMarginDb;
    blob.rssiThresholdDbm  = filt.rssiThresholdDbm;
    blob.audioClickEnabled = mods.audioClickEnabled ? 1u : 0u;
    blob.sdLoggingEnabled  = mods.sdLoggingEnabled ? 1u : 0u;
    blob.brightnessIdx     = (mods.brightnessIdx <= 3u) ? mods.brightnessIdx : 2u;
    blob.sortMode          = static_cast<uint8_t>(filt.sortMode);
    blob.waterfallExpanded = filt.waterfallExpanded ? 1u : 0u;
    blob.pathLossExponent  = filt.pathLossExponent;
    blob.radarMaxRangeM    = filt.radarMaxRangeM;
    blob.crc32             = computeCrc32(reinterpret_cast<const uint8_t*>(&blob),
                                          offsetof(PersistedPrefs, crc32));

    Preferences prefs;
    if (!prefs.begin(kPrefsNs, false)) {
        return false;
    }

    // Avoid unnecessary NVS Flash wear if bytes are identical
    PersistedPrefs existing{};
    if (prefs.getBytes(kPrefsKey, &existing, sizeof(existing)) == sizeof(existing) &&
        memcmp(&existing, &blob, sizeof(blob)) == 0) {
        prefs.end();
        return true;
    }

    size_t written = prefs.putBytes(kPrefsKey, &blob, sizeof(blob));
    prefs.end();
    return (written == sizeof(blob));
}

} // namespace ConfigStore
