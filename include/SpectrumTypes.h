#pragma once
#include <Arduino.h>
#include <math.h>
#include <stdint.h>

// ============================================================================
// SPECTRUM DOMAINS, MODULE IDS, SORT MODES & TELEMETRY TYPES (v2.3)
// ============================================================================

enum class SignalDomain : uint8_t {
    ALL = 0,     // Omni-spectrum fusion across all detected active sources
    NFC_HF,      // 13.56 MHz HF Magnetic Field (Cap CC1101 ST25R3916, auto-tared)
    SUB_GHZ,     // 300 - 928 MHz UHF/ISM/LoRa (Cap CC1101 / Cap LoRa-1262 SX1262)
    GNSS_L1,     // 1575.42 MHz L1/B1/E1 Satellites (Cap LoRa-1262 ATGM336H)
    MW_2G4,      // 2400 - 2483.5 MHz S-Band (802.11 Promiscuous/AP + NimBLE 5.0)
    MW_24G,      // 24.0 - 24.25 GHz K-Band FMCW Radar (Grove HLK-LD2410)
    INFRARED,    // 780 nm - 14 um Optical/Thermal IR (Unit IR U002 / ToF / TMOS PIR)
    ULTRAVIOLET, // 240 - 400 nm UVA/UVB (LTR390 / VEML6075 / GUVA-S12SD)
    ACOUSTIC,    // 100 Hz - 21 kHz Audio & Ultrasonic (Onboard ES8311 MEMS Mic)
    COUNT
};

// Typed identifiers for the 14 controllable hardware/software modules in 3:MODULI
enum class ModuleId : uint8_t {
    REAR_CAP = 0,
    WIFI_2G4,
    BLE_5,
    MEMS_MIC,
    IMU_COMPASS,
    SUB_GHZ,
    NFC_13M,
    GNSS_L1,
    RADAR_24G,
    UNIT_IR_U002,
    IR_BEACON_TX,
    UV_SENSOR,
    AUDIO_SONAR,
    SD_LOGGER,
    COUNT
};

// Dynamic ordering modes for 4:LISTA ('O' key)
enum class SourceSortMode : uint8_t {
    DISTANCE = 0, // Closest estimated metric distance first (default)
    STRENGTH_DBM, // Strongest RSSI / equivalent dBm first
    RECENT,       // Most recently active emitter first
    COUNT
};

// Rear EXT 2.54-14P Cap selection (mutually exclusive physical slot)
enum class RearCapMode : uint8_t {
    NONE = 0,
    CAP_CC1101_U219,   // TI CC1101 (315/433/868/915 MHz) + ST25R3916 NFC (13.56 MHz)
    CAP_LORA1262_U214  // Semtech SX1262 (868-923 MHz) + PI4IOE5V6408 + ATGM336H GNSS
};

// 2.4 GHz Wi-Fi acquisition engine mode
enum class Wifi24gMode : uint8_t {
    HYBRID = 0,     // Continuous esp_wifi_set_promiscuous fast hop/lock + fast boot & periodic AP scan
    PROMISCUOUS,    // Pure passive 802.11 promiscuous sniffer (Clients, IoT, Video, Drones, ESP-NOW)
    AP_ONLY         // Classic WiFi.scanNetworks() Access Point scanner
};

// Sub-GHz preset bands matching Cap CC1101 SP3T switch & Cap LoRa-1262
enum class SubGhzPreset : uint8_t {
    BAND_315 = 0, // 315.00 MHz (CC1101 only)
    BAND_433 = 1, // 433.92 MHz (CC1101 only)
    BAND_868 = 2, // 868.35 MHz (CC1101 & SX1262 EU ISM)
    BAND_915 = 3, // 915.00 MHz (CC1101 & SX1262 US/AU/Mesh)
    COUNT
};

// Classified ambient environment context
enum class EnvironmentProfile : uint8_t {
    QUIET_CHAMBER = 0, // Very low RF/optical/acoustic floor
    INDOOR_HOME,       // Moderate 2.4 GHz Wi-Fi/BLE & indoor emitters
    DENSE_OFFICE,      // High 2.4 GHz microwave client/AP/BLE density
    INDUSTRIAL_RF,     // Strong Sub-GHz / LoRa / 24 GHz radar / ESP-NOW activity
    OUTDOOR_SOLAR      // GNSS sky lock and/or significant UV irradiance
};

// Detected UV sensor model
enum class UvSensorModel : uint8_t {
    NONE = 0,
    LTR390_I2C,
    VEML6075_I2C,
    GUVA_ANALOG
};

// WiGLE CSV v1.4 wireless authentication / radio classification
enum class WigleAuthType : uint8_t {
    NONE          = 0, // Client station (Probe Req / STA) or non-WiGLE domain
    WIFI_OPEN     = 1, // [ESS]
    WIFI_WEP      = 2, // [WEP][ESS]
    WIFI_WPA_PSK  = 3, // [WPA-PSK-CCMP+TKIP][ESS]
    WIFI_WPA2_PSK = 4, // [WPA2-PSK-CCMP][ESS]
    WIFI_WPA3_SAE = 5, // [WPA3-SAE-CCMP][ESS]
    WIFI_WPA2_ENT = 6, // [WPA2-EAP-CCMP][ESS]
    BLE_ADV       = 7  // [BLE] (Type = BLE)
};

// Centralized display, GIS & CSV strings shared between MinimalUI and SdLogger
namespace SpectrumNames {

inline const char* domainShort(SignalDomain d) {
    switch (d) {
        case SignalDomain::ALL:         return "TUTTE";
        case SignalDomain::NFC_HF:      return "NFC";
        case SignalDomain::SUB_GHZ:     return "SUBG";
        case SignalDomain::GNSS_L1:     return "GNSS";
        case SignalDomain::MW_2G4:      return "2.4G";
        case SignalDomain::MW_24G:      return "24G";
        case SignalDomain::INFRARED:    return "IR";
        case SignalDomain::ULTRAVIOLET: return "UV";
        case SignalDomain::ACOUSTIC:    return "ACUST";
        default:                        return "TUTTE";
    }
}

inline const char* domainFullTitle(SignalDomain d) {
    switch (d) {
        case SignalDomain::MW_2G4:      return "MICROONDE 2.4 GHz (Wi-Fi 802.11 & BLE 5.0)";
        case SignalDomain::SUB_GHZ:     return "RADIO SUB-1 GHz (CC1101 / SX1262 LoRa)";
        case SignalDomain::NFC_HF:      return "CAMPO MAGNETICO HF 13.56 MHz (NFC / RFID)";
        case SignalDomain::GNSS_L1:     return "SATELLITI GNSS L1 1575.42 MHz";
        case SignalDomain::MW_24G:      return "RADAR FMCW 24 GHz (HLK-LD2410)";
        case SignalDomain::INFRARED:    return "OTTICO INFRAROSSO (Unit IR U002 940nm / ToF / TMOS)";
        case SignalDomain::ULTRAVIOLET: return "ULTRAVIOLETTO UVA/UVB";
        case SignalDomain::ACOUSTIC:    return "ACUSTICO & ULTRASUONI MEMS (ES8311)";
        default:                        return "ALTRO";
    }
}

inline const char* domainHexColor(SignalDomain d) {
    switch (d) {
        case SignalDomain::SUB_GHZ:     return "#38bdf8";
        case SignalDomain::NFC_HF:      return "#2dd4bf";
        case SignalDomain::GNSS_L1:     return "#60a5fa";
        case SignalDomain::MW_2G4:      return "#34d399";
        case SignalDomain::MW_24G:      return "#a3e635";
        case SignalDomain::INFRARED:    return "#fb923c";
        case SignalDomain::ULTRAVIOLET: return "#c084fc";
        case SignalDomain::ACOUSTIC:    return "#f472b6";
        default:                        return "#e2e8f0";
    }
}

// KML 2.2 uses 32-bit hex in AABBGGRR byte order
inline const char* domainKmlColor(SignalDomain d) {
    switch (d) {
        case SignalDomain::SUB_GHZ:     return "fff8bd38";
        case SignalDomain::NFC_HF:      return "ffbfd42d";
        case SignalDomain::GNSS_L1:     return "fffaa560";
        case SignalDomain::MW_2G4:      return "ff99d334";
        case SignalDomain::MW_24G:      return "ff35e6a3";
        case SignalDomain::INFRARED:    return "ff3c92fb";
        case SignalDomain::ULTRAVIOLET: return "fffc84c0";
        case SignalDomain::ACOUSTIC:    return "ffb672f4";
        default:                        return "fff0e8e2";
    }
}

inline const char* wigleAuth(WigleAuthType a) {
    switch (a) {
        case WigleAuthType::WIFI_OPEN:     return "[ESS]";
        case WigleAuthType::WIFI_WEP:      return "[WEP][ESS]";
        case WigleAuthType::WIFI_WPA_PSK:  return "[WPA-PSK-CCMP+TKIP][ESS]";
        case WigleAuthType::WIFI_WPA2_PSK: return "[WPA2-PSK-CCMP][ESS]";
        case WigleAuthType::WIFI_WPA3_SAE: return "[WPA3-SAE-CCMP][ESS]";
        case WigleAuthType::WIFI_WPA2_ENT: return "[WPA2-EAP-CCMP][ESS]";
        case WigleAuthType::BLE_ADV:       return "[BLE]";
        default:                           return "";
    }
}

inline const char* envProfile(EnvironmentProfile p) {
    switch (p) {
        case EnvironmentProfile::QUIET_CHAMBER: return "QUIETO";
        case EnvironmentProfile::INDOOR_HOME:   return "INTERNO";
        case EnvironmentProfile::DENSE_OFFICE:  return "DENSO";
        case EnvironmentProfile::INDUSTRIAL_RF: return "ALTA-RF";
        case EnvironmentProfile::OUTDOOR_SOLAR: return "ESTERNO";
        default:                                return "ATTIVO";
    }
}

inline const char* wifiMode(Wifi24gMode mode) {
    switch (mode) {
        case Wifi24gMode::HYBRID:      return "SNIFF+AP";
        case Wifi24gMode::PROMISCUOUS: return "SNIFFER";
        case Wifi24gMode::AP_ONLY:     return "SOLO AP";
        default:                       return "SNIFF+AP";
    }
}

inline const char* sortMode(SourceSortMode mode) {
    switch (mode) {
        case SourceSortMode::DISTANCE:     return "DISTANZA";
        case SourceSortMode::STRENGTH_DBM: return "POTENZA";
        case SourceSortMode::RECENT:       return "RECENTI";
        default:                           return "DISTANZA";
    }
}

} // namespace SpectrumNames

// Individual sensor / module enable & hardware online flags
struct ModuleConfig {
    RearCapMode rearCap          = RearCapMode::NONE;
    bool        rearCapOnline    = false;

    // Integrated Cardputer-Adv modules
    bool        wifi24gEnabled     = true;
    Wifi24gMode wifiMode           = Wifi24gMode::HYBRID;
    bool        ble24gEnabled      = true;
    bool        imuCompassEnabled  = true;
    bool        imuOnline          = false;
    bool        imuGyroCalibrated  = false;
    bool        audioOnline        = false;
    bool        audioClickEnabled  = false; // ES8311 + NS4150B Geiger/Sonar click
    bool        micOnline          = false; // Onboard ES8311 MEMS Microphone
    bool        acousticMicEnabled = true;  // Audio & near-ultrasonic tone/emitter detector
    bool        irBeaconTxEnabled  = false; // Periodic 38kHz 940nm test pulse on G44 + U002 G2
    uint8_t     brightnessIdx      = 2;     // 0=Eco(48), 1=Med(115), 2=Alto(195), 3=Max(255)

    // microSD Automatic Data Logger (Shared SPI G40/G39/G14, CS=G12)
    bool        sdCardOnline       = false;
    bool        sdCardError        = false; // True if write failed or card full while logging enabled
    bool        sdLoggingEnabled   = true;

    // Cap submodules (auto-enabled when corresponding Cap chip responds)
    bool    subGhzEnabled       = false;
    bool    nfc13mEnabled       = false;
    bool    nfcOnline           = false;
    uint8_t nfcBaselineAmp      = 0;     // Auto-tared unloaded ST25R3916 RF amplitude at boot
    uint8_t nfcThresholdDelta   = 7;     // Auto-calibrated |amp - baseline| detection margin
    bool    gnssEnabled         = false;
    bool    gnssOnline          = false;

    // External Grove HY2.0-4P sensors (Cap PORT.A In_I2C G8/G9 & Side PORT.CUSTOM G2/G1)
    bool extExI2cActive         = false; // True if I2C sensors were found on M5.Ex_I2C (I2C_NUM_0 G2/G1)
    bool extIrRxEnabled         = true;  // Auto-armed for M5Stack Unit IR SKU:U002 on G1 when Grove is free
    bool extIrUnitOnline        = false; // Confirmed Unit IR U002 (via optical loopback or received 38kHz burst)
    bool extIrTxG2Available     = false; // True when Grove G2 is configured as U002 940nm IR TX output
    bool extTmosOnline          = false; // STHS34PF80 @ 0x5A (5-14um Far-IR)
    bool extTofOnline           = false; // VL53L0X @ 0x29 (940nm Laser ToF)

    bool extMw24gEnabled        = false; // HLK-LD2410 24GHz FMCW Radar on Grove UART1 (G2/G1)
    bool extMw24gOnline         = false;

    bool          extUvEnabled       = false;
    bool          extUvI2cOnline     = false;
    bool          extUvAnalogEnabled = false;
    UvSensorModel uvModel            = UvSensorModel::NONE;

    // Acquisition hold ('S') & low-power Blackout / Pocket Logger ('K') states
    bool scanPaused             = false;
    bool blackoutMode           = false;
};

// User-tunable frequency, channel, squelch, waterfall, homing & propagation filter settings
struct FilterConfig {
    SignalDomain   activeDomain      = SignalDomain::ALL;
    SourceSortMode sortMode          = SourceSortMode::DISTANCE;
    bool           waterfallExpanded = false; // 'T' in 2:SPETTRO: Split (22 rows) vs Full (48 rows)

    // Sub-GHz tuning (300.0 - 928.0 MHz)
    SubGhzPreset subGhzPreset        = SubGhzPreset::BAND_868;
    float        subGhzFreqMHz       = 868.35f;
    float        subGhzStepMHz       = 0.25f;
    bool         subGhzSweepMode     = true; // Sweep +/-1.6 MHz around center to build spectrum

    // 2.4 GHz channel control (0 = Fast channel-hop Ch 1..13, 1..14 = Lock single channel)
    uint8_t wifiChannelFilter        = 0;

    // Automatic Squelch (NoiseFloor + squelchMarginDb) vs Manual RSSI threshold
    bool   autoSquelch               = true;
    int8_t squelchMarginDb           = 10;  // +4 .. +28 dB above real-time noiseFloorDbm
    int8_t rssiThresholdDbm          = -90; // Manual threshold (-105 .. -45 dBm) when autoSquelch == false

    // Log-distance path-loss exponent n (2.0 = Free space, 2.7 = Indoor open, 3.3 = Walls)
    float pathLossExponent           = 2.7f;

    // Spatial radar outer ring range in meters (2.0, 5.0, 15.0, 50.0)
    float radarMaxRangeM             = 15.0f;

    // Target Lock / Homing UID (0 = unlocked; when non-zero, Sonar & Homing follow only this UID)
    uint32_t lockedSourceUid         = 0;

    int8_t effectiveSquelchDbm(float noiseFloorDbm) const {
        if (!autoSquelch) return rssiThresholdDbm;
        int thr = static_cast<int>(roundf(noiseFloorDbm)) + static_cast<int>(squelchMarginDb);
        return static_cast<int8_t>(constrain(thr, -104, -45));
    }
};

// Rich telemetry record for each spatially tracked signal emitter
struct SignalSource {
    static constexpr uint8_t NUM_SECTORS = 16; // 16 x 22.5 deg = 360 deg
    static constexpr uint8_t HISTORY_LEN = 24; // 24 historical RSSI samples for trend sparkline

    bool          active                  = false;
    bool          labelLocked             = false; // Preserves learned SSID / BLE name against generic frames
    uint32_t      uid                     = 0;
    SignalDomain  domain                  = SignalDomain::MW_2G4;
    WigleAuthType wigleAuth               = WigleAuthType::NONE;
    uint8_t       channel                 = 0;

    // Rich identity & protocol descriptors
    char         label[22]                = {0};   // Full SSID, BLE name, "IR U002 NEC", "ESP-NOW", etc.
    char         addressOrUid[20]         = {0};   // Full MAC "AA:BB:CC:DD:EE:FF" or "NEC A:0x04 C:0x08"
    char         protoText[16]            = {0};   // "802.11 Beacon", "IR NEC 38kHz", "Apple FindMy"...
    char         bandText[14]             = {0};   // Compact "CH6 2437M", "940nm 38k", "433.92MHz"

    // Signal level, extremes & throughput statistics
    float        freqOrWave               = 0.0f;  // MHz for RF/MW, nm for IR/UV, Hz for Acoustic
    bool         isOpticalNm              = false;
    float        strengthDbm              = -99.0f;
    float        peakDbm                  = -120.0f;
    float        minDbm                   = 0.0f;
    float        rawMetric                = 0.0f;  // UV Index, SNR, Radar %, Freq Hz, IR pulses, or NFC delta
    float        distanceM                = 10.0f;
    uint32_t     packetCount              = 0;     // Total packets / readings observed
    uint32_t     byteRatePerSec           = 0;     // Smoothed throughput (B/s) for RF/Wi-Fi
    uint32_t     windowBytes              = 0;
    uint32_t     windowStartMs            = 0;
    uint32_t     firstSeenMs              = 0;
    uint32_t     lastSeenMs               = 0;

    // Temporal RSSI history for approach/recede sparkline (oldest at [0], newest at [historyCount-1])
    int8_t       rssiHistory[HISTORY_LEN] = {0};
    uint8_t      historyCount             = 0;
    uint32_t     lastHistSampleMs         = 0;

    // Spatial azimuth & 16-sector (22.5 deg) radiation lobe
    float        bearingDeg               = 0.0f;  // Centroid azimuth [0..360)
    uint8_t      lobeConfidence           = 0;     // 0..99% directional convergence confidence
    uint16_t     sectorMask               = 0;     // Bitmask of visited 22.5-deg heading sectors
    int8_t       sectorDbm[NUM_SECTORS]   = {0};   // Smoothed dBm per 22.5-deg angular sector
};

// Snapshot of overall environment, IMU state, SD logger metrics & diagnostics for MinimalUI
struct EnvironmentState {
    EnvironmentProfile profile           = EnvironmentProfile::QUIET_CHAMBER;
    float              headingDeg        = 0.0f;   // 3D tilt-compensated BMI270 yaw [0..360)
    float              tiltDeg           = 0.0f;   // Handheld inclination from horizontal [0..90]
    uint8_t            batteryPct        = 100;
    uint8_t            activeChannel24g  = 1;      // Current 2.4GHz hop/locked channel
    uint16_t           wifiPktPerSec     = 0;      // Promiscuous 802.11 packet rate
    uint8_t            gnssSats          = 0;      // Satellites used in fix
    uint8_t            gnssInView        = 0;      // Satellites tracked in sky ($xxGSV)
    bool               gnssFix           = false;
    bool               gnssTimeValid     = false;
    bool               imuCalibrating    = false;  // Non-blocking runtime IMU tare active
    double             gnssLat           = 0.0;
    double             gnssLon           = 0.0;
    float              gnssAltM          = 0.0f;   // GNSS altitude MSL in meters
    float              gnssAccM          = 10.0f;  // Estimated horizontal accuracy in meters (from HDOP)
    char               gnssUtc[28]       = {0};    // "YYYY-MM-DD HH:MM:SS" when GNSS date/time valid
    float              uvIndex           = 0.0f;
    float              acousticDb        = -90.0f;
    float              acousticFreqHz    = 0.0f;
    float              noiseFloorDbm     = -95.0f; // Live RF noise floor (ESP32-S3 + Sub-GHz quartile)
    int8_t             squelchDbm        = -85;    // Active squelch threshold (Auto NF+dB or Manual)
    uint8_t            nfcBaselineAmp    = 0;
    uint8_t            nfcLiveAmp        = 0;

    // microSD Logger live statistics, GIS/WiGLE export counts & runtime system diagnostics
    uint16_t           sdSessionId       = 0;      // Active session number (SESS_0001..9999)
    uint32_t           sdLoggedRows      = 0;      // Total rows written to SESS_XXXX_TIMELINE.csv
    uint16_t           sdUniqueSources   = 0;      // Unique sources archived in session catalog
    uint16_t           sdGeoPoints       = 0;      // Geolocated emitters in GeoJSON / KML / WiGLE
    uint32_t           sdLastWriteMs     = 0;      // Timestamp of latest SD flush (for UI pulse)
    uint16_t           freeHeapKb        = 0;      // Live ESP.getFreeHeap() / 1024
    uint16_t           core0StackFreeB   = 0;      // Free stack high-water mark of AetherRF_C0

    uint8_t            spectrumBins[32]  = {0};    // 0..100 normalized amplitude across active band
};
