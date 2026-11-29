#pragma once
#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// SPECTRUM DOMAINS, BAND FILTERS & SPATIAL ENVIRONMENT TYPES
// ============================================================================

enum class SignalDomain : uint8_t {
    ALL = 0,     // Omni-spectrum fusion across all detected active sources
    NFC_HF,      // 13.56 MHz (Cap CC1101 ST25R3916)
    SUB_GHZ,     // 300 - 928 MHz (Cap CC1101 / Cap LoRa-1262 SX1262)
    GNSS_L1,     // 1575.42 MHz L1/B1/E1 (Cap LoRa-1262 ATGM336H)
    MW_2G4,      // 2400 - 2483.5 MHz S-Band Microwave (Onboard Wi-Fi / BLE 5)
    MW_24G,      // 24.0 - 24.25 GHz K-Band Microwave (Grove HLK-LD2410 Radar)
    INFRARED,    // 780 nm - 14 um (Grove Unit IR 38kHz / TMOS PIR / ToF + G44 TX)
    ULTRAVIOLET, // 240 - 400 nm UVA/UVB (Grove LTR390 / VEML6075 / GUVA-S12SD)
    COUNT
};

// Rear EXT 2.54-14P Cap selection (mutually exclusive physical slot)
enum class RearCapMode : uint8_t {
    NONE = 0,
    CAP_CC1101_U219,   // TI CC1101 (315/433/868/915 MHz) + ST25R3916 NFC (13.56 MHz)
    CAP_LORA1262_U214  // Semtech SX1262 (868-923 MHz) + PI4IOE5V6408 + ATGM336H GNSS
};

// Sub-GHz preset bands matching Cap CC1101 SP3T switch & Cap LoRa-1262
enum class SubGhzPreset : uint8_t {
    BAND_315  = 0, // 315.00 MHz (CC1101 only)
    BAND_433  = 1, // 433.92 MHz (CC1101 only)
    BAND_868  = 2, // 868.35 MHz (CC1101 & SX1262 EU ISM)
    BAND_915  = 3, // 915.00 MHz (CC1101 & SX1262 US/AU/Mesh)
    COUNT
};

// Classified ambient environment context
enum class EnvironmentProfile : uint8_t {
    QUIET_CHAMBER = 0, // Very low RF/optical floor (< -92 dBm)
    INDOOR_HOME,       // Moderate 2.4 GHz Wi-Fi/BLE & occasional IR/Sub-GHz
    DENSE_OFFICE,      // High 2.4 GHz microwave congestion + BLE beacons
    INDUSTRIAL_RF,     // Strong Sub-GHz / LoRa / 24 GHz radar activity
    OUTDOOR_SOLAR      // GNSS sky lock and/or significant UV irradiance
};

// Detected UV sensor model
enum class UvSensorModel : uint8_t {
    NONE = 0,
    LTR390_I2C,
    VEML6075_I2C,
    GUVA_ANALOG
};

// Individual sensor / module enable & hardware online flags
// At boot, SensorManager::autoDetectHardware() probes every bus and enables
// ONLY the sources whose physical hardware is actually connected.
struct ModuleConfig {
    RearCapMode rearCap        = RearCapMode::NONE;
    bool rearCapOnline         = false;

    // Integrated Cardputer-Adv modules
    bool wifi24gEnabled        = true;
    bool ble24gEnabled         = true;
    bool imuCompassEnabled     = true;
    bool imuOnline             = false;
    bool audioOnline           = false;
    bool audioClickEnabled     = false; // ES8311 + NS4150B subtle sonar click
    bool irBeaconTxEnabled     = false; // Periodic 38kHz test pulse on G44

    // Cap submodules (automatically enabled when corresponding Cap chip responds)
    bool subGhzEnabled         = false;
    bool nfc13mEnabled         = false; // Active when rearCap == CAP_CC1101_U219 & ST25R3916 online
    bool nfcOnline             = false;
    bool gnssEnabled           = false; // Active when rearCap == CAP_LORA1262_U214 & ATGM336H online
    bool gnssOnline            = false;

    // External Grove HY2.0-4P sensors (PORT.CUSTOM G2/G1 & Cap PORT.A G8/G9)
    bool extWire1Active        = false; // True if I2C devices were detected on Side Grove G2/G1
    bool extIrRxEnabled        = false; // Auto-enabled if Unit IR / STHS34PF80 / VL53L0X detected
    bool extIrUnitOnline       = false; // 38kHz demodulated IR receiver on G1
    bool extTmosOnline         = false; // STHS34PF80 @ 0x5A (5-14um Far-IR)
    bool extTofOnline          = false; // VL53L0X @ 0x29 (940nm Laser ToF)

    bool extMw24gEnabled       = false; // HLK-LD2410 24GHz FMCW Radar on Grove UART (G2/G1)
    bool extMw24gOnline        = false;

    bool extUvEnabled          = false; // Auto-enabled if LTR390 / VEML6075 detected
    bool extUvI2cOnline        = false;
    bool extUvAnalogEnabled    = false; // Manual option if GUVA-S12SD is wired to G1
    UvSensorModel uvModel      = UvSensorModel::NONE;

    // Acquisition hold state (toggle with 'S' to freeze radar/spectrum for inspection)
    bool scanPaused            = false;
};

// User-tunable frequency & attenuation filter settings
struct FilterConfig {
    SignalDomain activeDomain  = SignalDomain::ALL;

    // Sub-GHz tuning (300.0 - 928.0 MHz)
    SubGhzPreset subGhzPreset  = SubGhzPreset::BAND_868;
    float subGhzFreqMHz        = 868.35f;
    float subGhzStepMHz        = 0.25f;
    bool  subGhzSweepMode      = true; // Sweep ±1.6 MHz around center to build spectrum bar

    // 2.4 GHz Microwave channel filter (0 = All Ch 1..14, 1..14 = Lock single channel)
    uint8_t wifiChannelFilter  = 0;

    // RSSI / sensitivity threshold (-105 to -45 dBm)
    int8_t rssiThresholdDbm    = -92;

    // Log-distance path-loss exponent n (2.0 = Free space, 2.7 = Indoor open, 3.3 = Walls)
    float pathLossExponent     = 2.7f;

    // Spatial radar outer ring range in meters (2.0, 5.0, 15.0, 50.0)
    float radarMaxRangeM       = 15.0f;
};

// A detected & spatially tracked signal emitter in the surrounding environment
struct SignalSource {
    bool         active        = false;
    uint32_t     uid           = 0;       // Hash of MAC / UID / Freq slot
    SignalDomain domain        = SignalDomain::MW_2G4;
    char         label[18]     = {0};     // SSID, BLE name, "SUBG CC1101", "IR 38kHz", "UVA SRC"
    char         bandText[14]  = {0};     // e.g. "868.4MHz", "CH6 2437M", "940nm", "340nm"
    float        freqOrWave    = 0.0f;    // MHz for RF/MW, nm for IR/UV
    bool         isOpticalNm   = false;   // false = MHz, true = nm
    float        strengthDbm   = -99.0f;  // dBm for RF, or normalized -95..-25 equivalent
    float        rawMetric     = 0.0f;    // UV Index, SNR, Radar Energy %, or ToF mm
    float        distanceM     = 10.0f;   // Smoothed estimated distance in meters
    float        bearingDeg    = 0.0f;    // Estimated room azimuth [0..360) from BMI270 yaw
    float        peakStrength  = -120.0f; // Used to refine directional bearing on peak RSSI
    uint32_t     lastSeenMs    = 0;
};

// Snapshot of overall environment & spectrum bins for MinimalUI
struct EnvironmentState {
    EnvironmentProfile profile          = EnvironmentProfile::QUIET_CHAMBER;
    float              headingDeg       = 0.0f;   // Integrated BMI270 compass heading [0..360)
    uint8_t            batteryPct       = 100;
    uint8_t            gnssSats         = 0;
    bool               gnssFix          = false;
    double             gnssLat          = 0.0;
    double             gnssLon          = 0.0;
    float              uvIndex          = 0.0f;
    float              noiseFloorDbm    = -98.0f;
    uint8_t            spectrumBins[32] = {0};    // 0..100 normalized amplitude across active band
};
