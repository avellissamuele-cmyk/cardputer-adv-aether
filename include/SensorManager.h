#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include "HardwareConfig.h"
#include "SpectrumTypes.h"

class SensorManager {
public:
    static constexpr size_t MAX_SOURCES = 24;

    SensorManager();

    // Initialize integrated buses, auto-probe Rear Caps & Grove/I2C sensors,
    // and automatically configure scannable sources
    void begin();

    // Full hardware auto-detection (called at boot and on-demand via 'A')
    void autoDetectHardware();

    // Non-blocking periodic acquisition across all enabled modules
    void update(uint32_t nowMs);

    // Hardware module & Rear Cap switching (safe SPI/UART/GPIO reconfiguration)
    void setRearCap(RearCapMode mode, bool autoConfigureSubmodules = true);
    void rescanExternalSensors(bool autoConfigureEnableFlags = false);
    void reconfigureGrovePins();
    void zeroHeading();
    void clearSources();

    // Domain availability & smart band cycling (cycles only active/detected sources)
    bool    isDomainScannable(SignalDomain d) const;
    uint8_t countScannableDomains() const;
    uint8_t countDetectedModules() const;
    void    syncActiveDomain();
    void    cycleDomainFilter(int dir = +1);

    // Frequency & band filter controls
    void cycleSubGhzPreset(int dir = +1);
    void selectSubGhzPreset(SubGhzPreset preset);
    void stepFrequency(int dir); // -1 or +1
    void cycleRadarRange();

    // Accessors for UI
    ModuleConfig&            modules()             { return _mods; }
    const ModuleConfig&      modules() const       { return _mods; }
    FilterConfig&            filters()             { return _filt; }
    const FilterConfig&      filters() const       { return _filt; }
    const EnvironmentState&  environment() const   { return _env; }
    const SignalSource*      sources() const       { return _sources; }

    // Count & retrieve filtered sources sorted by distance (closest first)
    size_t getFilteredSources(const SignalSource* outList[], size_t maxCount) const;

private:
    ModuleConfig     _mods;
    FilterConfig     _filt;
    EnvironmentState _env;
    SignalSource     _sources[MAX_SOURCES];

    // RadioLib instances (allocated dynamically based on selected Rear Cap)
    Module*  _radioMod = nullptr;
    CC1101*  _cc1101   = nullptr;
    SX1262*  _sx1262   = nullptr;

    // UART1 for Cap LoRa-1262 GNSS or Grove HLK-LD2410 24GHz Radar
    HardwareSerial _extSerial;
    TinyGPSPlus    _gps;

    // Track which I2C bus hosts each detected external I2C sensor (false = M5.In_I2C G8/G9, true = Wire1 G2/G1)
    bool _uvOnWire1   = false;
    bool _tmosOnWire1 = false;
    bool _tofOnWire1  = false;
    bool _irIsrAttached = false;

    // Timing & state
    uint32_t _lastImuMs       = 0;
    uint32_t _lastWifiTrigMs  = 0;
    uint32_t _lastBleScanMs   = 0;
    uint32_t _lastSubGhzMs    = 0;
    uint32_t _lastNfcMs       = 0;
    uint32_t _lastOpticalMs   = 0;
    uint32_t _lastEnvEvalMs   = 0;
    uint32_t _lastPruneMs     = 0;
    uint32_t _lastAudioMs     = 0;
    uint8_t  _sweepIndex      = 0;
    bool     _wifiScanRunning = false;

    // Internal I2C & SPI helpers (dual-bus aware: System I2C G8/G9 + Grove Wire1 G2/G1)
    void deselectAllSpi();
    bool probeI2C(uint8_t addr, bool useWire1 = false);
    bool writeI2CReg(uint8_t addr, uint8_t reg, uint8_t val, bool useWire1 = false);
    bool readI2CBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, bool useWire1 = false);

    // Cap LoRa-1262 PI4IOE5V6408 antenna switch enabler (0x43, P0 = HIGH, Hi-Z off)
    bool initCapLoRa1262Expander();
    bool initCapLoRa1262Radio();
    bool probeGnssStream(uint32_t timeoutMs);

    // Cap CC1101 dual SP3T RF switch + RadioLib + ST25R3916 13.56MHz NFC
    bool initCapCC1101Radio();
    void applyCC1101BandSwitch(float freqMHz);
    bool probeST25R3916();
    uint8_t measureST25R3916Field();

    // External I2C & UART sensor probes/initializers
    bool initLTR390(bool useWire1);
    bool initVEML6075(bool useWire1);
    bool initSTHS34PF80(bool useWire1);
    bool initVL53L0X(bool useWire1);
    bool probeLd2410Radar(uint32_t timeoutMs);
    bool probeGroveIrReceiver();

    // Per-domain pollers
    void updateImuHeading(uint32_t nowMs);
    void updateWifi24G(uint32_t nowMs);
    void updateBle24G(uint32_t nowMs);
    void updateSubGhz(uint32_t nowMs);
    void updateNfc13M(uint32_t nowMs);
    void updateGnssL1(uint32_t nowMs);
    void updateMicrowave24G(uint32_t nowMs);
    void updateInfraredAndUv(uint32_t nowMs);
    void evaluateEnvironment(uint32_t nowMs);
    void pruneStaleSources(uint32_t nowMs);

    // Distance & spatial registration
    float rssiToDistanceM(float rssiDbm, float refRssiAt1m) const;
    void  upsertSource(uint32_t uid, SignalDomain domain, const char* label,
                       const char* bandText, float freqOrWave, bool isOpticalNm,
                       float strengthDbm, float rawMetric, float estDistanceM,
                       bool directionalLock, uint32_t nowMs);
};
