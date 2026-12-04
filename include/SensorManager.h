#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include "HardwareConfig.h"
#include "SpectrumTypes.h"
#include "SdLogger.h"

class SensorManager {
public:
    static constexpr size_t   MAX_SOURCES       = 28;
    static constexpr uint32_t WORKER_STACK_SIZE = 10240; // 10 KB stack for Core 0 RF + FAT32 VFS safety

    SensorManager();

    // Initialize NVS prefs, buses, RMT IR, IMU bias, Caps/Grove/U002/SD, and launch Core 0 worker
    void begin();

    // Core 1 real-time service (~110 Hz 3D tilt-compensated IMU, keyboard IRQ watchdog, Homing/Sonar & cues)
    void updateCore1(uint32_t nowMs);

    // Core 0 acquisition step (called automatically by Core 0 FreeRTOS task; public for deterministic testing)
    void runAcquisitionStep(uint32_t nowMs);

    // Cross-core mutex for M5.In_I2C (I2C_NUM_1 G8/G9: shared by TCA8418, BMI270, ES8311, PORT.A)
    void lockInI2C();
    void unlockInI2C();

    // Thread-safe UI snapshot & command methods (safe to call from Core 1 UI at any time)
    void getUiSnapshot(ModuleConfig& outMods, FilterConfig& outFilt,
                       EnvironmentState& outEnv, SignalSource outSources[],
                       size_t& outFilteredCount, bool useListSortMode = false) const;

    void requestAutoDetect();
    void requestRearCap(RearCapMode mode);
    void requestZeroHeadingAndCalibrate();
    void requestSdDumpNow();
    bool consumeSdDumpResult(bool& outSuccess, uint16_t& outSessionId,
                             uint16_t& outUniqueCount, bool& outGeoExported);
    bool consumeImuCalibResult(bool& outSuccess);
    bool consumeCriticalBatteryAlert();
    void clearSources();

    // Target Lock / Homing controls ('L' key)
    bool     toggleTargetLock(uint32_t uid); // Returns true if locked, false if unlocked
    void     clearTargetLock();
    uint32_t lockedSourceUid() const { return _filt.lockedSourceUid; }

    // Synchronous hardware auto-detection (used during boot or inside Core 0 worker)
    void autoDetectHardware();
    void setRearCap(RearCapMode mode, bool autoConfigureSubmodules = true);
    void rescanExternalSensors(bool autoConfigureEnableFlags = false);
    void reconfigureGrovePins();

    // Domain availability & smart band cycling
    bool    isDomainScannable(SignalDomain d) const;
    uint8_t countScannableDomains() const;
    uint8_t countDetectedModules() const;
    void    syncActiveDomain();
    void    cycleDomainFilter(int dir = +1);

    // Thread-safe filter, waterfall, blackout, sort, brightness & module controls from Core 1 UI
    void           cycleWifiMode();
    void           toggleModule(ModuleId id);
    void           toggleModuleById(int moduleIdx);
    void           toggleAutoSquelch();
    void           adjustSquelch(int dir);
    void           adjustWifiChannel(int dir);
    void           adjustPathLoss(int dir);
    void           toggleSubGhzSweep();
    void           cycleSubGhzPreset(int dir = +1);
    void           selectSubGhzPreset(SubGhzPreset preset);
    void           stepFrequency(int dir);
    void           cycleRadarRange();
    SourceSortMode cycleSortMode();
    uint8_t        cycleBrightness();
    bool           toggleWaterfallExpanded();
    void           setScanPaused(bool paused);
    void           setBlackoutMode(bool enabled);
    void           resetDomainToAll();

    // Direct accessors (for read-only boot summary or single-thread tests)
    const ModuleConfig&     modules() const     { return _mods; }
    const FilterConfig&     filters() const     { return _filt; }
    const EnvironmentState& environment() const { return _env; }
    const SignalSource*     sources() const     { return _sources; }
    const SdLogger&         sdLogger() const    { return _sdLogger; }

    size_t getFilteredSources(const SignalSource* outList[], size_t maxCount,
                              SourceSortMode sortOrder = SourceSortMode::DISTANCE) const;

    // Internal callback hook used by ESP-IDF Wi-Fi Promiscuous & NimBLE async callbacks
    void pushRfCallbackEvent(uint32_t uid, SignalDomain dom, const char* label, bool hasRealName,
                             const char* addrStr, const char* protoStr,
                             uint8_t channel, float freqMHz, int8_t rssiDbm, int8_t refRssiAt1m,
                             int8_t hwNoiseFloorDbm, uint16_t pktBytes, bool isHighRateCandidate,
                             WigleAuthType wigleAuth = WigleAuthType::NONE);

    // Deterministic pulse injection hook for M5Stack Unit IR (SKU: U002) protocol decoder verification
    void injectIrPulseFrame(const uint16_t* durationsUs, size_t count);

    // Decode alternating [markUs, spaceUs, markUs...] IR bursts (delegates to IrDecoder::decodePulseFrame)
    static bool decodeIrPulseFrame(const uint16_t* dur, size_t count,
                                   char* outLabel, size_t labelSize,
                                   char* outCode,  size_t codeSize,
                                   char* outProto, size_t protoSize,
                                   bool& outIsRepeat);

private:
    enum class AudioCue : uint8_t {
        NONE       = 0,
        LOCK_ON    = 1,
        IR_DECODED = 2,
        SD_SAVED   = 3,
        ALERT_WARN = 4
    };

    struct RfRingEvent {
        uint32_t      uid;
        SignalDomain  domain;
        WigleAuthType wigleAuth;
        char          label[22];
        char          address[20];
        char          proto[16];
        bool          hasRealName;
        bool          highRateCandidate;
        uint8_t       channel;
        float         freqMHz;
        int8_t        rssiDbm;
        int8_t        refRssiAt1m;
        uint16_t      pktBytes;
        uint16_t      pktCount;
        uint32_t      timestampMs;
    };

    struct PendingSdEvent {
        char         tag[14];
        SignalSource src;
    };

    static constexpr size_t RF_RING_SIZE   = 64;
    static constexpr size_t SD_EVENT_QUEUE = 12;
    static constexpr size_t RF_DRAIN_BATCH = 16;

    mutable SemaphoreHandle_t _inI2cMutex = nullptr;
    mutable SemaphoreHandle_t _stateMutex = nullptr;
    TaskHandle_t              _workerTask = nullptr;

    ModuleConfig     _mods;
    FilterConfig     _filt;
    EnvironmentState _env;
    SignalSource     _sources[MAX_SOURCES];
    SdLogger         _sdLogger;

    // Dedicated Core 0 work buffers (kept off the FreeRTOS task stack to prevent stack overflow)
    SignalSource _sdSnapSources[MAX_SOURCES];
    RfRingEvent  _rfDrainBatch[RF_DRAIN_BATCH];

    // Deferred hardware, NVS & SD commands from Core 1 UI -> Core 0 Worker
    volatile bool        _pendingAutoDetect     = false;
    volatile bool        _pendingCapChange      = false;
    volatile RearCapMode _pendingCapMode        = RearCapMode::NONE;
    volatile bool        _pendingGroveReconf    = false;
    volatile bool        _pendingWifiSync       = false;
    volatile bool        _pendingBleSync        = false;
    volatile bool        _pendingAudioSync      = false;
    volatile bool        _pendingFreqSync       = false;
    volatile bool        _pendingImuCalib       = false;
    volatile bool        _pendingSdRemount      = false;
    volatile bool        _pendingSdManualDump   = false;
    volatile bool        _sdDumpResultReady     = false;
    volatile bool        _sdDumpResultOk        = false;
    volatile bool        _imuCalibResultReady   = false;
    volatile bool        _imuCalibResultOk      = false;
    volatile bool        _critBatAlertReady     = false;
    volatile bool        _prefsDirty            = false;
    uint32_t             _prefsDirtyMs          = 0;

    std::atomic<bool>    _spkActive{true};
    std::atomic<uint8_t> _pendingAudioCue{0};

    PendingSdEvent _sdEventQueue[SD_EVENT_QUEUE];
    uint8_t        _sdEventHead = 0;
    uint8_t        _sdEventTail = 0;

    // Spinlock-protected RF packet ring buffer fed by Wi-Fi Promiscuous & NimBLE callbacks
    RfRingEvent       _rfRing[RF_RING_SIZE];
    volatile uint8_t  _rfHead           = 0;
    volatile uint8_t  _rfTail           = 0;
    volatile uint32_t _wifiPktCounter   = 0;
    volatile int8_t   _latestHwNoiseDbm = -95;

    // RadioLib instances (owned exclusively by Core 0 after boot)
    Module* _radioMod = nullptr;
    CC1101* _cc1101   = nullptr;
    SX1262* _sx1262   = nullptr;

    // UART1 for Cap LoRa-1262 GNSS or Grove HLK-LD2410 24GHz Radar
    HardwareSerial _extSerial;
    TinyGPSPlus    _gps;
    char           _nmeaLine[96] = {0};
    uint8_t        _nmeaPos      = 0;

    // External sensor bus state, RMT hardware carrier & Wi-Fi/BLE/Audio runtime flags
    bool    _uvOnExI2C          = false;
    bool    _tmosOnExI2C        = false;
    bool    _tofOnExI2C         = false;
    bool    _irIsrAttached      = false;
    bool    _rmtG44Ready        = false;
    bool    _rmtG2Ready         = false;
    bool    _wifiHwStarted      = false;
    bool    _promiscActive      = false;
    bool    _wifiScanRunning    = false;
    bool    _initialApScanDone  = false;
    bool    _micCapturing       = false;
    bool    _sweepPrimed        = false;
    bool    _critBatFlushed     = false;
    uint8_t _lastCcBandRegion   = 0;

    // Last decoded Unit IR U002 NEC command (for accurate NEC Repeat frames)
    bool     _lastIrCodeValid = false;
    char     _lastIrLabel[22] = {0};
    char     _lastIrCode[20]  = {0};
    uint32_t _lastIrDecodeMs  = 0;

    // 3D Tilt-Compensated IMU & Non-Blocking Runtime Calibration state (Core 1)
    float    _gyroBias[3]       = {0.0f, 0.0f, 0.0f};
    float    _gravityVec[3]     = {0.0f, 0.0f, 1.0f};
    bool     _gravityInit       = false;
    uint32_t _stillStartMs      = 0;
    uint32_t _lastImuMs         = 0;
    uint32_t _kbLowSinceMs      = 0;
    uint8_t  _lastKbPressedCnt  = 0;
    uint8_t  _imuCalibTarget    = 0;
    uint8_t  _imuCalibSamples   = 0;
    float    _imuCalibSumG[3]   = {0.0f, 0.0f, 0.0f};
    float    _imuCalibSumA[3]   = {0.0f, 0.0f, 0.0f};
    float    _imuCalibMinG[3]   = {0.0f, 0.0f, 0.0f};
    float    _imuCalibMaxG[3]   = {0.0f, 0.0f, 0.0f};

    // Core 0 acquisition timers & buffers
    uint32_t _lastHopMs          = 0;
    uint32_t _lastWifiTrigMs     = 0;
    uint32_t _wifiScanStartMs    = 0;
    uint32_t _lastPktRateMs      = 0;
    uint32_t _lastSubGhzMs       = 0;
    uint32_t _lastNfcMs          = 0;
    uint32_t _lastOpticalMs      = 0;
    uint32_t _lastAcousticMs     = 0;
    uint32_t _lastEnvEvalMs      = 0;
    uint32_t _lastBatPollMs      = 0;
    uint32_t _lastSdRetryMs      = 0;
    uint32_t _lastPruneMs        = 0;
    uint32_t _lastAudioMs        = 0;
    uint8_t  _hopIdx             = 0;
    uint8_t  _sweepIndex         = 0;
    int8_t   _subGhzSweepDbm[32] = {0};
    int16_t  _micBuf[256]        = {0};
    float    _acousticFloorDb    = -68.0f;
    uint8_t  _acousticSustain    = 0;

    static void rfWorkerTaskEntry(void* arg);

    // Internal I2C, SPI, RMT & NVS helpers
    void deselectAllSpi();
    bool probeI2C(uint8_t addr, bool useExI2C = false);
    bool writeI2CReg(uint8_t addr, uint8_t reg, uint8_t val, bool useExI2C = false);
    bool readI2CBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, bool useExI2C = false);
    void initRmtIrChannel(uint8_t ch, int gpioPin, bool& outReady);
    void releaseRmtIrChannel(uint8_t ch, int gpioPin, bool& ioReady);
    void markPrefsDirty();
    void enqueueAudioCue(AudioCue cue);
    void pollBatteryAndCheckCritical(uint32_t nowMs, bool forceNow = false);

    // Keyboard & IMU calibration helpers (Core 1)
    void serviceKeyboardWatchdog(uint32_t nowMs);
    void calibrateImuGyroBiasSync(uint16_t samples = 40);
    void startAsyncImuCalibration(uint8_t samples = 32);
    void updateImuHeading(uint32_t nowMs);

    // Wi-Fi Promiscuous + Coexistence + NimBLE continuous async engines
    void applyRadioCoexistence();
    void syncWifiEngine();
    void syncBleEngine();
    void syncAudioCodecRoute();
    void syncRadioFrequency();
    void drainRfEventRing(uint32_t nowMs);

    // Cap LoRa-1262 & GNSS
    bool initCapLoRa1262Expander();
    bool initCapLoRa1262Radio();
    bool probeGnssStream(uint32_t timeoutMs);
    void parseGnssGsvLine(const char* line);

    // Cap CC1101 & ST25R3916 NFC (with boot baseline auto-tare)
    bool    initCapCC1101Radio();
    void    applyCC1101BandSwitch(float freqMHz, bool forceApply = false);
    bool    probeAndTareST25R3916();
    uint8_t measureST25R3916Field();

    // External I2C, UART & M5Stack Unit IR (SKU: U002) probes + RMT 38kHz hardware TX
    bool initLTR390(bool useExI2C);
    bool initVEML6075(bool useExI2C);
    bool initSTHS34PF80(bool useExI2C);
    bool initVL53L0X(bool useExI2C);
    bool probeLd2410Radar(uint32_t timeoutMs);
    bool probeU002IrLoopback();
    void emitIrCarrierBurst38kHz(uint16_t durationUs, bool includeG44, bool includeU002G2);

    // microSD Logger & NVS persistence helpers (Core 0)
    void queueSdEventLocked(const char* tag, const SignalSource& src);
    void syncSdStatsLocked();
    void flushSdEventsAndSyncStats(uint32_t nowMs);

    // Per-domain pollers (Core 0)
    void updateWifi24G(uint32_t nowMs);
    void updateSubGhz(uint32_t nowMs);
    void updateNfc13M(uint32_t nowMs);
    void updateGnssL1(uint32_t nowMs);
    void updateMicrowave24G(uint32_t nowMs);
    void updateInfraredAndUv(uint32_t nowMs);
    void updateAcousticMic(uint32_t nowMs);
    void evaluateEnvironment(uint32_t nowMs);
    void pruneStaleSources(uint32_t nowMs);

    // Distance, 16-sector radiation lobe centroid, history & spatial registration
    float rssiToDistanceM(float rssiDbm, float refRssiAt1m) const;
    static void updateRadiationLobe(SignalSource& s, float headingDeg, float strengthDbm);
    static void pushRssiHistorySample(SignalSource& s, float strengthDbm, uint32_t nowMs);
    void  upsertSourceLocked(uint32_t uid, SignalDomain domain,
                             const char* label, bool lockLabel,
                             const char* addrStr, const char* protoStr,
                             const char* bandText, float freqOrWave, bool isOpticalNm,
                             float strengthDbm, float rawMetric, float estDistanceM,
                             bool directionalLock, uint16_t pktBytes, uint16_t pktCount,
                             bool highRateCand, uint32_t nowMs,
                             WigleAuthType wigleAuth = WigleAuthType::NONE,
                             uint8_t channel = 0);
};
