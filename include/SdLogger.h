#pragma once
#include <Arduino.h>
#include <FS.h>
#include "HardwareConfig.h"
#include "SpectrumTypes.h"

class SdLogger {
public:
    static constexpr size_t   MAX_CATALOG          = 96;
    static constexpr uint32_t PERIODIC_TIMELINE_MS = 12000;     // Every 12s non-blocking CSV snapshot
    static constexpr uint32_t AUTO_SUMMARY_MS      = 24000;     // Every 24s update SUMMARY.txt/.csv if dirty
    static constexpr uint64_t MIN_FREE_BYTES       = 65536ULL;  // 64 KB safety margin against full FAT32 volume

    SdLogger() = default;

    // Probe microSD on shared SPI (CS=G12), verify free space, and open a new session if not already open
    bool beginOrRemount(const EnvironmentState& env, const ModuleConfig& mods);

    bool        isOnline() const       { return _online; }
    bool        hasError() const       { return _hasError; }
    uint16_t    sessionId() const      { return _sessionId; }
    uint32_t    loggedRows() const     { return _loggedRows; }
    uint16_t    uniqueCount() const    { return _catalogCount; }
    uint32_t    lastWriteMs() const    { return _lastWriteMs; }
    const char* timelinePath() const   { return _timelinePath; }
    const char* summaryTxtPath() const { return _summaryTxtPath; }

    // Update persistent session catalog; sets outNewUid=true on first-ever sighting,
    // and outNewCode=true when an IR source decodes a new hex command code.
    void observeSource(const SignalSource& src, const EnvironmentState& env,
                       uint32_t nowMs, bool& outNewUid, bool& outNewCode);

    // Append a single event row immediately to SESS_XXXX_TIMELINE.csv (Core 0 only)
    bool logEventRow(const char* eventTag, const SignalSource& src,
                     const EnvironmentState& env, const ModuleConfig& mods, uint32_t nowMs);

    // Periodic Core 0 service: writes 12s timeline snapshots & 24s summary updates
    void servicePeriodic(const SignalSource liveSources[], size_t maxLive,
                         const EnvironmentState& env, const ModuleConfig& mods,
                         const FilterConfig& filt, uint32_t nowMs);

    // Immediate full batched dump (triggered by 'D' key or critical battery on Core 0)
    bool flushFullSnapshotNow(const SignalSource liveSources[], size_t maxLive,
                              const EnvironmentState& env, const ModuleConfig& mods,
                              const FilterConfig& filt, uint32_t nowMs);

private:
    struct CatalogEntry {
        bool         used             = false;
        bool         currentlyActive  = false;
        uint32_t     uid              = 0;
        SignalDomain domain           = SignalDomain::MW_2G4;
        char         label[22]        = {0};
        char         addressOrUid[20] = {0};
        char         protoText[16]    = {0};
        char         bandText[14]     = {0};
        float        freqOrWave       = 0.0f;
        bool         isOpticalNm      = false;
        float        lastDbm          = -99.0f;
        float        peakDbm          = -120.0f;
        float        minDbm           = 0.0f;
        float        minDistanceM     = 999.0f;
        float        lastDistanceM    = 10.0f;
        float        bearingDeg       = 0.0f;
        uint8_t      lobeConfidence   = 0;
        uint32_t     packetCount      = 0;
        uint32_t     maxByteRate      = 0;
        uint32_t     firstSeenMs      = 0;
        uint32_t     lastSeenMs       = 0;
        bool         hasGnssPos       = false;
        double       gnssLat          = 0.0;
        double       gnssLon          = 0.0;
    };

    bool         _online             = false;
    bool         _hasError           = false;
    bool         _sessionOpened      = false;
    bool         _summaryDirty       = false;
    uint16_t     _sessionId          = 0;
    uint32_t     _sessionStartMs     = 0;
    uint32_t     _loggedRows         = 0;
    uint32_t     _lastTimelineSnapMs = 0;
    uint32_t     _lastSummaryFlushMs = 0;
    uint32_t     _lastWriteMs        = 0;

    char         _timelinePath[64]   = {0};
    char         _summaryCsvPath[64] = {0};
    char         _summaryTxtPath[64] = {0};

    CatalogEntry _catalog[MAX_CATALOG];
    uint16_t     _catalogCount       = 0;

    void prepareSpiForSd() const;
    void releaseSpiAfterSd() const;
    bool hasSufficientSpace() const;
    bool writeTimelineRow(fs::File& tf, const char* eventTag, const SignalSource& src,
                          const EnvironmentState& env, uint32_t nowMs) const;
    void syncLiveFlags(const SignalSource liveSources[], size_t maxLive, uint32_t nowMs);
    bool writeSummaryFiles(const EnvironmentState& env, const ModuleConfig& mods,
                           const FilterConfig& filt, uint32_t nowMs);

    static void formatSessionHMS(uint32_t elapsedMs, char* out, size_t outLen);
    static void sanitizeCsvField(const char* in, char* out, size_t outLen);
};
