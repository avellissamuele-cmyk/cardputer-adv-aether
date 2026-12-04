#pragma once
#include <M5Cardputer.h>
#include "SensorManager.h"

enum class UIPage : uint8_t {
    SPATIAL_RADAR = 0, // 1: Polar Spatial Map + 16-Sector Lobe + Quick Inspector
    SPECTRUM_BAND = 1, // 2: Live 32-Bin Spectrum + Auto-Squelch & Self-Explanatory Tuning
    MODULE_MATRIX = 2, // 3: Auto-Detected Integrated/Cap/Grove Sensors + Contextual Info
    SOURCE_LIST   = 3  // 4: Dynamically Sorted Active Signal Table (Distance / Power / Recent)
};

class MinimalUI {
public:
    static constexpr uint8_t  WATERFALL_ROWS      = 48;
    static constexpr uint32_t WATERFALL_SAMPLE_MS = 125u; // 8 Hz -> 6.0s spectrogram depth

    explicit MinimalUI(SensorManager& sensors);

    void     begin();
    void     showBootSummary(uint32_t durationMs = 1350);
    void     handleKeyboard(uint32_t nowMs);
    void     render(uint32_t nowMs);
    uint32_t targetFrameIntervalMs() const;

    // State query helpers (useful for power pacing, testing & diagnostics)
    bool    isHelpOpen() const         { return _helpOpen; }
    bool    isSourceDetailOpen() const { return _detailOpen; }
    bool    isScreenDimmed() const     { return _screenDimmed; }
    bool    isBlackoutSleeping() const { return _displaySleeping; }
    uint8_t sourceDetailTab() const    { return _detailTab; }
    uint8_t helpChapter() const        { return _helpChapter; }
    UIPage  activePage() const         { return _page; }

private:
    SensorManager& _sensors;
    M5Canvas       _canvas;

    // Thread-safe per-frame UI snapshot from SensorManager (deduplicated within a loop pass)
    ModuleConfig     _snapMods;
    FilterConfig     _snapFilt;
    EnvironmentState _snapEnv;
    SignalSource     _snapSources[SensorManager::MAX_SOURCES];
    size_t           _snapCount         = 0;
    bool             _snapshotValid     = false;
    bool             _snapshotListOrder = false;

    // Navigation, Source Inspector, Auto-Dimming, Blackout & Multi-Chapter Manual state
    UIPage   _page                  = UIPage::SPATIAL_RADAR;
    bool     _detailOpen            = false; // Full-screen Dedicated Source Card (opened with ENTER)
    uint8_t  _detailTab             = 0;     // 0=IDENTITA & RF, 1=POTENZA & TREND, 2=SPAZIO & LOBO
    bool     _helpOpen              = false; // Multi-chapter Operational Manual (opened with H / ?)
    uint8_t  _helpChapter           = 0;     // 0..4 (COMANDI, ISPETTORE, RF & FILTRI, MODULI, GLOSSARIO)
    int      _helpScroll            = 0;
    bool     _screenDimmed          = false;
    bool     _displaySleeping       = false; // ST7789V2 SLPIN + G38=0 active in Blackout ('K')
    uint32_t _blackoutSplashUntilMs = 0;
    uint32_t _lastInputMs           = 0;

    int      _selectedSrcIdx = 0;
    uint32_t _selectedUid    = 0;     // Keeps selection anchored to the same emitter across re-sorts
    int      _moduleCursor   = 0;
    int      _bandCursor     = 0;
    uint8_t  _peakBins[32]   = {0};

    // Rolling 2D Spectral Waterfall circular matrix (48 time slices x 32 frequency bins = 1.5 KB BSS)
    uint8_t      _waterfall[WATERFALL_ROWS][32] = {{0}};
    uint8_t      _waterfallHead                 = 0;
    uint8_t      _waterfallFilled               = 0;
    uint32_t     _lastWaterfallMs               = 0;
    SignalDomain _waterfallDomain               = SignalDomain::ALL;

    // Edge-accurate keyboard state tracker + smooth key auto-repeat
    char     _prevWord[8]    = {0};
    uint8_t  _prevWordLen    = 0;
    uint16_t _prevSpecMask   = 0;
    uint32_t _navHoldStartMs = 0;
    uint32_t _navLastRepMs   = 0;
    uint8_t  _lastNavDir     = 0; // 1=up, 2=down, 3=left, 4=right

    // Non-intrusive toast feedback banner
    char     _toastText[34]  = {0};
    uint16_t _toastColor     = 0;
    uint32_t _toastUntilMs   = 0;

    void refreshSnapshot(bool forceRefresh = false);
    void invalidateSnapshot() { _snapshotValid = false; }
    void applyUserBrightness();
    void noteUserActivity(uint32_t nowMs);
    void enterBlackoutMode(uint32_t nowMs);
    void exitBlackoutMode(uint32_t nowMs);
    void clearWaterfallHistory();
    void updateWaterfallHistory(uint32_t nowMs);
    void syncSelectedSource();
    void moveSourceSelection(int delta);
    void toggleLockOnSelected();
    void syncKeyboardBaseline();
    void showToast(const char* msg, uint16_t accentCol, uint32_t durationMs = 1250);

    // Color helper (compile-time RGB565 palette)
    uint16_t domainColor(SignalDomain d) const;

    // Sub-renderers (240 x 135)
    void drawTopBar(uint32_t nowMs);
    void drawTabBar();
    void drawContextInfoStrip(const char* infoText, uint16_t accentCol);
    void drawBottomHint(const char* hintText);
    void drawToastOverlay(uint32_t nowMs);
    void drawBlackoutSplash();
    void drawWaterfallMatrix(int x, int y, int rowsToDraw);
    void drawPolarLobeWidget(int cx, int cy, int radius, const SignalSource& src, uint32_t nowMs, bool showTargetDot);

    void drawSpatialPage(uint32_t nowMs);
    void drawSpectrumPage(uint32_t nowMs);
    void drawModulesPage(uint32_t nowMs);
    void drawSourcesPage(uint32_t nowMs);
    void drawSourceDetailPage(uint32_t nowMs);
    void drawHelpOverlay();

    void formatDistance(float meters, char* out, size_t len) const;
    void formatRelativeBearing(float relDeg, char* out, size_t len) const;
    void formatDuration(uint32_t ms, char* out, size_t len) const;
    void formatByteRate(uint32_t bytesPerSec, char* out, size_t len) const;
    void handleModuleToggle(ModuleId id);
    void adjustBandItem(int dir);
};
