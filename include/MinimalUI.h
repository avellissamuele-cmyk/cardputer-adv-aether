#pragma once
#include <M5Cardputer.h>
#include "SensorManager.h"

enum class UIPage : uint8_t {
    SPATIAL_RADAR = 0, // 1: Polar Spatial Map + 16-Sector Lobe + Source Inspector
    SPECTRUM_BAND = 1, // 2: Live 32-Bin Spectrum + Auto-Squelch & RF Tuning
    MODULE_MATRIX = 2, // 3: Auto-Detected Integrated/Cap/Grove Sensors & Modes
    SOURCE_LIST   = 3  // 4: Proximity-Sorted Active Signal Table
};

class MinimalUI {
public:
    explicit MinimalUI(SensorManager& sensors);

    void begin();
    void showBootSummary(uint32_t durationMs = 1350);
    void handleKeyboard(uint32_t nowMs);
    void render(uint32_t nowMs);

private:
    SensorManager& _sensors;
    M5Canvas       _canvas;

    // Thread-safe per-frame UI snapshot from SensorManager
    ModuleConfig     _snapMods;
    FilterConfig     _snapFilt;
    EnvironmentState _snapEnv;
    SignalSource     _snapSources[SensorManager::MAX_SOURCES];
    size_t           _snapCount = 0;

    UIPage   _page           = UIPage::SPATIAL_RADAR;
    bool     _helpOpen       = false;
    int      _helpScroll     = 0;
    int      _selectedSrcIdx = 0;
    int      _moduleCursor   = 0;
    int      _bandCursor     = 0;
    uint8_t  _peakBins[32]   = {0};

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

    void refreshSnapshot();
    void syncKeyboardBaseline();
    void showToast(const char* msg, uint16_t accentCol, uint32_t durationMs = 1250);

    // Color & label helpers (RGB565)
    uint16_t    domainColor(SignalDomain d) const;
    const char* domainShortName(SignalDomain d) const;
    const char* envProfileName(EnvironmentProfile p) const;
    const char* wifiModeName(Wifi24gMode mode) const;

    // Sub-renderers (240 x 135)
    void drawTopBar(uint32_t nowMs);
    void drawTabBar();
    void drawBottomHint(const char* hintText);
    void drawToastOverlay(uint32_t nowMs);
    void drawSpatialPage(uint32_t nowMs);
    void drawSpectrumPage(uint32_t nowMs);
    void drawModulesPage(uint32_t nowMs);
    void drawSourcesPage(uint32_t nowMs);
    void drawHelpOverlay();

    void formatDistance(float meters, char* out, size_t len) const;
    void formatRelativeBearing(float relDeg, char* out, size_t len) const;
    void handleModuleToggle(int idx);
    void adjustBandItem(int dir);
};
