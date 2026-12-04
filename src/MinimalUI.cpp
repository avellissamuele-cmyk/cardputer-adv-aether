#include "MinimalUI.h"
#include "ManualContent.h"
#include "UiTheme.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

using UiTheme::rgb565;

namespace {

enum SpecKeyBits : uint16_t {
    SK_TAB   = 1u << 0,
    SK_ENTER = 1u << 1,
    SK_BKSP  = 1u << 2,
    SK_DEL   = 1u << 3,
    SK_SPACE = 1u << 4,
    SK_ESC   = 1u << 5,
    SK_UP    = 1u << 6,
    SK_DOWN  = 1u << 7,
    SK_LEFT  = 1u << 8,
    SK_RIGHT = 1u << 9,
    SK_F1    = 1u << 10,
    SK_F2    = 1u << 11,
    SK_F3    = 1u << 12,
    SK_F4    = 1u << 13
};

uint16_t packSpecialKeys(const Keyboard_Class::KeysState& st) {
    uint16_t m = 0;
    if (st.tab)       m |= SK_TAB;
    if (st.enter)     m |= SK_ENTER;
    if (st.backspace) m |= SK_BKSP;
    if (st.del)       m |= SK_DEL;
    if (st.space)     m |= SK_SPACE;
    if (st.esc)       m |= SK_ESC;
    if (st.up)        m |= SK_UP;
    if (st.down)      m |= SK_DOWN;
    if (st.left)      m |= SK_LEFT;
    if (st.right)     m |= SK_RIGHT;
    if (st.f1)        m |= SK_F1;
    if (st.f2)        m |= SK_F2;
    if (st.f3)        m |= SK_F3;
    if (st.f4)        m |= SK_F4;
    for (uint8_t hk : st.hid_keys) {
        if (hk == KEY_ESCAPE) m |= SK_ESC;
        if (hk == KEY_DELETE) m |= SK_DEL;
    }
    return m;
}

} // namespace

// ============================================================================
// MINIMAL UI IMPLEMENTATION
// ============================================================================

MinimalUI::MinimalUI(SensorManager& sensors)
    : _sensors(sensors), _canvas(&M5Cardputer.Display) {}

void MinimalUI::begin() {
    M5Cardputer.Display.setRotation(1); // 240 x 135 landscape
    _canvas.setColorDepth(16);
    _canvas.createSprite(240, 135);
    _canvas.setTextWrap(false);
    refreshSnapshot(true);
    _waterfallDomain = _snapFilt.activeDomain;
    applyUserBrightness();
    _lastInputMs     = millis();
    _screenDimmed    = false;
    _displaySleeping = false;
    syncKeyboardBaseline();
}

uint32_t MinimalUI::targetFrameIntervalMs() const {
    if (_displaySleeping) {
        return WATERFALL_SAMPLE_MS; // 8 Hz RAM-only waterfall tick while LCD is in SLPIN
    }
    // Adaptive FPS: 10 FPS (100 ms) on static/paused/dimmed views saves SPI + CPU power;
    // 30 FPS (33 ms) during active live scanning & user interaction.
    if (_helpOpen || _screenDimmed || _snapMods.scanPaused) {
        return 100u;
    }
    return 33u;
}

void MinimalUI::applyUserBrightness() {
    uint8_t idx = (_snapMods.brightnessIdx <= 3u) ? _snapMods.brightnessIdx : 2u;
    M5Cardputer.Display.setBrightness(UiTheme::kBrightnessLevels[idx]);
}

void MinimalUI::noteUserActivity(uint32_t nowMs) {
    _lastInputMs = nowMs;
    if (_screenDimmed && !_snapMods.blackoutMode) {
        _screenDimmed = false;
        applyUserBrightness();
    }
}

void MinimalUI::enterBlackoutMode(uint32_t nowMs) {
    _sensors.setBlackoutMode(true);
    invalidateSnapshot();
    _displaySleeping       = false;
    _blackoutSplashUntilMs = nowMs + 580u;
    M5Cardputer.Display.setBrightness(48u);
}

void MinimalUI::exitBlackoutMode(uint32_t nowMs) {
    _sensors.setBlackoutMode(false);
    if (_displaySleeping) {
        M5Cardputer.Display.wakeup();
    }
    _displaySleeping       = false;
    _blackoutSplashUntilMs = 0;
    _screenDimmed          = false;
    _lastInputMs           = nowMs;
    refreshSnapshot(true);
    applyUserBrightness();

    char msg[34];
    if (_snapMods.sdCardOnline) {
        snprintf(msg, sizeof(msg), "Pocket Log: %u sorg (%lu rec)",
                 static_cast<unsigned>(_snapEnv.sdUniqueSources),
                 static_cast<unsigned long>(_snapEnv.sdLoggedRows));
    } else {
        snprintf(msg, sizeof(msg), "Blackout OFF (%u sorg. attive)",
                 static_cast<unsigned>(_snapCount));
    }
    showToast(msg, UiTheme::kEmerald, 1750);
}

void MinimalUI::clearWaterfallHistory() {
    memset(_waterfall, 0, sizeof(_waterfall));
    memset(_peakBins, 0, sizeof(_peakBins));
    _waterfallHead   = 0;
    _waterfallFilled = 0;
}

void MinimalUI::updateWaterfallHistory(uint32_t nowMs) {
    if (_waterfallDomain != _snapFilt.activeDomain) {
        clearWaterfallHistory();
        _waterfallDomain = _snapFilt.activeDomain;
    }
    if (_snapMods.scanPaused) return;
    if (_lastWaterfallMs != 0 && (nowMs - _lastWaterfallMs < WATERFALL_SAMPLE_MS)) return;

    _lastWaterfallMs = nowMs;
    _waterfallHead   = static_cast<uint8_t>((_waterfallHead + 1u) % WATERFALL_ROWS);
    memcpy(_waterfall[_waterfallHead], _snapEnv.spectrumBins, 32);
    if (_waterfallFilled < WATERFALL_ROWS) {
        ++_waterfallFilled;
    }
}

void MinimalUI::refreshSnapshot(bool forceRefresh) {
    bool wantListSort = (_page == UIPage::SOURCE_LIST);
    if (!forceRefresh && _snapshotValid && _snapshotListOrder == wantListSort) {
        return;
    }
    _sensors.getUiSnapshot(_snapMods, _snapFilt, _snapEnv, _snapSources, _snapCount, wantListSort);
    _snapshotValid     = true;
    _snapshotListOrder = wantListSort;
    syncSelectedSource();
}

void MinimalUI::syncSelectedSource() {
    if (_snapCount == 0) {
        _selectedSrcIdx = 0;
        return;
    }
    if (_selectedUid != 0) {
        for (size_t i = 0; i < _snapCount; ++i) {
            if (_snapSources[i].uid == _selectedUid) {
                _selectedSrcIdx = static_cast<int>(i);
                return;
            }
        }
    }
    if (_selectedSrcIdx < 0) _selectedSrcIdx = 0;
    if (_selectedSrcIdx >= static_cast<int>(_snapCount)) {
        _selectedSrcIdx = static_cast<int>(_snapCount) - 1;
    }
    _selectedUid = _snapSources[_selectedSrcIdx].uid;
}

void MinimalUI::moveSourceSelection(int delta) {
    refreshSnapshot();
    if (_snapCount == 0) {
        _selectedSrcIdx = 0;
        _selectedUid    = 0;
        return;
    }
    int next = _selectedSrcIdx + delta;
    if (next < 0) next = 0;
    if (next >= static_cast<int>(_snapCount)) next = static_cast<int>(_snapCount) - 1;
    _selectedSrcIdx = next;
    _selectedUid    = _snapSources[_selectedSrcIdx].uid;
}

void MinimalUI::toggleLockOnSelected() {
    refreshSnapshot();
    if (_snapCount == 0) {
        if (_snapFilt.lockedSourceUid != 0) {
            _sensors.clearTargetLock();
            invalidateSnapshot();
            showToast("Target Lock rimosso", UiTheme::kTextMuted);
        } else {
            showToast("Nessuna sorgente da bloccare", UiTheme::kDanger);
        }
        return;
    }
    const SignalSource& sel = _snapSources[_selectedSrcIdx];
    bool locked = _sensors.toggleTargetLock(sel.uid);
    invalidateSnapshot();
    if (locked) {
        char msg[32];
        char shortLbl[15];
        strncpy(shortLbl, sel.label, 14);
        shortLbl[14] = '\0';
        snprintf(msg, sizeof(msg), "LOCK: %s", shortLbl);
        showToast(msg, UiTheme::kGold, 1500);
    } else {
        showToast("Target Lock disattivato", UiTheme::kTextMuted);
    }
}

void MinimalUI::syncKeyboardBaseline() {
    const auto& st = M5Cardputer.Keyboard.keysState();
    _prevSpecMask  = packSpecialKeys(st);
    _prevWordLen   = 0;
    for (char c : st.word) {
        if (_prevWordLen < sizeof(_prevWord)) {
            _prevWord[_prevWordLen++] = c;
        }
    }
}

void MinimalUI::showToast(const char* msg, uint16_t accentCol, uint32_t durationMs) {
    if (!msg) return;
    strncpy(_toastText, msg, sizeof(_toastText) - 1);
    _toastText[sizeof(_toastText) - 1] = '\0';
    _toastColor   = accentCol;
    _toastUntilMs = millis() + durationMs;
}

uint16_t MinimalUI::domainColor(SignalDomain d) const {
    switch (d) {
        case SignalDomain::SUB_GHZ:     return UiTheme::kCyan;
        case SignalDomain::NFC_HF:      return UiTheme::kMint;
        case SignalDomain::GNSS_L1:     return UiTheme::kSkyBlue;
        case SignalDomain::MW_2G4:      return UiTheme::kEmerald;
        case SignalDomain::MW_24G:      return UiTheme::kLime;
        case SignalDomain::INFRARED:    return UiTheme::kAmber;
        case SignalDomain::ULTRAVIOLET: return UiTheme::kViolet;
        case SignalDomain::ACOUSTIC:    return UiTheme::kRose;
        default:                        return UiTheme::kTextPlatinum;
    }
}

void MinimalUI::formatDistance(float meters, char* out, size_t len) const {
    if (meters < 1.0f) {
        snprintf(out, len, "%dcm", static_cast<int>(roundf(meters * 100.0f)));
    } else if (meters < 10.0f) {
        snprintf(out, len, "%.1fm", meters);
    } else {
        snprintf(out, len, "%.0fm", meters);
    }
}

void MinimalUI::formatRelativeBearing(float relDeg, char* out, size_t len) const {
    int a = static_cast<int>(roundf(relDeg));
    while (a > 180)  a -= 360;
    while (a < -180) a += 360;
    if (a >= -12 && a <= 12) {
        snprintf(out, len, "FRONTE");
    } else if (a > 160 || a < -160) {
        snprintf(out, len, "RETRO");
    } else if (a < 0) {
        snprintf(out, len, "SX %d", -a);
    } else {
        snprintf(out, len, "DX %d", a);
    }
}

void MinimalUI::formatDuration(uint32_t ms, char* out, size_t len) const {
    uint32_t sec = ms / 1000u;
    if (sec < 60u) {
        snprintf(out, len, "%us", static_cast<unsigned>(sec));
    } else if (sec < 3600u) {
        snprintf(out, len, "%um%02us", static_cast<unsigned>(sec / 60u), static_cast<unsigned>(sec % 60u));
    } else {
        snprintf(out, len, "%uh%02um", static_cast<unsigned>(sec / 3600u), static_cast<unsigned>((sec % 3600u) / 60u));
    }
}

void MinimalUI::formatByteRate(uint32_t bytesPerSec, char* out, size_t len) const {
    if (bytesPerSec == 0) {
        snprintf(out, len, "--");
    } else if (bytesPerSec < 1024u) {
        snprintf(out, len, "%u B/s", static_cast<unsigned>(bytesPerSec));
    } else {
        snprintf(out, len, "%.1fKB/s", static_cast<float>(bytesPerSec) / 1024.0f);
    }
}

void MinimalUI::showBootSummary(uint32_t durationMs) {
    uint32_t startMs = millis();

    while (millis() - startMs < durationMs) {
        uint32_t now = millis();
        _sensors.lockInI2C();
        M5Cardputer.update();
        _sensors.unlockInI2C();
        _sensors.updateCore1(now);
        refreshSnapshot(true);

        if (M5Cardputer.Keyboard.isPressed() > 0 || M5Cardputer.BtnA.wasPressed()) {
            const auto& st = M5Cardputer.Keyboard.keysState();
            for (char c : st.word) {
                if (c == 'h' || c == 'H' || c == '?') _helpOpen = true;
            }
            break;
        }

        _canvas.fillSprite(UiTheme::kBgCanvas);

        _canvas.fillRect(0, 0, 240, 16, rgb565(12, 18, 28));
        _canvas.drawFastHLine(0, 16, 240, UiTheme::kBorderSplash);
        _canvas.setTextColor(UiTheme::kCyan);
        _canvas.setCursor(6, 4);
        _canvas.print("AETHER // ADV v2.3");
        _canvas.setTextColor(_snapMods.sdCardOnline ? UiTheme::kEmerald : UiTheme::kTextMuted);
        _canvas.setCursor(132, 4);
        if (_snapMods.sdCardOnline) {
            char sdBoot[20];
            snprintf(sdBoot, sizeof(sdBoot), "SD SESS_%04u", _snapEnv.sdSessionId);
            _canvas.print(sdBoot);
        } else {
            char hwCnt[20];
            snprintf(hwCnt, sizeof(hwCnt), "%u MODULI ATTIVI", _sensors.countDetectedModules());
            _canvas.print(hwCnt);
        }

        _canvas.fillCircle(9, 26, 2, UiTheme::kEmerald);
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(16, 22);
        _canvas.print("2.4G RF:");
        _canvas.setTextColor(UiTheme::kEmerald);
        _canvas.setCursor(78, 22);
        _canvas.print("Sniffer 802.11 + NimBLE");

        _canvas.fillCircle(9, 39, 2, _snapMods.imuOnline ? UiTheme::kEmerald : rgb565(100, 116, 139));
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(16, 35);
        _canvas.print("Sensori:");
        _canvas.setTextColor(UiTheme::kEmerald);
        _canvas.setCursor(78, 35);
        if (_snapMods.imuOnline && _snapMods.micOnline) {
            _canvas.print("IMU 3D Bias + Mic MEMS");
        } else if (_snapMods.imuOnline) {
            _canvas.print("BMI270 3D Calibrato");
        } else {
            _canvas.print("Codec ES8311 Attivo");
        }

        bool hasCap = (_snapMods.rearCap != RearCapMode::NONE) &&
                      (_snapMods.rearCapOnline || _snapMods.nfcOnline || _snapMods.gnssOnline);
        _canvas.fillCircle(9, 52, 2, hasCap ? UiTheme::kCyan : rgb565(100, 116, 139));
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(16, 48);
        _canvas.print("Slot EXT:");
        _canvas.setTextColor(hasCap ? UiTheme::kCyan : rgb565(130, 144, 164));
        _canvas.setCursor(78, 48);
        if (_snapMods.rearCap == RearCapMode::CAP_CC1101_U219) {
            if (_snapMods.nfcOnline) {
                char capTxt[28];
                snprintf(capTxt, sizeof(capTxt), "CC1101 + NFC(Tara %u)", _snapMods.nfcBaselineAmp);
                _canvas.print(capTxt);
            } else {
                _canvas.print("Cap CC1101 Sub-GHz");
            }
        } else if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
            _canvas.print(_snapMods.gnssOnline ? "SX1262 + GNSS U214" : "Cap LoRa1262 U214");
        } else {
            _canvas.print("Nessun Cap inserito");
        }

        bool hasExt = _snapMods.extMw24gOnline || _snapMods.extIrUnitOnline ||
                      _snapMods.extTmosOnline  || _snapMods.extTofOnline    || _snapMods.extUvI2cOnline;
        _canvas.fillCircle(9, 65, 2, (hasExt || _snapMods.extIrRxEnabled) ? UiTheme::kGold : rgb565(100, 116, 139));
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(16, 61);
        _canvas.print("Esterni:");
        char extBuf[28] = {0};
        if (!hasExt) {
            snprintf(extBuf, sizeof(extBuf), _snapMods.extIrRxEnabled ? "Unit IR U002 Pronta" : "Nessun modulo Grove");
        } else {
            size_t pos = 0;
            auto appendTag = [&](const char* t) {
                if (pos > 0 && pos + 1 < sizeof(extBuf)) extBuf[pos++] = ' ';
                snprintf(extBuf + pos, sizeof(extBuf) - pos, "%s", t);
                pos = strlen(extBuf);
            };
            if (_snapMods.extMw24gOnline)  appendTag("24G");
            if (_snapMods.extTmosOnline)   appendTag("TMOS");
            if (_snapMods.extTofOnline)    appendTag("ToF");
            if (_snapMods.extIrUnitOnline) appendTag("U002-IR");
            if (_snapMods.extUvI2cOnline)  appendTag(_snapMods.uvModel == UvSensorModel::LTR390_I2C ? "LTR390" : "VEML");
        }
        _canvas.setTextColor((hasExt || _snapMods.extIrRxEnabled) ? UiTheme::kGold : rgb565(130, 144, 164));
        _canvas.setCursor(78, 61);
        _canvas.print(extBuf);

        _canvas.drawFastHLine(6, 75, 228, UiTheme::kBorderSubtle);
        _canvas.setTextColor(UiTheme::kTextMuted);
        _canvas.setCursor(6, 81);
        _canvas.print("Attive:");

        int px = 52;
        for (uint8_t d = 1; d < static_cast<uint8_t>(SignalDomain::COUNT); ++d) {
            SignalDomain dom = static_cast<SignalDomain>(d);
            if (!_sensors.isDomainScannable(dom)) continue;
            const char* nm = SpectrumNames::domainShort(dom);
            int w = static_cast<int>(strlen(nm)) * 6 + 6;
            if (px + w > 236) break;
            _canvas.fillRoundRect(px, 79, w, 11, 2, domainColor(dom));
            _canvas.setTextColor(UiTheme::kTextDarkOnPill);
            _canvas.setCursor(px + 3, 81);
            _canvas.print(nm);
            px += w + 3;
        }

        uint32_t elapsed = millis() - startMs;
        int progW = constrain(static_cast<int>((elapsed * 228) / durationMs), 8, 228);
        _canvas.fillRect(6, 106, 228, 3, rgb565(20, 28, 40));
        _canvas.fillRect(6, 106, progW, 3, UiTheme::kCyan);

        _canvas.fillRect(0, 122, 240, 13, rgb565(10, 14, 20));
        _canvas.setTextColor(rgb565(120, 136, 156));
        _canvas.setCursor(6, 125);
        _canvas.print("INVIO:Scheda  D:Salva SD  H:Manuale");

        _canvas.pushSprite(0, 0);
        delay(18);
    }

    _lastInputMs = millis();
    syncKeyboardBaseline();
}

void MinimalUI::handleModuleToggle(ModuleId id) {
    refreshSnapshot();
    switch (id) {
        case ModuleId::REAR_CAP: {
            uint8_t next = (static_cast<uint8_t>(_snapMods.rearCap) + 1) % 3;
            _sensors.toggleModule(ModuleId::REAR_CAP);
            const char* cMsg = (next == 1) ? "Cap: CC1101 + NFC" :
                               (next == 2) ? "Cap: SX1262 + GNSS" : "Cap: Disattivato";
            showToast(cMsg, UiTheme::kCyan);
            break;
        }
        case ModuleId::WIFI_2G4:
            _sensors.toggleModule(ModuleId::WIFI_2G4);
            showToast(!_snapMods.wifi24gEnabled ? "Wi-Fi 2.4G: ATTIVO" : "Wi-Fi 2.4G: SPENTO", UiTheme::kEmerald);
            break;
        case ModuleId::BLE_5:
            _sensors.toggleModule(ModuleId::BLE_5);
            showToast(!_snapMods.ble24gEnabled ? "BLE NimBLE: ATTIVO" : "BLE NimBLE: SPENTO", UiTheme::kEmerald);
            break;
        case ModuleId::MEMS_MIC:
            if (_snapMods.micOnline) {
                _sensors.toggleModule(ModuleId::MEMS_MIC);
                showToast(!_snapMods.acousticMicEnabled ? "Mic MEMS: ATTIVO" : "Mic MEMS: SPENTO", UiTheme::kRose);
            } else {
                showToast("Mic MEMS non disponibile", UiTheme::kDanger);
            }
            break;
        case ModuleId::IMU_COMPASS:
            _sensors.toggleModule(ModuleId::IMU_COMPASS);
            showToast(!_snapMods.imuCompassEnabled ? "Bussola 3D: ATTIVA" : "Bussola 3D: SPENTA", UiTheme::kSkyBlue);
            break;
        case ModuleId::SUB_GHZ:
            if (_snapMods.rearCapOnline) {
                _sensors.toggleModule(ModuleId::SUB_GHZ);
                showToast(!_snapMods.subGhzEnabled ? "Sub-GHz: ATTIVO" : "Sub-GHz: SPENTO", UiTheme::kCyan);
            } else {
                showToast("Cap Sub-GHz non rilevato", UiTheme::kDanger);
            }
            break;
        case ModuleId::NFC_13M:
            if (_snapMods.nfcOnline) {
                _sensors.toggleModule(ModuleId::NFC_13M);
                showToast(!_snapMods.nfc13mEnabled ? "NFC 13.56M: ATTIVO" : "NFC 13.56M: SPENTO", UiTheme::kMint);
            } else {
                showToast("ST25R3916 non rilevato", UiTheme::kDanger);
            }
            break;
        case ModuleId::GNSS_L1:
            if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
                _sensors.toggleModule(ModuleId::GNSS_L1);
                showToast(!_snapMods.gnssEnabled ? "GNSS L1: ATTIVO" : "GNSS L1: SPENTO", UiTheme::kSkyBlue);
            } else {
                showToast("Richiede Cap LoRa-1262", UiTheme::kDanger);
            }
            break;
        case ModuleId::RADAR_24G:
            if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
                showToast("UART1 in uso dal GNSS", UiTheme::kGold);
            } else {
                _sensors.toggleModule(ModuleId::RADAR_24G);
                showToast(!_snapMods.extMw24gEnabled ? "Radar 24G: ATTIVO" : "Radar 24G: SPENTO", UiTheme::kLime);
            }
            break;
        case ModuleId::UNIT_IR_U002:
            _sensors.toggleModule(ModuleId::UNIT_IR_U002);
            showToast(!_snapMods.extIrRxEnabled ? "Unit IR U002 RX: ON" : "Unit IR U002 RX: OFF", UiTheme::kAmber);
            break;
        case ModuleId::IR_BEACON_TX:
            _sensors.toggleModule(ModuleId::IR_BEACON_TX);
            showToast(!_snapMods.irBeaconTxEnabled ? "Beacon RMT 38k: ON" : "Beacon RMT 38k: OFF", UiTheme::kAmber);
            break;
        case ModuleId::UV_SENSOR:
            _sensors.toggleModule(ModuleId::UV_SENSOR);
            showToast(!_snapMods.extUvEnabled ? "Sensore UV: ATTIVO" : "Sensore UV: SPENTO", UiTheme::kViolet);
            break;
        case ModuleId::AUDIO_SONAR:
            _sensors.toggleModule(ModuleId::AUDIO_SONAR);
            showToast(!_snapMods.audioClickEnabled ? "Audio Sonar: ATTIVO" : "Audio Sonar: MUTO", UiTheme::kTextPlatinum);
            break;
        case ModuleId::SD_LOGGER:
            _sensors.toggleModule(ModuleId::SD_LOGGER);
            showToast(!_snapMods.sdLoggingEnabled ? "Auto-Log SD: ATTIVO" : "Auto-Log SD: PAUSA", UiTheme::kEmerald);
            break;
        default: break;
    }
    invalidateSnapshot();
}

void MinimalUI::adjustBandItem(int dir) {
    refreshSnapshot();
    switch (_bandCursor) {
        case 0:
            _sensors.cycleDomainFilter(dir);
            invalidateSnapshot();
            break;
        case 1:
            _sensors.adjustSquelch(dir);
            invalidateSnapshot();
            break;
        case 2:
            _sensors.adjustWifiChannel(dir);
            invalidateSnapshot();
            break;
        case 3:
            _sensors.cycleWifiMode();
            invalidateSnapshot();
            break;
        case 4:
            if (_snapMods.rearCapOnline) {
                _sensors.cycleSubGhzPreset(dir);
                invalidateSnapshot();
            } else {
                showToast("Inserire Cap Sub-GHz", UiTheme::kDanger);
            }
            break;
        case 5:
            if (_snapMods.rearCapOnline) {
                _sensors.stepFrequency(dir);
                invalidateSnapshot();
            } else {
                showToast("Inserire Cap Sub-GHz", UiTheme::kDanger);
            }
            break;
        case 6:
            _sensors.adjustPathLoss(dir);
            invalidateSnapshot();
            break;
        case 7:
            _sensors.cycleRadarRange();
            invalidateSnapshot();
            break;
        default: break;
    }
}

void MinimalUI::handleKeyboard(uint32_t nowMs) {
    invalidateSnapshot();

    const bool g0Pressed  = M5Cardputer.BtnA.wasPressed();
    const bool inBlackout = _sensors.modules().blackoutMode;

    const auto& st    = M5Cardputer.Keyboard.keysState();
    uint16_t curSpec  = packSpecialKeys(st);
    uint16_t justSpec = curSpec & static_cast<uint16_t>(~_prevSpecMask);

    char    oldWord[8] = {0};
    uint8_t oldLen     = _prevWordLen;
    memcpy(oldWord, _prevWord, oldLen);

    char    curWord[8] = {0};
    uint8_t curLen     = 0;
    for (char c : st.word) {
        if (curLen < sizeof(curWord)) curWord[curLen++] = c;
    }

    _prevSpecMask = curSpec;
    _prevWordLen  = curLen;
    memcpy(_prevWord, curWord, curLen);

    auto isNewChar = [&](char target) -> bool {
        bool inCur = false;
        for (uint8_t i = 0; i < curLen; ++i) {
            if (curWord[i] == target) { inCur = true; break; }
        }
        if (!inCur) return false;
        for (uint8_t i = 0; i < oldLen; ++i) {
            if (oldWord[i] == target) return false;
        }
        return true;
    };

    auto charJust = [&](char a, char b = 0) -> bool {
        if (isNewChar(a)) return true;
        if (b != 0 && isNewChar(b)) return true;
        return false;
    };

    auto charHeld = [&](char a, char b = 0) -> bool {
        for (uint8_t i = 0; i < curLen; ++i) {
            if (curWord[i] == a || (b != 0 && curWord[i] == b)) return true;
        }
        return false;
    };

    // 0) Pocket Lock during Blackout / Pocket Logger ('K'): ignore accidental keys; wake only on 'K' or 'G0'
    if (inBlackout) {
        _lastNavDir     = 0;
        _navHoldStartMs = 0;
        if (g0Pressed || charJust('k', 'K')) {
            exitBlackoutMode(nowMs);
        }
        return;
    }

    // Auto-dim LCD after 45 seconds of inactivity to conserve battery
    if (!_screenDimmed && _lastInputMs != 0 && (nowMs - _lastInputMs >= UiTheme::kAutoDimTimeoutMs)) {
        _screenDimmed = true;
        M5Cardputer.Display.setBrightness(UiTheme::kAutoDimBrightness);
    }

    if (g0Pressed) {
        noteUserActivity(nowMs);
        if (_helpOpen) {
            _helpOpen = false;
        } else {
            _sensors.cycleDomainFilter(+1);
            refreshSnapshot(true);
            char msg[28];
            snprintf(msg, sizeof(msg), "Banda: %s", SpectrumNames::domainShort(_snapFilt.activeDomain));
            showToast(msg, domainColor(_snapFilt.activeDomain));
        }
    }

    if (curSpec != 0 || curLen > 0) {
        noteUserActivity(nowMs);
    }

    // Global Blackout / Pocket Logger activation ('K')
    if (charJust('k', 'K')) {
        enterBlackoutMode(nowMs);
        return;
    }

    uint8_t heldDir = 0;
    if ((curSpec & SK_UP)    || charHeld(';', ':')) heldDir = 1;
    else if ((curSpec & SK_DOWN)  || charHeld('.', '>')) heldDir = 2;
    else if ((curSpec & SK_LEFT)  || charHeld(',', '<') || charHeld('[', '-')) heldDir = 3;
    else if ((curSpec & SK_RIGHT) || charHeld('/', ']') || charHeld('=', '+')) heldDir = 4;

    bool upTrig    = ((justSpec & SK_UP)    != 0) || charJust(';', ':');
    bool downTrig  = ((justSpec & SK_DOWN)  != 0) || charJust('.', '>');
    bool leftTrig  = ((justSpec & SK_LEFT)  != 0) || charJust(',', '<') || charJust('[', '-');
    bool rightTrig = ((justSpec & SK_RIGHT) != 0) || charJust('/', ']') || charJust('=', '+');

    if (heldDir == 0) {
        _lastNavDir     = 0;
        _navHoldStartMs = 0;
    } else if (heldDir != _lastNavDir) {
        _lastNavDir     = heldDir;
        _navHoldStartMs = nowMs;
        _navLastRepMs   = nowMs;
    } else if (nowMs - _navHoldStartMs >= 320 && nowMs - _navLastRepMs >= 90) {
        _navLastRepMs = nowMs;
        if (heldDir == 1) upTrig    = true;
        if (heldDir == 2) downTrig  = true;
        if (heldDir == 3) leftTrig  = true;
        if (heldDir == 4) rightTrig = true;
    }

    bool helpToggle = charJust('h', 'H') || charJust('?');
    bool escTrig    = ((justSpec & SK_ESC) != 0) || charJust('`', '~');
    bool tabTrig    = ((justSpec & SK_TAB) != 0);
    bool enterTrig  = ((justSpec & SK_ENTER) != 0);
    bool spaceTrig  = ((justSpec & SK_SPACE) != 0) || charJust(' ');
    bool backTrig   = ((justSpec & (SK_BKSP | SK_DEL)) != 0);

    // 1) Multi-Chapter Manual ('H' / '?') has highest overlay priority
    if (helpToggle) {
        _helpOpen = !_helpOpen;
        return;
    }
    if (_helpOpen) {
        if (escTrig || backTrig || enterTrig || tabTrig) {
            _helpOpen = false;
            return;
        }
        if (leftTrig) {
            _helpChapter = (_helpChapter + 4) % 5;
            _helpScroll  = 0;
            return;
        }
        if (rightTrig) {
            _helpChapter = (_helpChapter + 1) % 5;
            _helpScroll  = 0;
            return;
        }
        if (charJust('1')) { _helpChapter = 0; _helpScroll = 0; return; }
        if (charJust('2')) { _helpChapter = 1; _helpScroll = 0; return; }
        if (charJust('3')) { _helpChapter = 2; _helpScroll = 0; return; }
        if (charJust('4')) { _helpChapter = 3; _helpScroll = 0; return; }
        if (charJust('5')) { _helpChapter = 4; _helpScroll = 0; return; }

        int maxScroll = max(0, ManualContent::kManualChapters[_helpChapter].count - 7);
        if (upTrig && _helpScroll > 0) --_helpScroll;
        if (downTrig && _helpScroll < maxScroll) ++_helpScroll;
        if (spaceTrig) {
            _helpScroll = (_helpScroll >= maxScroll) ? 0 : min(maxScroll, _helpScroll + 6);
        }
        return;
    }

    // 2) Global Tab Switching (also exits Source Detail Inspector cleanly)
    if (tabTrig) {
        _detailOpen = false;
        _page = static_cast<UIPage>((static_cast<uint8_t>(_page) + 1) % 4);
        return;
    }
    if (charJust('1', '!') || (justSpec & SK_F1)) { _detailOpen = false; _page = UIPage::SPATIAL_RADAR; return; }
    if (charJust('2', '@') || (justSpec & SK_F2)) { _detailOpen = false; _page = UIPage::SPECTRUM_BAND; return; }
    if (charJust('3', '#') || (justSpec & SK_F3)) { _detailOpen = false; _page = UIPage::MODULE_MATRIX; return; }
    if (charJust('4', '$') || (justSpec & SK_F4)) { _detailOpen = false; _page = UIPage::SOURCE_LIST;   return; }

    // 3) Dedicated Source Inspector ('SOURCE_DETAIL') modal controls
    if (_detailOpen) {
        if (escTrig || backTrig) {
            _detailOpen = false;
            return;
        }
        if (leftTrig)  { _detailTab = (_detailTab + 2) % 3; return; }
        if (rightTrig) { _detailTab = (_detailTab + 1) % 3; return; }
        if (upTrig)    { moveSourceSelection(-1); return; }
        if (downTrig)  { moveSourceSelection(+1); return; }
        if (charJust('l', 'L') || spaceTrig || enterTrig) {
            toggleLockOnSelected();
            return;
        }
    }

    // 4) Global Professional Shortcuts (work both in main tabs and inside Source Detail!)
    if (charJust('t', 'T')) {
        if (_page != UIPage::SPECTRUM_BAND || _detailOpen) {
            _detailOpen = false;
            _page       = UIPage::SPECTRUM_BAND;
            showToast("2:SPETTRO Waterfall 2D (T=Zoom)", UiTheme::kCyan);
        } else {
            bool exp = _sensors.toggleWaterfallExpanded();
            invalidateSnapshot();
            showToast(exp ? "Waterfall 2D: ESTESO (48 righe)" : "Waterfall 2D: COMPATTO + Param.",
                      UiTheme::kCyan);
        }
        return;
    }
    if (charJust('l', 'L')) {
        toggleLockOnSelected();
        return;
    }
    if (charJust('b', 'B')) {
        _sensors.cycleDomainFilter(+1);
        refreshSnapshot(true);
        char msg[28];
        snprintf(msg, sizeof(msg), "Banda: %s", SpectrumNames::domainShort(_snapFilt.activeDomain));
        showToast(msg, domainColor(_snapFilt.activeDomain));
        return;
    }
    if (escTrig) {
        _sensors.resetDomainToAll();
        invalidateSnapshot();
        showToast("Filtro: TUTTE LE BANDE", UiTheme::kTextPlatinum);
        return;
    }
    if (charJust('q', 'Q')) {
        _sensors.toggleAutoSquelch();
        refreshSnapshot(true);
        char msg[30];
        if (_snapFilt.autoSquelch) {
            snprintf(msg, sizeof(msg), "Squelch AUTO (NF+%ddB)", _snapFilt.squelchMarginDb);
        } else {
            snprintf(msg, sizeof(msg), "Squelch MAN (%d dBm)", _snapFilt.rssiThresholdDbm);
        }
        showToast(msg, UiTheme::kEmerald);
        return;
    }
    if (charJust('w', 'W')) {
        _sensors.cycleWifiMode();
        refreshSnapshot(true);
        char msg[30];
        snprintf(msg, sizeof(msg), "Wi-Fi 2.4G: %s", SpectrumNames::wifiMode(_snapMods.wifiMode));
        showToast(msg, UiTheme::kEmerald);
        return;
    }
    if (charJust('p', 'P')) {
        refreshSnapshot();
        if (_snapMods.rearCapOnline) {
            _sensors.cycleSubGhzPreset(+1);
            refreshSnapshot(true);
            char msg[28];
            snprintf(msg, sizeof(msg), "Preset: %.2f MHz", _snapFilt.subGhzFreqMHz);
            showToast(msg, UiTheme::kCyan);
        } else {
            showToast("Nessun Cap Sub-GHz", UiTheme::kDanger);
        }
        return;
    }
    if (charJust('r', 'R')) {
        _sensors.cycleRadarRange();
        refreshSnapshot(true);
        char rng[10], msg[28];
        formatDistance(_snapFilt.radarMaxRangeM, rng, sizeof(rng));
        snprintf(msg, sizeof(msg), "Portata Radar: %s", rng);
        showToast(msg, UiTheme::kCyan);
        return;
    }
    if (charJust('o', 'O')) {
        SourceSortMode nextOrder = _sensors.cycleSortMode();
        invalidateSnapshot();
        char msg[30];
        snprintf(msg, sizeof(msg), "Ordine Lista: %s", SpectrumNames::sortMode(nextOrder));
        showToast(msg, UiTheme::kCyan);
        return;
    }
    if (charJust('v', 'V')) {
        uint8_t br = _sensors.cycleBrightness();
        _screenDimmed = false;
        M5Cardputer.Display.setBrightness(br);
        invalidateSnapshot();
        unsigned pct = (static_cast<unsigned>(br) * 100u + 127u) / 255u;
        char msg[30];
        snprintf(msg, sizeof(msg), "Luminosita LCD: %u%%", pct);
        showToast(msg, UiTheme::kViolet);
        return;
    }
    if (charJust('s', 'S')) {
        refreshSnapshot();
        bool nextPaused = !_snapMods.scanPaused;
        _sensors.setScanPaused(nextPaused);
        invalidateSnapshot();
        showToast(nextPaused ? "Scansione: IN PAUSA" : "Scansione: ATTIVA",
                  nextPaused ? UiTheme::kGold : UiTheme::kEmerald);
        return;
    }
    if (charJust('z', 'Z')) {
        _sensors.requestZeroHeadingAndCalibrate();
        invalidateSnapshot();
        showToast("Bussola 0 + Tara IMU 3D...", UiTheme::kSkyBlue);
        return;
    }
    if (charJust('m', 'M')) {
        handleModuleToggle(ModuleId::AUDIO_SONAR);
        return;
    }
    if (charJust('d', 'D')) {
        _sensors.requestSdDumpNow();
        showToast("Salvataggio su microSD...", UiTheme::kEmerald, 1400);
        return;
    }
    if (charJust('a', 'A')) {
        _sensors.requestAutoDetect();
        showToast("Rilevamento HW, U002 e SD", UiTheme::kCyan, 1500);
        return;
    }
    if (charJust('c', 'C') || backTrig) {
        _detailOpen  = false;
        _selectedUid = 0;
        _sensors.clearSources();
        invalidateSnapshot();
        clearWaterfallHistory();
        _selectedSrcIdx = 0;
        showToast("Lista e Waterfall puliti (SD ok)", UiTheme::kTextMuted);
        return;
    }

    if (_detailOpen) return;

    // 5) Per-Tab Contextual Navigation
    if (_page == UIPage::SPATIAL_RADAR) {
        if (upTrig)    moveSourceSelection(-1);
        if (downTrig)  moveSourceSelection(+1);
        if (leftTrig)  { _sensors.stepFrequency(-1); invalidateSnapshot(); }
        if (rightTrig) { _sensors.stepFrequency(+1); invalidateSnapshot(); }
        if (enterTrig || spaceTrig) {
            refreshSnapshot();
            if (_snapCount > 0) {
                _detailOpen = true;
            } else {
                showToast("Nessuna sorgente attiva", UiTheme::kTextMuted);
            }
        }
    } else if (_page == UIPage::SOURCE_LIST) {
        if (upTrig)    moveSourceSelection(-1);
        if (downTrig)  moveSourceSelection(+1);
        if (leftTrig)  { _sensors.cycleDomainFilter(-1); invalidateSnapshot(); }
        if (rightTrig) { _sensors.cycleDomainFilter(+1); invalidateSnapshot(); }
        if (enterTrig || spaceTrig) {
            refreshSnapshot();
            if (_snapCount > 0) {
                _detailOpen = true;
            } else {
                showToast("Nessuna sorgente in lista", UiTheme::kTextMuted);
            }
        }
    } else if (_page == UIPage::SPECTRUM_BAND) {
        refreshSnapshot();
        if (_snapFilt.waterfallExpanded) {
            if (leftTrig)  { _sensors.stepFrequency(-1); invalidateSnapshot(); }
            if (rightTrig) { _sensors.stepFrequency(+1); invalidateSnapshot(); }
            if (upTrig)    { _sensors.adjustSquelch(+1); invalidateSnapshot(); }
            if (downTrig)  { _sensors.adjustSquelch(-1); invalidateSnapshot(); }
            if (enterTrig || spaceTrig) {
                _sensors.toggleWaterfallExpanded();
                invalidateSnapshot();
                showToast("Waterfall 2D: COMPATTO + Param.", UiTheme::kCyan);
            }
        } else {
            constexpr int TOTAL_PARAMS = 8;
            if (upTrig)    _bandCursor = (_bandCursor + TOTAL_PARAMS - 1) % TOTAL_PARAMS;
            if (downTrig)  _bandCursor = (_bandCursor + 1) % TOTAL_PARAMS;
            if (leftTrig)  adjustBandItem(-1);
            if (rightTrig) adjustBandItem(+1);
            if (enterTrig || spaceTrig) {
                if (_bandCursor == 0) {
                    _sensors.cycleDomainFilter(+1);
                    invalidateSnapshot();
                } else if (_bandCursor == 1) {
                    _sensors.toggleAutoSquelch();
                    refreshSnapshot(true);
                    showToast(_snapFilt.autoSquelch ? "Squelch: AUTOMATICO" : "Squelch: MANUALE", UiTheme::kEmerald);
                } else if (_bandCursor == 3) {
                    _sensors.cycleWifiMode();
                    refreshSnapshot(true);
                    showToast(SpectrumNames::wifiMode(_snapMods.wifiMode), UiTheme::kEmerald);
                } else if (_bandCursor == 7) {
                    _sensors.cycleRadarRange();
                    invalidateSnapshot();
                } else {
                    _sensors.toggleSubGhzSweep();
                    refreshSnapshot(true);
                    showToast(_snapFilt.subGhzSweepMode ? "Sub-GHz: SWEEP ATTIVO" : "Sub-GHz: FREQ FISSA",
                              UiTheme::kCyan);
                }
            }
        }
    } else if (_page == UIPage::MODULE_MATRIX) {
        constexpr int TOTAL_MODS = static_cast<int>(ModuleId::COUNT);
        if (upTrig)   _moduleCursor = (_moduleCursor + TOTAL_MODS - 1) % TOTAL_MODS;
        if (downTrig) _moduleCursor = (_moduleCursor + 1) % TOTAL_MODS;
        if (enterTrig || spaceTrig || leftTrig || rightTrig) {
            handleModuleToggle(static_cast<ModuleId>(_moduleCursor));
        }
    }
}

// ============================================================================
// SHARED UI BARS & POLAR WIDGETS
// ============================================================================

void MinimalUI::drawTopBar(uint32_t nowMs) {
    _canvas.fillRect(0, 0, 240, 14, UiTheme::kBgTopBar);

    uint16_t domCol    = domainColor(_snapFilt.activeDomain);
    const char* domTxt = SpectrumNames::domainShort(_snapFilt.activeDomain);
    int pillW = max(34, static_cast<int>(strlen(domTxt)) * 6 + 6);
    _canvas.fillRoundRect(2, 2, pillW, 10, 2, domCol);
    _canvas.setTextColor(UiTheme::kTextDarkOnPill);
    _canvas.setTextSize(1);
    int txtX = 2 + (pillW - static_cast<int>(strlen(domTxt)) * 6) / 2;
    _canvas.setCursor(txtX, 3);
    _canvas.print(domTxt);

    int envX = pillW + 4;
    if (_snapMods.scanPaused) {
        _canvas.fillRoundRect(envX, 2, 34, 10, 2, UiTheme::kGold);
        _canvas.setTextColor(rgb565(10, 14, 20));
        _canvas.setCursor(envX + 2, 3);
        _canvas.print("PAUSA");
    } else {
        uint16_t pulseCol = ((nowMs / 450) % 2 == 0) ? UiTheme::kEmerald : rgb565(22, 101, 74);
        _canvas.fillCircle(envX + 2, 7, 2, pulseCol);
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(envX + 6, 3);
        _canvas.print(SpectrumNames::envProfile(_snapEnv.profile));
    }

    // Cap or Sniffer badge
    const char* capStr = (_snapMods.wifiMode == Wifi24gMode::AP_ONLY) ? "BASE" : "SNIFF";
    uint16_t capCol    = (_snapMods.wifiMode == Wifi24gMode::AP_ONLY) ? rgb565(100, 116, 139) : UiTheme::kEmerald;
    if (_snapMods.rearCap == RearCapMode::CAP_CC1101_U219) {
        capStr = "CC1101";
        capCol = (_snapMods.rearCapOnline || _snapMods.nfcOnline) ? UiTheme::kCyan : UiTheme::kDanger;
    } else if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        capStr = "SX1262";
        capCol = _snapMods.rearCapOnline ? UiTheme::kEmerald : UiTheme::kDanger;
    }
    _canvas.setTextColor(capCol);
    _canvas.setCursor(100, 3);
    _canvas.print(capStr);

    // Status slot: Target Lock / IMU Tare / SD Error / SD Active / Sonar / Auto-Squelch
    if (_snapFilt.lockedSourceUid != 0) {
        _canvas.fillRoundRect(139, 2, 26, 10, 2, UiTheme::kGold);
        _canvas.setTextColor(rgb565(10, 14, 20));
        _canvas.setCursor(141, 3);
        _canvas.print("LOCK");
    } else if (_snapEnv.imuCalibrating) {
        _canvas.fillRoundRect(139, 2, 26, 10, 2, UiTheme::kSkyBlue);
        _canvas.setTextColor(UiTheme::kTextDarkOnPill);
        _canvas.setCursor(140, 3);
        _canvas.print("TARA");
    } else if (_snapMods.sdCardError) {
        bool blinkOn = ((nowMs / 380) % 2 == 0);
        if (blinkOn) {
            _canvas.fillRoundRect(137, 2, 30, 10, 2, UiTheme::kDanger);
            _canvas.setTextColor(UiTheme::kTextDarkOnPill);
        } else {
            _canvas.setTextColor(UiTheme::kDanger);
        }
        _canvas.setCursor(140, 3);
        _canvas.print("SD!");
    } else if (_snapMods.sdCardOnline && _snapMods.sdLoggingEnabled) {
        bool justWrote = (_snapEnv.sdLastWriteMs > 0 && nowMs >= _snapEnv.sdLastWriteMs &&
                          (nowMs - _snapEnv.sdLastWriteMs < 650u));
        bool geoActive = (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214 &&
                          _snapMods.gnssEnabled && (_snapEnv.gnssFix || _snapEnv.sdGeoPoints > 0));
        if (justWrote) {
            _canvas.fillRoundRect(139, 2, 26, 10, 2, geoActive ? UiTheme::kSkyBlue : UiTheme::kEmerald);
            _canvas.setTextColor(UiTheme::kTextDarkOnPill);
            _canvas.setCursor(140, 3);
            _canvas.print(geoActive ? "GEO*" : " SD*");
        } else if (geoActive) {
            _canvas.setTextColor(UiTheme::kSkyLight);
            _canvas.setCursor(137, 3);
            _canvas.print("GEO+");
        } else {
            _canvas.setTextColor(UiTheme::kEmerald);
            _canvas.setCursor(137, 3);
            _canvas.print("SD OK");
        }
    } else if (_snapMods.audioClickEnabled) {
        _canvas.setTextColor(UiTheme::kGold);
        _canvas.setCursor(145, 3);
        _canvas.print("SND");
    } else if (_snapFilt.autoSquelch) {
        _canvas.setTextColor(UiTheme::kSkyBlue);
        _canvas.setCursor(145, 3);
        _canvas.print("ASQ");
    }

    // 3D Heading
    char hdgBuf[8];
    snprintf(hdgBuf, sizeof(hdgBuf), "%03d", static_cast<int>(_snapEnv.headingDeg));
    _canvas.setTextColor(UiTheme::kTextMuted);
    _canvas.setCursor(168, 3);
    _canvas.print(hdgBuf);
    _canvas.drawCircle(188, 4, 1, UiTheme::kTextMuted);

    // Battery (with critical red alert <= 15%)
    char batBuf[6];
    snprintf(batBuf, sizeof(batBuf), "%u%%", _snapEnv.batteryPct);
    uint16_t batTxtCol = (_snapEnv.batteryPct <= 10) ? UiTheme::kDanger : UiTheme::kTextMuted;
    _canvas.setTextColor(batTxtCol);
    _canvas.setCursor(_snapEnv.batteryPct >= 100 ? 192 : 197, 3);
    _canvas.print(batBuf);

    _canvas.drawRect(221, 3, 15, 8, rgb565(110, 124, 142));
    _canvas.fillRect(236, 5, 2, 4, rgb565(110, 124, 142));
    int fillW = (_snapEnv.batteryPct * 11) / 100;
    uint16_t batCol = (_snapEnv.batteryPct > 20) ? UiTheme::kEmerald : UiTheme::kDanger;
    if (fillW > 0) _canvas.fillRect(223, 5, fillW, 4, batCol);
}

void MinimalUI::drawTabBar() {
    _canvas.fillRect(0, 14, 240, 13, UiTheme::kBgTabBar);
    _canvas.drawFastHLine(0, 26, 240, UiTheme::kBorderTab);

    struct TabItem {
        const char* label;
        int x;
        int w;
    };
    const TabItem tabs[4] = {
        {"1:RADAR",   2,   48},
        {"2:SPETTRO", 52,  60},
        {"3:MODULI",  114, 54},
        {"4:LISTA",   170, 46}
    };

    uint16_t accent = domainColor(_snapFilt.activeDomain);
    for (int i = 0; i < 4; ++i) {
        bool active = (static_cast<int>(_page) == i);
        if (active) {
            _canvas.fillRect(tabs[i].x, 14, tabs[i].w, 12, UiTheme::kBgTabActive);
            _canvas.fillRect(tabs[i].x, 25, tabs[i].w, 2, accent);
            _canvas.setTextColor(UiTheme::kTextBright);
        } else {
            _canvas.setTextColor(UiTheme::kTextDim);
        }
        int tx = tabs[i].x + (tabs[i].w - static_cast<int>(strlen(tabs[i].label)) * 6) / 2;
        _canvas.setCursor(tx, 17);
        _canvas.print(tabs[i].label);
    }

    _canvas.fillRoundRect(219, 15, 19, 10, 2, rgb565(30, 44, 62));
    _canvas.setTextColor(UiTheme::kSkyLight);
    _canvas.setCursor(223, 16);
    _canvas.print("?H");
}

void MinimalUI::drawContextInfoStrip(const char* infoText, uint16_t accentCol) {
    _canvas.fillRoundRect(4, 109, 232, 12, 2, UiTheme::kBgStrip);
    _canvas.fillRect(4, 109, 2, 12, accentCol);
    _canvas.setTextColor(rgb565(176, 192, 212));
    _canvas.setCursor(9, 111);
    _canvas.print(infoText);
}

void MinimalUI::drawBottomHint(const char* hintText) {
    _canvas.fillRect(0, 123, 240, 12, UiTheme::kBgTopBar);
    _canvas.drawFastHLine(0, 123, 240, UiTheme::kBorderSubtle);
    _canvas.setTextColor(rgb565(130, 146, 166));
    _canvas.setCursor(4, 126);
    _canvas.print(hintText);
}

void MinimalUI::drawToastOverlay(uint32_t nowMs) {
    if (nowMs >= _toastUntilMs || _toastText[0] == '\0') return;

    int textW = static_cast<int>(strlen(_toastText)) * 6;
    int boxW  = min(232, textW + 16);
    int boxX  = (240 - boxW) / 2;
    int boxY  = 105;

    _canvas.fillRoundRect(boxX, boxY, boxW, 15, 3, UiTheme::kBgToast);
    _canvas.drawRoundRect(boxX, boxY, boxW, 15, 3, _toastColor);
    _canvas.setTextColor(rgb565(245, 248, 252));
    _canvas.setCursor(boxX + (boxW - textW) / 2, boxY + 4);
    _canvas.print(_toastText);
}

void MinimalUI::drawBlackoutSplash() {
    _canvas.fillSprite(rgb565(4, 6, 10));
    _canvas.drawRoundRect(8, 12, 224, 111, 4, UiTheme::kCyan);
    _canvas.fillRoundRect(16, 20, 208, 16, 2, rgb565(14, 24, 38));
    _canvas.setTextColor(UiTheme::kCyan);
    _canvas.setCursor(36, 24);
    _canvas.print("BLACKOUT / POCKET LOGGER");

    _canvas.setTextColor(UiTheme::kTextPrimary);
    _canvas.setCursor(18, 46);
    _canvas.print("LCD + Audio spenti | Tasti bloccati");

    _canvas.setTextColor(UiTheme::kEmerald);
    _canvas.setCursor(18, 62);
    _canvas.print("Sniffer RF, GNSS e Log SD ATTIVI");

    if (_snapMods.sdCardOnline) {
        char sdLine[36];
        snprintf(sdLine, sizeof(sdLine), "Sessione attiva: SESS_%04u", _snapEnv.sdSessionId);
        _canvas.setTextColor(UiTheme::kTextMuted);
        _canvas.setCursor(18, 78);
        _canvas.print(sdLine);
    }

    _canvas.setTextColor(UiTheme::kGold);
    _canvas.setCursor(24, 102);
    _canvas.print("Premi [K] o [G0] per risvegliare");
}

void MinimalUI::drawWaterfallMatrix(int x, int y, int rowsToDraw) {
    if (rowsToDraw <= 0) return;
    _canvas.fillRect(x, y, 224, rowsToDraw, rgb565(8, 12, 22));

    // Subtle vertical frequency graticules at quarter-band intervals
    _canvas.drawFastVLine(x + 8 * 7 - 1,  y, rowsToDraw, rgb565(13, 20, 32));
    _canvas.drawFastVLine(x + 16 * 7 - 1, y, rowsToDraw, rgb565(18, 28, 44));
    _canvas.drawFastVLine(x + 24 * 7 - 1, y, rowsToDraw, rgb565(13, 20, 32));

    int avail = min<int>(rowsToDraw, static_cast<int>(_waterfallFilled));
    for (int r = 0; r < avail; ++r) {
        int ringIdx = (static_cast<int>(_waterfallHead) - r + static_cast<int>(WATERFALL_ROWS))
                      % static_cast<int>(WATERFALL_ROWS);
        const uint8_t* slice = _waterfall[ringIdx];
        int py = y + r;
        for (int b = 0; b < 32; ++b) {
            uint8_t val = slice[b];
            if (val > 5u) {
                _canvas.drawFastHLine(x + b * 7, py, 6, UiTheme::waterfallColor(val));
            }
        }
    }
}

void MinimalUI::drawPolarLobeWidget(int cx, int cy, int radius,
                                    const SignalSource& src, uint32_t nowMs, bool showTargetDot) {
    float fovRad = 26.0f * DEG_TO_RAD;
    _canvas.drawLine(cx, cy, cx - static_cast<int>(sinf(fovRad) * radius),
                     cy - static_cast<int>(cosf(fovRad) * radius), rgb565(18, 28, 40));
    _canvas.drawLine(cx, cy, cx + static_cast<int>(sinf(fovRad) * radius),
                     cy - static_cast<int>(cosf(fovRad) * radius), rgb565(18, 28, 40));

    _canvas.drawCircle(cx, cy, radius / 3,       rgb565(20, 30, 42));
    _canvas.drawCircle(cx, cy, (radius * 2) / 3, rgb565(22, 33, 46));
    _canvas.drawCircle(cx, cy, radius,           rgb565(36, 52, 70));

    _canvas.drawFastVLine(cx, cy - radius - 2, 4, rgb565(56, 74, 96));
    _canvas.drawFastVLine(cx, cy + radius - 1, 4, rgb565(34, 48, 66));
    _canvas.drawFastHLine(cx - radius - 2, cy, 4, rgb565(34, 48, 66));
    _canvas.drawFastHLine(cx + radius - 1, cy, 4, rgb565(34, 48, 66));

    // Render 16-sector (22.5 deg) radiation lobe
    int visited = 0;
    int8_t maxSec = -127;
    for (int k = 0; k < 16; ++k) {
        if (src.sectorMask & (1u << k)) {
            ++visited;
            if (src.sectorDbm[k] > maxSec) maxSec = src.sectorDbm[k];
        }
    }
    if (visited >= 2) {
        int prevX = -1, prevY = -1, firstX = -1, firstY = -1;
        int firstK = -1, prevK = -1;
        for (int k = 0; k < 16; ++k) {
            if (!(src.sectorMask & (1u << k))) continue;
            float norm = constrain(static_cast<float>(src.sectorDbm[k] - (maxSec - 18)) / 18.0f, 0.18f, 0.94f);
            float relA = ((k * 22.5f + 11.25f) - _snapEnv.headingDeg) * DEG_TO_RAD;
            int lx = cx + static_cast<int>(roundf(sinf(relA) * norm * radius));
            int ly = cy - static_cast<int>(roundf(cosf(relA) * norm * radius));
            _canvas.drawLine(cx, cy, lx, ly, rgb565(24, 48, 68));
            if (prevX >= 0 && (k - prevK <= 2)) {
                _canvas.drawLine(prevX, prevY, lx, ly, rgb565(45, 118, 160));
            }
            if (firstX < 0) { firstX = lx; firstY = ly; firstK = k; }
            prevX = lx; prevY = ly; prevK = k;
        }
        if (visited >= 14 && firstK == 0 && prevK == 15) {
            _canvas.drawLine(prevX, prevY, firstX, firstY, rgb565(45, 118, 160));
        }
    }

    // Rotating North marker
    float northAngle = -_snapEnv.headingDeg * DEG_TO_RAD;
    int nx = cx + static_cast<int>(sinf(northAngle) * (radius + 3));
    int ny = cy - static_cast<int>(cosf(northAngle) * (radius + 3));
    _canvas.fillCircle(nx, ny, 2, UiTheme::kSkyBlue);

    // Observer center node
    _canvas.fillCircle(cx, cy, 2, rgb565(235, 242, 250));

    if (showTargetDot) {
        uint16_t col = domainColor(src.domain);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && src.uid == _snapFilt.lockedSourceUid);
        float relRad  = (src.bearingDeg - _snapEnv.headingDeg) * DEG_TO_RAD;
        float normR   = constrain(src.distanceM / _snapFilt.radarMaxRangeM, 0.10f, 0.95f);
        int tx = cx + static_cast<int>(roundf(sinf(relRad) * normR * radius));
        int ty = cy - static_cast<int>(roundf(cosf(relRad) * normR * radius));
        _canvas.drawLine(cx, cy, tx, ty, isLocked ? UiTheme::kGold : col);
        int pulse = ((nowMs / 280) % 2 == 0) ? 5 : 6;
        _canvas.drawCircle(tx, ty, pulse, isLocked ? UiTheme::kGold : col);
        _canvas.fillCircle(tx, ty, 3, UiTheme::kTextBright);
    }
}

// ============================================================================
// MAIN 4 TABS
// ============================================================================

void MinimalUI::drawSpatialPage(uint32_t nowMs) {
    constexpr int CX = 56;
    constexpr int CY = 75;
    constexpr int R  = 41;

    SignalSource dummy{};
    const SignalSource& lobeRef = (_snapCount > 0) ? _snapSources[_selectedSrcIdx] : dummy;
    drawPolarLobeWidget(CX, CY, R, lobeRef, nowMs, false);

    char cntTag[10];
    snprintf(cntTag, sizeof(cntTag), "%u sig", static_cast<unsigned>(_snapCount));
    _canvas.setTextColor(rgb565(100, 116, 139));
    _canvas.setCursor(4, 29);
    _canvas.print(cntTag);

    char rngLbl[12];
    formatDistance(_snapFilt.radarMaxRangeM, rngLbl, sizeof(rngLbl));
    _canvas.setTextColor(UiTheme::kSkyLight);
    _canvas.setCursor(4, 113);
    _canvas.print(rngLbl);

    for (size_t i = 0; i < _snapCount; ++i) {
        const SignalSource& s = _snapSources[i];
        float relRad = (s.bearingDeg - _snapEnv.headingDeg) * DEG_TO_RAD;
        float normR  = constrain(s.distanceM / _snapFilt.radarMaxRangeM, 0.08f, 0.96f);
        int sx = CX + static_cast<int>(roundf(sinf(relRad) * normR * R));
        int sy = CY - static_cast<int>(roundf(cosf(relRad) * normR * R));

        uint16_t col  = domainColor(s.domain);
        bool isSel    = (static_cast<int>(i) == _selectedSrcIdx);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && s.uid == _snapFilt.lockedSourceUid);

        if (isSel) {
            _canvas.drawLine(CX, CY, sx, sy, isLocked ? rgb565(180, 135, 28) : rgb565(52, 76, 104));
            int pulse = ((nowMs / 280) % 2 == 0) ? 5 : 6;
            _canvas.drawCircle(sx, sy, pulse, isLocked ? UiTheme::kGold : col);
            _canvas.fillCircle(sx, sy, 3, UiTheme::kTextBright);
        } else if (isLocked) {
            _canvas.drawRect(sx - 3, sy - 3, 7, 7, UiTheme::kGold);
            _canvas.fillCircle(sx, sy, 2, col);
        } else {
            _canvas.fillCircle(sx, sy, 2, col);
        }
    }

    _canvas.drawFastVLine(115, 27, 96, UiTheme::kBorderCard);

    if (_snapCount > 0) {
        const SignalSource& sel = _snapSources[_selectedSrcIdx];
        uint16_t col  = domainColor(sel.domain);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && sel.uid == _snapFilt.lockedSourceUid);

        _canvas.setTextColor(col);
        _canvas.setCursor(120, 29);
        _canvas.print(SpectrumNames::domainShort(sel.domain));

        if (isLocked) {
            _canvas.setTextColor(UiTheme::kGold);
            _canvas.setCursor(154, 29);
            _canvas.print("[L]");
        }

        char idxBuf[16];
        snprintf(idxBuf, sizeof(idxBuf), "#%d/%u", _selectedSrcIdx + 1, static_cast<unsigned>(_snapCount));
        _canvas.setTextColor(UiTheme::kTextDim);
        int idxW = static_cast<int>(strlen(idxBuf)) * 6;
        _canvas.setCursor(236 - idxW, 29);
        _canvas.print(idxBuf);

        char distBuf[12];
        formatDistance(sel.distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(rgb565(245, 248, 252));
        _canvas.setTextSize(2);
        _canvas.setCursor(120, 40);
        _canvas.print(distBuf);
        _canvas.setTextSize(1);

        char dirBuf[12];
        formatRelativeBearing(sel.bearingDeg - _snapEnv.headingDeg, dirBuf, sizeof(dirBuf));
        _canvas.setTextColor(UiTheme::kTextMuted);
        _canvas.setCursor(192, 45);
        _canvas.print(dirBuf);

        char shortLbl[19];
        strncpy(shortLbl, sel.label, 18);
        shortLbl[18] = '\0';
        _canvas.setTextColor(rgb565(220, 230, 242));
        _canvas.setCursor(120, 59);
        _canvas.print(shortLbl);

        char lineBuf[22];
        if (sel.domain == SignalDomain::ULTRAVIOLET) {
            snprintf(lineBuf, sizeof(lineBuf), "%s UVI %.1f", sel.bandText, sel.rawMetric);
        } else if (sel.domain == SignalDomain::MW_24G) {
            snprintf(lineBuf, sizeof(lineBuf), "%s %.0f%%", sel.bandText, sel.rawMetric);
        } else {
            snprintf(lineBuf, sizeof(lineBuf), "%s %.0fdBm", sel.bandText, sel.strengthDbm);
        }
        _canvas.setTextColor(rgb565(138, 154, 174));
        _canvas.setCursor(120, 70);
        _canvas.print(lineBuf);

        char lobeBuf[22];
        snprintf(lobeBuf, sizeof(lobeBuf), "Lobo %u%%  [INVIO]", sel.lobeConfidence);
        _canvas.setTextColor(UiTheme::kSkyBlue);
        _canvas.setCursor(120, 81);
        _canvas.print(lobeBuf);

        _canvas.fillRect(120, 91, 114, 3, rgb565(22, 30, 42));
        int barW = constrain(static_cast<int>((sel.strengthDbm + 100.0f) * 1.75f), 4, 114);
        _canvas.fillRect(120, 91, barW, 3, col);
    } else {
        _canvas.setTextColor(_snapMods.scanPaused ? UiTheme::kGold : rgb565(180, 194, 212));
        _canvas.setCursor(120, 35);
        _canvas.print(_snapMods.scanPaused ? "SCANSIONE PAUSA" : "SNIFFER ATTIVO");

        char sub1[22];
        snprintf(sub1, sizeof(sub1), "NF %.0f / Sq %ddB", _snapEnv.noiseFloorDbm, _snapEnv.squelchDbm);
        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(120, 49);
        _canvas.print(sub1);

        char sub2[22];
        snprintf(sub2, sizeof(sub2), "CH%u  %u pkt/s", _snapEnv.activeChannel24g, _snapEnv.wifiPktPerSec);
        _canvas.setCursor(120, 61);
        _canvas.print(sub2);

        _canvas.setTextColor(UiTheme::kSkyBlue);
        _canvas.setCursor(120, 75);
        _canvas.print("Premi H: Manuale");
    }

    // Mini 32-bin live spectrum strip (y: 97..119)
    _canvas.drawFastHLine(120, 119, 98, rgb565(28, 38, 52));
    uint16_t spCol = domainColor(_snapFilt.activeDomain);
    for (int i = 0; i < 32; ++i) {
        int h = (_snapEnv.spectrumBins[i] * 21) / 100;
        if (h > 0) {
            _canvas.fillRect(120 + i * 3, 119 - h, 2, h, spCol);
        }
    }

    drawBottomHint(";/. Sel INVIO Scheda L Lock H Manuale");
}

void MinimalUI::drawSpectrumPage(uint32_t /*nowMs*/) {
    uint16_t accent = domainColor(_snapFilt.activeDomain);
    const bool subGhzView = _snapMods.rearCapOnline &&
                            (_snapFilt.activeDomain == SignalDomain::SUB_GHZ ||
                             _snapFilt.activeDomain == SignalDomain::ALL);

    for (int i = 0; i < 32; ++i) {
        uint8_t val = _snapEnv.spectrumBins[i];
        if (val > _peakBins[i]) _peakBins[i] = val;
        else if (_peakBins[i] > 1) --_peakBins[i];
    }

    auto drawHeaderText = [&]() {
        _canvas.setTextColor(rgb565(130, 146, 166));
        _canvas.setCursor(8, 30);
        if (subGhzView) {
            char spHdr[28];
            snprintf(spHdr, sizeof(spHdr), "SubG %.2fM NF%.0f", _snapFilt.subGhzFreqMHz, _snapEnv.noiseFloorDbm);
            _canvas.print(spHdr);
            _canvas.setTextColor(_snapFilt.subGhzSweepMode ? UiTheme::kEmerald : UiTheme::kGold);
            _canvas.setCursor(192, 30);
            _canvas.print(_snapFilt.subGhzSweepMode ? "SWEEP" : "FISSO");
        } else if (_snapFilt.activeDomain == SignalDomain::ACOUSTIC) {
            char acHdr[30];
            snprintf(acHdr, sizeof(acHdr), "Audio %.1fkHz %.0fdB",
                     _snapEnv.acousticFreqHz * 0.001f, _snapEnv.acousticDb);
            _canvas.print(acHdr);
            _canvas.setTextColor(UiTheme::kRose);
            _canvas.setCursor(198, 30);
            _canvas.print("WF2D");
        } else {
            char wfHdr[28];
            snprintf(wfHdr, sizeof(wfHdr), "%s %up/s NF%.0fdB",
                     SpectrumNames::domainShort(_snapFilt.activeDomain),
                     _snapEnv.wifiPktPerSec, _snapEnv.noiseFloorDbm);
            _canvas.print(wfHdr);
            char sqHdr[10];
            snprintf(sqHdr, sizeof(sqHdr), "Sq%d", _snapEnv.squelchDbm);
            _canvas.setTextColor(UiTheme::kEmerald);
            _canvas.setCursor(198, 30);
            _canvas.print(sqHdr);
        }
    };

    // --- MODE A: EXPANDED 48-ROW 2D WATERFALL ANALYZER ('T' toggle) ---
    if (_snapFilt.waterfallExpanded) {
        _canvas.fillRoundRect(4, 28, 232, 93, 3, UiTheme::kBgCard);
        _canvas.drawRoundRect(4, 28, 232, 93, 3, UiTheme::kBorderCard);
        drawHeaderText();

        int sqAmp = constrain((static_cast<int>(_snapEnv.squelchDbm) + 104) * 100 / 64, 6, 92);
        int sqY   = 54 - (sqAmp * 15) / 100;
        for (int x = 8; x < 232; x += 6) {
            _canvas.drawFastHLine(x, sqY, 3, rgb565(58, 82, 110));
        }

        for (int i = 0; i < 32; ++i) {
            int bh = (_snapEnv.spectrumBins[i] * 15) / 100;
            int ph = (_peakBins[i] * 15) / 100;
            int bx = 8 + i * 7;
            if (bh > 0) _canvas.fillRect(bx, 54 - bh, 6, bh, accent);
            if (ph > 0) _canvas.drawFastHLine(bx, 54 - ph, 6, UiTheme::kTextPlatinum);
        }

        _canvas.drawFastHLine(6, 55, 228, rgb565(28, 42, 60));
        drawWaterfallMatrix(8, 56, 48);
        _canvas.drawFastHLine(8, 104, 224, rgb565(34, 50, 70));
        _canvas.drawFastVLine(8,   104, 3, UiTheme::kTextMuted);
        _canvas.drawFastVLine(119, 104, 3, accent);
        _canvas.drawFastVLine(231, 104, 3, UiTheme::kTextMuted);

        char leftAxis[14] = {0}, midAxis[18] = {0}, rightAxis[14] = {0};
        if (subGhzView) {
            if (_snapFilt.subGhzSweepMode) {
                snprintf(leftAxis,  sizeof(leftAxis),  "%.1fM", _snapFilt.subGhzFreqMHz - 1.6f);
                snprintf(midAxis,   sizeof(midAxis),   "%.2fMHz", _snapFilt.subGhzFreqMHz);
                snprintf(rightAxis, sizeof(rightAxis), "%.1fM", _snapFilt.subGhzFreqMHz + 1.5f);
            } else {
                snprintf(leftAxis,  sizeof(leftAxis),  "FISSO");
                snprintf(midAxis,   sizeof(midAxis),   "%.2fMHz", _snapFilt.subGhzFreqMHz);
                snprintf(rightAxis, sizeof(rightAxis), "-6.0s");
            }
        } else if (_snapFilt.activeDomain == SignalDomain::ACOUSTIC) {
            snprintf(leftAxis,  sizeof(leftAxis),  "0Hz");
            snprintf(midAxis,   sizeof(midAxis),   "10.5kHz");
            snprintf(rightAxis, sizeof(rightAxis), "21kHz");
        } else if (_snapFilt.activeDomain == SignalDomain::INFRARED) {
            snprintf(leftAxis,  sizeof(leftAxis),  "ToF");
            snprintf(midAxis,   sizeof(midAxis),   "940nm 38k");
            snprintf(rightAxis, sizeof(rightAxis), "9.5um");
        } else if (_snapFilt.activeDomain == SignalDomain::NFC_HF) {
            snprintf(leftAxis,  sizeof(leftAxis),  "HF");
            snprintf(midAxis,   sizeof(midAxis),   "13.56MHz");
            snprintf(rightAxis, sizeof(rightAxis), "-6.0s");
        } else if (_snapFilt.activeDomain == SignalDomain::GNSS_L1) {
            snprintf(leftAxis,  sizeof(leftAxis),  "L1");
            snprintf(midAxis,   sizeof(midAxis),   "1575.42M");
            snprintf(rightAxis, sizeof(rightAxis), "-6.0s");
        } else if (_snapFilt.activeDomain == SignalDomain::MW_24G) {
            snprintf(leftAxis,  sizeof(leftAxis),  "0.2m");
            snprintf(midAxis,   sizeof(midAxis),   "24.1GHz");
            snprintf(rightAxis, sizeof(rightAxis), "6.4m");
        } else if (_snapFilt.activeDomain == SignalDomain::ULTRAVIOLET) {
            snprintf(leftAxis,  sizeof(leftAxis),  "280nm");
            snprintf(midAxis,   sizeof(midAxis),   "UVA/UVB");
            snprintf(rightAxis, sizeof(rightAxis), "400nm");
        } else {
            snprintf(leftAxis, sizeof(leftAxis), "CH1");
            if (_snapFilt.wifiChannelFilter > 0) {
                snprintf(midAxis, sizeof(midAxis), "LOCK CH%u", _snapFilt.wifiChannelFilter);
            } else {
                snprintf(midAxis, sizeof(midAxis), "CH6 2437M");
            }
            snprintf(rightAxis, sizeof(rightAxis), "CH13");
        }

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(8, 109);
        _canvas.print(leftAxis);

        _canvas.setTextColor(accent);
        int mw = static_cast<int>(strlen(midAxis)) * 6;
        _canvas.setCursor(120 - mw / 2, 109);
        _canvas.print(midAxis);

        _canvas.setTextColor(UiTheme::kTextDim);
        int rw = static_cast<int>(strlen(rightAxis)) * 6;
        _canvas.setCursor(231 - rw, 109);
        _canvas.print(rightAxis);

        drawBottomHint(",/ Freq  ;/. Sq  T:Param  K:Pocket");
        return;
    }

    // --- MODE B: SPLIT SPECTRUM + 22-ROW 2D WATERFALL + PARAMETER GRID ---
    _canvas.fillRoundRect(4, 28, 232, 47, 3, UiTheme::kBgCard);
    _canvas.drawRoundRect(4, 28, 232, 47, 3, UiTheme::kBorderCard);
    drawHeaderText();

    int sqAmp = constrain((static_cast<int>(_snapEnv.squelchDbm) + 104) * 100 / 64, 6, 92);
    int sqY   = 50 - (sqAmp * 11) / 100;
    for (int x = 8; x < 232; x += 6) {
        _canvas.drawFastHLine(x, sqY, 3, rgb565(58, 82, 110));
    }

    for (int i = 0; i < 32; ++i) {
        int bh = (_snapEnv.spectrumBins[i] * 11) / 100;
        int ph = (_peakBins[i] * 11) / 100;
        int bx = 8 + i * 7;
        if (bh > 0) _canvas.fillRect(bx, 50 - bh, 6, bh, accent);
        if (ph > 0) _canvas.drawFastHLine(bx, 50 - ph, 6, UiTheme::kTextPlatinum);
    }

    _canvas.drawFastHLine(6, 51, 228, rgb565(26, 38, 54));
    drawWaterfallMatrix(8, 52, 22);

    // Middle 8 Scrollable Parameters (2 cols x 2 visible rows, y: 76..104)
    char v[8][12];
    snprintf(v[0], sizeof(v[0]), "%s", SpectrumNames::domainShort(_snapFilt.activeDomain));
    if (_snapFilt.autoSquelch) snprintf(v[1], sizeof(v[1]), "AUTO+%d", _snapFilt.squelchMarginDb);
    else                       snprintf(v[1], sizeof(v[1]), "%ddBm",   _snapFilt.rssiThresholdDbm);

    if (_snapFilt.wifiChannelFilter == 0) snprintf(v[2], sizeof(v[2]), "HOP1-13");
    else                                  snprintf(v[2], sizeof(v[2]), "LOCK %u", _snapFilt.wifiChannelFilter);

    snprintf(v[3], sizeof(v[3]), "%s", SpectrumNames::wifiMode(_snapMods.wifiMode));

    const char* pNames[] = {"315.0M", "433.9M", "868.4M", "915.0M"};
    if (_snapMods.rearCapOnline) {
        snprintf(v[4], sizeof(v[4]), "%s", pNames[static_cast<int>(_snapFilt.subGhzPreset) % 4]);
        snprintf(v[5], sizeof(v[5]), "%.2fM", _snapFilt.subGhzFreqMHz);
    } else {
        snprintf(v[4], sizeof(v[4]), "ASSENTE");
        snprintf(v[5], sizeof(v[5]), "ASSENTE");
    }
    snprintf(v[6], sizeof(v[6]), "n=%.1f", _snapFilt.pathLossExponent);
    formatDistance(_snapFilt.radarMaxRangeM, v[7], sizeof(v[7]));

    const char* labels[8] = {"BANDA", "SQUELCH", "CAN.2.4", "MODO2.4", "PRESET", "SINT.RF", "PERDITA", "PORTATA"};

    int curRow   = _bandCursor / 2;
    int startRow = (curRow <= 1) ? 0 : ((curRow == 2) ? 1 : 2);

    for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < 2; ++c) {
            int idx = (startRow + r) * 2 + c;
            int x   = 4 + c * 116;
            int y   = 76 + r * 15;
            bool sel    = (_bandCursor == idx);
            bool dimmed = ((idx == 4 || idx == 5) && !_snapMods.rearCapOnline);

            if (sel) {
                _canvas.fillRoundRect(x, y, 112, 14, 2, UiTheme::kBgTabActive);
                _canvas.drawRoundRect(x, y, 112, 14, 2, accent);
            }
            _canvas.setTextColor(UiTheme::kTextDim);
            _canvas.setCursor(x + 4, y + 3);
            _canvas.print(labels[idx]);

            uint16_t valCol = dimmed ? rgb565(75, 88, 106) : (sel ? UiTheme::kTextBright : accent);
            _canvas.setTextColor(valCol);
            _canvas.setCursor(x + 54, y + 3);
            _canvas.print(v[idx]);
        }
    }

    _canvas.drawFastVLine(236, 76, 28, UiTheme::kBorderSubtle);
    int thumbY = 76 + (startRow * 7);
    _canvas.fillRect(235, thumbY, 3, 14, UiTheme::kSkyBlue);

    // Self-Explanatory Contextual Description Strip (y: 109..120)
    char descBuf[48] = {0};
    switch (_bandCursor) {
        case 0: snprintf(descBuf, sizeof(descBuf), "Filtra dominio o TUTTE (B) | T:Zoom WF"); break;
        case 1:
            if (_snapFilt.autoSquelch) snprintf(descBuf, sizeof(descBuf), "Auto: NF(%d)+%ddB=%ddBm (INVIO=Man)",
                                                static_cast<int>(roundf(_snapEnv.noiseFloorDbm)),
                                                static_cast<int>(_snapFilt.squelchMarginDb),
                                                static_cast<int>(_snapEnv.squelchDbm));
            else                       snprintf(descBuf, sizeof(descBuf), "Manuale: taglia <%ddBm (INVIO=Auto)",
                                                static_cast<int>(_snapFilt.rssiThresholdDbm));
            break;
        case 2:
            if (_snapFilt.wifiChannelFilter == 0) snprintf(descBuf, sizeof(descBuf), "Hop rapido 65ms su canali 2.4G 1..13");
            else                                  snprintf(descBuf, sizeof(descBuf), "Blocca ascolto continuo su CH %u", _snapFilt.wifiChannelFilter);
            break;
        case 3:
            if (_snapMods.wifiMode == Wifi24gMode::HYBRID)           snprintf(descBuf, sizeof(descBuf), "Sniffer 802.11 + sweep attivo AP");
            else if (_snapMods.wifiMode == Wifi24gMode::PROMISCUOUS) snprintf(descBuf, sizeof(descBuf), "Passivo 100%%: Client, IoT, ESP-NOW");
            else                                                     snprintf(descBuf, sizeof(descBuf), "Scansione classica soli Access Point");
            break;
        case 4: snprintf(descBuf, sizeof(descBuf), "Bande ISM Sub-GHz 315/433/868/915M"); break;
        case 5: snprintf(descBuf, sizeof(descBuf), "Passo 0.25MHz (INVIO=Sweep/Fisso)"); break;
        case 6: snprintf(descBuf, sizeof(descBuf), "Attenuaz.: 2.0 Aria 2.7 Casa 3.3 Muri"); break;
        case 7: snprintf(descBuf, sizeof(descBuf), "Raggio max cerchi mappa Radar (R)"); break;
    }
    drawContextInfoStrip(descBuf, accent);
    drawBottomHint(";/. Voce ,/ Reg T:WfZoom K:Pocket");
}

void MinimalUI::drawModulesPage(uint32_t /*nowMs*/) {
    struct Row {
        const char* name;
        const char* port;
        bool        enabled;
        bool        hwOnline;
        bool        hasError;
        const char* statusText;
    };

    const char* capStatus = (_snapMods.rearCap == RearCapMode::CAP_CC1101_U219)   ? "CC1101+NFC" :
                            (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) ? "SX1262+GPS" : "NESSUNO";

    const char* wifiRight = !_snapMods.wifi24gEnabled ? "SPENTO" : SpectrumNames::wifiMode(_snapMods.wifiMode);

    const char* micRight  = !_snapMods.micOnline         ? "ASSENTE" :
                            _snapMods.audioClickEnabled  ? "USO SPK" :
                            _snapMods.acousticMicEnabled ? "ATTIVO"  : "SPENTO";

    char nfcRight[12];
    if (!_snapMods.nfcOnline)          snprintf(nfcRight, sizeof(nfcRight), "ASSENTE");
    else if (!_snapMods.nfc13mEnabled) snprintf(nfcRight, sizeof(nfcRight), "SPENTO");
    else                               snprintf(nfcRight, sizeof(nfcRight), "TARA %u", _snapMods.nfcBaselineAmp);

    char gnssRight[12];
    uint8_t sv = max(_snapEnv.gnssSats, _snapEnv.gnssInView);
    if (_snapMods.rearCap != RearCapMode::CAP_LORA1262_U214) snprintf(gnssRight, sizeof(gnssRight), "ASSENTE");
    else if (!_snapMods.gnssEnabled)                         snprintf(gnssRight, sizeof(gnssRight), "SPENTO");
    else if (_snapEnv.gnssFix)                               snprintf(gnssRight, sizeof(gnssRight), "FIX %uSV", sv);
    else if (_snapMods.gnssOnline)                           snprintf(gnssRight, sizeof(gnssRight), "%u SAT", sv);
    else                                                     snprintf(gnssRight, sizeof(gnssRight), "RICERCA");

    const char* irRight = !_snapMods.extIrRxEnabled
                              ? ((_snapMods.extTmosOnline || _snapMods.extTofOnline || _snapMods.extIrUnitOnline) ? "SPENTO" : "DISATT.")
                              : (_snapMods.extTmosOnline   ? "TMOS OK" :
                                 _snapMods.extTofOnline    ? "ToF OK"  :
                                 _snapMods.extIrUnitOnline ? "U002 OK" : "U002 RX");

    const char* uvRight = !_snapMods.extUvEnabled
                              ? (_snapMods.extUvI2cOnline ? "SPENTO" : "ASSENTE")
                              : (_snapMods.uvModel == UvSensorModel::LTR390_I2C   ? "LTR390" :
                                 _snapMods.uvModel == UvSensorModel::VEML6075_I2C ? "VEML60" : "GUVA G1");

    char sdRight[14];
    if (_snapMods.sdCardError) {
        snprintf(sdRight, sizeof(sdRight), "ERRORE SD");
    } else if (!_snapMods.sdCardOnline) {
        snprintf(sdRight, sizeof(sdRight), "ASSENTE");
    } else if (!_snapMods.sdLoggingEnabled) {
        snprintf(sdRight, sizeof(sdRight), "PAUSA SD");
    } else {
        snprintf(sdRight, sizeof(sdRight), "SD #%04u", static_cast<unsigned>(_snapEnv.sdSessionId % 10000u));
    }

    constexpr int TOTAL = static_cast<int>(ModuleId::COUNT);
    Row rows[TOTAL] = {
        {"Slot Cap EXT",   "EXT 14P",  _snapMods.rearCap != RearCapMode::NONE, _snapMods.rearCapOnline || _snapMods.nfcOnline, false, capStatus},
        {"Wi-Fi 2.4 GHz",  "Core 0",   _snapMods.wifi24gEnabled,    true,                  false, wifiRight},
        {"BLE 5.0 Async",  "NimBLE",   _snapMods.ble24gEnabled,     true,                  false, _snapMods.ble24gEnabled ? "ATTIVO" : "SPENTO"},
        {"Microfono MEMS", "ES8311",   _snapMods.acousticMicEnabled && !_snapMods.audioClickEnabled, _snapMods.micOnline, false, micRight},
        {"Bussola 3D IMU", "BMI270",   _snapMods.imuCompassEnabled, _snapMods.imuOnline,   false, !_snapMods.imuOnline ? "ASSENTE" : (_snapEnv.imuCalibrating ? "TARA..." : (_snapMods.imuCompassEnabled ? "3D OK" : "SPENTA"))},
        {"Radio Sub-GHz",  "SPI G5",   _snapMods.subGhzEnabled,     _snapMods.rearCapOnline, false, !_snapMods.rearCapOnline ? "ASSENTE" : (_snapMods.subGhzEnabled ? "ATTIVO" : "SPENTO")},
        {"NFC 13.56 MHz",  "ST25 G6",  _snapMods.nfc13mEnabled,     _snapMods.nfcOnline,   false, nfcRight},
        {"GNSS Satelliti", "UART G15", _snapMods.gnssEnabled,       _snapMods.gnssOnline,  false, gnssRight},
        {"Radar 24 GHz",   "LD2410",   _snapMods.extMw24gEnabled,   _snapMods.extMw24gOnline, false, !_snapMods.extMw24gEnabled ? (_snapMods.extMw24gOnline ? "SPENTO" : "ASSENTE") : (_snapMods.extMw24gOnline ? "ATTIVO" : "ASCOLTO")},
        {"Unit IR U002",   "G1/G2",    _snapMods.extIrRxEnabled,    _snapMods.extTmosOnline || _snapMods.extTofOnline || _snapMods.extIrUnitOnline, false, irRight},
        {"Beacon IR TX",   "RMT 38k",  _snapMods.irBeaconTxEnabled, true,                  false, _snapMods.irBeaconTxEnabled ? "38k ON" : "SPENTO"},
        {"Sensore UV",     "I2C/G1",   _snapMods.extUvEnabled,      _snapMods.extUvI2cOnline || _snapMods.extUvAnalogEnabled, false, uvRight},
        {"Audio Sonar",    "ES8311",   _snapMods.audioClickEnabled, _snapMods.audioOnline, false, _snapMods.audioClickEnabled ? "ATTIVO" : "MUTO"},
        {"Logger microSD", "SPI G12",  _snapMods.sdLoggingEnabled,  _snapMods.sdCardOnline, _snapMods.sdCardError, sdRight}
    };

    constexpr int VISIBLE = 5;
    int start = _moduleCursor - (VISIBLE / 2);
    if (start < 0) start = 0;
    if (start > TOTAL - VISIBLE) start = TOTAL - VISIBLE;

    for (int v = 0; v < VISIBLE; ++v) {
        int idx  = start + v;
        int y    = 29 + v * 15;
        bool sel = (idx == _moduleCursor);

        if (sel) {
            _canvas.fillRoundRect(4, y, 228, 14, 2, UiTheme::kBgRowSel);
            _canvas.drawRoundRect(4, y, 228, 14, 2, rows[idx].hasError ? UiTheme::kDanger : UiTheme::kCyan);
        }

        uint16_t dotCol = rows[idx].hasError
                              ? UiTheme::kDanger
                              : (!rows[idx].enabled
                                     ? (rows[idx].hwOnline ? UiTheme::kGold : rgb565(62, 74, 92))
                                     : (rows[idx].hwOnline ? UiTheme::kEmerald : UiTheme::kCyan));
        _canvas.fillCircle(10, y + 7, 2, dotCol);

        _canvas.setTextColor(sel ? UiTheme::kTextBright : UiTheme::kTextPrimary);
        _canvas.setCursor(16, y + 3);
        _canvas.print(rows[idx].name);

        _canvas.setTextColor(rgb565(96, 112, 132));
        _canvas.setCursor(110, y + 3);
        _canvas.print(rows[idx].port);

        uint16_t stCol = rows[idx].hasError
                             ? UiTheme::kDanger
                             : (rows[idx].enabled
                                    ? (rows[idx].hwOnline ? UiTheme::kEmerald : UiTheme::kCyan)
                                    : rgb565(100, 116, 139));
        if (idx == 0 && _snapMods.rearCap != RearCapMode::NONE) stCol = UiTheme::kCyan;
        _canvas.setTextColor(stCol);
        int stW = static_cast<int>(strlen(rows[idx].statusText)) * 6;
        _canvas.setCursor(228 - stW, y + 3);
        _canvas.print(rows[idx].statusText);
    }

    _canvas.drawFastVLine(236, 30, 74, UiTheme::kBorderSubtle);
    int thumbH = max(12, (74 * VISIBLE) / TOTAL);
    int thumbY = 30 + ((74 - thumbH) * start) / (TOTAL - VISIBLE);
    _canvas.fillRect(235, thumbY, 3, thumbH, UiTheme::kSkyBlue);

    // Contextual Hardware & System Diagnostics Strip
    char modInfo[56] = {0};
    switch (static_cast<ModuleId>(_moduleCursor)) {
        case ModuleId::REAR_CAP:
            snprintf(modInfo, sizeof(modInfo), "Slot 14P: U219/U214 | Heap %uKB", _snapEnv.freeHeapKb);
            break;
        case ModuleId::WIFI_2G4:
            snprintf(modInfo, sizeof(modInfo), "2.4G Coex | Heap %uK StackC0 %uB",
                     _snapEnv.freeHeapKb, _snapEnv.core0StackFreeB);
            break;
        case ModuleId::BLE_5:
            snprintf(modInfo, sizeof(modInfo), "NimBLE zero-alloc: AirTag, Beacon");
            break;
        case ModuleId::MEMS_MIC:
            snprintf(modInfo, sizeof(modInfo), "ES8311 G46: Audio/Ultrasuoni (no Spk)");
            break;
        case ModuleId::IMU_COMPASS:
            snprintf(modInfo, sizeof(modInfo), "BMI270 3D gravita (Incl.%02dd, Z=Tara)",
                     static_cast<int>(_snapEnv.tiltDeg));
            break;
        case ModuleId::SUB_GHZ:
            snprintf(modInfo, sizeof(modInfo), "SPI G5: Sweep pre-settled CC1101/SX12");
            break;
        case ModuleId::NFC_13M:
            if (_snapMods.nfcOnline) snprintf(modInfo, sizeof(modInfo), "ST25R3916: ADC=%u Tara=%u +/-%u",
                                              _snapEnv.nfcLiveAmp, _snapMods.nfcBaselineAmp, _snapMods.nfcThresholdDelta);
            else                     snprintf(modInfo, sizeof(modInfo), "ST25R3916 13.56MHz su Cap U219");
            break;
        case ModuleId::GNSS_L1:
            if (_snapEnv.gnssFix) {
                snprintf(modInfo, sizeof(modInfo), "FIX %.3f,%.3f Alt%.0fm Geo:%u",
                         _snapEnv.gnssLat, _snapEnv.gnssLon, _snapEnv.gnssAltM,
                         static_cast<unsigned>(_snapEnv.sdGeoPoints));
            } else {
                snprintf(modInfo, sizeof(modInfo), "U214 GNSS: Auto WiGLE+GeoJSON+KML");
            }
            break;
        case ModuleId::RADAR_24G:
            snprintf(modInfo, sizeof(modInfo), "HLK-LD2410 Grove G1/2 (no con U214)");
            break;
        case ModuleId::UNIT_IR_U002:
            snprintf(modInfo, sizeof(modInfo), "Unit IR U002: G1 RX 38k NEC/SIRC/RC5");
            break;
        case ModuleId::IR_BEACON_TX:
            snprintf(modInfo, sizeof(modInfo), "RMT HW 38kHz 940nm su G44 + U002 G2");
            break;
        case ModuleId::UV_SENSOR:
            snprintf(modInfo, sizeof(modInfo), "Ex_I2C/In_I2C 0x53, 0x10 o GUVA G1");
            break;
        case ModuleId::AUDIO_SONAR:
            snprintf(modInfo, sizeof(modInfo), "Sonar + conferme ES8311 (sosp. Mic)");
            break;
        case ModuleId::SD_LOGGER:
            if (_snapMods.sdCardError) {
                snprintf(modInfo, sizeof(modInfo), "SD rimossa/piena! Reinserisci o premi A");
            } else if (_snapMods.sdCardOnline && _snapEnv.sdGeoPoints > 0) {
                snprintf(modInfo, sizeof(modInfo), "SESS_%04u: %lu rec, %u Geo/WiGLE/KML",
                         static_cast<unsigned>(_snapEnv.sdSessionId % 10000u),
                         static_cast<unsigned long>(_snapEnv.sdLoggedRows),
                         static_cast<unsigned>(_snapEnv.sdGeoPoints));
            } else if (_snapMods.sdCardOnline) {
                snprintf(modInfo, sizeof(modInfo), "SESS_%04u: %lu rec, %u sorg. (D=Salva)",
                         static_cast<unsigned>(_snapEnv.sdSessionId % 10000u),
                         static_cast<unsigned long>(_snapEnv.sdLoggedRows),
                         static_cast<unsigned>(_snapEnv.sdUniqueSources));
            } else {
                snprintf(modInfo, sizeof(modInfo), "FAT32 SPI G12: auto-retry 30s (D=Dump)");
            }
            break;
        default: break;
    }
    drawContextInfoStrip(modInfo, _snapMods.sdCardError && _moduleCursor == 13 ? UiTheme::kDanger : UiTheme::kCyan);
    drawBottomHint(";/. Voce INVIO Attiva K Pocket H Man");
}

void MinimalUI::drawSourcesPage(uint32_t /*nowMs*/) {
    if (_snapCount == 0) {
        _canvas.setTextColor(UiTheme::kTextMuted);
        _canvas.setCursor(42, 58);
        _canvas.print("Nessuna sorgente sopra Sq");
        _canvas.setTextColor(rgb565(96, 112, 132));
        _canvas.setCursor(32, 74);
        _canvas.print("Premi B (Banda) o Q (Squelch)");
        drawBottomHint("B Banda  Q Squelch  W WiFi  H Manuale");
        return;
    }

    constexpr int VISIBLE = 6;
    int start = _selectedSrcIdx - (VISIBLE / 2);
    if (start < 0) start = 0;
    if (start > static_cast<int>(_snapCount) - VISIBLE) start = static_cast<int>(_snapCount) - VISIBLE;
    if (start < 0) start = 0;

    for (int v = 0; v < VISIBLE && (start + v) < static_cast<int>(_snapCount); ++v) {
        int idx = start + v;
        const SignalSource& s = _snapSources[idx];
        int y = 29 + v * 15;
        bool sel      = (idx == _selectedSrcIdx);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && s.uid == _snapFilt.lockedSourceUid);
        uint16_t col  = domainColor(s.domain);

        if (sel) {
            _canvas.fillRoundRect(4, y, 228, 14, 2, UiTheme::kBgRowSel);
            _canvas.drawRoundRect(4, y, 228, 14, 2, isLocked ? UiTheme::kGold : col);
        }

        if (isLocked) {
            _canvas.fillRect(8, y + 4, 5, 5, UiTheme::kGold);
        } else {
            _canvas.fillCircle(10, y + 7, 2, col);
        }

        char lbl[14];
        strncpy(lbl, s.label, 13);
        lbl[13] = '\0';
        _canvas.setTextColor(isLocked ? rgb565(253, 224, 71) : (sel ? UiTheme::kTextBright : rgb565(206, 216, 228)));
        _canvas.setCursor(16, y + 3);
        _canvas.print(lbl);

        char bnd[10];
        strncpy(bnd, s.bandText, 9);
        bnd[9] = '\0';
        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(98, y + 3);
        _canvas.print(bnd);

        char dbBuf[8];
        snprintf(dbBuf, sizeof(dbBuf), "%.0fdB", s.strengthDbm);
        _canvas.setTextColor(UiTheme::kTextMuted);
        _canvas.setCursor(156, y + 3);
        _canvas.print(dbBuf);

        char distBuf[10];
        formatDistance(s.distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(col);
        int dw = static_cast<int>(strlen(distBuf)) * 6;
        _canvas.setCursor(228 - dw, y + 3);
        _canvas.print(distBuf);
    }

    if (_snapCount > VISIBLE) {
        _canvas.drawFastVLine(236, 30, 88, UiTheme::kBorderSubtle);
        int thumbH = max(14, static_cast<int>((88 * VISIBLE) / _snapCount));
        int thumbY = 30 + static_cast<int>(((88 - thumbH) * start) / (_snapCount - VISIBLE));
        _canvas.fillRect(235, thumbY, 3, thumbH, UiTheme::kSkyBlue);
    }

    char listHint[42];
    const char* srt = (_snapFilt.sortMode == SourceSortMode::STRENGTH_DBM) ? "dBm" :
                      (_snapFilt.sortMode == SourceSortMode::RECENT)       ? "Rec" : "Dist";
    snprintf(listHint, sizeof(listHint), ";/. Sel INVIO Scheda O:%s L Lock", srt);
    drawBottomHint(listHint);
}

// ============================================================================
// DEDICATED FULL-SCREEN SOURCE INSPECTOR ('SOURCE_DETAIL', 3 SUB-PAGES)
// ============================================================================

void MinimalUI::drawSourceDetailPage(uint32_t nowMs) {
    if (_snapCount == 0) {
        _detailOpen = false;
        drawSpatialPage(nowMs);
        return;
    }

    const SignalSource& sel = _snapSources[_selectedSrcIdx];
    uint16_t col  = domainColor(sel.domain);
    bool isLocked = (_snapFilt.lockedSourceUid != 0 && sel.uid == _snapFilt.lockedSourceUid);

    // Sub-Page Selector Header (y: 14..26)
    _canvas.fillRect(0, 14, 240, 13, UiTheme::kBgTabBar);
    _canvas.drawFastHLine(0, 26, 240, rgb565(32, 46, 64));

    const char* subTabs[3] = {"1:IDENTITA", "2:POTENZA", "3:SPAZIO"};
    const int   subX[3]    = {2, 68, 130};
    const int   subW[3]    = {64, 60, 54};

    for (int i = 0; i < 3; ++i) {
        bool act = (_detailTab == static_cast<uint8_t>(i));
        if (act) {
            _canvas.fillRect(subX[i], 14, subW[i], 12, rgb565(22, 34, 50));
            _canvas.fillRect(subX[i], 25, subW[i], 2, col);
            _canvas.setTextColor(UiTheme::kTextBright);
        } else {
            _canvas.setTextColor(rgb565(108, 124, 144));
        }
        int tx = subX[i] + (subW[i] - static_cast<int>(strlen(subTabs[i])) * 6) / 2;
        _canvas.setCursor(tx, 17);
        _canvas.print(subTabs[i]);
    }

    char idxBadge[24];
    snprintf(idxBadge, sizeof(idxBadge), "#%d/%u", _selectedSrcIdx + 1, static_cast<unsigned>(_snapCount));
    _canvas.setTextColor(UiTheme::kTextMuted);
    int ibW = static_cast<int>(strlen(idxBadge)) * 6;
    _canvas.setCursor(236 - ibW, 17);
    _canvas.print(idxBadge);

    // --- SUB-PAGE 0: [1:IDENTITA & RF] ---
    if (_detailTab == 0) {
        _canvas.fillCircle(9, 34, 3, col);
        _canvas.setTextColor(UiTheme::kTextBright);
        _canvas.setCursor(16, 30);
        _canvas.print(sel.label);

        uint32_t ageMs = (nowMs >= sel.lastSeenMs) ? (nowMs - sel.lastSeenMs) : 0;
        if (ageMs < 1500u) {
            _canvas.fillRoundRect(204, 29, 32, 10, 2, rgb565(20, 83, 45));
            _canvas.setTextColor(rgb565(74, 222, 128));
            _canvas.setCursor(208, 30);
            _canvas.print("LIVE");
        } else {
            char ageBuf[12];
            snprintf(ageBuf, sizeof(ageBuf), "%.1fs", ageMs * 0.001f);
            _canvas.setTextColor(UiTheme::kGold);
            int aw = static_cast<int>(strlen(ageBuf)) * 6;
            _canvas.setCursor(236 - aw, 30);
            _canvas.print(ageBuf);
        }

        _canvas.drawFastHLine(4, 41, 232, UiTheme::kBorderSubtle);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(6, 45);
        _canvas.print("ID/MAC:");
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(54, 45);
        _canvas.print(sel.addressOrUid[0] ? sel.addressOrUid : "--");

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(6, 57);
        _canvas.print("Protoc:");
        char domProto[28];
        snprintf(domProto, sizeof(domProto), "%s / %s",
                 SpectrumNames::domainShort(sel.domain), sel.protoText[0] ? sel.protoText : "Standard");
        _canvas.setTextColor(col);
        _canvas.setCursor(54, 57);
        _canvas.print(domProto);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(6, 69);
        _canvas.print("Banda:");
        char freqFull[30];
        if (sel.isOpticalNm) {
            snprintf(freqFull, sizeof(freqFull), "%s (%.0f nm)", sel.bandText, sel.freqOrWave);
        } else if (sel.domain == SignalDomain::ACOUSTIC) {
            snprintf(freqFull, sizeof(freqFull), "%.0f Hz (%s)", sel.freqOrWave, sel.bandText);
        } else {
            snprintf(freqFull, sizeof(freqFull), "%s (%.2f MHz)", sel.bandText, sel.freqOrWave);
        }
        _canvas.setTextColor(rgb565(220, 230, 242));
        _canvas.setCursor(54, 69);
        _canvas.print(freqFull);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(6, 81);
        _canvas.print("Pacch.:");
        char pktBuf[14];
        snprintf(pktBuf, sizeof(pktBuf), "%lu", static_cast<unsigned long>(sel.packetCount));
        _canvas.setTextColor(rgb565(220, 230, 242));
        _canvas.setCursor(54, 81);
        _canvas.print(pktBuf);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(124, 81);
        _canvas.print("Flusso:");
        char rateBuf[14];
        formatByteRate(sel.byteRatePerSec, rateBuf, sizeof(rateBuf));
        _canvas.setTextColor(UiTheme::kCyan);
        _canvas.setCursor(170, 81);
        _canvas.print(rateBuf);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(6, 93);
        _canvas.print("Vista:");
        char durBuf[14];
        uint32_t trackedMs = (nowMs >= sel.firstSeenMs) ? (nowMs - sel.firstSeenMs) : 0;
        formatDuration(trackedMs, durBuf, sizeof(durBuf));
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(54, 93);
        _canvas.print(durBuf);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(124, 93);
        _canvas.print("Dist.:");
        char dBuf[12];
        formatDistance(sel.distanceM, dBuf, sizeof(dBuf));
        _canvas.setTextColor(col);
        _canvas.setCursor(170, 93);
        _canvas.print(dBuf);

        drawContextInfoStrip(
            isLocked ? "HOMING ATTIVO [L]  |  D: Salva su SD" : "L: Homing/Sonar  |  D: Salva su SD",
            isLocked ? UiTheme::kGold : col);
    }
    // --- SUB-PAGE 1: [2:POTENZA & TREND SPARKLINE] ---
    else if (_detailTab == 1) {
        char curBig[10];
        snprintf(curBig, sizeof(curBig), "%.0fdB", sel.strengthDbm);
        _canvas.setTextColor(UiTheme::kTextBright);
        _canvas.setTextSize(2);
        _canvas.setCursor(6, 31);
        _canvas.print(curBig);
        _canvas.setTextSize(1);

        char mmBuf[26];
        snprintf(mmBuf, sizeof(mmBuf), "Max:%.0f  Min:%.0fdBm", sel.peakDbm, sel.minDbm);
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(88, 30);
        _canvas.print(mmBuf);

        int snrDb = static_cast<int>(roundf(sel.strengthDbm - _snapEnv.noiseFloorDbm));
        char snrBuf[26];
        snprintf(snrBuf, sizeof(snrBuf), "SNR:%+ddB  Sq:%ddB", snrDb, _snapEnv.squelchDbm);
        _canvas.setTextColor(col);
        _canvas.setCursor(88, 41);
        _canvas.print(snrBuf);

        _canvas.fillRoundRect(4, 52, 232, 68, 3, UiTheme::kBgCard);
        _canvas.drawRoundRect(4, 52, 232, 68, 3, rgb565(26, 38, 54));

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(8, 55);
        _canvas.print("Trend 24 camp.");

        const char* trendTxt = "STABILE";
        uint16_t    trendCol = UiTheme::kTextMuted;
        if (sel.historyCount >= 4) {
            int half = sel.historyCount / 2;
            int sumOld = 0, sumNew = 0;
            for (int i = 0; i < half; ++i) sumOld += sel.rssiHistory[i];
            for (int i = sel.historyCount - half; i < sel.historyCount; ++i) sumNew += sel.rssiHistory[i];
            float diffAvg = static_cast<float>(sumNew - sumOld) / static_cast<float>(half);
            if (diffAvg >= 2.2f) {
                trendTxt = "AVVICIN.+";
                trendCol = UiTheme::kEmerald;
            } else if (diffAvg <= -2.2f) {
                trendTxt = "ALLONT.-";
                trendCol = UiTheme::kGold;
            }
        }
        _canvas.setTextColor(trendCol);
        int tw = static_cast<int>(strlen(trendTxt)) * 6;
        _canvas.setCursor(232 - tw, 55);
        _canvas.print(trendTxt);

        int sqH = constrain((static_cast<int>(_snapEnv.squelchDbm) + 105) * 50 / 80, 4, 48);
        int sqY = 117 - sqH;
        for (int x = 10; x < 228; x += 6) {
            _canvas.drawFastHLine(x, sqY, 3, rgb565(52, 74, 100));
        }

        int offsetSlots = static_cast<int>(SignalSource::HISTORY_LEN) - static_cast<int>(sel.historyCount);
        for (uint8_t i = 0; i < sel.historyCount; ++i) {
            int slot = offsetSlots + i;
            int8_t db = sel.rssiHistory[i];
            int bh = constrain((static_cast<int>(db) + 105) * 50 / 80, 3, 50);
            int bx = 12 + slot * 9;
            bool isRecent = (i + 3 >= sel.historyCount);
            uint16_t barCol = isRecent ? col : rgb565(34, 82, 112);
            _canvas.fillRect(bx, 117 - bh, 6, bh, barCol);
            _canvas.drawFastHLine(bx, 117 - bh, 6, rgb565(235, 242, 250));
        }
    }
    // --- SUB-PAGE 2: [3:SPAZIO & LOBO 16 SETTORI] ---
    else {
        drawPolarLobeWidget(54, 74, 41, sel, nowMs, true);
        _canvas.drawFastVLine(109, 28, 93, UiTheme::kBorderSubtle);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(114, 29);
        _canvas.print("Distanza");

        if (isLocked) {
            _canvas.fillRoundRect(180, 28, 54, 11, 2, UiTheme::kGold);
            _canvas.setTextColor(rgb565(10, 14, 20));
            _canvas.setCursor(184, 29);
            _canvas.print("LOCK ON");
        } else {
            _canvas.drawRoundRect(180, 28, 54, 11, 2, rgb565(64, 82, 106));
            _canvas.setTextColor(UiTheme::kTextMuted);
            _canvas.setCursor(186, 29);
            _canvas.print("L:Lock");
        }

        char distBuf[12];
        formatDistance(sel.distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(UiTheme::kTextBright);
        _canvas.setTextSize(2);
        _canvas.setCursor(114, 41);
        _canvas.print(distBuf);
        _canvas.setTextSize(1);

        char dirBuf[12];
        formatRelativeBearing(sel.bearingDeg - _snapEnv.headingDeg, dirBuf, sizeof(dirBuf));
        _canvas.setTextColor(col);
        _canvas.setCursor(186, 46);
        _canvas.print(dirBuf);

        char azBuf[22];
        snprintf(azBuf, sizeof(azBuf), "Azimut:  %03d deg", static_cast<int>(roundf(sel.bearingDeg)) % 360);
        _canvas.setTextColor(UiTheme::kTextPrimary);
        _canvas.setCursor(114, 61);
        _canvas.print(azBuf);

        char hdgBuf[22];
        snprintf(hdgBuf, sizeof(hdgBuf), "Buss:%03dd Inc:%02dd",
                 static_cast<int>(_snapEnv.headingDeg), static_cast<int>(_snapEnv.tiltDeg));
        _canvas.setTextColor(rgb565(138, 154, 174));
        _canvas.setCursor(114, 73);
        _canvas.print(hdgBuf);

        int visited = 0;
        for (int k = 0; k < 16; ++k) {
            if (sel.sectorMask & (1u << k)) ++visited;
        }
        char lobBuf[22];
        snprintf(lobBuf, sizeof(lobBuf), "Lobo:%u%% (%d/16)", sel.lobeConfidence, visited);
        _canvas.setTextColor(UiTheme::kSkyBlue);
        _canvas.setCursor(114, 85);
        _canvas.print(lobBuf);

        _canvas.fillRect(114, 97, 120, 4, rgb565(22, 30, 42));
        int lw = (static_cast<int>(sel.lobeConfidence) * 120) / 100;
        _canvas.fillRect(114, 97, lw, 4, isLocked ? UiTheme::kGold : col);

        _canvas.setTextColor(UiTheme::kTextDim);
        _canvas.setCursor(114, 108);
        _canvas.print(visited < 6 ? "Ruota 360d x lobo" : "Lobo direz. pronto");
    }

    drawBottomHint(", / Pag  ;/. Sorg  L Lock  ESC Chiudi");
}

// ============================================================================
// 5-CHAPTER INTERACTIVE OPERATIONAL MANUAL ('H' / '?')
// ============================================================================

void MinimalUI::drawHelpOverlay() {
    _canvas.fillSprite(UiTheme::kBgHelp);

    _canvas.fillRect(0, 0, 240, 14, rgb565(12, 20, 32));
    _canvas.setTextColor(UiTheme::kCyan);
    _canvas.setCursor(5, 3);
    _canvas.print("MANUALE");

    _canvas.setTextColor(UiTheme::kTextPlatinum);
    _canvas.setCursor(56, 3);
    _canvas.print(ManualContent::kManualChapters[_helpChapter].fullTitle);

    _canvas.fillRoundRect(190, 2, 46, 10, 2, rgb565(28, 42, 60));
    _canvas.setTextColor(UiTheme::kSkyLight);
    _canvas.setCursor(194, 3);
    _canvas.print("H Esci");

    // 5-Chapter Tab Bar (y: 14..26)
    _canvas.fillRect(0, 14, 240, 13, rgb565(14, 22, 34));
    _canvas.drawFastHLine(0, 26, 240, UiTheme::kBorderSplash);

    const int cx[5] = {2, 50, 96, 142, 188};
    const int cw[5] = {46, 44, 44, 44, 46};
    for (int c = 0; c < 5; ++c) {
        bool act = (_helpChapter == static_cast<uint8_t>(c));
        if (act) {
            _canvas.fillRect(cx[c], 14, cw[c], 12, rgb565(24, 38, 56));
            _canvas.fillRect(cx[c], 25, cw[c], 2, UiTheme::kCyan);
            _canvas.setTextColor(UiTheme::kTextBright);
        } else {
            _canvas.setTextColor(rgb565(108, 124, 144));
        }
        int tx = cx[c] + (cw[c] - static_cast<int>(strlen(ManualContent::kManualChapters[c].tabTitle)) * 6) / 2;
        _canvas.setCursor(tx, 17);
        _canvas.print(ManualContent::kManualChapters[c].tabTitle);
    }

    // Chapter Content Rows (7 visible rows, y: 29..119)
    const auto& chap = ManualContent::kManualChapters[_helpChapter];
    constexpr int VISIBLE = 7;
    int maxScroll = max(0, chap.count - VISIBLE);
    int start     = constrain(_helpScroll, 0, maxScroll);

    auto toneCol = [](uint8_t t) -> uint16_t {
        switch (t) {
            case 0: return UiTheme::kCyan;
            case 1: return UiTheme::kEmerald;
            case 2: return UiTheme::kGold;
            case 3: return UiTheme::kViolet;
            case 4: return UiTheme::kMint;
            case 5: return UiTheme::kRose;
            default: return UiTheme::kSkyLight;
        }
    };

    for (int v = 0; v < VISIBLE && (start + v) < chap.count; ++v) {
        const auto& row = chap.rows[start + v];
        int y = 29 + v * 13;

        if (row.tone == 6) {
            _canvas.fillRect(4, y, 228, 11, rgb565(16, 26, 40));
            _canvas.setTextColor(UiTheme::kSkyLight);
            _canvas.setCursor(7, y + 2);
            _canvas.print(row.tag);
            _canvas.setTextColor(rgb565(165, 182, 204));
            _canvas.setCursor(74, y + 2);
            _canvas.print(row.text);
        } else {
            uint16_t tc = toneCol(row.tone);
            _canvas.fillRoundRect(4, y, 66, 11, 2, rgb565(16, 25, 38));
            _canvas.drawRoundRect(4, y, 66, 11, 2, tc);
            _canvas.setTextColor(tc);
            int kw = static_cast<int>(strlen(row.tag)) * 6;
            _canvas.setCursor(4 + max(2, (66 - kw) / 2), y + 2);
            _canvas.print(row.tag);

            _canvas.setTextColor(rgb565(220, 230, 242));
            _canvas.setCursor(74, y + 2);
            _canvas.print(row.text);
        }
    }

    _canvas.drawFastVLine(236, 29, 90, UiTheme::kBorderSubtle);
    int thumbH = max(14, (90 * VISIBLE) / max(chap.count, VISIBLE));
    int thumbY = (maxScroll > 0) ? (29 + ((90 - thumbH) * start) / maxScroll) : 29;
    _canvas.fillRect(235, thumbY, 3, thumbH, UiTheme::kCyan);

    drawBottomHint(", / Capitolo  ;/. Scorri  H Chiudi");
    _canvas.pushSprite(0, 0);
}

void MinimalUI::render(uint32_t nowMs) {
    refreshSnapshot();
    updateWaterfallHistory(nowMs);

    if (_sensors.consumeCriticalBatteryAlert()) {
        showToast("BATTERIA <=8%: Backup SD!", UiTheme::kDanger, 2600);
    }

    bool imuOk = false;
    if (_sensors.consumeImuCalibResult(imuOk)) {
        if (imuOk) {
            showToast("Taratura IMU 3D completata", UiTheme::kEmerald, 1450);
        } else {
            showToast("Movimento: tieni fermo e premi Z", UiTheme::kGold, 1800);
        }
    }

    bool dumpOk = false, geoExp = false;
    uint16_t sessId = 0, uniqCnt = 0;
    if (_sensors.consumeSdDumpResult(dumpOk, sessId, uniqCnt, geoExp)) {
        if (dumpOk) {
            char msg[34];
            if (geoExp) {
                snprintf(msg, sizeof(msg), "SD #%04u + WiGLE/Geo/KML!",
                         static_cast<unsigned>(sessId % 10000u));
            } else {
                snprintf(msg, sizeof(msg), "Salvato SD #%04u (%u sorg.)",
                         static_cast<unsigned>(sessId % 10000u), static_cast<unsigned>(uniqCnt));
            }
            showToast(msg, UiTheme::kEmerald, 1750);
        } else {
            showToast("Errore o microSD assente/piena", UiTheme::kDanger, 1850);
        }
    }

    // Blackout / Pocket Logger ('K'): show brief confirmation card, then put ST7789V2 + G38 into sleep
    if (_snapMods.blackoutMode) {
        if (_displaySleeping) {
            return; // Zero SPI display traffic while in pocket
        }
        if (nowMs < _blackoutSplashUntilMs) {
            drawBlackoutSplash();
            _canvas.pushSprite(0, 0);
        } else {
            M5Cardputer.Display.sleep();
            _displaySleeping = true;
        }
        return;
    }

    if (_helpOpen) {
        drawHelpOverlay();
        return;
    }

    _canvas.fillSprite(UiTheme::kBgCanvas);
    drawTopBar(nowMs);

    if (_detailOpen) {
        drawSourceDetailPage(nowMs);
    } else {
        drawTabBar();
        switch (_page) {
            case UIPage::SPATIAL_RADAR: drawSpatialPage(nowMs);  break;
            case UIPage::SPECTRUM_BAND: drawSpectrumPage(nowMs); break;
            case UIPage::MODULE_MATRIX: drawModulesPage(nowMs);  break;
            case UIPage::SOURCE_LIST:   drawSourcesPage(nowMs);  break;
        }
    }

    drawToastOverlay(nowMs);
    _canvas.pushSprite(0, 0);
}
