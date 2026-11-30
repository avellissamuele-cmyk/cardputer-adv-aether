#include "MinimalUI.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return M5Cardputer.Display.color565(r, g, b);
}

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

MinimalUI::MinimalUI(SensorManager& sensors)
    : _sensors(sensors), _canvas(&M5Cardputer.Display) {}

void MinimalUI::begin() {
    M5Cardputer.Display.setRotation(1); // 240 x 135 landscape
    M5Cardputer.Display.setBrightness(195);
    _canvas.setColorDepth(16);
    _canvas.createSprite(240, 135);
    _canvas.setTextWrap(false);
    refreshSnapshot();
    syncKeyboardBaseline();
}

void MinimalUI::refreshSnapshot() {
    _sensors.getUiSnapshot(_snapMods, _snapFilt, _snapEnv, _snapSources, _snapCount);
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
        case SignalDomain::SUB_GHZ:     return rgb(56, 189, 248);  // Cyan (Sub-GHz RF)
        case SignalDomain::NFC_HF:      return rgb(45, 212, 191);  // Mint (13.56MHz NFC)
        case SignalDomain::GNSS_L1:     return rgb(96, 165, 250);  // Sky Blue (GNSS L1)
        case SignalDomain::MW_2G4:      return rgb(52, 211, 153);  // Emerald (2.4GHz MW)
        case SignalDomain::MW_24G:      return rgb(163, 230, 53);  // Chartreuse (24GHz Radar)
        case SignalDomain::INFRARED:    return rgb(251, 146, 60);  // Warm Amber (IR)
        case SignalDomain::ULTRAVIOLET: return rgb(192, 132, 252); // Electric Violet (UV)
        case SignalDomain::ACOUSTIC:    return rgb(244, 114, 182); // Rose Coral (Audio/Ultrasonic)
        default:                        return rgb(226, 232, 240); // Neutral Platinum (TUTTE)
    }
}

const char* MinimalUI::domainShortName(SignalDomain d) const {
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

const char* MinimalUI::envProfileName(EnvironmentProfile p) const {
    switch (p) {
        case EnvironmentProfile::QUIET_CHAMBER: return "QUIETO";
        case EnvironmentProfile::INDOOR_HOME:   return "INTERNO";
        case EnvironmentProfile::DENSE_OFFICE:  return "DENSO";
        case EnvironmentProfile::INDUSTRIAL_RF: return "ALTA-RF";
        case EnvironmentProfile::OUTDOOR_SOLAR: return "ESTERNO";
        default:                                return "ATTIVO";
    }
}

const char* MinimalUI::wifiModeName(Wifi24gMode mode) const {
    switch (mode) {
        case Wifi24gMode::HYBRID:      return "SNIFF+AP";
        case Wifi24gMode::PROMISCUOUS: return "SNIFFER";
        case Wifi24gMode::AP_ONLY:     return "SOLO AP";
        default:                       return "SNIFF+AP";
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

void MinimalUI::showBootSummary(uint32_t durationMs) {
    uint32_t startMs = millis();

    while (millis() - startMs < durationMs) {
        uint32_t now = millis();
        _sensors.lockInI2C();
        M5Cardputer.update();
        _sensors.unlockInI2C();
        _sensors.updateCore1(now);
        refreshSnapshot();

        if (M5Cardputer.Keyboard.isPressed() > 0 || M5Cardputer.BtnA.wasPressed()) {
            const auto& st = M5Cardputer.Keyboard.keysState();
            for (char c : st.word) {
                if (c == 'h' || c == 'H' || c == '?') _helpOpen = true;
            }
            break;
        }

        _canvas.fillSprite(rgb(8, 10, 15));

        // Header
        _canvas.fillRect(0, 0, 240, 16, rgb(12, 18, 28));
        _canvas.drawFastHLine(0, 16, 240, rgb(36, 52, 74));
        _canvas.setTextColor(rgb(56, 189, 248));
        _canvas.setCursor(6, 4);
        _canvas.print("AETHER // ADV v2.1");
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(132, 4);
        _canvas.print("AUTO-POST C0+C1");

        // Row 1: 2.4 GHz Promiscuous + NimBLE
        _canvas.fillCircle(9, 26, 2, rgb(52, 211, 153));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 22);
        _canvas.print("2.4G RF:");
        _canvas.setTextColor(rgb(52, 211, 153));
        _canvas.setCursor(78, 22);
        _canvas.print("Sniffer 802.11 + NimBLE");

        // Row 2: 3D IMU + MEMS Mic
        _canvas.fillCircle(9, 39, 2, _snapMods.imuOnline ? rgb(52, 211, 153) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 35);
        _canvas.print("Sensori:");
        _canvas.setTextColor(rgb(52, 211, 153));
        _canvas.setCursor(78, 35);
        if (_snapMods.imuOnline && _snapMods.micOnline) {
            _canvas.print("IMU 3D Bias + Mic MEMS");
        } else if (_snapMods.imuOnline) {
            _canvas.print("BMI270 3D Calibrato");
        } else {
            _canvas.print("Codec ES8311 Attivo");
        }

        // Row 3: Rear Cap EXT 14P
        bool hasCap = (_snapMods.rearCap != RearCapMode::NONE) &&
                      (_snapMods.rearCapOnline || _snapMods.nfcOnline || _snapMods.gnssOnline);
        _canvas.fillCircle(9, 52, 2, hasCap ? rgb(56, 189, 248) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 48);
        _canvas.print("Slot EXT:");
        _canvas.setTextColor(hasCap ? rgb(56, 189, 248) : rgb(130, 144, 164));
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

        // Row 4: External Grove / I2C Sensors
        bool hasExt = _snapMods.extMw24gOnline || _snapMods.extIrUnitOnline ||
                      _snapMods.extTmosOnline  || _snapMods.extTofOnline    || _snapMods.extUvI2cOnline;
        _canvas.fillCircle(9, 65, 2, hasExt ? rgb(251, 191, 36) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 61);
        _canvas.print("Esterni:");
        char extBuf[28] = {0};
        if (!hasExt) {
            snprintf(extBuf, sizeof(extBuf), "Nessun modulo Grove");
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
            if (_snapMods.extIrUnitOnline) appendTag("IR");
            if (_snapMods.extUvI2cOnline)  appendTag(_snapMods.uvModel == UvSensorModel::LTR390_I2C ? "LTR390" : "VEML");
        }
        _canvas.setTextColor(hasExt ? rgb(251, 191, 36) : rgb(130, 144, 164));
        _canvas.setCursor(78, 61);
        _canvas.print(extBuf);

        // Row 5: Scannable source pills
        _canvas.drawFastHLine(6, 75, 228, rgb(24, 34, 48));
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(6, 81);
        _canvas.print("Attive:");

        int px = 52;
        for (uint8_t d = 1; d < static_cast<uint8_t>(SignalDomain::COUNT); ++d) {
            SignalDomain dom = static_cast<SignalDomain>(d);
            if (!_sensors.isDomainScannable(dom)) continue;
            const char* nm = domainShortName(dom);
            int w = static_cast<int>(strlen(nm)) * 6 + 6;
            if (px + w > 236) break;
            _canvas.fillRoundRect(px, 79, w, 11, 2, domainColor(dom));
            _canvas.setTextColor(rgb(8, 10, 15));
            _canvas.setCursor(px + 3, 81);
            _canvas.print(nm);
            px += w + 3;
        }

        // Progress bar & footer
        uint32_t elapsed = millis() - startMs;
        int progW = constrain(static_cast<int>((elapsed * 228) / durationMs), 8, 228);
        _canvas.fillRect(6, 106, 228, 3, rgb(20, 28, 40));
        _canvas.fillRect(6, 106, progW, 3, rgb(56, 189, 248));

        _canvas.fillRect(0, 122, 240, 13, rgb(10, 14, 20));
        _canvas.setTextColor(rgb(120, 136, 156));
        _canvas.setCursor(6, 125);
        _canvas.print("TAB: Schede   H: Guida Comandi");

        _canvas.pushSprite(0, 0);
        delay(18);
    }

    syncKeyboardBaseline();
}

void MinimalUI::handleModuleToggle(int idx) {
    refreshSnapshot();
    switch (idx) {
        case 0: {
            uint8_t next = (static_cast<uint8_t>(_snapMods.rearCap) + 1) % 3;
            _sensors.toggleModuleById(0);
            const char* cMsg = (next == 1) ? "Cap: CC1101 + NFC" :
                               (next == 2) ? "Cap: SX1262 + GNSS" : "Cap: Disattivato";
            showToast(cMsg, rgb(56, 189, 248));
            break;
        }
        case 1:
            _sensors.toggleModuleById(1);
            showToast(!_snapMods.wifi24gEnabled ? "Wi-Fi 2.4G: ATTIVO" : "Wi-Fi 2.4G: SPENTO", rgb(52, 211, 153));
            break;
        case 2:
            _sensors.toggleModuleById(2);
            showToast(!_snapMods.ble24gEnabled ? "BLE NimBLE: ATTIVO" : "BLE NimBLE: SPENTO", rgb(52, 211, 153));
            break;
        case 3:
            if (_snapMods.micOnline) {
                _sensors.toggleModuleById(3);
                showToast(!_snapMods.acousticMicEnabled ? "Mic MEMS: ATTIVO" : "Mic MEMS: SPENTO", rgb(244, 114, 182));
            } else {
                showToast("Mic MEMS non disponibile", rgb(248, 113, 113));
            }
            break;
        case 4:
            _sensors.toggleModuleById(4);
            showToast(!_snapMods.imuCompassEnabled ? "Bussola 3D: ATTIVA" : "Bussola 3D: SPENTA", rgb(96, 165, 250));
            break;
        case 5:
            if (_snapMods.rearCapOnline) {
                _sensors.toggleModuleById(5);
                showToast(!_snapMods.subGhzEnabled ? "Sub-GHz: ATTIVO" : "Sub-GHz: SPENTO", rgb(56, 189, 248));
            } else {
                showToast("Cap Sub-GHz non rilevato", rgb(248, 113, 113));
            }
            break;
        case 6:
            if (_snapMods.nfcOnline) {
                _sensors.toggleModuleById(6);
                showToast(!_snapMods.nfc13mEnabled ? "NFC 13.56M: ATTIVO" : "NFC 13.56M: SPENTO", rgb(45, 212, 191));
            } else {
                showToast("ST25R3916 non rilevato", rgb(248, 113, 113));
            }
            break;
        case 7:
            if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
                _sensors.toggleModuleById(7);
                showToast(!_snapMods.gnssEnabled ? "GNSS L1: ATTIVO" : "GNSS L1: SPENTO", rgb(96, 165, 250));
            } else {
                showToast("Richiede Cap LoRa-1262", rgb(248, 113, 113));
            }
            break;
        case 8:
            if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
                showToast("UART1 in uso dal GNSS", rgb(251, 191, 36));
            } else {
                _sensors.toggleModuleById(8);
                showToast(!_snapMods.extMw24gEnabled ? "Radar 24G: ATTIVO" : "Radar 24G: SPENTO", rgb(163, 230, 53));
            }
            break;
        case 9:
            _sensors.toggleModuleById(9);
            showToast(!_snapMods.extIrRxEnabled ? "Infrarosso RX: ATTIVO" : "Infrarosso RX: SPENTO", rgb(251, 146, 60));
            break;
        case 10:
            _sensors.toggleModuleById(10);
            showToast(!_snapMods.irBeaconTxEnabled ? "Beacon IR 38kHz: ON" : "Beacon IR 38kHz: OFF", rgb(251, 146, 60));
            break;
        case 11:
            _sensors.toggleModuleById(11);
            showToast(!_snapMods.extUvEnabled ? "Sensore UV: ATTIVO" : "Sensore UV: SPENTO", rgb(192, 132, 252));
            break;
        case 12:
            _sensors.toggleModuleById(12);
            showToast(!_snapMods.audioClickEnabled ? "Audio Sonar: ATTIVO" : "Audio Sonar: MUTO", rgb(226, 232, 240));
            break;
        default: break;
    }
}

void MinimalUI::adjustBandItem(int dir) {
    refreshSnapshot();
    switch (_bandCursor) {
        case 0: // Active scannable domain
            _sensors.cycleDomainFilter(dir);
            break;
        case 1: // Squelch margin (+dB in Auto) or manual dBm threshold
            _sensors.adjustSquelch(dir);
            break;
        case 2: // 2.4GHz channel hop vs lock (0=HOP, 1..14)
            _sensors.adjustWifiChannel(dir);
            break;
        case 3: // 2.4GHz Wi-Fi mode (SNIFF+AP / SNIFFER / SOLO AP)
            _sensors.cycleWifiMode();
            break;
        case 4: // Sub-GHz preset
            if (_snapMods.rearCapOnline) {
                _sensors.cycleSubGhzPreset(dir);
            } else {
                showToast("Inserire Cap Sub-GHz", rgb(248, 113, 113));
            }
            break;
        case 5: // Fine Sub-GHz frequency step
            if (_snapMods.rearCapOnline) {
                _sensors.stepFrequency(dir);
            } else {
                showToast("Inserire Cap Sub-GHz", rgb(248, 113, 113));
            }
            break;
        case 6: // Path-loss exponent n
            _sensors.adjustPathLoss(dir);
            break;
        case 7: // Radar max range scale
            _sensors.cycleRadarRange();
            break;
        default: break;
    }
}

void MinimalUI::handleKeyboard(uint32_t nowMs) {
    // Top-side G0 hardware button (BtnA): quick band cycle or close Help
    if (M5Cardputer.BtnA.wasPressed()) {
        if (_helpOpen) {
            _helpOpen = false;
        } else {
            _sensors.cycleDomainFilter(+1);
            refreshSnapshot();
            char msg[28];
            snprintf(msg, sizeof(msg), "Banda: %s", domainShortName(_snapFilt.activeDomain));
            showToast(msg, domainColor(_snapFilt.activeDomain));
        }
    }

    const auto& st      = M5Cardputer.Keyboard.keysState();
    uint16_t curSpec    = packSpecialKeys(st);
    uint16_t justSpec   = curSpec & static_cast<uint16_t>(~_prevSpecMask);

    char    oldWord[8] = {0};
    uint8_t oldLen     = _prevWordLen;
    memcpy(oldWord, _prevWord, oldLen);

    char    curWord[8] = {0};
    uint8_t curLen     = 0;
    for (char c : st.word) {
        if (curLen < sizeof(curWord)) curWord[curLen++] = c;
    }

    // Save current keyboard state as baseline for next frame before any early return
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

    // Detect newly pressed or auto-repeated directional navigation keys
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

    if (helpToggle) {
        _helpOpen = !_helpOpen;
        return;
    }

    // --- Interactive 'H' Command Guide Overlay ---
    if (_helpOpen) {
        if (escTrig || backTrig || enterTrig || tabTrig) {
            _helpOpen = false;
            return;
        }
        constexpr int MAX_HELP_SCROLL = 12; // 18 entries - 6 visible = 12
        if (upTrig && _helpScroll > 0) --_helpScroll;
        if (downTrig && _helpScroll < MAX_HELP_SCROLL) ++_helpScroll;
        if (leftTrig) _helpScroll = (_helpScroll > 5) ? (_helpScroll - 5) : 0;
        if (rightTrig || spaceTrig) {
            _helpScroll = (_helpScroll >= MAX_HELP_SCROLL) ? 0 : min(MAX_HELP_SCROLL, _helpScroll + 5);
        }
        return;
    }

    // --- Global Tab Switching ---
    if (tabTrig) {
        _page = static_cast<UIPage>((static_cast<uint8_t>(_page) + 1) % 4);
        return;
    }
    if (charJust('1', '!') || (justSpec & SK_F1)) { _page = UIPage::SPATIAL_RADAR; return; }
    if (charJust('2', '@') || (justSpec & SK_F2)) { _page = UIPage::SPECTRUM_BAND; return; }
    if (charJust('3', '#') || (justSpec & SK_F3)) { _page = UIPage::MODULE_MATRIX; return; }
    if (charJust('4', '$') || (justSpec & SK_F4)) { _page = UIPage::SOURCE_LIST;   return; }

    // --- Global Professional Shortcuts ---
    if (charJust('b', 'B')) {
        _sensors.cycleDomainFilter(+1);
        refreshSnapshot();
        char msg[28];
        snprintf(msg, sizeof(msg), "Banda: %s", domainShortName(_snapFilt.activeDomain));
        showToast(msg, domainColor(_snapFilt.activeDomain));
        return;
    }
    if (escTrig) {
        _sensors.resetDomainToAll();
        showToast("Filtro: TUTTE LE BANDE", rgb(226, 232, 240));
        return;
    }
    if (charJust('q', 'Q')) {
        _sensors.toggleAutoSquelch();
        refreshSnapshot();
        char msg[30];
        if (_snapFilt.autoSquelch) {
            snprintf(msg, sizeof(msg), "Squelch AUTO (NF+%ddB)", _snapFilt.squelchMarginDb);
        } else {
            snprintf(msg, sizeof(msg), "Squelch MAN (%d dBm)", _snapFilt.rssiThresholdDbm);
        }
        showToast(msg, rgb(52, 211, 153));
        return;
    }
    if (charJust('w', 'W')) {
        _sensors.cycleWifiMode();
        refreshSnapshot();
        char msg[30];
        snprintf(msg, sizeof(msg), "Wi-Fi 2.4G: %s", wifiModeName(_snapMods.wifiMode));
        showToast(msg, rgb(52, 211, 153));
        return;
    }
    if (charJust('p', 'P')) {
        refreshSnapshot();
        if (_snapMods.rearCapOnline) {
            _sensors.cycleSubGhzPreset(+1);
            refreshSnapshot();
            char msg[28];
            snprintf(msg, sizeof(msg), "Preset: %.2f MHz", _snapFilt.subGhzFreqMHz);
            showToast(msg, rgb(56, 189, 248));
        } else {
            showToast("Nessun Cap Sub-GHz", rgb(248, 113, 113));
        }
        return;
    }
    if (charJust('r', 'R')) {
        _sensors.cycleRadarRange();
        refreshSnapshot();
        char rng[10], msg[28];
        formatDistance(_snapFilt.radarMaxRangeM, rng, sizeof(rng));
        snprintf(msg, sizeof(msg), "Portata Radar: %s", rng);
        showToast(msg, rgb(56, 189, 248));
        return;
    }
    if (charJust('s', 'S')) {
        refreshSnapshot();
        bool nextPaused = !_snapMods.scanPaused;
        _sensors.setScanPaused(nextPaused);
        showToast(nextPaused ? "Scansione: IN PAUSA" : "Scansione: ATTIVA",
                  nextPaused ? rgb(251, 191, 36) : rgb(52, 211, 153));
        return;
    }
    if (charJust('z', 'Z')) {
        _sensors.requestZeroHeadingAndCalibrate();
        showToast("Bussola 0 + Taratura IMU", rgb(96, 165, 250));
        return;
    }
    if (charJust('m', 'M')) {
        handleModuleToggle(12);
        return;
    }
    if (charJust('a', 'A')) {
        _sensors.requestAutoDetect();
        showToast("Rilevamento HW + Tara NFC", rgb(56, 189, 248), 1500);
        return;
    }
    if (charJust('c', 'C') || backTrig) {
        _sensors.clearSources();
        memset(_peakBins, 0, sizeof(_peakBins));
        _selectedSrcIdx = 0;
        showToast("Storico segnali pulito", rgb(148, 163, 184));
        return;
    }

    // --- Per-Tab Contextual Navigation ---
    if (_page == UIPage::SPATIAL_RADAR) {
        if (upTrig && _selectedSrcIdx > 0) --_selectedSrcIdx;
        if (downTrig) ++_selectedSrcIdx;
        if (leftTrig)  _sensors.stepFrequency(-1);
        if (rightTrig) _sensors.stepFrequency(+1);
        if (enterTrig || spaceTrig) {
            _sensors.cycleRadarRange();
            refreshSnapshot();
            char rng[10], msg[28];
            formatDistance(_snapFilt.radarMaxRangeM, rng, sizeof(rng));
            snprintf(msg, sizeof(msg), "Portata Radar: %s", rng);
            showToast(msg, rgb(56, 189, 248));
        }
    } else if (_page == UIPage::SOURCE_LIST) {
        if (upTrig && _selectedSrcIdx > 0) --_selectedSrcIdx;
        if (downTrig) ++_selectedSrcIdx;
        if (leftTrig)  _sensors.cycleDomainFilter(-1);
        if (rightTrig) _sensors.cycleDomainFilter(+1);
        if (enterTrig || spaceTrig) {
            _page = UIPage::SPATIAL_RADAR;
        }
    } else if (_page == UIPage::SPECTRUM_BAND) {
        constexpr int TOTAL_PARAMS = 8;
        if (upTrig)    _bandCursor = (_bandCursor + TOTAL_PARAMS - 1) % TOTAL_PARAMS;
        if (downTrig)  _bandCursor = (_bandCursor + 1) % TOTAL_PARAMS;
        if (leftTrig)  adjustBandItem(-1);
        if (rightTrig) adjustBandItem(+1);
        if (enterTrig || spaceTrig) {
            if (_bandCursor == 1) {
                _sensors.toggleAutoSquelch();
                refreshSnapshot();
                showToast(_snapFilt.autoSquelch ? "Squelch: AUTOMATICO" : "Squelch: MANUALE", rgb(52, 211, 153));
            } else if (_bandCursor == 3) {
                _sensors.cycleWifiMode();
                refreshSnapshot();
                showToast(wifiModeName(_snapMods.wifiMode), rgb(52, 211, 153));
            } else {
                _sensors.toggleSubGhzSweep();
                refreshSnapshot();
                showToast(_snapFilt.subGhzSweepMode ? "Analisi: SWEEP ATTIVO" : "Analisi: FREQ FISSA",
                          rgb(56, 189, 248));
            }
        }
    } else if (_page == UIPage::MODULE_MATRIX) {
        constexpr int TOTAL_MODS = 13;
        if (upTrig)   _moduleCursor = (_moduleCursor + TOTAL_MODS - 1) % TOTAL_MODS;
        if (downTrig) _moduleCursor = (_moduleCursor + 1) % TOTAL_MODS;
        if (enterTrig || spaceTrig || leftTrig || rightTrig) {
            handleModuleToggle(_moduleCursor);
        }
    }
}

void MinimalUI::drawTopBar(uint32_t nowMs) {
    _canvas.fillRect(0, 0, 240, 14, rgb(10, 14, 21));

    // Active Band Pill
    uint16_t domCol    = domainColor(_snapFilt.activeDomain);
    const char* domTxt = domainShortName(_snapFilt.activeDomain);
    int pillW = max(34, static_cast<int>(strlen(domTxt)) * 6 + 6);
    _canvas.fillRoundRect(2, 2, pillW, 10, 2, domCol);
    _canvas.setTextColor(rgb(8, 10, 15));
    _canvas.setTextSize(1);
    int txtX = 2 + (pillW - static_cast<int>(strlen(domTxt)) * 6) / 2;
    _canvas.setCursor(txtX, 3);
    _canvas.print(domTxt);

    // Live / Pause + Environment Profile
    int envX = pillW + 5;
    if (_snapMods.scanPaused) {
        _canvas.fillRoundRect(envX, 2, 36, 10, 2, rgb(251, 191, 36));
        _canvas.setTextColor(rgb(10, 14, 20));
        _canvas.setCursor(envX + 3, 3);
        _canvas.print("PAUSA");
    } else {
        uint16_t pulseCol = ((nowMs / 450) % 2 == 0) ? rgb(52, 211, 153) : rgb(22, 101, 74);
        _canvas.fillCircle(envX + 2, 7, 2, pulseCol);
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(envX + 7, 3);
        _canvas.print(envProfileName(_snapEnv.profile));
    }

    // Connected Cap / Sniffer Badge
    const char* capStr = (_snapMods.wifiMode == Wifi24gMode::AP_ONLY) ? "BASE" : "SNIFF";
    uint16_t capCol    = (_snapMods.wifiMode == Wifi24gMode::AP_ONLY) ? rgb(100, 116, 139) : rgb(52, 211, 153);
    if (_snapMods.rearCap == RearCapMode::CAP_CC1101_U219) {
        capStr = "CC1101";
        capCol = (_snapMods.rearCapOnline || _snapMods.nfcOnline) ? rgb(56, 189, 248) : rgb(248, 113, 113);
    } else if (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        capStr = "SX1262";
        capCol = _snapMods.rearCapOnline ? rgb(52, 211, 153) : rgb(248, 113, 113);
    }
    _canvas.setTextColor(capCol);
    _canvas.setCursor(105, 3);
    _canvas.print(capStr);

    if (_snapMods.audioClickEnabled) {
        _canvas.setTextColor(rgb(251, 191, 36));
        _canvas.setCursor(145, 3);
        _canvas.print("SND");
    } else if (_snapFilt.autoSquelch) {
        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(145, 3);
        _canvas.print("ASQ");
    }

    // 3D Tilt-Compensated Heading
    char hdgBuf[8];
    snprintf(hdgBuf, sizeof(hdgBuf), "%03d", static_cast<int>(_snapEnv.headingDeg));
    _canvas.setTextColor(rgb(148, 163, 184));
    _canvas.setCursor(167, 3);
    _canvas.print(hdgBuf);
    _canvas.drawCircle(187, 4, 1, rgb(148, 163, 184));

    // Battery percentage + icon
    char batBuf[6];
    snprintf(batBuf, sizeof(batBuf), "%u%%", _snapEnv.batteryPct);
    _canvas.setTextColor(rgb(148, 163, 184));
    _canvas.setCursor(_snapEnv.batteryPct >= 100 ? 191 : 196, 3);
    _canvas.print(batBuf);

    _canvas.drawRect(221, 3, 15, 8, rgb(110, 124, 142));
    _canvas.fillRect(236, 5, 2, 4, rgb(110, 124, 142));
    int fillW = (_snapEnv.batteryPct * 11) / 100;
    uint16_t batCol = (_snapEnv.batteryPct > 20) ? rgb(52, 211, 153) : rgb(248, 113, 113);
    if (fillW > 0) _canvas.fillRect(223, 5, fillW, 4, batCol);
}

void MinimalUI::drawTabBar() {
    _canvas.fillRect(0, 14, 240, 13, rgb(13, 19, 28));
    _canvas.drawFastHLine(0, 26, 240, rgb(28, 39, 54));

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
            _canvas.fillRect(tabs[i].x, 14, tabs[i].w, 12, rgb(22, 32, 46));
            _canvas.fillRect(tabs[i].x, 25, tabs[i].w, 2, accent);
            _canvas.setTextColor(rgb(248, 250, 252));
        } else {
            _canvas.setTextColor(rgb(112, 128, 148));
        }
        int tx = tabs[i].x + (tabs[i].w - static_cast<int>(strlen(tabs[i].label)) * 6) / 2;
        _canvas.setCursor(tx, 17);
        _canvas.print(tabs[i].label);
    }

    _canvas.fillRoundRect(219, 15, 19, 10, 2, rgb(30, 44, 62));
    _canvas.setTextColor(rgb(125, 211, 252));
    _canvas.setCursor(223, 16);
    _canvas.print("?H");
}

void MinimalUI::drawBottomHint(const char* hintText) {
    _canvas.fillRect(0, 123, 240, 12, rgb(10, 14, 21));
    _canvas.drawFastHLine(0, 123, 240, rgb(24, 34, 48));
    _canvas.setTextColor(rgb(130, 146, 166));
    _canvas.setCursor(4, 126);
    _canvas.print(hintText);
}

void MinimalUI::drawToastOverlay(uint32_t nowMs) {
    if (nowMs >= _toastUntilMs || _toastText[0] == '\0') return;

    int textW = static_cast<int>(strlen(_toastText)) * 6;
    int boxW  = min(232, textW + 16);
    int boxX  = (240 - boxW) / 2;
    int boxY  = 105;

    _canvas.fillRoundRect(boxX, boxY, boxW, 15, 3, rgb(14, 21, 32));
    _canvas.drawRoundRect(boxX, boxY, boxW, 15, 3, _toastColor);
    _canvas.setTextColor(rgb(245, 248, 252));
    _canvas.setCursor(boxX + (boxW - textW) / 2, boxY + 4);
    _canvas.print(_toastText);
}

void MinimalUI::drawSpatialPage(uint32_t nowMs) {
    if (_selectedSrcIdx >= static_cast<int>(_snapCount)) {
        _selectedSrcIdx = (_snapCount > 0) ? static_cast<int>(_snapCount) - 1 : 0;
    }

    // --- LEFT PANE: 2D Polar Map + 16-Sector Radiation Lobe (x: 0..114, y: 27..122) ---
    constexpr int CX = 56;
    constexpr int CY = 75;
    constexpr int R  = 41;

    float fovRad = 26.0f * DEG_TO_RAD;
    _canvas.drawLine(CX, CY, CX - static_cast<int>(sinf(fovRad) * R),
                     CY - static_cast<int>(cosf(fovRad) * R), rgb(18, 28, 40));
    _canvas.drawLine(CX, CY, CX + static_cast<int>(sinf(fovRad) * R),
                     CY - static_cast<int>(cosf(fovRad) * R), rgb(18, 28, 40));

    _canvas.drawCircle(CX, CY, R / 3,       rgb(20, 30, 42));
    _canvas.drawCircle(CX, CY, (R * 2) / 3, rgb(22, 33, 46));
    _canvas.drawCircle(CX, CY, R,           rgb(36, 52, 70));

    _canvas.drawFastVLine(CX, CY - R - 2, 4, rgb(56, 74, 96));
    _canvas.drawFastVLine(CX, CY + R - 1, 4, rgb(34, 48, 66));
    _canvas.drawFastHLine(CX - R - 2, CY, 4, rgb(34, 48, 66));
    _canvas.drawFastHLine(CX + R - 1, CY, 4, rgb(34, 48, 66));

    // Render 16-sector (22.5 deg) radiation lobe for the selected source when >=2 sectors sampled
    if (_snapCount > 0) {
        const SignalSource& sel = _snapSources[_selectedSrcIdx];
        int visited = 0;
        int8_t maxSec = -127;
        for (int k = 0; k < 16; ++k) {
            if (sel.sectorMask & (1u << k)) {
                ++visited;
                if (sel.sectorDbm[k] > maxSec) maxSec = sel.sectorDbm[k];
            }
        }
        if (visited >= 2) {
            int prevX = -1, prevY = -1, firstX = -1, firstY = -1;
            int firstK = -1, prevK = -1;
            for (int k = 0; k < 16; ++k) {
                if (!(sel.sectorMask & (1u << k))) continue;
                float norm = constrain((static_cast<float>(sel.sectorDbm[k] - (maxSec - 18))) / 18.0f, 0.18f, 0.92f);
                float relA = ((k * 22.5f + 11.25f) - _snapEnv.headingDeg) * DEG_TO_RAD;
                int lx = CX + static_cast<int>(roundf(sinf(relA) * norm * R));
                int ly = CY - static_cast<int>(roundf(cosf(relA) * norm * R));
                _canvas.drawLine(CX, CY, lx, ly, rgb(22, 44, 62));
                if (prevX >= 0 && (k - prevK <= 2)) {
                    _canvas.drawLine(prevX, prevY, lx, ly, rgb(38, 102, 138));
                }
                if (firstX < 0) { firstX = lx; firstY = ly; firstK = k; }
                prevX = lx; prevY = ly; prevK = k;
            }
            if (visited >= 14 && firstK == 0 && prevK == 15) {
                _canvas.drawLine(prevX, prevY, firstX, firstY, rgb(38, 102, 138));
            }
        }
    }

    // Rotating North marker
    float northAngle = -_snapEnv.headingDeg * DEG_TO_RAD;
    int nx = CX + static_cast<int>(sinf(northAngle) * (R + 3));
    int ny = CY - static_cast<int>(cosf(northAngle) * (R + 3));
    _canvas.fillCircle(nx, ny, 2, rgb(96, 165, 250));

    // Observer center node
    _canvas.fillCircle(CX, CY, 2, rgb(235, 242, 250));

    // Source count & radar range scale
    char cntTag[10];
    snprintf(cntTag, sizeof(cntTag), "%u sig", static_cast<unsigned>(_snapCount));
    _canvas.setTextColor(rgb(100, 116, 139));
    _canvas.setCursor(4, 29);
    _canvas.print(cntTag);

    char rngLbl[12];
    formatDistance(_snapFilt.radarMaxRangeM, rngLbl, sizeof(rngLbl));
    _canvas.setTextColor(rgb(125, 211, 252));
    _canvas.setCursor(4, 113);
    _canvas.print(rngLbl);

    for (size_t i = 0; i < _snapCount; ++i) {
        const SignalSource& s = _snapSources[i];
        float relDeg = s.bearingDeg - _snapEnv.headingDeg;
        float rad    = relDeg * DEG_TO_RAD;
        float normR  = constrain(s.distanceM / _snapFilt.radarMaxRangeM, 0.08f, 0.96f);
        int sx = CX + static_cast<int>(roundf(sinf(rad) * normR * R));
        int sy = CY - static_cast<int>(roundf(cosf(rad) * normR * R));

        uint16_t col = domainColor(s.domain);
        bool isSel = (static_cast<int>(i) == _selectedSrcIdx);

        if (isSel) {
            _canvas.drawLine(CX, CY, sx, sy, rgb(52, 76, 104));
            int pulse = ((nowMs / 280) % 2 == 0) ? 5 : 6;
            _canvas.drawCircle(sx, sy, pulse, col);
            _canvas.fillCircle(sx, sy, 3, rgb(248, 250, 252));
        } else {
            _canvas.fillCircle(sx, sy, 2, col);
        }
    }

    _canvas.drawFastVLine(115, 27, 96, rgb(26, 36, 50));

    // --- RIGHT PANE: Target Telemetry & Lobe Confidence (x: 119..237, y: 29..120) ---
    if (_snapCount > 0) {
        const SignalSource& sel = _snapSources[_selectedSrcIdx];
        uint16_t col = domainColor(sel.domain);

        _canvas.setTextColor(col);
        _canvas.setCursor(120, 29);
        _canvas.print(domainShortName(sel.domain));

        char idxBuf[16];
        snprintf(idxBuf, sizeof(idxBuf), "#%d/%u", _selectedSrcIdx + 1, static_cast<unsigned>(_snapCount));
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(196, 29);
        _canvas.print(idxBuf);

        // Prominent distance
        char distBuf[12];
        formatDistance(sel.distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(rgb(245, 248, 252));
        _canvas.setTextSize(2);
        _canvas.setCursor(120, 40);
        _canvas.print(distBuf);
        _canvas.setTextSize(1);

        // Tilt-compensated relative bearing
        char dirBuf[12];
        formatRelativeBearing(sel.bearingDeg - _snapEnv.headingDeg, dirBuf, sizeof(dirBuf));
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(192, 45);
        _canvas.print(dirBuf);

        // Emitter Name
        _canvas.setTextColor(rgb(220, 230, 242));
        _canvas.setCursor(120, 59);
        _canvas.print(sel.label);

        // Band + Live Metric
        char lineBuf[24];
        if (sel.domain == SignalDomain::ULTRAVIOLET) {
            snprintf(lineBuf, sizeof(lineBuf), "%s UVI %.1f", sel.bandText, sel.rawMetric);
        } else if (sel.domain == SignalDomain::MW_24G) {
            snprintf(lineBuf, sizeof(lineBuf), "%s %.0f%%", sel.bandText, sel.rawMetric);
        } else {
            snprintf(lineBuf, sizeof(lineBuf), "%s %.0fdBm", sel.bandText, sel.strengthDbm);
        }
        _canvas.setTextColor(rgb(138, 154, 174));
        _canvas.setCursor(120, 70);
        _canvas.print(lineBuf);

        // Radiation lobe lock confidence + Squelch
        char lobeBuf[24];
        snprintf(lobeBuf, sizeof(lobeBuf), "Lobo %u%%  Sq%ddB", sel.lobeConfidence, _snapEnv.squelchDbm);
        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(120, 81);
        _canvas.print(lobeBuf);

        // Signal intensity bar
        _canvas.fillRect(120, 91, 114, 3, rgb(22, 30, 42));
        int barW = constrain(static_cast<int>((sel.strengthDbm + 100.0f) * 1.75f), 4, 114);
        _canvas.fillRect(120, 91, barW, 3, col);
    } else {
        _canvas.setTextColor(_snapMods.scanPaused ? rgb(251, 191, 36) : rgb(180, 194, 212));
        _canvas.setCursor(120, 35);
        _canvas.print(_snapMods.scanPaused ? "SCANSIONE PAUSA" : "SNIFFER ATTIVO");

        char sub1[24];
        snprintf(sub1, sizeof(sub1), "NF %.0f / Sq %ddB", _snapEnv.noiseFloorDbm, _snapEnv.squelchDbm);
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(120, 49);
        _canvas.print(sub1);

        char sub2[24];
        snprintf(sub2, sizeof(sub2), "CH%u  %u pkt/s", _snapEnv.activeChannel24g, _snapEnv.wifiPktPerSec);
        _canvas.setCursor(120, 61);
        _canvas.print(sub2);

        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(120, 75);
        _canvas.print("Premi H: Guida");
    }

    // Mini 32-bin live spectrum strip (y: 97..119)
    _canvas.drawFastHLine(120, 119, 98, rgb(28, 38, 52));
    uint16_t spCol = domainColor(_snapFilt.activeDomain);
    for (int i = 0; i < 32; ++i) {
        int h = (_snapEnv.spectrumBins[i] * 21) / 100;
        if (h > 0) {
            _canvas.fillRect(120 + i * 3, 119 - h, 2, h, spCol);
        }
    }

    drawBottomHint(";/. Sel  , / Can.  B Banda  Q Squel");
}

void MinimalUI::drawSpectrumPage(uint32_t /*nowMs*/) {
    uint16_t accent = domainColor(_snapFilt.activeDomain);

    // Upper Half: 32-bin Spectrum Analyzer + Live Squelch Line (y: 29..70)
    _canvas.fillRoundRect(4, 29, 232, 41, 3, rgb(12, 17, 24));
    _canvas.drawRoundRect(4, 29, 232, 41, 3, rgb(26, 36, 50));

    _canvas.setTextColor(rgb(130, 146, 166));
    _canvas.setCursor(8, 31);
    if (_snapMods.rearCapOnline &&
        (_snapFilt.activeDomain == SignalDomain::SUB_GHZ || _snapFilt.activeDomain == SignalDomain::ALL)) {
        char spHdr[26];
        snprintf(spHdr, sizeof(spHdr), "SubG %.2fM NF%.0f", _snapFilt.subGhzFreqMHz, _snapEnv.noiseFloorDbm);
        _canvas.print(spHdr);
        _canvas.setTextColor(_snapFilt.subGhzSweepMode ? rgb(52, 211, 153) : rgb(251, 191, 36));
        _canvas.setCursor(192, 31);
        _canvas.print(_snapFilt.subGhzSweepMode ? "SWEEP" : "FISSO");
    } else if (_snapFilt.activeDomain == SignalDomain::ACOUSTIC) {
        char acHdr[30];
        snprintf(acHdr, sizeof(acHdr), "Audio %.1fkHz  %.0fdB",
                 _snapEnv.acousticFreqHz * 0.001f, _snapEnv.acousticDb);
        _canvas.print(acHdr);
    } else {
        char wfHdr[32];
        snprintf(wfHdr, sizeof(wfHdr), "2.4G %up/s NF%.0fdB",
                 _snapEnv.wifiPktPerSec, _snapEnv.noiseFloorDbm);
        _canvas.print(wfHdr);
        char sqHdr[10];
        snprintf(sqHdr, sizeof(sqHdr), "Sq%d", _snapEnv.squelchDbm);
        _canvas.setTextColor(rgb(52, 211, 153));
        _canvas.setCursor(198, 31);
        _canvas.print(sqHdr);
    }

    // Horizontal squelch reference line across spectrum bars
    int sqAmp = constrain((static_cast<int>(_snapEnv.squelchDbm) + 104) * 100 / 64, 6, 92);
    int sqY   = 68 - (sqAmp * 27) / 100;
    for (int x = 10; x < 230; x += 6) {
        _canvas.drawFastHLine(x, sqY, 3, rgb(58, 82, 110));
    }

    for (int i = 0; i < 32; ++i) {
        uint8_t val = _snapEnv.spectrumBins[i];
        if (val > _peakBins[i]) _peakBins[i] = val;
        else if (_peakBins[i] > 1) --_peakBins[i];

        int bh = (val * 27) / 100;
        int ph = (_peakBins[i] * 27) / 100;
        int bx = 10 + i * 7;
        if (bh > 0) _canvas.fillRect(bx, 68 - bh, 5, bh, accent);
        if (ph > 0) _canvas.drawFastHLine(bx, 68 - ph, 5, rgb(226, 232, 240));
    }

    // Lower Half: 8 Scrollable RF & Squelch Parameters (2 cols x 3 visible rows, y: 73..120)
    char v[8][12];
    snprintf(v[0], sizeof(v[0]), "%s", domainShortName(_snapFilt.activeDomain));
    if (_snapFilt.autoSquelch) snprintf(v[1], sizeof(v[1]), "AUTO+%d", _snapFilt.squelchMarginDb);
    else                       snprintf(v[1], sizeof(v[1]), "%ddBm",   _snapFilt.rssiThresholdDbm);

    if (_snapFilt.wifiChannelFilter == 0) snprintf(v[2], sizeof(v[2]), "HOP1-13");
    else                                  snprintf(v[2], sizeof(v[2]), "LOCK %u", _snapFilt.wifiChannelFilter);

    snprintf(v[3], sizeof(v[3]), "%s", wifiModeName(_snapMods.wifiMode));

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

    int curRow   = _bandCursor / 2; // 0..3
    int startRow = (curRow >= 3) ? 1 : 0;

    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 2; ++c) {
            int idx = (startRow + r) * 2 + c;
            int x   = 4 + c * 116;
            int y   = 73 + r * 16;
            bool sel = (_bandCursor == idx);
            bool dimmed = ((idx == 4 || idx == 5) && !_snapMods.rearCapOnline);

            if (sel) {
                _canvas.fillRoundRect(x, y, 112, 15, 2, rgb(22, 32, 46));
                _canvas.drawRoundRect(x, y, 112, 15, 2, accent);
            }
            _canvas.setTextColor(rgb(112, 128, 148));
            _canvas.setCursor(x + 4, y + 4);
            _canvas.print(labels[idx]);

            uint16_t valCol = dimmed ? rgb(75, 88, 106) : (sel ? rgb(248, 250, 252) : accent);
            _canvas.setTextColor(valCol);
            _canvas.setCursor(x + 54, y + 4);
            _canvas.print(v[idx]);
        }
    }

    // Mini scrollbar for 4 parameter rows
    _canvas.drawFastVLine(236, 74, 45, rgb(24, 34, 48));
    _canvas.fillRect(235, startRow == 0 ? 74 : 88, 3, 30, rgb(96, 165, 250));

    drawBottomHint(";/. Voce  , / Regola  Q AutoSquelch");
}

void MinimalUI::drawModulesPage(uint32_t /*nowMs*/) {
    struct Row {
        const char* name;
        const char* port;
        bool        enabled;
        bool        hwOnline;
        const char* statusText;
    };

    const char* capStatus = (_snapMods.rearCap == RearCapMode::CAP_CC1101_U219)   ? "CC1101+NFC" :
                            (_snapMods.rearCap == RearCapMode::CAP_LORA1262_U214) ? "SX1262+GPS" : "NESSUNO";

    const char* wifiRight = !_snapMods.wifi24gEnabled ? "SPENTO" : wifiModeName(_snapMods.wifiMode);

    const char* micRight  = !_snapMods.micOnline          ? "ASSENTE" :
                            _snapMods.audioClickEnabled   ? "USO SPK" :
                            _snapMods.acousticMicEnabled  ? "ATTIVO"  : "SPENTO";

    char nfcRight[12];
    if (!_snapMods.nfcOnline)        snprintf(nfcRight, sizeof(nfcRight), "ASSENTE");
    else if (!_snapMods.nfc13mEnabled) snprintf(nfcRight, sizeof(nfcRight), "SPENTO");
    else                             snprintf(nfcRight, sizeof(nfcRight), "TARA %u", _snapMods.nfcBaselineAmp);

    char gnssRight[12];
    uint8_t sv = max(_snapEnv.gnssSats, _snapEnv.gnssInView);
    if (_snapMods.rearCap != RearCapMode::CAP_LORA1262_U214) snprintf(gnssRight, sizeof(gnssRight), "ASSENTE");
    else if (!_snapMods.gnssEnabled)                         snprintf(gnssRight, sizeof(gnssRight), "SPENTO");
    else if (_snapMods.gnssOnline)                           snprintf(gnssRight, sizeof(gnssRight), "%u SAT", sv);
    else                                                     snprintf(gnssRight, sizeof(gnssRight), "RICERCA");

    const char* irRight = !_snapMods.extIrRxEnabled
                              ? ((_snapMods.extTmosOnline || _snapMods.extTofOnline || _snapMods.extIrUnitOnline) ? "SPENTO" : "ASSENTE")
                              : (_snapMods.extTmosOnline   ? "TMOS OK" :
                                 _snapMods.extTofOnline    ? "ToF OK"  :
                                 _snapMods.extIrUnitOnline ? "IR G1"   : "MANUALE");

    const char* uvRight = !_snapMods.extUvEnabled
                              ? (_snapMods.extUvI2cOnline ? "SPENTO" : "ASSENTE")
                              : (_snapMods.uvModel == UvSensorModel::LTR390_I2C   ? "LTR390" :
                                 _snapMods.uvModel == UvSensorModel::VEML6075_I2C ? "VEML60" : "GUVA G1");

    constexpr int TOTAL = 13;
    Row rows[TOTAL] = {
        {"Slot Cap EXT",   "EXT 14P",  _snapMods.rearCap != RearCapMode::NONE, _snapMods.rearCapOnline || _snapMods.nfcOnline, capStatus},
        {"Wi-Fi 2.4 GHz",  "Core 0",   _snapMods.wifi24gEnabled,    true,                  wifiRight},
        {"BLE 5.0 Async",  "NimBLE",   _snapMods.ble24gEnabled,     true,                  _snapMods.ble24gEnabled ? "ATTIVO" : "SPENTO"},
        {"Microfono MEMS", "ES8311",   _snapMods.acousticMicEnabled && !_snapMods.audioClickEnabled, _snapMods.micOnline, micRight},
        {"Bussola 3D IMU", "BMI270",   _snapMods.imuCompassEnabled, _snapMods.imuOnline,   !_snapMods.imuOnline ? "ASSENTE" : (_snapMods.imuCompassEnabled ? "3D OK" : "SPENTA")},
        {"Radio Sub-GHz",  "SPI G5",   _snapMods.subGhzEnabled,     _snapMods.rearCapOnline, !_snapMods.rearCapOnline ? "ASSENTE" : (_snapMods.subGhzEnabled ? "ATTIVO" : "SPENTO")},
        {"NFC 13.56 MHz",  "ST25 G6",  _snapMods.nfc13mEnabled,     _snapMods.nfcOnline,   nfcRight},
        {"GNSS Satelliti", "UART G15", _snapMods.gnssEnabled,       _snapMods.gnssOnline,  gnssRight},
        {"Radar 24 GHz",   "LD2410",   _snapMods.extMw24gEnabled,   _snapMods.extMw24gOnline, !_snapMods.extMw24gEnabled ? (_snapMods.extMw24gOnline ? "SPENTO" : "ASSENTE") : (_snapMods.extMw24gOnline ? "ATTIVO" : "ASCOLTO")},
        {"Infrarosso RX",  "G1/I2C",   _snapMods.extIrRxEnabled,    _snapMods.extTmosOnline || _snapMods.extTofOnline || _snapMods.extIrUnitOnline, irRight},
        {"Beacon IR TX",   "LED G44",  _snapMods.irBeaconTxEnabled, true,                  _snapMods.irBeaconTxEnabled ? "38k ON" : "SPENTO"},
        {"Sensore UV",     "I2C/G1",   _snapMods.extUvEnabled,      _snapMods.extUvI2cOnline || _snapMods.extUvAnalogEnabled, uvRight},
        {"Audio Sonar",    "ES8311",   _snapMods.audioClickEnabled, _snapMods.audioOnline, _snapMods.audioClickEnabled ? "ATTIVO" : "MUTO"}
    };

    constexpr int VISIBLE = 6;
    int start = _moduleCursor - (VISIBLE / 2);
    if (start < 0) start = 0;
    if (start > TOTAL - VISIBLE) start = TOTAL - VISIBLE;

    for (int v = 0; v < VISIBLE; ++v) {
        int idx = start + v;
        int y   = 29 + v * 15;
        bool sel = (idx == _moduleCursor);

        if (sel) {
            _canvas.fillRoundRect(4, y, 228, 14, 2, rgb(18, 28, 42));
            _canvas.drawRoundRect(4, y, 228, 14, 2, rgb(56, 189, 248));
        }

        uint16_t dotCol = !rows[idx].enabled
                              ? (rows[idx].hwOnline ? rgb(251, 191, 36) : rgb(62, 74, 92))
                              : (rows[idx].hwOnline ? rgb(52, 211, 153) : rgb(56, 189, 248));
        _canvas.fillCircle(10, y + 7, 2, dotCol);

        _canvas.setTextColor(sel ? rgb(248, 250, 252) : rgb(203, 213, 225));
        _canvas.setCursor(16, y + 3);
        _canvas.print(rows[idx].name);

        _canvas.setTextColor(rgb(96, 112, 132));
        _canvas.setCursor(110, y + 3);
        _canvas.print(rows[idx].port);

        uint16_t stCol = rows[idx].enabled
                             ? (rows[idx].hwOnline ? rgb(52, 211, 153) : rgb(56, 189, 248))
                             : rgb(100, 116, 139);
        if (idx == 0 && _snapMods.rearCap != RearCapMode::NONE) stCol = rgb(56, 189, 248);
        _canvas.setTextColor(stCol);
        int stW = static_cast<int>(strlen(rows[idx].statusText)) * 6;
        _canvas.setCursor(228 - stW, y + 3);
        _canvas.print(rows[idx].statusText);
    }

    _canvas.drawFastVLine(236, 30, 88, rgb(24, 34, 48));
    int thumbH = max(14, (88 * VISIBLE) / TOTAL);
    int thumbY = 30 + ((88 - thumbH) * start) / (TOTAL - VISIBLE);
    _canvas.fillRect(235, thumbY, 3, thumbH, rgb(96, 165, 250));

    drawBottomHint(";/. Scorri  INVIO Cambia  A Rileva");
}

void MinimalUI::drawSourcesPage(uint32_t /*nowMs*/) {
    if (_selectedSrcIdx >= static_cast<int>(_snapCount)) {
        _selectedSrcIdx = (_snapCount > 0) ? static_cast<int>(_snapCount) - 1 : 0;
    }

    if (_snapCount == 0) {
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(42, 58);
        _canvas.print("Nessuna sorgente sopra Sq");
        _canvas.setTextColor(rgb(96, 112, 132));
        _canvas.setCursor(32, 74);
        _canvas.print("Premi B (Banda) o Q (Squelch)");
        drawBottomHint("B Banda  Q Squelch  W Modo Wi-Fi");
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
        bool sel = (idx == _selectedSrcIdx);
        uint16_t col = domainColor(s.domain);

        if (sel) {
            _canvas.fillRoundRect(4, y, 228, 14, 2, rgb(18, 28, 42));
            _canvas.drawRoundRect(4, y, 228, 14, 2, col);
        }

        _canvas.fillCircle(10, y + 7, 2, col);

        char lbl[14];
        strncpy(lbl, s.label, 13);
        lbl[13] = '\0';
        _canvas.setTextColor(sel ? rgb(248, 250, 252) : rgb(206, 216, 228));
        _canvas.setCursor(16, y + 3);
        _canvas.print(lbl);

        char bnd[10];
        strncpy(bnd, s.bandText, 9);
        bnd[9] = '\0';
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(98, y + 3);
        _canvas.print(bnd);

        char dbBuf[8];
        snprintf(dbBuf, sizeof(dbBuf), "%.0fdB", s.strengthDbm);
        _canvas.setTextColor(rgb(148, 163, 184));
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
        _canvas.drawFastVLine(236, 30, 88, rgb(24, 34, 48));
        int thumbH = max(14, static_cast<int>((88 * VISIBLE) / _snapCount));
        int thumbY = 30 + static_cast<int>(((88 - thumbH) * start) / (_snapCount - VISIBLE));
        _canvas.fillRect(235, thumbY, 3, thumbH, rgb(96, 165, 250));
    }

    drawBottomHint(";/. Scorri  INVIO Radar  C Pulisci");
}

void MinimalUI::drawHelpOverlay() {
    _canvas.fillSprite(rgb(8, 11, 17));

    _canvas.fillRect(0, 0, 240, 16, rgb(14, 22, 34));
    _canvas.drawFastHLine(0, 16, 240, rgb(56, 189, 248));
    _canvas.setTextColor(rgb(56, 189, 248));
    _canvas.setCursor(6, 4);
    _canvas.print("GUIDA COMPLETA COMANDI");

    _canvas.fillRoundRect(184, 2, 52, 12, 2, rgb(28, 42, 60));
    _canvas.setTextColor(rgb(226, 232, 240));
    _canvas.setCursor(188, 4);
    _canvas.print("H Chiudi");

    struct HelpEntry {
        const char* key;
        const char* desc;
        uint16_t    col;
    };

    static const HelpEntry entries[18] = {
        {"TAB",     "Cambia scheda (1->2->3->4)", rgb(56, 189, 248)},
        {"1 2 3 4", "Accesso diretto 4 schede",   rgb(56, 189, 248)},
        {"H / ?",   "Apri o chiudi questa guida", rgb(56, 189, 248)},
        {"B / G0",  "Cicla bande scansionabili",  rgb(52, 211, 153)},
        {"` (ESC)", "Torna a filtro TUTTE bande", rgb(52, 211, 153)},
        {"Q",       "Squelch Auto (NF+dB) / Man", rgb(52, 211, 153)},
        {"W",       "Modo 2.4G: Sniff+AP/Sniff",  rgb(52, 211, 153)},
        {"P",       "Preset Sub-GHz 315/433/868", rgb(52, 211, 153)},
        {", /",     "Canale / Sintonia / Regola", rgb(251, 191, 36)},
        {"; .",     "Scorri su/giu (anche ten.)", rgb(251, 191, 36)},
        {"INVIO",   "Zoom / Sweep / Attiva voce", rgb(251, 191, 36)},
        {"SPAZIO",  "Azione rapida / Toggle ON",  rgb(251, 191, 36)},
        {"R",       "Scala Radar 2m/5m/15m/50m",  rgb(192, 132, 252)},
        {"S",       "Pausa / Riprendi scansione", rgb(192, 132, 252)},
        {"Z",       "Bussola 0 + Tara Bias IMU",  rgb(192, 132, 252)},
        {"M",       "Audio Sonar Geiger ON/OFF",  rgb(192, 132, 252)},
        {"A",       "Rileva HW + Auto-Tara NFC",  rgb(45, 212, 191)},
        {"C / DEL", "Pulisci sorgenti e picchi",  rgb(45, 212, 191)}
    };

    constexpr int TOTAL   = 18;
    constexpr int VISIBLE = 6;
    int start = constrain(_helpScroll, 0, TOTAL - VISIBLE);

    for (int v = 0; v < VISIBLE; ++v) {
        int idx = start + v;
        int y   = 20 + v * 17;

        _canvas.fillRoundRect(5, y, 56, 14, 2, rgb(18, 28, 42));
        _canvas.drawRoundRect(5, y, 56, 14, 2, entries[idx].col);
        _canvas.setTextColor(entries[idx].col);
        int kw = static_cast<int>(strlen(entries[idx].key)) * 6;
        _canvas.setCursor(5 + (56 - kw) / 2, y + 3);
        _canvas.print(entries[idx].key);

        _canvas.setTextColor(rgb(220, 230, 242));
        _canvas.setCursor(67, y + 3);
        _canvas.print(entries[idx].desc);
    }

    _canvas.drawFastVLine(236, 20, 100, rgb(24, 34, 48));
    int thumbH = (100 * VISIBLE) / TOTAL;
    int thumbY = 20 + ((100 - thumbH) * start) / (TOTAL - VISIBLE);
    _canvas.fillRect(235, thumbY, 3, thumbH, rgb(56, 189, 248));

    drawBottomHint(";/. Scorri   , / Pagina   H Chiudi");
    _canvas.pushSprite(0, 0);
}

void MinimalUI::render(uint32_t nowMs) {
    refreshSnapshot();

    if (_helpOpen) {
        drawHelpOverlay();
        return;
    }

    _canvas.fillSprite(rgb(8, 10, 15));
    drawTopBar(nowMs);
    drawTabBar();

    switch (_page) {
        case UIPage::SPATIAL_RADAR: drawSpatialPage(nowMs);  break;
        case UIPage::SPECTRUM_BAND: drawSpectrumPage(nowMs); break;
        case UIPage::MODULE_MATRIX: drawModulesPage(nowMs);  break;
        case UIPage::SOURCE_LIST:   drawSourcesPage(nowMs);  break;
    }

    drawToastOverlay(nowMs);
    _canvas.pushSprite(0, 0);
}
