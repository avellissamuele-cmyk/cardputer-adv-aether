#include "MinimalUI.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return M5Cardputer.Display.color565(r, g, b);
}

MinimalUI::MinimalUI(SensorManager& sensors)
    : _sensors(sensors), _canvas(&M5Cardputer.Display) {}

void MinimalUI::begin() {
    M5Cardputer.Display.setRotation(1); // 240 x 135 landscape
    M5Cardputer.Display.setBrightness(195);
    _canvas.setColorDepth(16);
    _canvas.createSprite(240, 135);
    _canvas.setTextWrap(false);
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
    const auto& m = _sensors.modules();
    uint32_t startMs = millis();

    while (millis() - startMs < durationMs) {
        M5Cardputer.update();
        _sensors.update(millis());
        if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) {
            auto st = M5Cardputer.Keyboard.keysState();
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
        _canvas.print("AETHER // ADV");
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(116, 4);
        _canvas.print("DIAGNOSTICA AVVIO");

        // Row 1: Integrated 2.4 GHz + IMU
        _canvas.fillCircle(9, 27, 2, rgb(52, 211, 153));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 23);
        _canvas.print("Radio 2.4G:");
        _canvas.setTextColor(rgb(52, 211, 153));
        _canvas.setCursor(90, 23);
        _canvas.print("Wi-Fi + BLE 5.0 OK");

        // Row 2: IMU BMI270
        _canvas.fillCircle(9, 42, 2, m.imuOnline ? rgb(52, 211, 153) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 38);
        _canvas.print("Bussola IMU:");
        _canvas.setTextColor(m.imuOnline ? rgb(52, 211, 153) : rgb(148, 163, 184));
        _canvas.setCursor(90, 38);
        _canvas.print(m.imuOnline ? "BMI270 6-Assi OK" : "Assente");

        // Row 3: Rear Cap EXT 14P
        bool hasCap = (m.rearCap != RearCapMode::NONE) && (m.rearCapOnline || m.nfcOnline || m.gnssOnline);
        _canvas.fillCircle(9, 57, 2, hasCap ? rgb(56, 189, 248) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 53);
        _canvas.print("Slot EXT:");
        _canvas.setTextColor(hasCap ? rgb(56, 189, 248) : rgb(130, 144, 164));
        _canvas.setCursor(90, 53);
        if (m.rearCap == RearCapMode::CAP_CC1101_U219) {
            _canvas.print(m.nfcOnline ? "CC1101 + NFC U219" : "Cap CC1101 U219");
        } else if (m.rearCap == RearCapMode::CAP_LORA1262_U214) {
            _canvas.print(m.gnssOnline ? "SX1262 + GNSS U214" : "Cap LoRa1262 U214");
        } else {
            _canvas.print("Nessun Cap inserito");
        }

        // Row 4: External Grove / I2C Sensors
        bool hasExt = m.extMw24gOnline || m.extIrUnitOnline || m.extTmosOnline || m.extTofOnline || m.extUvI2cOnline;
        _canvas.fillCircle(9, 72, 2, hasExt ? rgb(251, 191, 36) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 68);
        _canvas.print("Grove/I2C:");
        char extBuf[26] = {0};
        if (!hasExt) {
            snprintf(extBuf, sizeof(extBuf), "Nessun modulo esterno");
        } else {
            size_t pos = 0;
            auto appendTag = [&](const char* t) {
                if (pos > 0 && pos + 1 < sizeof(extBuf)) extBuf[pos++] = ' ';
                snprintf(extBuf + pos, sizeof(extBuf) - pos, "%s", t);
                pos = strlen(extBuf);
            };
            if (m.extMw24gOnline) appendTag("24G");
            if (m.extTmosOnline)  appendTag("TMOS");
            if (m.extTofOnline)   appendTag("ToF");
            if (m.extIrUnitOnline)appendTag("IR");
            if (m.extUvI2cOnline) appendTag(m.uvModel == UvSensorModel::LTR390_I2C ? "LTR390" : "VEML");
        }
        _canvas.setTextColor(hasExt ? rgb(251, 191, 36) : rgb(130, 144, 164));
        _canvas.setCursor(90, 68);
        _canvas.print(extBuf);

        // Row 5: Automatically enabled scan sources pills
        _canvas.drawFastHLine(6, 83, 228, rgb(24, 34, 48));
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(6, 90);
        _canvas.print("Sorgenti:");

        int px = 64;
        for (uint8_t d = 1; d < static_cast<uint8_t>(SignalDomain::COUNT); ++d) {
            SignalDomain dom = static_cast<SignalDomain>(d);
            if (!_sensors.isDomainScannable(dom)) continue;
            const char* nm = domainShortName(dom);
            int w = static_cast<int>(strlen(nm)) * 6 + 8;
            if (px + w > 236) break;
            _canvas.fillRoundRect(px, 88, w, 12, 2, domainColor(dom));
            _canvas.setTextColor(rgb(8, 10, 15));
            _canvas.setCursor(px + 4, 90);
            _canvas.print(nm);
            px += w + 4;
        }

        // Progress bar & footer
        uint32_t elapsed = millis() - startMs;
        int progW = constrain(static_cast<int>((elapsed * 228) / durationMs), 8, 228);
        _canvas.fillRect(6, 108, 228, 3, rgb(20, 28, 40));
        _canvas.fillRect(6, 108, progW, 3, rgb(56, 189, 248));

        _canvas.fillRect(0, 122, 240, 13, rgb(10, 14, 20));
        _canvas.setTextColor(rgb(120, 136, 156));
        _canvas.setCursor(6, 125);
        _canvas.print("TAB: Schede   H: Guida Comandi");

        _canvas.pushSprite(0, 0);
        delay(20);
    }
}

void MinimalUI::toggleModuleItem(int idx) {
    ModuleConfig& m = _sensors.modules();
    switch (idx) {
        case 0: { // Cycle Rear Cap: NONE -> CAP_CC1101 -> CAP_LORA1262
            uint8_t next = (static_cast<uint8_t>(m.rearCap) + 1) % 3;
            _sensors.setRearCap(static_cast<RearCapMode>(next), true);
            const char* cMsg = (m.rearCap == RearCapMode::CAP_CC1101_U219)   ? "Cap: CC1101 + NFC" :
                               (m.rearCap == RearCapMode::CAP_LORA1262_U214) ? "Cap: SX1262 + GNSS" :
                                                                               "Cap: Disattivato";
            showToast(cMsg, rgb(56, 189, 248));
            break;
        }
        case 1:
            m.wifi24gEnabled = !m.wifi24gEnabled;
            _sensors.syncActiveDomain();
            showToast(m.wifi24gEnabled ? "Wi-Fi 2.4G: ATTIVO" : "Wi-Fi 2.4G: SPENTO", rgb(52, 211, 153));
            break;
        case 2:
            m.ble24gEnabled = !m.ble24gEnabled;
            _sensors.syncActiveDomain();
            showToast(m.ble24gEnabled ? "BLE 5.0: ATTIVO" : "BLE 5.0: SPENTO", rgb(52, 211, 153));
            break;
        case 3:
            if (m.imuOnline) m.imuCompassEnabled = !m.imuCompassEnabled;
            showToast(m.imuCompassEnabled ? "Bussola IMU: ATTIVA" : "Bussola IMU: SPENTA", rgb(96, 165, 250));
            break;
        case 4:
            if (m.rearCapOnline) {
                m.subGhzEnabled = !m.subGhzEnabled;
                _sensors.syncActiveDomain();
                showToast(m.subGhzEnabled ? "Sub-GHz: ATTIVO" : "Sub-GHz: SPENTO", rgb(56, 189, 248));
            } else {
                showToast("Cap Sub-GHz non rilevato", rgb(248, 113, 113));
            }
            break;
        case 5:
            if (m.nfcOnline) {
                m.nfc13mEnabled = !m.nfc13mEnabled;
                _sensors.syncActiveDomain();
                showToast(m.nfc13mEnabled ? "NFC 13.56M: ATTIVO" : "NFC 13.56M: SPENTO", rgb(45, 212, 191));
            } else {
                showToast("Chip NFC non rilevato", rgb(248, 113, 113));
            }
            break;
        case 6:
            if (m.rearCap == RearCapMode::CAP_LORA1262_U214) {
                m.gnssEnabled = !m.gnssEnabled;
                _sensors.syncActiveDomain();
                showToast(m.gnssEnabled ? "GNSS L1: ATTIVO" : "GNSS L1: SPENTO", rgb(96, 165, 250));
            } else {
                showToast("Richiede Cap LoRa-1262", rgb(248, 113, 113));
            }
            break;
        case 7:
            if (m.rearCap == RearCapMode::CAP_LORA1262_U214) {
                showToast("UART1 in uso dal GNSS", rgb(251, 191, 36));
            } else {
                m.extMw24gEnabled = !m.extMw24gEnabled;
                _sensors.reconfigureGrovePins();
                _sensors.syncActiveDomain();
                showToast(m.extMw24gEnabled ? "Radar 24G: ATTIVO" : "Radar 24G: SPENTO", rgb(163, 230, 53));
            }
            break;
        case 8:
            m.extIrRxEnabled = !m.extIrRxEnabled;
            _sensors.reconfigureGrovePins();
            _sensors.syncActiveDomain();
            showToast(m.extIrRxEnabled ? "Infrarosso RX: ATTIVO" : "Infrarosso RX: SPENTO", rgb(251, 146, 60));
            break;
        case 9:
            m.irBeaconTxEnabled = !m.irBeaconTxEnabled;
            showToast(m.irBeaconTxEnabled ? "Beacon IR 38kHz: ON" : "Beacon IR 38kHz: OFF", rgb(251, 146, 60));
            break;
        case 10:
            if (m.extUvI2cOnline) {
                m.extUvEnabled = !m.extUvEnabled;
                m.extUvAnalogEnabled = false;
            } else {
                // Toggle manual analog GUVA-S12SD on G1 when no I2C UV sensor is attached
                m.extUvAnalogEnabled = !m.extUvAnalogEnabled;
                m.extUvEnabled       = m.extUvAnalogEnabled;
                m.uvModel            = m.extUvAnalogEnabled ? UvSensorModel::GUVA_ANALOG : UvSensorModel::NONE;
            }
            _sensors.reconfigureGrovePins();
            _sensors.syncActiveDomain();
            showToast(m.extUvEnabled ? "Sensore UV: ATTIVO" : "Sensore UV: SPENTO", rgb(192, 132, 252));
            break;
        case 11:
            m.audioClickEnabled = !m.audioClickEnabled;
            showToast(m.audioClickEnabled ? "Audio Sonar: ATTIVO" : "Audio Sonar: MUTO", rgb(226, 232, 240));
            break;
        default: break;
    }
}

void MinimalUI::adjustBandItem(int dir) {
    FilterConfig& f = _sensors.filters();
    const ModuleConfig& m = _sensors.modules();
    switch (_bandCursor) {
        case 0: // Active scannable domain filter
            _sensors.cycleDomainFilter(dir);
            break;
        case 1: // Sub-GHz preset (315 / 433.92 / 868.35 / 915.0)
            if (m.rearCapOnline) {
                _sensors.cycleSubGhzPreset(dir);
            } else {
                showToast("Inserire Cap Sub-GHz", rgb(248, 113, 113));
            }
            break;
        case 2: // Fine Sub-GHz frequency step
            if (m.rearCapOnline) {
                SignalDomain prev = f.activeDomain;
                f.activeDomain = SignalDomain::SUB_GHZ;
                _sensors.stepFrequency(dir);
                f.activeDomain = prev;
            } else {
                _sensors.stepFrequency(dir);
            }
            break;
        case 3: { // 2.4GHz Wi-Fi channel filter (0=ALL, 1..14)
            int ch = static_cast<int>(f.wifiChannelFilter) + dir;
            if (ch < 0) ch = 14;
            if (ch > 14) ch = 0;
            f.wifiChannelFilter = static_cast<uint8_t>(ch);
            break;
        }
        case 4: // Sensitivity threshold (-105 .. -45 dBm)
            f.rssiThresholdDbm = static_cast<int8_t>(constrain(f.rssiThresholdDbm + dir * 3, -105, -45));
            break;
        case 5: // Path-loss environment exponent n (1.8 .. 3.8)
            f.pathLossExponent = constrain(f.pathLossExponent + dir * 0.2f, 1.8f, 3.8f);
            break;
        default: break;
    }
}

void MinimalUI::handleKeyboard() {
    if (!M5Cardputer.Keyboard.isChange() || !M5Cardputer.Keyboard.isPressed()) return;
    auto st = M5Cardputer.Keyboard.keysState();

    bool upPressed    = false;
    bool downPressed  = false;
    bool leftPressed  = false;
    bool rightPressed = false;
    bool spaceHandled = false;

    for (char c : st.word) {
        if (c == 'h' || c == 'H' || c == '?') {
            _helpOpen = !_helpOpen;
            return;
        }
        if (_helpOpen && (c == '`' || c == 27)) {
            _helpOpen = false;
            return;
        }
    }

    // Interactive scrolling inside the 'H' Command Guide overlay
    if (_helpOpen) {
        if (st.del || st.enter || st.tab) {
            _helpOpen = false;
            return;
        }
        for (char c : st.word) {
            if (c == ';') upPressed = true;
            else if (c == '.') downPressed = true;
            else if (c == ',' || c == '[' || c == '-') leftPressed = true;
            else if (c == '/' || c == ']' || c == '=' || c == '+' || c == ' ') rightPressed = true;
        }
        constexpr int MAX_HELP_SCROLL = 9; // 15 rows - 6 visible = 9
        if (upPressed && _helpScroll > 0) --_helpScroll;
        if (downPressed && _helpScroll < MAX_HELP_SCROLL) ++_helpScroll;
        if (leftPressed)  _helpScroll = (_helpScroll > 5) ? (_helpScroll - 5) : 0;
        if (rightPressed || st.space) {
            _helpScroll = (_helpScroll >= MAX_HELP_SCROLL) ? 0 : min(MAX_HELP_SCROLL, _helpScroll + 5);
        }
        return;
    }

    // Global TAB navigation across the 4 main views
    if (st.tab) {
        _page = static_cast<UIPage>((static_cast<uint8_t>(_page) + 1) % 4);
        return;
    }

    for (char c : st.word) {
        switch (c) {
            case '1': _page = UIPage::SPATIAL_RADAR; break;
            case '2': _page = UIPage::SPECTRUM_BAND; break;
            case '3': _page = UIPage::MODULE_MATRIX; break;
            case '4': _page = UIPage::SOURCE_LIST;   break;

            case 'b': case 'B': {
                _sensors.cycleDomainFilter(+1);
                char msg[28];
                snprintf(msg, sizeof(msg), "Banda: %s", domainShortName(_sensors.filters().activeDomain));
                showToast(msg, domainColor(_sensors.filters().activeDomain));
                break;
            }
            case 'p': case 'P': {
                if (_sensors.modules().rearCapOnline) {
                    _sensors.cycleSubGhzPreset(+1);
                    char msg[28];
                    snprintf(msg, sizeof(msg), "Preset: %.2f MHz", _sensors.filters().subGhzFreqMHz);
                    showToast(msg, rgb(56, 189, 248));
                } else {
                    showToast("Nessun Cap Sub-GHz", rgb(248, 113, 113));
                }
                break;
            }
            case 'r': case 'R': {
                _sensors.cycleRadarRange();
                char rng[10], msg[28];
                formatDistance(_sensors.filters().radarMaxRangeM, rng, sizeof(rng));
                snprintf(msg, sizeof(msg), "Portata Radar: %s", rng);
                showToast(msg, rgb(56, 189, 248));
                break;
            }
            case 's': case 'S': {
                bool paused = !_sensors.modules().scanPaused;
                _sensors.modules().scanPaused = paused;
                showToast(paused ? "Scansione: IN PAUSA" : "Scansione: ATTIVA",
                          paused ? rgb(251, 191, 36) : rgb(52, 211, 153));
                break;
            }
            case 'z': case 'Z':
                _sensors.zeroHeading();
                showToast("Azimut bussola: 0 deg", rgb(96, 165, 250));
                break;
            case 'm': case 'M': {
                bool on = !_sensors.modules().audioClickEnabled;
                _sensors.modules().audioClickEnabled = on;
                showToast(on ? "Audio Sonar: ON" : "Audio Sonar: OFF", rgb(226, 232, 240));
                break;
            }
            case 'a': case 'A': {
                showToast("Rilevamento sensori...", rgb(56, 189, 248), 600);
                render(millis());
                _sensors.autoDetectHardware();
                char msg[32];
                snprintf(msg, sizeof(msg), "Rilevati %u mod (%u bande)",
                         _sensors.countDetectedModules(), _sensors.countScannableDomains());
                showToast(msg, rgb(52, 211, 153), 1600);
                break;
            }
            case 'c': case 'C':
                _sensors.clearSources();
                memset(_peakBins, 0, sizeof(_peakBins));
                _selectedSrcIdx = 0;
                showToast("Storico segnali pulito", rgb(148, 163, 184));
                break;
            case '`':
                if (_sensors.filters().activeDomain != SignalDomain::ALL) {
                    _sensors.filters().activeDomain = SignalDomain::ALL;
                    showToast("Filtro: TUTTE LE BANDE", rgb(226, 232, 240));
                }
                break;

            case ';': upPressed    = true; break; // Cardputer Up arrow
            case '.': downPressed  = true; break; // Cardputer Down arrow
            case ',': case '[': case '-': leftPressed  = true; break;
            case '/': case ']': case '=': case '+': rightPressed = true; break;
            case ' ': spaceHandled = true; break;
            default: break;
        }
    }

    bool spaceTrig = st.space || spaceHandled;

    if (_page == UIPage::SPATIAL_RADAR) {
        if (upPressed && _selectedSrcIdx > 0) --_selectedSrcIdx;
        if (downPressed) ++_selectedSrcIdx;
        if (leftPressed)  _sensors.stepFrequency(-1);
        if (rightPressed) _sensors.stepFrequency(+1);
        if (st.enter || spaceTrig) {
            _sensors.cycleRadarRange();
            char rng[10], msg[28];
            formatDistance(_sensors.filters().radarMaxRangeM, rng, sizeof(rng));
            snprintf(msg, sizeof(msg), "Portata Radar: %s", rng);
            showToast(msg, rgb(56, 189, 248));
        }
    } else if (_page == UIPage::SOURCE_LIST) {
        if (upPressed && _selectedSrcIdx > 0) --_selectedSrcIdx;
        if (downPressed) ++_selectedSrcIdx;
        if (leftPressed)  _sensors.cycleDomainFilter(-1);
        if (rightPressed) _sensors.cycleDomainFilter(+1);
        if (st.enter || spaceTrig) {
            _page = UIPage::SPATIAL_RADAR;
        }
    } else if (_page == UIPage::SPECTRUM_BAND) {
        if (upPressed)    _bandCursor = (_bandCursor + 5) % 6;
        if (downPressed)  _bandCursor = (_bandCursor + 1) % 6;
        if (leftPressed)  adjustBandItem(-1);
        if (rightPressed) adjustBandItem(+1);
        if (st.enter || spaceTrig) {
            _sensors.filters().subGhzSweepMode = !_sensors.filters().subGhzSweepMode;
            showToast(_sensors.filters().subGhzSweepMode ? "Analisi: SWEEP ATTIVO" : "Analisi: FREQ FISSA",
                      rgb(56, 189, 248));
        }
    } else if (_page == UIPage::MODULE_MATRIX) {
        constexpr int TOTAL_MODS = 12;
        if (upPressed)   _moduleCursor = (_moduleCursor + TOTAL_MODS - 1) % TOTAL_MODS;
        if (downPressed) _moduleCursor = (_moduleCursor + 1) % TOTAL_MODS;
        if (st.enter || spaceTrig || leftPressed || rightPressed) {
            toggleModuleItem(_moduleCursor);
        }
    }
}

void MinimalUI::drawTopBar(uint32_t nowMs) {
    const auto& filt = _sensors.filters();
    const auto& mods = _sensors.modules();
    const auto& env  = _sensors.environment();

    _canvas.fillRect(0, 0, 240, 14, rgb(10, 14, 21));

    // Active Band Pill (x: 2..39)
    uint16_t domCol = domainColor(filt.activeDomain);
    const char* domTxt = domainShortName(filt.activeDomain);
    int pillW = max(34, static_cast<int>(strlen(domTxt)) * 6 + 6);
    _canvas.fillRoundRect(2, 2, pillW, 10, 2, domCol);
    _canvas.setTextColor(rgb(8, 10, 15));
    _canvas.setTextSize(1);
    int txtX = 2 + (pillW - static_cast<int>(strlen(domTxt)) * 6) / 2;
    _canvas.setCursor(txtX, 3);
    _canvas.print(domTxt);

    // Live / Hold indicator + Environment profile
    int envX = pillW + 6;
    if (mods.scanPaused) {
        _canvas.fillRoundRect(envX, 2, 36, 10, 2, rgb(251, 191, 36));
        _canvas.setTextColor(rgb(10, 14, 20));
        _canvas.setCursor(envX + 3, 3);
        _canvas.print("PAUSA");
    } else {
        uint16_t pulseCol = ((nowMs / 500) % 2 == 0) ? rgb(52, 211, 153) : rgb(24, 110, 80);
        _canvas.fillCircle(envX + 2, 7, 2, pulseCol);
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(envX + 7, 3);
        _canvas.print(envProfileName(env.profile));
    }

    // Connected Cap Badge
    const char* capStr = "BASE";
    uint16_t capCol    = rgb(100, 116, 139);
    if (mods.rearCap == RearCapMode::CAP_CC1101_U219) {
        capStr = "CC1101";
        capCol = (mods.rearCapOnline || mods.nfcOnline) ? rgb(56, 189, 248) : rgb(248, 113, 113);
    } else if (mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        capStr = "SX1262";
        capCol = mods.rearCapOnline ? rgb(52, 211, 153) : rgb(248, 113, 113);
    }
    _canvas.setTextColor(capCol);
    _canvas.setCursor(104, 3);
    _canvas.print(capStr);

    // Audio Sonar indicator
    if (mods.audioClickEnabled) {
        _canvas.setTextColor(rgb(251, 191, 36));
        _canvas.setCursor(144, 3);
        _canvas.print("SND");
    }

    // BMI270 Heading
    char hdgBuf[8];
    snprintf(hdgBuf, sizeof(hdgBuf), "%03d", static_cast<int>(env.headingDeg));
    _canvas.setTextColor(rgb(148, 163, 184));
    _canvas.setCursor(166, 3);
    _canvas.print(hdgBuf);
    _canvas.drawCircle(186, 4, 1, rgb(148, 163, 184));

    // Battery percentage + icon
    char batBuf[6];
    snprintf(batBuf, sizeof(batBuf), "%u%%", env.batteryPct);
    _canvas.setTextColor(rgb(148, 163, 184));
    _canvas.setCursor(env.batteryPct >= 100 ? 191 : 196, 3);
    _canvas.print(batBuf);

    _canvas.drawRect(221, 3, 15, 8, rgb(110, 124, 142));
    _canvas.fillRect(236, 5, 2, 4, rgb(110, 124, 142));
    int fillW = (env.batteryPct * 11) / 100;
    uint16_t batCol = (env.batteryPct > 20) ? rgb(52, 211, 153) : rgb(248, 113, 113);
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

    uint16_t accent = domainColor(_sensors.filters().activeDomain);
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

    // Persistent '?H' Help shortcut badge on top-right of Tab Bar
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
    const auto& filt = _sensors.filters();
    const auto& env  = _sensors.environment();
    const auto& mods = _sensors.modules();

    const SignalSource* list[SensorManager::MAX_SOURCES];
    size_t count = _sensors.getFilteredSources(list, SensorManager::MAX_SOURCES);
    if (_selectedSrcIdx >= static_cast<int>(count)) {
        _selectedSrcIdx = (count > 0) ? static_cast<int>(count) - 1 : 0;
    }

    // --- LEFT PANE: 2D Spatial Polar Map (x: 0..113, y: 27..122) ---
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

    // North reference dot on outer ring
    float northAngle = -env.headingDeg * DEG_TO_RAD;
    int nx = CX + static_cast<int>(sinf(northAngle) * (R + 3));
    int ny = CY - static_cast<int>(cosf(northAngle) * (R + 3));
    _canvas.fillCircle(nx, ny, 2, rgb(96, 165, 250));

    // Observer center node
    _canvas.fillCircle(CX, CY, 2, rgb(235, 242, 250));

    // Source count top-left & Radar scale bottom-left
    char cntTag[10];
    snprintf(cntTag, sizeof(cntTag), "%u sig", static_cast<unsigned>(count));
    _canvas.setTextColor(rgb(100, 116, 139));
    _canvas.setCursor(4, 29);
    _canvas.print(cntTag);

    char rngLbl[12];
    formatDistance(filt.radarMaxRangeM, rngLbl, sizeof(rngLbl));
    _canvas.setTextColor(rgb(125, 211, 252));
    _canvas.setCursor(4, 113);
    _canvas.print(rngLbl);

    for (size_t i = 0; i < count; ++i) {
        const SignalSource* s = list[i];
        float relDeg = s->bearingDeg - env.headingDeg;
        float rad    = relDeg * DEG_TO_RAD;
        float normR  = constrain(s->distanceM / filt.radarMaxRangeM, 0.08f, 0.96f);
        int sx = CX + static_cast<int>(roundf(sinf(rad) * normR * R));
        int sy = CY - static_cast<int>(roundf(cosf(rad) * normR * R));

        uint16_t col = domainColor(s->domain);
        bool isSel = (static_cast<int>(i) == _selectedSrcIdx);

        if (isSel) {
            _canvas.drawLine(CX, CY, sx, sy, rgb(42, 60, 84));
            int pulse = ((nowMs / 280) % 2 == 0) ? 5 : 6;
            _canvas.drawCircle(sx, sy, pulse, col);
            _canvas.fillCircle(sx, sy, 3, rgb(248, 250, 252));
        } else {
            _canvas.fillCircle(sx, sy, 2, col);
        }
    }

    _canvas.drawFastVLine(115, 27, 96, rgb(26, 36, 50));

    // --- RIGHT PANE: Target Telemetry Inspector (x: 119..237, y: 29..120) ---
    if (count > 0 && list[_selectedSrcIdx]) {
        const SignalSource* sel = list[_selectedSrcIdx];
        uint16_t col = domainColor(sel->domain);

        _canvas.setTextColor(col);
        _canvas.setCursor(120, 30);
        _canvas.print(domainShortName(sel->domain));

        char idxBuf[16];
        snprintf(idxBuf, sizeof(idxBuf), "#%d/%u", _selectedSrcIdx + 1, static_cast<unsigned>(count));
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(196, 30);
        _canvas.print(idxBuf);

        // Prominent metric distance
        char distBuf[12];
        formatDistance(sel->distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(rgb(245, 248, 252));
        _canvas.setTextSize(2);
        _canvas.setCursor(120, 41);
        _canvas.print(distBuf);
        _canvas.setTextSize(1);

        // Friendly direction text ("FRONTE", "SX 24", "DX 35", "RETRO")
        char dirBuf[12];
        formatRelativeBearing(sel->bearingDeg - env.headingDeg, dirBuf, sizeof(dirBuf));
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(192, 46);
        _canvas.print(dirBuf);

        // Emitter Name
        _canvas.setTextColor(rgb(220, 230, 242));
        _canvas.setCursor(120, 61);
        _canvas.print(sel->label);

        // Band + Live Metric on one clean line
        char lineBuf[24];
        if (sel->domain == SignalDomain::ULTRAVIOLET) {
            snprintf(lineBuf, sizeof(lineBuf), "%s UVI %.1f", sel->bandText, sel->rawMetric);
        } else if (sel->domain == SignalDomain::MW_24G) {
            snprintf(lineBuf, sizeof(lineBuf), "%s %.0f%%", sel->bandText, sel->rawMetric);
        } else {
            snprintf(lineBuf, sizeof(lineBuf), "%s %.0fdBm", sel->bandText, sel->strengthDbm);
        }
        _canvas.setTextColor(rgb(138, 154, 174));
        _canvas.setCursor(120, 73);
        _canvas.print(lineBuf);

        // Signal intensity bar
        _canvas.fillRect(120, 85, 114, 3, rgb(22, 30, 42));
        int barW = constrain(static_cast<int>((sel->strengthDbm + 100.0f) * 1.75f), 4, 114);
        _canvas.fillRect(120, 85, barW, 3, col);
    } else {
        _canvas.setTextColor(mods.scanPaused ? rgb(251, 191, 36) : rgb(180, 194, 212));
        _canvas.setCursor(120, 36);
        _canvas.print(mods.scanPaused ? "SCANSIONE PAUSA" : "SCANSIONE ATTIVA");

        char sub1[22];
        snprintf(sub1, sizeof(sub1), "Soglia: %d dBm", filt.rssiThresholdDbm);
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(120, 50);
        _canvas.print(sub1);

        char sub2[22];
        snprintf(sub2, sizeof(sub2), "Bande attive: %u", _sensors.countScannableDomains());
        _canvas.setCursor(120, 62);
        _canvas.print(sub2);

        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(120, 76);
        _canvas.print("Premi H: Guida");
    }

    // Live 32-bin mini spectrum strip at bottom-right (y: 93..119)
    _canvas.drawFastHLine(120, 119, 98, rgb(28, 38, 52));
    uint16_t spCol = domainColor(filt.activeDomain);
    for (int i = 0; i < 32; ++i) {
        int h = (env.spectrumBins[i] * 24) / 100;
        if (h > 0) {
            _canvas.fillRect(120 + i * 3, 119 - h, 2, h, spCol);
        }
    }

    drawBottomHint(";/. Sel  , / Sint.  B Banda  R Zoom");
}

void MinimalUI::drawSpectrumPage(uint32_t /*nowMs*/) {
    const auto& filt = _sensors.filters();
    const auto& mods = _sensors.modules();
    const auto& env  = _sensors.environment();
    uint16_t accent  = domainColor(filt.activeDomain);

    // Upper Half: 32-bin Spectrum Analyzer Box (y: 29..70)
    _canvas.fillRoundRect(4, 29, 232, 41, 3, rgb(12, 17, 24));
    _canvas.drawRoundRect(4, 29, 232, 41, 3, rgb(26, 36, 50));

    // Micro header inside spectrum box
    _canvas.setTextColor(rgb(120, 136, 156));
    _canvas.setCursor(8, 31);
    if (mods.rearCapOnline && (filt.activeDomain == SignalDomain::SUB_GHZ || filt.activeDomain == SignalDomain::ALL)) {
        char spHdr[26];
        snprintf(spHdr, sizeof(spHdr), "Sub-GHz %.2f MHz", filt.subGhzFreqMHz);
        _canvas.print(spHdr);
        _canvas.setTextColor(filt.subGhzSweepMode ? rgb(52, 211, 153) : rgb(251, 191, 36));
        _canvas.setCursor(192, 31);
        _canvas.print(filt.subGhzSweepMode ? "SWEEP" : "FISSO");
    } else {
        _canvas.print("Spettro 2.4 GHz (CH 1-14)");
        char flBuf[12];
        snprintf(flBuf, sizeof(flBuf), "%.0fdBm", env.noiseFloorDbm);
        _canvas.setCursor(194, 31);
        _canvas.print(flBuf);
    }

    for (int i = 0; i < 32; ++i) {
        uint8_t val = env.spectrumBins[i];
        if (val > _peakBins[i]) _peakBins[i] = val;
        else if (_peakBins[i] > 1) --_peakBins[i];

        int bh = (val * 27) / 100;
        int ph = (_peakBins[i] * 27) / 100;
        int bx = 10 + i * 7;
        if (bh > 0) _canvas.fillRect(bx, 68 - bh, 5, bh, accent);
        if (ph > 0) _canvas.drawFastHLine(bx, 68 - ph, 5, rgb(226, 232, 240));
    }

    // Lower Half: 6 Filter Parameters (2 cols x 3 rows, y: 72..120)
    char v0[12], v1[12], v2[12], v3[12], v4[12], v5[12];
    snprintf(v0, sizeof(v0), "%s", domainShortName(filt.activeDomain));
    const char* pNames[] = {"315.0M", "433.9M", "868.4M", "915.0M"};
    if (mods.rearCapOnline) {
        snprintf(v1, sizeof(v1), "%s", pNames[static_cast<int>(filt.subGhzPreset) % 4]);
        snprintf(v2, sizeof(v2), "%.2fM", filt.subGhzFreqMHz);
    } else {
        snprintf(v1, sizeof(v1), "ASSENTE");
        snprintf(v2, sizeof(v2), "ASSENTE");
    }
    if (filt.wifiChannelFilter == 0) snprintf(v3, sizeof(v3), "TUTTI");
    else snprintf(v3, sizeof(v3), "CH %u", filt.wifiChannelFilter);
    snprintf(v4, sizeof(v4), "%ddBm", filt.rssiThresholdDbm);
    snprintf(v5, sizeof(v5), "n=%.1f", filt.pathLossExponent);

    const char* labels[6] = {"BANDA", "PRESET", "SINT.", "CAN.2.4", "SOGLIA", "PERDITA"};
    const char* vals[6]   = {v0, v1, v2, v3, v4, v5};

    for (int i = 0; i < 6; ++i) {
        int col = i % 2;
        int row = i / 2;
        int x = 4 + col * 118;
        int y = 73 + row * 16;
        bool sel = (_bandCursor == i);
        bool dimmed = ((i == 1 || i == 2) && !mods.rearCapOnline);

        if (sel) {
            _canvas.fillRoundRect(x, y, 114, 15, 2, rgb(22, 32, 46));
            _canvas.drawRoundRect(x, y, 114, 15, 2, accent);
        }
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(x + 4, y + 4);
        _canvas.print(labels[i]);

        uint16_t valCol = dimmed ? rgb(75, 88, 106) : (sel ? rgb(248, 250, 252) : accent);
        _canvas.setTextColor(valCol);
        _canvas.setCursor(x + 54, y + 4);
        _canvas.print(vals[i]);
    }

    drawBottomHint(";/. Voce  , / Regola  INVIO Sweep");
}

void MinimalUI::drawModulesPage(uint32_t /*nowMs*/) {
    const auto& m    = _sensors.modules();
    const auto& env  = _sensors.environment();

    struct Row {
        const char* name;
        const char* port;
        bool        enabled;
        bool        hwOnline;
        const char* statusText;
    };

    const char* capStatus = (m.rearCap == RearCapMode::CAP_CC1101_U219)   ? "CC1101+NFC" :
                            (m.rearCap == RearCapMode::CAP_LORA1262_U214) ? "SX1262+GPS" : "NESSUNO";

    char gnssRight[12];
    if (m.rearCap != RearCapMode::CAP_LORA1262_U214) {
        snprintf(gnssRight, sizeof(gnssRight), "ASSENTE");
    } else if (!m.gnssEnabled) {
        snprintf(gnssRight, sizeof(gnssRight), "SPENTO");
    } else if (m.gnssOnline) {
        snprintf(gnssRight, sizeof(gnssRight), "%u SAT", env.gnssSats);
    } else {
        snprintf(gnssRight, sizeof(gnssRight), "ATTESA");
    }

    const char* irRight = !m.extIrRxEnabled ? ((m.extTmosOnline || m.extTofOnline || m.extIrUnitOnline) ? "SPENTO" : "ASSENTE") :
                          (m.extTmosOnline ? "TMOS OK" :
                           m.extTofOnline  ? "ToF OK"  :
                           m.extIrUnitOnline ? "IR G1" : "MANUALE");

    const char* uvRight = !m.extUvEnabled ? (m.extUvI2cOnline ? "SPENTO" : "ASSENTE") :
                          (m.uvModel == UvSensorModel::LTR390_I2C   ? "LTR390" :
                           m.uvModel == UvSensorModel::VEML6075_I2C ? "VEML60" : "GUVA G1");

    constexpr int TOTAL = 12;
    Row rows[TOTAL] = {
        {"Slot Cap EXT",   "EXT 14P",  m.rearCap != RearCapMode::NONE, m.rearCapOnline || m.nfcOnline, capStatus},
        {"Wi-Fi 2.4 GHz",  "ESP32-S3", m.wifi24gEnabled,    true,            m.wifi24gEnabled ? "ATTIVO" : "SPENTO"},
        {"BLE 5.0 2.4G",   "ESP32-S3", m.ble24gEnabled,     true,            m.ble24gEnabled  ? "ATTIVO" : "SPENTO"},
        {"Bussola IMU",    "BMI270",   m.imuCompassEnabled, m.imuOnline,     !m.imuOnline ? "ASSENTE" : (m.imuCompassEnabled ? "ATTIVA" : "SPENTA")},
        {"Radio Sub-GHz",  "SPI G5",   m.subGhzEnabled,     m.rearCapOnline, !m.rearCapOnline ? "ASSENTE" : (m.subGhzEnabled ? "ATTIVO" : "SPENTO")},
        {"NFC 13.56 MHz",  "ST25 G6",  m.nfc13mEnabled,     m.nfcOnline,     !m.nfcOnline ? "ASSENTE" : (m.nfc13mEnabled ? "ATTIVO" : "SPENTO")},
        {"GNSS Satelliti", "UART G15", m.gnssEnabled,       m.gnssOnline,    gnssRight},
        {"Radar 24 GHz",   "LD2410",   m.extMw24gEnabled,   m.extMw24gOnline,!m.extMw24gEnabled ? (m.extMw24gOnline ? "SPENTO" : "ASSENTE") : (m.extMw24gOnline ? "ATTIVO" : "ASCOLTO")},
        {"Infrarosso RX",  "G1/I2C",   m.extIrRxEnabled,    m.extTmosOnline || m.extTofOnline || m.extIrUnitOnline, irRight},
        {"Beacon IR TX",   "LED G44",  m.irBeaconTxEnabled, true,            m.irBeaconTxEnabled ? "38k ON" : "SPENTO"},
        {"Sensore UV",     "I2C/G1",   m.extUvEnabled,      m.extUvI2cOnline || m.extUvAnalogEnabled, uvRight},
        {"Audio Sonar",    "ES8311",   m.audioClickEnabled, m.audioOnline,   m.audioClickEnabled ? "ATTIVO" : "MUTO"}
    };

    constexpr int VISIBLE = 6;
    int start = _moduleCursor - (VISIBLE / 2);
    if (start < 0) start = 0;
    if (start > TOTAL - VISIBLE) start = TOTAL - VISIBLE;

    for (int v = 0; v < VISIBLE; ++v) {
        int idx = start + v;
        int y = 29 + v * 15;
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
        if (idx == 0 && m.rearCap != RearCapMode::NONE) stCol = rgb(56, 189, 248);
        _canvas.setTextColor(stCol);
        int stW = static_cast<int>(strlen(rows[idx].statusText)) * 6;
        _canvas.setCursor(228 - stW, y + 3);
        _canvas.print(rows[idx].statusText);
    }

    // Minimalist scrollbar at x=236
    _canvas.drawFastVLine(236, 30, 88, rgb(24, 34, 48));
    int thumbH = max(14, (88 * VISIBLE) / TOTAL);
    int thumbY = 30 + ((88 - thumbH) * start) / (TOTAL - VISIBLE);
    _canvas.fillRect(235, thumbY, 3, thumbH, rgb(96, 165, 250));

    drawBottomHint(";/. Scorri  INVIO Cambia  A Rileva");
}

void MinimalUI::drawSourcesPage(uint32_t /*nowMs*/) {
    const SignalSource* list[SensorManager::MAX_SOURCES];
    size_t count = _sensors.getFilteredSources(list, SensorManager::MAX_SOURCES);
    if (_selectedSrcIdx >= static_cast<int>(count)) {
        _selectedSrcIdx = (count > 0) ? static_cast<int>(count) - 1 : 0;
    }

    if (count == 0) {
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(42, 60);
        _canvas.print("Nessuna sorgente rilevata");
        _canvas.setTextColor(rgb(96, 112, 132));
        _canvas.setCursor(36, 76);
        _canvas.print("Premi B per cambiare banda");
        drawBottomHint("B Banda  A Rileva HW  H Guida");
        return;
    }

    constexpr int VISIBLE = 6;
    int start = _selectedSrcIdx - (VISIBLE / 2);
    if (start < 0) start = 0;
    if (start > static_cast<int>(count) - VISIBLE) start = static_cast<int>(count) - VISIBLE;
    if (start < 0) start = 0;

    for (int v = 0; v < VISIBLE && (start + v) < static_cast<int>(count); ++v) {
        int idx = start + v;
        const SignalSource* s = list[idx];
        int y = 29 + v * 15;
        bool sel = (idx == _selectedSrcIdx);
        uint16_t col = domainColor(s->domain);

        if (sel) {
            _canvas.fillRoundRect(4, y, 228, 14, 2, rgb(18, 28, 42));
            _canvas.drawRoundRect(4, y, 228, 14, 2, col);
        }

        _canvas.fillCircle(10, y + 7, 2, col);

        // Truncate label cleanly to 13 chars so columns never collide
        char lbl[14];
        strncpy(lbl, s->label, 13);
        lbl[13] = '\0';
        _canvas.setTextColor(sel ? rgb(248, 250, 252) : rgb(206, 216, 228));
        _canvas.setCursor(16, y + 3);
        _canvas.print(lbl);

        char bnd[10];
        strncpy(bnd, s->bandText, 9);
        bnd[9] = '\0';
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(98, y + 3);
        _canvas.print(bnd);

        char dbBuf[8];
        snprintf(dbBuf, sizeof(dbBuf), "%.0fdB", s->strengthDbm);
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(156, y + 3);
        _canvas.print(dbBuf);

        char distBuf[10];
        formatDistance(s->distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(col);
        int dw = static_cast<int>(strlen(distBuf)) * 6;
        _canvas.setCursor(228 - dw, y + 3);
        _canvas.print(distBuf);
    }

    if (count > VISIBLE) {
        _canvas.drawFastVLine(236, 30, 88, rgb(24, 34, 48));
        int thumbH = max(14, static_cast<int>((88 * VISIBLE) / count));
        int thumbY = 30 + static_cast<int>(((88 - thumbH) * start) / (count - VISIBLE));
        _canvas.fillRect(235, thumbY, 3, thumbH, rgb(96, 165, 250));
    }

    drawBottomHint(";/. Scorri  INVIO Radar  C Pulisci");
}

void MinimalUI::drawHelpOverlay() {
    _canvas.fillSprite(rgb(8, 11, 17));

    // Top Header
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

    static const HelpEntry entries[15] = {
        {"TAB",     "Cambia scheda (1->2->3->4)", rgb(56, 189, 248)},
        {"1 2 3 4", "Accesso diretto 4 schede",   rgb(56, 189, 248)},
        {"H / ESC", "Apri o chiudi questa guida", rgb(56, 189, 248)},
        {"B",       "Cicla bande scansionabili",  rgb(52, 211, 153)},
        {"` (ESC)", "Torna a filtro TUTTE bande", rgb(52, 211, 153)},
        {"P",       "Preset Sub-GHz 315/433/868", rgb(52, 211, 153)},
        {", /",     "Sintonia fine / Regola val", rgb(251, 191, 36)},
        {"; .",     "Scorri su/giu liste e menu", rgb(251, 191, 36)},
        {"INVIO",   "Zoom / Sweep / Attiva voce", rgb(251, 191, 36)},
        {"SPAZIO",  "Azione rapida / Toggle ON",  rgb(251, 191, 36)},
        {"R",       "Scala Radar 2m/5m/15m/50m",  rgb(192, 132, 252)},
        {"S",       "Pausa / Riprendi scansione", rgb(192, 132, 252)},
        {"Z",       "Azzera azimut bussola IMU",  rgb(192, 132, 252)},
        {"M",       "Audio Sonar Geiger ON/OFF",  rgb(192, 132, 252)},
        {"A  /  C", "Rileva HW (A) / Pulisci(C)", rgb(45, 212, 191)}
    };

    constexpr int TOTAL   = 15;
    constexpr int VISIBLE = 6;
    int start = constrain(_helpScroll, 0, TOTAL - VISIBLE);

    for (int v = 0; v < VISIBLE; ++v) {
        int idx = start + v;
        int y   = 20 + v * 17;

        // Keycap pill
        _canvas.fillRoundRect(5, y, 56, 14, 2, rgb(18, 28, 42));
        _canvas.drawRoundRect(5, y, 56, 14, 2, entries[idx].col);
        _canvas.setTextColor(entries[idx].col);
        int kw = static_cast<int>(strlen(entries[idx].key)) * 6;
        _canvas.setCursor(5 + (56 - kw) / 2, y + 3);
        _canvas.print(entries[idx].key);

        // Command description
        _canvas.setTextColor(rgb(220, 230, 242));
        _canvas.setCursor(67, y + 3);
        _canvas.print(entries[idx].desc);
    }

    // Right scrollbar
    _canvas.drawFastVLine(236, 20, 100, rgb(24, 34, 48));
    int thumbH = (100 * VISIBLE) / TOTAL;
    int thumbY = 20 + ((100 - thumbH) * start) / (TOTAL - VISIBLE);
    _canvas.fillRect(235, thumbY, 3, thumbH, rgb(56, 189, 248));

    drawBottomHint(";/. Scorri   , / Pagina   H Chiudi");
    _canvas.pushSprite(0, 0);
}

void MinimalUI::render(uint32_t nowMs) {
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
