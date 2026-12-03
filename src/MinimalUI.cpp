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

struct ManualRow {
    const char* tag;  // Max 10 chars
    const char* text; // Max 27 chars (fits x=72..234 cleanly)
    uint8_t     tone; // 0=cyan, 1=emerald, 2=amber, 3=violet, 4=mint, 5=rose, 6=header
};

// Chapter 1: COMANDI (Global & Contextual Shortcuts)
const ManualRow kChapComandi[] = {
    {"GLOBALI",    "Tasti validi ovunque:",    6},
    {"TAB",        "Scorre le 4 viste princ.", 0},
    {"1 2 3 4",    "Salta a Radar/Spet/Mod/Li",0},
    {"H oppure ?", "Apre/chiude il manuale",   0},
    {"D",          "Salva report subito su SD",1},
    {"B / G0",     "Cicla solo bande attive",  1},
    {"` (ESC)",    "Chiude scheda o TUTTE",    1},
    {"L",          "Target Lock Homing ON/OFF",2},
    {"Q",          "Squelch Auto(NF+dB)/Man.", 1},
    {"W",          "Wi-Fi: Sniff+AP/Sniff/AP", 1},
    {"P",          "Preset 315/433/868/915M",  1},
    {"R",          "Portata Radar 2/5/15/50m", 3},
    {"S",          "Pausa / Riprendi scans.",  3},
    {"Z",          "Bussola 0d + Tara IMU 3D", 3},
    {"M",          "Audio Geiger/Sonar ON/OFF",3},
    {"A",          "Rileva HW/U002/SD + NFC",  4},
    {"C",          "Pulisci lista e picchi",   4},
    {"CONTESTO",   "Navigazione nelle viste:", 6},
    {";  e  .",    "Scorre su/giu (anche ten)",2},
    {",  e  /",    "Regola valore / sottopag.",2},
    {"INVIO",      "Apre Scheda Sorgente(1/4)",2}
};

// Chapter 2: ISPETTORE (Dedicated Source Card, Trend, Lobe & Homing)
const ManualRow kChapIspettore[] = {
    {"APERTURA",   "Da 1:RADAR o 4:LISTA:",    6},
    {";/. INVIO",  "Apre Scheda Sorgente",     0},
    {",  e  /",    "Cambia 3 sottopagine",     0},
    {";  e  .",    "Cambia sorgente live",     0},
    {"ESC / BKSP", "Torna a Radar o Lista",    0},
    {"1:IDENTITA", "Nome, MAC/Codice IR, Prot",6},
    {"Pkt & Rate", "Totale pacchetti e KB/s",  1},
    {"2:POTENZA",  "RSSI, Picco, Min e SNR",   6},
    {"Sparkline",  "24 barre: AVVIC./ALLONT.", 1},
    {"3:SPAZIO",   "Distanza, Azimut, Lobo 16",6},
    {"Lobo 22.5d", "Ruota 360d: media lineare",2},
    {"Lobo %",     "Stima anti-multipath",     2},
    {"Bussola 3D", "BMI270 compensato grav.:", 3},
    {"Inclinaz.",  "Preciso anche a 45-90 deg",3},
    {"LOCK [L]",   "Fissa Radar/Sonar su 1 ID",5},
    {"DUMP [D]",   "Esporta catalogo su SD",   4}
};

// Chapter 3: RF & FILTRI (Wi-Fi Sniffer, Squelch, Sub-GHz & Path-Loss)
const ManualRow kChapFiltri[] = {
    {"MODI WI-FI", "Motore 2.4 GHz + Coex BLE",6},
    {"SNIFF+AP",   "Sniffer + scan AP al boot",1},
    {"SNIFFER",    "100% passivo zero-TX",     1},
    {"SOLO AP",    "Scansione classica router",1},
    {"HOP 1-13",   "Salto rapido 65ms canali", 0},
    {"LOCK CH",    "Fissa 1 canale: RSSI 40Hz",0},
    {"SQUELCH",    "Filtro soglia rumore RF:", 6},
    {"NF (dBm)",   "Rumore fondo HW filtrato", 4},
    {"AUTO +dB",   "Soglia = NF + margine (Q)",1},
    {"Manuale",    "Taglio fisso -105..-45dBm",2},
    {"SUB-GHZ",    "Analisi 300-928 MHz:",     6},
    {"SWEEP",      "32 micro-canali +/-1.6MHz",0},
    {"FISSO",      "Ascolto fisso centrobanda",2},
    {"DISTANZA",   "Modello Log-Distance (n):",6},
    {"n = 2.0",    "Aria libera / esterno",    3},
    {"n = 2.7",    "Interno casa/ufficio std.",3},
    {"n = 3.3+",   "Muri spessi / ostacoli",   3}
};

// Chapter 4: MODULI & CAP (Official Hardware, Unit IR U002 & microSD)
const ManualRow kChapModuli[] = {
    {"MICROSD",    "SPI condiviso G12 FAT32:", 6},
    {"/AETHER..",  "Cartella /AETHER_LOGS/",   4},
    {"TIMELINE",   "CSV auto 12s + nuovi ev.", 1},
    {"SUMMARY",    "Report TXT+CSV leggibile", 1},
    {"Tasto D",    "Salva istantaneo su SD",   0},
    {"UNIT U002",  "M5 Unit IR 940nm Grove:",  6},
    {"G1 Bianco",  "RX 38kHz NEC/SIRC/RC5/Sam",2},
    {"G2 Giallo",  "TX LED 940nm + G44 int.",  2},
    {"CAP EXT14P", "Slot posteriore SPI/UART:",6},
    {"Cap U219",   "CC1101(G5) + NFC ST25(G6)",0},
    {"Cap U214",   "SX1262 LoRa + GNSS G15/13",1},
    {"AUDIO I2S",  "Condivisione ES8311:",     6},
    {"Mic vs Spk", "Sonar(M) sospende Mic",    5},
    {"ALTRI EXT",  "Grove G2/G1 o PORT.A:",    6},
    {"LD2410 24G", "Radar UART1 256k(no U214)",2},
    {"ToF / TMOS", "VL53 0x29, STHS 0x5A I2C", 2},
    {"Sensori UV", "LTR390 0x53, 0x10, GUVA",  3}
};

// Chapter 5: GLOSSARIO (Source Labels, IR Codes, SD & Domain Colors)
const ManualRow kChapGlossario[] = {
    {"SIGLE RF",   "Etichette sorgenti 2.4G:", 6},
    {"SMARTPH",    "Telefono in Probe Request",1},
    {"MOB STA",    "Mobile attivo (MAC rand.)",1},
    {"IOT/STA",    "Client Wi-Fi / nodo IoT",  1},
    {"HIDDEN",     "Access Point SSID occulto",2},
    {"VIDEO",      "Stream Wi-Fi >26 KB/s",    5},
    {"ESP-NOW",    "Link diretto Espressif",   0},
    {"DRONE",      "OUI DJI / Parrot / OpenID",2},
    {"AIRTAG",     "Tracker Apple FindMy BLE", 0},
    {"IR & SD",    "Infrarosso U002 & Log SD:",6},
    {"NEC/SIRC",   "Cod. hex telecomando U002",2},
    {"RC5 / SAM",  "Philips RC5 / Samsung IR", 2},
    {"SCADUTA",    "Sorgente salvata in SESS", 4},
    {"ULTRASUONI", "Portante MEMS 15.5-21kHz", 5},
    {"COLORI",     "Legenda 8 domini spettro:",6},
    {"Verde/Cian", "2.4G Smeraldo | SUBG Cian",1},
    {"Menta/Blu",  "NFC Menta | GNSS Azzurro", 4},
    {"Lime/Ambra", "24G Lime | IR Ambra",      2},
    {"Viola/Rosa", "UV Viola | ACUST Rosa",    3}
};

struct ManualChapter {
    const char*      tabTitle;
    const char*      fullTitle;
    const ManualRow* rows;
    int              count;
};

constexpr ManualChapter kManualChapters[5] = {
    {"COMANDI", "1/5 COMANDI",      kChapComandi,   static_cast<int>(sizeof(kChapComandi)   / sizeof(kChapComandi[0]))},
    {"SCHEDA",  "2/5 ISPETTORE",    kChapIspettore, static_cast<int>(sizeof(kChapIspettore) / sizeof(kChapIspettore[0]))},
    {"FILTRI",  "3/5 RF & FILTRI",  kChapFiltri,    static_cast<int>(sizeof(kChapFiltri)    / sizeof(kChapFiltri[0]))},
    {"MODULI",  "4/5 MODULI & CAP", kChapModuli,    static_cast<int>(sizeof(kChapModuli)    / sizeof(kChapModuli[0]))},
    {"GLOSS.",  "5/5 GLOSSARIO",    kChapGlossario, static_cast<int>(sizeof(kChapGlossario) / sizeof(kChapGlossario[0]))}
};

} // namespace

// ============================================================================
// MINIMAL UI IMPLEMENTATION
// ============================================================================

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
            showToast("Target Lock rimosso", rgb(148, 163, 184));
        } else {
            showToast("Nessuna sorgente da bloccare", rgb(248, 113, 113));
        }
        return;
    }
    const SignalSource& sel = _snapSources[_selectedSrcIdx];
    bool locked = _sensors.toggleTargetLock(sel.uid);
    if (locked) {
        char msg[32];
        char shortLbl[15];
        strncpy(shortLbl, sel.label, 14);
        shortLbl[14] = '\0';
        snprintf(msg, sizeof(msg), "LOCK: %s", shortLbl);
        showToast(msg, rgb(251, 191, 36), 1500);
    } else {
        showToast("Target Lock disattivato", rgb(148, 163, 184));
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
        case SignalDomain::SUB_GHZ:     return rgb(56, 189, 248);  // Cyan
        case SignalDomain::NFC_HF:      return rgb(45, 212, 191);  // Mint
        case SignalDomain::GNSS_L1:     return rgb(96, 165, 250);  // Sky Blue
        case SignalDomain::MW_2G4:      return rgb(52, 211, 153);  // Emerald
        case SignalDomain::MW_24G:      return rgb(163, 230, 53);  // Lime
        case SignalDomain::INFRARED:    return rgb(251, 146, 60);  // Amber
        case SignalDomain::ULTRAVIOLET: return rgb(192, 132, 252); // Violet
        case SignalDomain::ACOUSTIC:    return rgb(244, 114, 182); // Rose
        default:                        return rgb(226, 232, 240); // Platinum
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
        refreshSnapshot();

        if (M5Cardputer.Keyboard.isPressed() > 0 || M5Cardputer.BtnA.wasPressed()) {
            const auto& st = M5Cardputer.Keyboard.keysState();
            for (char c : st.word) {
                if (c == 'h' || c == 'H' || c == '?') _helpOpen = true;
            }
            break;
        }

        _canvas.fillSprite(rgb(8, 10, 15));

        _canvas.fillRect(0, 0, 240, 16, rgb(12, 18, 28));
        _canvas.drawFastHLine(0, 16, 240, rgb(36, 52, 74));
        _canvas.setTextColor(rgb(56, 189, 248));
        _canvas.setCursor(6, 4);
        _canvas.print("AETHER // ADV v2.3");
        _canvas.setTextColor(_snapMods.sdCardOnline ? rgb(52, 211, 153) : rgb(148, 163, 184));
        _canvas.setCursor(132, 4);
        if (_snapMods.sdCardOnline) {
            char sdBoot[20];
            snprintf(sdBoot, sizeof(sdBoot), "SD SESS_%04u", _snapEnv.sdSessionId);
            _canvas.print(sdBoot);
        } else {
            _canvas.print("AUTO-POST C0+C1");
        }

        _canvas.fillCircle(9, 26, 2, rgb(52, 211, 153));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(16, 22);
        _canvas.print("2.4G RF:");
        _canvas.setTextColor(rgb(52, 211, 153));
        _canvas.setCursor(78, 22);
        _canvas.print("Sniffer 802.11 + NimBLE");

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

        bool hasExt = _snapMods.extMw24gOnline || _snapMods.extIrUnitOnline ||
                      _snapMods.extTmosOnline  || _snapMods.extTofOnline    || _snapMods.extUvI2cOnline;
        _canvas.fillCircle(9, 65, 2, (hasExt || _snapMods.extIrRxEnabled) ? rgb(251, 191, 36) : rgb(100, 116, 139));
        _canvas.setTextColor(rgb(203, 213, 225));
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
        _canvas.setTextColor((hasExt || _snapMods.extIrRxEnabled) ? rgb(251, 191, 36) : rgb(130, 144, 164));
        _canvas.setCursor(78, 61);
        _canvas.print(extBuf);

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

        uint32_t elapsed = millis() - startMs;
        int progW = constrain(static_cast<int>((elapsed * 228) / durationMs), 8, 228);
        _canvas.fillRect(6, 106, 228, 3, rgb(20, 28, 40));
        _canvas.fillRect(6, 106, progW, 3, rgb(56, 189, 248));

        _canvas.fillRect(0, 122, 240, 13, rgb(10, 14, 20));
        _canvas.setTextColor(rgb(120, 136, 156));
        _canvas.setCursor(6, 125);
        _canvas.print("INVIO:Scheda  D:Salva SD  H:Manuale");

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
            showToast(!_snapMods.extIrRxEnabled ? "Unit IR U002 RX: ON" : "Unit IR U002 RX: OFF", rgb(251, 146, 60));
            break;
        case 10:
            _sensors.toggleModuleById(10);
            showToast(!_snapMods.irBeaconTxEnabled ? "Beacon IR G44+G2: ON" : "Beacon IR G44+G2: OFF", rgb(251, 146, 60));
            break;
        case 11:
            _sensors.toggleModuleById(11);
            showToast(!_snapMods.extUvEnabled ? "Sensore UV: ATTIVO" : "Sensore UV: SPENTO", rgb(192, 132, 252));
            break;
        case 12:
            _sensors.toggleModuleById(12);
            showToast(!_snapMods.audioClickEnabled ? "Audio Sonar: ATTIVO" : "Audio Sonar: MUTO", rgb(226, 232, 240));
            break;
        case 13:
            _sensors.toggleModuleById(13);
            showToast(!_snapMods.sdLoggingEnabled ? "Auto-Log SD: ATTIVO" : "Auto-Log SD: PAUSA", rgb(52, 211, 153));
            break;
        default: break;
    }
}

void MinimalUI::adjustBandItem(int dir) {
    refreshSnapshot();
    switch (_bandCursor) {
        case 0:
            _sensors.cycleDomainFilter(dir);
            break;
        case 1:
            _sensors.adjustSquelch(dir);
            break;
        case 2:
            _sensors.adjustWifiChannel(dir);
            break;
        case 3:
            _sensors.cycleWifiMode();
            break;
        case 4:
            if (_snapMods.rearCapOnline) {
                _sensors.cycleSubGhzPreset(dir);
            } else {
                showToast("Inserire Cap Sub-GHz", rgb(248, 113, 113));
            }
            break;
        case 5:
            if (_snapMods.rearCapOnline) {
                _sensors.stepFrequency(dir);
            } else {
                showToast("Inserire Cap Sub-GHz", rgb(248, 113, 113));
            }
            break;
        case 6:
            _sensors.adjustPathLoss(dir);
            break;
        case 7:
            _sensors.cycleRadarRange();
            break;
        default: break;
    }
}

void MinimalUI::handleKeyboard(uint32_t nowMs) {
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
        // Horizontal chapter switching via ',' / '/' or '1'..'5'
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

        int maxScroll = max(0, kManualChapters[_helpChapter].count - 7);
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
    if (charJust('l', 'L')) {
        toggleLockOnSelected();
        return;
    }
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
    if (charJust('d', 'D')) {
        _sensors.requestSdDumpNow();
        showToast("Salvataggio su microSD...", rgb(52, 211, 153), 1400);
        return;
    }
    if (charJust('a', 'A')) {
        _sensors.requestAutoDetect();
        showToast("Rilevamento HW, U002 e SD", rgb(56, 189, 248), 1500);
        return;
    }
    if (charJust('c', 'C') || backTrig) {
        _detailOpen  = false;
        _selectedUid = 0;
        _sensors.clearSources();
        memset(_peakBins, 0, sizeof(_peakBins));
        _selectedSrcIdx = 0;
        showToast("Lista live pulita (SD intatta)", rgb(148, 163, 184));
        return;
    }

    if (_detailOpen) return;

    // 5) Per-Tab Contextual Navigation
    if (_page == UIPage::SPATIAL_RADAR) {
        if (upTrig)    moveSourceSelection(-1);
        if (downTrig)  moveSourceSelection(+1);
        if (leftTrig)  _sensors.stepFrequency(-1);
        if (rightTrig) _sensors.stepFrequency(+1);
        if (enterTrig || spaceTrig) {
            refreshSnapshot();
            if (_snapCount > 0) {
                _detailOpen = true;
            } else {
                showToast("Nessuna sorgente attiva", rgb(148, 163, 184));
            }
        }
    } else if (_page == UIPage::SOURCE_LIST) {
        if (upTrig)    moveSourceSelection(-1);
        if (downTrig)  moveSourceSelection(+1);
        if (leftTrig)  _sensors.cycleDomainFilter(-1);
        if (rightTrig) _sensors.cycleDomainFilter(+1);
        if (enterTrig || spaceTrig) {
            refreshSnapshot();
            if (_snapCount > 0) {
                _detailOpen = true;
            } else {
                showToast("Nessuna sorgente in lista", rgb(148, 163, 184));
            }
        }
    } else if (_page == UIPage::SPECTRUM_BAND) {
        constexpr int TOTAL_PARAMS = 8;
        if (upTrig)    _bandCursor = (_bandCursor + TOTAL_PARAMS - 1) % TOTAL_PARAMS;
        if (downTrig)  _bandCursor = (_bandCursor + 1) % TOTAL_PARAMS;
        if (leftTrig)  adjustBandItem(-1);
        if (rightTrig) adjustBandItem(+1);
        if (enterTrig || spaceTrig) {
            if (_bandCursor == 0) {
                _sensors.cycleDomainFilter(+1);
            } else if (_bandCursor == 1) {
                _sensors.toggleAutoSquelch();
                refreshSnapshot();
                showToast(_snapFilt.autoSquelch ? "Squelch: AUTOMATICO" : "Squelch: MANUALE", rgb(52, 211, 153));
            } else if (_bandCursor == 3) {
                _sensors.cycleWifiMode();
                refreshSnapshot();
                showToast(wifiModeName(_snapMods.wifiMode), rgb(52, 211, 153));
            } else if (_bandCursor == 7) {
                _sensors.cycleRadarRange();
            } else {
                _sensors.toggleSubGhzSweep();
                refreshSnapshot();
                showToast(_snapFilt.subGhzSweepMode ? "Sub-GHz: SWEEP ATTIVO" : "Sub-GHz: FREQ FISSA",
                          rgb(56, 189, 248));
            }
        }
    } else if (_page == UIPage::MODULE_MATRIX) {
        constexpr int TOTAL_MODS = 14;
        if (upTrig)   _moduleCursor = (_moduleCursor + TOTAL_MODS - 1) % TOTAL_MODS;
        if (downTrig) _moduleCursor = (_moduleCursor + 1) % TOTAL_MODS;
        if (enterTrig || spaceTrig || leftTrig || rightTrig) {
            handleModuleToggle(_moduleCursor);
        }
    }
}

// ============================================================================
// SHARED UI BARS & POLAR WIDGETS
// ============================================================================

void MinimalUI::drawTopBar(uint32_t nowMs) {
    _canvas.fillRect(0, 0, 240, 14, rgb(10, 14, 21));

    uint16_t domCol    = domainColor(_snapFilt.activeDomain);
    const char* domTxt = domainShortName(_snapFilt.activeDomain);
    int pillW = max(34, static_cast<int>(strlen(domTxt)) * 6 + 6);
    _canvas.fillRoundRect(2, 2, pillW, 10, 2, domCol);
    _canvas.setTextColor(rgb(8, 10, 15));
    _canvas.setTextSize(1);
    int txtX = 2 + (pillW - static_cast<int>(strlen(domTxt)) * 6) / 2;
    _canvas.setCursor(txtX, 3);
    _canvas.print(domTxt);

    int envX = pillW + 4;
    if (_snapMods.scanPaused) {
        _canvas.fillRoundRect(envX, 2, 34, 10, 2, rgb(251, 191, 36));
        _canvas.setTextColor(rgb(10, 14, 20));
        _canvas.setCursor(envX + 2, 3);
        _canvas.print("PAUSA");
    } else {
        uint16_t pulseCol = ((nowMs / 450) % 2 == 0) ? rgb(52, 211, 153) : rgb(22, 101, 74);
        _canvas.fillCircle(envX + 2, 7, 2, pulseCol);
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(envX + 6, 3);
        _canvas.print(envProfileName(_snapEnv.profile));
    }

    // Cap or Sniffer badge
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
    _canvas.setCursor(100, 3);
    _canvas.print(capStr);

    // Target Lock ('LOCK') / microSD Logger ('SD OK' / 'SD*') / Sonar ('SND') / Auto-Squelch ('ASQ')
    if (_snapFilt.lockedSourceUid != 0) {
        _canvas.fillRoundRect(139, 2, 26, 10, 2, rgb(251, 191, 36));
        _canvas.setTextColor(rgb(10, 14, 20));
        _canvas.setCursor(141, 3);
        _canvas.print("LOCK");
    } else if (_snapMods.sdCardOnline && _snapMods.sdLoggingEnabled) {
        bool justWrote = (_snapEnv.sdLastWriteMs > 0 && nowMs >= _snapEnv.sdLastWriteMs &&
                          (nowMs - _snapEnv.sdLastWriteMs < 650u));
        if (justWrote) {
            _canvas.fillRoundRect(139, 2, 26, 10, 2, rgb(52, 211, 153));
            _canvas.setTextColor(rgb(8, 10, 15));
            _canvas.setCursor(143, 3);
            _canvas.print("SD*");
        } else {
            _canvas.setTextColor(rgb(52, 211, 153));
            _canvas.setCursor(137, 3);
            _canvas.print("SD OK");
        }
    } else if (_snapMods.audioClickEnabled) {
        _canvas.setTextColor(rgb(251, 191, 36));
        _canvas.setCursor(145, 3);
        _canvas.print("SND");
    } else if (_snapFilt.autoSquelch) {
        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(145, 3);
        _canvas.print("ASQ");
    }

    // 3D Heading
    char hdgBuf[8];
    snprintf(hdgBuf, sizeof(hdgBuf), "%03d", static_cast<int>(_snapEnv.headingDeg));
    _canvas.setTextColor(rgb(148, 163, 184));
    _canvas.setCursor(168, 3);
    _canvas.print(hdgBuf);
    _canvas.drawCircle(188, 4, 1, rgb(148, 163, 184));

    // Battery
    char batBuf[6];
    snprintf(batBuf, sizeof(batBuf), "%u%%", _snapEnv.batteryPct);
    _canvas.setTextColor(rgb(148, 163, 184));
    _canvas.setCursor(_snapEnv.batteryPct >= 100 ? 192 : 197, 3);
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

void MinimalUI::drawContextInfoStrip(const char* infoText, uint16_t accentCol) {
    _canvas.fillRoundRect(4, 109, 232, 12, 2, rgb(13, 20, 30));
    _canvas.fillRect(4, 109, 2, 12, accentCol);
    _canvas.setTextColor(rgb(176, 192, 212));
    _canvas.setCursor(9, 111);
    _canvas.print(infoText);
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

void MinimalUI::drawPolarLobeWidget(int cx, int cy, int radius,
                                    const SignalSource& src, uint32_t nowMs, bool showTargetDot) {
    float fovRad = 26.0f * DEG_TO_RAD;
    _canvas.drawLine(cx, cy, cx - static_cast<int>(sinf(fovRad) * radius),
                     cy - static_cast<int>(cosf(fovRad) * radius), rgb(18, 28, 40));
    _canvas.drawLine(cx, cy, cx + static_cast<int>(sinf(fovRad) * radius),
                     cy - static_cast<int>(cosf(fovRad) * radius), rgb(18, 28, 40));

    _canvas.drawCircle(cx, cy, radius / 3,       rgb(20, 30, 42));
    _canvas.drawCircle(cx, cy, (radius * 2) / 3, rgb(22, 33, 46));
    _canvas.drawCircle(cx, cy, radius,           rgb(36, 52, 70));

    _canvas.drawFastVLine(cx, cy - radius - 2, 4, rgb(56, 74, 96));
    _canvas.drawFastVLine(cx, cy + radius - 1, 4, rgb(34, 48, 66));
    _canvas.drawFastHLine(cx - radius - 2, cy, 4, rgb(34, 48, 66));
    _canvas.drawFastHLine(cx + radius - 1, cy, 4, rgb(34, 48, 66));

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
            _canvas.drawLine(cx, cy, lx, ly, rgb(24, 48, 68));
            if (prevX >= 0 && (k - prevK <= 2)) {
                _canvas.drawLine(prevX, prevY, lx, ly, rgb(45, 118, 160));
            }
            if (firstX < 0) { firstX = lx; firstY = ly; firstK = k; }
            prevX = lx; prevY = ly; prevK = k;
        }
        if (visited >= 14 && firstK == 0 && prevK == 15) {
            _canvas.drawLine(prevX, prevY, firstX, firstY, rgb(45, 118, 160));
        }
    }

    // Rotating North marker
    float northAngle = -_snapEnv.headingDeg * DEG_TO_RAD;
    int nx = cx + static_cast<int>(sinf(northAngle) * (radius + 3));
    int ny = cy - static_cast<int>(cosf(northAngle) * (radius + 3));
    _canvas.fillCircle(nx, ny, 2, rgb(96, 165, 250));

    // Observer center node
    _canvas.fillCircle(cx, cy, 2, rgb(235, 242, 250));

    if (showTargetDot) {
        uint16_t col = domainColor(src.domain);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && src.uid == _snapFilt.lockedSourceUid);
        float relRad  = (src.bearingDeg - _snapEnv.headingDeg) * DEG_TO_RAD;
        float normR   = constrain(src.distanceM / _snapFilt.radarMaxRangeM, 0.10f, 0.95f);
        int tx = cx + static_cast<int>(roundf(sinf(relRad) * normR * radius));
        int ty = cy - static_cast<int>(roundf(cosf(relRad) * normR * radius));
        _canvas.drawLine(cx, cy, tx, ty, isLocked ? rgb(251, 191, 36) : col);
        int pulse = ((nowMs / 280) % 2 == 0) ? 5 : 6;
        _canvas.drawCircle(tx, ty, pulse, isLocked ? rgb(251, 191, 36) : col);
        _canvas.fillCircle(tx, ty, 3, rgb(248, 250, 252));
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
        float relRad = (s.bearingDeg - _snapEnv.headingDeg) * DEG_TO_RAD;
        float normR  = constrain(s.distanceM / _snapFilt.radarMaxRangeM, 0.08f, 0.96f);
        int sx = CX + static_cast<int>(roundf(sinf(relRad) * normR * R));
        int sy = CY - static_cast<int>(roundf(cosf(relRad) * normR * R));

        uint16_t col  = domainColor(s.domain);
        bool isSel    = (static_cast<int>(i) == _selectedSrcIdx);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && s.uid == _snapFilt.lockedSourceUid);

        if (isSel) {
            _canvas.drawLine(CX, CY, sx, sy, isLocked ? rgb(180, 135, 28) : rgb(52, 76, 104));
            int pulse = ((nowMs / 280) % 2 == 0) ? 5 : 6;
            _canvas.drawCircle(sx, sy, pulse, isLocked ? rgb(251, 191, 36) : col);
            _canvas.fillCircle(sx, sy, 3, rgb(248, 250, 252));
        } else if (isLocked) {
            _canvas.drawRect(sx - 3, sy - 3, 7, 7, rgb(251, 191, 36));
            _canvas.fillCircle(sx, sy, 2, col);
        } else {
            _canvas.fillCircle(sx, sy, 2, col);
        }
    }

    _canvas.drawFastVLine(115, 27, 96, rgb(26, 36, 50));

    // Right Pane: Quick Source Summary + [INVIO: Scheda] prompt
    if (_snapCount > 0) {
        const SignalSource& sel = _snapSources[_selectedSrcIdx];
        uint16_t col  = domainColor(sel.domain);
        bool isLocked = (_snapFilt.lockedSourceUid != 0 && sel.uid == _snapFilt.lockedSourceUid);

        _canvas.setTextColor(col);
        _canvas.setCursor(120, 29);
        _canvas.print(domainShortName(sel.domain));

        if (isLocked) {
            _canvas.setTextColor(rgb(251, 191, 36));
            _canvas.setCursor(154, 29);
            _canvas.print("[L]");
        }

        char idxBuf[16];
        snprintf(idxBuf, sizeof(idxBuf), "#%d/%u", _selectedSrcIdx + 1, static_cast<unsigned>(_snapCount));
        _canvas.setTextColor(rgb(112, 128, 148));
        int idxW = static_cast<int>(strlen(idxBuf)) * 6;
        _canvas.setCursor(236 - idxW, 29);
        _canvas.print(idxBuf);

        char distBuf[12];
        formatDistance(sel.distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(rgb(245, 248, 252));
        _canvas.setTextSize(2);
        _canvas.setCursor(120, 40);
        _canvas.print(distBuf);
        _canvas.setTextSize(1);

        char dirBuf[12];
        formatRelativeBearing(sel.bearingDeg - _snapEnv.headingDeg, dirBuf, sizeof(dirBuf));
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(192, 45);
        _canvas.print(dirBuf);

        char shortLbl[19];
        strncpy(shortLbl, sel.label, 18);
        shortLbl[18] = '\0';
        _canvas.setTextColor(rgb(220, 230, 242));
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
        _canvas.setTextColor(rgb(138, 154, 174));
        _canvas.setCursor(120, 70);
        _canvas.print(lineBuf);

        char lobeBuf[22];
        snprintf(lobeBuf, sizeof(lobeBuf), "Lobo %u%%  [INVIO]", sel.lobeConfidence);
        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(120, 81);
        _canvas.print(lobeBuf);

        _canvas.fillRect(120, 91, 114, 3, rgb(22, 30, 42));
        int barW = constrain(static_cast<int>((sel.strengthDbm + 100.0f) * 1.75f), 4, 114);
        _canvas.fillRect(120, 91, barW, 3, col);
    } else {
        _canvas.setTextColor(_snapMods.scanPaused ? rgb(251, 191, 36) : rgb(180, 194, 212));
        _canvas.setCursor(120, 35);
        _canvas.print(_snapMods.scanPaused ? "SCANSIONE PAUSA" : "SNIFFER ATTIVO");

        char sub1[22];
        snprintf(sub1, sizeof(sub1), "NF %.0f / Sq %ddB", _snapEnv.noiseFloorDbm, _snapEnv.squelchDbm);
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(120, 49);
        _canvas.print(sub1);

        char sub2[22];
        snprintf(sub2, sizeof(sub2), "CH%u  %u pkt/s", _snapEnv.activeChannel24g, _snapEnv.wifiPktPerSec);
        _canvas.setCursor(120, 61);
        _canvas.print(sub2);

        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(120, 75);
        _canvas.print("Premi H: Manuale");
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

    drawBottomHint(";/. Sel INVIO Scheda L Lock H Manuale");
}

void MinimalUI::drawSpectrumPage(uint32_t /*nowMs*/) {
    uint16_t accent = domainColor(_snapFilt.activeDomain);

    // Upper Spectrum Box (y: 28..60, height=33)
    _canvas.fillRoundRect(4, 28, 232, 33, 3, rgb(12, 17, 24));
    _canvas.drawRoundRect(4, 28, 232, 33, 3, rgb(26, 36, 50));

    _canvas.setTextColor(rgb(130, 146, 166));
    _canvas.setCursor(8, 30);
    if (_snapMods.rearCapOnline &&
        (_snapFilt.activeDomain == SignalDomain::SUB_GHZ || _snapFilt.activeDomain == SignalDomain::ALL)) {
        char spHdr[26];
        snprintf(spHdr, sizeof(spHdr), "SubG %.2fM NF%.0f", _snapFilt.subGhzFreqMHz, _snapEnv.noiseFloorDbm);
        _canvas.print(spHdr);
        _canvas.setTextColor(_snapFilt.subGhzSweepMode ? rgb(52, 211, 153) : rgb(251, 191, 36));
        _canvas.setCursor(192, 30);
        _canvas.print(_snapFilt.subGhzSweepMode ? "SWEEP" : "FISSO");
    } else if (_snapFilt.activeDomain == SignalDomain::ACOUSTIC) {
        char acHdr[30];
        snprintf(acHdr, sizeof(acHdr), "Audio %.1fkHz  %.0fdB",
                 _snapEnv.acousticFreqHz * 0.001f, _snapEnv.acousticDb);
        _canvas.print(acHdr);
    } else {
        char wfHdr[28];
        snprintf(wfHdr, sizeof(wfHdr), "2.4G %up/s NF%.0fdB",
                 _snapEnv.wifiPktPerSec, _snapEnv.noiseFloorDbm);
        _canvas.print(wfHdr);
        char sqHdr[10];
        snprintf(sqHdr, sizeof(sqHdr), "Sq%d", _snapEnv.squelchDbm);
        _canvas.setTextColor(rgb(52, 211, 153));
        _canvas.setCursor(198, 30);
        _canvas.print(sqHdr);
    }

    int sqAmp = constrain((static_cast<int>(_snapEnv.squelchDbm) + 104) * 100 / 64, 6, 92);
    int sqY   = 59 - (sqAmp * 19) / 100;
    for (int x = 10; x < 230; x += 6) {
        _canvas.drawFastHLine(x, sqY, 3, rgb(58, 82, 110));
    }

    for (int i = 0; i < 32; ++i) {
        uint8_t val = _snapEnv.spectrumBins[i];
        if (val > _peakBins[i]) _peakBins[i] = val;
        else if (_peakBins[i] > 1) --_peakBins[i];

        int bh = (val * 19) / 100;
        int ph = (_peakBins[i] * 19) / 100;
        int bx = 10 + i * 7;
        if (bh > 0) _canvas.fillRect(bx, 59 - bh, 5, bh, accent);
        if (ph > 0) _canvas.drawFastHLine(bx, 59 - ph, 5, rgb(226, 232, 240));
    }

    // Middle 8 Scrollable Parameters (2 cols x 3 visible rows, y: 63..107)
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

    int curRow   = _bandCursor / 2;
    int startRow = (curRow >= 3) ? 1 : 0;

    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 2; ++c) {
            int idx = (startRow + r) * 2 + c;
            int x   = 4 + c * 116;
            int y   = 63 + r * 15;
            bool sel    = (_bandCursor == idx);
            bool dimmed = ((idx == 4 || idx == 5) && !_snapMods.rearCapOnline);

            if (sel) {
                _canvas.fillRoundRect(x, y, 112, 14, 2, rgb(22, 32, 46));
                _canvas.drawRoundRect(x, y, 112, 14, 2, accent);
            }
            _canvas.setTextColor(rgb(112, 128, 148));
            _canvas.setCursor(x + 4, y + 3);
            _canvas.print(labels[idx]);

            uint16_t valCol = dimmed ? rgb(75, 88, 106) : (sel ? rgb(248, 250, 252) : accent);
            _canvas.setTextColor(valCol);
            _canvas.setCursor(x + 54, y + 3);
            _canvas.print(v[idx]);
        }
    }

    _canvas.drawFastVLine(236, 64, 42, rgb(24, 34, 48));
    _canvas.fillRect(235, startRow == 0 ? 64 : 78, 3, 28, rgb(96, 165, 250));

    // Self-Explanatory Contextual Description Strip (y: 109..120)
    char descBuf[48] = {0};
    switch (_bandCursor) {
        case 0: snprintf(descBuf, sizeof(descBuf), "Filtra dominio o mostra TUTTE (B)"); break;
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
    drawBottomHint(";/. Voce ,/ Regola INVIO Az. H Manuale");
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
    if (!_snapMods.sdCardOnline) {
        snprintf(sdRight, sizeof(sdRight), "ASSENTE");
    } else if (!_snapMods.sdLoggingEnabled) {
        snprintf(sdRight, sizeof(sdRight), "PAUSA SD");
    } else {
        snprintf(sdRight, sizeof(sdRight), "SD #%04u", static_cast<unsigned>(_snapEnv.sdSessionId % 10000u));
    }

    constexpr int TOTAL = 14;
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
        {"Unit IR U002",   "G1/G2",    _snapMods.extIrRxEnabled,    _snapMods.extTmosOnline || _snapMods.extTofOnline || _snapMods.extIrUnitOnline, irRight},
        {"Beacon IR TX",   "G44+G2",   _snapMods.irBeaconTxEnabled, true,                  _snapMods.irBeaconTxEnabled ? "38k ON" : "SPENTO"},
        {"Sensore UV",     "I2C/G1",   _snapMods.extUvEnabled,      _snapMods.extUvI2cOnline || _snapMods.extUvAnalogEnabled, uvRight},
        {"Audio Sonar",    "ES8311",   _snapMods.audioClickEnabled, _snapMods.audioOnline, _snapMods.audioClickEnabled ? "ATTIVO" : "MUTO"},
        {"Logger microSD", "SPI G12",  _snapMods.sdLoggingEnabled,  _snapMods.sdCardOnline, sdRight}
    };

    // 5 visible rows (y: 29..104) leaves clean space for contextual hardware info strip at y=109!
    constexpr int VISIBLE = 5;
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

    _canvas.drawFastVLine(236, 30, 74, rgb(24, 34, 48));
    int thumbH = max(12, (74 * VISIBLE) / TOTAL);
    int thumbY = 30 + ((74 - thumbH) * start) / (TOTAL - VISIBLE);
    _canvas.fillRect(235, thumbY, 3, thumbH, rgb(96, 165, 250));

    // Contextual Hardware Info Strip for selected module
    char modInfo[56] = {0};
    switch (_moduleCursor) {
        case 0: snprintf(modInfo, sizeof(modInfo), "Slot post. 14P: U219 o U214 (A=Auto)"); break;
        case 1: snprintf(modInfo, sizeof(modInfo), "Sniffer+AP 2.4G con coesist. NimBLE"); break;
        case 2: snprintf(modInfo, sizeof(modInfo), "NimBLE continuo: BLE, AirTag, Beacon"); break;
        case 3: snprintf(modInfo, sizeof(modInfo), "ES8311 G46: Audio/Ultrasuoni (no Spk)"); break;
        case 4: snprintf(modInfo, sizeof(modInfo), "BMI270 3D gravita (Incl.%02dd, Z=Tara)", static_cast<int>(_snapEnv.tiltDeg)); break;
        case 5: snprintf(modInfo, sizeof(modInfo), "SPI G5: OOK/FSK CC1101 o LoRa SX1262"); break;
        case 6:
            if (_snapMods.nfcOnline) snprintf(modInfo, sizeof(modInfo), "ST25R3916: ADC=%u Tara=%u +/-%u",
                                              _snapEnv.nfcLiveAmp, _snapMods.nfcBaselineAmp, _snapMods.nfcThresholdDelta);
            else                     snprintf(modInfo, sizeof(modInfo), "ST25R3916 13.56MHz su Cap U219");
            break;
        case 7: snprintf(modInfo, sizeof(modInfo), "ATGM336H UART1 G15/13 115200 NMEA L1"); break;
        case 8: snprintf(modInfo, sizeof(modInfo), "HLK-LD2410 Grove G1/2 (no con U214)"); break;
        case 9: snprintf(modInfo, sizeof(modInfo), "Unit IR U002: G1 RX 38k NEC/SIRC/RC5"); break;
        case 10: snprintf(modInfo, sizeof(modInfo), "Test 38kHz 940nm su G44 + U002 G2"); break;
        case 11: snprintf(modInfo, sizeof(modInfo), "Ex_I2C/In_I2C 0x53, 0x10 o GUVA G1"); break;
        case 12: snprintf(modInfo, sizeof(modInfo), "Click Geiger ES8311 (sospende Mic)"); break;
        case 13:
            if (_snapMods.sdCardOnline) {
                snprintf(modInfo, sizeof(modInfo), "SESS_%04u: %lu rec, %u sorg. (D=Salva)",
                         static_cast<unsigned>(_snapEnv.sdSessionId % 10000u),
                         static_cast<unsigned long>(_snapEnv.sdLoggedRows),
                         static_cast<unsigned>(_snapEnv.sdUniqueSources));
            } else {
                snprintf(modInfo, sizeof(modInfo), "FAT32 SPI G12: salva CSV+TXT (D=Dump)");
            }
            break;
    }
    drawContextInfoStrip(modInfo, rgb(56, 189, 248));
    drawBottomHint(";/. Voce INVIO Attiva D Dump H Manuale");
}

void MinimalUI::drawSourcesPage(uint32_t /*nowMs*/) {
    if (_snapCount == 0) {
        _canvas.setTextColor(rgb(148, 163, 184));
        _canvas.setCursor(42, 58);
        _canvas.print("Nessuna sorgente sopra Sq");
        _canvas.setTextColor(rgb(96, 112, 132));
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
            _canvas.fillRoundRect(4, y, 228, 14, 2, rgb(18, 28, 42));
            _canvas.drawRoundRect(4, y, 228, 14, 2, isLocked ? rgb(251, 191, 36) : col);
        }

        if (isLocked) {
            _canvas.fillRect(8, y + 4, 5, 5, rgb(251, 191, 36));
        } else {
            _canvas.fillCircle(10, y + 7, 2, col);
        }

        char lbl[14];
        strncpy(lbl, s.label, 13);
        lbl[13] = '\0';
        _canvas.setTextColor(isLocked ? rgb(253, 224, 71) : (sel ? rgb(248, 250, 252) : rgb(206, 216, 228)));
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

    drawBottomHint(";/. Sel INVIO Scheda L Lock H Manuale");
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
    _canvas.fillRect(0, 14, 240, 13, rgb(13, 19, 28));
    _canvas.drawFastHLine(0, 26, 240, rgb(32, 46, 64));

    const char* subTabs[3] = {"1:IDENTITA", "2:POTENZA", "3:SPAZIO"};
    const int   subX[3]    = {2, 68, 130};
    const int   subW[3]    = {64, 60, 54};

    for (int i = 0; i < 3; ++i) {
        bool act = (_detailTab == static_cast<uint8_t>(i));
        if (act) {
            _canvas.fillRect(subX[i], 14, subW[i], 12, rgb(22, 34, 50));
            _canvas.fillRect(subX[i], 25, subW[i], 2, col);
            _canvas.setTextColor(rgb(248, 250, 252));
        } else {
            _canvas.setTextColor(rgb(108, 124, 144));
        }
        int tx = subX[i] + (subW[i] - static_cast<int>(strlen(subTabs[i])) * 6) / 2;
        _canvas.setCursor(tx, 17);
        _canvas.print(subTabs[i]);
    }

    char idxBadge[24];
    snprintf(idxBadge, sizeof(idxBadge), "#%d/%u", _selectedSrcIdx + 1, static_cast<unsigned>(_snapCount));
    _canvas.setTextColor(rgb(148, 163, 184));
    int ibW = static_cast<int>(strlen(idxBadge)) * 6;
    _canvas.setCursor(236 - ibW, 17);
    _canvas.print(idxBadge);

    // --- SUB-PAGE 0: [1:IDENTITA & RF] ---
    if (_detailTab == 0) {
        _canvas.fillCircle(9, 34, 3, col);
        _canvas.setTextColor(rgb(248, 250, 252));
        _canvas.setCursor(16, 30);
        _canvas.print(sel.label);

        uint32_t ageMs = (nowMs >= sel.lastSeenMs) ? (nowMs - sel.lastSeenMs) : 0;
        if (ageMs < 1500u) {
            _canvas.fillRoundRect(204, 29, 32, 10, 2, rgb(20, 83, 45));
            _canvas.setTextColor(rgb(74, 222, 128));
            _canvas.setCursor(208, 30);
            _canvas.print("LIVE");
        } else {
            char ageBuf[12];
            snprintf(ageBuf, sizeof(ageBuf), "%.1fs", ageMs * 0.001f);
            _canvas.setTextColor(rgb(251, 191, 36));
            int aw = static_cast<int>(strlen(ageBuf)) * 6;
            _canvas.setCursor(236 - aw, 30);
            _canvas.print(ageBuf);
        }

        _canvas.drawFastHLine(4, 41, 232, rgb(24, 34, 48));

        // Row 1: Full MAC / Hardware UID
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(6, 45);
        _canvas.print("ID/MAC:");
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(54, 45);
        _canvas.print(sel.addressOrUid[0] ? sel.addressOrUid : "--");

        // Row 2: Domain + Protocol/Subtype
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(6, 57);
        _canvas.print("Protoc:");
        char domProto[28];
        snprintf(domProto, sizeof(domProto), "%s / %s",
                 domainShortName(sel.domain), sel.protoText[0] ? sel.protoText : "Standard");
        _canvas.setTextColor(col);
        _canvas.setCursor(54, 57);
        _canvas.print(domProto);

        // Row 3: Exact Frequency / Channel / Wavelength
        _canvas.setTextColor(rgb(112, 128, 148));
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
        _canvas.setTextColor(rgb(220, 230, 242));
        _canvas.setCursor(54, 69);
        _canvas.print(freqFull);

        // Row 4: Packet Count & Throughput
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(6, 81);
        _canvas.print("Pacch.:");
        char pktBuf[14];
        snprintf(pktBuf, sizeof(pktBuf), "%lu", static_cast<unsigned long>(sel.packetCount));
        _canvas.setTextColor(rgb(220, 230, 242));
        _canvas.setCursor(54, 81);
        _canvas.print(pktBuf);

        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(124, 81);
        _canvas.print("Flusso:");
        char rateBuf[14];
        formatByteRate(sel.byteRatePerSec, rateBuf, sizeof(rateBuf));
        _canvas.setTextColor(rgb(56, 189, 248));
        _canvas.setCursor(170, 81);
        _canvas.print(rateBuf);

        // Row 5: Tracking Duration & Distance
        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(6, 93);
        _canvas.print("Vista:");
        char durBuf[14];
        uint32_t trackedMs = (nowMs >= sel.firstSeenMs) ? (nowMs - sel.firstSeenMs) : 0;
        formatDuration(trackedMs, durBuf, sizeof(durBuf));
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(54, 93);
        _canvas.print(durBuf);

        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(124, 93);
        _canvas.print("Dist.:");
        char dBuf[12];
        formatDistance(sel.distanceM, dBuf, sizeof(dBuf));
        _canvas.setTextColor(col);
        _canvas.setCursor(170, 93);
        _canvas.print(dBuf);

        // Lock Homing & SD Dump Strip
        drawContextInfoStrip(
            isLocked ? "HOMING ATTIVO [L]  |  D: Salva su SD" : "L: Homing/Sonar  |  D: Salva su SD",
            isLocked ? rgb(251, 191, 36) : col);
    }
    // --- SUB-PAGE 1: [2:POTENZA & TREND SPARKLINE] ---
    else if (_detailTab == 1) {
        char curBig[10];
        snprintf(curBig, sizeof(curBig), "%.0fdB", sel.strengthDbm);
        _canvas.setTextColor(rgb(248, 250, 252));
        _canvas.setTextSize(2);
        _canvas.setCursor(6, 31);
        _canvas.print(curBig);
        _canvas.setTextSize(1);

        char mmBuf[26];
        snprintf(mmBuf, sizeof(mmBuf), "Max:%.0f  Min:%.0fdBm", sel.peakDbm, sel.minDbm);
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(88, 30);
        _canvas.print(mmBuf);

        int snrDb = static_cast<int>(roundf(sel.strengthDbm - _snapEnv.noiseFloorDbm));
        char snrBuf[26];
        snprintf(snrBuf, sizeof(snrBuf), "SNR:%+ddB  Sq:%ddB", snrDb, _snapEnv.squelchDbm);
        _canvas.setTextColor(col);
        _canvas.setCursor(88, 41);
        _canvas.print(snrBuf);

        // 24-Sample Trend Sparkline Box (y: 52..120)
        _canvas.fillRoundRect(4, 52, 232, 68, 3, rgb(12, 17, 24));
        _canvas.drawRoundRect(4, 52, 232, 68, 3, rgb(26, 38, 54));

        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(8, 55);
        _canvas.print("Trend 24 camp.");

        // Compute approach / recede trend across history
        const char* trendTxt = "STABILE";
        uint16_t    trendCol = rgb(148, 163, 184);
        if (sel.historyCount >= 4) {
            int half = sel.historyCount / 2;
            int sumOld = 0, sumNew = 0;
            for (int i = 0; i < half; ++i) sumOld += sel.rssiHistory[i];
            for (int i = sel.historyCount - half; i < sel.historyCount; ++i) sumNew += sel.rssiHistory[i];
            float diffAvg = static_cast<float>(sumNew - sumOld) / static_cast<float>(half);
            if (diffAvg >= 2.2f) {
                trendTxt = "AVVICIN.+";
                trendCol = rgb(52, 211, 153);
            } else if (diffAvg <= -2.2f) {
                trendTxt = "ALLONT.-";
                trendCol = rgb(251, 191, 36);
            }
        }
        _canvas.setTextColor(trendCol);
        int tw = static_cast<int>(strlen(trendTxt)) * 6;
        _canvas.setCursor(232 - tw, 55);
        _canvas.print(trendTxt);

        // Squelch dashed reference inside sparkline box (range -105 .. -25 dBm -> 50 px height)
        int sqH = constrain((static_cast<int>(_snapEnv.squelchDbm) + 105) * 50 / 80, 4, 48);
        int sqY = 117 - sqH;
        for (int x = 10; x < 228; x += 6) {
            _canvas.drawFastHLine(x, sqY, 3, rgb(52, 74, 100));
        }

        // Draw up to 24 right-aligned bars (newest on the right at slot 23)
        int offsetSlots = static_cast<int>(SignalSource::HISTORY_LEN) - static_cast<int>(sel.historyCount);
        for (uint8_t i = 0; i < sel.historyCount; ++i) {
            int slot = offsetSlots + i;
            int8_t db = sel.rssiHistory[i];
            int bh = constrain((static_cast<int>(db) + 105) * 50 / 80, 3, 50);
            int bx = 12 + slot * 9;
            bool isRecent = (i + 3 >= sel.historyCount);
            uint16_t barCol = isRecent ? col : rgb(34, 82, 112);
            _canvas.fillRect(bx, 117 - bh, 6, bh, barCol);
            _canvas.drawFastHLine(bx, 117 - bh, 6, rgb(235, 242, 250));
        }
    }
    // --- SUB-PAGE 2: [3:SPAZIO & LOBO 16 SETTORI] ---
    else {
        drawPolarLobeWidget(54, 74, 41, sel, nowMs, true);
        _canvas.drawFastVLine(109, 28, 93, rgb(24, 34, 48));

        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(114, 29);
        _canvas.print("Distanza");

        if (isLocked) {
            _canvas.fillRoundRect(180, 28, 54, 11, 2, rgb(251, 191, 36));
            _canvas.setTextColor(rgb(10, 14, 20));
            _canvas.setCursor(184, 29);
            _canvas.print("LOCK ON");
        } else {
            _canvas.drawRoundRect(180, 28, 54, 11, 2, rgb(64, 82, 106));
            _canvas.setTextColor(rgb(148, 163, 184));
            _canvas.setCursor(186, 29);
            _canvas.print("L:Lock");
        }

        char distBuf[12];
        formatDistance(sel.distanceM, distBuf, sizeof(distBuf));
        _canvas.setTextColor(rgb(248, 250, 252));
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
        _canvas.setTextColor(rgb(203, 213, 225));
        _canvas.setCursor(114, 61);
        _canvas.print(azBuf);

        char hdgBuf[22];
        snprintf(hdgBuf, sizeof(hdgBuf), "Buss:%03dd Inc:%02dd",
                 static_cast<int>(_snapEnv.headingDeg), static_cast<int>(_snapEnv.tiltDeg));
        _canvas.setTextColor(rgb(138, 154, 174));
        _canvas.setCursor(114, 73);
        _canvas.print(hdgBuf);

        int visited = 0;
        for (int k = 0; k < 16; ++k) {
            if (sel.sectorMask & (1u << k)) ++visited;
        }
        char lobBuf[22];
        snprintf(lobBuf, sizeof(lobBuf), "Lobo:%u%% (%d/16)", sel.lobeConfidence, visited);
        _canvas.setTextColor(rgb(96, 165, 250));
        _canvas.setCursor(114, 85);
        _canvas.print(lobBuf);

        _canvas.fillRect(114, 97, 120, 4, rgb(22, 30, 42));
        int lw = (static_cast<int>(sel.lobeConfidence) * 120) / 100;
        _canvas.fillRect(114, 97, lw, 4, isLocked ? rgb(251, 191, 36) : col);

        _canvas.setTextColor(rgb(112, 128, 148));
        _canvas.setCursor(114, 108);
        _canvas.print(visited < 6 ? "Ruota 360d x lobo" : "Lobo direz. pronto");
    }

    drawBottomHint(", / Pag  ;/. Sorg  L Lock  ESC Chiudi");
}

// ============================================================================
// 5-CHAPTER INTERACTIVE OPERATIONAL MANUAL ('H' / '?')
// ============================================================================

void MinimalUI::drawHelpOverlay() {
    _canvas.fillSprite(rgb(8, 11, 17));

    // Top Header (y: 0..13): "MANUALE" + full chapter title + "H Esci"
    _canvas.fillRect(0, 0, 240, 14, rgb(12, 20, 32));
    _canvas.setTextColor(rgb(56, 189, 248));
    _canvas.setCursor(5, 3);
    _canvas.print("MANUALE");

    _canvas.setTextColor(rgb(226, 232, 240));
    _canvas.setCursor(56, 3);
    _canvas.print(kManualChapters[_helpChapter].fullTitle);

    _canvas.fillRoundRect(190, 2, 46, 10, 2, rgb(28, 42, 60));
    _canvas.setTextColor(rgb(125, 211, 252));
    _canvas.setCursor(194, 3);
    _canvas.print("H Esci");

    // 5-Chapter Tab Bar (y: 14..26)
    _canvas.fillRect(0, 14, 240, 13, rgb(14, 22, 34));
    _canvas.drawFastHLine(0, 26, 240, rgb(36, 52, 74));

    const int cx[5] = {2, 50, 96, 142, 188};
    const int cw[5] = {46, 44, 44, 44, 46};
    for (int c = 0; c < 5; ++c) {
        bool act = (_helpChapter == static_cast<uint8_t>(c));
        if (act) {
            _canvas.fillRect(cx[c], 14, cw[c], 12, rgb(24, 38, 56));
            _canvas.fillRect(cx[c], 25, cw[c], 2, rgb(56, 189, 248));
            _canvas.setTextColor(rgb(248, 250, 252));
        } else {
            _canvas.setTextColor(rgb(108, 124, 144));
        }
        int tx = cx[c] + (cw[c] - static_cast<int>(strlen(kManualChapters[c].tabTitle)) * 6) / 2;
        _canvas.setCursor(tx, 17);
        _canvas.print(kManualChapters[c].tabTitle);
    }

    // Chapter Content Rows (7 visible rows, y: 29..119)
    const ManualChapter& chap = kManualChapters[_helpChapter];
    constexpr int VISIBLE = 7;
    int maxScroll = max(0, chap.count - VISIBLE);
    int start     = constrain(_helpScroll, 0, maxScroll);

    auto toneCol = [](uint8_t t) -> uint16_t {
        switch (t) {
            case 0: return rgb(56, 189, 248);  // Cyan
            case 1: return rgb(52, 211, 153);  // Emerald
            case 2: return rgb(251, 191, 36);  // Amber
            case 3: return rgb(192, 132, 252); // Violet
            case 4: return rgb(45, 212, 191);  // Mint
            case 5: return rgb(244, 114, 182); // Rose
            default: return rgb(125, 211, 252);
        }
    };

    for (int v = 0; v < VISIBLE && (start + v) < chap.count; ++v) {
        const ManualRow& row = chap.rows[start + v];
        int y = 29 + v * 13;

        if (row.tone == 6) {
            // Section divider header
            _canvas.fillRect(4, y, 228, 11, rgb(16, 26, 40));
            _canvas.setTextColor(rgb(125, 211, 252));
            _canvas.setCursor(7, y + 2);
            _canvas.print(row.tag);
            _canvas.setTextColor(rgb(165, 182, 204));
            _canvas.setCursor(74, y + 2);
            _canvas.print(row.text);
        } else {
            uint16_t tc = toneCol(row.tone);
            _canvas.fillRoundRect(4, y, 66, 11, 2, rgb(16, 25, 38));
            _canvas.drawRoundRect(4, y, 66, 11, 2, tc);
            _canvas.setTextColor(tc);
            int kw = static_cast<int>(strlen(row.tag)) * 6;
            _canvas.setCursor(4 + max(2, (66 - kw) / 2), y + 2);
            _canvas.print(row.tag);

            _canvas.setTextColor(rgb(220, 230, 242));
            _canvas.setCursor(74, y + 2);
            _canvas.print(row.text);
        }
    }

    // Right scrollbar (x=236)
    _canvas.drawFastVLine(236, 29, 90, rgb(24, 34, 48));
    int thumbH = max(14, (90 * VISIBLE) / max(chap.count, VISIBLE));
    int thumbY = (maxScroll > 0) ? (29 + ((90 - thumbH) * start) / maxScroll) : 29;
    _canvas.fillRect(235, thumbY, 3, thumbH, rgb(56, 189, 248));

    drawBottomHint(", / Capitolo  ;/. Scorri  H Chiudi");
    _canvas.pushSprite(0, 0);
}

void MinimalUI::render(uint32_t nowMs) {
    refreshSnapshot();

    bool dumpOk = false;
    uint16_t sessId = 0, uniqCnt = 0;
    if (_sensors.consumeSdDumpResult(dumpOk, sessId, uniqCnt)) {
        if (dumpOk) {
            char msg[34];
            snprintf(msg, sizeof(msg), "Salvato SD #%04u (%u sorg.)",
                     static_cast<unsigned>(sessId % 10000u), static_cast<unsigned>(uniqCnt));
            showToast(msg, rgb(52, 211, 153), 1750);
        } else {
            showToast("Scheda microSD non rilevata", rgb(248, 113, 113), 1750);
        }
    }

    if (_helpOpen) {
        drawHelpOverlay();
        return;
    }

    _canvas.fillSprite(rgb(8, 10, 15));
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
