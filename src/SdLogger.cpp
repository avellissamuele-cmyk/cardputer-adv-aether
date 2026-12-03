#include "SdLogger.h"
#include <FS.h>
#include <SD.h>
#include <SPI.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

void SdLogger::prepareSpiForSd() const {
    // Deselect Rear Cap radios (CC1101 / SX1262 on G5) and NFC ST25R3916 (G6) before touching SD (G12)
    pinMode(AdvPins::EXT_PIN13_G5, OUTPUT);
    digitalWrite(AdvPins::EXT_PIN13_G5, HIGH);
    pinMode(AdvPins::EXT_PIN5_G6, OUTPUT);
    digitalWrite(AdvPins::EXT_PIN5_G6, HIGH);
    pinMode(AdvPins::SD_CS_PIN, OUTPUT);
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
}

void SdLogger::releaseSpiAfterSd() const {
    // Force SD_CS HIGH and clock 8 dummy SCK cycles so microSD releases MISO (G39) to High-Z
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
    digitalWrite(AdvPins::EXT_PIN13_G5, HIGH);
    digitalWrite(AdvPins::EXT_PIN5_G6, HIGH);
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    SPI.transfer(0xFF);
    SPI.endTransaction();
}

const char* SdLogger::domainTag(SignalDomain d) {
    switch (d) {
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

const char* SdLogger::domainFullTitle(SignalDomain d) {
    switch (d) {
        case SignalDomain::MW_2G4:      return "MICROONDE 2.4 GHz (Wi-Fi 802.11 & BLE 5.0)";
        case SignalDomain::SUB_GHZ:     return "RADIO SUB-1 GHz (CC1101 / SX1262 LoRa)";
        case SignalDomain::NFC_HF:      return "CAMPO MAGNETICO HF 13.56 MHz (NFC / RFID)";
        case SignalDomain::GNSS_L1:     return "SATELLITI GNSS L1 1575.42 MHz";
        case SignalDomain::MW_24G:      return "RADAR FMCW 24 GHz (HLK-LD2410)";
        case SignalDomain::INFRARED:    return "OTTICO INFRAROSSO (Unit IR U002 940nm / ToF / TMOS)";
        case SignalDomain::ULTRAVIOLET: return "ULTRAVIOLETTO UVA/UVB";
        case SignalDomain::ACOUSTIC:    return "ACUSTICO & ULTRASUONI MEMS (ES8311)";
        default:                        return "ALTRO";
    }
}

const char* SdLogger::envName(EnvironmentProfile p) {
    switch (p) {
        case EnvironmentProfile::QUIET_CHAMBER: return "QUIETO";
        case EnvironmentProfile::INDOOR_HOME:   return "INTERNO";
        case EnvironmentProfile::DENSE_OFFICE:  return "DENSO";
        case EnvironmentProfile::INDUSTRIAL_RF: return "ALTA-RF";
        case EnvironmentProfile::OUTDOOR_SOLAR: return "ESTERNO";
        default:                                return "ATTIVO";
    }
}

void SdLogger::formatSessionHMS(uint32_t elapsedMs, char* out, size_t outLen) {
    uint32_t totalSec = elapsedMs / 1000u;
    uint32_t hh = totalSec / 3600u;
    uint32_t mm = (totalSec % 3600u) / 60u;
    uint32_t ss = totalSec % 60u;
    snprintf(out, outLen, "%02lu:%02lu:%02lu",
             static_cast<unsigned long>(hh),
             static_cast<unsigned long>(mm),
             static_cast<unsigned long>(ss));
}

void SdLogger::sanitizeCsvField(const char* in, char* out, size_t outLen) {
    if (outLen == 0) return;
    size_t j = 0;
    for (size_t i = 0; in && in[i] != '\0' && j + 1 < outLen; ++i) {
        char c = in[i];
        if (c == ',' || c == ';' || c == '"' || c == '\r' || c == '\n') {
            out[j++] = ' ';
        } else if (static_cast<unsigned char>(c) >= 32 && static_cast<unsigned char>(c) <= 126) {
            out[j++] = c;
        }
    }
    out[j] = '\0';
}

bool SdLogger::beginOrRemount(const EnvironmentState& env, const ModuleConfig& /*mods*/) {
    prepareSpiForSd();

    if (_online && _sessionOpened) {
        if (SD.cardType() != CARD_NONE && SD.exists("/AETHER_LOGS")) {
            releaseSpiAfterSd();
            return true;
        }
        SD.end();
        _online = false;
    }

    if (!SD.begin(AdvPins::SD_CS_PIN, SPI, 20000000U)) {
        releaseSpiAfterSd();
        _online = false;
        return false;
    }

    if (SD.cardType() == CARD_NONE) {
        SD.end();
        releaseSpiAfterSd();
        _online = false;
        return false;
    }

    if (!SD.exists("/AETHER_LOGS")) {
        if (!SD.mkdir("/AETHER_LOGS")) {
            SD.end();
            releaseSpiAfterSd();
            _online = false;
            return false;
        }
    }

    if (!_sessionOpened) {
        // Find next unused sequential session ID (SESS_0001..SESS_9999)
        uint16_t chosenId = 1;
        File dir = SD.open("/AETHER_LOGS");
        if (dir && dir.isDirectory()) {
            File entry = dir.openNextFile();
            while (entry) {
                const char* nm = entry.name();
                const char* base = strrchr(nm, '/');
                base = base ? (base + 1) : nm;
                unsigned parsed = 0;
                if (sscanf(base, "SESS_%u", &parsed) == 1 && parsed >= chosenId && parsed < 9999u) {
                    chosenId = static_cast<uint16_t>(parsed + 1u);
                }
                entry.close();
                entry = dir.openNextFile();
            }
            dir.close();
        } else {
            for (uint16_t cand = 1; cand < 9999u; ++cand) {
                char probe[48];
                snprintf(probe, sizeof(probe), "/AETHER_LOGS/SESS_%04u_TIMELINE.csv", cand);
                if (!SD.exists(probe)) {
                    chosenId = cand;
                    break;
                }
            }
        }

        _sessionId      = chosenId;
        _sessionStartMs = millis();

        // Include compact UTC date stamp in filenames when GNSS UTC is already valid at boot
        char datePart[16] = {0};
        if (env.gnssTimeValid && strlen(env.gnssUtc) >= 10) {
            snprintf(datePart, sizeof(datePart), "_%.4s%.2s%.2s",
                     env.gnssUtc, env.gnssUtc + 5, env.gnssUtc + 8);
        }

        snprintf(_timelinePath, sizeof(_timelinePath),
                 "/AETHER_LOGS/SESS_%04u%s_TIMELINE.csv", _sessionId, datePart);
        snprintf(_summaryCsvPath, sizeof(_summaryCsvPath),
                 "/AETHER_LOGS/SESS_%04u%s_SUMMARY.csv", _sessionId, datePart);
        snprintf(_summaryTxtPath, sizeof(_summaryTxtPath),
                 "/AETHER_LOGS/SESS_%04u%s_SUMMARY.txt", _sessionId, datePart);

        File tf = SD.open(_timelinePath, FILE_WRITE);
        if (!tf) {
            SD.end();
            releaseSpiAfterSd();
            _online = false;
            return false;
        }
        tf.println("SessionTime,UTC_GNSS,Evento,Dominio,Nome,ID_MAC_Codice,Protocollo,Banda_Freq,"
                   "RSSI_dBm,Picco_dBm,Min_dBm,SNR_dB,Distanza_m,Azimut_deg,ConfidenzaLobo_pct,"
                   "Pacchetti,ByteRate_Bs,Ambiente,Lat,Lon");
        tf.flush();
        tf.close();

        _sessionOpened      = true;
        _summaryDirty       = true;
        _lastTimelineSnapMs = _sessionStartMs;
        _lastSummaryFlushMs = _sessionStartMs;
        _lastWriteMs        = _sessionStartMs;
    }

    _online = true;
    releaseSpiAfterSd();
    return true;
}

void SdLogger::observeSource(const SignalSource& src, const EnvironmentState& env,
                             uint32_t nowMs, bool& outNewUid, bool& outNewCode) {
    outNewUid  = false;
    outNewCode = false;
    if (!src.active || src.uid == 0) return;

    int slot = -1;
    int freeSlot = -1;
    uint32_t oldestMs = UINT32_MAX;
    int oldestSlot = 0;

    for (size_t i = 0; i < MAX_CATALOG; ++i) {
        if (_catalog[i].used && _catalog[i].uid == src.uid) {
            slot = static_cast<int>(i);
            break;
        }
        if (!_catalog[i].used && freeSlot < 0) {
            freeSlot = static_cast<int>(i);
        }
        if (_catalog[i].used && _catalog[i].lastSeenMs < oldestMs) {
            oldestMs   = _catalog[i].lastSeenMs;
            oldestSlot = static_cast<int>(i);
        }
    }

    if (slot < 0) {
        slot = (freeSlot >= 0) ? freeSlot : oldestSlot;
        CatalogEntry& ce   = _catalog[slot];
        if (!ce.used && _catalogCount < MAX_CATALOG) ++_catalogCount;
        ce                 = CatalogEntry{};
        ce.used            = true;
        ce.currentlyActive = true;
        ce.uid             = src.uid;
        ce.domain          = src.domain;
        snprintf(ce.label,        sizeof(ce.label),        "%s", src.label);
        snprintf(ce.addressOrUid, sizeof(ce.addressOrUid), "%s", src.addressOrUid);
        snprintf(ce.protoText,    sizeof(ce.protoText),    "%s", src.protoText);
        snprintf(ce.bandText,     sizeof(ce.bandText),     "%s", src.bandText);
        ce.freqOrWave      = src.freqOrWave;
        ce.isOpticalNm     = src.isOpticalNm;
        ce.lastDbm         = src.strengthDbm;
        ce.peakDbm         = src.peakDbm;
        ce.minDbm          = src.minDbm;
        ce.minDistanceM    = src.distanceM;
        ce.lastDistanceM   = src.distanceM;
        ce.bearingDeg      = src.bearingDeg;
        ce.lobeConfidence  = src.lobeConfidence;
        ce.packetCount     = src.packetCount;
        ce.maxByteRate     = src.byteRatePerSec;
        ce.firstSeenMs     = src.firstSeenMs > 0 ? src.firstSeenMs : nowMs;
        ce.lastSeenMs      = nowMs;
        if (env.gnssFix) {
            ce.hasGnssPos = true;
            ce.gnssLat    = env.gnssLat;
            ce.gnssLon    = env.gnssLon;
        }
        outNewUid = true;
        if (src.domain == SignalDomain::INFRARED && strncmp(src.addressOrUid, "RAW", 3) != 0) {
            outNewCode = true;
        }
        _summaryDirty = true;
        return;
    }

    CatalogEntry& ce = _catalog[slot];
    if (src.domain == SignalDomain::INFRARED &&
        src.addressOrUid[0] != '\0' &&
        strcmp(ce.addressOrUid, src.addressOrUid) != 0) {
        outNewCode = true;
    }

    ce.currentlyActive = true;
    ce.domain          = src.domain;
    if (src.label[0] != '\0') {
        snprintf(ce.label, sizeof(ce.label), "%s", src.label);
    }
    if (src.addressOrUid[0] != '\0') {
        snprintf(ce.addressOrUid, sizeof(ce.addressOrUid), "%s", src.addressOrUid);
    }
    if (src.protoText[0] != '\0') {
        snprintf(ce.protoText, sizeof(ce.protoText), "%s", src.protoText);
    }
    if (src.bandText[0] != '\0') {
        snprintf(ce.bandText, sizeof(ce.bandText), "%s", src.bandText);
    }
    ce.freqOrWave    = src.freqOrWave;
    ce.isOpticalNm   = src.isOpticalNm;
    ce.lastDbm       = src.strengthDbm;
    if (src.peakDbm > ce.peakDbm) ce.peakDbm = src.peakDbm;
    if (src.minDbm < ce.minDbm)   ce.minDbm  = src.minDbm;
    if (src.distanceM < ce.minDistanceM) ce.minDistanceM = src.distanceM;
    ce.lastDistanceM = src.distanceM;
    ce.bearingDeg    = src.bearingDeg;
    if (src.lobeConfidence >= ce.lobeConfidence) ce.lobeConfidence = src.lobeConfidence;
    if (src.packetCount > ce.packetCount)        ce.packetCount    = src.packetCount;
    if (src.byteRatePerSec > ce.maxByteRate)     ce.maxByteRate    = src.byteRatePerSec;
    ce.lastSeenMs    = nowMs;
    if (env.gnssFix) {
        ce.hasGnssPos = true;
        ce.gnssLat    = env.gnssLat;
        ce.gnssLon    = env.gnssLon;
    }
    _summaryDirty = true;
}

bool SdLogger::logEventRow(const char* eventTag, const SignalSource& src,
                           const EnvironmentState& env, const ModuleConfig& mods, uint32_t nowMs) {
    if (!mods.sdLoggingEnabled || !_online || !_sessionOpened) return false;

    prepareSpiForSd();
    File tf = SD.open(_timelinePath, FILE_APPEND);
    if (!tf) {
        _online = false;
        releaseSpiAfterSd();
        return false;
    }

    char sessT[16], nameClean[24], addrClean[24], protoClean[20], bandClean[20];
    uint32_t elapsed = (nowMs >= _sessionStartMs) ? (nowMs - _sessionStartMs) : 0;
    formatSessionHMS(elapsed, sessT, sizeof(sessT));
    sanitizeCsvField(src.label,        nameClean,  sizeof(nameClean));
    sanitizeCsvField(src.addressOrUid, addrClean,  sizeof(addrClean));
    sanitizeCsvField(src.protoText,    protoClean, sizeof(protoClean));
    sanitizeCsvField(src.bandText,     bandClean,  sizeof(bandClean));

    const char* utcStr = (env.gnssTimeValid && env.gnssUtc[0]) ? env.gnssUtc : "--";
    int snrDb = static_cast<int>(roundf(src.strengthDbm - env.noiseFloorDbm));

    char latBuf[16] = "--", lonBuf[16] = "--";
    if (env.gnssFix) {
        snprintf(latBuf, sizeof(latBuf), "%.6f", env.gnssLat);
        snprintf(lonBuf, sizeof(lonBuf), "%.6f", env.gnssLon);
    }

    char line[280];
    snprintf(line, sizeof(line),
             "%s,%s,%s,%s,%s,%s,%s,%s,%.1f,%.1f,%.1f,%d,%.2f,%.0f,%u,%lu,%lu,%s,%s,%s",
             sessT, utcStr, eventTag ? eventTag : "OBS", domainTag(src.domain),
             nameClean[0] ? nameClean : "SRC",
             addrClean[0] ? addrClean : "--",
             protoClean[0] ? protoClean : "--",
             bandClean[0] ? bandClean : "--",
             src.strengthDbm, src.peakDbm, src.minDbm, snrDb,
             src.distanceM, src.bearingDeg, static_cast<unsigned>(src.lobeConfidence),
             static_cast<unsigned long>(src.packetCount),
             static_cast<unsigned long>(src.byteRatePerSec),
             envName(env.profile), latBuf, lonBuf);

    bool ok = (tf.println(line) > 0);
    tf.close();
    releaseSpiAfterSd();

    if (ok) {
        ++_loggedRows;
        _lastWriteMs  = nowMs;
        _summaryDirty = true;
    } else {
        _online = false;
    }
    return ok;
}

void SdLogger::syncLiveFlags(const SignalSource liveSources[], size_t maxLive, uint32_t nowMs) {
    for (size_t c = 0; c < MAX_CATALOG; ++c) {
        if (!_catalog[c].used) continue;
        bool activeNow = false;
        for (size_t i = 0; i < maxLive; ++i) {
            if (liveSources[i].active && liveSources[i].uid == _catalog[c].uid) {
                activeNow = true;
                bool dummy1 = false, dummy2 = false;
                EnvironmentState dummyEnv{};
                observeSource(liveSources[i], dummyEnv, nowMs, dummy1, dummy2);
                break;
            }
        }
        _catalog[c].currentlyActive = activeNow;
    }
}

bool SdLogger::writeSummaryFiles(const EnvironmentState& env, const ModuleConfig& mods,
                                 const FilterConfig& filt, uint32_t nowMs) {
    if (!_online || !_sessionOpened) return false;

    prepareSpiForSd();

    // 1) Write spreadsheet-ready SESS_XXXX_SUMMARY.csv
    File cf = SD.open(_summaryCsvPath, FILE_WRITE);
    if (!cf) {
        _online = false;
        releaseSpiAfterSd();
        return false;
    }
    cf.println("Stato,Dominio,Nome,ID_MAC_Codice,Protocollo,Banda,Freq_Wave,Unita,"
               "Ultimo_dBm,Picco_dBm,Min_dBm,DistMin_m,DistUlt_m,Azimut_deg,Lobo_pct,"
               "Pacchetti,MaxByteRate_Bs,PrimaVista,UltimaVista,Lat,Lon");

    for (size_t i = 0; i < MAX_CATALOG; ++i) {
        const CatalogEntry& ce = _catalog[i];
        if (!ce.used) continue;

        char nm[24], ad[24], pr[20], bd[20], tFirst[16], tLast[16], latB[16] = "--", lonB[16] = "--";
        sanitizeCsvField(ce.label,        nm, sizeof(nm));
        sanitizeCsvField(ce.addressOrUid, ad, sizeof(ad));
        sanitizeCsvField(ce.protoText,    pr, sizeof(pr));
        sanitizeCsvField(ce.bandText,     bd, sizeof(bd));

        uint32_t fsRel = (ce.firstSeenMs >= _sessionStartMs) ? (ce.firstSeenMs - _sessionStartMs) : 0;
        uint32_t lsRel = (ce.lastSeenMs  >= _sessionStartMs) ? (ce.lastSeenMs  - _sessionStartMs) : 0;
        formatSessionHMS(fsRel, tFirst, sizeof(tFirst));
        formatSessionHMS(lsRel, tLast,  sizeof(tLast));
        if (ce.hasGnssPos) {
            snprintf(latB, sizeof(latB), "%.6f", ce.gnssLat);
            snprintf(lonB, sizeof(lonB), "%.6f", ce.gnssLon);
        }

        const char* unit = ce.isOpticalNm ? "nm" : ((ce.domain == SignalDomain::ACOUSTIC) ? "Hz" : "MHz");
        char row[300];
        snprintf(row, sizeof(row),
                 "%s,%s,%s,%s,%s,%s,%.2f,%s,%.1f,%.1f,%.1f,%.2f,%.2f,%.0f,%u,%lu,%lu,%s,%s,%s,%s",
                 ce.currentlyActive ? "ATTIVA" : "SCADUTA",
                 domainTag(ce.domain), nm, ad, pr, bd,
                 ce.freqOrWave, unit,
                 ce.lastDbm, ce.peakDbm, ce.minDbm,
                 ce.minDistanceM, ce.lastDistanceM,
                 ce.bearingDeg, static_cast<unsigned>(ce.lobeConfidence),
                 static_cast<unsigned long>(ce.packetCount),
                 static_cast<unsigned long>(ce.maxByteRate),
                 tFirst, tLast, latB, lonB);
        cf.println(row);
    }
    cf.flush();
    cf.close();

    // 2) Write structured, human-readable Italian field report SESS_XXXX_SUMMARY.txt
    File rf = SD.open(_summaryTxtPath, FILE_WRITE);
    if (!rf) {
        _online = false;
        releaseSpiAfterSd();
        return false;
    }

    char upBuf[16];
    uint32_t upMs = (nowMs >= _sessionStartMs) ? (nowMs - _sessionStartMs) : 0;
    formatSessionHMS(upMs, upBuf, sizeof(upBuf));

    const char* capDesc = (mods.rearCap == RearCapMode::CAP_CC1101_U219)   ? "Cap CC1101 + NFC (U219)" :
                          (mods.rearCap == RearCapMode::CAP_LORA1262_U214) ? "Cap LoRa-1262 + GNSS (U214)" :
                                                                             "Nessun Cap posteriore";

    rf.println("==============================================================================");
    rf.printf (" AETHER // ADV v2.3 - REPORT RIEPILOGATIVO SESSIONE SESS_%04u\n", _sessionId);
    rf.println(" Dispositivo: M5Stack Cardputer-Adv (ESP32-S3 Dual-Core)");
    rf.println("==============================================================================");
    rf.printf (" Durata Sessione : %s\n", upBuf);
    rf.printf (" Data/Ora GNSS   : %s\n", (env.gnssTimeValid && env.gnssUtc[0]) ? env.gnssUtc : "Non disponibile (tempo relativo)");
    if (env.gnssFix) {
        rf.printf(" Coordinate GNSS : Lat %.6f, Lon %.6f (%u sat)\n", env.gnssLat, env.gnssLon, env.gnssSats);
    }
    rf.printf (" Profilo Ambiente: %s | Noise Floor: %.1f dBm | Squelch: %d dBm (%s)\n",
               envName(env.profile), env.noiseFloorDbm, env.squelchDbm,
               filt.autoSquelch ? "AUTO" : "MANUALE");
    rf.printf (" Hardware Attivo : %s | Unit IR U002 (G1/G2): %s\n",
               capDesc, mods.extIrRxEnabled ? (mods.extIrUnitOnline ? "RILEVATA ATTIVA" : "IN ASCOLTO G1") : "SPENTA");
    rf.printf (" Sorgenti Uniche : %u catalogate | Eventi Timeline CSV: %lu\n",
               _catalogCount, static_cast<unsigned long>(_loggedRows));
    rf.println("==============================================================================\n");

    const SignalDomain order[8] = {
        SignalDomain::MW_2G4,   SignalDomain::SUB_GHZ,     SignalDomain::NFC_HF,
        SignalDomain::GNSS_L1,  SignalDomain::MW_24G,      SignalDomain::INFRARED,
        SignalDomain::ULTRAVIOLET, SignalDomain::ACOUSTIC
    };

    for (int dIdx = 0; dIdx < 8; ++dIdx) {
        SignalDomain dom = order[dIdx];
        uint16_t domCount = 0;
        for (size_t i = 0; i < MAX_CATALOG; ++i) {
            if (_catalog[i].used && _catalog[i].domain == dom) ++domCount;
        }
        if (domCount == 0) continue;

        rf.println("------------------------------------------------------------------------------");
        rf.printf (" [%s] %s (%u sorgenti)\n", domainTag(dom), domainFullTitle(dom), domCount);
        rf.println("------------------------------------------------------------------------------");

        uint16_t localIdx = 0;
        for (size_t i = 0; i < MAX_CATALOG; ++i) {
            const CatalogEntry& ce = _catalog[i];
            if (!ce.used || ce.domain != dom) continue;
            ++localIdx;

            char tFirst[16], tLast[16];
            uint32_t fsRel = (ce.firstSeenMs >= _sessionStartMs) ? (ce.firstSeenMs - _sessionStartMs) : 0;
            uint32_t lsRel = (ce.lastSeenMs  >= _sessionStartMs) ? (ce.lastSeenMs  - _sessionStartMs) : 0;
            formatSessionHMS(fsRel, tFirst, sizeof(tFirst));
            formatSessionHMS(lsRel, tLast,  sizeof(tLast));

            rf.printf("  %2u. %-20s  [%s]\n",
                      localIdx, ce.label[0] ? ce.label : "SORGENTE",
                      ce.currentlyActive ? "ATTIVA" : "SCADUTA");
            rf.printf("      ID / MAC / Codice : %-20s | Protocollo : %s\n",
                      ce.addressOrUid[0] ? ce.addressOrUid : "--",
                      ce.protoText[0] ? ce.protoText : "--");
            rf.printf("      Banda / Frequenza : %-20s | Potenza    : Att %.1f / Max %.1f / Min %.1f dBm\n",
                      ce.bandText[0] ? ce.bandText : "--",
                      ce.lastDbm, ce.peakDbm, ce.minDbm);
            rf.printf("      Spazio & Lobo 16s : Dist.Min %.2fm (Ult %.2fm) | Azimut %03.0f deg (Lobo %u%%)\n",
                      ce.minDistanceM, ce.lastDistanceM, ce.bearingDeg,
                      static_cast<unsigned>(ce.lobeConfidence));
            rf.printf("      Traffico & Tempi  : %lu pacchetti | Max %lu B/s | Vista %s -> %s\n\n",
                      static_cast<unsigned long>(ce.packetCount),
                      static_cast<unsigned long>(ce.maxByteRate),
                      tFirst, tLast);
        }
    }

    rf.flush();
    rf.close();
    releaseSpiAfterSd();

    _summaryDirty       = false;
    _lastSummaryFlushMs = nowMs;
    _lastWriteMs        = nowMs;
    return true;
}

void SdLogger::servicePeriodic(const SignalSource liveSources[], size_t maxLive,
                               const EnvironmentState& env, const ModuleConfig& mods,
                               const FilterConfig& filt, uint32_t nowMs) {
    if (!mods.sdLoggingEnabled || !_online || !_sessionOpened) return;

    // 1) Periodic chronological timeline snapshot every 12 seconds
    if (nowMs - _lastTimelineSnapMs >= PERIODIC_TIMELINE_MS) {
        _lastTimelineSnapMs = nowMs;
        syncLiveFlags(liveSources, maxLive, nowMs);

        prepareSpiForSd();
        File tf = SD.open(_timelinePath, FILE_APPEND);
        if (!tf) {
            _online = false;
            releaseSpiAfterSd();
            return;
        }

        char sessT[16];
        uint32_t elapsed = (nowMs >= _sessionStartMs) ? (nowMs - _sessionStartMs) : 0;
        formatSessionHMS(elapsed, sessT, sizeof(sessT));
        const char* utcStr = (env.gnssTimeValid && env.gnssUtc[0]) ? env.gnssUtc : "--";

        char latBuf[16] = "--", lonBuf[16] = "--";
        if (env.gnssFix) {
            snprintf(latBuf, sizeof(latBuf), "%.6f", env.gnssLat);
            snprintf(lonBuf, sizeof(lonBuf), "%.6f", env.gnssLon);
        }

        uint32_t writtenNow = 0;
        for (size_t i = 0; i < maxLive; ++i) {
            const SignalSource& s = liveSources[i];
            if (!s.active) continue;

            char nm[24], ad[24], pr[20], bd[20];
            sanitizeCsvField(s.label,        nm, sizeof(nm));
            sanitizeCsvField(s.addressOrUid, ad, sizeof(ad));
            sanitizeCsvField(s.protoText,    pr, sizeof(pr));
            sanitizeCsvField(s.bandText,     bd, sizeof(bd));
            int snrDb = static_cast<int>(roundf(s.strengthDbm - env.noiseFloorDbm));

            char line[280];
            snprintf(line, sizeof(line),
                     "%s,%s,PERIODIC,%s,%s,%s,%s,%s,%.1f,%.1f,%.1f,%d,%.2f,%.0f,%u,%lu,%lu,%s,%s,%s",
                     sessT, utcStr, domainTag(s.domain),
                     nm[0] ? nm : "SRC", ad[0] ? ad : "--", pr[0] ? pr : "--", bd[0] ? bd : "--",
                     s.strengthDbm, s.peakDbm, s.minDbm, snrDb,
                     s.distanceM, s.bearingDeg, static_cast<unsigned>(s.lobeConfidence),
                     static_cast<unsigned long>(s.packetCount),
                     static_cast<unsigned long>(s.byteRatePerSec),
                     envName(env.profile), latBuf, lonBuf);
            if (tf.println(line) > 0) ++writtenNow;
        }
        tf.close();
        releaseSpiAfterSd();

        if (writtenNow > 0) {
            _loggedRows  += writtenNow;
            _lastWriteMs  = nowMs;
            _summaryDirty = true;
        }
    }

    // 2) Periodic summary catalog update every 24 seconds when dirty
    if (_summaryDirty && (nowMs - _lastSummaryFlushMs >= AUTO_SUMMARY_MS)) {
        syncLiveFlags(liveSources, maxLive, nowMs);
        writeSummaryFiles(env, mods, filt, nowMs);
    }
}

bool SdLogger::flushFullSnapshotNow(const SignalSource liveSources[], size_t maxLive,
                                    const EnvironmentState& env, const ModuleConfig& mods,
                                    const FilterConfig& filt, uint32_t nowMs) {
    if (!beginOrRemount(env, mods)) return false;

    syncLiveFlags(liveSources, maxLive, nowMs);

    // Append MANUAL_DUMP rows for all currently active sources
    for (size_t i = 0; i < maxLive; ++i) {
        if (!liveSources[i].active) continue;
        ModuleConfig tempMods = mods;
        tempMods.sdLoggingEnabled = true;
        logEventRow("MANUAL_DUMP", liveSources[i], env, tempMods, nowMs);
    }

    return writeSummaryFiles(env, mods, filt, nowMs);
}
