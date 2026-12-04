#include "SdLogger.h"
#include <SD.h>
#include <SPI.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

void SdLogger::prepareSpiForSd() const {
    AdvPins::deselectAllSharedSpiCs();
}

void SdLogger::releaseSpiAfterSd() const {
    // Force SD_CS HIGH and clock 8 dummy SCK cycles so microSD releases MISO (G39) to High-Z
    AdvPins::deselectAllSharedSpiCs();
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    SPI.transfer(0xFF);
    SPI.endTransaction();
}

bool SdLogger::hasSufficientSpace() const {
    uint64_t total = SD.totalBytes();
    if (total == 0ULL) return true;
    uint64_t used = SD.usedBytes();
    return (total > used) && ((total - used) >= MIN_FREE_BYTES);
}

bool SdLogger::isCapGnssActive(const ModuleConfig& mods) {
    return (mods.rearCap == RearCapMode::CAP_LORA1262_U214) && mods.gnssEnabled;
}

bool SdLogger::isWigleCandidate(const SignalSource& src) {
    if (src.wigleAuth == WigleAuthType::NONE) return false;
    if (strlen(src.addressOrUid) != 17) return false;
    return (src.addressOrUid[2] == ':' && src.addressOrUid[5] == ':' &&
            src.addressOrUid[8] == ':' && src.addressOrUid[11] == ':' &&
            src.addressOrUid[14] == ':');
}

float SdLogger::approxDistanceM(double lat1, double lon1, double lat2, double lon2) {
    constexpr double kDegToRad   = 0.017453292519943295;
    constexpr double kEarthRadM  = 6371000.0;
    double dLat = (lat2 - lat1) * kDegToRad;
    double dLon = (lon2 - lon1) * kDegToRad * cos(((lat1 + lat2) * 0.5) * kDegToRad);
    return static_cast<float>(sqrt(dLat * dLat + dLon * dLon) * kEarthRadM);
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

void SdLogger::sanitizeJsonString(const char* in, char* out, size_t outLen) {
    if (outLen == 0) return;
    size_t j = 0;
    for (size_t i = 0; in && in[i] != '\0' && j + 1 < outLen; ++i) {
        unsigned char uc = static_cast<unsigned char>(in[i]);
        if (uc < 32 || uc > 126) continue;
        char c = static_cast<char>(uc);
        if (c == '"' || c == '\\') {
            if (j + 2 >= outLen) break;
            out[j++] = '\\';
            out[j++] = c;
        } else {
            out[j++] = c;
        }
    }
    out[j] = '\0';
}

void SdLogger::sanitizeXmlString(const char* in, char* out, size_t outLen) {
    if (outLen == 0) return;
    size_t j = 0;
    for (size_t i = 0; in && in[i] != '\0' && j + 1 < outLen; ++i) {
        unsigned char uc = static_cast<unsigned char>(in[i]);
        if (uc < 32 || uc > 126) continue;
        const char* esc = nullptr;
        switch (static_cast<char>(uc)) {
            case '&':  esc = "&amp;";  break;
            case '<':  esc = "&lt;";   break;
            case '>':  esc = "&gt;";   break;
            case '"':  esc = "&quot;"; break;
            case '\'': esc = "&apos;"; break;
            default: break;
        }
        if (esc) {
            size_t elen = strlen(esc);
            if (j + elen >= outLen) break;
            memcpy(out + j, esc, elen);
            j += elen;
        } else {
            out[j++] = static_cast<char>(uc);
        }
    }
    out[j] = '\0';
}

bool SdLogger::formatWigleRow(const SignalSource& src, const EnvironmentState& env,
                              uint32_t elapsedMs, char* outLine, size_t outLen) {
    if (!outLine || outLen == 0 || !env.gnssFix || !isWigleCandidate(src)) {
        return false;
    }

    char ssidClean[36] = {0};
    bool isHiddenWifi  = (src.wigleAuth != WigleAuthType::BLE_ADV) &&
                         (strncmp(src.protoText, "Hidden AP", 9) == 0 ||
                          strncmp(src.label, "HIDDEN ", 7) == 0);
    bool isGenericBle  = (src.wigleAuth == WigleAuthType::BLE_ADV) &&
                         (strncmp(src.label, "BLE ", 4) == 0);
    if (!isHiddenWifi && !isGenericBle) {
        sanitizeCsvField(src.label, ssidClean, sizeof(ssidClean));
    }

    char firstSeen[28];
    if (env.gnssTimeValid && strlen(env.gnssUtc) >= 19) {
        snprintf(firstSeen, sizeof(firstSeen), "%.19s", env.gnssUtc);
    } else {
        char hms[16];
        formatSessionHMS(elapsedMs, hms, sizeof(hms));
        snprintf(firstSeen, sizeof(firstSeen), "1970-01-01 %s", hms);
    }

    unsigned ch = 0;
    const char* wType = "BLE";
    if (src.wigleAuth != WigleAuthType::BLE_ADV) {
        ch    = (src.channel >= 1 && src.channel <= 14) ? src.channel : 1u;
        wType = "WIFI";
    }

    int rssiInt  = static_cast<int>(roundf(src.strengthDbm));
    float accVal = (env.gnssAccM > 0.5f) ? env.gnssAccM : 10.0f;

    int n = snprintf(outLine, outLen,
                     "%s,%s,%s,%s,%u,%d,%.6f,%.6f,%.1f,%.1f,%s",
                     src.addressOrUid,
                     ssidClean,
                     SpectrumNames::wigleAuth(src.wigleAuth),
                     firstSeen,
                     ch,
                     rssiInt,
                     env.gnssLat,
                     env.gnssLon,
                     env.gnssAltM,
                     accVal,
                     wType);
    return (n > 0 && static_cast<size_t>(n) < outLen);
}

bool SdLogger::writeTimelineRow(fs::File& tf, const char* eventTag, const SignalSource& src,
                                const EnvironmentState& env, uint32_t nowMs) const {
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
             sessT, utcStr, eventTag ? eventTag : "OBS",
             SpectrumNames::domainShort(src.domain),
             nameClean[0] ? nameClean : "SRC",
             addrClean[0] ? addrClean : "--",
             protoClean[0] ? protoClean : "--",
             bandClean[0] ? bandClean : "--",
             src.strengthDbm, src.peakDbm, src.minDbm, snrDb,
             src.distanceM, src.bearingDeg, static_cast<unsigned>(src.lobeConfidence),
             static_cast<unsigned long>(src.packetCount),
             static_cast<unsigned long>(src.byteRatePerSec),
             SpectrumNames::envProfile(env.profile), latBuf, lonBuf);

    return (tf.println(line) > 0);
}

bool SdLogger::beginOrRemount(const EnvironmentState& env, const ModuleConfig& /*mods*/) {
    prepareSpiForSd();

    if (_online && _sessionOpened) {
        if (SD.cardType() != CARD_NONE && SD.exists("/AETHER_LOGS") && hasSufficientSpace()) {
            _hasError = false;
            releaseSpiAfterSd();
            return true;
        }
        SD.end();
        _online = false;
    }

    if (!SD.begin(AdvPins::SD_CS_PIN, SPI, 20000000U)) {
        releaseSpiAfterSd();
        _online = false;
        if (_sessionOpened) _hasError = true;
        return false;
    }

    if (SD.cardType() == CARD_NONE || !hasSufficientSpace()) {
        bool spaceErr = (SD.cardType() != CARD_NONE);
        SD.end();
        releaseSpiAfterSd();
        _online   = false;
        _hasError = spaceErr || _sessionOpened;
        return false;
    }

    if (!SD.exists("/AETHER_LOGS")) {
        if (!SD.mkdir("/AETHER_LOGS")) {
            SD.end();
            releaseSpiAfterSd();
            _online   = false;
            _hasError = true;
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
            _online   = false;
            _hasError = true;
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

    _online   = true;
    _hasError = false;
    releaseSpiAfterSd();
    return true;
}

int SdLogger::findCatalogSlot(uint32_t uid) const {
    if (uid == 0) return -1;
    for (size_t i = 0; i < MAX_CATALOG; ++i) {
        if (_catalog[i].used && _catalog[i].uid == uid) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

void SdLogger::recordTrackPoint(const EnvironmentState& env) {
    if (!env.gnssFix) return;

    if (_trackCount > 0) {
        const TrackPoint& last = _track[_trackCount - 1];
        if (approxDistanceM(last.lat, last.lon, env.gnssLat, env.gnssLon) < 8.0f) {
            return;
        }
    }

    // Decimate interior breadcrumbs by 2x if capacity is reached, preserving full session path from [0]
    if (_trackCount >= MAX_TRACK_PTS) {
        uint16_t dst = 1;
        for (uint16_t srcIdx = 2; srcIdx < _trackCount; srcIdx += 2) {
            _track[dst++] = _track[srcIdx];
        }
        if ((_trackCount & 1u) == 0u && dst < MAX_TRACK_PTS) {
            _track[dst++] = _track[_trackCount - 1];
        }
        _trackCount = dst;
    }

    _track[_trackCount].lat  = env.gnssLat;
    _track[_trackCount].lon  = env.gnssLon;
    _track[_trackCount].altM = env.gnssAltM;
    ++_trackCount;
    _summaryDirty = true;
}

bool SdLogger::ensureGeoExportOpenLocked(const EnvironmentState& env) {
    if (_geoSessionOpened) return true;
    if (!_online || !_sessionOpened) return false;

    char datePart[16] = {0};
    if (env.gnssTimeValid && strlen(env.gnssUtc) >= 10) {
        snprintf(datePart, sizeof(datePart), "_%.4s%.2s%.2s",
                 env.gnssUtc, env.gnssUtc + 5, env.gnssUtc + 8);
    }

    snprintf(_wiglePath, sizeof(_wiglePath),
             "/AETHER_LOGS/SESS_%04u%s_WIGLE.csv", _sessionId, datePart);
    snprintf(_geojsonPath, sizeof(_geojsonPath),
             "/AETHER_LOGS/SESS_%04u%s_MAP.geojson", _sessionId, datePart);
    snprintf(_kmlPath, sizeof(_kmlPath),
             "/AETHER_LOGS/SESS_%04u%s_MAP.kml", _sessionId, datePart);

    File wf = SD.open(_wiglePath, FILE_WRITE);
    if (!wf) {
        return false;
    }
    wf.println("WigleWifi-1.4,appRelease=2.4,model=Cardputer-Adv,release=ESP32-S3,"
               "device=AETHER-ADV,display=ST7789-240x135,board=M5Stack-K132-Adv,brand=M5Stack");
    wf.println("MAC,SSID,AuthMode,FirstSeen,Channel,RSSI,CurrentLatitude,CurrentLongitude,"
               "AltitudeMeters,AccuracyMeters,Type");
    wf.flush();
    wf.close();

    _geoSessionOpened = true;
    _summaryDirty     = true;
    return true;
}

bool SdLogger::shouldLogWigleForSource(const SignalSource& src, const EnvironmentState& env) const {
    if (!env.gnssFix || !isWigleCandidate(src)) return false;
    int slot = findCatalogSlot(src.uid);
    if (slot < 0) return true;
    const CatalogEntry& ce = _catalog[slot];
    if (!ce.wigleLogged) return true;
    if (src.strengthDbm >= ce.lastWigleDbm + 4.0f) return true;
    return (approxDistanceM(ce.lastWigleLat, ce.lastWigleLon, env.gnssLat, env.gnssLon) >= 10.0f);
}

void SdLogger::markWigleLogged(uint32_t uid, float dbm, double lat, double lon) {
    int slot = findCatalogSlot(uid);
    if (slot < 0) return;
    CatalogEntry& ce = _catalog[slot];
    ce.wigleLogged   = true;
    if (dbm > ce.lastWigleDbm) ce.lastWigleDbm = dbm;
    ce.lastWigleLat  = lat;
    ce.lastWigleLon  = lon;
}

bool SdLogger::appendWigleBatchLocked(const SignalSource liveSources[], size_t maxLive,
                                      const EnvironmentState& env, uint32_t nowMs) {
    if (!env.gnssFix) return true;
    if (!ensureGeoExportOpenLocked(env)) return false;

    uint32_t pendingCnt = 0;
    for (size_t i = 0; i < maxLive; ++i) {
        if (liveSources[i].active && shouldLogWigleForSource(liveSources[i], env)) {
            ++pendingCnt;
        }
    }
    if (pendingCnt == 0) return true;

    File wf = SD.open(_wiglePath, FILE_APPEND);
    if (!wf) return false;

    uint32_t elapsed = (nowMs >= _sessionStartMs) ? (nowMs - _sessionStartMs) : 0;
    uint32_t wrote   = 0;
    char wline[200];
    for (size_t i = 0; i < maxLive; ++i) {
        const SignalSource& s = liveSources[i];
        if (!s.active || !shouldLogWigleForSource(s, env)) continue;
        if (formatWigleRow(s, env, elapsed, wline, sizeof(wline)) && wf.println(wline) > 0) {
            markWigleLogged(s.uid, s.strengthDbm, env.gnssLat, env.gnssLon);
            ++wrote;
        }
    }
    wf.flush();
    wf.close();

    _wigleRows += wrote;
    return true;
}

bool SdLogger::writeGeoJsonAndKmlLocked(const EnvironmentState& env) {
    if (_geoPointCount == 0 && _trackCount == 0) return true;
    if (!ensureGeoExportOpenLocked(env)) return false;

    // 1) RFC 7946 GeoJSON FeatureCollection (coordinates MUST be [longitude, latitude, altitude])
    File gj = SD.open(_geojsonPath, FILE_WRITE);
    if (!gj) return false;

    gj.printf("{\n  \"type\": \"FeatureCollection\",\n  \"name\": \"AETHER_SESS_%04u\",\n  \"features\": [\n",
              _sessionId);

    bool firstFeat = true;
    if (_trackCount >= 2) {
        gj.print("    {\n      \"type\": \"Feature\",\n"
                 "      \"geometry\": {\"type\": \"LineString\", \"coordinates\": [");
        for (uint16_t t = 0; t < _trackCount; ++t) {
            if (t > 0) gj.print(", ");
            gj.printf("[%.6f, %.6f, %.1f]", _track[t].lon, _track[t].lat, _track[t].altM);
        }
        gj.printf("]},\n      \"properties\": {\"name\": \"Traccia GNSS SESS_%04u\", "
                  "\"points\": %u, \"stroke\": \"#38bdf8\", \"stroke-width\": 3}\n    }",
                  _sessionId, static_cast<unsigned>(_trackCount));
        firstFeat = false;
    } else if (_trackCount == 1) {
        gj.printf("    {\n      \"type\": \"Feature\",\n"
                  "      \"geometry\": {\"type\": \"Point\", \"coordinates\": [%.6f, %.6f, %.1f]},\n"
                  "      \"properties\": {\"name\": \"Posizione Operatore GNSS\", \"marker-color\": \"#60a5fa\"}\n    }",
                  _track[0].lon, _track[0].lat, _track[0].altM);
        firstFeat = false;
    }

    for (size_t i = 0; i < MAX_CATALOG; ++i) {
        const CatalogEntry& ce = _catalog[i];
        if (!ce.used || !ce.hasGnssPos) continue;

        char jName[48], jAddr[44], jProto[36], jBand[32];
        sanitizeJsonString(ce.label[0] ? ce.label : "SRC", jName, sizeof(jName));
        sanitizeJsonString(ce.addressOrUid[0] ? ce.addressOrUid : "--", jAddr, sizeof(jAddr));
        sanitizeJsonString(ce.protoText[0] ? ce.protoText : "--", jProto, sizeof(jProto));
        sanitizeJsonString(ce.bandText[0] ? ce.bandText : "--", jBand, sizeof(jBand));

        if (!firstFeat) gj.print(",\n");
        firstFeat = false;

        gj.printf("    {\n      \"type\": \"Feature\",\n"
                  "      \"geometry\": {\"type\": \"Point\", \"coordinates\": [%.6f, %.6f, %.1f]},\n"
                  "      \"properties\": {\n"
                  "        \"name\": \"%s\",\n"
                  "        \"id\": \"%s\",\n"
                  "        \"domain\": \"%s\",\n"
                  "        \"protocol\": \"%s\",\n"
                  "        \"auth\": \"%s\",\n"
                  "        \"band\": \"%s\",\n"
                  "        \"freq_or_wave\": %.2f,\n"
                  "        \"peak_dbm\": %.1f,\n"
                  "        \"last_dbm\": %.1f,\n"
                  "        \"min_dist_m\": %.2f,\n"
                  "        \"bearing_deg\": %.0f,\n"
                  "        \"lobe_pct\": %u,\n"
                  "        \"packets\": %lu,\n"
                  "        \"status\": \"%s\",\n"
                  "        \"marker-color\": \"%s\"\n"
                  "      }\n    }",
                  ce.gnssLon, ce.gnssLat, ce.gnssAltM,
                  jName, jAddr, SpectrumNames::domainShort(ce.domain),
                  jProto, SpectrumNames::wigleAuth(ce.wigleAuth), jBand,
                  ce.freqOrWave, ce.peakDbm, ce.lastDbm, ce.minDistanceM,
                  ce.bearingDeg, static_cast<unsigned>(ce.lobeConfidence),
                  static_cast<unsigned long>(ce.packetCount),
                  ce.currentlyActive ? "ATTIVA" : "SCADUTA",
                  SpectrumNames::domainHexColor(ce.domain));
    }

    gj.println("\n  ]\n}");
    gj.flush();
    gj.close();

    // 2) OGC KML 2.2 Document for Google Earth / ATAK / Organic Maps (lon,lat,alt)
    File kf = SD.open(_kmlPath, FILE_WRITE);
    if (!kf) return false;

    kf.println("<?xml version=\"1.0\" encoding=\"UTF-8\"?>");
    kf.println("<kml xmlns=\"http://www.opengis.net/kml/2.2\">");
    kf.println("<Document>");
    kf.printf ("  <name>AETHER ADV SESS_%04u</name>\n", _sessionId);

    for (uint8_t d = 1; d < static_cast<uint8_t>(SignalDomain::COUNT); ++d) {
        SignalDomain dom = static_cast<SignalDomain>(d);
        kf.printf("  <Style id=\"dom_%u\"><IconStyle><color>%s</color><scale>1.1</scale></IconStyle></Style>\n",
                  static_cast<unsigned>(d), SpectrumNames::domainKmlColor(dom));
    }
    kf.println("  <Style id=\"gnss_track\"><LineStyle><color>fff8bd38</color><width>3</width></LineStyle></Style>");

    if (_trackCount >= 2) {
        kf.println("  <Placemark>");
        kf.printf ("    <name>Traccia GNSS SESS_%04u (%u pt)</name>\n",
                   _sessionId, static_cast<unsigned>(_trackCount));
        kf.println("    <styleUrl>#gnss_track</styleUrl>");
        kf.print  ("    <LineString><tessellate>1</tessellate><coordinates>");
        for (uint16_t t = 0; t < _trackCount; ++t) {
            if (t > 0) kf.print(' ');
            kf.printf("%.6f,%.6f,%.1f", _track[t].lon, _track[t].lat, _track[t].altM);
        }
        kf.println("</coordinates></LineString>");
        kf.println("  </Placemark>");
    }

    for (size_t i = 0; i < MAX_CATALOG; ++i) {
        const CatalogEntry& ce = _catalog[i];
        if (!ce.used || !ce.hasGnssPos) continue;

        char xName[80], xAddr[80], xProto[64], xBand[56];
        sanitizeXmlString(ce.label[0] ? ce.label : "SORGENTE", xName, sizeof(xName));
        sanitizeXmlString(ce.addressOrUid[0] ? ce.addressOrUid : "--", xAddr, sizeof(xAddr));
        sanitizeXmlString(ce.protoText[0] ? ce.protoText : "--", xProto, sizeof(xProto));
        sanitizeXmlString(ce.bandText[0] ? ce.bandText : "--", xBand, sizeof(xBand));

        kf.println("  <Placemark>");
        kf.printf ("    <name>[%s] %s</name>\n", SpectrumNames::domainShort(ce.domain), xName);
        kf.printf ("    <styleUrl>#dom_%u</styleUrl>\n", static_cast<unsigned>(ce.domain));
        kf.printf ("    <description>ID/MAC: %s | Prot: %s | Banda: %s | Max: %.1f dBm (Ult: %.1f dBm) | "
                   "Dist.Min: %.2fm | Azimut: %.0fd (Lobo %u%%) | Pkt: %lu</description>\n",
                   xAddr, xProto, xBand, ce.peakDbm, ce.lastDbm, ce.minDistanceM,
                   ce.bearingDeg, static_cast<unsigned>(ce.lobeConfidence),
                   static_cast<unsigned long>(ce.packetCount));
        kf.printf ("    <Point><coordinates>%.6f,%.6f,%.1f</coordinates></Point>\n",
                   ce.gnssLon, ce.gnssLat, ce.gnssAltM);
        kf.println("  </Placemark>");
    }

    kf.println("</Document>");
    kf.println("</kml>");
    kf.flush();
    kf.close();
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

    const bool canGeolocate = env.gnssFix && (src.domain != SignalDomain::GNSS_L1);

    if (slot < 0) {
        slot = (freeSlot >= 0) ? freeSlot : oldestSlot;
        CatalogEntry& ce   = _catalog[slot];
        if (!ce.used && _catalogCount < MAX_CATALOG) {
            ++_catalogCount;
        } else if (ce.used && ce.hasGnssPos && _geoPointCount > 0) {
            --_geoPointCount;
        }
        ce                 = CatalogEntry{};
        ce.used            = true;
        ce.currentlyActive = true;
        ce.uid             = src.uid;
        ce.domain          = src.domain;
        ce.wigleAuth       = src.wigleAuth;
        ce.channel         = src.channel;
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
        if (canGeolocate) {
            ce.hasGnssPos  = true;
            ce.peakGnssDbm = src.strengthDbm;
            ce.gnssLat     = env.gnssLat;
            ce.gnssLon     = env.gnssLon;
            ce.gnssAltM    = env.gnssAltM;
            ce.gnssAccM    = env.gnssAccM;
            ++_geoPointCount;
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
    if (src.wigleAuth != WigleAuthType::NONE) {
        ce.wigleAuth = src.wigleAuth;
    }
    if (src.channel > 0) {
        ce.channel = src.channel;
    }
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

    // Anchor catalog GIS coordinates at strongest-RSSI point of closest approach
    if (canGeolocate) {
        if (!ce.hasGnssPos) {
            ce.hasGnssPos  = true;
            ce.peakGnssDbm = src.strengthDbm;
            ce.gnssLat     = env.gnssLat;
            ce.gnssLon     = env.gnssLon;
            ce.gnssAltM    = env.gnssAltM;
            ce.gnssAccM    = env.gnssAccM;
            ++_geoPointCount;
        } else if (src.strengthDbm >= ce.peakGnssDbm) {
            ce.peakGnssDbm = src.strengthDbm;
            ce.gnssLat     = env.gnssLat;
            ce.gnssLon     = env.gnssLon;
            ce.gnssAltM    = env.gnssAltM;
            ce.gnssAccM    = env.gnssAccM;
        }
    }
    _summaryDirty = true;
}

bool SdLogger::logEventRow(const char* eventTag, const SignalSource& src,
                           const EnvironmentState& env, const ModuleConfig& mods, uint32_t nowMs) {
    if (!mods.sdLoggingEnabled || !_online || !_sessionOpened) return false;

    if (isCapGnssActive(mods) && env.gnssFix) {
        recordTrackPoint(env);
    }

    prepareSpiForSd();
    File tf = SD.open(_timelinePath, FILE_APPEND);
    if (!tf) {
        _online   = false;
        _hasError = true;
        releaseSpiAfterSd();
        return false;
    }

    bool ok = writeTimelineRow(tf, eventTag, src, env, nowMs);
    tf.close();

    // Automatically mirror newly sighted Wi-Fi AP / BLE emitters to WiGLE CSV when Cap U214 GNSS has fix
    if (ok && isCapGnssActive(mods) && shouldLogWigleForSource(src, env)) {
        if (ensureGeoExportOpenLocked(env)) {
            File wf = SD.open(_wiglePath, FILE_APPEND);
            if (wf) {
                uint32_t elapsed = (nowMs >= _sessionStartMs) ? (nowMs - _sessionStartMs) : 0;
                char wline[200];
                if (formatWigleRow(src, env, elapsed, wline, sizeof(wline)) && wf.println(wline) > 0) {
                    markWigleLogged(src.uid, src.strengthDbm, env.gnssLat, env.gnssLon);
                    ++_wigleRows;
                }
                wf.close();
            }
        }
    }

    releaseSpiAfterSd();

    if (ok) {
        ++_loggedRows;
        _lastWriteMs  = nowMs;
        _summaryDirty = true;
        _hasError     = false;
    } else {
        _online   = false;
        _hasError = true;
    }
    return ok;
}

void SdLogger::syncLiveFlags(const SignalSource liveSources[], size_t maxLive,
                             const EnvironmentState& env, uint32_t nowMs) {
    for (size_t c = 0; c < MAX_CATALOG; ++c) {
        if (!_catalog[c].used) continue;
        bool activeNow = false;
        for (size_t i = 0; i < maxLive; ++i) {
            if (liveSources[i].active && liveSources[i].uid == _catalog[c].uid) {
                activeNow = true;
                bool dummy1 = false, dummy2 = false;
                observeSource(liveSources[i], env, nowMs, dummy1, dummy2);
                break;
            }
        }
        _catalog[c].currentlyActive = activeNow;
    }
}

bool SdLogger::writeSummaryFiles(const EnvironmentState& env, const ModuleConfig& mods,
                                 const FilterConfig& filt, uint32_t nowMs) {
    if (!_online || !_sessionOpened) return false;

    if (isCapGnssActive(mods) && env.gnssFix) {
        recordTrackPoint(env);
    }

    prepareSpiForSd();
    if (!hasSufficientSpace()) {
        _online   = false;
        _hasError = true;
        releaseSpiAfterSd();
        return false;
    }

    // 1) Write spreadsheet-ready SESS_XXXX_SUMMARY.csv
    File cf = SD.open(_summaryCsvPath, FILE_WRITE);
    if (!cf) {
        _online   = false;
        _hasError = true;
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
                 SpectrumNames::domainShort(ce.domain), nm, ad, pr, bd,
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

    // 2) Automatic GeoJSON + KML map generation when Cap LoRa-1262 + GNSS (U214) is active
    if (isCapGnssActive(mods) && (_geoPointCount > 0 || _trackCount > 0)) {
        writeGeoJsonAndKmlLocked(env);
    }

    // 3) Write structured, human-readable Italian field report SESS_XXXX_SUMMARY.txt
    File rf = SD.open(_summaryTxtPath, FILE_WRITE);
    if (!rf) {
        _online   = false;
        _hasError = true;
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
    rf.printf (" AETHER // ADV v2.4 - REPORT RIEPILOGATIVO SESSIONE SESS_%04u\n", _sessionId);
    rf.println(" Dispositivo: M5Stack Cardputer-Adv (ESP32-S3 Dual-Core)");
    rf.println("==============================================================================");
    rf.printf (" Durata Sessione : %s\n", upBuf);
    rf.printf (" Data/Ora GNSS   : %s\n", (env.gnssTimeValid && env.gnssUtc[0]) ? env.gnssUtc : "Non disponibile (tempo relativo)");
    if (env.gnssFix) {
        rf.printf(" Coordinate GNSS : Lat %.6f, Lon %.6f, Alt %.1f m (%u sat, +/-%.1f m)\n",
                  env.gnssLat, env.gnssLon, env.gnssAltM, env.gnssSats, env.gnssAccM);
    }
    if (_geoSessionOpened) {
        rf.printf(" Export GIS/WiGLE: WIGLE.csv (%lu obs) + MAP.geojson + MAP.kml (%u sorg., %u pt)\n",
                  static_cast<unsigned long>(_wigleRows),
                  static_cast<unsigned>(_geoPointCount),
                  static_cast<unsigned>(_trackCount));
    }
    rf.printf (" Profilo Ambiente: %s | Noise Floor: %.1f dBm | Squelch: %d dBm (%s)\n",
               SpectrumNames::envProfile(env.profile), env.noiseFloorDbm, env.squelchDbm,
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
        rf.printf (" [%s] %s (%u sorgenti)\n",
                   SpectrumNames::domainShort(dom), SpectrumNames::domainFullTitle(dom), domCount);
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
            if (ce.hasGnssPos) {
                rf.printf("      Posizione Picco   : Lat %.6f, Lon %.6f (Alt %.1f m @ %.1f dBm)\n",
                          ce.gnssLat, ce.gnssLon, ce.gnssAltM, ce.peakGnssDbm);
            }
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
    _hasError           = false;
    _lastSummaryFlushMs = nowMs;
    _lastWriteMs        = nowMs;
    return true;
}

void SdLogger::servicePeriodic(const SignalSource liveSources[], size_t maxLive,
                               const EnvironmentState& env, const ModuleConfig& mods,
                               const FilterConfig& filt, uint32_t nowMs) {
    if (!mods.sdLoggingEnabled || !_online || !_sessionOpened) return;

    // 1) Periodic chronological timeline (& WiGLE wardriving) snapshot every 12 seconds
    if (nowMs - _lastTimelineSnapMs >= PERIODIC_TIMELINE_MS) {
        _lastTimelineSnapMs = nowMs;
        if (isCapGnssActive(mods) && env.gnssFix) {
            recordTrackPoint(env);
        }
        syncLiveFlags(liveSources, maxLive, env, nowMs);

        prepareSpiForSd();
        if (!hasSufficientSpace()) {
            _online   = false;
            _hasError = true;
            releaseSpiAfterSd();
            return;
        }
        File tf = SD.open(_timelinePath, FILE_APPEND);
        if (!tf) {
            _online   = false;
            _hasError = true;
            releaseSpiAfterSd();
            return;
        }

        uint32_t writtenNow = 0;
        for (size_t i = 0; i < maxLive; ++i) {
            if (!liveSources[i].active) continue;
            if (writeTimelineRow(tf, "PERIODIC", liveSources[i], env, nowMs)) {
                ++writtenNow;
            }
        }
        tf.close();

        if (isCapGnssActive(mods) && env.gnssFix) {
            appendWigleBatchLocked(liveSources, maxLive, env, nowMs);
        }
        releaseSpiAfterSd();

        if (writtenNow > 0 || (isCapGnssActive(mods) && env.gnssFix)) {
            _loggedRows  += writtenNow;
            _lastWriteMs  = nowMs;
            _summaryDirty = true;
            _hasError     = false;
        }
    }

    // 2) Periodic summary + GeoJSON/KML catalog update every 24 seconds when dirty
    if (_summaryDirty && (nowMs - _lastSummaryFlushMs >= AUTO_SUMMARY_MS)) {
        syncLiveFlags(liveSources, maxLive, env, nowMs);
        writeSummaryFiles(env, mods, filt, nowMs);
    }
}

bool SdLogger::flushFullSnapshotNow(const SignalSource liveSources[], size_t maxLive,
                                    const EnvironmentState& env, const ModuleConfig& mods,
                                    const FilterConfig& filt, uint32_t nowMs) {
    if (!beginOrRemount(env, mods)) {
        _hasError = true;
        return false;
    }

    if (isCapGnssActive(mods) && env.gnssFix) {
        recordTrackPoint(env);
    }
    syncLiveFlags(liveSources, maxLive, env, nowMs);

    // Batch-append MANUAL_DUMP rows (& WiGLE rows if GNSS active) in a single SPI cycle
    prepareSpiForSd();
    File tf = SD.open(_timelinePath, FILE_APPEND);
    if (!tf) {
        _online   = false;
        _hasError = true;
        releaseSpiAfterSd();
        return false;
    }

    uint32_t writtenNow = 0;
    for (size_t i = 0; i < maxLive; ++i) {
        if (!liveSources[i].active) continue;
        if (writeTimelineRow(tf, "MANUAL_DUMP", liveSources[i], env, nowMs)) {
            ++writtenNow;
        }
    }
    tf.flush();
    tf.close();

    if (isCapGnssActive(mods) && env.gnssFix) {
        appendWigleBatchLocked(liveSources, maxLive, env, nowMs);
    }
    releaseSpiAfterSd();

    if (writtenNow > 0) {
        _loggedRows += writtenNow;
        _lastWriteMs = nowMs;
    }

    return writeSummaryFiles(env, mods, filt, nowMs);
}
