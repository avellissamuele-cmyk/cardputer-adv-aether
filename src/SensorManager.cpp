#include "SensorManager.h"
#include <M5Cardputer.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <NimBLEDevice.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {

SensorManager*    g_activeMgr   = nullptr;
portMUX_TYPE      g_rfRingMux   = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t g_irEdgeTicks = 0;

// Interleaved 2.4 GHz hop table prioritizing non-overlapping 1/6/11 evenly
constexpr uint8_t kWifiHopOrder[13] = {1, 6, 11, 2, 7, 12, 3, 8, 13, 4, 9, 5, 10};

void IRAM_ATTR onIrReceiverEdge() {
    g_irEdgeTicks = g_irEdgeTicks + 1;
}

uint32_t fnv1aBytes(const uint8_t* data, size_t len) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < len; ++i) {
        h ^= data[i];
        h *= 16777619u;
    }
    return h;
}

uint32_t fnv1aStr(const char* str) {
    uint32_t h = 2166136261u;
    while (str && *str) {
        h ^= static_cast<uint8_t>(*str++);
        h *= 16777619u;
    }
    return h;
}

float wrapAngle360(float deg) {
    while (deg < 0.0f)   deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

void sanitizeAsciiLabel(const uint8_t* src, size_t srcLen, char* dst, size_t dstSize) {
    if (dstSize == 0) return;
    size_t out = 0;
    for (size_t i = 0; i < srcLen && out + 1 < dstSize; ++i) {
        uint8_t c = src[i];
        if (c >= 32 && c <= 126) {
            dst[out++] = static_cast<char>(c);
        }
    }
    dst[out] = '\0';
}

// ============================================================================
// ESP-IDF 802.11 PROMISCUOUS PACKET CLASSIFIER (Runs on Wi-Fi Core 0 Task)
// Detects: Access Points, Hidden SSIDs, Smartphones, IoT Clients, Wi-Fi Video
//          Streams, Drones/RemoteID, Wi-Fi Direct/P2P, and ESP-NOW!
// ============================================================================
void onWifiPromiscuousPacket(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (!g_activeMgr || !buf) return;
    if (type != WIFI_PKT_MGMT && type != WIFI_PKT_DATA) return;

    const auto* pkt     = static_cast<const wifi_promiscuous_pkt_t*>(buf);
    const auto& rx      = pkt->rx_ctrl;
    const uint16_t slen = rx.sig_len;
    if (slen < 24) return;

    const uint8_t* p       = pkt->payload;
    const uint8_t  fc0     = p[0];
    const uint8_t  fc1     = p[1];
    const uint8_t  ftype   = (fc0 >> 2) & 0x03;
    const uint8_t  subtype = (fc0 >> 4) & 0x0F;

    // Addr2 (offset 10..15) is the physical IEEE 802.11 Transmitter Address (TA)
    const uint8_t* ta = p + 10;
    // Reject multicast/corrupt source MACs (bit 0 == 1), keep locally-administered smartphone MACs (bit 1 == 1)
    if ((ta[0] & 0x01) != 0) return;

    uint8_t ch = (rx.channel >= 1 && rx.channel <= 14) ? static_cast<uint8_t>(rx.channel) : 1;
    int8_t  nf = rx.noise_floor;
    if (nf > -40 && nf < 0) nf = static_cast<int8_t>(nf * 4); // Normalize quarter-dBm if needed
    if (nf < -108 || nf > -60) nf = -96;

    char    lbl[18]        = {0};
    bool    hasRealName    = false;
    bool    highRateCand   = false;
    int8_t  refRssiAt1m    = -45;

    if (ftype == 0) {
        // --- MANAGEMENT FRAMES ---
        if (subtype == 8 || subtype == 5) {
            // Beacon (8) or Probe Response (5): tagged IEs start at byte 36
            refRssiAt1m = -44;
            int maxOff  = static_cast<int>(slen) - 4;
            if (maxOff > 224) maxOff = 224;
            int pos = 36;
            bool sawSsid = false;
            while (pos + 2 <= maxOff) {
                uint8_t tag = p[pos];
                uint8_t len = p[pos + 1];
                if (pos + 2 + len > maxOff) break;
                if (tag == 0 && !sawSsid) {
                    sawSsid = true;
                    if (len > 0 && len <= 32 && p[pos + 2] != 0) {
                        sanitizeAsciiLabel(p + pos + 2, len, lbl, sizeof(lbl));
                        if (lbl[0] != '\0') hasRealName = true;
                    } else {
                        snprintf(lbl, sizeof(lbl), "HIDDEN %02X:%02X", ta[4], ta[5]);
                        hasRealName = true;
                    }
                } else if (tag == 3 && len == 1 && p[pos + 2] >= 1 && p[pos + 2] <= 14) {
                    ch = p[pos + 2];
                } else if (tag == 221 && len >= 4) {
                    const uint8_t* oui = p + pos + 2;
                    // DJI (60:60:1F), ASTM OpenDroneID (FA:0B:BC), Parrot (90:3A:E6)
                    if ((oui[0] == 0x60 && oui[1] == 0x60 && oui[2] == 0x1F) ||
                        (oui[0] == 0xFA && oui[1] == 0x0B && oui[2] == 0xBC) ||
                        (oui[0] == 0x90 && oui[1] == 0x3A && oui[2] == 0xE6)) {
                        snprintf(lbl, sizeof(lbl), "DRONE %02X:%02X", ta[4], ta[5]);
                        hasRealName = true;
                        refRssiAt1m = -40;
                    }
                }
                pos += 2 + len;
            }
            if (lbl[0] == '\0') {
                snprintf(lbl, sizeof(lbl), "AP %02X:%02X:%02X", ta[3], ta[4], ta[5]);
            }
        } else if (subtype == 4) {
            // Probe Request: Smartphone / Laptop / unassociated IoT node
            refRssiAt1m = -49;
            if (ta[0] & 0x02) {
                snprintf(lbl, sizeof(lbl), "SMARTPH %02X:%02X", ta[4], ta[5]);
            } else {
                snprintf(lbl, sizeof(lbl), "CLIENT %02X:%02X", ta[4], ta[5]);
            }
        } else if (subtype == 13 && slen >= 30) {
            // Action Frame: check Vendor-Specific (0x7F) for ESP-NOW / P2P / Drone
            uint8_t cat = p[24];
            if (cat == 0x7F) {
                const uint8_t* oui = p + 25;
                if ((oui[0] == 0x18 && oui[1] == 0xFE && oui[2] == 0x34) ||
                    (oui[0] == 0x24 && oui[1] == 0x0A && oui[2] == 0xC4) ||
                    (oui[0] == 0x30 && oui[1] == 0xAE && oui[2] == 0xA4) ||
                    (oui[0] == 0x7C && oui[1] == 0xDF && oui[2] == 0xA1)) {
                    snprintf(lbl, sizeof(lbl), "ESP-NOW %02X:%02X", ta[4], ta[5]);
                    hasRealName = true;
                    refRssiAt1m = -46;
                } else if (oui[0] == 0x50 && oui[1] == 0x6F && oui[2] == 0x9A) {
                    snprintf(lbl, sizeof(lbl), "WIFI-P2P %02X:%02X", ta[4], ta[5]);
                    hasRealName = true;
                } else if ((oui[0] == 0x60 && oui[1] == 0x60 && oui[2] == 0x1F) ||
                           (oui[0] == 0xFA && oui[1] == 0x0B && oui[2] == 0xBC)) {
                    snprintf(lbl, sizeof(lbl), "DRONE %02X:%02X", ta[4], ta[5]);
                    hasRealName = true;
                    refRssiAt1m = -40;
                } else {
                    return;
                }
            } else {
                return;
            }
        } else {
            return;
        }
    } else if (ftype == 2) {
        // --- DATA FRAMES (Clients, Hidden IoT, Video Cameras, FPV Links, Mesh) ---
        bool toDs   = (fc1 & 0x01) != 0;
        bool fromDs = (fc1 & 0x02) != 0;
        highRateCand = (slen >= 520);

        if (!toDs && fromDs) {
            // Transmitted by AP (updates AP RSSI at 20-40 Hz without overwriting learned SSID)
            refRssiAt1m = -44;
            snprintf(lbl, sizeof(lbl), "AP %02X:%02X:%02X", ta[3], ta[4], ta[5]);
        } else if (toDs && !fromDs) {
            // Transmitted by associated Smartphone / IoT Sensor / IP Camera
            refRssiAt1m = -48;
            if (ta[0] & 0x02) {
                snprintf(lbl, sizeof(lbl), "MOB STA %02X:%02X", ta[4], ta[5]);
            } else {
                snprintf(lbl, sizeof(lbl), "IOT/STA %02X:%02X", ta[4], ta[5]);
            }
        } else if (!toDs && !fromDs) {
            // IBSS / Raw Wi-Fi Broadcast / FPV Drone Digital Video
            refRssiAt1m  = -43;
            highRateCand = true;
            snprintf(lbl, sizeof(lbl), "FPV/RAW %02X:%02X", ta[4], ta[5]);
        } else {
            // 4-Address WDS Mesh
            refRssiAt1m = -44;
            snprintf(lbl, sizeof(lbl), "MESH %02X:%02X:%02X", ta[3], ta[4], ta[5]);
        }
    }

    float freqMHz = (ch == 14) ? 2484.0f : static_cast<float>(2407 + ch * 5);
    uint32_t uid  = fnv1aBytes(ta, 6);
    g_activeMgr->pushRfCallbackEvent(uid, SignalDomain::MW_2G4, lbl, hasRealName,
                                     ch, freqMHz, rx.rssi, refRssiAt1m, nf, slen, highRateCand);
}

// ============================================================================
// NIMBLE CONTINUOUS ASYNC BLE 5.0 CALLBACKS (Zero Blocking, Low RAM)
// ============================================================================
class AetherNimBleCallbacks : public NimBLEScanCallbacks {
public:
    void onResult(const NimBLEAdvertisedDevice* dev) override {
        if (!g_activeMgr || !dev) return;

        int8_t rssi = dev->getRSSI();
        int8_t ref1m = -53;
        if (dev->haveTXPower()) {
            int txp = static_cast<int>(dev->getTXPower());
            if (txp >= -30 && txp <= 20) {
                ref1m = static_cast<int8_t>(constrain(txp - 41, -68, -42));
            }
        }

        std::string addrStr = dev->getAddress().toString();
        uint32_t uid = fnv1aStr(addrStr.c_str()) ^ 0xB1E50000u;

        char lbl[18]     = {0};
        bool hasRealName = false;

        if (dev->haveName()) {
            const std::string& nm = dev->getName();
            if (!nm.empty()) {
                sanitizeAsciiLabel(reinterpret_cast<const uint8_t*>(nm.data()), nm.size(), lbl, sizeof(lbl));
                if (lbl[0] != '\0') hasRealName = true;
            }
        }

        if (!hasRealName && dev->haveManufacturerData()) {
            std::string mfg = dev->getManufacturerData(0);
            if (mfg.size() >= 2) {
                uint16_t cid = static_cast<uint8_t>(mfg[0]) | (static_cast<uint16_t>(static_cast<uint8_t>(mfg[1])) << 8);
                const char* tail = (addrStr.size() >= 5) ? (addrStr.c_str() + addrStr.size() - 5) : "";
                if (cid == 0x004C) {
                    uint8_t sub = (mfg.size() >= 3) ? static_cast<uint8_t>(mfg[2]) : 0;
                    if (sub == 0x12 || sub == 0x07) {
                        snprintf(lbl, sizeof(lbl), "%s %s", (sub == 0x12) ? "AIRTAG" : "AIRPODS", tail);
                    } else {
                        snprintf(lbl, sizeof(lbl), "APPLE %s", tail);
                    }
                    hasRealName = true;
                } else if (cid == 0x0075) {
                    snprintf(lbl, sizeof(lbl), "SAMSUNG %s", tail);
                    hasRealName = true;
                } else if (cid == 0x0006) {
                    snprintf(lbl, sizeof(lbl), "MSFT %s", tail);
                    hasRealName = true;
                } else if (cid == 0x00E0) {
                    snprintf(lbl, sizeof(lbl), "GOOGLE %s", tail);
                    hasRealName = true;
                }
            }
        }

        if (!hasRealName && dev->haveServiceUUID()) {
            std::string su = dev->getServiceUUID(0).toString();
            if (strstr(su.c_str(), "feaa") || strstr(su.c_str(), "FEAA")) {
                snprintf(lbl, sizeof(lbl), "EDDYSTONE");
                hasRealName = true;
            } else if (strstr(su.c_str(), "feed") || strstr(su.c_str(), "FEED")) {
                snprintf(lbl, sizeof(lbl), "TILE TAG");
                hasRealName = true;
            }
        }

        if (lbl[0] == '\0') {
            const char* tail = (addrStr.size() >= 8) ? (addrStr.c_str() + addrStr.size() - 8) : addrStr.c_str();
            snprintf(lbl, sizeof(lbl), "BLE %s", tail);
        }

        g_activeMgr->pushRfCallbackEvent(uid, SignalDomain::MW_2G4, lbl, hasRealName,
                                         0, 2440.0f, rssi, ref1m, 0, 38, false);
    }

    void onScanEnd(const NimBLEScanResults& /*results*/, int /*reason*/) override {
        if (!g_activeMgr) return;
        const auto& m = g_activeMgr->modules();
        if (m.ble24gEnabled && !m.scanPaused) {
            NimBLEScan* s = NimBLEDevice::getScan();
            if (s && !s->isScanning()) {
                s->start(0, false, true);
            }
        }
    }
};

AetherNimBleCallbacks g_bleScanCallbacks;

} // namespace

// ============================================================================
// SENSOR MANAGER IMPLEMENTATION
// ============================================================================

SensorManager::SensorManager() : _extSerial(1) {
    _inI2cMutex = xSemaphoreCreateRecursiveMutex();
    _stateMutex = xSemaphoreCreateMutex();
    for (int i = 0; i < 32; ++i) _subGhzSweepDbm[i] = -102;
}

void SensorManager::lockInI2C() {
    if (_inI2cMutex) xSemaphoreTakeRecursive(_inI2cMutex, portMAX_DELAY);
}

void SensorManager::unlockInI2C() {
    if (_inI2cMutex) xSemaphoreGiveRecursive(_inI2cMutex);
}

void SensorManager::deselectAllSpi() {
    pinMode(AdvPins::SD_CS_PIN, OUTPUT);
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
    pinMode(AdvPins::EXT_PIN13_G5, OUTPUT);
    digitalWrite(AdvPins::EXT_PIN13_G5, HIGH);
    pinMode(AdvPins::EXT_PIN5_G6, OUTPUT);
    digitalWrite(AdvPins::EXT_PIN5_G6, HIGH);
}

bool SensorManager::probeI2C(uint8_t addr, bool useExI2C) {
    if (!useExI2C) {
        lockInI2C();
        bool ok = M5.In_I2C.scanID(addr, 400000U);
        unlockInI2C();
        return ok;
    }
    return M5.Ex_I2C.scanID(addr, 100000U);
}

bool SensorManager::writeI2CReg(uint8_t addr, uint8_t reg, uint8_t val, bool useExI2C) {
    if (!useExI2C) {
        lockInI2C();
        bool ok = M5.In_I2C.writeRegister8(addr, reg, val, 400000U);
        unlockInI2C();
        return ok;
    }
    return M5.Ex_I2C.writeRegister8(addr, reg, val, 100000U);
}

bool SensorManager::readI2CBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, bool useExI2C) {
    if (!useExI2C) {
        lockInI2C();
        bool ok = M5.In_I2C.readRegister(addr, reg, buf, len, 400000U);
        unlockInI2C();
        return ok;
    }
    return M5.Ex_I2C.readRegister(addr, reg, buf, len, 100000U);
}

void SensorManager::pushRfCallbackEvent(uint32_t uid, SignalDomain dom, const char* label,
                                        bool hasRealName, uint8_t channel, float freqMHz,
                                        int8_t rssiDbm, int8_t refRssiAt1m, int8_t hwNoiseFloorDbm,
                                        uint16_t pktBytes, bool isHighRateCandidate) {
    uint32_t nowMs = millis();
    if (channel > 0) {
        _wifiPktCounter = _wifiPktCounter + 1;
    }
    if (hwNoiseFloorDbm <= -60 && hwNoiseFloorDbm >= -108) {
        _latestHwNoiseDbm = hwNoiseFloorDbm;
    }

    portENTER_CRITICAL(&g_rfRingMux);

    // Coalesce repeated packets from the same transmitter within the unread slice
    // so a high-throughput video/drone stream updates RSSI + byte rate without overflowing the ring
    for (uint8_t idx = _rfTail; idx != _rfHead; idx = static_cast<uint8_t>((idx + 1) % RF_RING_SIZE)) {
        RfRingEvent& ev = _rfRing[idx];
        if (ev.uid == uid) {
            ev.rssiDbm = static_cast<int8_t>((static_cast<int>(ev.rssiDbm) + static_cast<int>(rssiDbm)) / 2);
            uint32_t sumB = static_cast<uint32_t>(ev.pktBytes) + pktBytes;
            ev.pktBytes = (sumB > 65000u) ? 65000u : static_cast<uint16_t>(sumB);
            if (isHighRateCandidate) ev.highRateCandidate = true;
            if (channel > 0) {
                ev.channel = channel;
                ev.freqMHz = freqMHz;
            }
            if (hasRealName && label && label[0] != '\0') {
                strncpy(ev.label, label, sizeof(ev.label) - 1);
                ev.label[sizeof(ev.label) - 1] = '\0';
                ev.hasRealName = true;
            }
            ev.timestampMs = nowMs;
            portEXIT_CRITICAL(&g_rfRingMux);
            return;
        }
    }

    uint8_t nextHead = static_cast<uint8_t>((_rfHead + 1) % RF_RING_SIZE);
    if (nextHead == _rfTail) {
        // Drop oldest slot if full
        _rfTail = static_cast<uint8_t>((_rfTail + 1) % RF_RING_SIZE);
    }

    RfRingEvent& slot      = _rfRing[_rfHead];
    slot.uid               = uid;
    slot.domain            = dom;
    slot.hasRealName       = hasRealName;
    slot.highRateCandidate = isHighRateCandidate;
    slot.channel           = channel;
    slot.freqMHz           = freqMHz;
    slot.rssiDbm           = rssiDbm;
    slot.refRssiAt1m       = refRssiAt1m;
    slot.pktBytes          = pktBytes;
    slot.timestampMs       = nowMs;
    strncpy(slot.label, label ? label : "RF SRC", sizeof(slot.label) - 1);
    slot.label[sizeof(slot.label) - 1] = '\0';

    _rfHead = nextHead;
    portEXIT_CRITICAL(&g_rfRingMux);
}

void SensorManager::begin() {
    g_activeMgr = this;

    // Ensure KB_INT (G11) keeps internal pullup enabled to assist open-drain TCA8418 IRQ line
    pinMode(AdvPins::KB_INT, INPUT_PULLUP);

    // Shared SPI bus for Rear EXT 14P Cap-Bus & microSD (SCK=40, MISO=39, MOSI=14)
    deselectAllSpi();
    SPI.begin(AdvPins::SPI_SCK_PIN, AdvPins::SPI_MISO_PIN, AdvPins::SPI_MOSI_PIN, -1);

    // Onboard IR TX pin (G44)
    pinMode(AdvPins::IR_TX, OUTPUT);
    digitalWrite(AdvPins::IR_TX, LOW);

    // Configure ESP32-S3 2.4 GHz Wi-Fi in RAM-only station mode with modem-sleep coexistence
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(true, false);
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

    // Initialize lightweight NimBLE 5.0 continuous async observer
    NimBLEDevice::init("");
    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (pScan) {
        pScan->setScanCallbacks(&g_bleScanCallbacks, true); // wantDuplicates=true for live RSSI
        pScan->setActiveScan(true);
        pScan->setInterval(96);
        pScan->setWindow(28);
        pScan->setMaxResults(0); // Callback-only: zero heap accumulation
    }

    // Calibrate BMI270 3-axis gyroscope zero-rate bias & initial gravity vector at boot
    _mods.imuOnline = M5.Imu.isEnabled();
    if (_mods.imuOnline) {
        calibrateImuGyroBias(44);
    }

    // Probe all integrated & external sensors/Caps and configure scannable domains
    autoDetectHardware();

    // Activate continuous 2.4 GHz Promiscuous + NimBLE + ES8311 Codec routing
    syncAudioCodecRoute();
    syncBleEngine();
    syncWifiEngine();

    // Launch dedicated Core 0 acquisition task (leaving Core 1 free for 30 FPS UI + 100 Hz IMU)
    if (_workerTask == nullptr) {
        xTaskCreatePinnedToCore(
            rfWorkerTaskEntry,
            "AetherRF_C0",
            8192,
            this,
            2,
            &_workerTask,
            0 // Pin to Core 0 (PRO_CPU)
        );
    }
}

void SensorManager::rfWorkerTaskEntry(void* arg) {
    auto* self = static_cast<SensorManager*>(arg);
    for (;;) {
        self->runAcquisitionStep(millis());
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void SensorManager::autoDetectHardware() {
    // Pause promiscuous briefly during hardware bus probing
    if (_promiscActive) {
        esp_wifi_set_promiscuous(false);
        _promiscActive = false;
    }

    // 1) Integrated Cardputer-Adv subsystems
    _mods.wifi24gEnabled    = true;
    _mods.ble24gEnabled     = true;
    _mods.imuOnline         = M5.Imu.isEnabled();
    _mods.imuCompassEnabled = _mods.imuOnline;
    _mods.audioOnline       = M5.Speaker.isEnabled();
    _mods.micOnline         = M5.Mic.isEnabled();
    _mods.acousticMicEnabled = _mods.micOnline && !_mods.audioClickEnabled;

    lockInI2C();
    int lvl = M5.Power.getBatteryLevel();
    unlockInI2C();
    _env.batteryPct = static_cast<uint8_t>(constrain(lvl, 0, 100));

    // 2) Auto-detect Rear Cap on EXT 2.54-14P:
    //    - Cap LoRa-1262 & GNSS (U214) exposes PI4IOE5V6408 @ 0x43 on G8/G9
    //    - Cap CC1101 & NFC (U219) responds on SPI CC1101 (G5) and/or ST25R3916 (G6)
    if (probeI2C(AdvPins::I2CAddr::PI4IOE5V6408, false)) {
        setRearCap(RearCapMode::CAP_LORA1262_U214, true);
    } else {
        setRearCap(RearCapMode::CAP_CC1101_U219, true);
        if (!_mods.rearCapOnline && !_mods.nfcOnline) {
            setRearCap(RearCapMode::NONE, true);
        } else {
            selectSubGhzPreset(SubGhzPreset::BAND_433);
        }
    }

    // 3) Auto-detect external sensors on Cap PORT.A (In_I2C G8/G9) and Side Grove (Ex_I2C G2/G1)
    rescanExternalSensors(true);
    syncAudioCodecRoute();
    syncWifiEngine();
    syncBleEngine();
    syncActiveDomain();
}

// ============================================================================
// KEYBOARD IRQ WATCHDOG & 3D GRAVITY-PROJECTED IMU COMPASS (Core 1)
// ============================================================================

void SensorManager::serviceKeyboardWatchdog(uint32_t nowMs) {
    // TCA8418 INT (G11) is active-LOW open-drain. If G11 stays stuck LOW for >65 ms while no
    // key state is changing, an interrupt edge was missed; drain FIFO & clear INT_STAT (0x02)
    // so G11 returns HIGH and re-arms M5Cardputer's GPIO ISR cleanly.
    uint8_t pressedCnt = M5Cardputer.Keyboard.isPressed();
    if (digitalRead(AdvPins::KB_INT) == LOW && pressedCnt == _lastKbPressedCnt && pressedCnt == 0) {
        if (_kbLowSinceMs == 0) {
            _kbLowSinceMs = nowMs;
        } else if (nowMs - _kbLowSinceMs >= 65) {
            lockInI2C();
            uint8_t ev = 0;
            for (int i = 0; i < 10; ++i) {
                if (!M5.In_I2C.readRegister(AdvPins::I2CAddr::TCA8418_KB,
                                            AdvPins::I2CAddr::TCA_REG_KEY_EV_A, &ev, 1, 400000U) || ev == 0) {
                    break;
                }
            }
            M5.In_I2C.writeRegister8(AdvPins::I2CAddr::TCA8418_KB,
                                     AdvPins::I2CAddr::TCA_REG_INT_STAT, 0x03, 400000U);
            unlockInI2C();
            _kbLowSinceMs = nowMs;
        }
    } else {
        _kbLowSinceMs = 0;
    }
    _lastKbPressedCnt = pressedCnt;
}

void SensorManager::calibrateImuGyroBias(uint16_t samples) {
    if (!_mods.imuOnline || samples == 0) return;

    float sumG[3] = {0.0f, 0.0f, 0.0f};
    float sumA[3] = {0.0f, 0.0f, 0.0f};
    float minG[3] = {1e6f, 1e6f, 1e6f};
    float maxG[3] = {-1e6f, -1e6f, -1e6f};
    uint16_t valid = 0;

    for (uint16_t i = 0; i < samples; ++i) {
        float gx = 0.0f, gy = 0.0f, gz = 0.0f;
        float ax = 0.0f, ay = 0.0f, az = 1.0f;
        lockInI2C();
        bool okG = M5.Imu.getGyro(&gx, &gy, &gz);
        bool okA = M5.Imu.getAccel(&ax, &ay, &az);
        unlockInI2C();

        if (okG) {
            sumG[0] += gx; sumG[1] += gy; sumG[2] += gz;
            if (gx < minG[0]) minG[0] = gx;
            if (gx > maxG[0]) maxG[0] = gx;
            if (gy < minG[1]) minG[1] = gy;
            if (gy > maxG[1]) maxG[1] = gy;
            if (gz < minG[2]) minG[2] = gz;
            if (gz > maxG[2]) maxG[2] = gz;
            if (okA) {
                sumA[0] += ax; sumA[1] += ay; sumA[2] += az;
            }
            ++valid;
        }
        delay(2);
    }

    if (valid >= 8) {
        float span = fmaxf(maxG[0] - minG[0], fmaxf(maxG[1] - minG[1], maxG[2] - minG[2]));
        if (span < 8.5f) {
            _gyroBias[0] = sumG[0] / valid;
            _gyroBias[1] = sumG[1] / valid;
            _gyroBias[2] = sumG[2] / valid;
            _mods.imuGyroCalibrated = true;
        }
        float axm = sumA[0] / valid;
        float aym = sumA[1] / valid;
        float azm = sumA[2] / valid;
        float normA = sqrtf(axm * axm + aym * aym + azm * azm);
        if (normA > 0.4f) {
            _gravityVec[0] = axm / normA;
            _gravityVec[1] = aym / normA;
            _gravityVec[2] = azm / normA;
            _gravityInit   = true;
        }
    }
}

void SensorManager::updateImuHeading(uint32_t nowMs) {
    if (_pendingImuCalib) {
        _pendingImuCalib = false;
        calibrateImuGyroBias(32);
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.headingDeg = 0.0f;
        if (_stateMutex) xSemaphoreGive(_stateMutex);
        _lastImuMs = nowMs;
        return;
    }

    if (!_mods.imuCompassEnabled || !_mods.imuOnline) return;
    if (nowMs - _lastImuMs < 9) return; // ~110 Hz high-rate sampling on Core 1

    if (_lastImuMs == 0) {
        _lastImuMs = nowMs;
        return;
    }
    float dt = (nowMs - _lastImuMs) * 0.001f;
    _lastImuMs = nowMs;
    if (dt <= 0.0f || dt > 0.20f) return;

    float wx = 0.0f, wy = 0.0f, wz = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    lockInI2C();
    bool okG = M5.Imu.getGyro(&wx, &wy, &wz);
    bool okA = M5.Imu.getAccel(&ax, &ay, &az);
    unlockInI2C();
    if (!okG) return;

    // 1) Update low-pass 3D gravity vector from BMI270 accelerometer when linear accel is small
    float accelMag = sqrtf(ax * ax + ay * ay + az * az);
    if (okA && accelMag > 0.68f && accelMag < 1.35f) {
        float ux = ax / accelMag;
        float uy = ay / accelMag;
        float uz = az / accelMag;
        if (!_gravityInit) {
            _gravityVec[0] = ux; _gravityVec[1] = uy; _gravityVec[2] = uz;
            _gravityInit = true;
        } else {
            constexpr float kAlpha = 0.12f;
            _gravityVec[0] = (1.0f - kAlpha) * _gravityVec[0] + kAlpha * ux;
            _gravityVec[1] = (1.0f - kAlpha) * _gravityVec[1] + kAlpha * uy;
            _gravityVec[2] = (1.0f - kAlpha) * _gravityVec[2] + kAlpha * uz;
            float gn = sqrtf(_gravityVec[0] * _gravityVec[0] +
                             _gravityVec[1] * _gravityVec[1] +
                             _gravityVec[2] * _gravityVec[2]);
            if (gn > 0.01f) {
                _gravityVec[0] /= gn;
                _gravityVec[1] /= gn;
                _gravityVec[2] /= gn;
            }
        }
    }

    // 2) Subtract calibrated 3-axis gyroscope bias & adapt gently during stationary intervals
    float cx = wx - _gyroBias[0];
    float cy = wy - _gyroBias[1];
    float cz = wz - _gyroBias[2];
    float rateMag = sqrtf(cx * cx + cy * cy + cz * cz);

    if (rateMag < 0.85f && fabsf(accelMag - 1.0f) < 0.08f) {
        if (_stillStartMs == 0) _stillStartMs = nowMs;
        else if (nowMs - _stillStartMs > 420) {
            _gyroBias[0] = 0.992f * _gyroBias[0] + 0.008f * wx;
            _gyroBias[1] = 0.992f * _gyroBias[1] + 0.008f * wy;
            _gyroBias[2] = 0.992f * _gyroBias[2] + 0.008f * wz;
            _mods.imuGyroCalibrated = true;
        }
    } else {
        _stillStartMs = 0;
    }

    // 3) Project bias-corrected angular velocity onto world-vertical gravity unit vector:
    //    Captures true horizontal room rotation even when Cardputer-Adv is tilted 45-90 deg!
    float yawRateDegPerSec = -(cx * _gravityVec[0] + cy * _gravityVec[1] + cz * _gravityVec[2]);
    float tilt = acosf(constrain(fabsf(_gravityVec[2]), 0.0f, 1.0f)) * 57.2957795f;

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.tiltDeg = tilt;
    if (fabsf(yawRateDegPerSec) > 0.20f) {
        _env.headingDeg = wrapAngle360(_env.headingDeg + yawRateDegPerSec * dt);
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::updateCore1(uint32_t nowMs) {
    serviceKeyboardWatchdog(nowMs);
    updateImuHeading(nowMs);

    // Geiger/Sonar proximity click on Core 1 when enabled
    if (_mods.audioClickEnabled && !_mods.scanPaused && _spkActive) {
        float closestM = -1.0f;
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        const SignalSource* top[1] = {nullptr};
        if (getFilteredSources(top, 1) > 0 && top[0]) {
            closestM = top[0]->distanceM;
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        if (closestM > 0.0f) {
            uint32_t interval = static_cast<uint32_t>(constrain(closestM * 135.0f, 85.0f, 1150.0f));
            if (nowMs - _lastAudioMs >= interval) {
                _lastAudioMs = nowMs;
                lockInI2C();
                M5Cardputer.Speaker.tone(2450, 6);
                unlockInI2C();
            }
        }
    }
}

// ============================================================================
// WI-FI PROMISCUOUS, NIMBLE & ES8311 CODEC ROUTING (Core 0)
// ============================================================================

void SensorManager::syncWifiEngine() {
    if (!_mods.wifi24gEnabled || _mods.scanPaused) {
        if (_promiscActive) {
            esp_wifi_set_promiscuous(false);
            _promiscActive = false;
        }
        return;
    }

    if (_mods.wifiMode == Wifi24gMode::AP_ONLY) {
        if (_promiscActive) {
            esp_wifi_set_promiscuous(false);
            _promiscActive = false;
        }
        return;
    }

    // Enable 802.11 Promiscuous MGMT + DATA sniffer
    if (!_promiscActive && !_wifiScanRunning) {
        wifi_promiscuous_filter_t filt{};
        filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
        esp_wifi_set_promiscuous_filter(&filt);
        esp_wifi_set_promiscuous_rx_cb(&onWifiPromiscuousPacket);
        esp_wifi_set_promiscuous(true);
        _promiscActive = true;

        uint8_t initCh = (_filt.wifiChannelFilter >= 1 && _filt.wifiChannelFilter <= 14)
                             ? _filt.wifiChannelFilter
                             : kWifiHopOrder[_hopIdx % 13];
        esp_wifi_set_channel(initCh, WIFI_SECOND_CHAN_NONE);
        _env.activeChannel24g = initCh;
    }
}

void SensorManager::syncBleEngine() {
    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (!pScan) return;

    if (_mods.ble24gEnabled && !_mods.scanPaused) {
        if (!pScan->isScanning()) {
            pScan->start(0, false, true); // Non-blocking continuous scan forever
        }
    } else {
        if (pScan->isScanning()) {
            pScan->stop();
        }
    }
}

void SensorManager::syncAudioCodecRoute() {
    // Cardputer-Adv shares ES8311 + I2S_NUM_1 between Speaker (Geiger click) and MEMS Mic
    bool wantSpk = _mods.audioClickEnabled;
    bool wantMic = (!wantSpk) && _mods.acousticMicEnabled && _mods.micOnline && !_mods.scanPaused;

    lockInI2C();
    if (wantMic) {
        if (_spkActive) {
            M5Cardputer.Speaker.end();
            _spkActive = false;
        }
        if (!M5.Mic.isRunning()) {
            M5.Mic.begin();
            _micCapturing = false;
        }
    } else {
        if (M5.Mic.isRunning()) {
            M5.Mic.end();
            _micCapturing = false;
        }
        if (wantSpk && !_spkActive) {
            M5Cardputer.Speaker.begin();
            M5Cardputer.Speaker.setVolume(64);
            _spkActive = true;
        }
    }
    unlockInI2C();
}

void SensorManager::syncRadioFrequency() {
    float f = _filt.subGhzFreqMHz;
    if (_cc1101 && _mods.rearCapOnline) {
        deselectAllSpi();
        _cc1101->setFrequency(f);
        applyCC1101BandSwitch(f);
        _cc1101->startReceive();
        applyCC1101BandSwitch(f);
    } else if (_sx1262 && _mods.rearCapOnline) {
        deselectAllSpi();
        _sx1262->setFrequency(f);
        _sx1262->startReceive();
    }
}

// ============================================================================
// EXTERNAL SENSORS & REAR CAPS (M5.In_I2C I2C_NUM_1 + M5.Ex_I2C I2C_NUM_0)
// ============================================================================

bool SensorManager::initLTR390(bool useExI2C) {
    if (!probeI2C(AdvPins::I2CAddr::LTR390_UV, useExI2C)) return false;
    uint8_t partId = 0;
    if (!readI2CBytes(AdvPins::I2CAddr::LTR390_UV, 0x06, &partId, 1, useExI2C)) return false;
    if ((partId & AdvPins::I2CAddr::LTR390_PART_MASK) != AdvPins::I2CAddr::LTR390_PART_VAL) return false;
    if (!writeI2CReg(AdvPins::I2CAddr::LTR390_UV, 0x04, 0x22, useExI2C)) return false;
    if (!writeI2CReg(AdvPins::I2CAddr::LTR390_UV, 0x05, 0x01, useExI2C)) return false;
    return writeI2CReg(AdvPins::I2CAddr::LTR390_UV, 0x00, 0x0A, useExI2C);
}

bool SensorManager::initVEML6075(bool useExI2C) {
    if (!probeI2C(AdvPins::I2CAddr::VEML6075_UV, useExI2C)) return false;
    uint8_t idBuf[2] = {0, 0};
    if (!readI2CBytes(AdvPins::I2CAddr::VEML6075_UV, 0x0C, idBuf, 2, useExI2C)) return false;
    if (idBuf[0] != 0x26) return false;

    const uint8_t conf[2] = {0x00, 0x00};
    if (!useExI2C) {
        lockInI2C();
        bool ok = M5.In_I2C.writeRegister(AdvPins::I2CAddr::VEML6075_UV, 0x00, conf, 2, 400000U);
        unlockInI2C();
        return ok;
    }
    return M5.Ex_I2C.writeRegister(AdvPins::I2CAddr::VEML6075_UV, 0x00, conf, 2, 100000U);
}

bool SensorManager::initSTHS34PF80(bool useExI2C) {
    if (!probeI2C(AdvPins::I2CAddr::STHS34PF80, useExI2C)) return false;
    uint8_t who = 0;
    if (!readI2CBytes(AdvPins::I2CAddr::STHS34PF80, 0x0F, &who, 1, useExI2C)) return false;
    if (who != AdvPins::I2CAddr::STHS34PF80_WHOAMI) return false;
    return writeI2CReg(AdvPins::I2CAddr::STHS34PF80, 0x20, 0x14, useExI2C);
}

bool SensorManager::initVL53L0X(bool useExI2C) {
    if (!probeI2C(AdvPins::I2CAddr::VL53L0X_TOF, useExI2C)) return false;
    uint8_t modelId = 0;
    if (!readI2CBytes(AdvPins::I2CAddr::VL53L0X_TOF, 0xC0, &modelId, 1, useExI2C)) return false;
    if (modelId != AdvPins::I2CAddr::VL53L0X_MODEL_ID) return false;
    return writeI2CReg(AdvPins::I2CAddr::VL53L0X_TOF, 0x00, 0x01, useExI2C);
}

void SensorManager::parseGnssGsvLine(const char* line) {
    // Parse $GPGSV / $GBGSV / $BDGSV / $GLGSV / $GAGSV: field 3 = satellites in view
    if (!line || line[0] != '$' || line[1] != 'G') return;
    if (strncmp(line + 3, "GSV,", 4) != 0) return;

    int commas = 0;
    for (const char* p = line; *p; ++p) {
        if (*p == ',') {
            ++commas;
            if (commas == 3) {
                int inView = atoi(p + 1);
                if (inView >= 0 && inView <= 64 && inView > _env.gnssInView) {
                    _env.gnssInView = static_cast<uint8_t>(inView);
                }
                break;
            }
        }
    }
}

bool SensorManager::probeGnssStream(uint32_t timeoutMs) {
    uint32_t startMs = millis();
    bool sawDollar = false;
    uint8_t validChars = 0;
    while (millis() - startMs < timeoutMs) {
        while (_extSerial.available() > 0) {
            char c = static_cast<char>(_extSerial.read());
            _gps.encode(c);
            if (c == '$') {
                sawDollar  = true;
                validChars = 1;
            } else if (sawDollar && c >= 32 && c < 127) {
                ++validChars;
                if (validChars >= 6) return true;
            }
        }
        delay(4);
    }
    return (_gps.charsProcessed() > 8);
}

bool SensorManager::probeLd2410Radar(uint32_t timeoutMs) {
    if (_irIsrAttached) {
        detachInterrupt(digitalPinToInterrupt(AdvPins::GROVE_WHITE));
        _irIsrAttached = false;
    }
    _extSerial.end();
    _extSerial.begin(256000, SERIAL_8N1, AdvPins::GROVE_WHITE, AdvPins::GROVE_YELLOW);

    uint32_t startMs = millis();
    uint8_t state = 0;
    while (millis() - startMs < timeoutMs) {
        while (_extSerial.available() > 0) {
            uint8_t b = static_cast<uint8_t>(_extSerial.read());
            if (state == 0 && (b == 0xF4 || b == 0xFD)) state = 1;
            else if (state == 1 && (b == 0xF3 || b == 0xFC)) state = 2;
            else if (state == 2 && (b == 0xF2 || b == 0xFB)) state = 3;
            else if (state == 3 && (b == 0xF1 || b == 0xFA)) return true;
            else state = (b == 0xF4 || b == 0xFD) ? 1 : 0;
        }
        delay(3);
    }
    _extSerial.end();
    return false;
}

bool SensorManager::probeGroveIrReceiver() {
    if (_irIsrAttached) {
        detachInterrupt(digitalPinToInterrupt(AdvPins::GROVE_WHITE));
        _irIsrAttached = false;
    }
    pinMode(AdvPins::GROVE_WHITE, INPUT_PULLDOWN);
    delay(3);
    uint32_t mv = analogReadMilliVolts(AdvPins::GROVE_WHITE);
    return (mv > 1600);
}

void SensorManager::reconfigureGrovePins() {
    if (_irIsrAttached) {
        detachInterrupt(digitalPinToInterrupt(AdvPins::GROVE_WHITE));
        _irIsrAttached = false;
    }

    if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        _mods.extMw24gEnabled = false;
    } else if (_mods.extMw24gEnabled) {
        if (_mods.extExI2cActive) {
            M5.Ex_I2C.release();
            _mods.extExI2cActive = false;
        }
        _extSerial.end();
        _extSerial.begin(256000, SERIAL_8N1, AdvPins::GROVE_WHITE, AdvPins::GROVE_YELLOW);
        return;
    } else {
        _extSerial.end();
    }

    if (!_mods.extExI2cActive && !_mods.extUvAnalogEnabled && _mods.extIrRxEnabled) {
        pinMode(AdvPins::GROVE_WHITE, INPUT_PULLUP);
        g_irEdgeTicks = 0;
        attachInterrupt(digitalPinToInterrupt(AdvPins::GROVE_WHITE), onIrReceiverEdge, FALLING);
        _irIsrAttached = true;
    } else if (!_mods.extExI2cActive && _mods.extUvAnalogEnabled) {
        pinMode(AdvPins::GROVE_WHITE, INPUT);
    }
}

void SensorManager::rescanExternalSensors(bool autoConfigureEnableFlags) {
    _mods.extUvI2cOnline  = false;
    _mods.uvModel         = UvSensorModel::NONE;
    _mods.extTmosOnline   = false;
    _mods.extTofOnline    = false;
    _mods.extMw24gOnline  = false;
    _mods.extIrUnitOnline = false;
    _uvOnExI2C            = false;
    _tmosOnExI2C          = false;
    _tofOnExI2C           = false;

    if (_mods.extExI2cActive) {
        M5.Ex_I2C.release();
        _mods.extExI2cActive = false;
    }

    // A) Probe System I2C (M5.In_I2C on I2C_NUM_1 G8/G9 -> Cap PORT.A / I2C Hub)
    if (initLTR390(false)) {
        _mods.extUvI2cOnline = true;
        _mods.uvModel        = UvSensorModel::LTR390_I2C;
    } else if (initVEML6075(false)) {
        _mods.extUvI2cOnline = true;
        _mods.uvModel        = UvSensorModel::VEML6075_I2C;
    }
    if (initSTHS34PF80(false)) _mods.extTmosOnline = true;
    if (initVL53L0X(false))    _mods.extTofOnline  = true;

    // B) Probe Side Grove PORT.CUSTOM (G2=Yellow, G1=White)
    bool groveOccupied = false;

    // B1) Probe HLK-LD2410 24GHz FMCW Radar on UART1 (256000 baud)
    if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214) {
        if (probeLd2410Radar(140)) {
            _mods.extMw24gOnline = true;
            groveOccupied        = true;
        }
    }

    // B2) Probe M5.Ex_I2C on I2C_NUM_0 (SDA=G2, SCL=G1) — completely isolated from M5.In_I2C!
    if (!groveOccupied) {
        pinMode(AdvPins::GROVE_YELLOW, INPUT_PULLUP);
        pinMode(AdvPins::GROVE_WHITE, INPUT_PULLUP);
        delay(2);
        if (digitalRead(AdvPins::GROVE_YELLOW) == HIGH && digitalRead(AdvPins::GROVE_WHITE) == HIGH) {
            M5.Ex_I2C.begin(I2C_NUM_0, AdvPins::GROVE_YELLOW, AdvPins::GROVE_WHITE);
            bool anyExI2c = false;

            if (!_mods.extUvI2cOnline) {
                if (initLTR390(true)) {
                    _mods.extUvI2cOnline = true;
                    _mods.uvModel        = UvSensorModel::LTR390_I2C;
                    _uvOnExI2C           = true;
                    anyExI2c             = true;
                } else if (initVEML6075(true)) {
                    _mods.extUvI2cOnline = true;
                    _mods.uvModel        = UvSensorModel::VEML6075_I2C;
                    _uvOnExI2C           = true;
                    anyExI2c             = true;
                }
            }
            if (!_mods.extTmosOnline && initSTHS34PF80(true)) {
                _mods.extTmosOnline = true;
                _tmosOnExI2C        = true;
                anyExI2c            = true;
            }
            if (!_mods.extTofOnline && initVL53L0X(true)) {
                _mods.extTofOnline = true;
                _tofOnExI2C        = true;
                anyExI2c           = true;
            }

            if (anyExI2c) {
                _mods.extExI2cActive = true;
                groveOccupied        = true;
            } else {
                M5.Ex_I2C.release();
            }
        }
    }

    // B3) Probe 38kHz Demodulated Unit IR Receiver on G1
    if (!groveOccupied) {
        _mods.extIrUnitOnline = probeGroveIrReceiver();
    }

    if (autoConfigureEnableFlags) {
        _mods.extMw24gEnabled    = _mods.extMw24gOnline;
        _mods.extIrRxEnabled     = (_mods.extIrUnitOnline || _mods.extTmosOnline || _mods.extTofOnline);
        _mods.extUvEnabled       = _mods.extUvI2cOnline;
        _mods.extUvAnalogEnabled = false;
    } else if (_mods.extUvAnalogEnabled) {
        _mods.uvModel = UvSensorModel::GUVA_ANALOG;
    }

    reconfigureGrovePins();
    syncActiveDomain();
}

bool SensorManager::initCapLoRa1262Expander() {
    const uint8_t addr = AdvPins::CapLoRa1262::PI4IOE_ADDR;
    if (!probeI2C(addr, false)) return false;

    uint8_t dir = 0, out = 0, hiz = 0xFF;
    readI2CBytes(addr, 0x03, &dir, 1, false);
    readI2CBytes(addr, 0x05, &out, 1, false);
    readI2CBytes(addr, 0x07, &hiz, 1, false);

    dir |= 0x01;           // P0 = output
    out |= 0x01;           // P0 = HIGH (SX_ANT_SW enabled)
    hiz &= ~uint8_t(0x01); // Disable High-Z on P0

    return writeI2CReg(addr, 0x03, dir, false) &&
           writeI2CReg(addr, 0x05, out, false) &&
           writeI2CReg(addr, 0x07, hiz, false);
}

bool SensorManager::initCapLoRa1262Radio() {
    if (!initCapLoRa1262Expander()) return false;
    deselectAllSpi();

    if (_filt.subGhzFreqMHz < 868.0f || _filt.subGhzFreqMHz > 923.0f) {
        _filt.subGhzPreset  = SubGhzPreset::BAND_868;
        _filt.subGhzFreqMHz = 868.35f;
    }

    _radioMod = new Module(
        AdvPins::CapLoRa1262::LORA_NSS,
        AdvPins::CapLoRa1262::LORA_IRQ,
        AdvPins::CapLoRa1262::LORA_RST,
        AdvPins::CapLoRa1262::LORA_BUSY,
        SPI
    );
    _sx1262 = new SX1262(_radioMod);

    if (_sx1262->begin(_filt.subGhzFreqMHz, 125.0f, 9, 5, 0x12, 10, 8) != RADIOLIB_ERR_NONE) {
        return false;
    }
    _sx1262->startReceive();
    return true;
}

void SensorManager::applyCC1101BandSwitch(float freqMHz) {
    pinMode(AdvPins::CapCC1101::RF_SW0, OUTPUT);
    uint8_t gdo2Cfg = 0x6F;
    if (freqMHz <= 360.0f) {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, LOW);
        gdo2Cfg = 0x6F;
    } else if (freqMHz <= 500.0f) {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, HIGH);
        gdo2Cfg = 0x2F;
    } else {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, HIGH);
        gdo2Cfg = 0x6F;
    }
    if (_cc1101) {
        _cc1101->setDIOMapping(2, gdo2Cfg);
    }
}

bool SensorManager::initCapCC1101Radio() {
    pinMode(AdvPins::CapCC1101::POWER_EN, OUTPUT);
    digitalWrite(AdvPins::CapCC1101::POWER_EN, HIGH);
    delay(10);
    deselectAllSpi();

    _radioMod = new Module(
        AdvPins::CapCC1101::RF_CS,
        AdvPins::CapCC1101::RF_GDO0,
        RADIOLIB_NC,
        RADIOLIB_NC,
        SPI
    );
    _cc1101 = new CC1101(_radioMod);

    if (_cc1101->begin(_filt.subGhzFreqMHz, 4.8f, 25.4f, 135.0f, 10, 16) != RADIOLIB_ERR_NONE) {
        return false;
    }
    applyCC1101BandSwitch(_filt.subGhzFreqMHz);
    _cc1101->startReceive();
    applyCC1101BandSwitch(_filt.subGhzFreqMHz);
    return true;
}

bool SensorManager::probeAndTareST25R3916() {
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
    digitalWrite(AdvPins::CapCC1101::RF_CS, HIGH);
    pinMode(AdvPins::CapCC1101::NFC_IRQ, INPUT);

    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));
    digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
    SPI.transfer(0x40 | 0x3F); // Read IC Identity register (0x3F)
    uint8_t icId = SPI.transfer(0x00);
    digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);

    bool valid = (icId != 0x00 && icId != 0xFF && ((icId & 0xF8) == 0x28 || (icId & 0xF8) == 0x30));
    if (valid) {
        digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
        SPI.transfer(0x02); // Write OP_CONTROL
        SPI.transfer(0xC8); // Enable oscillator + RX + low-duty 13.56MHz field
        digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);
    }
    SPI.endTransaction();

    if (!valid) return false;

    // Wait 6 ms for ST25R3916 13.56 MHz LC tank to settle, then auto-tare unloaded amplitude
    delay(6);
    uint32_t sum = 0;
    uint8_t minA = 255, maxA = 0;
    constexpr int kSamples = 16;
    for (int i = 0; i < kSamples; ++i) {
        uint8_t a = measureST25R3916Field();
        sum += a;
        if (a < minA) minA = a;
        if (a > maxA) maxA = a;
        delayMicroseconds(350);
    }
    uint8_t base   = static_cast<uint8_t>((sum + kSamples / 2) / kSamples);
    uint8_t jitter = maxA - minA;
    _mods.nfcBaselineAmp    = base;
    _mods.nfcThresholdDelta = static_cast<uint8_t>(constrain(static_cast<int>(jitter) * 2 + 6, 6, 28));
    _env.nfcBaselineAmp     = base;
    _env.nfcLiveAmp         = base;
    return true;
}

uint8_t SensorManager::measureST25R3916Field() {
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
    digitalWrite(AdvPins::CapCC1101::RF_CS, HIGH);

    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));
    digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
    SPI.transfer(0xD3); // Direct Command: Measure RF Amplitude
    digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);
    delayMicroseconds(120);

    digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
    SPI.transfer(0x40 | 0x25); // Read AD Converter Output register (0x25)
    uint8_t adc = SPI.transfer(0x00);
    digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);
    SPI.endTransaction();
    return adc;
}

void SensorManager::setRearCap(RearCapMode mode, bool autoConfigureSubmodules) {
    if (_cc1101)   { delete _cc1101;   _cc1101 = nullptr; }
    if (_sx1262)   { delete _sx1262;   _sx1262 = nullptr; }
    if (_radioMod) { delete _radioMod; _radioMod = nullptr; }
    _extSerial.end();
    deselectAllSpi();

    _mods.rearCap       = mode;
    _mods.rearCapOnline = false;
    _mods.nfcOnline     = false;
    _mods.gnssOnline    = false;
    _env.gnssInView     = 0;

    if (mode == RearCapMode::CAP_CC1101_U219) {
        _mods.rearCapOnline = initCapCC1101Radio();
        _mods.nfcOnline     = probeAndTareST25R3916();
        if (!_mods.rearCapOnline && !_mods.nfcOnline) {
            if (_cc1101)   { delete _cc1101;   _cc1101 = nullptr; }
            if (_radioMod) { delete _radioMod; _radioMod = nullptr; }
            pinMode(AdvPins::CapCC1101::POWER_EN, INPUT);
        }
    } else if (mode == RearCapMode::CAP_LORA1262_U214) {
        _mods.rearCapOnline = initCapLoRa1262Radio();
        _extSerial.begin(115200, SERIAL_8N1,
                         AdvPins::CapLoRa1262::GNSS_HOST_RX,
                         AdvPins::CapLoRa1262::GNSS_HOST_TX);
        _mods.gnssOnline = probeGnssStream(700);
    } else {
        pinMode(AdvPins::EXT_PIN1_G3, INPUT);
    }

    if (autoConfigureSubmodules) {
        _mods.subGhzEnabled = _mods.rearCapOnline;
        _mods.nfc13mEnabled = (mode == RearCapMode::CAP_CC1101_U219) && _mods.nfcOnline;
        _mods.gnssEnabled   = (mode == RearCapMode::CAP_LORA1262_U214) && (_mods.gnssOnline || _mods.rearCapOnline);
    }

    reconfigureGrovePins();
    syncActiveDomain();
}

// ============================================================================
// 16-SECTOR RADIATION LOBE CENTROID & SOURCE REGISTRATION
// ============================================================================

float SensorManager::rssiToDistanceM(float rssiDbm, float refRssiAt1m) const {
    float n = (_filt.pathLossExponent < 1.6f) ? 2.0f : _filt.pathLossExponent;
    float expVal = (refRssiAt1m - rssiDbm) / (10.0f * n);
    float d = powf(10.0f, expVal);
    return constrain(d, 0.04f, 120.0f);
}

void SensorManager::updateRadiationLobe(SignalSource& s, float headingDeg, float strengthDbm) {
    // Map current 3D heading [0..360) into one of 16 sectors (22.5 deg each)
    float wrapped = wrapAngle360(headingDeg);
    int sec = static_cast<int>(wrapped / 22.5f) & 15;
    int8_t clampedDbm = static_cast<int8_t>(constrain(static_cast<int>(roundf(strengthDbm)), -120, -10));

    uint16_t bit = static_cast<uint16_t>(1u << sec);
    if ((s.sectorMask & bit) == 0) {
        s.sectorDbm[sec] = clampedDbm;
        s.sectorMask |= bit;
    } else {
        // Smooth per-sector RSSI to reject indoor multipath spikes
        float blended = 0.62f * static_cast<float>(s.sectorDbm[sec]) + 0.38f * strengthDbm;
        s.sectorDbm[sec] = static_cast<int8_t>(constrain(static_cast<int>(roundf(blended)), -120, -10));
    }

    int visited = 0;
    int8_t maxDbm = -127;
    for (int k = 0; k < 16; ++k) {
        if (s.sectorMask & (1u << k)) {
            ++visited;
            if (s.sectorDbm[k] > maxDbm) maxDbm = s.sectorDbm[k];
        }
    }

    if (visited < 2) {
        s.lobeConfidence = 12;
        return;
    }

    // Power-weighted circular centroid across the -15 dB main radiation lobe
    int8_t lobeFloor = static_cast<int8_t>(maxDbm - 15);
    float sumX = 0.0f, sumY = 0.0f, sumW = 0.0f;
    for (int k = 0; k < 16; ++k) {
        if (!(s.sectorMask & (1u << k))) continue;
        if (s.sectorDbm[k] < lobeFloor) continue;
        float relDb = static_cast<float>(s.sectorDbm[k] - maxDbm); // [-15 .. 0]
        float w     = powf(10.0f, relDb * 0.1f);                   // Linear milliwatt ratio
        float ang   = (k * 22.5f + 11.25f) * DEG_TO_RAD;
        sumX += w * cosf(ang);
        sumY += w * sinf(ang);
        sumW += w;
    }

    if (sumW > 1e-4f) {
        float rLen = sqrtf(sumX * sumX + sumY * sumY);
        if (rLen > 1e-4f) {
            float centroidDeg = wrapAngle360(atan2f(sumY, sumX) * 57.2957795f);
            s.bearingDeg = centroidDeg;
            float directivity = constrain(rLen / sumW, 0.0f, 1.0f);
            float coverage    = constrain(static_cast<float>(visited) / 6.0f, 0.2f, 1.0f);
            s.lobeConfidence  = static_cast<uint8_t>(
                constrain(static_cast<int>(roundf(100.0f * coverage * (0.30f + 0.70f * directivity))), 15, 99));
        }
    }
}

void SensorManager::upsertSourceLocked(uint32_t uid, SignalDomain domain, const char* label,
                                       bool lockLabel, const char* bandText, float freqOrWave,
                                       bool isOpticalNm, float strengthDbm, float rawMetric,
                                       float estDistanceM, bool directionalLock, uint16_t pktBytes,
                                       bool highRateCand, uint32_t nowMs) {
    int slot = -1;
    int oldestSlot = 0;
    uint32_t oldestMs = UINT32_MAX;

    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        if (_sources[i].active && _sources[i].uid == uid) {
            slot = static_cast<int>(i);
            break;
        }
        if (!_sources[i].active && slot < 0) {
            slot = static_cast<int>(i);
        }
        if (_sources[i].lastSeenMs < oldestMs) {
            oldestMs   = _sources[i].lastSeenMs;
            oldestSlot = static_cast<int>(i);
        }
    }
    if (slot < 0) slot = oldestSlot;

    SignalSource& s = _sources[slot];
    bool isNew = !s.active || (s.uid != uid);

    s.active      = true;
    s.uid         = uid;
    s.domain      = domain;
    s.freqOrWave  = freqOrWave;
    s.isOpticalNm = isOpticalNm;
    s.rawMetric   = rawMetric;
    s.lastSeenMs  = nowMs;

    if (isNew) {
        s.labelLocked   = false;
        s.sectorMask    = 0;
        s.lobeConfidence = directionalLock ? 95 : 10;
        s.windowStartMs = nowMs;
        s.windowBytes   = pktBytes;
        for (int k = 0; k < 16; ++k) s.sectorDbm[k] = -127;
    } else {
        if (nowMs - s.windowStartMs >= 1000) {
            // Upgrade high-throughput Wi-Fi client/raw links (>26 KB/s) to VIDEO/STREAM label
            if (domain == SignalDomain::MW_2G4 && highRateCand && s.windowBytes >= 26000 && !s.labelLocked) {
                const char* macTail = (strlen(s.label) >= 5) ? (s.label + strlen(s.label) - 5) : "";
                snprintf(s.label, sizeof(s.label), "VIDEO %s", macTail);
                s.labelLocked = true;
            }
            s.windowStartMs = nowMs;
            s.windowBytes   = pktBytes;
        } else {
            s.windowBytes += pktBytes;
        }
    }

    if (isNew || lockLabel || !s.labelLocked) {
        if (label && label[0] != '\0') {
            strncpy(s.label, label, sizeof(s.label) - 1);
            s.label[sizeof(s.label) - 1] = '\0';
        }
        if (lockLabel) s.labelLocked = true;
    }

    if (bandText && (isNew || bandText[0] != '\0')) {
        strncpy(s.bandText, bandText, sizeof(s.bandText) - 1);
        s.bandText[sizeof(s.bandText) - 1] = '\0';
    }

    if (isNew) {
        s.strengthDbm = strengthDbm;
        s.distanceM   = estDistanceM;
        s.bearingDeg  = directionalLock
                            ? _env.headingDeg
                            : wrapAngle360(_env.headingDeg + static_cast<float>(static_cast<int>(uid % 90) - 45));
    } else {
        s.strengthDbm = 0.68f * s.strengthDbm + 0.32f * strengthDbm;
        s.distanceM   = 0.70f * s.distanceM   + 0.30f * estDistanceM;
    }

    if (directionalLock) {
        s.bearingDeg     = _env.headingDeg;
        s.lobeConfidence = 96;
    } else {
        updateRadiationLobe(s, _env.headingDeg, strengthDbm);
    }
}

// ============================================================================
// CORE 0 DOMAIN POLLERS
// ============================================================================

void SensorManager::drainRfEventRing(uint32_t nowMs) {
    RfRingEvent local[16];
    for (int batch = 0; batch < 4; ++batch) {
        size_t n = 0;
        portENTER_CRITICAL(&g_rfRingMux);
        while (_rfTail != _rfHead && n < 16) {
            local[n++] = _rfRing[_rfTail];
            _rfTail = static_cast<uint8_t>((_rfTail + 1) % RF_RING_SIZE);
        }
        portEXIT_CRITICAL(&g_rfRingMux);
        if (n == 0) break;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);

        for (size_t i = 0; i < n; ++i) {
            const RfRingEvent& ev = local[i];
            if (_filt.wifiChannelFilter != 0 && ev.channel != 0 && ev.channel != _filt.wifiChannelFilter) {
                continue;
            }
            if (ev.rssiDbm < sq) continue;

            char bandBuf[14];
            if (ev.channel > 0) {
                snprintf(bandBuf, sizeof(bandBuf), "CH%u %.0fM", ev.channel, ev.freqMHz);
            } else {
                snprintf(bandBuf, sizeof(bandBuf), "BLE 2.4G");
            }
            float distM = rssiToDistanceM(static_cast<float>(ev.rssiDbm), static_cast<float>(ev.refRssiAt1m));

            upsertSourceLocked(ev.uid, ev.domain, ev.label, ev.hasRealName, bandBuf,
                               ev.freqMHz, false, static_cast<float>(ev.rssiDbm),
                               static_cast<float>(ev.channel), distM, false,
                               ev.pktBytes, ev.highRateCandidate, nowMs);

            if (_filt.activeDomain == SignalDomain::MW_2G4 ||
                (_filt.activeDomain == SignalDomain::ALL && !_mods.rearCapOnline)) {
                int bin = (ev.channel > 0)
                              ? constrain((static_cast<int>(ev.channel) - 1) * 2 + 2, 0, 31)
                              : static_cast<int>((ev.uid % 28) + 2);
                uint8_t amp = static_cast<uint8_t>(constrain((static_cast<int>(ev.rssiDbm) + 102) * 100 / 64, 4, 100));
                if (amp > _env.spectrumBins[bin]) _env.spectrumBins[bin] = amp;
                if (ev.channel > 0 && bin + 1 < 32 && (amp * 3) / 4 > _env.spectrumBins[bin + 1]) {
                    _env.spectrumBins[bin + 1] = (amp * 3) / 4;
                }
            }
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }
}

void SensorManager::updateWifi24G(uint32_t nowMs) {
    if (!_mods.wifi24gEnabled) return;

    // 1) Update packet/sec telemetry once per second
    if (nowMs - _lastPktRateMs >= 1000) {
        uint32_t cnt   = _wifiPktCounter;
        _wifiPktCounter = 0;
        _lastPktRateMs  = nowMs;
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.wifiPktPerSec = static_cast<uint16_t>(min<uint32_t>(cnt, 9999u));
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }

    // 2) Fast channel hopping (65 ms) or single-channel lock in Promiscuous / Hybrid modes
    if (_promiscActive && !_wifiScanRunning) {
        if (_filt.wifiChannelFilter >= 1 && _filt.wifiChannelFilter <= 14) {
            if (_env.activeChannel24g != _filt.wifiChannelFilter) {
                esp_wifi_set_channel(_filt.wifiChannelFilter, WIFI_SECOND_CHAN_NONE);
                _env.activeChannel24g = _filt.wifiChannelFilter;
            }
        } else if (nowMs - _lastHopMs >= 65) {
            _lastHopMs = nowMs;
            _hopIdx = static_cast<uint8_t>((_hopIdx + 1) % 13);
            uint8_t ch = kWifiHopOrder[_hopIdx];
            esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
            _env.activeChannel24g = ch;
        }
    }

    // 3) Handle active WiFi.scanNetworks() in AP_ONLY mode or periodic 14s burst in HYBRID mode
    if (_mods.wifiMode == Wifi24gMode::PROMISCUOUS) return;

    int16_t status = WiFi.scanComplete();
    if (status >= 0) {
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
        for (int16_t i = 0; i < status; ++i) {
            int32_t rssi = WiFi.RSSI(i);
            int32_t ch   = WiFi.channel(i);
            if (_filt.wifiChannelFilter != 0 && ch != _filt.wifiChannelFilter) continue;
            if (rssi < sq) continue;

            String ssid   = WiFi.SSID(i);
            uint8_t* bmac = WiFi.BSSID(i);
            uint32_t uid  = bmac ? fnv1aBytes(bmac, 6) : fnv1aStr(WiFi.BSSIDstr(i).c_str());

            char lbl[18];
            bool realName = false;
            if (ssid.length() > 0) {
                sanitizeAsciiLabel(reinterpret_cast<const uint8_t*>(ssid.c_str()), ssid.length(), lbl, sizeof(lbl));
                realName = (lbl[0] != '\0');
            }
            if (!realName) {
                String bs = WiFi.BSSIDstr(i);
                snprintf(lbl, sizeof(lbl), "HIDDEN %s", bs.substring(12).c_str());
                realName = true;
            }
            int freqInt = (ch == 14) ? 2484 : (2407 + static_cast<int>(ch) * 5);
            char bandBuf[24];
            snprintf(bandBuf, sizeof(bandBuf), "CH%d %dM", static_cast<int>(ch), freqInt);

            float distM = rssiToDistanceM(static_cast<float>(rssi), -44.0f);
            upsertSourceLocked(uid, SignalDomain::MW_2G4, lbl, realName, bandBuf,
                               static_cast<float>(freqInt), false, static_cast<float>(rssi),
                               static_cast<float>(ch), distM, false, 128, false, nowMs);
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        WiFi.scanDelete();
        _wifiScanRunning = false;
        _lastWifiTrigMs  = nowMs;
        syncWifiEngine(); // Resume promiscuous immediately in HYBRID mode
    } else if (status != WIFI_SCAN_RUNNING) {
        uint32_t period = (_mods.wifiMode == Wifi24gMode::AP_ONLY) ? 2500u : 14000u;
        if (_mods.wifiMode == Wifi24gMode::HYBRID && _filt.wifiChannelFilter != 0) {
            return; // Keep uninterrupted single-channel lock when channel filter is active
        }
        if (nowMs - _lastWifiTrigMs >= period) {
            if (_promiscActive) {
                esp_wifi_set_promiscuous(false);
                _promiscActive = false;
            }
            WiFi.scanNetworks(true, true, (_mods.wifiMode == Wifi24gMode::AP_ONLY), 48, _filt.wifiChannelFilter);
            _wifiScanRunning = true;
            _lastWifiTrigMs  = nowMs;
        }
    }
}

void SensorManager::updateSubGhz(uint32_t nowMs) {
    if (!_mods.subGhzEnabled || !_mods.rearCapOnline) return;
    if (nowMs - _lastSubGhzMs < 40) return;
    _lastSubGhzMs = nowMs;

    deselectAllSpi();

    float centerF   = _filt.subGhzFreqMHz;
    bool  sweepMode = _filt.subGhzSweepMode;
    float probeFreq = centerF;
    if (sweepMode) {
        float offset = (static_cast<int>(_sweepIndex) - 16) * 0.10f;
        probeFreq = centerF + offset;
    }

    float rssi = -110.0f;
    if (_mods.rearCap == RearCapMode::CAP_CC1101_U219 && _cc1101) {
        if (sweepMode) {
            _cc1101->setFrequency(probeFreq);
            applyCC1101BandSwitch(probeFreq);
            _cc1101->startReceive();
            applyCC1101BandSwitch(probeFreq);
        }
        rssi = _cc1101->getRSSI();
    } else if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214 && _sx1262) {
        if (_sx1262->getPacketLength() > 0) {
            float pktRssi = _sx1262->getRSSI();
            float pktSnr  = _sx1262->getSNR();
            char bandBuf[14];
            snprintf(bandBuf, sizeof(bandBuf), "%.2fMHz", centerF);
            float distM = rssiToDistanceM(pktRssi, -36.0f);
            if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
            upsertSourceLocked(0x58126200u + static_cast<uint32_t>(centerF * 10),
                               SignalDomain::SUB_GHZ, "LoRa PKT", true, bandBuf,
                               centerF, false, pktRssi, pktSnr, distM, false, 64, false, nowMs);
            if (_stateMutex) xSemaphoreGive(_stateMutex);
            _sx1262->startReceive();
        }
        if (sweepMode) {
            _sx1262->setFrequency(probeFreq);
            _sx1262->startReceive();
        }
        rssi = _sx1262->getRSSI(false);
    }

    uint8_t idx = _sweepIndex % 32;
    _subGhzSweepDbm[idx] = static_cast<int8_t>(constrain(static_cast<int>(roundf(rssi)), -120, -20));
    _sweepIndex = static_cast<uint8_t>((_sweepIndex + 1) % 32);

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_filt.activeDomain == SignalDomain::SUB_GHZ || _filt.activeDomain == SignalDomain::ALL) {
        uint8_t binAmp = static_cast<uint8_t>(constrain(static_cast<int>((rssi + 112.0f) * 1.6f), 2, 100));
        _env.spectrumBins[idx] = binAmp;
    }
    int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    if (rssi >= static_cast<float>(sq)) {
        char bandBuf[14];
        snprintf(bandBuf, sizeof(bandBuf), "%.2fMHz", probeFreq);
        const char* tag = (_mods.rearCap == RearCapMode::CAP_CC1101_U219) ? "SUBG CC1101" : "SUBG SX1262";
        float distM = rssiToDistanceM(rssi, -38.0f);
        uint32_t slotUid = 0xCC110000u + static_cast<uint32_t>(roundf(probeFreq * 4.0f));
        upsertSourceLocked(slotUid, SignalDomain::SUB_GHZ, tag, true, bandBuf,
                           probeFreq, false, rssi, 0.0f, distM, false, 32, false, nowMs);
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::updateNfc13M(uint32_t nowMs) {
    if (_mods.rearCap != RearCapMode::CAP_CC1101_U219 || !_mods.nfc13mEnabled || !_mods.nfcOnline) return;
    if (nowMs - _lastNfcMs < 180) return;
    _lastNfcMs = nowMs;

    uint8_t amp   = measureST25R3916Field();
    int     diff  = static_cast<int>(amp) - static_cast<int>(_mods.nfcBaselineAmp);
    int     adiff = abs(diff);

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.nfcLiveAmp = amp;
    if (adiff >= static_cast<int>(_mods.nfcThresholdDelta)) {
        // Passive tag detunes LC coil (diff < 0 or > 0); active external reader increases field (diff > 18)
        const char* tagLbl = (diff > 18) ? "READER NFC" : "TAG NFC 13M";
        float normDbm = constrain(-72.0f + static_cast<float>(adiff) * 1.25f, -75.0f, -22.0f);
        float distM   = constrain(0.095f - static_cast<float>(adiff) * 0.0018f, 0.01f, 0.09f);
        upsertSourceLocked(0x13560001u, SignalDomain::NFC_HF, tagLbl, true, "13.56MHz",
                           13.56f, false, normDbm, static_cast<float>(adiff), distM, true, 16, false, nowMs);
    } else if (adiff <= 2) {
        // Gentle slow baseline drift tracking against coil temperature shifts
        if ((nowMs / 180) % 16 == 0 && diff != 0) {
            _mods.nfcBaselineAmp = static_cast<uint8_t>(static_cast<int>(_mods.nfcBaselineAmp) + (diff > 0 ? 1 : -1));
            _env.nfcBaselineAmp  = _mods.nfcBaselineAmp;
        }
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::updateGnssL1(uint32_t nowMs) {
    if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214 || !_mods.gnssEnabled) return;

    bool gotChars = false;
    while (_extSerial.available() > 0) {
        char c = static_cast<char>(_extSerial.read());
        _gps.encode(c);
        gotChars = true;
        if (c == '$') {
            _nmeaPos = 0;
            _nmeaLine[_nmeaPos++] = c;
        } else if (c == '\r' || c == '\n') {
            if (_nmeaPos > 6) {
                _nmeaLine[_nmeaPos] = '\0';
                parseGnssGsvLine(_nmeaLine);
            }
            _nmeaPos = 0;
        } else if (_nmeaPos > 0 && static_cast<size_t>(_nmeaPos) + 1u < sizeof(_nmeaLine)) {
            _nmeaLine[_nmeaPos++] = c;
        }
    }
    if (gotChars && _gps.charsProcessed() > 16) {
        _mods.gnssOnline = true;
    }
    if (_mods.gnssOnline) {
        uint8_t fixSats = static_cast<uint8_t>(_gps.satellites.isValid() ? _gps.satellites.value() : 0);
        uint8_t totalSv = max(fixSats, _env.gnssInView);
        bool    hasFix  = _gps.location.isValid() && (_gps.location.age() < 4000);

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.gnssSats = fixSats;
        _env.gnssFix  = hasFix;
        if (hasFix) {
            _env.gnssLat = _gps.location.lat();
            _env.gnssLon = _gps.location.lng();
        }
        if (totalSv > 0) {
            char lbl[18];
            snprintf(lbl, sizeof(lbl), hasFix ? "GNSS %u FIX" : "GNSS %u SAT", totalSv);
            float pseudoDbm = constrain(-86.0f + totalSv * 2.4f, -86.0f, -48.0f);
            upsertSourceLocked(0x15754200u, SignalDomain::GNSS_L1, lbl, true, "1575.4MHz",
                               1575.42f, false, pseudoDbm, static_cast<float>(totalSv),
                               _filt.radarMaxRangeM * 0.92f, false, 32, false, nowMs);
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }
}

void SensorManager::updateMicrowave24G(uint32_t nowMs) {
    if (!_mods.extMw24gEnabled || _mods.rearCap == RearCapMode::CAP_LORA1262_U214) return;

    static uint8_t frame[32];
    static uint8_t idx = 0;

    while (_extSerial.available() > 0) {
        uint8_t b = static_cast<uint8_t>(_extSerial.read());
        if (idx == 0 && b != 0xF4) continue;
        if (idx == 1 && b != 0xF3) { idx = 0; continue; }
        if (idx == 2 && b != 0xF2) { idx = 0; continue; }
        if (idx == 3 && b != 0xF1) { idx = 0; continue; }
        frame[idx++] = b;
        if (idx >= 23) {
            _mods.extMw24gOnline = true;
            if (frame[7] == 0xAA && frame[8] != 0x00) {
                uint16_t distCm = static_cast<uint16_t>(frame[15]) | (static_cast<uint16_t>(frame[16]) << 8);
                uint8_t  energy = (frame[11] > frame[14]) ? frame[11] : frame[14];
                if (distCm > 0 && energy > 8) {
                    float distM = static_cast<float>(distCm) * 0.01f;
                    float eqDbm = -84.0f + (static_cast<float>(energy) * 0.55f);
                    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                    upsertSourceLocked(0x24125001u, SignalDomain::MW_24G, "RADAR 24G", true, "24.12GHz",
                                       24125.0f, false, eqDbm, static_cast<float>(energy),
                                       distM, true, 24, false, nowMs);
                    if (_stateMutex) xSemaphoreGive(_stateMutex);
                }
            }
            idx = 0;
        }
    }
}

void SensorManager::updateInfraredAndUv(uint32_t nowMs) {
    if (nowMs - _lastOpticalMs < 140) return;
    _lastOpticalMs = nowMs;

    if (_mods.irBeaconTxEnabled) {
        tone(AdvPins::IR_TX, 38000, 12);
    }

    // 1) 38 kHz Demodulated IR Receiver on Side Grove G1
    if (_mods.extIrRxEnabled && _irIsrAttached) {
        uint32_t edges = g_irEdgeTicks;
        g_irEdgeTicks  = 0;
        if (edges >= 4) {
            _mods.extIrUnitOnline = true;
            float norm  = constrain(static_cast<float>(edges) / 60.0f, 0.1f, 1.0f);
            float distM = 4.8f * (1.05f - 0.90f * norm);
            float eqDbm = -78.0f + norm * 46.0f;
            if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
            upsertSourceLocked(0x09400038u, SignalDomain::INFRARED, "IR 38kHz", true, "940nm NEC",
                               940.0f, true, eqDbm, static_cast<float>(edges), distM, true, 16, false, nowMs);
            if (_stateMutex) xSemaphoreGive(_stateMutex);
        }
    }

    // 2) Far-IR Thermal Presence Sensor STHS34PF80 (0x5A)
    if (_mods.extIrRxEnabled && _mods.extTmosOnline) {
        uint8_t buf[2] = {0};
        if (readI2CBytes(AdvPins::I2CAddr::STHS34PF80, 0x26, buf, 2, _tmosOnExI2C)) {
            int16_t presence = static_cast<int16_t>((static_cast<uint16_t>(buf[1]) << 8) | buf[0]);
            if (presence > 220) {
                float norm  = constrain(static_cast<float>(presence) / 3500.0f, 0.05f, 1.0f);
                float distM = 3.8f * (1.05f - 0.85f * sqrtf(norm));
                float eqDbm = -76.0f + norm * 42.0f;
                if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                upsertSourceLocked(0x09405A00u, SignalDomain::INFRARED, "TERMICO IR", true, "9.5um FIR",
                                   9500.0f, true, eqDbm, static_cast<float>(presence), distM, true, 16, false, nowMs);
                if (_stateMutex) xSemaphoreGive(_stateMutex);
            }
        }
    }

    // 3) Laser IR Time-of-Flight VL53L0X (0x29)
    if (_mods.extIrRxEnabled && _mods.extTofOnline) {
        uint8_t rbuf[12] = {0};
        if (readI2CBytes(AdvPins::I2CAddr::VL53L0X_TOF, 0x14, rbuf, 12, _tofOnExI2C)) {
            uint16_t distMm = (static_cast<uint16_t>(rbuf[10]) << 8) | rbuf[11];
            if (distMm >= 25 && distMm <= 2000) {
                float distM = static_cast<float>(distMm) * 0.001f;
                float eqDbm = constrain(-35.0f - distM * 20.0f, -80.0f, -30.0f);
                if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                upsertSourceLocked(0x09402900u, SignalDomain::INFRARED, "LASER ToF", true, "940nm ToF",
                                   940.0f, true, eqDbm, static_cast<float>(distMm), distM, true, 16, false, nowMs);
                if (_stateMutex) xSemaphoreGive(_stateMutex);
            }
            writeI2CReg(AdvPins::I2CAddr::VL53L0X_TOF, 0x00, 0x01, _tofOnExI2C);
        }
    }

    // 4) Ultraviolet Sensor: LTR390 (0x53), VEML6075 (0x10), or Analog GUVA-S12SD (G1)
    if (_mods.extUvEnabled) {
        float uvi = 0.0f;
        if (_mods.extUvI2cOnline && _mods.uvModel == UvSensorModel::LTR390_I2C) {
            uint8_t d[3] = {0};
            if (readI2CBytes(AdvPins::I2CAddr::LTR390_UV, 0x10, d, 3, _uvOnExI2C)) {
                uint32_t rawUv = static_cast<uint32_t>(d[0]) |
                                 (static_cast<uint32_t>(d[1]) << 8) |
                                 (static_cast<uint32_t>(d[2] & 0x0F) << 16);
                uvi = static_cast<float>(rawUv) / 230.0f;
            }
        } else if (_mods.extUvI2cOnline && _mods.uvModel == UvSensorModel::VEML6075_I2C) {
            uint8_t d[2] = {0};
            if (readI2CBytes(AdvPins::I2CAddr::VEML6075_UV, 0x07, d, 2, _uvOnExI2C)) {
                uint16_t uva = static_cast<uint16_t>(d[0]) | (static_cast<uint16_t>(d[1]) << 8);
                uvi = static_cast<float>(uva) * 0.0011f;
            }
        } else if (_mods.extUvAnalogEnabled) {
            uint32_t mv = analogReadMilliVolts(AdvPins::GROVE_WHITE);
            if (mv > 65) uvi = static_cast<float>(mv - 50) * 0.01f;
        }

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.uvIndex = uvi;
        if (uvi >= 0.15f) {
            float distM = constrain(1.8f / sqrtf(uvi + 0.1f), 0.10f, 12.0f);
            float eqDbm = constrain(-78.0f + uvi * 7.5f, -80.0f, -25.0f);
            upsertSourceLocked(0x03400053u, SignalDomain::ULTRAVIOLET, "SORGENTE UV", true, "340nm UVA",
                               340.0f, true, eqDbm, uvi, distM, true, 16, false, nowMs);
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }
}

void SensorManager::updateAcousticMic(uint32_t nowMs) {
    if (!_mods.acousticMicEnabled || !_mods.micOnline || _mods.audioClickEnabled) return;
    if (!M5.Mic.isRunning()) return;
    if (nowMs - _lastAcousticMs < 95) return;

    if (!_micCapturing) {
        if (M5.Mic.record(_micBuf, 256, 44100, false)) {
            _micCapturing   = true;
            _lastAcousticMs = nowMs;
        }
        return;
    }

    if (M5.Mic.isRecording() != 0) return;
    _micCapturing   = false;
    _lastAcousticMs = nowMs;

    // Remove DC mean & compute RMS acoustic dBFS + dominant zero-crossing frequency (100 Hz - 21 kHz)
    int64_t sum = 0;
    for (int i = 0; i < 256; ++i) sum += _micBuf[i];
    float mean = static_cast<float>(sum) / 256.0f;

    float sumSq = 0.0f;
    int   zCross = 0;
    float prev = static_cast<float>(_micBuf[0]) - mean;
    for (int i = 0; i < 256; ++i) {
        float v = static_cast<float>(_micBuf[i]) - mean;
        sumSq += v * v;
        if (i > 0 && ((prev < 0.0f && v >= 0.0f) || (prev >= 0.0f && v < 0.0f))) {
            ++zCross;
        }
        prev = v;
    }

    float rms   = sqrtf(sumSq / 256.0f);
    float dbfs  = 20.0f * log10f(fmaxf(rms, 1.0f) / 32768.0f); // [-90 .. 0 dBFS]
    float freqHz = (static_cast<float>(zCross) * 44100.0f) / (2.0f * 255.0f);

    // Queue next DMA capture immediately
    if (M5.Mic.record(_micBuf, 256, 44100, false)) {
        _micCapturing = true;
    }

    // Track ambient room acoustic floor & require >=3 sustained frames to ignore brief key clicks
    if (dbfs < _acousticFloorDb + 5.0f) {
        _acousticFloorDb = 0.92f * _acousticFloorDb + 0.08f * dbfs;
    }
    bool aboveFloor = (dbfs >= _acousticFloorDb + 10.5f) && (dbfs >= -58.0f);
    if (aboveFloor) {
        if (_acousticSustain < 10) ++_acousticSustain;
    } else {
        _acousticSustain = 0;
    }

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.acousticDb     = dbfs;
    _env.acousticFreqHz = freqHz;

    if (_filt.activeDomain == SignalDomain::ACOUSTIC) {
        int peakBin = constrain(static_cast<int>((freqHz / 21000.0f) * 31.0f), 0, 31);
        uint8_t amp = static_cast<uint8_t>(constrain(static_cast<int>((dbfs + 78.0f) * 1.5f), 3, 100));
        _env.spectrumBins[peakBin] = max(_env.spectrumBins[peakBin], amp);
    }

    if (_acousticSustain >= 3) {
        bool isUltrasonic = (freqHz >= 15500.0f);
        const char* lbl = isUltrasonic ? "ULTRASUONI" : "FONTE AUDIO";
        char bandBuf[14];
        if (freqHz >= 1000.0f) {
            snprintf(bandBuf, sizeof(bandBuf), "%.1f kHz", freqHz * 0.001f);
        } else {
            snprintf(bandBuf, sizeof(bandBuf), "%.0f Hz", freqHz);
        }
        float eqDbm = constrain(dbfs - 22.0f, -88.0f, -25.0f);
        float distM = constrain(powf(10.0f, (-34.0f - eqDbm) / 22.0f), 0.15f, 12.0f);
        uint32_t uid = isUltrasonic ? 0xAC002000u : 0xAC000100u;
        upsertSourceLocked(uid, SignalDomain::ACOUSTIC, lbl, true, bandBuf,
                           freqHz, false, eqDbm, freqHz, distM, false, 32, false, nowMs);
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::evaluateEnvironment(uint32_t nowMs) {
    if (nowMs - _lastEnvEvalMs < 550) return;
    _lastEnvEvalMs = nowMs;

    lockInI2C();
    int lvl = M5.Power.getBatteryLevel();
    unlockInI2C();

    // Estimate true RF noise floor:
    // - Lower quartile (25th percentile) of 32 swept Sub-GHz channels when Sub-GHz Cap is active
    // - ESP32-S3 hardware rx_ctrl.noise_floor EMA for 2.4 GHz
    float targetNf = static_cast<float>(_latestHwNoiseDbm);
    if (_mods.rearCapOnline && _mods.subGhzEnabled &&
        (_filt.activeDomain == SignalDomain::SUB_GHZ || _filt.activeDomain == SignalDomain::ALL)) {
        int8_t sorted[32];
        memcpy(sorted, _subGhzSweepDbm, sizeof(sorted));
        for (int i = 1; i < 32; ++i) {
            int8_t k = sorted[i];
            int j = i;
            while (j > 0 && sorted[j - 1] > k) {
                sorted[j] = sorted[j - 1];
                --j;
            }
            sorted[j] = k;
        }
        targetNf = static_cast<float>(sorted[8]); // 25th percentile
    }
    targetNf = constrain(targetNf, -104.0f, -72.0f);

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.batteryPct    = static_cast<uint8_t>(constrain(lvl, 0, 100));
    _env.noiseFloorDbm = 0.75f * _env.noiseFloorDbm + 0.25f * targetNf;
    _env.squelchDbm    = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);

    size_t mwCount = 0, subCount = 0, total = 0;
    float maxDbm = -110.0f;
    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        if (!_sources[i].active) continue;
        ++total;
        if (_sources[i].strengthDbm > maxDbm) maxDbm = _sources[i].strengthDbm;
        if (_sources[i].domain == SignalDomain::MW_2G4) ++mwCount;
        if (_sources[i].domain == SignalDomain::SUB_GHZ || _sources[i].domain == SignalDomain::MW_24G) ++subCount;
    }

    if (_env.gnssFix || _env.uvIndex >= 2.0f) {
        _env.profile = EnvironmentProfile::OUTDOOR_SOLAR;
    } else if (subCount >= 2 && maxDbm > -65.0f) {
        _env.profile = EnvironmentProfile::INDUSTRIAL_RF;
    } else if (mwCount >= 8 || _env.wifiPktPerSec >= 120) {
        _env.profile = EnvironmentProfile::DENSE_OFFICE;
    } else if (total >= 1) {
        _env.profile = EnvironmentProfile::INDOOR_HOME;
    } else {
        _env.profile = EnvironmentProfile::QUIET_CHAMBER;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::pruneStaleSources(uint32_t nowMs) {
    if (nowMs - _lastPruneMs < 450) return;
    _lastPruneMs = nowMs;

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        if (!_sources[i].active) continue;
        uint32_t ttl = (_sources[i].domain == SignalDomain::MW_2G4) ? 8500u : 3500u;
        if (nowMs - _sources[i].lastSeenMs > ttl) {
            _sources[i].active = false;
        }
    }
    for (int i = 0; i < 32; ++i) {
        if (_env.spectrumBins[i] > 3) _env.spectrumBins[i] -= 3;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::runAcquisitionStep(uint32_t nowMs) {
    // Execute any deferred hardware reconfiguration requests from Core 1 UI safely on Core 0
    if (_pendingAutoDetect) {
        _pendingAutoDetect = false;
        autoDetectHardware();
    }
    if (_pendingCapChange) {
        _pendingCapChange = false;
        setRearCap(_pendingCapMode, true);
    }
    if (_pendingGroveReconf) {
        _pendingGroveReconf = false;
        reconfigureGrovePins();
    }
    if (_pendingFreqSync) {
        _pendingFreqSync = false;
        syncRadioFrequency();
    }
    if (_pendingAudioSync) {
        _pendingAudioSync = false;
        syncAudioCodecRoute();
    }
    if (_pendingBleSync) {
        _pendingBleSync = false;
        syncBleEngine();
    }
    if (_pendingWifiSync) {
        _pendingWifiSync = false;
        syncWifiEngine();
    }

    if (_mods.scanPaused) {
        if (nowMs - _lastEnvEvalMs >= 1000) {
            _lastEnvEvalMs = nowMs;
            lockInI2C();
            int lvl = M5.Power.getBatteryLevel();
            unlockInI2C();
            if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
            _env.batteryPct = static_cast<uint8_t>(constrain(lvl, 0, 100));
            if (_stateMutex) xSemaphoreGive(_stateMutex);
        }
        return;
    }

    drainRfEventRing(nowMs);
    updateWifi24G(nowMs);
    updateSubGhz(nowMs);
    updateNfc13M(nowMs);
    updateGnssL1(nowMs);
    updateMicrowave24G(nowMs);
    updateInfraredAndUv(nowMs);
    updateAcousticMic(nowMs);
    pruneStaleSources(nowMs);
    evaluateEnvironment(nowMs);
}

// ============================================================================
// THREAD-SAFE UI QUERIES & CONTROLS (Called from Core 1)
// ============================================================================

bool SensorManager::isDomainScannable(SignalDomain d) const {
    switch (d) {
        case SignalDomain::ALL:         return true;
        case SignalDomain::NFC_HF:      return _mods.nfc13mEnabled && _mods.nfcOnline;
        case SignalDomain::SUB_GHZ:     return _mods.subGhzEnabled && _mods.rearCapOnline;
        case SignalDomain::GNSS_L1:     return _mods.gnssEnabled && (_mods.gnssOnline || _mods.rearCap == RearCapMode::CAP_LORA1262_U214);
        case SignalDomain::MW_2G4:      return _mods.wifi24gEnabled || _mods.ble24gEnabled;
        case SignalDomain::MW_24G:      return _mods.extMw24gEnabled;
        case SignalDomain::INFRARED:    return _mods.extIrRxEnabled;
        case SignalDomain::ULTRAVIOLET: return _mods.extUvEnabled && (_mods.extUvI2cOnline || _mods.extUvAnalogEnabled);
        case SignalDomain::ACOUSTIC:    return _mods.acousticMicEnabled && _mods.micOnline && !_mods.audioClickEnabled;
        default:                        return false;
    }
}

uint8_t SensorManager::countScannableDomains() const {
    uint8_t cnt = 0;
    for (uint8_t i = 1; i < static_cast<uint8_t>(SignalDomain::COUNT); ++i) {
        if (isDomainScannable(static_cast<SignalDomain>(i))) ++cnt;
    }
    return cnt;
}

uint8_t SensorManager::countDetectedModules() const {
    uint8_t cnt = 2; // Wi-Fi 2.4G + BLE 5.0
    if (_mods.imuOnline)       ++cnt;
    if (_mods.micOnline)       ++cnt;
    if (_mods.rearCapOnline)   ++cnt;
    if (_mods.nfcOnline)       ++cnt;
    if (_mods.gnssOnline)      ++cnt;
    if (_mods.extMw24gOnline)  ++cnt;
    if (_mods.extIrUnitOnline) ++cnt;
    if (_mods.extTmosOnline)   ++cnt;
    if (_mods.extTofOnline)    ++cnt;
    if (_mods.extUvI2cOnline)  ++cnt;
    return cnt;
}

void SensorManager::syncActiveDomain() {
    if (!isDomainScannable(_filt.activeDomain)) {
        _filt.activeDomain = SignalDomain::ALL;
    }
}

void SensorManager::cycleDomainFilter(int dir) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    const int total = static_cast<int>(SignalDomain::COUNT);
    int cur  = static_cast<int>(_filt.activeDomain);
    int step = (dir >= 0) ? 1 : -1;
    for (int i = 0; i < total; ++i) {
        cur = (cur + step + total) % total;
        SignalDomain cand = static_cast<SignalDomain>(cur);
        if (isDomainScannable(cand)) {
            _filt.activeDomain = cand;
            break;
        }
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::resetDomainToAll() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.activeDomain = SignalDomain::ALL;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::requestAutoDetect() {
    _pendingAutoDetect = true;
}

void SensorManager::requestRearCap(RearCapMode mode) {
    _pendingCapMode   = mode;
    _pendingCapChange = true;
}

void SensorManager::requestZeroHeadingAndCalibrate() {
    _pendingImuCalib = true;
}

void SensorManager::clearSources() {
    portENTER_CRITICAL(&g_rfRingMux);
    _rfHead = 0;
    _rfTail = 0;
    portEXIT_CRITICAL(&g_rfRingMux);

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        _sources[i].active = false;
    }
    memset(_env.spectrumBins, 0, sizeof(_env.spectrumBins));
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::cycleWifiMode() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    uint8_t next = (static_cast<uint8_t>(_mods.wifiMode) + 1) % 3;
    _mods.wifiMode = static_cast<Wifi24gMode>(next);
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingWifiSync = true;
}

void SensorManager::toggleAutoSquelch() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.autoSquelch = !_filt.autoSquelch;
    _env.squelchDbm   = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::adjustSquelch(int dir) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_filt.autoSquelch) {
        _filt.squelchMarginDb = static_cast<int8_t>(constrain(static_cast<int>(_filt.squelchMarginDb) + dir * 2, 4, 28));
    } else {
        _filt.rssiThresholdDbm = static_cast<int8_t>(constrain(static_cast<int>(_filt.rssiThresholdDbm) + dir * 3, -105, -45));
    }
    _env.squelchDbm = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::adjustWifiChannel(int dir) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    int ch = static_cast<int>(_filt.wifiChannelFilter) + dir;
    if (ch < 0) ch = 14;
    if (ch > 14) ch = 0;
    _filt.wifiChannelFilter = static_cast<uint8_t>(ch);
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingWifiSync = true;
}

void SensorManager::adjustPathLoss(int dir) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.pathLossExponent = constrain(_filt.pathLossExponent + dir * 0.2f, 1.8f, 3.8f);
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::toggleSubGhzSweep() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.subGhzSweepMode = !_filt.subGhzSweepMode;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingFreqSync = true;
}

void SensorManager::setScanPaused(bool paused) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _mods.scanPaused = paused;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingWifiSync  = true;
    _pendingBleSync   = true;
    _pendingAudioSync = true;
}

void SensorManager::toggleModuleById(int idx) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    switch (idx) {
        case 0: {
            uint8_t next = (static_cast<uint8_t>(_mods.rearCap) + 1) % 3;
            _pendingCapMode   = static_cast<RearCapMode>(next);
            _pendingCapChange = true;
            break;
        }
        case 1:
            _mods.wifi24gEnabled = !_mods.wifi24gEnabled;
            syncActiveDomain();
            _pendingWifiSync = true;
            break;
        case 2:
            _mods.ble24gEnabled = !_mods.ble24gEnabled;
            syncActiveDomain();
            _pendingBleSync = true;
            break;
        case 3:
            if (_mods.micOnline) {
                _mods.acousticMicEnabled = !_mods.acousticMicEnabled;
                if (_mods.acousticMicEnabled) _mods.audioClickEnabled = false;
                syncActiveDomain();
                _pendingAudioSync = true;
            }
            break;
        case 4:
            if (_mods.imuOnline) _mods.imuCompassEnabled = !_mods.imuCompassEnabled;
            break;
        case 5:
            if (_mods.rearCapOnline) {
                _mods.subGhzEnabled = !_mods.subGhzEnabled;
                syncActiveDomain();
            }
            break;
        case 6:
            if (_mods.nfcOnline) {
                _mods.nfc13mEnabled = !_mods.nfc13mEnabled;
                syncActiveDomain();
            }
            break;
        case 7:
            if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
                _mods.gnssEnabled = !_mods.gnssEnabled;
                syncActiveDomain();
            }
            break;
        case 8:
            if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214) {
                _mods.extMw24gEnabled = !_mods.extMw24gEnabled;
                syncActiveDomain();
                _pendingGroveReconf = true;
            }
            break;
        case 9:
            _mods.extIrRxEnabled = !_mods.extIrRxEnabled;
            syncActiveDomain();
            _pendingGroveReconf = true;
            break;
        case 10:
            _mods.irBeaconTxEnabled = !_mods.irBeaconTxEnabled;
            break;
        case 11:
            if (_mods.extUvI2cOnline) {
                _mods.extUvEnabled       = !_mods.extUvEnabled;
                _mods.extUvAnalogEnabled = false;
            } else {
                _mods.extUvAnalogEnabled = !_mods.extUvAnalogEnabled;
                _mods.extUvEnabled       = _mods.extUvAnalogEnabled;
                _mods.uvModel            = _mods.extUvAnalogEnabled ? UvSensorModel::GUVA_ANALOG : UvSensorModel::NONE;
            }
            syncActiveDomain();
            _pendingGroveReconf = true;
            break;
        case 12:
            _mods.audioClickEnabled = !_mods.audioClickEnabled;
            syncActiveDomain();
            _pendingAudioSync = true;
            break;
        default: break;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::cycleSubGhzPreset(int dir) {
    int p = static_cast<int>(_filt.subGhzPreset) + ((dir >= 0) ? 1 : -1);
    if (p < 0) p = 3;
    if (p > 3) p = 0;
    if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        p = (_filt.subGhzPreset == SubGhzPreset::BAND_868) ? 3 : 2;
    }
    selectSubGhzPreset(static_cast<SubGhzPreset>(p));
}

void SensorManager::selectSubGhzPreset(SubGhzPreset preset) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214 &&
        (preset == SubGhzPreset::BAND_315 || preset == SubGhzPreset::BAND_433)) {
        preset = SubGhzPreset::BAND_868;
    }
    _filt.subGhzPreset = preset;
    switch (preset) {
        case SubGhzPreset::BAND_315: _filt.subGhzFreqMHz = 315.00f; break;
        case SubGhzPreset::BAND_433: _filt.subGhzFreqMHz = 433.92f; break;
        case SubGhzPreset::BAND_868: _filt.subGhzFreqMHz = 868.35f; break;
        case SubGhzPreset::BAND_915: _filt.subGhzFreqMHz = 915.00f; break;
        default: break;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);

    if (_workerTask == nullptr) {
        syncRadioFrequency();
    } else {
        _pendingFreqSync = true;
    }
}

void SensorManager::stepFrequency(int dir) {
    if (_filt.activeDomain == SignalDomain::MW_2G4 || !_mods.rearCapOnline) {
        adjustWifiChannel(dir);
        return;
    }
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    float minF = (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) ? 868.0f : 300.0f;
    float maxF = (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) ? 923.0f : 928.0f;
    _filt.subGhzFreqMHz = constrain(_filt.subGhzFreqMHz + static_cast<float>(dir) * _filt.subGhzStepMHz, minF, maxF);
    if (_stateMutex) xSemaphoreGive(_stateMutex);

    if (_workerTask == nullptr) {
        syncRadioFrequency();
    } else {
        _pendingFreqSync = true;
    }
}

void SensorManager::cycleRadarRange() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_filt.radarMaxRangeM < 3.0f)       _filt.radarMaxRangeM = 5.0f;
    else if (_filt.radarMaxRangeM < 8.0f)  _filt.radarMaxRangeM = 15.0f;
    else if (_filt.radarMaxRangeM < 25.0f) _filt.radarMaxRangeM = 50.0f;
    else                                   _filt.radarMaxRangeM = 2.0f;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

size_t SensorManager::getFilteredSources(const SignalSource* outList[], size_t maxCount) const {
    size_t n = 0;
    int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    for (size_t i = 0; i < MAX_SOURCES && n < maxCount; ++i) {
        const SignalSource& s = _sources[i];
        if (!s.active) continue;
        if (!isDomainScannable(s.domain)) continue;
        if (_filt.activeDomain != SignalDomain::ALL && s.domain != _filt.activeDomain) continue;
        if (s.domain == SignalDomain::MW_2G4 || s.domain == SignalDomain::SUB_GHZ) {
            if (s.strengthDbm < static_cast<float>(sq)) continue;
        }
        outList[n++] = &s;
    }
    for (size_t i = 1; i < n; ++i) {
        const SignalSource* key = outList[i];
        size_t j = i;
        while (j > 0 && outList[j - 1]->distanceM > key->distanceM) {
            outList[j] = outList[j - 1];
            --j;
        }
        outList[j] = key;
    }
    return n;
}

void SensorManager::getUiSnapshot(ModuleConfig& outMods, FilterConfig& outFilt,
                                  EnvironmentState& outEnv, SignalSource outSources[],
                                  size_t& outFilteredCount) const {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    outMods = _mods;
    outFilt = _filt;
    outEnv  = _env;
    const SignalSource* ptrs[MAX_SOURCES];
    size_t n = getFilteredSources(ptrs, MAX_SOURCES);
    for (size_t i = 0; i < n; ++i) {
        outSources[i] = *ptrs[i];
    }
    outFilteredCount = n;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}
