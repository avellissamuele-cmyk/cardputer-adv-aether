#include "SensorManager.h"
#include "ConfigStore.h"
#include "IrDecoder.h"
#include "UiTheme.h"
#include <M5Cardputer.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <driver/gpio.h>
#include <driver/rmt.h>
#include <soc/gpio_struct.h>
#if __has_include(<esp_coexist.h>)
#include <esp_coexist.h>
#define AETHER_HAS_ESP_COEX 1
#else
#define AETHER_HAS_ESP_COEX 0
#endif
#include <NimBLEDevice.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {

SensorManager* g_activeMgr = nullptr;
portMUX_TYPE   g_rfRingMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE   g_irMux     = portMUX_INITIALIZER_UNLOCKED;

// Dedicated ESP32-S3 RMT TX channels (zero conflict with M5GFX LEDC backlight timer 3)
constexpr uint8_t kRmtChOnboardIrG44 = 0;
constexpr uint8_t kRmtChGroveIrG2    = 1;

// Interleaved 2.4 GHz hop table prioritizing non-overlapping 1/6/11 evenly
constexpr uint8_t kWifiHopOrder[13] = {1, 6, 11, 2, 7, 12, 3, 8, 13, 4, 9, 5, 10};

// ============================================================================
// IRAM-SAFE MICROSECOND ISR FOR M5STACK UNIT IR (SKU: U002, G1 RX 38kHz)
// IRM-3638T output on G1 is ACTIVE-LOW: LOW = 38kHz 940nm MARK, HIGH = SPACE
// Uses direct GPIO.in register read (safe during SPI Flash/NVS cache-disabled windows)
// ============================================================================
constexpr uint8_t MAX_IR_DURATIONS = 100; // Up to 50 [mark, space] pairs (covers 32-bit NEC/Samsung)

volatile uint32_t g_irLastEdgeUs    = 0;
volatile uint32_t g_irIgnoreUntilUs = 0;
volatile uint32_t g_irWindowEdges   = 0;
volatile uint32_t g_irWindowMarkUs  = 0;
uint16_t          g_irWorkDur[MAX_IR_DURATIONS]  = {0};
volatile uint8_t  g_irWorkLen       = 0;
uint16_t          g_irReadyDur[MAX_IR_DURATIONS] = {0};
volatile uint8_t  g_irReadyLen      = 0;
volatile bool     g_irFrameReady    = false;

void IRAM_ATTR onIrReceiverChange() {
    uint32_t nowUs = micros();
    int pinLevel   = static_cast<int>((GPIO.in >> AdvPins::U002_IR_RX_PIN) & 0x1u);

    portENTER_CRITICAL_ISR(&g_irMux);
    if (g_irIgnoreUntilUs != 0 && static_cast<int32_t>(nowUs - g_irIgnoreUntilUs) < 0) {
        g_irLastEdgeUs = nowUs;
        portEXIT_CRITICAL_ISR(&g_irMux);
        return;
    }

    uint32_t prevUs = g_irLastEdgeUs;
    uint32_t dtUs   = (prevUs == 0) ? 0u : (nowUs - prevUs);

    // Reject sub-carrier / EMI glitches shorter than 130 us
    if (prevUs != 0 && dtUs < 130u) {
        portEXIT_CRITICAL_ISR(&g_irMux);
        return;
    }
    g_irLastEdgeUs = nowUs;

    if (pinLevel == LOW) {
        // HIGH -> LOW: Start of 38kHz MARK; dtUs is the preceding SPACE duration
        g_irWindowEdges = g_irWindowEdges + 1u;
        if (g_irWorkLen > 0) {
            if (dtUs >= 12000u) {
                // Frame gap (>= 12 ms) terminates previous IR command
                if (!g_irFrameReady && g_irWorkLen >= 3) {
                    uint8_t n = g_irWorkLen;
                    for (uint8_t i = 0; i < n; ++i) g_irReadyDur[i] = g_irWorkDur[i];
                    g_irReadyLen   = n;
                    g_irFrameReady = true;
                }
                g_irWorkLen = 0;
            } else if ((g_irWorkLen & 1u) == 1u && g_irWorkLen < MAX_IR_DURATIONS) {
                g_irWorkDur[g_irWorkLen] = static_cast<uint16_t>(dtUs > 65000u ? 65000u : dtUs);
                g_irWorkLen = static_cast<uint8_t>(g_irWorkLen + 1u);
            } else {
                g_irWorkLen = 0;
            }
        }
    } else {
        // LOW -> HIGH: End of 38kHz MARK; dtUs is the MARK duration
        if (dtUs >= 130u && dtUs <= 25000u) {
            g_irWindowEdges  = g_irWindowEdges + 1u;
            g_irWindowMarkUs = g_irWindowMarkUs + dtUs;
            if ((g_irWorkLen & 1u) == 0u && g_irWorkLen < MAX_IR_DURATIONS) {
                g_irWorkDur[g_irWorkLen] = static_cast<uint16_t>(dtUs);
                g_irWorkLen = static_cast<uint8_t>(g_irWorkLen + 1u);
            }
        } else {
            g_irWorkLen = 0;
        }
    }
    portEXIT_CRITICAL_ISR(&g_irMux);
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
    while (deg < 0.0f)    deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

void sanitizeAsciiLabel(const uint8_t* src, size_t srcLen, char* dst, size_t dstSize) {
    if (dstSize == 0) return;
    size_t out = 0;
    for (size_t i = 0; i < srcLen && out + 1 < dstSize; ++i) {
        uint8_t c = src[i];
        if (c == 0) break;
        if (c >= 32 && c <= 126) {
            dst[out++] = static_cast<char>(c);
        }
    }
    dst[out] = '\0';
}

void formatMac6(const uint8_t* m, char* out, size_t outSize) {
    snprintf(out, outSize, "%02X:%02X:%02X:%02X:%02X:%02X",
             m[0], m[1], m[2], m[3], m[4], m[5]);
}

// Safely normalize ESP32-S3 rx_ctrl.noise_floor (can be 1 dBm or 0.25 dBm bitfield that wraps!)
int8_t sanitizeEsp32NoiseFloor(int rawNf) {
    if (rawNf >= -102 && rawNf <= -84) {
        return static_cast<int8_t>(rawNf);
    }
    if (rawNf <= -21 && rawNf >= -26) {
        return static_cast<int8_t>(rawNf * 4);
    }
    return -95;
}

// ============================================================================
// ESP-IDF 802.11 PROMISCUOUS PACKET CLASSIFIER (Runs on Wi-Fi Core 0 Task)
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
    if ((ta[0] & 0x01) != 0) return; // Ignore multicast source MACs

    uint8_t ch = (rx.channel >= 1 && rx.channel <= 14) ? static_cast<uint8_t>(rx.channel) : 1;
    int8_t  nf = sanitizeEsp32NoiseFloor(static_cast<int>(rx.noise_floor));

    char macStr[20] = {0};
    formatMac6(ta, macStr, sizeof(macStr));

    char          lbl[22]      = {0};
    char          proto[16]    = {0};
    bool          hasRealName  = false;
    bool          highRateCand = false;
    int8_t        refRssiAt1m  = -45;
    WigleAuthType wigleAuth    = WigleAuthType::NONE;

    if (ftype == 0) {
        // --- MANAGEMENT FRAMES ---
        if (subtype == 8 || subtype == 5) {
            refRssiAt1m = -44;
            snprintf(proto, sizeof(proto), "%s", (subtype == 8) ? "802.11 Beacon" : "Probe Resp");
            uint16_t capInfo = (slen >= 36)
                                   ? (static_cast<uint16_t>(p[34]) | (static_cast<uint16_t>(p[35]) << 8))
                                   : 0u;
            wigleAuth = ((capInfo & 0x0010u) != 0u) ? WigleAuthType::WIFI_WEP : WigleAuthType::WIFI_OPEN;

            int maxOff = static_cast<int>(slen) - 4;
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
                        snprintf(proto, sizeof(proto), "Hidden AP");
                        hasRealName = true;
                    }
                } else if (tag == 3 && len == 1 && p[pos + 2] >= 1 && p[pos + 2] <= 14) {
                    ch = p[pos + 2];
                } else if (tag == 48 && len >= 2) {
                    // RSN Information Element (WPA2 / WPA3 / Enterprise)
                    wigleAuth = WigleAuthType::WIFI_WPA2_PSK;
                    const uint8_t* rsn = p + pos + 2;
                    for (uint8_t k = 0; k + 4 <= len; ++k) {
                        if (rsn[k] == 0x00 && rsn[k + 1] == 0x0F && rsn[k + 2] == 0xAC) {
                            if (rsn[k + 3] == 0x08 || rsn[k + 3] == 0x12) {
                                wigleAuth = WigleAuthType::WIFI_WPA3_SAE;
                            } else if (rsn[k + 3] == 0x01 || rsn[k + 3] == 0x05) {
                                wigleAuth = WigleAuthType::WIFI_WPA2_ENT;
                            }
                        }
                    }
                } else if (tag == 221 && len >= 4) {
                    const uint8_t* oui = p + pos + 2;
                    if (oui[0] == 0x00 && oui[1] == 0x50 && oui[2] == 0xF2 && oui[3] == 0x01) {
                        if (wigleAuth == WigleAuthType::WIFI_WEP || wigleAuth == WigleAuthType::WIFI_OPEN) {
                            wigleAuth = WigleAuthType::WIFI_WPA_PSK;
                        }
                    } else if ((oui[0] == 0x60 && oui[1] == 0x60 && oui[2] == 0x1F) ||
                               (oui[0] == 0xFA && oui[1] == 0x0B && oui[2] == 0xBC) ||
                               (oui[0] == 0x90 && oui[1] == 0x3A && oui[2] == 0xE6)) {
                        snprintf(lbl, sizeof(lbl), "DRONE %02X:%02X", ta[4], ta[5]);
                        snprintf(proto, sizeof(proto), "Drone OUI");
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
            refRssiAt1m = -49;
            snprintf(proto, sizeof(proto), "Probe Req");
            if (ta[0] & 0x02) {
                snprintf(lbl, sizeof(lbl), "SMARTPH %02X:%02X", ta[4], ta[5]);
            } else {
                snprintf(lbl, sizeof(lbl), "CLIENT %02X:%02X", ta[4], ta[5]);
            }
        } else if (subtype == 13 && slen >= 30) {
            uint8_t cat = p[24];
            if (cat == 0x7F) {
                const uint8_t* oui = p + 25;
                if ((oui[0] == 0x18 && oui[1] == 0xFE && oui[2] == 0x34) ||
                    (oui[0] == 0x24 && oui[1] == 0x0A && oui[2] == 0xC4) ||
                    (oui[0] == 0x30 && oui[1] == 0xAE && oui[2] == 0xA4) ||
                    (oui[0] == 0x7C && oui[1] == 0xDF && oui[2] == 0xA1)) {
                    snprintf(lbl, sizeof(lbl), "ESP-NOW %02X:%02X", ta[4], ta[5]);
                    snprintf(proto, sizeof(proto), "ESP-NOW");
                    hasRealName = true;
                    refRssiAt1m = -46;
                } else if (oui[0] == 0x50 && oui[1] == 0x6F && oui[2] == 0x9A) {
                    snprintf(lbl, sizeof(lbl), "WIFI-P2P %02X:%02X", ta[4], ta[5]);
                    snprintf(proto, sizeof(proto), "Wi-Fi P2P");
                    hasRealName = true;
                } else if ((oui[0] == 0x60 && oui[1] == 0x60 && oui[2] == 0x1F) ||
                           (oui[0] == 0xFA && oui[1] == 0x0B && oui[2] == 0xBC)) {
                    snprintf(lbl, sizeof(lbl), "DRONE %02X:%02X", ta[4], ta[5]);
                    snprintf(proto, sizeof(proto), "Drone OUI");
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
        // --- DATA FRAMES ---
        bool toDs    = (fc1 & 0x01) != 0;
        bool fromDs  = (fc1 & 0x02) != 0;
        highRateCand = (slen >= 520);

        if (!toDs && fromDs) {
            refRssiAt1m = -44;
            snprintf(lbl, sizeof(lbl), "AP %02X:%02X:%02X", ta[3], ta[4], ta[5]);
            snprintf(proto, sizeof(proto), "802.11 AP Data");
        } else if (toDs && !fromDs) {
            refRssiAt1m = -48;
            snprintf(proto, sizeof(proto), "STA Data");
            if (ta[0] & 0x02) {
                snprintf(lbl, sizeof(lbl), "MOB STA %02X:%02X", ta[4], ta[5]);
            } else {
                snprintf(lbl, sizeof(lbl), "IOT/STA %02X:%02X", ta[4], ta[5]);
            }
        } else if (!toDs && !fromDs) {
            refRssiAt1m  = -43;
            highRateCand = true;
            snprintf(lbl, sizeof(lbl), "FPV/RAW %02X:%02X", ta[4], ta[5]);
            snprintf(proto, sizeof(proto), "FPV/Broadcast");
        } else {
            refRssiAt1m = -44;
            snprintf(lbl, sizeof(lbl), "MESH %02X:%02X:%02X", ta[3], ta[4], ta[5]);
            snprintf(proto, sizeof(proto), "WDS Mesh");
        }
    } else {
        return;
    }

    int8_t rssi = rx.rssi;
    if (rssi > -10 || rssi < -108) return; // Discard corrupted PHY header RSSI

    float freqMHz = (ch == 14) ? 2484.0f : static_cast<float>(2407 + ch * 5);
    uint32_t uid  = fnv1aBytes(ta, 6);
    g_activeMgr->pushRfCallbackEvent(uid, SignalDomain::MW_2G4, lbl, hasRealName,
                                     macStr, proto, ch, freqMHz, rssi, refRssiAt1m,
                                     nf, slen, highRateCand, wigleAuth);
}

// ============================================================================
// ZERO-HEAP NIMBLE ASYNC BLE 5.0 CALLBACKS (Direct Raw AD Payload Parser)
// ============================================================================
class AetherNimBleCallbacks : public NimBLEScanCallbacks {
public:
    void onResult(const NimBLEAdvertisedDevice* dev) override {
        if (!g_activeMgr || !dev) return;

        int8_t rssi  = dev->getRSSI();
        int8_t ref1m = -53;

        // NimBLE stores BLE MAC bytes in inverse little-endian order: val[5]..val[0]
        const uint8_t* rawVal = dev->getAddress().getVal();
        if (!rawVal) return;
        const uint8_t macBytes[6] = {
            rawVal[5], rawVal[4], rawVal[3], rawVal[2], rawVal[1], rawVal[0]
        };
        char macStr[20] = {0};
        formatMac6(macBytes, macStr, sizeof(macStr));
        uint32_t uid = fnv1aStr(macStr) ^ 0xB1E50000u;

        char lbl[22]     = {0};
        char proto[16]   = "BLE 5.0 Adv";
        bool hasRealName = false;
        bool fullNameSet = false;

        // Parse raw BLE AD structures directly from m_payload without std::string heap allocations
        const std::vector<uint8_t>& payload = dev->getPayload();
        const uint8_t* ad    = payload.data();
        const size_t   adLen = payload.size();
        const char*    tail5 = macStr + 12; // Last 5 chars "EE:FF" of "AA:BB:CC:DD:EE:FF"

        size_t pos = 0;
        while (pos + 1 < adLen) {
            uint8_t flen = ad[pos];
            if (flen == 0 || pos + 1 + flen > adLen) break;
            uint8_t        adType = ad[pos + 1];
            const uint8_t* fdata  = ad + pos + 2;
            size_t         dlen   = flen - 1;

            if ((adType == 0x09 || (adType == 0x08 && !fullNameSet)) && dlen > 0) {
                char cand[22] = {0};
                sanitizeAsciiLabel(fdata, dlen, cand, sizeof(cand));
                if (cand[0] != '\0') {
                    snprintf(lbl, sizeof(lbl), "%s", cand);
                    hasRealName = true;
                    if (adType == 0x09) fullNameSet = true;
                }
            } else if (adType == 0x0A && dlen >= 1) {
                int txp = static_cast<int>(static_cast<int8_t>(fdata[0]));
                if (txp >= -30 && txp <= 20) {
                    ref1m = static_cast<int8_t>(constrain(txp - 41, -68, -42));
                }
            } else if (adType == 0xFF && dlen >= 2) {
                uint16_t cid = static_cast<uint16_t>(fdata[0]) |
                               (static_cast<uint16_t>(fdata[1]) << 8);
                if (cid == 0x004C) {
                    uint8_t sub = (dlen >= 3) ? fdata[2] : 0;
                    if (sub == 0x12) {
                        snprintf(proto, sizeof(proto), "Apple FindMy");
                        if (!hasRealName) { snprintf(lbl, sizeof(lbl), "AIRTAG %.11s", tail5); hasRealName = true; }
                    } else if (sub == 0x07) {
                        snprintf(proto, sizeof(proto), "Apple AirPods");
                        if (!hasRealName) { snprintf(lbl, sizeof(lbl), "AIRPODS %.11s", tail5); hasRealName = true; }
                    } else {
                        snprintf(proto, sizeof(proto), "Apple BLE");
                        if (!hasRealName) { snprintf(lbl, sizeof(lbl), "APPLE %.11s", tail5); hasRealName = true; }
                    }
                } else if (cid == 0x0075) {
                    snprintf(proto, sizeof(proto), "Samsung BLE");
                    if (!hasRealName) { snprintf(lbl, sizeof(lbl), "SAMSUNG %.11s", tail5); hasRealName = true; }
                } else if (cid == 0x0006) {
                    snprintf(proto, sizeof(proto), "Microsoft BLE");
                    if (!hasRealName) { snprintf(lbl, sizeof(lbl), "MSFT %.11s", tail5); hasRealName = true; }
                } else if (cid == 0x00E0) {
                    snprintf(proto, sizeof(proto), "Google BLE");
                    if (!hasRealName) { snprintf(lbl, sizeof(lbl), "GOOGLE %.11s", tail5); hasRealName = true; }
                }
            } else if ((adType == 0x02 || adType == 0x03) && dlen >= 2) {
                for (size_t u = 0; u + 1 < dlen; u += 2) {
                    uint16_t uuid16 = static_cast<uint16_t>(fdata[u]) |
                                      (static_cast<uint16_t>(fdata[u + 1]) << 8);
                    if (uuid16 == 0xFEAA) {
                        snprintf(proto, sizeof(proto), "Eddystone");
                        if (!hasRealName) { snprintf(lbl, sizeof(lbl), "EDDYSTONE"); hasRealName = true; }
                    } else if (uuid16 == 0xFEED) {
                        snprintf(proto, sizeof(proto), "Tile Beacon");
                        if (!hasRealName) { snprintf(lbl, sizeof(lbl), "TILE TAG"); hasRealName = true; }
                    }
                }
            } else if (adType == 0x16 && dlen >= 2) {
                uint16_t svcUuid16 = static_cast<uint16_t>(fdata[0]) |
                                     (static_cast<uint16_t>(fdata[1]) << 8);
                if (svcUuid16 == 0xFEAA) {
                    snprintf(proto, sizeof(proto), "Eddystone");
                    if (!hasRealName) { snprintf(lbl, sizeof(lbl), "EDDYSTONE"); hasRealName = true; }
                } else if (svcUuid16 == 0xFEED) {
                    snprintf(proto, sizeof(proto), "Tile Beacon");
                    if (!hasRealName) { snprintf(lbl, sizeof(lbl), "TILE TAG"); hasRealName = true; }
                }
            }
            pos += 1 + flen;
        }

        if (lbl[0] == '\0') {
            snprintf(lbl, sizeof(lbl), "BLE %.14s", macStr + 9);
        }

        uint16_t advBytes = static_cast<uint16_t>(adLen > 0 ? adLen : 38u);
        g_activeMgr->pushRfCallbackEvent(uid, SignalDomain::MW_2G4, lbl, hasRealName,
                                         macStr, proto, 0, 2440.0f, rssi, ref1m, 0, advBytes, false,
                                         WigleAuthType::BLE_ADV);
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
    AdvPins::deselectAllSharedSpiCs();
}

void SensorManager::markPrefsDirty() {
    _prefsDirtyMs = millis();
    _prefsDirty   = true;
}

void SensorManager::enqueueAudioCue(AudioCue cue) {
    if (_mods.audioClickEnabled && !_mods.blackoutMode && _spkActive.load(std::memory_order_relaxed)) {
        _pendingAudioCue.store(static_cast<uint8_t>(cue), std::memory_order_release);
    }
}

void SensorManager::initRmtIrChannel(uint8_t ch, int gpioPin, bool& outReady) {
    if (outReady) return;
    rmt_config_t cfg = RMT_DEFAULT_CONFIG_TX(
        static_cast<gpio_num_t>(gpioPin),
        static_cast<rmt_channel_t>(ch)
    );
    cfg.tx_config.carrier_en           = true;
    cfg.tx_config.carrier_freq_hz      = 38000;
    cfg.tx_config.carrier_duty_percent = 33;
    cfg.tx_config.carrier_level        = RMT_CARRIER_LEVEL_HIGH;
    cfg.tx_config.idle_level           = RMT_IDLE_LEVEL_LOW;
    cfg.tx_config.idle_output_en       = true;

    if (rmt_config(&cfg) == ESP_OK && rmt_driver_install(cfg.channel, 0, 0) == ESP_OK) {
        outReady = true;
    } else {
        pinMode(gpioPin, OUTPUT);
        digitalWrite(gpioPin, LOW);
        outReady = false;
    }
}

void SensorManager::releaseRmtIrChannel(uint8_t ch, int gpioPin, bool& ioReady) {
    if (!ioReady) return;
    rmt_wait_tx_done(static_cast<rmt_channel_t>(ch), pdMS_TO_TICKS(15));
    rmt_driver_uninstall(static_cast<rmt_channel_t>(ch));
    gpio_reset_pin(static_cast<gpio_num_t>(gpioPin));
    ioReady = false;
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
                                        bool hasRealName, const char* addrStr, const char* protoStr,
                                        uint8_t channel, float freqMHz, int8_t rssiDbm,
                                        int8_t refRssiAt1m, int8_t hwNoiseFloorDbm,
                                        uint16_t pktBytes, bool isHighRateCandidate,
                                        WigleAuthType wigleAuth) {
    uint32_t nowMs = millis();
    if (channel > 0) {
        _wifiPktCounter = _wifiPktCounter + 1;
    }
    if (hwNoiseFloorDbm <= -84 && hwNoiseFloorDbm >= -104) {
        _latestHwNoiseDbm = hwNoiseFloorDbm;
    }

    portENTER_CRITICAL(&g_rfRingMux);

    // Coalesce repeated packets from the same transmitter within the unread slice
    for (uint8_t idx = _rfTail; idx != _rfHead; idx = static_cast<uint8_t>((idx + 1) % RF_RING_SIZE)) {
        RfRingEvent& ev = _rfRing[idx];
        if (ev.uid == uid) {
            ev.rssiDbm = static_cast<int8_t>((static_cast<int>(ev.rssiDbm) + static_cast<int>(rssiDbm)) / 2);
            uint32_t sumB = static_cast<uint32_t>(ev.pktBytes) + pktBytes;
            ev.pktBytes = (sumB > 65000u) ? 65000u : static_cast<uint16_t>(sumB);
            if (ev.pktCount < 65000u) ++ev.pktCount;
            if (isHighRateCandidate) ev.highRateCandidate = true;
            if (wigleAuth != WigleAuthType::NONE) ev.wigleAuth = wigleAuth;
            if (channel > 0) {
                ev.channel = channel;
                ev.freqMHz = freqMHz;
            }
            if (hasRealName && label && label[0] != '\0') {
                strncpy(ev.label, label, sizeof(ev.label) - 1);
                ev.label[sizeof(ev.label) - 1] = '\0';
                ev.hasRealName = true;
                if (protoStr && protoStr[0] != '\0') {
                    strncpy(ev.proto, protoStr, sizeof(ev.proto) - 1);
                    ev.proto[sizeof(ev.proto) - 1] = '\0';
                }
            }
            ev.timestampMs = nowMs;
            portEXIT_CRITICAL(&g_rfRingMux);
            return;
        }
    }

    uint8_t nextHead = static_cast<uint8_t>((_rfHead + 1) % RF_RING_SIZE);
    if (nextHead == _rfTail) {
        _rfTail = static_cast<uint8_t>((_rfTail + 1) % RF_RING_SIZE);
    }

    RfRingEvent& slot      = _rfRing[_rfHead];
    slot.uid               = uid;
    slot.domain            = dom;
    slot.wigleAuth         = wigleAuth;
    slot.hasRealName       = hasRealName;
    slot.highRateCandidate = isHighRateCandidate;
    slot.channel           = channel;
    slot.freqMHz           = freqMHz;
    slot.rssiDbm           = rssiDbm;
    slot.refRssiAt1m       = refRssiAt1m;
    slot.pktBytes          = pktBytes;
    slot.pktCount          = 1;
    slot.timestampMs       = nowMs;
    strncpy(slot.label, label ? label : "RF SRC", sizeof(slot.label) - 1);
    slot.label[sizeof(slot.label) - 1] = '\0';
    strncpy(slot.address, addrStr ? addrStr : "-", sizeof(slot.address) - 1);
    slot.address[sizeof(slot.address) - 1] = '\0';
    strncpy(slot.proto, protoStr ? protoStr : "RF", sizeof(slot.proto) - 1);
    slot.proto[sizeof(slot.proto) - 1] = '\0';

    _rfHead = nextHead;
    portEXIT_CRITICAL(&g_rfRingMux);
}

void SensorManager::begin() {
    g_activeMgr = this;

    // Load CRC32-validated user preferences from NVS before configuring radios/SD
    bool hadSavedPrefs = ConfigStore::load(_mods, _filt);

    pinMode(AdvPins::KB_INT, INPUT_PULLUP);
    deselectAllSpi();
    SPI.begin(AdvPins::SPI_SCK_PIN, AdvPins::SPI_MISO_PIN, AdvPins::SPI_MOSI_PIN, -1);

    // Non-blocking hardware RMT 38kHz carrier transmitter on built-in G44 IR LED
    initRmtIrChannel(kRmtChOnboardIrG44, AdvPins::IR_TX, _rmtG44Ready);

    // RAM-only 2.4 GHz station initialization:
    // CRITICAL: wifioff MUST be false in WiFi.disconnect(false, false), otherwise
    // arduino-esp32 calls WiFi.enableSTA(false) -> WIFI_MODE_NULL and kills promiscuous RX!
    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, false);
    if (esp_wifi_start() == ESP_OK) {
        _wifiHwStarted = true;
    }

    NimBLEDevice::init("");
    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (pScan) {
        pScan->setScanCallbacks(&g_bleScanCallbacks, true);
        pScan->setActiveScan(true);
        pScan->setInterval(96);
        pScan->setWindow(28);
        pScan->setMaxResults(0);
    }

    applyRadioCoexistence();

    _mods.imuOnline = M5.Imu.isEnabled();
    if (_mods.imuOnline) {
        calibrateImuGyroBiasSync(44);
    }

    SubGhzPreset savedPreset = _filt.subGhzPreset;
    autoDetectHardware();
    if (hadSavedPrefs && _mods.rearCapOnline) {
        selectSubGhzPreset(savedPreset);
    }

    _env.freeHeapKb = static_cast<uint16_t>(ESP.getFreeHeap() / 1024u);

    syncAudioCodecRoute();
    syncBleEngine();
    syncWifiEngine();

    if (_workerTask == nullptr) {
        xTaskCreatePinnedToCore(
            rfWorkerTaskEntry,
            "AetherRF_C0",
            WORKER_STACK_SIZE,
            this,
            2,
            &_workerTask,
            0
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

void SensorManager::pollBatteryAndCheckCritical(uint32_t nowMs, bool forceNow) {
    if (!forceNow && _lastBatPollMs != 0 && (nowMs - _lastBatPollMs < 5000u)) {
        return;
    }
    _lastBatPollMs = nowMs;

    lockInI2C();
    int lvl = M5.Power.getBatteryLevel();
    unlockInI2C();
    uint8_t clampedPct = static_cast<uint8_t>(constrain(lvl, 0, 100));

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.batteryPct = clampedPct;
    if (_stateMutex) xSemaphoreGive(_stateMutex);

    // Hysteresis reset once charger restores battery >= 15%
    if (clampedPct >= 15u) {
        _critBatFlushed = false;
    } else if (clampedPct > 0u && clampedPct <= 8u && !_critBatFlushed) {
        _critBatFlushed    = true;
        _critBatAlertReady = true;
        enqueueAudioCue(AudioCue::ALERT_WARN);
        if (_sdLogger.isOnline()) {
            _pendingSdManualDump = true; // Emergency FAT32 session flush before brownout
        }
    }
}

void SensorManager::syncSdStatsLocked() {
    _mods.sdCardOnline   = _sdLogger.isOnline();
    _mods.sdCardError    = _mods.sdLoggingEnabled && _sdLogger.hasError();
    _env.sdSessionId     = _sdLogger.sessionId();
    _env.sdLoggedRows    = _sdLogger.loggedRows();
    _env.sdUniqueSources = _sdLogger.uniqueCount();
    _env.sdGeoPoints     = _sdLogger.geoPointCount();
    _env.sdLastWriteMs   = _sdLogger.lastWriteMs();
}

void SensorManager::autoDetectHardware() {
    if (_promiscActive) {
        esp_wifi_set_promiscuous(false);
        _promiscActive = false;
    }
    _initialApScanDone = false;

    _mods.wifi24gEnabled     = true;
    _mods.ble24gEnabled      = true;
    _mods.imuOnline          = M5.Imu.isEnabled();
    _mods.imuCompassEnabled  = _mods.imuOnline;
    _mods.audioOnline        = M5.Speaker.isEnabled();
    _mods.micOnline          = M5.Mic.isEnabled();
    _mods.acousticMicEnabled = _mods.micOnline && !_mods.audioClickEnabled;

    pollBatteryAndCheckCritical(millis(), true);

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

    rescanExternalSensors(true);

    // Auto-detect microSD card on shared SPI (CS=G12) after Cap CS lines (G5/G6) are safe HIGH
    _sdLogger.beginOrRemount(_env, _mods);
    _lastSdRetryMs = millis();
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    syncSdStatsLocked();
    if (_stateMutex) xSemaphoreGive(_stateMutex);

    syncAudioCodecRoute();
    applyRadioCoexistence();
    syncBleEngine();
    syncWifiEngine();
    syncActiveDomain();
}

// ============================================================================
// KEYBOARD IRQ WATCHDOG, 3D IMU, NON-BLOCKING TARE & SONAR/AUDIO CUES (Core 1)
// ============================================================================

void SensorManager::serviceKeyboardWatchdog(uint32_t nowMs) {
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

void SensorManager::calibrateImuGyroBiasSync(uint16_t samples) {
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

void SensorManager::startAsyncImuCalibration(uint8_t samples) {
    if (!_mods.imuOnline || samples == 0) {
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.headingDeg = 0.0f;
        if (_stateMutex) xSemaphoreGive(_stateMutex);
        return;
    }

    _imuCalibTarget  = samples;
    _imuCalibSamples = 0;
    for (int k = 0; k < 3; ++k) {
        _imuCalibSumG[k] = 0.0f;
        _imuCalibSumA[k] = 0.0f;
        _imuCalibMinG[k] = 1e6f;
        _imuCalibMaxG[k] = -1e6f;
    }
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.headingDeg     = 0.0f;
    _env.imuCalibrating = true;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::updateImuHeading(uint32_t nowMs) {
    if (_pendingImuCalib) {
        _pendingImuCalib = false;
        startAsyncImuCalibration(32);
    }

    if (!_mods.imuCompassEnabled || !_mods.imuOnline) return;
    if (_lastImuMs == 0) {
        _lastImuMs = nowMs;
        return;
    }
    uint32_t dtMs = nowMs - _lastImuMs;
    if (dtMs < 9) return;
    _lastImuMs = nowMs;

    float dt = dtMs * 0.001f;
    if (dt > 0.25f) return;

    float wx = 0.0f, wy = 0.0f, wz = 0.0f;
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    lockInI2C();
    bool okG = M5.Imu.getGyro(&wx, &wy, &wz);
    bool okA = M5.Imu.getAccel(&ax, &ay, &az);
    unlockInI2C();
    if (!okG) return;

    // Non-blocking runtime calibration state machine (zero delay(), 30 FPS UI stays fluid)
    if (_imuCalibTarget > 0) {
        _imuCalibSumG[0] += wx; _imuCalibSumG[1] += wy; _imuCalibSumG[2] += wz;
        if (wx < _imuCalibMinG[0]) _imuCalibMinG[0] = wx;
        if (wx > _imuCalibMaxG[0]) _imuCalibMaxG[0] = wx;
        if (wy < _imuCalibMinG[1]) _imuCalibMinG[1] = wy;
        if (wy > _imuCalibMaxG[1]) _imuCalibMaxG[1] = wy;
        if (wz < _imuCalibMinG[2]) _imuCalibMinG[2] = wz;
        if (wz > _imuCalibMaxG[2]) _imuCalibMaxG[2] = wz;
        if (okA) {
            _imuCalibSumA[0] += ax;
            _imuCalibSumA[1] += ay;
            _imuCalibSumA[2] += az;
        }
        ++_imuCalibSamples;

        if (_imuCalibSamples >= _imuCalibTarget) {
            float n    = static_cast<float>(_imuCalibSamples);
            float span = fmaxf(_imuCalibMaxG[0] - _imuCalibMinG[0],
                               fmaxf(_imuCalibMaxG[1] - _imuCalibMinG[1],
                                     _imuCalibMaxG[2] - _imuCalibMinG[2]));
            bool stillOk = (span < 8.5f);
            if (stillOk) {
                _gyroBias[0] = _imuCalibSumG[0] / n;
                _gyroBias[1] = _imuCalibSumG[1] / n;
                _gyroBias[2] = _imuCalibSumG[2] / n;
                _mods.imuGyroCalibrated = true;
            }
            float axm   = _imuCalibSumA[0] / n;
            float aym   = _imuCalibSumA[1] / n;
            float azm   = _imuCalibSumA[2] / n;
            float normA = sqrtf(axm * axm + aym * aym + azm * azm);
            if (normA > 0.4f) {
                _gravityVec[0] = axm / normA;
                _gravityVec[1] = aym / normA;
                _gravityVec[2] = azm / normA;
                _gravityInit   = true;
            }
            _imuCalibTarget = 0;
            if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
            _env.headingDeg      = 0.0f;
            _env.imuCalibrating  = false;
            _imuCalibResultOk    = stillOk;
            _imuCalibResultReady = true;
            if (_stateMutex) xSemaphoreGive(_stateMutex);
        }
        return;
    }

    float accelMag = sqrtf(ax * ax + ay * ay + az * az);
    if (okA && accelMag > 0.65f && accelMag < 1.35f) {
        float invA = 1.0f / accelMag;
        float ux = ax * invA;
        float uy = ay * invA;
        float uz = az * invA;
        if (!_gravityInit) {
            _gravityVec[0] = ux;
            _gravityVec[1] = uy;
            _gravityVec[2] = uz;
            _gravityInit   = true;
        } else {
            constexpr float alpha = 0.12f;
            _gravityVec[0] += alpha * (ux - _gravityVec[0]);
            _gravityVec[1] += alpha * (uy - _gravityVec[1]);
            _gravityVec[2] += alpha * (uz - _gravityVec[2]);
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

    // In Blackout / Pocket Logger mode ('K'), suspend 110 Hz BMI270 I2C reads and speaker output
    if (_mods.blackoutMode) {
        _pendingAudioCue.store(0, std::memory_order_relaxed);
        return;
    }

    updateImuHeading(nowMs);

    if (!_mods.audioClickEnabled || !_spkActive.load(std::memory_order_acquire)) {
        _pendingAudioCue.store(0, std::memory_order_relaxed);
        return;
    }

    // 1) Discrete confirmation / alert audio cues (only when Speaker route is active, never interrupts MEMS Mic)
    uint8_t cueVal = _pendingAudioCue.exchange(0, std::memory_order_acq_rel);
    if (cueVal != 0) {
        float    cueFreq = 3100.0f;
        uint32_t cueMs   = 18;
        switch (static_cast<AudioCue>(cueVal)) {
            case AudioCue::LOCK_ON:    cueFreq = 3300.0f; cueMs = 20; break;
            case AudioCue::IR_DECODED: cueFreq = 3650.0f; cueMs = 14; break;
            case AudioCue::SD_SAVED:   cueFreq = 3050.0f; cueMs = 24; break;
            case AudioCue::ALERT_WARN: cueFreq = 1380.0f; cueMs = 45; break;
            default: break;
        }
        lockInI2C();
        if (_spkActive.load(std::memory_order_relaxed)) {
            M5Cardputer.Speaker.tone(cueFreq, cueMs);
            _lastAudioMs = nowMs;
        }
        unlockInI2C();
        return;
    }

    if (_mods.scanPaused) return;

    // 2) Geiger/Sonar proximity click on Core 1 (follows locked target exclusively when 'L' is active)
    float targetDistM  = -1.0f;
    bool  isLockedTone = false;

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_filt.lockedSourceUid != 0) {
        isLockedTone = true;
        for (size_t i = 0; i < MAX_SOURCES; ++i) {
            if (_sources[i].active && _sources[i].uid == _filt.lockedSourceUid &&
                (nowMs - _sources[i].lastSeenMs <= 4500u)) {
                targetDistM = _sources[i].distanceM;
                break;
            }
        }
    } else {
        const SignalSource* top[1] = {nullptr};
        if (getFilteredSources(top, 1, SourceSortMode::DISTANCE) > 0 && top[0]) {
            targetDistM = top[0]->distanceM;
        }
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);

    if (targetDistM > 0.0f) {
        uint32_t interval = static_cast<uint32_t>(constrain(targetDistM * 130.0f, 75.0f, 1150.0f));
        if (nowMs - _lastAudioMs >= interval) {
            _lastAudioMs = nowMs;
            lockInI2C();
            if (_spkActive.load(std::memory_order_relaxed)) {
                M5Cardputer.Speaker.tone(isLockedTone ? 2800.0f : 2400.0f, 6);
            }
            unlockInI2C();
        }
    }
}

// ============================================================================
// WI-FI PROMISCUOUS, COEXISTENCE, NIMBLE & ES8311 CODEC ROUTING (Core 0)
// ============================================================================

void SensorManager::applyRadioCoexistence() {
    bool wifiActive = _mods.wifi24gEnabled && !_mods.scanPaused && _wifiHwStarted;
    bool bleActive  = _mods.ble24gEnabled && !_mods.scanPaused;

    if (wifiActive) {
        esp_wifi_set_ps(bleActive ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE);
    }

#if AETHER_HAS_ESP_COEX
    if (wifiActive && bleActive) {
        esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
    } else if (wifiActive) {
        esp_coex_preference_set(ESP_COEX_PREFER_WIFI);
    } else if (bleActive) {
        esp_coex_preference_set(ESP_COEX_PREFER_BT);
    }
#endif
}

void SensorManager::syncWifiEngine() {
    if (!_mods.wifi24gEnabled || _mods.scanPaused) {
        if (_promiscActive) {
            esp_wifi_set_promiscuous(false);
            _promiscActive = false;
        }
        if (_wifiScanRunning) {
            WiFi.scanDelete();
            _wifiScanRunning = false;
        }
        // Power down 2.4 GHz Wi-Fi modem when disabled or paused to save ~90-110 mA
        if (_wifiHwStarted) {
            esp_wifi_stop();
            _wifiHwStarted = false;
        }
        applyRadioCoexistence();
        return;
    }

    // Guarantee Wi-Fi STA driver is active
    if (WiFi.getMode() != WIFI_STA) {
        WiFi.persistent(false);
        WiFi.setAutoReconnect(false);
        WiFi.mode(WIFI_STA);
        WiFi.disconnect(false, false);
    }
    if (!_wifiHwStarted) {
        if (esp_wifi_start() == ESP_OK) {
            _wifiHwStarted = true;
        }
    }
    applyRadioCoexistence();

    if (_mods.wifiMode == Wifi24gMode::AP_ONLY) {
        if (_promiscActive) {
            esp_wifi_set_promiscuous(false);
            _promiscActive = false;
        }
        return;
    }

    if (!_wifiScanRunning) {
        bool hwPromisc = false;
        esp_wifi_get_promiscuous(&hwPromisc);

        if (!_promiscActive || !hwPromisc) {
            wifi_promiscuous_filter_t filt{};
            filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
            esp_wifi_set_promiscuous_filter(&filt);

            wifi_promiscuous_filter_t ctrlFilt{};
            ctrlFilt.filter_mask = 0;
            esp_wifi_set_promiscuous_ctrl_filter(&ctrlFilt);

            esp_wifi_set_promiscuous_rx_cb(&onWifiPromiscuousPacket);
            if (esp_wifi_set_promiscuous(true) == ESP_OK) {
                _promiscActive = true;
            } else {
                _promiscActive = false;
            }
        }

        if (_promiscActive) {
            uint8_t initCh = (_filt.wifiChannelFilter >= 1 && _filt.wifiChannelFilter <= 14)
                                 ? _filt.wifiChannelFilter
                                 : kWifiHopOrder[_hopIdx % 13];
            esp_wifi_set_channel(initCh, WIFI_SECOND_CHAN_NONE);
            _env.activeChannel24g = initCh;
        }
    }
}

void SensorManager::syncBleEngine() {
    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (!pScan) return;

    if (_mods.ble24gEnabled && !_mods.scanPaused) {
        if (!pScan->isScanning()) {
            pScan->start(0, false, true);
        }
    } else {
        if (pScan->isScanning()) {
            pScan->stop();
        }
    }
    applyRadioCoexistence();
}

void SensorManager::syncAudioCodecRoute() {
    bool wantSpk = _mods.audioClickEnabled && !_mods.blackoutMode;
    bool wantMic = (!wantSpk) && _mods.acousticMicEnabled && _mods.micOnline && !_mods.scanPaused;

    lockInI2C();
    if (wantMic) {
        if (_spkActive.load(std::memory_order_relaxed)) {
            _spkActive.store(false, std::memory_order_release);
            M5Cardputer.Speaker.end();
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
        if (!wantSpk && _spkActive.load(std::memory_order_relaxed)) {
            _spkActive.store(false, std::memory_order_release);
            M5Cardputer.Speaker.end();
        } else if (wantSpk && !_spkActive.load(std::memory_order_relaxed)) {
            M5Cardputer.Speaker.begin();
            M5Cardputer.Speaker.setVolume(64);
            _spkActive.store(true, std::memory_order_release);
        }
    }
    unlockInI2C();
}

void SensorManager::syncRadioFrequency() {
    float f = _filt.subGhzFreqMHz;
    _sweepPrimed = false;
    if (_cc1101 && _mods.rearCapOnline) {
        deselectAllSpi();
        _cc1101->setFrequency(f);
        applyCC1101BandSwitch(f, true);
        _cc1101->startReceive();
    } else if (_sx1262 && _mods.rearCapOnline) {
        deselectAllSpi();
        _sx1262->setFrequency(f);
        _sx1262->startReceive();
    }
}

// ============================================================================
// EXTERNAL SENSORS, M5STACK UNIT IR (SKU: U002) & REAR CAPS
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
        detachInterrupt(digitalPinToInterrupt(AdvPins::U002_IR_RX_PIN));
        _irIsrAttached = false;
    }
    releaseRmtIrChannel(kRmtChGroveIrG2, AdvPins::U002_IR_TX_PIN, _rmtG2Ready);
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

void SensorManager::emitIrCarrierBurst38kHz(uint16_t durationUs, bool includeG44, bool includeU002G2) {
    if (!includeG44 && !includeU002G2) return;

    // Asynchronous ESP32-S3 RMT hardware 38 kHz 33%-duty carrier burst (0.0 ms CPU blocking!)
    rmt_item32_t item{};
    item.duration0 = (durationUs > 32000u) ? 32000u : durationUs;
    item.level0    = 1;
    item.duration1 = 100;
    item.level1    = 0;

    if (includeG44) {
        if (_rmtG44Ready) {
            rmt_write_items(static_cast<rmt_channel_t>(kRmtChOnboardIrG44), &item, 1, false);
        } else {
            uint16_t cycles = static_cast<uint16_t>(durationUs / 26u);
            for (uint16_t c = 0; c < cycles; ++c) {
                digitalWrite(AdvPins::IR_TX, HIGH);
                delayMicroseconds(13);
                digitalWrite(AdvPins::IR_TX, LOW);
                delayMicroseconds(13);
            }
        }
    }
    if (includeU002G2 && _rmtG2Ready) {
        rmt_write_items(static_cast<rmt_channel_t>(kRmtChGroveIrG2), &item, 1, false);
    }
}

bool SensorManager::probeU002IrLoopback() {
    // M5Stack Unit IR (SKU: U002):
    //   G1 (White)  = IRM-3638T active-low 38 kHz receiver (internal 33-47k pull-up, NEVER use INPUT_PULLDOWN!)
    //   G2 (Yellow) = 940 nm IR emitter LED driver (HIGH = LED ON, LOW = LED OFF)
    if (_irIsrAttached) {
        detachInterrupt(digitalPinToInterrupt(AdvPins::U002_IR_RX_PIN));
        _irIsrAttached = false;
    }
    releaseRmtIrChannel(kRmtChGroveIrG2, AdvPins::U002_IR_TX_PIN, _rmtG2Ready);

    pinMode(AdvPins::U002_IR_TX_PIN, OUTPUT);
    digitalWrite(AdvPins::U002_IR_TX_PIN, LOW);
    pinMode(AdvPins::U002_IR_RX_PIN, INPUT_PULLUP);
    delayMicroseconds(400);

    if (digitalRead(AdvPins::U002_IR_RX_PIN) == LOW) {
        return false;
    }

    int hits = 0;
    for (int b = 0; b < 3; ++b) {
        bool sawLow = false;
        for (uint16_t c = 0; c < 24; ++c) {
            digitalWrite(AdvPins::U002_IR_TX_PIN, HIGH);
            delayMicroseconds(13);
            if (c >= 8 && digitalRead(AdvPins::U002_IR_RX_PIN) == LOW) sawLow = true;
            digitalWrite(AdvPins::U002_IR_TX_PIN, LOW);
            delayMicroseconds(13);
            if (c >= 8 && digitalRead(AdvPins::U002_IR_RX_PIN) == LOW) sawLow = true;
        }
        if (digitalRead(AdvPins::U002_IR_RX_PIN) == LOW) sawLow = true;
        delayMicroseconds(650);
        bool backHigh = (digitalRead(AdvPins::U002_IR_RX_PIN) == HIGH);
        if (sawLow && backHigh) ++hits;
    }
    return (hits >= 2);
}

void SensorManager::reconfigureGrovePins() {
    if (_irIsrAttached) {
        detachInterrupt(digitalPinToInterrupt(AdvPins::U002_IR_RX_PIN));
        _irIsrAttached = false;
    }
    releaseRmtIrChannel(kRmtChGroveIrG2, AdvPins::U002_IR_TX_PIN, _rmtG2Ready);
    _mods.extIrTxG2Available = false;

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

    if (_mods.extExI2cActive) {
        return;
    }

    if (_mods.extUvAnalogEnabled) {
        pinMode(AdvPins::GROVE_WHITE, INPUT);
        pinMode(AdvPins::GROVE_YELLOW, INPUT);
        return;
    }

    // Configure Side Grove (G2/G1) natively for M5Stack Unit IR SKU:U002 (G2 = RMT 38kHz TX, G1 = 38kHz RX)
    initRmtIrChannel(kRmtChGroveIrG2, AdvPins::U002_IR_TX_PIN, _rmtG2Ready);
    _mods.extIrTxG2Available = _rmtG2Ready;

    if (_mods.extIrRxEnabled) {
        pinMode(AdvPins::U002_IR_RX_PIN, INPUT_PULLUP);
        portENTER_CRITICAL(&g_irMux);
        g_irLastEdgeUs    = 0;
        g_irIgnoreUntilUs = 0;
        g_irWindowEdges   = 0;
        g_irWindowMarkUs  = 0;
        g_irWorkLen       = 0;
        g_irReadyLen      = 0;
        g_irFrameReady    = false;
        portEXIT_CRITICAL(&g_irMux);
        attachInterrupt(digitalPinToInterrupt(AdvPins::U002_IR_RX_PIN), onIrReceiverChange, CHANGE);
        _irIsrAttached = true;
    }
}

void SensorManager::rescanExternalSensors(bool autoConfigureEnableFlags) {
    _mods.extUvI2cOnline     = false;
    _mods.uvModel            = UvSensorModel::NONE;
    _mods.extTmosOnline      = false;
    _mods.extTofOnline       = false;
    _mods.extMw24gOnline     = false;
    _mods.extIrUnitOnline    = false;
    _mods.extIrTxG2Available = false;
    _uvOnExI2C               = false;
    _tmosOnExI2C             = false;
    _tofOnExI2C              = false;

    releaseRmtIrChannel(kRmtChGroveIrG2, AdvPins::U002_IR_TX_PIN, _rmtG2Ready);
    if (_mods.extExI2cActive) {
        M5.Ex_I2C.release();
        _mods.extExI2cActive = false;
    }

    // 1) Check PORT.A (M5.In_I2C G8/G9)
    if (initLTR390(false)) {
        _mods.extUvI2cOnline = true;
        _mods.uvModel        = UvSensorModel::LTR390_I2C;
    } else if (initVEML6075(false)) {
        _mods.extUvI2cOnline = true;
        _mods.uvModel        = UvSensorModel::VEML6075_I2C;
    }
    if (initSTHS34PF80(false)) _mods.extTmosOnline = true;
    if (initVL53L0X(false))    _mods.extTofOnline  = true;

    bool groveOccupied = false;

    // 2) Check Side Grove (G2/G1) for HLK-LD2410 24 GHz UART radar
    if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214) {
        if (probeLd2410Radar(120)) {
            _mods.extMw24gOnline = true;
            groveOccupied        = true;
        }
    }

    // 3) Check Side Grove (G2/G1) for digital Ex_I2C sensors; release Ex_I2C immediately if none respond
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

    // 4) When Side Grove (G2/G1) is free, arm M5Stack Unit IR SKU:U002 (G1 RX 38kHz + G2 TX 940nm)
    bool groveIrReady = false;
    if (!groveOccupied) {
        bool loopbackHit = probeU002IrLoopback();
        _mods.extIrUnitOnline = loopbackHit;
        groveIrReady = (digitalRead(AdvPins::U002_IR_RX_PIN) == HIGH);
    }

    if (autoConfigureEnableFlags) {
        _mods.extMw24gEnabled    = _mods.extMw24gOnline;
        _mods.extIrRxEnabled     = (groveIrReady || _mods.extIrUnitOnline || _mods.extTmosOnline || _mods.extTofOnline);
        _mods.extUvEnabled       = _mods.extUvI2cOnline;
        _mods.extUvAnalogEnabled = false;
    } else if (_mods.extUvAnalogEnabled) {
        _mods.uvModel = UvSensorModel::GUVA_ANALOG;
    }

    reconfigureGrovePins();
    syncActiveDomain();
}

// ============================================================================
// MULTI-PROTOCOL INFRARED DECODER HOOKS (Delegates to IrDecoder module)
// ============================================================================

void SensorManager::injectIrPulseFrame(const uint16_t* durationsUs, size_t count) {
    if (!durationsUs || count < 3) return;
    uint8_t n = static_cast<uint8_t>(min<size_t>(count, MAX_IR_DURATIONS));
    uint32_t markSum = 0;
    for (uint8_t i = 0; i < n; i += 2) markSum += durationsUs[i];

    portENTER_CRITICAL(&g_irMux);
    for (uint8_t i = 0; i < n; ++i) g_irReadyDur[i] = durationsUs[i];
    g_irReadyLen      = n;
    g_irFrameReady    = true;
    g_irWindowEdges   = g_irWindowEdges + n;
    g_irWindowMarkUs  = g_irWindowMarkUs + markSum;
    portEXIT_CRITICAL(&g_irMux);
}

bool SensorManager::decodeIrPulseFrame(const uint16_t* dur, size_t count,
                                       char* outLabel, size_t labelSize,
                                       char* outCode,  size_t codeSize,
                                       char* outProto, size_t protoSize,
                                       bool& outIsRepeat) {
    return IrDecoder::decodePulseFrame(dur, count, outLabel, labelSize,
                                       outCode, codeSize, outProto, protoSize, outIsRepeat);
}

bool SensorManager::initCapLoRa1262Expander() {
    const uint8_t addr = AdvPins::CapLoRa1262::PI4IOE_ADDR;
    if (!probeI2C(addr, false)) return false;

    uint8_t dir = 0, out = 0, hiz = 0xFF;
    readI2CBytes(addr, 0x03, &dir, 1, false);
    readI2CBytes(addr, 0x05, &out, 1, false);
    readI2CBytes(addr, 0x07, &hiz, 1, false);

    dir |= 0x01;
    out |= 0x01;
    hiz &= ~uint8_t(0x01);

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
        delete _sx1262;   _sx1262   = nullptr;
        delete _radioMod; _radioMod = nullptr;
        return false;
    }
    _sx1262->startReceive();
    _sweepPrimed = false;
    return true;
}

void SensorManager::applyCC1101BandSwitch(float freqMHz, bool forceApply) {
    uint8_t region = (freqMHz <= 360.0f) ? 1u : ((freqMHz <= 500.0f) ? 2u : 3u);
    if (!forceApply && region == _lastCcBandRegion) {
        return; // Skip redundant GPIO + SPI GDO2 register writes when staying in same SP3T band
    }
    _lastCcBandRegion = region;

    pinMode(AdvPins::CapCC1101::RF_SW0, OUTPUT);
    uint8_t gdo2Cfg = 0x6F;
    if (region == 1u) {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, LOW);
        gdo2Cfg = 0x6F;
    } else if (region == 2u) {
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
        delete _cc1101;   _cc1101   = nullptr;
        delete _radioMod; _radioMod = nullptr;
        return false;
    }
    _lastCcBandRegion = 0;
    applyCC1101BandSwitch(_filt.subGhzFreqMHz, true);
    _cc1101->startReceive();
    _sweepPrimed = false;
    return true;
}

bool SensorManager::probeAndTareST25R3916() {
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
    digitalWrite(AdvPins::CapCC1101::RF_CS, HIGH);
    pinMode(AdvPins::CapCC1101::NFC_IRQ, INPUT);

    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));
    digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
    SPI.transfer(0x40 | 0x3F);
    uint8_t icId = SPI.transfer(0x00);
    digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);

    bool valid = (icId != 0x00 && icId != 0xFF && ((icId & 0xF8) == 0x28 || (icId & 0xF8) == 0x30));
    if (valid) {
        digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
        SPI.transfer(0x02);
        SPI.transfer(0xC8);
        digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);
    }
    SPI.endTransaction();

    if (!valid) return false;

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
    SPI.transfer(0xD3);
    digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);
    delayMicroseconds(120);

    digitalWrite(AdvPins::CapCC1101::NFC_CS, LOW);
    SPI.transfer(0x40 | 0x25);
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
    _sweepPrimed        = false;
    _lastCcBandRegion   = 0;

    if (mode == RearCapMode::CAP_CC1101_U219) {
        _mods.rearCapOnline = initCapCC1101Radio();
        _mods.nfcOnline     = probeAndTareST25R3916();
        if (!_mods.rearCapOnline && !_mods.nfcOnline) {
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
// 16-SECTOR RADIATION LOBE, RSSI HISTORY SPARKLINE & TELEMETRY UPSERT
// ============================================================================

float SensorManager::rssiToDistanceM(float rssiDbm, float refRssiAt1m) const {
    float n = (_filt.pathLossExponent < 1.6f) ? 2.0f : _filt.pathLossExponent;
    float expVal = (refRssiAt1m - rssiDbm) / (10.0f * n);
    float d = powf(10.0f, expVal);
    return constrain(d, 0.04f, 120.0f);
}

void SensorManager::pushRssiHistorySample(SignalSource& s, float strengthDbm, uint32_t nowMs) {
    int8_t val = static_cast<int8_t>(constrain(static_cast<int>(roundf(strengthDbm)), -115, -10));
    if (s.historyCount == 0) {
        s.rssiHistory[0]   = val;
        s.historyCount     = 1;
        s.lastHistSampleMs = nowMs;
        return;
    }
    if (nowMs - s.lastHistSampleMs < 280u) {
        int prev = s.rssiHistory[s.historyCount - 1];
        s.rssiHistory[s.historyCount - 1] = static_cast<int8_t>((prev * 2 + val) / 3);
        return;
    }
    s.lastHistSampleMs = nowMs;
    if (s.historyCount < SignalSource::HISTORY_LEN) {
        s.rssiHistory[s.historyCount++] = val;
    } else {
        memmove(&s.rssiHistory[0], &s.rssiHistory[1], SignalSource::HISTORY_LEN - 1);
        s.rssiHistory[SignalSource::HISTORY_LEN - 1] = val;
    }
}

void SensorManager::updateRadiationLobe(SignalSource& s, float headingDeg, float strengthDbm) {
    float wrapped = wrapAngle360(headingDeg);
    int sec = static_cast<int>(wrapped / 22.5f) & 15;
    int8_t clampedDbm = static_cast<int8_t>(constrain(static_cast<int>(roundf(strengthDbm)), -120, -10));

    uint16_t bit = static_cast<uint16_t>(1u << sec);
    if ((s.sectorMask & bit) == 0) {
        s.sectorDbm[sec] = clampedDbm;
        s.sectorMask |= bit;
    } else {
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

    int8_t lobeFloor = static_cast<int8_t>(maxDbm - 15);
    float sumX = 0.0f, sumY = 0.0f, sumW = 0.0f;
    for (int k = 0; k < 16; ++k) {
        if (!(s.sectorMask & (1u << k))) continue;
        if (s.sectorDbm[k] < lobeFloor) continue;
        float relDb = static_cast<float>(s.sectorDbm[k] - maxDbm);
        float w     = powf(10.0f, relDb * 0.1f);
        float ang   = (k * 22.5f + 11.25f) * DEG_TO_RAD;
        sumX += w * cosf(ang);
        sumY += w * sinf(ang);
        sumW += w;
    }

    if (sumW > 1e-4f) {
        float rLen = sqrtf(sumX * sumX + sumY * sumY);
        if (rLen > 1e-4f) {
            s.bearingDeg      = wrapAngle360(atan2f(sumY, sumX) * 57.2957795f);
            float directivity = constrain(rLen / sumW, 0.0f, 1.0f);
            float coverage    = constrain(static_cast<float>(visited) / 6.0f, 0.2f, 1.0f);
            s.lobeConfidence  = static_cast<uint8_t>(
                constrain(static_cast<int>(roundf(100.0f * coverage * (0.30f + 0.70f * directivity))), 15, 99));
        }
    }
}

void SensorManager::queueSdEventLocked(const char* tag, const SignalSource& src) {
    uint8_t next = static_cast<uint8_t>((_sdEventHead + 1u) % SD_EVENT_QUEUE);
    if (next == _sdEventTail) {
        _sdEventTail = static_cast<uint8_t>((_sdEventTail + 1u) % SD_EVENT_QUEUE);
    }
    strncpy(_sdEventQueue[_sdEventHead].tag, tag ? tag : "OBS", sizeof(_sdEventQueue[0].tag) - 1);
    _sdEventQueue[_sdEventHead].tag[sizeof(_sdEventQueue[0].tag) - 1] = '\0';
    _sdEventQueue[_sdEventHead].src = src;
    _sdEventHead = next;
}

void SensorManager::upsertSourceLocked(uint32_t uid, SignalDomain domain,
                                       const char* label, bool lockLabel,
                                       const char* addrStr, const char* protoStr,
                                       const char* bandText, float freqOrWave, bool isOpticalNm,
                                       float strengthDbm, float rawMetric, float estDistanceM,
                                       bool directionalLock, uint16_t pktBytes, uint16_t pktCount,
                                       bool highRateCand, uint32_t nowMs,
                                       WigleAuthType wigleAuth, uint8_t channel) {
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
        if (_sources[i].uid != _filt.lockedSourceUid && _sources[i].lastSeenMs < oldestMs) {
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
        s.labelLocked      = false;
        s.wigleAuth        = wigleAuth;
        s.channel          = channel;
        s.sectorMask       = 0;
        s.lobeConfidence   = directionalLock ? 95 : 10;
        s.peakDbm          = strengthDbm;
        s.minDbm           = strengthDbm;
        s.packetCount      = (pktCount > 0) ? pktCount : 1;
        s.byteRatePerSec   = 0;
        s.windowStartMs    = nowMs;
        s.windowBytes      = pktBytes;
        s.firstSeenMs      = nowMs;
        s.historyCount     = 0;
        s.lastHistSampleMs = 0;
        s.addressOrUid[0]  = '\0';
        s.protoText[0]     = '\0';
        for (int k = 0; k < 16; ++k) s.sectorDbm[k] = -127;
        for (uint8_t h = 0; h < SignalSource::HISTORY_LEN; ++h) s.rssiHistory[h] = -127;
    } else {
        if (wigleAuth != WigleAuthType::NONE) s.wigleAuth = wigleAuth;
        if (channel > 0) s.channel = channel;
        s.packetCount += (pktCount > 0) ? pktCount : 1;
        if (strengthDbm > s.peakDbm) s.peakDbm = strengthDbm;
        if (strengthDbm < s.minDbm)  s.minDbm  = strengthDbm;

        uint32_t winDt = nowMs - s.windowStartMs;
        if (winDt >= 1000u) {
            uint32_t rate = (s.windowBytes * 1000u) / max<uint32_t>(winDt, 1u);
            s.byteRatePerSec = (s.byteRatePerSec == 0) ? rate : ((s.byteRatePerSec * 2 + rate) / 3);
            if (domain == SignalDomain::MW_2G4 && highRateCand && s.windowBytes >= 26000u && !s.labelLocked) {
                const char* macTail = (strlen(s.addressOrUid) >= 5)
                                          ? (s.addressOrUid + strlen(s.addressOrUid) - 5)
                                          : "";
                snprintf(s.label, sizeof(s.label), "VIDEO %s", macTail);
                snprintf(s.protoText, sizeof(s.protoText), "Wi-Fi Video");
                s.labelLocked = true;
            }
            s.windowStartMs = nowMs;
            s.windowBytes   = pktBytes;
        } else {
            s.windowBytes += pktBytes;
        }
    }

    bool dynamicAddr = (domain == SignalDomain::INFRARED || domain == SignalDomain::NFC_HF ||
                        domain == SignalDomain::GNSS_L1  || domain == SignalDomain::MW_24G);
    if (addrStr && addrStr[0] != '\0' && (isNew || dynamicAddr || s.addressOrUid[0] == '\0')) {
        strncpy(s.addressOrUid, addrStr, sizeof(s.addressOrUid) - 1);
        s.addressOrUid[sizeof(s.addressOrUid) - 1] = '\0';
    }

    if (isNew || lockLabel || !s.labelLocked) {
        if (label && label[0] != '\0') {
            strncpy(s.label, label, sizeof(s.label) - 1);
            s.label[sizeof(s.label) - 1] = '\0';
        }
        if (protoStr && protoStr[0] != '\0') {
            strncpy(s.protoText, protoStr, sizeof(s.protoText) - 1);
            s.protoText[sizeof(s.protoText) - 1] = '\0';
        }
        if (lockLabel) s.labelLocked = true;
    } else if (s.protoText[0] == '\0' && protoStr && protoStr[0] != '\0') {
        strncpy(s.protoText, protoStr, sizeof(s.protoText) - 1);
        s.protoText[sizeof(s.protoText) - 1] = '\0';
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

    pushRssiHistorySample(s, s.strengthDbm, nowMs);

    if (directionalLock) {
        s.bearingDeg     = _env.headingDeg;
        s.lobeConfidence = 96;
    } else {
        updateRadiationLobe(s, _env.headingDeg, strengthDbm);
    }

    // Archive into persistent session catalog & enqueue immediate SD timeline events
    bool newUid  = false;
    bool newCode = false;
    _sdLogger.observeSource(s, _env, nowMs, newUid, newCode);
    _env.sdUniqueSources = _sdLogger.uniqueCount();
    _env.sdGeoPoints     = _sdLogger.geoPointCount();
    if (newCode && domain == SignalDomain::INFRARED) {
        queueSdEventLocked("IR_CODE", s);
        enqueueAudioCue(AudioCue::IR_DECODED);
    } else if (newUid) {
        queueSdEventLocked("NEW_SRC", s);
    }
}

void SensorManager::flushSdEventsAndSyncStats(uint32_t nowMs) {
    // 0) Debounced NVS preference save on Core 0 (850 ms coalesce window prevents Flash wear)
    if (_prefsDirty && (nowMs - _prefsDirtyMs >= 850u)) {
        ModuleConfig modSnap;
        FilterConfig filtSnap;
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        modSnap     = _mods;
        filtSnap    = _filt;
        _prefsDirty = false;
        if (_stateMutex) xSemaphoreGive(_stateMutex);
        ConfigStore::save(modSnap, filtSnap);
    }

    // 1) Handle manual 'D' or critical-battery emergency dump on Core 0 using off-stack _sdSnapSources
    if (_pendingSdManualDump) {
        _pendingSdManualDump = false;
        EnvironmentState envSnap;
        ModuleConfig     modSnap;
        FilterConfig     filtSnap;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        for (size_t i = 0; i < MAX_SOURCES; ++i) _sdSnapSources[i] = _sources[i];
        envSnap  = _env;
        modSnap  = _mods;
        filtSnap = _filt;
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        bool ok = _sdLogger.flushFullSnapshotNow(_sdSnapSources, MAX_SOURCES, envSnap, modSnap, filtSnap, nowMs);
        _lastSdRetryMs = nowMs;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        syncSdStatsLocked();
        _sdDumpResultOk    = ok;
        _sdDumpResultReady = true;
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        enqueueAudioCue(ok ? AudioCue::SD_SAVED : AudioCue::ALERT_WARN);
    }

    // 2) Explicit SD remount or automatic 30s hot-plug recovery when logging is enabled
    bool autoRetryDue = (_mods.sdLoggingEnabled && !_sdLogger.isOnline() &&
                         (nowMs - _lastSdRetryMs >= 30000u));
    if (_pendingSdRemount || autoRetryDue) {
        _pendingSdRemount = false;
        _lastSdRetryMs    = nowMs;
        _sdLogger.beginOrRemount(_env, _mods);
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        syncSdStatsLocked();
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }

    // 3) Drain queued immediate SD timeline events (NEW_SRC, IR_CODE, LOCK_ON, LOCK_OFF)
    while (true) {
        PendingSdEvent   ev{};
        bool             hasEv = false;
        EnvironmentState envSnap;
        ModuleConfig     modSnap;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        if (_sdEventTail != _sdEventHead) {
            ev           = _sdEventQueue[_sdEventTail];
            _sdEventTail = static_cast<uint8_t>((_sdEventTail + 1u) % SD_EVENT_QUEUE);
            hasEv        = true;
            envSnap      = _env;
            modSnap      = _mods;
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        if (!hasEv) break;
        if (modSnap.sdLoggingEnabled && _sdLogger.isOnline()) {
            bool ok = _sdLogger.logEventRow(ev.tag, ev.src, envSnap, modSnap, nowMs);
            if (!ok || SdLogger::isCapGnssActive(modSnap)) {
                if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                syncSdStatsLocked();
                if (_stateMutex) xSemaphoreGive(_stateMutex);
            }
        }
    }

    // 4) Periodic 12s timeline & 24s summary updates using off-stack _sdSnapSources
    if (_mods.sdLoggingEnabled && _sdLogger.isOnline()) {
        EnvironmentState envSnap;
        ModuleConfig     modSnap;
        FilterConfig     filtSnap;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        for (size_t i = 0; i < MAX_SOURCES; ++i) _sdSnapSources[i] = _sources[i];
        envSnap  = _env;
        modSnap  = _mods;
        filtSnap = _filt;
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        _sdLogger.servicePeriodic(_sdSnapSources, MAX_SOURCES, envSnap, modSnap, filtSnap, nowMs);

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        syncSdStatsLocked();
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }
}

// ============================================================================
// CORE 0 DOMAIN POLLERS
// ============================================================================

void SensorManager::drainRfEventRing(uint32_t nowMs) {
    for (int batch = 0; batch < 4; ++batch) {
        size_t n = 0;
        portENTER_CRITICAL(&g_rfRingMux);
        while (_rfTail != _rfHead && n < RF_DRAIN_BATCH) {
            _rfDrainBatch[n++] = _rfRing[_rfTail];
            _rfTail = static_cast<uint8_t>((_rfTail + 1) % RF_RING_SIZE);
        }
        portEXIT_CRITICAL(&g_rfRingMux);
        if (n == 0) break;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);

        for (size_t i = 0; i < n; ++i) {
            const RfRingEvent& ev = _rfDrainBatch[i];
            bool isLockedUid = (_filt.lockedSourceUid != 0 && ev.uid == _filt.lockedSourceUid);
            if (!isLockedUid) {
                if (_filt.wifiChannelFilter != 0 && ev.channel != 0 && ev.channel != _filt.wifiChannelFilter) {
                    continue;
                }
                if (ev.rssiDbm < sq) continue;
            }

            char bandBuf[14];
            if (ev.channel > 0) {
                snprintf(bandBuf, sizeof(bandBuf), "CH%u %.0fM", ev.channel, ev.freqMHz);
            } else {
                snprintf(bandBuf, sizeof(bandBuf), "BLE 2.4G");
            }
            float distM = rssiToDistanceM(static_cast<float>(ev.rssiDbm), static_cast<float>(ev.refRssiAt1m));

            upsertSourceLocked(ev.uid, ev.domain, ev.label, ev.hasRealName,
                               ev.address, ev.proto, bandBuf,
                               ev.freqMHz, false, static_cast<float>(ev.rssiDbm),
                               static_cast<float>(ev.channel), distM, false,
                               ev.pktBytes, ev.pktCount, ev.highRateCandidate, nowMs,
                               ev.wigleAuth, ev.channel);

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

    if (nowMs - _lastPktRateMs >= 1000) {
        uint32_t cnt    = _wifiPktCounter;
        _wifiPktCounter = 0;
        _lastPktRateMs  = nowMs;
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.wifiPktPerSec = static_cast<uint16_t>(min<uint32_t>(cnt, 9999u));
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }

    // Channel hop / lock + hardware promiscuous health check
    if (_mods.wifiMode != Wifi24gMode::AP_ONLY && !_wifiScanRunning) {
        bool hwPromisc = false;
        esp_wifi_get_promiscuous(&hwPromisc);
        if (!_promiscActive || !hwPromisc) {
            _promiscActive = false;
            syncWifiEngine();
        }

        if (_promiscActive) {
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
    }

    if (_mods.wifiMode == Wifi24gMode::PROMISCUOUS) return;

    int16_t status = WiFi.scanComplete();
    if (status >= 0) {
        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
        for (int16_t i = 0; i < status; ++i) {
            // Read raw wifi_ap_record_t directly without Arduino String heap allocations
            const auto* ap = static_cast<const wifi_ap_record_t*>(WiFi.getScanInfoByIndex(i));
            if (!ap) continue;

            int32_t rssi = ap->rssi;
            int32_t ch   = (ap->primary >= 1 && ap->primary <= 14) ? ap->primary : 1;
            if (_filt.wifiChannelFilter != 0 && ch != _filt.wifiChannelFilter) continue;
            if (rssi < sq) continue;

            WigleAuthType apAuth = WigleAuthType::WIFI_WPA2_PSK;
            switch (ap->authmode) {
                case WIFI_AUTH_OPEN:            apAuth = WigleAuthType::WIFI_OPEN;     break;
                case WIFI_AUTH_WEP:             apAuth = WigleAuthType::WIFI_WEP;      break;
                case WIFI_AUTH_WPA_PSK:         apAuth = WigleAuthType::WIFI_WPA_PSK;  break;
                case WIFI_AUTH_WPA2_ENTERPRISE: apAuth = WigleAuthType::WIFI_WPA2_ENT; break;
                case WIFI_AUTH_WPA3_PSK:
                case WIFI_AUTH_WPA2_WPA3_PSK:   apAuth = WigleAuthType::WIFI_WPA3_SAE; break;
                default:                        apAuth = WigleAuthType::WIFI_WPA2_PSK; break;
            }

            uint32_t uid = fnv1aBytes(ap->bssid, 6);
            char macBuf[20] = {0};
            formatMac6(ap->bssid, macBuf, sizeof(macBuf));

            char lbl[22] = {0};
            const char* proto = "802.11 Beacon";
            bool realName = false;
            if (ap->ssid[0] != 0) {
                sanitizeAsciiLabel(ap->ssid, sizeof(ap->ssid), lbl, sizeof(lbl));
                realName = (lbl[0] != '\0');
            }
            if (!realName) {
                snprintf(lbl, sizeof(lbl), "HIDDEN %02X:%02X", ap->bssid[4], ap->bssid[5]);
                proto    = "Hidden AP";
                realName = true;
            }

            int freqInt = (ch == 14) ? 2484 : (2407 + static_cast<int>(ch) * 5);
            char bandBuf[24];
            snprintf(bandBuf, sizeof(bandBuf), "CH%d %dM", static_cast<int>(ch), freqInt);

            float distM = rssiToDistanceM(static_cast<float>(rssi), -44.0f);
            upsertSourceLocked(uid, SignalDomain::MW_2G4, lbl, realName,
                               macBuf, proto, bandBuf,
                               static_cast<float>(freqInt), false, static_cast<float>(rssi),
                               static_cast<float>(ch), distM, false, 128, 1, false, nowMs,
                               apAuth, static_cast<uint8_t>(ch));

            if (_filt.activeDomain == SignalDomain::MW_2G4 ||
                (_filt.activeDomain == SignalDomain::ALL && !_mods.rearCapOnline)) {
                int bin = constrain((static_cast<int>(ch) - 1) * 2 + 2, 0, 31);
                uint8_t amp = static_cast<uint8_t>(constrain((static_cast<int>(rssi) + 102) * 100 / 64, 4, 100));
                if (amp > _env.spectrumBins[bin]) _env.spectrumBins[bin] = amp;
            }
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);

        WiFi.scanDelete();
        _wifiScanRunning   = false;
        _initialApScanDone = true;
        _lastWifiTrigMs    = nowMs;
        syncWifiEngine(); // Immediately re-arm promiscuous sniffer & channel hop!
    } else if (status == WIFI_SCAN_RUNNING) {
        if (_wifiScanRunning && (nowMs - _wifiScanStartMs > 6000u)) {
            WiFi.scanDelete();
            _wifiScanRunning   = false;
            _initialApScanDone = true;
            _lastWifiTrigMs    = nowMs;
            syncWifiEngine();
        }
    } else {
        if (_wifiScanRunning) {
            WiFi.scanDelete();
            _wifiScanRunning   = false;
            _initialApScanDone = true;
            _lastWifiTrigMs    = nowMs;
            syncWifiEngine();
        }

        uint32_t period = (_mods.wifiMode == Wifi24gMode::AP_ONLY) ? 2500u : 14000u;
        if (_mods.wifiMode == Wifi24gMode::HYBRID && _filt.wifiChannelFilter != 0 && _initialApScanDone) {
            return;
        }

        if (!_initialApScanDone || (nowMs - _lastWifiTrigMs >= period)) {
            if (_promiscActive) {
                esp_wifi_set_promiscuous(false);
                _promiscActive = false;
            }
            if (WiFi.getMode() != WIFI_STA) {
                WiFi.mode(WIFI_STA);
                WiFi.disconnect(false, false);
            }
            if (!_wifiHwStarted && esp_wifi_start() == ESP_OK) {
                _wifiHwStarted = true;
            }

            uint32_t maxPerChMs = _initialApScanDone ? 55u : 75u;
            int16_t rc = WiFi.scanNetworks(true, true, (_mods.wifiMode == Wifi24gMode::AP_ONLY),
                                           maxPerChMs, _filt.wifiChannelFilter);
            if (rc == WIFI_SCAN_RUNNING || rc >= 0) {
                _wifiScanRunning = true;
                _wifiScanStartMs = nowMs;
            } else {
                _wifiScanRunning   = false;
                _initialApScanDone = true;
                syncWifiEngine();
            }
            _lastWifiTrigMs = nowMs;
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
    uint8_t curIdx  = _sweepIndex % 32;

    // Prime the first sweep channel so PLL + AGC have a full 40 ms settling window before reading RSSI
    if (sweepMode && !_sweepPrimed) {
        _sweepIndex = 0;
        float firstFreq = centerF + (-16 * 0.10f);
        if (_mods.rearCap == RearCapMode::CAP_CC1101_U219 && _cc1101) {
            _cc1101->setFrequency(firstFreq);
            applyCC1101BandSwitch(firstFreq);
            _cc1101->startReceive();
        } else if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214 && _sx1262) {
            _sx1262->setFrequency(firstFreq);
            _sx1262->startReceive();
        }
        _sweepPrimed = true;
        return;
    }
    if (!sweepMode) {
        _sweepPrimed = false;
    }

    float probeFreq = sweepMode ? (centerF + (static_cast<int>(curIdx) - 16) * 0.10f) : centerF;
    float rssi      = -110.0f;

    // 1) Sample settled RSSI (and any received LoRa packet) on the currently tuned frequency
    if (_mods.rearCap == RearCapMode::CAP_CC1101_U219 && _cc1101) {
        rssi = _cc1101->getRSSI();
    } else if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214 && _sx1262) {
        if (_sx1262->getPacketLength() > 0) {
            float pktRssi = _sx1262->getRSSI();
            float pktSnr  = _sx1262->getSNR();
            char bandBuf[14], addrBuf[20];
            snprintf(bandBuf, sizeof(bandBuf), "%.2fMHz", probeFreq);
            snprintf(addrBuf, sizeof(addrBuf), "SX1262 %.2fM", probeFreq);
            float distM = rssiToDistanceM(pktRssi, -36.0f);
            if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
            upsertSourceLocked(0x58126200u + static_cast<uint32_t>(centerF * 10),
                               SignalDomain::SUB_GHZ, "LoRa PKT", true,
                               addrBuf, "SX1262 LoRa", bandBuf,
                               probeFreq, false, pktRssi, pktSnr, distM, false, 64, 1, false, nowMs);
            if (_stateMutex) xSemaphoreGive(_stateMutex);
            if (!sweepMode) _sx1262->startReceive();
        }
        rssi = _sx1262->getRSSI(false);
    }

    // 2) Pre-tune synthesizer to the next sweep channel so it settles over the next 40 ms
    uint8_t nextIdx = static_cast<uint8_t>((curIdx + 1u) % 32u);
    _sweepIndex     = nextIdx;
    if (sweepMode) {
        float nextFreq = centerF + (static_cast<int>(nextIdx) - 16) * 0.10f;
        if (_mods.rearCap == RearCapMode::CAP_CC1101_U219 && _cc1101) {
            _cc1101->setFrequency(nextFreq);
            applyCC1101BandSwitch(nextFreq);
            _cc1101->startReceive();
        } else if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214 && _sx1262) {
            _sx1262->setFrequency(nextFreq);
            _sx1262->startReceive();
        }
    }

    _subGhzSweepDbm[curIdx] = static_cast<int8_t>(constrain(static_cast<int>(roundf(rssi)), -120, -20));

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_filt.activeDomain == SignalDomain::SUB_GHZ || _filt.activeDomain == SignalDomain::ALL) {
        uint8_t binAmp = static_cast<uint8_t>(constrain(static_cast<int>((rssi + 112.0f) * 1.6f), 2, 100));
        if (sweepMode) {
            _env.spectrumBins[curIdx] = binAmp;
        } else {
            _env.spectrumBins[15] = max(_env.spectrumBins[15], binAmp);
            _env.spectrumBins[16] = max(_env.spectrumBins[16], binAmp);
        }
    }
    int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    if (rssi >= static_cast<float>(sq)) {
        char bandBuf[14], addrBuf[20];
        snprintf(bandBuf, sizeof(bandBuf), "%.2fMHz", probeFreq);
        bool isCc = (_mods.rearCap == RearCapMode::CAP_CC1101_U219);
        snprintf(addrBuf, sizeof(addrBuf), "%s %.2fM", isCc ? "CC1101" : "SX1262", probeFreq);
        const char* tag   = isCc ? "SUBG CC1101" : "SUBG SX1262";
        const char* proto = isCc ? "CC1101 OOK/FSK" : "SX1262 Port.";
        float distM = rssiToDistanceM(rssi, -38.0f);
        uint32_t slotUid = 0xCC110000u + static_cast<uint32_t>(roundf(probeFreq * 4.0f));
        upsertSourceLocked(slotUid, SignalDomain::SUB_GHZ, tag, true,
                           addrBuf, proto, bandBuf,
                           probeFreq, false, rssi, 0.0f, distM, false, 32, 1, false, nowMs);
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
    if (_filt.activeDomain == SignalDomain::NFC_HF && adiff >= 2) {
        uint8_t nfcAmp = static_cast<uint8_t>(constrain(adiff * 3 + 8, 6, 100));
        _env.spectrumBins[15] = max(_env.spectrumBins[15], nfcAmp);
        _env.spectrumBins[16] = max(_env.spectrumBins[16], nfcAmp);
        _env.spectrumBins[14] = max<uint8_t>(_env.spectrumBins[14], nfcAmp / 2u);
        _env.spectrumBins[17] = max<uint8_t>(_env.spectrumBins[17], nfcAmp / 2u);
    }
    if (adiff >= static_cast<int>(_mods.nfcThresholdDelta)) {
        bool isReader     = (diff > 18);
        const char* lbl   = isReader ? "READER NFC" : "TAG NFC 13M";
        const char* proto = isReader ? "NFC Reader" : "NFC Passive";
        char addrBuf[20];
        snprintf(addrBuf, sizeof(addrBuf), "ST25 ADC:%u/%u", amp, _mods.nfcBaselineAmp);
        float normDbm = constrain(-72.0f + static_cast<float>(adiff) * 1.25f, -75.0f, -22.0f);
        float distM   = constrain(0.095f - static_cast<float>(adiff) * 0.0018f, 0.01f, 0.09f);
        upsertSourceLocked(0x13560001u, SignalDomain::NFC_HF, lbl, true,
                           addrBuf, proto, "13.56MHz",
                           13.56f, false, normDbm, static_cast<float>(adiff), distM, true, 16, 1, false, nowMs);
    } else if (adiff <= 2) {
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
        bool    hasUtc  = _gps.date.isValid() && _gps.time.isValid() && (_gps.date.year() >= 2024);
        double  altM    = _gps.altitude.isValid() ? _gps.altitude.meters() : 0.0;
        double  hdopVal = _gps.hdop.isValid()     ? _gps.hdop.hdop()       : 0.0;

        if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
        _env.gnssSats = fixSats;
        _env.gnssFix  = hasFix;
        if (hasFix) {
            _env.gnssLat  = _gps.location.lat();
            _env.gnssLon  = _gps.location.lng();
            _env.gnssAltM = static_cast<float>(altM);
            _env.gnssAccM = (hdopVal > 0.1)
                                ? constrain(static_cast<float>(hdopVal) * 4.5f, 2.5f, 60.0f)
                                : ((fixSats >= 7) ? 5.0f : 10.0f);
        }
        if (hasUtc) {
            _env.gnssTimeValid = true;
            snprintf(_env.gnssUtc, sizeof(_env.gnssUtc), "%04u-%02u-%02u %02u:%02u:%02u",
                     static_cast<unsigned>(_gps.date.year()),
                     static_cast<unsigned>(_gps.date.month()),
                     static_cast<unsigned>(_gps.date.day()),
                     static_cast<unsigned>(_gps.time.hour()),
                     static_cast<unsigned>(_gps.time.minute()),
                     static_cast<unsigned>(_gps.time.second()));
        }
        if (totalSv > 0) {
            char lbl[22], addrBuf[20];
            snprintf(lbl, sizeof(lbl), hasFix ? "GNSS %u FIX" : "GNSS %u SAT", totalSv);
            if (hasFix) {
                snprintf(addrBuf, sizeof(addrBuf), "%.2f,%.2f", _env.gnssLat, _env.gnssLon);
            } else {
                snprintf(addrBuf, sizeof(addrBuf), "ATGM336H %uSV", totalSv);
            }
            float pseudoDbm = constrain(-86.0f + totalSv * 2.4f, -86.0f, -48.0f);
            upsertSourceLocked(0x15754200u, SignalDomain::GNSS_L1, lbl, true,
                               addrBuf, hasFix ? "NMEA L1 Fix" : "NMEA L1 Sky", "1575.4MHz",
                               1575.42f, false, pseudoDbm, static_cast<float>(totalSv),
                               _filt.radarMaxRangeM * 0.92f, false, 32, 1, false, nowMs);
            if (_filt.activeDomain == SignalDomain::GNSS_L1) {
                uint8_t l1Amp = static_cast<uint8_t>(constrain(static_cast<int>(totalSv) * 7 + (hasFix ? 24 : 8), 10, 100));
                _env.spectrumBins[15] = max(_env.spectrumBins[15], l1Amp);
                _env.spectrumBins[16] = max(_env.spectrumBins[16], l1Amp);
            }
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
                    char addrBuf[20];
                    snprintf(addrBuf, sizeof(addrBuf), "LD2410 %ucm", distCm);
                    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                    upsertSourceLocked(0x24125001u, SignalDomain::MW_24G, "RADAR 24G", true,
                                       addrBuf, "FMCW 24GHz", "24.12GHz",
                                       24125.0f, false, eqDbm, static_cast<float>(energy),
                                       distM, true, 24, 1, false, nowMs);
                    if (_filt.activeDomain == SignalDomain::MW_24G) {
                        int gateBin = constrain(static_cast<int>(distCm) / 20, 0, 31);
                        uint8_t rAmp = static_cast<uint8_t>(constrain(static_cast<int>(energy), 10, 100));
                        _env.spectrumBins[gateBin] = max(_env.spectrumBins[gateBin], rAmp);
                    }
                    if (_stateMutex) xSemaphoreGive(_stateMutex);
                }
            }
            idx = 0;
        }
    }
}

void SensorManager::updateInfraredAndUv(uint32_t nowMs) {
    if (nowMs - _lastOpticalMs < 110) return;
    _lastOpticalMs = nowMs;

    // Emit non-blocking RMT 38 kHz 940 nm test burst on onboard G44 AND Unit IR U002 G2 (muted in Blackout)
    if (_mods.irBeaconTxEnabled && !_mods.blackoutMode) {
        bool useU002Tx = _mods.extIrTxG2Available;
        portENTER_CRITICAL(&g_irMux);
        g_irIgnoreUntilUs = micros() + 7500u; // Mask local PCB LED crosstalk during hardware TX burst
        portEXIT_CRITICAL(&g_irMux);
        emitIrCarrierBurst38kHz(6000, true, useU002Tx);
    }

    // High-precision M5Stack Unit IR (SKU: U002, G1 RX 38kHz) frame & duty processing
    if (_mods.extIrRxEnabled && (_irIsrAttached || g_irFrameReady)) {
        uint16_t localDur[MAX_IR_DURATIONS] = {0};
        uint8_t  localLen    = 0;
        uint32_t windowEdges = 0;
        uint32_t windowMark  = 0;
        uint32_t nowUs       = micros();

        portENTER_CRITICAL(&g_irMux);
        if (!g_irFrameReady && g_irWorkLen >= 3 && g_irLastEdgeUs != 0 &&
            (nowUs - g_irLastEdgeUs >= 13000u)) {
            uint8_t n = g_irWorkLen;
            for (uint8_t i = 0; i < n; ++i) g_irReadyDur[i] = g_irWorkDur[i];
            g_irReadyLen   = n;
            g_irFrameReady = true;
            g_irWorkLen    = 0;
        }
        if (g_irFrameReady) {
            localLen = g_irReadyLen;
            for (uint8_t i = 0; i < localLen; ++i) localDur[i] = g_irReadyDur[i];
            g_irFrameReady = false;
            g_irReadyLen   = 0;
        }
        windowEdges      = g_irWindowEdges;
        windowMark       = g_irWindowMarkUs;
        g_irWindowEdges  = 0;
        g_irWindowMarkUs = 0;
        portEXIT_CRITICAL(&g_irMux);

        if (localLen >= 3 || windowEdges >= 6) {
            _mods.extIrUnitOnline = true;

            char irLabel[22] = "U002 IR 38k";
            char irCode[20]  = "IR 38kHz Burst";
            char irProto[16] = "RAW 38kHz";
            bool isRepeat    = false;

            if (localLen >= 3) {
                decodeIrPulseFrame(localDur, localLen,
                                   irLabel, sizeof(irLabel),
                                   irCode,  sizeof(irCode),
                                   irProto, sizeof(irProto),
                                   isRepeat);
                if (isRepeat && _lastIrCodeValid && (nowMs - _lastIrDecodeMs < 1800u)) {
                    snprintf(irLabel, sizeof(irLabel), "%s", _lastIrLabel);
                    snprintf(irCode,  sizeof(irCode),  "%s", _lastIrCode);
                    _lastIrDecodeMs = nowMs;
                } else if (!isRepeat && strncmp(irCode, "RAW", 3) != 0) {
                    _lastIrCodeValid = true;
                    snprintf(_lastIrLabel, sizeof(_lastIrLabel), "%s", irLabel);
                    snprintf(_lastIrCode,  sizeof(_lastIrCode),  "%s", irCode);
                    _lastIrDecodeMs = nowMs;
                }
            } else if (_lastIrCodeValid && (nowMs - _lastIrDecodeMs < 900u)) {
                snprintf(irLabel, sizeof(irLabel), "%s", _lastIrLabel);
                snprintf(irCode,  sizeof(irCode),  "%s", _lastIrCode);
                snprintf(irProto, sizeof(irProto), "IR 38kHz Hold");
            }

            float markNorm = constrain(static_cast<float>(windowMark) / 28000.0f, 0.12f, 1.0f);
            float edgeNorm = constrain(static_cast<float>(windowEdges) / 68.0f,   0.12f, 1.0f);
            float norm     = 0.6f * markNorm + 0.4f * edgeNorm;
            float distM    = constrain(4.6f * (1.06f - 0.90f * norm), 0.12f, 4.8f);
            float eqDbm    = -76.0f + norm * 46.0f;

            if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
            upsertSourceLocked(0x09400002u, SignalDomain::INFRARED, irLabel, true,
                               irCode, irProto, "940nm 38k",
                               940.0f, true, eqDbm, static_cast<float>(windowEdges),
                               distM, true, 16, 1, false, nowMs);
            if (_filt.activeDomain == SignalDomain::INFRARED) {
                uint8_t amp = static_cast<uint8_t>(constrain(static_cast<int>(norm * 100.0f), 10, 100));
                _env.spectrumBins[15] = max(_env.spectrumBins[15], amp);
                _env.spectrumBins[16] = max(_env.spectrumBins[16], amp);
            }
            if (_stateMutex) xSemaphoreGive(_stateMutex);
        }
    }

    if (_mods.extIrRxEnabled && _mods.extTmosOnline) {
        uint8_t buf[2] = {0};
        if (readI2CBytes(AdvPins::I2CAddr::STHS34PF80, 0x26, buf, 2, _tmosOnExI2C)) {
            int16_t presence = static_cast<int16_t>((static_cast<uint16_t>(buf[1]) << 8) | buf[0]);
            if (presence > 220) {
                float norm  = constrain(static_cast<float>(presence) / 3500.0f, 0.05f, 1.0f);
                float distM = 3.8f * (1.05f - 0.85f * sqrtf(norm));
                float eqDbm = -76.0f + norm * 42.0f;
                if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                upsertSourceLocked(0x09405A00u, SignalDomain::INFRARED, "TERMICO IR", true,
                                   "STHS34PF80 0x5A", "Thermal FIR", "9.5um FIR",
                                   9500.0f, true, eqDbm, static_cast<float>(presence), distM, true, 16, 1, false, nowMs);
                if (_filt.activeDomain == SignalDomain::INFRARED) {
                    uint8_t amp = static_cast<uint8_t>(constrain(static_cast<int>(norm * 100.0f), 10, 100));
                    _env.spectrumBins[24] = max(_env.spectrumBins[24], amp);
                    _env.spectrumBins[25] = max(_env.spectrumBins[25], amp);
                }
                if (_stateMutex) xSemaphoreGive(_stateMutex);
            }
        }
    }

    if (_mods.extIrRxEnabled && _mods.extTofOnline) {
        uint8_t rbuf[12] = {0};
        if (readI2CBytes(AdvPins::I2CAddr::VL53L0X_TOF, 0x14, rbuf, 12, _tofOnExI2C)) {
            uint16_t distMm = (static_cast<uint16_t>(rbuf[10]) << 8) | rbuf[11];
            if (distMm >= 25 && distMm <= 2000) {
                float distM = static_cast<float>(distMm) * 0.001f;
                float eqDbm = constrain(-35.0f - distM * 20.0f, -80.0f, -30.0f);
                if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
                upsertSourceLocked(0x09402900u, SignalDomain::INFRARED, "LASER ToF", true,
                                   "VL53L0X 0x29", "Laser ToF", "940nm ToF",
                                   940.0f, true, eqDbm, static_cast<float>(distMm), distM, true, 16, 1, false, nowMs);
                if (_filt.activeDomain == SignalDomain::INFRARED) {
                    uint8_t amp = static_cast<uint8_t>(constrain(100 - static_cast<int>(distMm / 22u), 12, 100));
                    _env.spectrumBins[10] = max(_env.spectrumBins[10], amp);
                    _env.spectrumBins[11] = max(_env.spectrumBins[11], amp);
                }
                if (_stateMutex) xSemaphoreGive(_stateMutex);
            }
            writeI2CReg(AdvPins::I2CAddr::VL53L0X_TOF, 0x00, 0x01, _tofOnExI2C);
        }
    }

    if (_mods.extUvEnabled) {
        float uvi = 0.0f;
        const char* uvAddr  = "GUVA ADC G1";
        const char* uvProto = "UVA/UVB";
        if (_mods.extUvI2cOnline && _mods.uvModel == UvSensorModel::LTR390_I2C) {
            uvAddr  = "LTR390 0x53";
            uvProto = "LTR390 UVA";
            uint8_t d[3] = {0};
            if (readI2CBytes(AdvPins::I2CAddr::LTR390_UV, 0x10, d, 3, _uvOnExI2C)) {
                uint32_t rawUv = static_cast<uint32_t>(d[0]) |
                                 (static_cast<uint32_t>(d[1]) << 8) |
                                 (static_cast<uint32_t>(d[2] & 0x0F) << 16);
                uvi = static_cast<float>(rawUv) / 230.0f;
            }
        } else if (_mods.extUvI2cOnline && _mods.uvModel == UvSensorModel::VEML6075_I2C) {
            uvAddr  = "VEML6075 0x10";
            uvProto = "VEML UVA/UVB";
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
        if (_filt.activeDomain == SignalDomain::ULTRAVIOLET && uvi >= 0.05f) {
            uint8_t uvAmp = static_cast<uint8_t>(constrain(static_cast<int>(uvi * 12.0f) + 8, 8, 100));
            _env.spectrumBins[11] = max(_env.spectrumBins[11], uvAmp);
            _env.spectrumBins[12] = max(_env.spectrumBins[12], uvAmp);
        }
        if (uvi >= 0.15f) {
            float distM = constrain(1.8f / sqrtf(uvi + 0.1f), 0.10f, 12.0f);
            float eqDbm = constrain(-78.0f + uvi * 7.5f, -80.0f, -25.0f);
            upsertSourceLocked(0x03400053u, SignalDomain::ULTRAVIOLET, "SORGENTE UV", true,
                               uvAddr, uvProto, "340nm UVA",
                               340.0f, true, eqDbm, uvi, distM, true, 16, 1, false, nowMs);
        }
        if (_stateMutex) xSemaphoreGive(_stateMutex);
    }
}

void SensorManager::updateAcousticMic(uint32_t nowMs) {
    if (!_mods.acousticMicEnabled || !_mods.micOnline || (_mods.audioClickEnabled && !_mods.blackoutMode)) return;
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

    int64_t sum = 0;
    for (int i = 0; i < 256; ++i) sum += _micBuf[i];
    float mean = static_cast<float>(sum) / 256.0f;

    float sumSq  = 0.0f;
    int   zCross = 0;
    float prev   = static_cast<float>(_micBuf[0]) - mean;
    for (int i = 0; i < 256; ++i) {
        float v = static_cast<float>(_micBuf[i]) - mean;
        sumSq += v * v;
        if (i > 0 && ((prev < 0.0f && v >= 0.0f) || (prev >= 0.0f && v < 0.0f))) {
            ++zCross;
        }
        prev = v;
    }

    float rms    = sqrtf(sumSq / 256.0f);
    float dbfs   = 20.0f * log10f(fmaxf(rms, 1.0f) / 32768.0f);
    float freqHz = (static_cast<float>(zCross) * 44100.0f) / (2.0f * 255.0f);

    if (M5.Mic.record(_micBuf, 256, 44100, false)) {
        _micCapturing = true;
    }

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
        const char* lbl   = isUltrasonic ? "ULTRASUONI" : "FONTE AUDIO";
        const char* proto = isUltrasonic ? "MEMS Ultras." : "MEMS Audio";
        char bandBuf[14];
        if (freqHz >= 1000.0f) {
            snprintf(bandBuf, sizeof(bandBuf), "%.1f kHz", freqHz * 0.001f);
        } else {
            snprintf(bandBuf, sizeof(bandBuf), "%.0f Hz", freqHz);
        }
        float eqDbm = constrain(dbfs - 22.0f, -88.0f, -25.0f);
        float distM = constrain(powf(10.0f, (-34.0f - eqDbm) / 22.0f), 0.15f, 12.0f);
        uint32_t uid = isUltrasonic ? 0xAC002000u : 0xAC000100u;
        upsertSourceLocked(uid, SignalDomain::ACOUSTIC, lbl, true,
                           "ES8311 MEMS G46", proto, bandBuf,
                           freqHz, false, eqDbm, freqHz, distM, false, 32, 1, false, nowMs);
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::evaluateEnvironment(uint32_t nowMs) {
    if (nowMs - _lastEnvEvalMs < 550) return;
    _lastEnvEvalMs = nowMs;

    // Poll battery every 5000 ms (cuts M5.In_I2C contention 9x) + check <=8% emergency SD flush
    pollBatteryAndCheckCritical(nowMs, false);

    float targetNf = constrain(static_cast<float>(_latestHwNoiseDbm), -100.0f, -85.0f);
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
        targetNf = constrain(static_cast<float>(sorted[8]), -104.0f, -74.0f);
    }

    uint16_t heapKb   = static_cast<uint16_t>(ESP.getFreeHeap() / 1024u);
    uint16_t c0StackB = _workerTask
                            ? static_cast<uint16_t>(min<uint32_t>(uxTaskGetStackHighWaterMark(_workerTask), 65535u))
                            : 0u;

    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _env.freeHeapKb      = heapKb;
    _env.core0StackFreeB = c0StackB;
    _env.noiseFloorDbm   = 0.75f * _env.noiseFloorDbm + 0.25f * targetNf;
    _env.squelchDbm      = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);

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
        uint32_t ttl = (_sources[i].domain == SignalDomain::MW_2G4) ? 8500u : 4200u;
        if (_filt.lockedSourceUid != 0 && _sources[i].uid == _filt.lockedSourceUid) {
            ttl = 22000u;
        }
        if (nowMs - _sources[i].lastSeenMs > ttl) {
            _sources[i].active = false; // Remains permanently preserved in _sdLogger._catalog!
        }
    }
    for (int i = 0; i < 32; ++i) {
        if (_env.spectrumBins[i] > 3) _env.spectrumBins[i] -= 3;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::runAcquisitionStep(uint32_t nowMs) {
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
        pollBatteryAndCheckCritical(nowMs, false);
        flushSdEventsAndSyncStats(nowMs);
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
    flushSdEventsAndSyncStats(nowMs);
}

// ============================================================================
// THREAD-SAFE UI QUERIES, TARGET LOCK, SD DUMP & CONTROLS (Called from Core 1)
// ============================================================================

bool SensorManager::toggleTargetLock(uint32_t uid) {
    if (uid == 0) return false;
    bool nowLocked = false;
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_filt.lockedSourceUid == uid) {
        _filt.lockedSourceUid = 0;
        nowLocked = false;
    } else {
        _filt.lockedSourceUid = uid;
        nowLocked = true;
    }
    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        if (_sources[i].active && _sources[i].uid == uid) {
            queueSdEventLocked(nowLocked ? "LOCK_ON" : "LOCK_OFF", _sources[i]);
            break;
        }
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    if (nowLocked) enqueueAudioCue(AudioCue::LOCK_ON);
    return nowLocked;
}

void SensorManager::clearTargetLock() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.lockedSourceUid = 0;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::requestSdDumpNow() {
    _pendingSdManualDump = true;
}

bool SensorManager::consumeSdDumpResult(bool& outSuccess, uint16_t& outSessionId,
                                        uint16_t& outUniqueCount, bool& outGeoExported) {
    bool ready = false;
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_sdDumpResultReady) {
        ready              = true;
        outSuccess         = _sdDumpResultOk;
        outSessionId       = _env.sdSessionId;
        outUniqueCount     = _env.sdUniqueSources;
        outGeoExported     = _sdLogger.isGeoExportActive();
        _sdDumpResultReady = false;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    return ready;
}

bool SensorManager::consumeImuCalibResult(bool& outSuccess) {
    bool ready = false;
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    if (_imuCalibResultReady) {
        ready                = true;
        outSuccess           = _imuCalibResultOk;
        _imuCalibResultReady = false;
    }
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    return ready;
}

bool SensorManager::consumeCriticalBatteryAlert() {
    if (!_critBatAlertReady) return false;
    _critBatAlertReady = false;
    return true;
}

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
        case SignalDomain::ACOUSTIC:    return _mods.acousticMicEnabled && _mods.micOnline && (!_mods.audioClickEnabled || _mods.blackoutMode);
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
    uint8_t cnt = 2;
    if (_mods.imuOnline)       ++cnt;
    if (_mods.micOnline)       ++cnt;
    if (_mods.sdCardOnline)    ++cnt;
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
    _filt.lockedSourceUid = 0;
    memset(_env.spectrumBins, 0, sizeof(_env.spectrumBins));
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::cycleWifiMode() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    uint8_t next = (static_cast<uint8_t>(_mods.wifiMode) + 1) % 3;
    _mods.wifiMode     = static_cast<Wifi24gMode>(next);
    _initialApScanDone = false;
    markPrefsDirty();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingWifiSync = true;
}

void SensorManager::toggleAutoSquelch() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.autoSquelch = !_filt.autoSquelch;
    _env.squelchDbm   = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    markPrefsDirty();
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
    markPrefsDirty();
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
    markPrefsDirty();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

void SensorManager::toggleSubGhzSweep() {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.subGhzSweepMode = !_filt.subGhzSweepMode;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingFreqSync = true;
}

SourceSortMode SensorManager::cycleSortMode() {
    SourceSortMode nextMode = SourceSortMode::DISTANCE;
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    uint8_t next  = (static_cast<uint8_t>(_filt.sortMode) + 1u) % static_cast<uint8_t>(SourceSortMode::COUNT);
    _filt.sortMode = static_cast<SourceSortMode>(next);
    nextMode       = _filt.sortMode;
    markPrefsDirty();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    return nextMode;
}

uint8_t SensorManager::cycleBrightness() {
    uint8_t idx = 2;
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _mods.brightnessIdx = static_cast<uint8_t>((_mods.brightnessIdx + 1u) % 4u);
    idx                 = _mods.brightnessIdx;
    markPrefsDirty();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    return UiTheme::kBrightnessLevels[idx];
}

bool SensorManager::toggleWaterfallExpanded() {
    bool expanded = false;
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _filt.waterfallExpanded = !_filt.waterfallExpanded;
    expanded                = _filt.waterfallExpanded;
    markPrefsDirty();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    return expanded;
}

void SensorManager::setScanPaused(bool paused) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _mods.scanPaused = paused;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingWifiSync  = true;
    _pendingBleSync   = true;
    _pendingAudioSync = true;
}

void SensorManager::setBlackoutMode(bool enabled) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    _mods.blackoutMode = enabled;
    if (enabled && _mods.scanPaused) {
        // Ensure Core 0 acquisition + SD logging are active while in Pocket Logger mode
        _mods.scanPaused = false;
    }
    if (!enabled) {
        _lastImuMs    = 0;
        _stillStartMs = 0;
    }
    syncActiveDomain();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
    _pendingWifiSync  = true;
    _pendingBleSync   = true;
    _pendingAudioSync = true;
}

void SensorManager::toggleModuleById(int idx) {
    if (idx < 0 || idx >= static_cast<int>(ModuleId::COUNT)) return;
    toggleModule(static_cast<ModuleId>(idx));
}

void SensorManager::toggleModule(ModuleId id) {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    switch (id) {
        case ModuleId::REAR_CAP: {
            uint8_t next      = (static_cast<uint8_t>(_mods.rearCap) + 1) % 3;
            _pendingCapMode   = static_cast<RearCapMode>(next);
            _pendingCapChange = true;
            break;
        }
        case ModuleId::WIFI_2G4:
            _mods.wifi24gEnabled = !_mods.wifi24gEnabled;
            if (_mods.wifi24gEnabled) _initialApScanDone = false;
            syncActiveDomain();
            _pendingWifiSync = true;
            break;
        case ModuleId::BLE_5:
            _mods.ble24gEnabled = !_mods.ble24gEnabled;
            syncActiveDomain();
            _pendingBleSync  = true;
            _pendingWifiSync = true;
            break;
        case ModuleId::MEMS_MIC:
            if (_mods.micOnline) {
                _mods.acousticMicEnabled = !_mods.acousticMicEnabled;
                if (_mods.acousticMicEnabled) _mods.audioClickEnabled = false;
                syncActiveDomain();
                markPrefsDirty();
                _pendingAudioSync = true;
            }
            break;
        case ModuleId::IMU_COMPASS:
            if (_mods.imuOnline) _mods.imuCompassEnabled = !_mods.imuCompassEnabled;
            break;
        case ModuleId::SUB_GHZ:
            if (_mods.rearCapOnline) {
                _mods.subGhzEnabled = !_mods.subGhzEnabled;
                syncActiveDomain();
            }
            break;
        case ModuleId::NFC_13M:
            if (_mods.nfcOnline) {
                _mods.nfc13mEnabled = !_mods.nfc13mEnabled;
                syncActiveDomain();
            }
            break;
        case ModuleId::GNSS_L1:
            if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
                _mods.gnssEnabled = !_mods.gnssEnabled;
                syncActiveDomain();
            }
            break;
        case ModuleId::RADAR_24G:
            if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214) {
                _mods.extMw24gEnabled = !_mods.extMw24gEnabled;
                syncActiveDomain();
                _pendingGroveReconf = true;
            }
            break;
        case ModuleId::UNIT_IR_U002:
            _mods.extIrRxEnabled = !_mods.extIrRxEnabled;
            syncActiveDomain();
            _pendingGroveReconf = true;
            break;
        case ModuleId::IR_BEACON_TX:
            _mods.irBeaconTxEnabled = !_mods.irBeaconTxEnabled;
            break;
        case ModuleId::UV_SENSOR:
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
        case ModuleId::AUDIO_SONAR:
            _mods.audioClickEnabled = !_mods.audioClickEnabled;
            syncActiveDomain();
            markPrefsDirty();
            _pendingAudioSync = true;
            break;
        case ModuleId::SD_LOGGER:
            _mods.sdLoggingEnabled = !_mods.sdLoggingEnabled;
            if (!_mods.sdLoggingEnabled) _mods.sdCardError = false;
            if (_mods.sdLoggingEnabled) _pendingSdRemount = true;
            markPrefsDirty();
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
    markPrefsDirty();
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
    markPrefsDirty();
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}

size_t SensorManager::getFilteredSources(const SignalSource* outList[], size_t maxCount,
                                         SourceSortMode sortOrder) const {
    size_t n = 0;
    int8_t sq = _filt.effectiveSquelchDbm(_env.noiseFloorDbm);
    for (size_t i = 0; i < MAX_SOURCES && n < maxCount; ++i) {
        const SignalSource& s = _sources[i];
        if (!s.active) continue;
        bool isLocked = (_filt.lockedSourceUid != 0 && s.uid == _filt.lockedSourceUid);
        if (!isLocked) {
            if (!isDomainScannable(s.domain)) continue;
            if (_filt.activeDomain != SignalDomain::ALL && s.domain != _filt.activeDomain) continue;
            if (s.domain == SignalDomain::MW_2G4 || s.domain == SignalDomain::SUB_GHZ) {
                if (s.strengthDbm < static_cast<float>(sq)) continue;
            }
        }
        outList[n++] = &s;
    }

    auto comesAfter = [sortOrder](const SignalSource* prev, const SignalSource* key) -> bool {
        if (sortOrder == SourceSortMode::STRENGTH_DBM) {
            return prev->strengthDbm < key->strengthDbm; // Descending RSSI (strongest first)
        }
        if (sortOrder == SourceSortMode::RECENT) {
            return prev->lastSeenMs < key->lastSeenMs;   // Descending timestamp (most recent first)
        }
        return prev->distanceM > key->distanceM;         // Ascending distance (closest first)
    };

    for (size_t i = 1; i < n; ++i) {
        const SignalSource* key = outList[i];
        size_t j = i;
        while (j > 0 && comesAfter(outList[j - 1], key)) {
            outList[j] = outList[j - 1];
            --j;
        }
        outList[j] = key;
    }
    return n;
}

void SensorManager::getUiSnapshot(ModuleConfig& outMods, FilterConfig& outFilt,
                                  EnvironmentState& outEnv, SignalSource outSources[],
                                  size_t& outFilteredCount, bool useListSortMode) const {
    if (_stateMutex) xSemaphoreTake(_stateMutex, portMAX_DELAY);
    outMods = _mods;
    outFilt = _filt;
    outEnv  = _env;
    const SignalSource* ptrs[MAX_SOURCES];
    SourceSortMode order = useListSortMode ? _filt.sortMode : SourceSortMode::DISTANCE;
    size_t n = getFilteredSources(ptrs, MAX_SOURCES, order);
    for (size_t i = 0; i < n; ++i) {
        outSources[i] = *ptrs[i];
    }
    outFilteredCount = n;
    if (_stateMutex) xSemaphoreGive(_stateMutex);
}
