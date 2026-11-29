#include "SensorManager.h"
#include <M5Cardputer.h>
#include <WiFi.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <math.h>
#include <string.h>

namespace {

volatile uint32_t g_irEdgeTicks = 0;

void IRAM_ATTR onIrReceiverEdge() {
    g_irEdgeTicks = g_irEdgeTicks + 1;
}

uint32_t fnv1aHash(const char* str) {
    uint32_t h = 2166136261u;
    while (str && *str) {
        h ^= static_cast<uint8_t>(*str++);
        h *= 16777619u;
    }
    return h;
}

float wrapAngle360(float deg) {
    while (deg < 0.0f) deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

} // namespace

SensorManager::SensorManager() : _extSerial(1) {}

void SensorManager::deselectAllSpi() {
    pinMode(AdvPins::SD_CS_PIN, OUTPUT);
    digitalWrite(AdvPins::SD_CS_PIN, HIGH);
    pinMode(AdvPins::EXT_PIN13_G5, OUTPUT);
    digitalWrite(AdvPins::EXT_PIN13_G5, HIGH);
    pinMode(AdvPins::EXT_PIN5_G6, OUTPUT);
    digitalWrite(AdvPins::EXT_PIN5_G6, HIGH);
}

bool SensorManager::probeI2C(uint8_t addr, bool useWire1) {
    if (!useWire1) {
        return M5.In_I2C.scanID(addr, 400000U);
    }
    Wire1.beginTransmission(addr);
    return (Wire1.endTransmission() == 0);
}

bool SensorManager::writeI2CReg(uint8_t addr, uint8_t reg, uint8_t val, bool useWire1) {
    if (!useWire1) {
        return M5.In_I2C.writeRegister8(addr, reg, val, 400000U);
    }
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    Wire1.write(val);
    return (Wire1.endTransmission() == 0);
}

bool SensorManager::readI2CBytes(uint8_t addr, uint8_t reg, uint8_t* buf, size_t len, bool useWire1) {
    if (!useWire1) {
        return M5.In_I2C.readRegister(addr, reg, buf, len, 400000U);
    }
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return false;
    size_t got = Wire1.requestFrom(static_cast<int>(addr), static_cast<int>(len));
    if (got != len) return false;
    for (size_t i = 0; i < len; ++i) {
        buf[i] = static_cast<uint8_t>(Wire1.read());
    }
    return true;
}

void SensorManager::begin() {
    // Shared SPI bus for Rear EXT 14P Cap-Bus & microSD (SCK=40, MISO=39, MOSI=14)
    deselectAllSpi();
    SPI.begin(AdvPins::SPI_SCK_PIN, AdvPins::SPI_MISO_PIN, AdvPins::SPI_MOSI_PIN, -1);

    // Onboard IR TX pin (G44)
    pinMode(AdvPins::IR_TX, OUTPUT);
    digitalWrite(AdvPins::IR_TX, LOW);

    // Configure ESP32-S3 2.4 GHz Wi-Fi in RAM-only passive station mode (M5Launcher NVS safe)
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(true, false);

    // Initialize BLE 5.0 passive scanner
    BLEDevice::init("");
    BLEScan* pScan = BLEDevice::getScan();
    if (pScan) {
        pScan->setActiveScan(false);
        pScan->setInterval(120);
        pScan->setWindow(60);
    }

    // Run full hardware probe & automatic scannable-source setup
    autoDetectHardware();

    // Immediately kick off first non-blocking 2.4 GHz scan so targets appear right away
    if (_mods.wifi24gEnabled && !_wifiScanRunning) {
        WiFi.scanNetworks(true, true, true, 65, _filt.wifiChannelFilter);
        _wifiScanRunning = true;
        _lastWifiTrigMs  = millis();
    }
}

void SensorManager::autoDetectHardware() {
    // 1) Integrated Cardputer-Adv subsystems
    _mods.wifi24gEnabled    = true;
    _mods.ble24gEnabled     = true;
    _mods.imuOnline         = M5.Imu.isEnabled();
    _mods.imuCompassEnabled = _mods.imuOnline;
    _mods.audioOnline       = M5.Speaker.isEnabled();

    int lvl = M5.Power.getBatteryLevel();
    _env.batteryPct = static_cast<uint8_t>(constrain(lvl, 0, 100));

    // 2) Auto-detect Rear Cap on EXT 2.54-14P:
    //    - Cap LoRa-1262 & GNSS (U214) uniquely exposes PI4IOE5V6408 @ 0x43 on G8/G9
    //    - Cap CC1101 & NFC (U219) responds on SPI CC1101 (G5) and/or ST25R3916 (G6)
    if (probeI2C(AdvPins::I2CAddr::PI4IOE5V6408, false)) {
        setRearCap(RearCapMode::CAP_LORA1262_U214, true);
    } else {
        setRearCap(RearCapMode::CAP_CC1101_U219, true);
        if (!_mods.rearCapOnline && !_mods.nfcOnline) {
            setRearCap(RearCapMode::NONE, true);
        } else {
            // Default CC1101 to 433.92 MHz ISM if freshly detected
            selectSubGhzPreset(SubGhzPreset::BAND_433);
        }
    }

    // 3) Auto-detect external Grove / I2C / UART / IR sensors and configure active sources
    rescanExternalSensors(true);
    syncActiveDomain();
}

bool SensorManager::initLTR390(bool useWire1) {
    if (!probeI2C(AdvPins::I2CAddr::LTR390_UV, useWire1)) return false;
    uint8_t partId = 0;
    if (!readI2CBytes(AdvPins::I2CAddr::LTR390_UV, 0x06, &partId, 1, useWire1)) return false;
    if ((partId & AdvPins::I2CAddr::LTR390_PART_MASK) != AdvPins::I2CAddr::LTR390_PART_VAL) {
        return false;
    }
    // MEAS_RATE (0x04) = 0x22 (18-bit, 100ms), GAIN (0x05) = 0x01 (Gain 3x), MAIN_CTRL (0x00) = 0x0A (UVS + Enable)
    if (!writeI2CReg(AdvPins::I2CAddr::LTR390_UV, 0x04, 0x22, useWire1)) return false;
    if (!writeI2CReg(AdvPins::I2CAddr::LTR390_UV, 0x05, 0x01, useWire1)) return false;
    return writeI2CReg(AdvPins::I2CAddr::LTR390_UV, 0x00, 0x0A, useWire1);
}

bool SensorManager::initVEML6075(bool useWire1) {
    if (!probeI2C(AdvPins::I2CAddr::VEML6075_UV, useWire1)) return false;
    uint8_t idBuf[2] = {0, 0};
    if (!readI2CBytes(AdvPins::I2CAddr::VEML6075_UV, 0x0C, idBuf, 2, useWire1)) return false;
    if (idBuf[0] != 0x26) return false;

    if (!useWire1) {
        const uint8_t conf[2] = {0x00, 0x00};
        return M5.In_I2C.writeRegister(AdvPins::I2CAddr::VEML6075_UV, 0x00, conf, 2, 400000U);
    }
    Wire1.beginTransmission(AdvPins::I2CAddr::VEML6075_UV);
    Wire1.write(0x00);
    Wire1.write(0x00);
    Wire1.write(0x00);
    return (Wire1.endTransmission() == 0);
}

bool SensorManager::initSTHS34PF80(bool useWire1) {
    if (!probeI2C(AdvPins::I2CAddr::STHS34PF80, useWire1)) return false;
    uint8_t who = 0;
    if (!readI2CBytes(AdvPins::I2CAddr::STHS34PF80, 0x0F, &who, 1, useWire1)) return false;
    if (who != AdvPins::I2CAddr::STHS34PF80_WHOAMI) return false;
    // CTRL1 (0x20) = 0x14 (BDU=1, ODR=15Hz continuous Far-IR thermal presence)
    return writeI2CReg(AdvPins::I2CAddr::STHS34PF80, 0x20, 0x14, useWire1);
}

bool SensorManager::initVL53L0X(bool useWire1) {
    if (!probeI2C(AdvPins::I2CAddr::VL53L0X_TOF, useWire1)) return false;
    uint8_t modelId = 0;
    if (!readI2CBytes(AdvPins::I2CAddr::VL53L0X_TOF, 0xC0, &modelId, 1, useWire1)) return false;
    if (modelId != AdvPins::I2CAddr::VL53L0X_MODEL_ID) return false;
    // Trigger initial single-shot measurement
    return writeI2CReg(AdvPins::I2CAddr::VL53L0X_TOF, 0x00, 0x01, useWire1);
}

bool SensorManager::probeGnssStream(uint32_t timeoutMs) {
    uint32_t startMs = millis();
    bool sawDollar = false;
    uint8_t validNmeaChars = 0;
    while (millis() - startMs < timeoutMs) {
        while (_extSerial.available() > 0) {
            char c = static_cast<char>(_extSerial.read());
            _gps.encode(c);
            if (c == '$') {
                sawDollar = true;
                validNmeaChars = 1;
            } else if (sawDollar && c >= 32 && c < 127) {
                ++validNmeaChars;
                if (validNmeaChars >= 6) {
                    return true; // Confirmed NMEA stream (e.g. "$GNGGA" / "$GPGSV")
                }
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
            // Match HLK-LD2410 standard report header F4 F3 F2 F1 or config ack FD FC FB FA
            if (state == 0 && (b == 0xF4 || b == 0xFD)) state = 1;
            else if (state == 1 && (b == 0xF3 || b == 0xFC)) state = 2;
            else if (state == 2 && (b == 0xF2 || b == 0xFB)) state = 3;
            else if (state == 3 && (b == 0xF1 || b == 0xFA)) {
                return true;
            } else {
                state = (b == 0xF4 || b == 0xFD) ? 1 : 0;
            }
        }
        delay(3);
    }
    _extSerial.end();
    return false;
}

bool SensorManager::probeGroveIrReceiver() {
    // M5Stack Unit IR (IRM-3638T on G1) has an onboard ~30k pull-up to 5V/3.3V idle HIGH.
    // An unconnected G1 pin with ESP32-S3 internal ~45k pull-down reads ~0 mV (LOW).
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
    // Detach existing G1 interrupt first if present
    if (_irIsrAttached) {
        detachInterrupt(digitalPinToInterrupt(AdvPins::GROVE_WHITE));
        _irIsrAttached = false;
    }

    // If Rear Cap uses UART1 (Cap LoRa-1262 GNSS), UART1 stays routed to G15/G13
    if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        _mods.extMw24gEnabled = false;
    } else if (_mods.extMw24gEnabled) {
        if (_mods.extWire1Active) {
            Wire1.end();
            _mods.extWire1Active = false;
        }
        _extSerial.end();
        _extSerial.begin(256000, SERIAL_8N1, AdvPins::GROVE_WHITE, AdvPins::GROVE_YELLOW);
        return;
    } else {
        _extSerial.end();
    }

    // If Side Grove G2/G1 is not used by Wire1 I2C or Analog UV, attach 38kHz IR ISR when IR RX enabled
    if (!_mods.extWire1Active && !_mods.extUvAnalogEnabled && _mods.extIrRxEnabled) {
        pinMode(AdvPins::GROVE_WHITE, INPUT_PULLUP);
        g_irEdgeTicks = 0;
        attachInterrupt(digitalPinToInterrupt(AdvPins::GROVE_WHITE), onIrReceiverEdge, FALLING);
        _irIsrAttached = true;
    } else if (!_mods.extWire1Active && _mods.extUvAnalogEnabled) {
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
    _uvOnWire1            = false;
    _tmosOnWire1          = false;
    _tofOnWire1           = false;

    if (_mods.extWire1Active) {
        Wire1.end();
        _mods.extWire1Active = false;
    }

    // A) Probe System I2C (G8/G9 -> Cap PORT.A / I2C Hub)
    if (initLTR390(false)) {
        _mods.extUvI2cOnline = true;
        _mods.uvModel        = UvSensorModel::LTR390_I2C;
    } else if (initVEML6075(false)) {
        _mods.extUvI2cOnline = true;
        _mods.uvModel        = UvSensorModel::VEML6075_I2C;
    }
    if (initSTHS34PF80(false)) {
        _mods.extTmosOnline = true;
    }
    if (initVL53L0X(false)) {
        _mods.extTofOnline = true;
    }

    // B) Probe Side Grove PORT.CUSTOM (G2=Yellow, G1=White)
    bool groveOccupied = false;

    // B1) Probe HLK-LD2410 24GHz Radar on UART1 (256000 baud) if UART1 is not bound to U214 GNSS
    if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214) {
        if (probeLd2410Radar(150)) {
            _mods.extMw24gOnline = true;
            groveOccupied        = true;
        }
    }

    // B2) Probe Wire1 I2C on Side Grove (SDA=G2, SCL=G1) only if both lines idle HIGH with pull-up
    if (!groveOccupied) {
        pinMode(AdvPins::GROVE_YELLOW, INPUT_PULLUP);
        pinMode(AdvPins::GROVE_WHITE, INPUT_PULLUP);
        delay(2);
        if (digitalRead(AdvPins::GROVE_YELLOW) == HIGH && digitalRead(AdvPins::GROVE_WHITE) == HIGH) {
            Wire1.begin(AdvPins::GROVE_YELLOW, AdvPins::GROVE_WHITE, 100000U);
            Wire1.setTimeOut(15);
            bool anyWire1 = false;

            if (!_mods.extUvI2cOnline) {
                if (initLTR390(true)) {
                    _mods.extUvI2cOnline = true;
                    _mods.uvModel        = UvSensorModel::LTR390_I2C;
                    _uvOnWire1           = true;
                    anyWire1             = true;
                } else if (initVEML6075(true)) {
                    _mods.extUvI2cOnline = true;
                    _mods.uvModel        = UvSensorModel::VEML6075_I2C;
                    _uvOnWire1           = true;
                    anyWire1             = true;
                }
            }
            if (!_mods.extTmosOnline && initSTHS34PF80(true)) {
                _mods.extTmosOnline = true;
                _tmosOnWire1        = true;
                anyWire1            = true;
            }
            if (!_mods.extTofOnline && initVL53L0X(true)) {
                _mods.extTofOnline = true;
                _tofOnWire1        = true;
                anyWire1           = true;
            }

            if (anyWire1) {
                _mods.extWire1Active = true;
                groveOccupied        = true;
            } else {
                Wire1.end();
            }
        }
    }

    // B3) Probe 38kHz Demodulated Unit IR Receiver on G1 if Grove port isn't UART/I2C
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
    // Official Cap LoRa-1262 U214 requirement:
    // PI4IOE5V6408 @ 0x43 P0 controls FM8625H SX_ANT_SW.
    // Must set P0 direction=Output (0x03), Output=HIGH (0x05), and disable High-Z (0x07)!
    const uint8_t addr = AdvPins::CapLoRa1262::PI4IOE_ADDR;
    if (!probeI2C(addr, false)) return false;

    uint8_t dir = 0, out = 0, hiz = 0xFF;
    readI2CBytes(addr, 0x03, &dir, 1, false);
    readI2CBytes(addr, 0x05, &out, 1, false);
    readI2CBytes(addr, 0x07, &hiz, 1, false);

    dir |= 0x01;           // P0 as output
    out |= 0x01;           // P0 = HIGH (enable RF antenna switch)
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

    int16_t state = _sx1262->begin(_filt.subGhzFreqMHz, 125.0f, 9, 5, 0x12, 10, 8);
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }
    _sx1262->startReceive();
    return true;
}

void SensorManager::applyCC1101BandSwitch(float freqMHz) {
    // Cap CC1101 U219 Dual SP3T RF Switch Truth Table:
    //   315 MHz     (<= 360 MHz): RF_SW0 (G13) = LOW,  RF_SW1 (GDO2) = HIGH (0x6F)
    //   433 MHz     (<= 500 MHz): RF_SW0 (G13) = HIGH, RF_SW1 (GDO2) = LOW  (0x2F)
    //   868/915 MHz (>  500 MHz): RF_SW0 (G13) = HIGH, RF_SW1 (GDO2) = HIGH (0x6F)
    pinMode(AdvPins::CapCC1101::RF_SW0, OUTPUT);
    uint8_t gdo2Cfg = 0x6F;
    if (freqMHz <= 360.0f) {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, LOW);
        gdo2Cfg = 0x6F; // GDO2 = HIGH
    } else if (freqMHz <= 500.0f) {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, HIGH);
        gdo2Cfg = 0x2F; // GDO2 = LOW
    } else {
        digitalWrite(AdvPins::CapCC1101::RF_SW0, HIGH);
        gdo2Cfg = 0x6F; // GDO2 = HIGH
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

    int16_t state = _cc1101->begin(_filt.subGhzFreqMHz, 4.8f, 25.4f, 135.0f, 10, 16);
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }
    applyCC1101BandSwitch(_filt.subGhzFreqMHz);
    _cc1101->startReceive();
    applyCC1101BandSwitch(_filt.subGhzFreqMHz);
    return true;
}

bool SensorManager::probeST25R3916() {
    // ST25R3916 uses SPI Mode 1 on SCK=40, MISO=39, MOSI=14, CS=G6; keep CC1101 CS=G5 HIGH!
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
        SPI.transfer(0xC8); // en=1, rx_en=1, tx_en=1 (low-duty reader/field sense)
        digitalWrite(AdvPins::CapCC1101::NFC_CS, HIGH);
    }
    SPI.endTransaction();
    return valid;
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

    if (mode == RearCapMode::CAP_CC1101_U219) {
        _mods.rearCapOnline = initCapCC1101Radio();
        _mods.nfcOnline     = probeST25R3916();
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
        // Probe ATGM336H 1Hz NMEA UART burst immediately (exits as soon as '$G...' arrives)
        _mods.gnssOnline = probeGnssStream(750);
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

void SensorManager::zeroHeading() {
    _env.headingDeg = 0.0f;
}

void SensorManager::clearSources() {
    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        _sources[i].active = false;
    }
    memset(_env.spectrumBins, 0, sizeof(_env.spectrumBins));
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
    uint8_t cnt = 2; // Onboard Wi-Fi 2.4G + BLE 5.0 always present on ESP32-S3
    if (_mods.imuOnline)        ++cnt;
    if (_mods.rearCapOnline)    ++cnt;
    if (_mods.nfcOnline)        ++cnt;
    if (_mods.gnssOnline)       ++cnt;
    if (_mods.extMw24gOnline)   ++cnt;
    if (_mods.extIrUnitOnline)  ++cnt;
    if (_mods.extTmosOnline)    ++cnt;
    if (_mods.extTofOnline)     ++cnt;
    if (_mods.extUvI2cOnline)   ++cnt;
    return cnt;
}

void SensorManager::syncActiveDomain() {
    if (!isDomainScannable(_filt.activeDomain)) {
        _filt.activeDomain = SignalDomain::ALL;
    }
}

void SensorManager::cycleDomainFilter(int dir) {
    const int total = static_cast<int>(SignalDomain::COUNT);
    int cur = static_cast<int>(_filt.activeDomain);
    int step = (dir >= 0) ? 1 : -1;
    for (int i = 0; i < total; ++i) {
        cur = (cur + step + total) % total;
        SignalDomain cand = static_cast<SignalDomain>(cur);
        if (isDomainScannable(cand)) {
            _filt.activeDomain = cand;
            return;
        }
    }
    _filt.activeDomain = SignalDomain::ALL;
}

void SensorManager::cycleSubGhzPreset(int dir) {
    int p = static_cast<int>(_filt.subGhzPreset) + ((dir >= 0) ? 1 : -1);
    if (p < 0) p = 3;
    if (p > 3) p = 0;
    if (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) {
        // SX1262 supports 868.35 MHz (2) and 915.00 MHz (3)
        p = (_filt.subGhzPreset == SubGhzPreset::BAND_868) ? 3 : 2;
    }
    selectSubGhzPreset(static_cast<SubGhzPreset>(p));
}

void SensorManager::selectSubGhzPreset(SubGhzPreset preset) {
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
    if (_cc1101 && _mods.rearCapOnline) {
        _cc1101->setFrequency(_filt.subGhzFreqMHz);
        applyCC1101BandSwitch(_filt.subGhzFreqMHz);
        _cc1101->startReceive();
        applyCC1101BandSwitch(_filt.subGhzFreqMHz);
    } else if (_sx1262 && _mods.rearCapOnline) {
        _sx1262->setFrequency(_filt.subGhzFreqMHz);
        _sx1262->startReceive();
    }
}

void SensorManager::stepFrequency(int dir) {
    if (_filt.activeDomain == SignalDomain::MW_2G4 || !_mods.rearCapOnline) {
        int ch = static_cast<int>(_filt.wifiChannelFilter) + dir;
        if (ch < 0) ch = 14;
        if (ch > 14) ch = 0;
        _filt.wifiChannelFilter = static_cast<uint8_t>(ch);
        return;
    }
    float minF = (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) ? 868.0f : 300.0f;
    float maxF = (_mods.rearCap == RearCapMode::CAP_LORA1262_U214) ? 923.0f : 928.0f;
    _filt.subGhzFreqMHz += static_cast<float>(dir) * _filt.subGhzStepMHz;
    if (_filt.subGhzFreqMHz < minF) _filt.subGhzFreqMHz = minF;
    if (_filt.subGhzFreqMHz > maxF) _filt.subGhzFreqMHz = maxF;

    if (_cc1101 && _mods.rearCapOnline) {
        _cc1101->setFrequency(_filt.subGhzFreqMHz);
        applyCC1101BandSwitch(_filt.subGhzFreqMHz);
        _cc1101->startReceive();
        applyCC1101BandSwitch(_filt.subGhzFreqMHz);
    } else if (_sx1262 && _mods.rearCapOnline) {
        _sx1262->setFrequency(_filt.subGhzFreqMHz);
        _sx1262->startReceive();
    }
}

void SensorManager::cycleRadarRange() {
    if (_filt.radarMaxRangeM < 3.0f)       _filt.radarMaxRangeM = 5.0f;
    else if (_filt.radarMaxRangeM < 8.0f)  _filt.radarMaxRangeM = 15.0f;
    else if (_filt.radarMaxRangeM < 25.0f) _filt.radarMaxRangeM = 50.0f;
    else                                   _filt.radarMaxRangeM = 2.0f;
}

float SensorManager::rssiToDistanceM(float rssiDbm, float refRssiAt1m) const {
    float n = (_filt.pathLossExponent < 1.6f) ? 2.0f : _filt.pathLossExponent;
    float expVal = (refRssiAt1m - rssiDbm) / (10.0f * n);
    float d = powf(10.0f, expVal);
    if (d < 0.05f) d = 0.05f;
    if (d > 120.0f) d = 120.0f;
    return d;
}

void SensorManager::upsertSource(uint32_t uid, SignalDomain domain, const char* label,
                                 const char* bandText, float freqOrWave, bool isOpticalNm,
                                 float strengthDbm, float rawMetric, float estDistanceM,
                                 bool directionalLock, uint32_t nowMs) {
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
            oldestMs = _sources[i].lastSeenMs;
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

    strncpy(s.label, label ? label : "SRC", sizeof(s.label) - 1);
    s.label[sizeof(s.label) - 1] = '\0';
    strncpy(s.bandText, bandText ? bandText : "", sizeof(s.bandText) - 1);
    s.bandText[sizeof(s.bandText) - 1] = '\0';

    if (isNew) {
        s.strengthDbm  = strengthDbm;
        s.distanceM    = estDistanceM;
        s.peakStrength = strengthDbm;
        s.bearingDeg   = directionalLock ? _env.headingDeg
                                         : wrapAngle360(_env.headingDeg + static_cast<float>((uid % 110) - 55));
    } else {
        s.strengthDbm = 0.70f * s.strengthDbm + 0.30f * strengthDbm;
        s.distanceM   = 0.72f * s.distanceM   + 0.28f * estDistanceM;
        if (directionalLock) {
            s.bearingDeg = _env.headingDeg;
        } else if (strengthDbm >= s.peakStrength - 1.0f) {
            s.peakStrength = strengthDbm;
            float diff = _env.headingDeg - s.bearingDeg;
            while (diff > 180.0f)  diff -= 360.0f;
            while (diff < -180.0f) diff += 360.0f;
            s.bearingDeg = wrapAngle360(s.bearingDeg + 0.35f * diff);
        } else {
            s.peakStrength -= 0.08f;
        }
    }
}

void SensorManager::updateImuHeading(uint32_t nowMs) {
    if (!_mods.imuCompassEnabled || !_mods.imuOnline) return;
    if (_lastImuMs == 0) {
        _lastImuMs = nowMs;
        return;
    }
    float dt = (nowMs - _lastImuMs) * 0.001f;
    _lastImuMs = nowMs;
    if (dt <= 0.0f || dt > 0.25f) return;

    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    if (M5.Imu.getGyro(&gx, &gy, &gz)) {
        if (fabsf(gz) > 1.35f) {
            _env.headingDeg = wrapAngle360(_env.headingDeg - gz * dt);
        }
    }
}

void SensorManager::updateWifi24G(uint32_t nowMs) {
    if (!_mods.wifi24gEnabled) return;

    int16_t status = WiFi.scanComplete();
    if (status >= 0) {
        for (int16_t i = 0; i < status; ++i) {
            int32_t rssi = WiFi.RSSI(i);
            int32_t ch   = WiFi.channel(i);
            if (_filt.wifiChannelFilter != 0 && ch != _filt.wifiChannelFilter) continue;
            if (rssi < _filt.rssiThresholdDbm) continue;

            String ssid  = WiFi.SSID(i);
            String bssid = WiFi.BSSIDstr(i);
            char lbl[18];
            if (ssid.length() > 0) {
                snprintf(lbl, sizeof(lbl), "%s", ssid.c_str());
            } else {
                snprintf(lbl, sizeof(lbl), "AP %s", bssid.substring(9).c_str());
            }
            int freqInt = (ch == 14) ? 2484 : (2407 + static_cast<int>(ch) * 5);
            char bandBuf[24];
            snprintf(bandBuf, sizeof(bandBuf), "CH%d %dM", static_cast<int>(ch), freqInt);

            float distM = rssiToDistanceM(static_cast<float>(rssi), -44.0f);
            upsertSource(fnv1aHash(bssid.c_str()), SignalDomain::MW_2G4, lbl, bandBuf,
                         static_cast<float>(freqInt), false, static_cast<float>(rssi), static_cast<float>(ch),
                         distM, false, nowMs);

            // Populate 2.4GHz spectrum bin when Sub-GHz sweep isn't owning the analyzer
            if (_filt.activeDomain != SignalDomain::SUB_GHZ) {
                int bin = constrain((ch - 1) * 2 + 2, 0, 31);
                uint8_t amp = static_cast<uint8_t>(constrain((rssi + 100) * 100 / 65, 5, 100));
                if (amp > _env.spectrumBins[bin]) _env.spectrumBins[bin] = amp;
                if (bin + 1 < 32 && (amp * 3) / 4 > _env.spectrumBins[bin + 1]) {
                    _env.spectrumBins[bin + 1] = (amp * 3) / 4;
                }
            }
        }
        WiFi.scanDelete();
        _wifiScanRunning = false;
        _lastWifiTrigMs  = nowMs;
    } else if (status != WIFI_SCAN_RUNNING && (nowMs - _lastWifiTrigMs >= 2400)) {
        WiFi.scanNetworks(true, true, true, 70, _filt.wifiChannelFilter);
        _wifiScanRunning = true;
        _lastWifiTrigMs  = nowMs;
    }
}

void SensorManager::updateBle24G(uint32_t nowMs) {
    if (!_mods.ble24gEnabled || _wifiScanRunning) return;
    if (nowMs - _lastBleScanMs < 4600) return;
    _lastBleScanMs = nowMs;

    BLEScan* pScan = BLEDevice::getScan();
    if (!pScan) return;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    BLEScanResults* pRes = pScan->start(1, false);
    if (!pRes) return;
    BLEScanResults& results = *pRes;
#else
    BLEScanResults results = pScan->start(1, false);
#endif

    int count = results.getCount();
    for (int i = 0; i < count; ++i) {
        BLEAdvertisedDevice dev = results.getDevice(i);
        int rssi = dev.getRSSI();
        if (rssi < _filt.rssiThresholdDbm) continue;

        String addr = String(dev.getAddress().toString().c_str());
        String name = dev.haveName() ? String(dev.getName().c_str()) : String("");
        char lbl[18];
        if (name.length() > 0) {
            snprintf(lbl, sizeof(lbl), "%s", name.c_str());
        } else {
            snprintf(lbl, sizeof(lbl), "BLE %s", addr.substring(9).c_str());
        }
        float distM = rssiToDistanceM(static_cast<float>(rssi), -52.0f);
        upsertSource(fnv1aHash(addr.c_str()), SignalDomain::MW_2G4, lbl, "BLE 2.4G",
                     2440.0f, false, static_cast<float>(rssi), 0.0f, distM, false, nowMs);

        if (_filt.activeDomain != SignalDomain::SUB_GHZ) {
            int bin = (fnv1aHash(addr.c_str()) % 28) + 2;
            uint8_t amp = static_cast<uint8_t>(constrain((rssi + 100) * 100 / 65, 5, 95));
            if (amp > _env.spectrumBins[bin]) _env.spectrumBins[bin] = amp;
        }
    }
    pScan->clearResults();
}

void SensorManager::updateSubGhz(uint32_t nowMs) {
    if (!_mods.subGhzEnabled || !_mods.rearCapOnline) return;
    if (nowMs - _lastSubGhzMs < 45) return;
    _lastSubGhzMs = nowMs;

    deselectAllSpi();

    float probeFreq = _filt.subGhzFreqMHz;
    if (_filt.subGhzSweepMode) {
        float offset = (static_cast<int>(_sweepIndex) - 16) * 0.10f;
        probeFreq = _filt.subGhzFreqMHz + offset;
    }

    float rssi = -110.0f;
    if (_mods.rearCap == RearCapMode::CAP_CC1101_U219 && _cc1101) {
        if (_filt.subGhzSweepMode) {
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
            snprintf(bandBuf, sizeof(bandBuf), "%.2fMHz", _filt.subGhzFreqMHz);
            float distM = rssiToDistanceM(pktRssi, -36.0f);
            upsertSource(0x58126200u + static_cast<uint32_t>(_filt.subGhzFreqMHz * 10),
                         SignalDomain::SUB_GHZ, "LoRa PKT", bandBuf,
                         _filt.subGhzFreqMHz, false, pktRssi, pktSnr, distM, false, nowMs);
            _sx1262->startReceive();
        }
        if (_filt.subGhzSweepMode) {
            _sx1262->setFrequency(probeFreq);
            _sx1262->startReceive();
        }
        rssi = _sx1262->getRSSI(false);
    }

    if (_filt.activeDomain == SignalDomain::SUB_GHZ || _filt.activeDomain == SignalDomain::ALL) {
        uint8_t binAmp = static_cast<uint8_t>(constrain(static_cast<int>((rssi + 112.0f) * 1.6f), 2, 100));
        _env.spectrumBins[_sweepIndex % 32] = binAmp;
    }
    _sweepIndex = (_sweepIndex + 1) % 32;

    if (rssi >= static_cast<float>(_filt.rssiThresholdDbm)) {
        char bandBuf[14];
        snprintf(bandBuf, sizeof(bandBuf), "%.2fMHz", probeFreq);
        const char* tag = (_mods.rearCap == RearCapMode::CAP_CC1101_U219) ? "SUBG CC1101" : "SUBG SX1262";
        float distM = rssiToDistanceM(rssi, -38.0f);
        uint32_t slotUid = 0xCC110000u + static_cast<uint32_t>(roundf(probeFreq * 4.0f));
        upsertSource(slotUid, SignalDomain::SUB_GHZ, tag, bandBuf,
                     probeFreq, false, rssi, 0.0f, distM, false, nowMs);
    }
}

void SensorManager::updateNfc13M(uint32_t nowMs) {
    if (_mods.rearCap != RearCapMode::CAP_CC1101_U219 || !_mods.nfc13mEnabled || !_mods.nfcOnline) return;
    if (nowMs - _lastNfcMs < 220) return;
    _lastNfcMs = nowMs;

    uint8_t amp = measureST25R3916Field();
    if (amp > 28) {
        float normDbm = -75.0f + (static_cast<float>(amp) / 255.0f) * 55.0f;
        float distM   = constrain(0.085f - (static_cast<float>(amp) / 255.0f) * 0.07f, 0.01f, 0.09f);
        upsertSource(0x13560001u, SignalDomain::NFC_HF, "NFC 13.56M", "13.56MHz",
                     13.56f, false, normDbm, static_cast<float>(amp), distM, true, nowMs);
    }
}

void SensorManager::updateGnssL1(uint32_t nowMs) {
    if (_mods.rearCap != RearCapMode::CAP_LORA1262_U214 || !_mods.gnssEnabled) return;

    bool gotChars = false;
    while (_extSerial.available() > 0) {
        char c = static_cast<char>(_extSerial.read());
        _gps.encode(c);
        gotChars = true;
    }
    if (gotChars && _gps.charsProcessed() > 16) {
        _mods.gnssOnline = true;
    }
    if (_mods.gnssOnline) {
        _env.gnssSats = static_cast<uint8_t>(_gps.satellites.isValid() ? _gps.satellites.value() : 0);
        _env.gnssFix  = _gps.location.isValid() && (_gps.location.age() < 4000);
        if (_env.gnssFix) {
            _env.gnssLat = _gps.location.lat();
            _env.gnssLon = _gps.location.lng();
        }
        if (_env.gnssSats > 0) {
            char lbl[18];
            snprintf(lbl, sizeof(lbl), "GNSS %u SAT", _env.gnssSats);
            float pseudoDbm = -90.0f + _env.gnssSats * 2.5f;
            upsertSource(0x15754200u, SignalDomain::GNSS_L1, lbl, "1575.4MHz",
                         1575.42f, false, pseudoDbm, static_cast<float>(_env.gnssSats),
                         _filt.radarMaxRangeM * 0.92f, false, nowMs);
        }
    }
}

void SensorManager::updateMicrowave24G(uint32_t nowMs) {
    if (!_mods.extMw24gEnabled || _mods.rearCap == RearCapMode::CAP_LORA1262_U214) return;

    // Parse HLK-LD2410 24GHz FMCW Radar standard data frame: F4 F3 F2 F1 [lenL lenH] 02 AA [state] ...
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
                    float eqDbm = -85.0f + (static_cast<float>(energy) * 0.55f);
                    upsertSource(0x24125001u, SignalDomain::MW_24G, "RADAR 24G", "24.12GHz",
                                 24125.0f, false, eqDbm, static_cast<float>(energy),
                                 distM, true, nowMs);
                }
            }
            idx = 0;
        }
    }
}

void SensorManager::updateInfraredAndUv(uint32_t nowMs) {
    if (nowMs - _lastOpticalMs < 150) return;
    _lastOpticalMs = nowMs;

    // Optional periodic 38kHz test burst on built-in G44 IR emitter
    if (_mods.irBeaconTxEnabled) {
        tone(AdvPins::IR_TX, 38000, 12);
    }

    // 1) 38 kHz Demodulated IR Receiver on Side Grove G1 (M5 Unit IR, 940 nm)
    if (_mods.extIrRxEnabled && _irIsrAttached) {
        uint32_t edges = g_irEdgeTicks;
        g_irEdgeTicks  = 0;
        if (edges >= 4) {
            _mods.extIrUnitOnline = true;
            float norm  = constrain(static_cast<float>(edges) / 60.0f, 0.1f, 1.0f);
            float distM = 4.8f * (1.05f - 0.90f * norm);
            float eqDbm = -82.0f + norm * 48.0f;
            upsertSource(0x09400038u, SignalDomain::INFRARED, "IR 38kHz", "940nm NEC",
                         940.0f, true, eqDbm, static_cast<float>(edges), distM, true, nowMs);
        }
    }

    // 2) Far-IR Thermal Presence Sensor STHS34PF80 (M5 Unit TMOS PIR @ 0x5A, 5-14 um)
    if (_mods.extIrRxEnabled && _mods.extTmosOnline) {
        uint8_t buf[2] = {0};
        if (readI2CBytes(AdvPins::I2CAddr::STHS34PF80, 0x26, buf, 2, _tmosOnWire1)) {
            int16_t presence = static_cast<int16_t>((static_cast<uint16_t>(buf[1]) << 8) | buf[0]);
            if (presence > 220) {
                float norm  = constrain(static_cast<float>(presence) / 3500.0f, 0.05f, 1.0f);
                float distM = 3.8f * (1.05f - 0.85f * sqrtf(norm));
                float eqDbm = -80.0f + norm * 42.0f;
                upsertSource(0x09405A00u, SignalDomain::INFRARED, "TERMICO IR", "9.5um FIR",
                             9500.0f, true, eqDbm, static_cast<float>(presence), distM, true, nowMs);
            }
        }
    }

    // 3) Laser IR Time-of-Flight Sensor VL53L0X (M5 Unit ToF @ 0x29, 940 nm)
    if (_mods.extIrRxEnabled && _mods.extTofOnline) {
        uint8_t rbuf[12] = {0};
        if (readI2CBytes(AdvPins::I2CAddr::VL53L0X_TOF, 0x14, rbuf, 12, _tofOnWire1)) {
            uint16_t distMm = (static_cast<uint16_t>(rbuf[10]) << 8) | rbuf[11];
            if (distMm >= 25 && distMm <= 2000) {
                float distM = static_cast<float>(distMm) * 0.001f;
                float eqDbm = constrain(-35.0f - distM * 22.0f, -85.0f, -30.0f);
                upsertSource(0x09402900u, SignalDomain::INFRARED, "LASER ToF", "940nm ToF",
                             940.0f, true, eqDbm, static_cast<float>(distMm), distM, true, nowMs);
            }
            // Re-arm next single-shot ToF measurement
            writeI2CReg(AdvPins::I2CAddr::VL53L0X_TOF, 0x00, 0x01, _tofOnWire1);
        }
    }

    // 4) Ultraviolet Sensor: Digital LTR390 (0x53) / VEML6075 (0x10) or Analog GUVA-S12SD (G1)
    if (_mods.extUvEnabled) {
        float uvi = 0.0f;
        if (_mods.extUvI2cOnline && _mods.uvModel == UvSensorModel::LTR390_I2C) {
            uint8_t d[3] = {0};
            if (readI2CBytes(AdvPins::I2CAddr::LTR390_UV, 0x10, d, 3, _uvOnWire1)) {
                uint32_t rawUv = static_cast<uint32_t>(d[0]) |
                                 (static_cast<uint32_t>(d[1]) << 8) |
                                 (static_cast<uint32_t>(d[2] & 0x0F) << 16);
                uvi = static_cast<float>(rawUv) / 230.0f;
            }
        } else if (_mods.extUvI2cOnline && _mods.uvModel == UvSensorModel::VEML6075_I2C) {
            uint8_t d[2] = {0};
            if (readI2CBytes(AdvPins::I2CAddr::VEML6075_UV, 0x07, d, 2, _uvOnWire1)) {
                uint16_t uva = static_cast<uint16_t>(d[0]) | (static_cast<uint16_t>(d[1]) << 8);
                uvi = static_cast<float>(uva) * 0.0011f;
            }
        } else if (_mods.extUvAnalogEnabled) {
            uint32_t mv = analogReadMilliVolts(AdvPins::GROVE_WHITE);
            if (mv > 65) uvi = static_cast<float>(mv - 50) * 0.01f;
        }

        _env.uvIndex = uvi;
        if (uvi >= 0.15f) {
            float distM = constrain(1.8f / sqrtf(uvi + 0.1f), 0.10f, 12.0f);
            float eqDbm = constrain(-82.0f + uvi * 7.5f, -85.0f, -25.0f);
            upsertSource(0x03400053u, SignalDomain::ULTRAVIOLET, "SORGENTE UV", "340nm UVA",
                         340.0f, true, eqDbm, uvi, distM, true, nowMs);
        }
    }
}

void SensorManager::evaluateEnvironment(uint32_t nowMs) {
    if (nowMs - _lastEnvEvalMs < 600) return;
    _lastEnvEvalMs = nowMs;

    int lvl = M5.Power.getBatteryLevel();
    _env.batteryPct = static_cast<uint8_t>(constrain(lvl, 0, 100));

    size_t mwCount = 0, subCount = 0, total = 0;
    float maxDbm = -110.0f;
    float sumFloor = 0.0f;

    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        if (!_sources[i].active) continue;
        ++total;
        if (_sources[i].strengthDbm > maxDbm) maxDbm = _sources[i].strengthDbm;
        sumFloor += _sources[i].strengthDbm;
        if (_sources[i].domain == SignalDomain::MW_2G4) ++mwCount;
        if (_sources[i].domain == SignalDomain::SUB_GHZ || _sources[i].domain == SignalDomain::MW_24G) ++subCount;
    }

    _env.noiseFloorDbm = (total > 0) ? constrain(sumFloor / static_cast<float>(total) - 12.0f, -102.0f, -55.0f)
                                     : -98.0f;

    if (_env.gnssFix || _env.uvIndex >= 2.0f) {
        _env.profile = EnvironmentProfile::OUTDOOR_SOLAR;
    } else if (subCount >= 2 && maxDbm > -65.0f) {
        _env.profile = EnvironmentProfile::INDUSTRIAL_RF;
    } else if (mwCount >= 8) {
        _env.profile = EnvironmentProfile::DENSE_OFFICE;
    } else if (total >= 1) {
        _env.profile = EnvironmentProfile::INDOOR_HOME;
    } else {
        _env.profile = EnvironmentProfile::QUIET_CHAMBER;
    }

    // Subtle Geiger/sonar acoustic click via ES8311 + NS4150B proportional to closest target distance
    if (_mods.audioClickEnabled && !_mods.scanPaused) {
        const SignalSource* top[1] = {nullptr};
        if (getFilteredSources(top, 1) > 0 && top[0]) {
            uint32_t interval = static_cast<uint32_t>(constrain(top[0]->distanceM * 140.0f, 90.0f, 1200.0f));
            if (nowMs - _lastAudioMs >= interval) {
                _lastAudioMs = nowMs;
                M5Cardputer.Speaker.tone(2400, 6);
            }
        }
    }
}

void SensorManager::pruneStaleSources(uint32_t nowMs) {
    if (nowMs - _lastPruneMs < 500) return;
    _lastPruneMs = nowMs;

    for (size_t i = 0; i < MAX_SOURCES; ++i) {
        if (!_sources[i].active) continue;
        uint32_t ttl = (_sources[i].domain == SignalDomain::MW_2G4) ? 9000 : 3500;
        if (nowMs - _sources[i].lastSeenMs > ttl) {
            _sources[i].active = false;
        }
    }

    for (int i = 0; i < 32; ++i) {
        if (_env.spectrumBins[i] > 4) _env.spectrumBins[i] -= 3;
    }
}

size_t SensorManager::getFilteredSources(const SignalSource* outList[], size_t maxCount) const {
    size_t n = 0;
    for (size_t i = 0; i < MAX_SOURCES && n < maxCount; ++i) {
        const SignalSource& s = _sources[i];
        if (!s.active) continue;
        if (!isDomainScannable(s.domain)) continue;
        if (_filt.activeDomain != SignalDomain::ALL && s.domain != _filt.activeDomain) continue;
        if (s.strengthDbm < static_cast<float>(_filt.rssiThresholdDbm)) continue;
        outList[n++] = &s;
    }
    // Insertion sort by estimated distance ascending (closest device first)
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

void SensorManager::update(uint32_t nowMs) {
    updateImuHeading(nowMs);
    if (_mods.scanPaused) {
        if (nowMs - _lastEnvEvalMs >= 1000) {
            _lastEnvEvalMs = nowMs;
            int lvl = M5.Power.getBatteryLevel();
            _env.batteryPct = static_cast<uint8_t>(constrain(lvl, 0, 100));
        }
        return;
    }
    updateWifi24G(nowMs);
    updateBle24G(nowMs);
    updateSubGhz(nowMs);
    updateNfc13M(nowMs);
    updateGnssL1(nowMs);
    updateMicrowave24G(nowMs);
    updateInfraredAndUv(nowMs);
    pruneStaleSources(nowMs);
    evaluateEnvironment(nowMs);
}
