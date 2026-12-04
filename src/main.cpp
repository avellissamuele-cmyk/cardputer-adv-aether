#include <M5Cardputer.h>
#include "HardwareConfig.h"
#include "SensorManager.h"
#include "MinimalUI.h"
#include "UiTheme.h"

// ============================================================================
// AETHER // ADV v2.3 - Dual-Core Multi-Spectrum Spatial Signal Analyzer
// Board: M5Stack Cardputer-Adv (SKU: K132-Adv, Stamp-S3A / ESP32-S3FN8)
// Architecture:
//   - Core 0 (PRO_CPU): 802.11 Promiscuous+AP, NimBLE Coex, CC1101/SX1262, NFC,
//                       GNSS, Unit IR U002 Decoder + RMT TX, Grove/I2C, MEMS Mic,
//                       microSD Batched Logger & CRC32 NVS Config Store
//   - Core 1 (APP_CPU): Adaptive 30/10 FPS Double-Buffered UI, Source Inspector,
//                       Non-Blocking 110 Hz 3D BMI270 IMU & Auto-Dim Power Mgmt
// ============================================================================

static SensorManager g_sensors;
static MinimalUI     g_ui(g_sensors);
static uint32_t      g_lastFrameMs = 0;

void setup() {
    auto cfg = M5.config();
    cfg.serial_baudrate = 115200;
    cfg.internal_imu    = true; // Onboard BMI270 6-axis IMU (SDA=G8, SCL=G9)
    cfg.internal_spk    = true; // Onboard ES8311 + NS4150B speaker
    cfg.internal_mic    = true; // Onboard ES8311 + analog MEMS microphone (ASDOUT=G46)

    // Initialize Cardputer-Adv + TCA8418RTWR 56-key matrix controller
    M5Cardputer.begin(cfg, true);
    M5Cardputer.Speaker.setVolume(64);

    // Hardware POST splash while calibrating BMI270 bias & probing Caps/Grove/U002/SD
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.fillScreen(UiTheme::kBgCanvas);
    M5Cardputer.Display.drawFastHLine(20, 58, 200, UiTheme::kBorderSplash);
    M5Cardputer.Display.setTextColor(UiTheme::kCyan);
    M5Cardputer.Display.setTextSize(1);
    M5Cardputer.Display.setCursor(46, 44);
    M5Cardputer.Display.print("A E T H E R  //  A D V  v2.3");
    M5Cardputer.Display.setTextColor(UiTheme::kTextMuted);
    M5Cardputer.Display.setCursor(24, 68);
    M5Cardputer.Display.print("Taratura IMU, U002, NFC e SD...");

    // Load NVS prefs, calibrate IMU, probe Caps/sensors, auto-tare NFC, and launch Core 0 RF worker
    g_sensors.begin();

    // Initialize UI sprite, apply persisted LCD brightness & display startup hardware summary
    g_ui.begin();
    g_ui.showBootSummary(1350);
}

void loop() {
    // Serialize TCA8418 keyboard I2C reads on Core 1 with Core 0 In_I2C sensors
    g_sensors.lockInI2C();
    M5Cardputer.update();
    g_sensors.unlockInI2C();

    uint32_t nowMs = millis();

    // Instant non-blocking keyboard command handling + 110 Hz 3D tilt-compensated IMU
    g_ui.handleKeyboard(nowMs);
    g_sensors.updateCore1(nowMs);

    // Adaptive ST7789V2 rendering: 30 FPS active, 10 FPS paused/dimmed, 0 LCD SPI in Blackout ('K')
    uint32_t frameIntervalMs = g_ui.targetFrameIntervalMs();
    if (nowMs - g_lastFrameMs >= frameIntervalMs) {
        g_lastFrameMs = nowMs;
        g_ui.render(nowMs);
    }

    delay(g_ui.isBlackoutSleeping() ? 12 : 1);
}
