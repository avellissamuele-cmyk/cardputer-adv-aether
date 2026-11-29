#include <M5Cardputer.h>
#include "HardwareConfig.h"
#include "SensorManager.h"
#include "MinimalUI.h"

// ============================================================================
// AETHER // ADV — Professional Multi-Spectrum Spatial Signal Analyzer
// Board: M5Stack Cardputer-Adv (SKU: K132-Adv, Stamp-S3A / ESP32-S3FN8)
// ============================================================================

static SensorManager g_sensors;
static MinimalUI     g_ui(g_sensors);
static uint32_t      g_lastFrameMs = 0;

void setup() {
    auto cfg = M5.config();
    cfg.serial_baudrate = 115200;
    cfg.internal_imu    = true; // Enable onboard BMI270 (SDA=G8, SCL=G9)
    cfg.internal_spk    = true; // Enable onboard ES8311 + NS4150B speaker
    cfg.internal_mic    = false;

    // Initialize Cardputer-Adv + TCA8418RTWR 56-key keyboard
    M5Cardputer.begin(cfg, true);
    M5Cardputer.Speaker.setVolume(64);

    // Clean hardware POST splash while probing Rear Caps & Grove/I2C buses
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.fillScreen(M5Cardputer.Display.color565(8, 10, 15));
    M5Cardputer.Display.drawFastHLine(24, 58, 192, M5Cardputer.Display.color565(36, 52, 74));
    M5Cardputer.Display.setTextColor(M5Cardputer.Display.color565(56, 189, 248));
    M5Cardputer.Display.setTextSize(1);
    M5Cardputer.Display.setCursor(54, 44);
    M5Cardputer.Display.print("A E T H E R  //  A D V");
    M5Cardputer.Display.setTextColor(M5Cardputer.Display.color565(148, 163, 184));
    M5Cardputer.Display.setCursor(36, 68);
    M5Cardputer.Display.print("Rilevamento Cap e sensori...");

    // Probe connected Caps & external sensors and auto-configure scannable bands
    g_sensors.begin();

    // Initialize double-buffered UI & show startup hardware diagnostic summary
    g_ui.begin();
    g_ui.showBootSummary(1400);
}

void loop() {
    M5Cardputer.update();
    uint32_t nowMs = millis();

    g_ui.handleKeyboard();
    g_sensors.update(nowMs);

    // Smooth ~30 FPS double-buffered ST7789V2 refresh
    if (nowMs - g_lastFrameMs >= 33) {
        g_lastFrameMs = nowMs;
        g_ui.render(nowMs);
    }

    delay(2);
}
