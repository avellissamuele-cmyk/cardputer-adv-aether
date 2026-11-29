#pragma once
#include <Arduino.h>

// ============================================================================
// OFFICIAL M5STACK CARDPUTER-ADV (SKU: K132-Adv / Stamp-S3A) PINOUT REFERENCE
// Source: https://docs.m5stack.com/en/core/Cardputer-Adv
// ============================================================================

namespace AdvPins {

// --- Display ST7789V2 (1.14", 240x135) & Stamp-S3A RGB Power Switch ---
constexpr int LCD_SCK     = 36;
constexpr int LCD_MOSI    = 35;
constexpr int LCD_DC      = 34;
constexpr int LCD_CS      = 37;
constexpr int LCD_RST     = 33;
constexpr int LCD_BL      = 38; // Also gates Stamp-S3A RGB LED power supply

// --- System I2C Bus (BMI270 IMU, ES8311 Codec, TCA8418 Keyboard, Cap I2C) ---
constexpr int SYS_I2C_SDA = 8;
constexpr int SYS_I2C_SCL = 9;
constexpr int KB_INT      = 11; // TCA8418RTWR interrupt

// --- Audio ES8311 + NS4150B + MEMS Microphone ---
constexpr int I2S_SCLK    = 41;
constexpr int I2S_LRCK    = 43;
constexpr int I2S_DOUT    = 42; // DSDIN
constexpr int I2S_DIN     = 46; // ASDOUT

// --- Onboard Infrared & Battery ---
constexpr int IR_TX       = 44; // Built-in 940nm IR Emitter (TX only)
constexpr int BAT_ADC     = 10; // Battery voltage divider ADC

// --- Shared SPI Bus (microSD + Rear EXT 2.54-14P Cap-Bus) ---
constexpr int SPI_SCK_PIN  = 40;
constexpr int SPI_MOSI_PIN = 14;
constexpr int SPI_MISO_PIN = 39;
constexpr int SD_CS_PIN    = 12; // Must be pulled HIGH before Cap SPI access

// --- Host Side Grove HY2.0-4P (PORT.CUSTOM) ---
// Supports Unit IR (RX/TX), HLK-LD2410 24GHz Radar (UART), Analog UV (GUVA), or Wire1 I2C
constexpr int GROVE_YELLOW = 2;  // G2 (TX / SDA / OUT)
constexpr int GROVE_WHITE  = 1;  // G1 (RX / SCL / IN)

// --- Rear EXT 2.54-14P Expansion Bus (Cap-Bus) ---
constexpr int EXT_PIN1_G3   = 3;  // RESET (LoRa) / POWER_EN (Cap CC1101)
constexpr int EXT_PIN3_G4   = 4;  // INT: LoRa_IRQ / NFC_IRQ
constexpr int EXT_PIN5_G6   = 6;  // BUSY: LoRa_BUSY / NFC_CS
constexpr int EXT_PIN12_G13 = 13; // UART_TX: LoRa GPS_RX / CC1101_RF_SW0
constexpr int EXT_PIN13_G5  = 5;  // CS: LoRa_NSS / CC1101_CS
constexpr int EXT_PIN14_G15 = 15; // UART_RX: LoRa GPS_TX / CC1101_GDO0

// ============================================================================
// CAP CC1101 & NFC (SKU: U219) PIN MAPPING & RF SWITCH TRUTH TABLE
// Source: https://docs.m5stack.com/en/cap/Cap_CC1101
// ============================================================================
namespace CapCC1101 {
    constexpr int POWER_EN = 3;
    constexpr int RF_CS    = 5;
    constexpr int RF_GDO0  = 15;
    constexpr int RF_SW0   = 13; // RF_SW1 is driven by CC1101 internal GDO2!
    constexpr int NFC_CS   = 6;  // ST25R3916 CS (13.56 MHz)
    constexpr int NFC_IRQ  = 4;  // ST25R3916 IRQ
    // Truth Table (RF_SW0, RF_SW1 via GDO2):
    //   315 MHz     -> RF_SW0 = LOW  (0), RF_SW1 = HIGH (1)
    //   433 MHz     -> RF_SW0 = HIGH (1), RF_SW1 = LOW  (0)
    //   868/915 MHz -> RF_SW0 = HIGH (1), RF_SW1 = HIGH (1)
}

// ============================================================================
// CAP LORA-1262 & GNSS (SKU: U214) PIN MAPPING & IO EXPANDER
// Source: https://docs.m5stack.com/en/cap/Cap_LoRa-1262
// ============================================================================
namespace CapLoRa1262 {
    constexpr int LORA_NSS        = 5;
    constexpr int LORA_IRQ        = 4;
    constexpr int LORA_RST        = 3;
    constexpr int LORA_BUSY       = 6;
    constexpr int GNSS_HOST_RX    = 15; // Connected to ATGM336H GPS_TX (115200 8N1)
    constexpr int GNSS_HOST_TX    = 13; // Connected to ATGM336H GPS_RX
    constexpr uint8_t PI4IOE_ADDR = 0x43; // PI4IOE5V6408 on G8/G9; P0 = SX_ANT_SW (HIGH)
}

// ============================================================================
// COMPATIBLE EXTERNAL I2C SENSORS (Cap PORT.A G8/G9 or Side Grove G2/G1)
// ============================================================================
namespace I2CAddr {
    constexpr uint8_t PI4IOE5V6408 = 0x43; // Cap LoRa-1262 RF Antenna Switch Expander
    constexpr uint8_t LTR390_UV    = 0x53; // Digital UV (300-350nm UVA) + Ambient Light
    constexpr uint8_t VEML6075_UV  = 0x10; // Dual-band UVA (365nm) / UVB (330nm)
    constexpr uint8_t STHS34PF80   = 0x5A; // M5 Unit TMOS PIR (5-14um Far-IR Presence)
    constexpr uint8_t VL53L0X_TOF  = 0x29; // M5 Unit ToF (940nm Laser IR Distance)

    // Silicon WHO_AM_I / PART_ID verification constants to avoid false positives
    constexpr uint8_t LTR390_PART_MASK  = 0xF0;
    constexpr uint8_t LTR390_PART_VAL   = 0xB0; // Reg 0x06 = 0xB2
    constexpr uint8_t STHS34PF80_WHOAMI = 0xD3; // Reg 0x0F = 0xD3
    constexpr uint8_t VL53L0X_MODEL_ID  = 0xEE; // Reg 0xC0 = 0xEE
}

} // namespace AdvPins
