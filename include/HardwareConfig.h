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

// --- System I2C Bus (M5.In_I2C on ESP32-S3 I2C_NUM_1: BMI270, ES8311, TCA8418, Cap PORT.A) ---
// IMPORTANT: Never call Arduino Wire1.begin()/end() - Wire1 uses I2C_NUM_1 and would shut down
// M5.In_I2C, disabling the TCA8418RTWR keyboard! Use M5.Ex_I2C (I2C_NUM_0) for Grove G2/G1.
constexpr int SYS_I2C_SDA = 8;
constexpr int SYS_I2C_SCL = 9;
constexpr int KB_INT      = 11; // TCA8418RTWR active-low open-drain interrupt
constexpr int BTN_G0      = 0;  // Top-side G0 hardware button (M5Cardputer.BtnA)

// --- Audio ES8311 Codec + NS4150B Amp + Integrated Analog MEMS Microphone ---
constexpr int I2S_SCLK    = 41;
constexpr int I2S_LRCK    = 43;
constexpr int I2S_DOUT    = 42; // DSDIN (Speaker DAC)
constexpr int I2S_DIN     = 46; // ASDOUT (MEMS Microphone ADC)

// --- Onboard Infrared & Battery ---
constexpr int IR_TX       = 44; // Built-in 940nm IR Emitter (TX only)
constexpr int BAT_ADC     = 10; // Battery voltage divider ADC

// --- Shared SPI Bus (microSD + Rear EXT 2.54-14P Cap-Bus) ---
// IMPORTANT: SD_CS_PIN (G12), RF_CS/LORA_NSS (G5), and NFC_CS (G6) share SCK/MISO/MOSI.
// All inactive CS lines MUST be driven HIGH before any SPI or SD transaction.
constexpr int SPI_SCK_PIN  = 40;
constexpr int SPI_MOSI_PIN = 14;
constexpr int SPI_MISO_PIN = 39;
constexpr int SD_CS_PIN    = 12;

inline void deselectAllSharedSpiCs() {
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);
    pinMode(5, OUTPUT); // EXT_PIN13_G5: CC1101_CS / LORA_NSS
    digitalWrite(5, HIGH);
    pinMode(6, OUTPUT); // EXT_PIN5_G6:  ST25R3916 NFC_CS / LORA_BUSY
    digitalWrite(6, HIGH);
}

// --- Host Side Grove HY2.0-4P (PORT.CUSTOM) & M5Stack Unit IR (SKU: U002, 940nm) ---
// Supports M5Stack Unit IR SKU:U002 (G2 = 940nm TX LED, G1 = 38kHz active-low IRM-3638T RX),
// M5.Ex_I2C (I2C_NUM_0: SDA=G2, SCL=G1), HLK-LD2410 24GHz Radar (UART1), or GUVA-S12SD (G1).
constexpr int GROVE_YELLOW   = 2; // G2: Unit IR U002 TX (940nm) / Ex_I2C SDA / UART TX
constexpr int GROVE_WHITE    = 1; // G1: Unit IR U002 RX (38kHz) / Ex_I2C SCL / UART RX
constexpr int U002_IR_TX_PIN = GROVE_YELLOW;
constexpr int U002_IR_RX_PIN = GROVE_WHITE;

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
// INTEGRATED & EXTERNAL I2C ADDRESSES + SILICON ID CONSTANTS
// ============================================================================
namespace I2CAddr {
    // Integrated on M5.In_I2C (G8/G9)
    constexpr uint8_t ES8311_CODEC = 0x18; // Audio Codec (Mic ADC + Speaker DAC)
    constexpr uint8_t TCA8418_KB   = 0x34; // 56-Key Matrix Controller
    constexpr uint8_t BMI270_IMU   = 0x68; // 6-Axis Gyroscope + Accelerometer

    // TCA8418 registers used only for stuck-IRQ safety recovery
    constexpr uint8_t TCA_REG_INT_STAT   = 0x02;
    constexpr uint8_t TCA_REG_KEY_LCK_EC = 0x03;
    constexpr uint8_t TCA_REG_KEY_EV_A   = 0x04;

    // Compatible Cap & External I2C Sensors (Cap PORT.A G8/G9 or Side Grove Ex_I2C G2/G1)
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
