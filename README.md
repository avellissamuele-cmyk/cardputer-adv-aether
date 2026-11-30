# AETHER // ADV v2.1 — Analizzatore Spaziale Multi-Spettro Dual-Core per M5Stack Cardputer-Adv

Firmware professionale scritto in C++17 (PlatformIO / Arduino + ESP-IDF + FreeRTOS) per **M5Stack Cardputer-Adv (`SKU: K132-Adv`, modulo `Stamp-S3A` / `ESP32-S3FN8`)**, progettato sulla documentazione ufficiale M5Stack per rilevare ogni segnale accessibile ai sensori integrati ed esterni (**Radio NFC 13.56 MHz, Sub-GHz 300–928 MHz, Satelliti GNSS L1, Microonde 2.4 GHz Sniffer 802.11 + BLE 5.0 NimBLE, Radar 24 GHz, Infrarosso / Laser ToF / Termico, Ultravioletto, Audio & Ultrasuoni MEMS**).

---

## 1. Architettura Dual-Core (`Core 0` RF/Sensori + `Core 1` UI 30 FPS & IMU 3D)

- **`Core 0 (PRO_CPU)` — Acquisizione Continua Multi-Spettro (`AetherRF_C0`)**:
  - **Sniffer 802.11 Promiscuo (`esp_wifi_set_promiscuous`) + Channel Hopping Rapido (`65 ms`) / Lock Canale**: rileva non solo gli Access Point (visibili e con SSID nascosto), ma anche **smartphone (Probe Request / STA)**, **dispositivi IoT nascosti**, **flussi video Wi-Fi ad alto bitrate**, **droni / OpenDroneID / FPV** ed **ESP-NOW**, aggiornando l'RSSI decine di volte al secondo e misurando il `noise_floor` hardware dell'ESP32-S3.
  - **BLE 5.0 Asincrono Continuo (`NimBLE-Arduino`)**: scansione non bloccante a zero accumulo RAM con riconoscimento di periferiche BLE, smartphone, **AirTag / FindMy**, AirPods, Eddystone, Tile, Microsoft e Samsung.
  - **Bus SPI / UART / I2C Isolati**:
    - `M5.In_I2C` (`I2C_NUM_1`, `G8/G9`) protetto da mutex ricorsivo FreeRTOS condiviso in sicurezza tra `TCA8418RTWR` (tastiera), `BMI270` (IMU), `ES8311` (codec audio) e `PORT.A`.
    - `M5.Ex_I2C` (`I2C_NUM_0`, `G2/G1`) dedicato ai sensori Grove laterali senza alcuna collisione con `I2C_NUM_1`.
- **`Core 1 (APP_CPU)` — Rendering 30 FPS Costanti, Tastiera Istantanea e IMU 3D a 110 Hz**:
  - **Bussola Giroscopica 3D Compensata in Inclinazione (`BMI270`)**: stima automatica del bias a riposo all'avvio e sul tasto **`Z`**, con proiezione del vettore velocità angolare $\vec{\omega} - \vec{b}$ sul vettore gravità $\hat{u}_{\text{up}}$ letto dall'accelerometro, precisa a qualsiasi inclinazione della mano (`0°–90°`).
  - **Baricentro del Lobo di Radiazione a 16 Settori (`22.5°`)**: suddivide i `360°` in 16 settori angolari pesati in potenza lineare sul lobo principale (`-15 dB`) per abbattere i falsi picchi da multipath indoor e visualizzare il lobo direttamente sulla mappa radar.
  - **Squelch Automatico (`NoiseFloor + ΔdB`)** e **Auto-Taratura Antenna NFC `ST25R3916`** all'avvio.

---

## 2. Sensori Integrati, Moduli Cap Ufficiali e Unità Grove Supportate

| Dominio | Hardware / Pin Ufficiali `Cardputer-Adv` | Segnali Rilevati |
|---|---|---|
| **`2.4G` Microonde S-Band** | `ESP32-S3FN8` (`esp_wifi_set_promiscuous` + `NimBLE`) | AP, Hidden SSID, Smartphone, IoT, Stream Video, Droni, ESP-NOW, BLE 5.0, AirTag |
| **`ACUST` Audio / Ultrasuoni** | `ES8311` + Microfono MEMS integrato (`G41/G43/G46`, `44.1 kHz`) | Sorgenti acustiche continue e portanti ultrasoniche (`15.5–21 kHz`) |
| **`SUBG` Sub-1 GHz** | `Cap CC1101 (U219)` (`315/433.92/868.35/915 MHz`, Dual-SP3T `G13+GDO2`) o `Cap LoRa-1262 (U214)` (`SX1262` + `PI4IOE5V6408 @ 0x43`) | Radiocomandi OOK/FSK, sensori ISM, pacchetti LoRa/Meshtastic e spettro a 32 canali |
| **`NFC` 13.56 MHz HF** | `Cap CC1101 (U219)` `ST25R3916` (`CS=G6, IRQ=G4`, SPI Mode 1) | Tag passivi NFC/RFID (detuning bobina auto-tarata al boot) e lettori attivi 13.56 MHz |
| **`GNSS` 1575.42 MHz L1** | `Cap LoRa-1262 (U214)` `ATGM336H-6N` (`UART1 115200`, `G15/G13`) | Satelliti GPS/BDS/GLONASS/Galileo in vista (`$xxGSV`) e fix 3D |
| **`24G` Microonde K-Band** | Grove `HLK-LD2410` (`UART1 256000`, `G1/G2`) | Bersagli radar FMCW statici/in movimento con distanza metrica in cm |
| **`IR` Infrarosso / ToF** | `Unit IR` (`G1` 38 kHz), `VL53L0X` (`0x29` ToF), `STHS34PF80` (`0x5A` TMOS) + `G44` TX | Telecomandi 940 nm, distanza laser ToF, presenza termica `5–14 µm` |
| **`UV` Ultravioletto** | `LTR390` (`0x53`), `VEML6075` (`0x10`) o `GUVA-S12SD` (`G1`) | Emissioni UVA/UVB artificiali e irradianza solare |

---

## 3. Guida Rapida ai Comandi (Premi `H` sul Cardputer-Adv)

| Tasto | Funzione |
|---|---|
| `H` / `?` | Apre o chiude la **Guida Completa ai Comandi** scorrevole |
| `TAB` oppure `1` `2` `3` `4` | Naviga tra **`1:RADAR`**, **`2:SPETTRO`**, **`3:MODULI`**, **`4:LISTA`** |
| `B` oppure tasto fisico `G0` | Cicla il filtro tra le sole bande fisicamente attive/rilevate |
| `` ` `` (`ESC`) | Ripristina il filtro su **`TUTTE`** le bande attive (o chiude la guida) |
| `Q` | Attiva/disattiva lo **Squelch Automatico (`NoiseFloor + ΔdB`)** vs soglia manuale |
| `W` | Cambia modalità Wi-Fi 2.4 GHz: **`SNIFF+AP`** → **`SNIFFER`** → **`SOLO AP`** |
| `P` | Cicla i preset Sub-GHz (`315` / `433.92` / `868.35` / `915 MHz`) |
| `,` `/` (anche tenuti premuti) | Canale Wi-Fi (`HOP` / `LOCK CH`), sintonia fine RF o regolazione parametri |
| `;` `.` (anche tenuti premuti) | Scorre sorgenti, parametri spettro o moduli hardware |
| `INVIO` / `SPAZIO` | Zoom Radar (`1`), Toggle Auto-Squelch/Sweep (`2`), ON/OFF Modulo (`3`), Vai al Radar (`4`) |
| `R` | Scala distanza radar (`2m` / `5m` / `15m` / `50m`) |
| `S` | Pausa / Riprendi acquisizione in tempo reale |
| `Z` | Azzera bussola (`0°`) **e ricalibra il bias 3D del giroscopio `BMI270`** |
| `M` | Attiva/disattiva click acustico Geiger/Sonar su speaker `ES8311` |
| `A` | Riesegue il rilevamento automatico di Cap/sensori e **auto-tara l'antenna NFC** |
| `C` / `BACKSPACE` | Pulisce la lista sorgenti e azzera i picchi dello spettro |

---

## 4. Compilazione PlatformIO

```bash
pio run
```
Genera automaticamente in `dist/`:
- `dist/AETHER_ADV_SD.bin` — pronto per **M5Launcher** su scheda microSD (FAT32).
- `dist/AETHER_ADV_Merged_0x0.bin` — immagine completa `0x0` per flash diretto o M5Burner.
