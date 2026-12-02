# AETHER // ADV v2.2 — Analizzatore Spaziale Multi-Spettro Dual-Core per M5Stack Cardputer-Adv

Firmware professionale scritto in C++17 (PlatformIO / Arduino + ESP-IDF + FreeRTOS) per **M5Stack Cardputer-Adv (`SKU: K132-Adv`, modulo `Stamp-S3A` / `ESP32-S3FN8`)**, progettato sulla documentazione ufficiale M5Stack per rilevare ogni segnale accessibile ai sensori integrati ed esterni (**Radio NFC 13.56 MHz, Sub-GHz 300–928 MHz, Satelliti GNSS L1, Microonde 2.4 GHz Sniffer 802.11 + BLE 5.0 NimBLE, Radar 24 GHz, Infrarosso / Laser ToF / Termico, Ultravioletto, Audio & Ultrasuoni MEMS**).

---

## 1. Architettura Dual-Core (`Core 0` RF/Sensori + `Core 1` UI 30 FPS & IMU 3D)

- **`Core 0 (PRO_CPU)` — Acquisizione Continua Multi-Spettro (`AetherRF_C0`)**:
  - **Sniffer 802.11 Promiscuo (`esp_wifi_set_promiscuous`) + Channel Hopping Rapido (`65 ms`) / Lock Canale**: rileva Access Point visibili e nascosti, **smartphone (`Probe Request` / `STA`)**, **dispositivi IoT**, **flussi video Wi-Fi ad alto bitrate**, **droni / OpenDroneID / FPV** ed **ESP-NOW**, calcolando throughput live (`B/s` – `KB/s`), conteggio pacchetti e `noise_floor` hardware dell'ESP32-S3.
  - **BLE 5.0 Asincrono Continuo (`NimBLE-Arduino`)**: scansione passiva/attiva non bloccante con riconoscimento di periferiche BLE, smartphone, **AirTag / Apple FindMy**, AirPods, Eddystone, Tile, Microsoft e Samsung.
  - **Bus SPI / UART / I2C Isolati**:
    - `M5.In_I2C` (`I2C_NUM_1`, `G8/G9`) protetto da mutex ricorsivo FreeRTOS condiviso in sicurezza tra `TCA8418RTWR` (tastiera), `BMI270` (IMU), `ES8311` (codec audio) e `PORT.A`.
    - `M5.Ex_I2C` (`I2C_NUM_0`, `G2/G1`) dedicato ai sensori Grove laterali senza alcuna collisione con `I2C_NUM_1`.
- **`Core 1 (APP_CPU)` — Rendering 30 FPS Costanti, Ispettore Sorgenti e IMU 3D a 110 Hz**:
  - **Bussola Giroscopica 3D Compensata in Inclinazione (`BMI270`)**: stima automatica del bias a riposo all'avvio e sul tasto **`Z`**, con proiezione del vettore velocità angolare $\vec{\omega} - \vec{b}$ sul vettore gravità $\hat{u}_{\text{up}}$ letto dall'accelerometro, precisa a qualsiasi inclinazione della mano (`0°–90°`).
  - **Baricentro del Lobo di Radiazione a 16 Settori (`22.5°`)**: suddivide i `360°` in 16 settori angolari pesati in potenza lineare sul lobo principale (`-15 dB`) per abbattere i falsi picchi da multipath indoor.
  - **Squelch Automatico (`NoiseFloor + ΔdB`)** e **Auto-Taratura Antenna NFC `ST25R3916`** all'avvio.

---

## 2. Scheda Dedicata Sorgente (`INVIO`) & Target Lock Homing (`L`)

Selezionando una sorgente con `;` / `.` in **`1:RADAR`** o **`4:LISTA`** e premendo **`INVIO`**, si apre a tutto schermo l'**Ispettore Sorgente (`SOURCE_DETAIL`)**, diviso in 3 sotto-pagine navigabili con `,` / `/` (mentre `;` / `.` scorre tra le sorgenti senza chiudere la scheda, ed `ESC` / `BACKSPACE` riporta alla vista di provenienza):

1. **`1:IDENTITA` (Identità & RF)**: nome completo, indirizzo MAC completo (`AA:BB:CC:DD:EE:FF`) o UID sensore, dominio e protocollo/sottotipo (`802.11 Beacon`, `Hidden AP`, `Probe Req`, `STA Data`, `ESP-NOW`, `Wi-Fi Video`, `Drone OUI`, `BLE 5.0 Adv`, `Apple FindMy`, `CC1101 OOK/FSK`, `SX1262 LoRa`, `NFC Passive/Reader`, `NMEA L1`, `FMCW 24GHz`, `IR 38kHz`, `Laser ToF`, `Thermal FIR`, `UVA/UVB`, `MEMS Audio/Ultras.`), frequenza/canale/lunghezza d'onda, conteggio pacchetti, bitrate live, durata tracciamento e stato `LIVE`.
2. **`2:POTENZA` (Potenza & Trend)**: potenza attuale in grande, picco massimo (`Max`), minimo (`Min`), margine sopra il rumore di fondo (`SNR +XdB`), soglia Squelch attiva, verdetto dinamico (`AVVICIN.+` / `ALLONT.-` / `STABILE`) e **sparkline storica a 24 colonne**.
3. **`3:SPAZIO` (Spazio & Lobo)**: distanza stimata in evidenza, direzione relativa (`FRONTE`, `SX`, `DX`, `RETRO`), azimut assoluto (`0–359°`), bussola + inclinazione 3D, confidenza del lobo (`%` e settori visitati su 16) e **grafico polare ingrandito a 16 settori**.
- **Target Lock / Homing (`L`)**: fissa l'inseguimento direzionale e il **Sonar/Geiger acustico (`2.8 kHz` su `ES8311`)** esclusivamente sulla sorgente bloccata (indicatore oro `LOCK` nella barra superiore), anche in presenza di altri emettitori più vicini.

---

## 3. Sensori Integrati, Moduli Cap Ufficiali e Unità Grove Supportate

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

## 4. Manuale Integrato a 5 Capitoli (`H`) e Comandi Rapidi

Premendo **`H`** (o **`?`**) da qualsiasi schermata si apre il **Manuale Operativo Integrato**, suddiviso in **5 capitoli** navigabili orizzontalmente con `,` / `/` (o tasti `1`–`5`) e scorrevoli verticalmente con `;` / `.`:
- **Cap. 1 `COMANDI`** · **Cap. 2 `ISPETTORE`** · **Cap. 3 `RF & FILTRI`** · **Cap. 4 `MODULI & CAP`** · **Cap. 5 `GLOSSARIO`**.

| Tasto | Funzione |
|---|---|
| `H` / `?` | Apre/chiude il **Manuale Operativo a 5 Capitoli** (`, /` capitoli, `; .` scorri) |
| `TAB` oppure `1` `2` `3` `4` | Naviga tra **`1:RADAR`**, **`2:SPETTRO`**, **`3:MODULI`**, **`4:LISTA`** |
| `;` `.` + `INVIO` | Seleziona una sorgente e apre la **Scheda Dedicata Sorgente** (`1:RADAR` e `4:LISTA`) |
| `L` | Attiva/disattiva il **Target Lock / Homing** (Radar + Sonar dedicati sulla sorgente) |
| `B` oppure tasto fisico `G0` | Cicla il filtro tra le sole bande fisicamente attive/rilevate |
| `` ` `` (`ESC`) / `BACKSPACE` | Chiude la Scheda Sorgente / Manuale, oppure ripristina il filtro su **`TUTTE`** |
| `Q` | Attiva/disattiva lo **Squelch Automatico (`NoiseFloor + ΔdB`)** vs soglia manuale |
| `W` | Cambia modalità Wi-Fi 2.4 GHz: **`SNIFF+AP`** → **`SNIFFER`** → **`SOLO AP`** |
| `P` | Cicla i preset Sub-GHz (`315` / `433.92` / `868.35` / `915 MHz`) |
| `,` `/` (anche tenuti premuti) | Sotto-pagine Ispettore/Manuale, canale Wi-Fi (`HOP`/`LOCK`), sintonia RF o parametri |
| `R` | Scala distanza radar (`2m` / `5m` / `15m` / `50m`) |
| `S` | Pausa / Riprendi acquisizione in tempo reale |
| `Z` | Azzera bussola (`0°`) **e ricalibra il bias 3D del giroscopio `BMI270`** |
| `M` | Attiva/disattiva click acustico Geiger/Sonar su speaker `ES8311` |
| `A` | Riesegue il rilevamento automatico di Cap/sensori e **auto-tara l'antenna NFC** |
| `C` | Pulisce la lista sorgenti, sblocca eventuale Lock e azzera i picchi dello spettro |

---

## 5. Compilazione PlatformIO

```bash
pio run
```
Genera automaticamente in `dist/`:
- `dist/AETHER_ADV_SD.bin` — pronto per **M5Launcher** su scheda microSD (FAT32).
- `dist/AETHER_ADV_Merged_0x0.bin` — immagine completa `0x0` per flash diretto o M5Burner.
