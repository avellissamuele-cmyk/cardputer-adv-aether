# AETHER // ADV v2.3 — Analizzatore Spaziale Multi-Spettro Dual-Core per M5Stack Cardputer-Adv

Firmware professionale scritto in C++17 (PlatformIO / Arduino + ESP-IDF + FreeRTOS) per **M5Stack Cardputer-Adv (`SKU: K132-Adv`, modulo `Stamp-S3A` / `ESP32-S3FN8`)**, progettato sulla documentazione ufficiale M5Stack per rilevare, analizzare e archiviare su microSD ogni segnale accessibile ai sensori integrati ed esterni (**Radio NFC 13.56 MHz, Sub-GHz 300–928 MHz, Satelliti GNSS L1, Microonde 2.4 GHz Sniffer 802.11 + BLE 5.0 NimBLE, Radar 24 GHz, Infrarosso `Unit IR SKU:U002` 940 nm / Laser ToF / Termico, Ultravioletto, Audio & Ultrasuoni MEMS**).

---

## 1. Architettura Dual-Core (`Core 0` RF/Sensori/SD + `Core 1` UI 30 FPS & IMU 3D)

- **`Core 0 (PRO_CPU)` — Acquisizione Continua Multi-Spettro & Data Logger SD (`AetherRF_C0`)**:
  - **Sniffer 802.11 Promiscuo + Scansione AP Immediata + Coesistenza NimBLE (`esp_coex_preference_set`)**: mantiene sempre attivo il driver `WIFI_STA` in sola RAM (`WiFi.disconnect(false, false)` + `esp_wifi_start()`), esegue subito all'avvio una scansione rapida degli Access Point (visibili e nascosti) e riattiva istantaneamente lo sniffer promiscuo con channel-hopping rapido (`65 ms`) per rilevare **smartphone (`Probe Request` / `STA`), dispositivi IoT, flussi video Wi-Fi, droni ed ESP-NOW** con filtro sicuro del `noise_floor` ESP32-S3.
  - **Decodificatore Infrarosso in Microsecondi per `M5Stack Unit IR (SKU: U002, 940 nm)`**: gestione nativa su porta Grove `HY2.0-4P` (`G1` Bianco = ricevitore 38 kHz `IRM-3638T` attivo-basso in `INPUT_PULLUP`; `G2` Giallo = emettitore LED 940 nm), auto-test ottico al boot e decodifica hardware real-time di **NEC, NEC-Ext, NEC Repeat, Samsung 32-bit, Sony SIRC (12/15/20-bit), Philips RC5** e fallback **`RAW 38kHz`**, oltre a test Beacon 38 kHz simultaneo su `G44` + `G2`.
  - **Data Logger Automatico su microSD (`SdLogger`, SPI condiviso `G40/G39/G14`, `CS=G12`)**: arbitraggio rigoroso dei Chip Select (`G12` SD, `G5` CC1101/SX1262, `G6` ST25R3916) con rilascio MISO dopo ogni scrittura.
- **`Core 1 (APP_CPU)` — Rendering 30 FPS Costanti, Ispettore Sorgenti e IMU 3D a 110 Hz**:
  - **Bussola Giroscopica 3D Compensata in Inclinazione (`BMI270`)**: taratura automatica del bias all'avvio e sul tasto **`Z`**, con proiezione del vettore giroscopico sul vettore gravità (`0°–90°`).
  - **Baricentro del Lobo di Radiazione a 16 Settori (`22.5°`)**, **Squelch Automatico (`NoiseFloor + ΔdB`)** e **Auto-Taratura Antenna NFC `ST25R3916`**.

---

## 2. Salvataggio Automatico e Manuale su Scheda microSD (`/AETHER_LOGS/`)

All'avvio (e premendo `A`), se è inserita una scheda microSD (FAT32), il firmware crea automaticamente `/AETHER_LOGS/` con numerazione progressiva delle sessioni (`SESS_0001`, `SESS_0002`, ..., includendo la data UTC reale nel nome e nelle righe quando il fix GNSS `ATGM336H` è presente):

1. **`SESS_XXXX_TIMELINE.csv` — Registro Storico Cronologico**:
   - Aggiornato automaticamente ogni **12 secondi** (`PERIODIC`) e istantaneamente sugli eventi chiave (`NEW_SRC` nuova sorgente scoperta, `IR_CODE` nuovo comando infrarosso `U002` decodificato, `LOCK_ON`/`LOCK_OFF` Target Lock, `MANUAL_DUMP` salvataggio manuale `D`).
   - Colonne ordinate: `SessionTime, UTC_GNSS, Evento, Dominio, Nome, ID_MAC_Codice, Protocollo, Banda_Freq, RSSI_dBm, Picco_dBm, Min_dBm, SNR_dB, Distanza_m, Azimut_deg, ConfidenzaLobo_pct, Pacchetti, ByteRate_Bs, Ambiente, Lat, Lon`.
2. **`SESS_XXXX_SUMMARY.txt` & `SESS_XXXX_SUMMARY.csv` — Catalogo Unico & Report Leggibile**:
   - Conserva fino a **96 sorgenti uniche per sessione** (anche dopo che sono uscite dall'orizzonte visivo live, contrassegnandole come `[ATTIVA]` o `[SCADUTA]` così nessuna rilevazione del sopralluogo va persa).
   - Aggiornato in automatico ogni **24 secondi** e forzabile in qualsiasi istante premendo il tasto **`D`** (con conferma visiva su schermo).
3. **Export Automatico GIS & Wardriving (`WIGLE.csv` + `MAP.geojson` + `MAP.kml`) con `Cap LoRa-1262 + GNSS (U214)`**:
   - Quando è attivo il modulo posteriore **`Cap LoRa-1262 + GNSS (SKU: U214)`** e viene acquisito il fix satellitare, il logger genera e aggiorna automaticamente:
     - **`SESS_XXXX_WIGLE.csv`**: formato ufficiale **`WigleWifi-1.4`** per Access Point 802.11 (`AuthMode` reale WPA2/WPA3/WPA/WEP/Open) e beacon BLE 5.0 con latitudine, longitudine, altitudine e accuratezza HDOP.
     - **`SESS_XXXX_MAP.geojson`** (`RFC 7946`) e **`SESS_XXXX_MAP.kml`** (`OGC KML 2.2`): traccia del percorso GNSS (`LineString`) + segnaposto colorati per dominio ancorati alle coordinate di **massima potenza ricevuta (punto di massimo avvicinamento)**, apribili direttamente in Google Earth, QGIS o `geojson.io`.

---

## 3. Scheda Dedicata Sorgente (`INVIO`) & Target Lock Homing (`L`)

Selezionando una sorgente con `;` / `.` in **`1:RADAR`** o **`4:LISTA`** e premendo **`INVIO`**, si apre l'**Ispettore Sorgente (`SOURCE_DETAIL`)** a 3 sotto-pagine (`, /` cambia sotto-pagina, `; .` cambia sorgente live, `L` attiva/disattiva Target Lock/Sonar `2.8 kHz`, `D` salva subito su SD, `ESC`/`BACKSPACE` chiude):
- **`1:IDENTITA`**: nome completo, MAC completo o **codice IR esadecimale `U002`** (es. `NEC A:0x04 C:0x08`, `SIRC12 A:01 C:0x15`, `RC5 A:0x00 C:0x0C`), dominio + protocollo, frequenza/lunghezza d'onda, pacchetti, bitrate, durata e badge `LIVE`.
- **`2:POTENZA`**: RSSI attuale grande, `Max`, `Min`, `SNR`, soglia Squelch, trend (`AVVICIN.+` / `ALLONT.-` / `STABILE`) e **sparkline storica a 24 colonne**.
- **`3:SPAZIO`**: distanza, direzione relativa (`FRONTE`, `SX`, `DX`, `RETRO`), azimut `0–359°`, inclinazione 3D, confidenza lobo e **grafico polare a 16 settori**.

---

## 4. Sensori Integrati, Moduli Cap e Unità Esterna `U002`

| Dominio | Hardware / Pin Ufficiali `Cardputer-Adv` | Segnali Rilevati |
|---|---|---|
| **`2.4G` Microonde S-Band** | `ESP32-S3FN8` (`esp_wifi_set_promiscuous` + `WiFi.scanNetworks` + `NimBLE`) | AP, Hidden SSID, Smartphone, IoT, Stream Video, Droni, ESP-NOW, BLE 5.0, AirTag |
| **`IR` Infrarosso 940 nm** | **`M5Stack Unit IR (SKU: U002)`** su Grove (`G1` RX 38 kHz, `G2` TX 940 nm), `VL53L0X` (`0x29`), `STHS34PF80` (`0x5A`) + `G44` TX | Telecomandi consumer (**NEC, NEC-Ext, Samsung, Sony SIRC, RC5**, `RAW 38kHz`), Laser ToF, Termico FIR |
| **`ACUST` Audio / Ultrasuoni** | `ES8311` + Microfono MEMS integrato (`G41/G43/G46`, `44.1 kHz`) | Sorgenti acustiche continue e portanti ultrasoniche (`15.5–21 kHz`) |
| **`SUBG` Sub-1 GHz** | `Cap CC1101 (U219)` (`315/433.92/868.35/915 MHz`, Dual-SP3T) o `Cap LoRa-1262 (U214)` (`SX1262` + `0x43`) | Radiocomandi OOK/FSK, sensori ISM, pacchetti LoRa/Meshtastic e spettro a 32 canali |
| **`NFC` 13.56 MHz HF** | `Cap CC1101 (U219)` `ST25R3916` (`CS=G6, IRQ=G4`, SPI Mode 1) | Tag passivi NFC/RFID (auto-tara bobina al boot) e lettori attivi 13.56 MHz |
| **`GNSS` 1575.42 MHz L1** | `Cap LoRa-1262 (U214)` `ATGM336H-6N` (`UART1 115200`, `G15/G13`) | Satelliti GPS/BDS/GLONASS/Galileo in vista (`$xxGSV`), fix 3D e timestamp UTC per i log SD |
| **`24G` Microonde K-Band** | Grove `HLK-LD2410` (`UART1 256000`, `G1/G2`) | Bersagli radar FMCW statici/in movimento con distanza metrica in cm |
| **`UV` Ultravioletto** | `LTR390` (`0x53`), `VEML6075` (`0x10`) o `GUVA-S12SD` (`G1`) | Emissioni UVA/UVB artificiali e irradianza solare |

---

## 5. Manuale Integrato a 5 Capitoli (`H`) e Comandi Rapidi

| Tasto | Funzione |
|---|---|
| `H` / `?` | Apre/chiude il **Manuale Operativo a 5 Capitoli** (`, /` capitoli, `; .` scorri) |
| `TAB` oppure `1` `2` `3` `4` | Naviga tra **`1:RADAR`**, **`2:SPETTRO`**, **`3:MODULI`**, **`4:LISTA`** |
| `;` `.` + `INVIO` | Seleziona una sorgente e apre la **Scheda Dedicata Sorgente** (`1:RADAR` e `4:LISTA`) |
| `D` | **Salva istantaneamente** snapshot `TIMELINE.csv`, `SUMMARY.txt`/`.csv` e mappe GIS/WiGLE su microSD |
| `K` | **Blackout / Pocket Logger**: spegne display `ST7789V2` (`SLPIN` + `G38=0`), audio e blocca tasti accidentali mantenendo attivi RF/GNSS e log SD (`K` o `G0` per risvegliare) |
| `T` | **Waterfall Spettrale 2D** (`Tempo × Frequenza` in `2:SPETTRO`): alterna vista Compatta (`22` righe + parametri) ed Estesa (`48` righe, `6.0 s` di storia) |
| `L` | Attiva/disattiva il **Target Lock / Homing** (Radar + Sonar dedicati sulla sorgente) |
| `B` oppure tasto fisico `G0` | Cicla il filtro tra le sole bande fisicamente attive/rilevate |
| `` ` `` (`ESC`) / `BACKSPACE` | Chiude la Scheda Sorgente / Manuale, oppure ripristina il filtro su **`TUTTE`** |
| `Q` | Attiva/disattiva lo **Squelch Automatico (`NoiseFloor + ΔdB`)** vs soglia manuale |
| `W` | Cambia modalità Wi-Fi 2.4 GHz: **`SNIFF+AP`** → **`SNIFFER`** → **`SOLO AP`** |
| `P` | Cicla i preset Sub-GHz (`315` / `433.92` / `868.35` / `915 MHz`) |
| `,` `/` (anche tenuti premuti) | Sotto-pagine Ispettore/Manuale, canale Wi-Fi (`HOP`/`LOCK`), sintonia RF o parametri |
| `R` | Scala distanza radar (`2m` / `5m` / `15m` / `50m`) |
| `O` | Cicla l'ordinamento in `4:LISTA` (**`DISTANZA`** → **`POTENZA`** → **`RECENTI`**) |
| `V` | Regola la luminosità del display LCD (`4` livelli + auto-dimming dopo `45 s`) |
| `S` | Pausa / Riprendi acquisizione in tempo reale (spegne modem 2.4G e congela il Waterfall) |
| `Z` | Azzera bussola (`0°`) **e ricalibra in background il bias 3D del giroscopio `BMI270`** |
| `M` | Attiva/disattiva click acustico Geiger/Sonar e conferme su speaker `ES8311` |
| `A` | Riesegue il rilevamento automatico di Cap, **`Unit IR U002`**, **microSD** e **tara NFC** |
| `C` | Pulisce la lista live e il Waterfall a schermo (le sorgenti restano nel catalogo microSD) |

---

## 6. Compilazione PlatformIO

```bash
pio run
```
Genera automaticamente in `dist/`:
- `dist/AETHER_ADV_SD.bin` — pronto per **M5Launcher** su scheda microSD (FAT32).
- `dist/AETHER_ADV_Merged_0x0.bin` — immagine completa `0x0` per flash diretto o M5Burner.
