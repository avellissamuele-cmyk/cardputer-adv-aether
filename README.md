# AETHER // ADV — Analizzatore Spaziale Multi-Spettro per M5Stack Cardputer-Adv

Firmware professionale scritto in C++17 (PlatformIO / Arduino) per **M5Stack Cardputer-Adv (`SKU: K132-Adv`, modulo `Stamp-S3A` / `ESP32-S3FN8`)**, progettato sulla documentazione hardware ufficiale M5Stack per rilevare sorgenti reali multi-spettro (**Radio HF/Sub-GHz/L-Band, Microonde 2.4 GHz & 24 GHz, Infrarosso, Ultravioletto**), configurare automaticamente all'avvio i moduli connessi e visualizzare sul display `240×135` la mappa spaziale e la distanza stimata delle sorgenti.

---

## 1. Rilevamento Hardware Automatico all'Avvio (Auto-POST)

All'accensione (e in qualsiasi momento premendo il tasto **`A`**), il firmware interroga automaticamente tutti i bus del Cardputer-Adv (`System I2C G8/G9`, `SPI Cap-Bus`, `Grove Wire1 G2/G1`, `UART1` e `GPIO G1`), mostra il riepilogo diagnostico dei dispositivi trovati e **attiva esclusivamente le bande di spettro realmente scansionabili** dall'hardware collegato:

1. **Periferiche Integrate (`Cardputer-Adv K132-Adv`)**
   - **Radio 2.4 GHz (`ESP32-S3FN8`)**: scansione passiva asincrona **Wi-Fi (CH 1–14)** e **BLE 5.0** con stima della distanza (*Log-Distance Path Loss*).
   - **IMU 6 Assi (`BMI270` su `SDA=G8, SCL=G9`)**: integrazione giroscopica dell'azimut (`0°–360°`) per orientare la mappa radar nella stanza.
   - **Audio (`ES8311` + `NS4150B`)**: feedback acustico Sonar/Geiger proporzionale alla prossimità del bersaglio più vicino.
   - **Emettitore IR (`G44`, 940 nm)**: beacon di test a 38 kHz attivabile dalla scheda `3:MODULI`.

2. **Slot Posteriore `EXT 2.54-14P` (Moduli Cap Ufficiali)**
   > Spegnere sempre il Cardputer-Adv prima di inserire o rimuovere fisicamente un modulo Cap.
   - **`Cap CC1101 & NFC` (`SKU: U219`)**: rilevato via SPI su `TI CC1101` (`CS=G5, GDO0=G15, POWER_EN=G3`, switch antenna dual-SP3T automatico `315 / 433.92 / 868.35 / 915 MHz`) e `ST25R3916` NFC `13.56 MHz` (`CS=G6`, SPI Mode 1). Abilita in automatico le bande **`SUBG`** e **`NFC`**.
   - **`Cap LoRa-1262 & GNSS` (`SKU: U214`)**: rilevato tramite IO expander `PI4IOE5V6408` (`0x43`, attivazione switch RF `SX_ANT_SW P0=HIGH`), transceiver `Semtech SX1262` (`868–923 MHz`) e stream NMEA `ATGM336H-6N` (`UART1 115200` su `G15/G13`). Abilita in automatico le bande **`SUBG`** e **`GNSS`**.

3. **Sensori Esterni `PORT.A (G8/G9)` e `PORT.CUSTOM (G2/G1)`**
   - **Microonde 24 GHz (`MW_24G`)**: radar FMCW `HLK-LD2410` rilevato automaticamente su `UART1` (`256000 baud`, `G1/G2`).
   - **Infrarosso (`IR`)**: verifica dei registri `WHO_AM_I`/`MODEL_ID` per `STHS34PF80` (`0x5A`, presenza termica Far-IR), `VL53L0X` (`0x29`, distanza laser ToF 940 nm) e rilevamento ricevitore demodulato `Unit IR` 38 kHz su `G1`.
   - **Ultravioletto (`UV`)**: verifica `PART_ID` per `LTR390` (`0x53`, UVA) e `VEML6075` (`0x10`, UVA/UVB) sia su `G8/G9` sia su `G2/G1`, più supporto manuale per sensore analogico `GUVA-S12SD` su `G1`.

---

## 2. Interfaccia Multi-Scheda e Guida Comandi (`H`)

L'interfaccia a 30 FPS senza flickering è organizzata in **4 schede** navigabili con **`TAB`** (o accesso rapido **`1` `2` `3` `4`**) e integra la **Guida Completa ai Comandi** richiamabile in qualsiasi momento con il tasto **`H`**:

| Tasto | Funzione |
|---|---|
| `H` / `?` | Apre o chiude la **Guida Completa ai Comandi** interattiva direttamente sul display |
| `TAB` | Passa alla scheda successiva (`1:RADAR` → `2:SPETTRO` → `3:MODULI` → `4:LISTA`) |
| `1` `2` `3` `4` | Passa direttamente a **Radar**, **Spettro**, **Moduli** o **Lista Sorgenti** |
| `B` | Cicla il filtro di banda **solo tra le sorgenti attive/rilevate** (`TUTTE`, `2.4G`, `SUBG`, ecc.) |
| `` ` `` (`ESC`) | Ripristina rapidamente il filtro su **`TUTTE`** le bande attive o chiude la guida |
| `P` | Cicla i preset Sub-GHz (`315` / `433.92` / `868.35` / `915 MHz`) se è connesso un Cap RF |
| `,` `/` (o `[` `]`, `-` `+`) | Sintonia fine di frequenza/canale Wi-Fi o regolazione del parametro selezionato |
| `;` `.` | Scorre in alto / in basso le sorgenti rilevate, i parametri filtro o i moduli hardware |
| `INVIO` / `SPAZIO` | Azione contestuale: Zoom portata (`1:RADAR`), Sweep/Fisso (`2:SPETTRO`), ON/OFF (`3:MODULI`), Ispettore (`4:LISTA`) |
| `R` | Cambia la portata massima della mappa radar (`2m` / `5m` / `15m` / `50m`) |
| `S` | Mette in **Pausa (`PAUSA`)** o riprende in tempo reale la scansione per ispezionare un segnale |
| `Z` | Azzera l'orientamento azimutale (`0°` fronte) del giroscopio `BMI270` |
| `M` | Attiva / disattiva il feedback acustico Sonar/Geiger su speaker `ES8311` |
| `A` | Esegue nuovamente il rilevamento automatico di Cap e sensori esterni |
| `C` | Pulisce lo storico delle sorgenti tracciate e azzera i picchi dello spettro |

---

## 3. Compilazione e Installazione su Scheda SD (`M5Launcher`) o USB

### Compilazione locale con PlatformIO
```bash
pio run
```
Al termine della compilazione vengono generati automaticamente nella cartella `dist/`:
- `dist/AETHER_ADV_SD.bin` — binario pronto da copiare nella root della microSD (FAT32) e avviare tramite **M5Launcher**.
- `dist/AETHER_ADV_Merged_0x0.bin` — immagine completa `0x0` (bootloader + partizioni + firmware) per flash diretto o M5Burner.

### Flash diretto via USB-C
```bash
pio run -t upload
```
