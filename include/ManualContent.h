#pragma once
#include <stdint.h>

namespace ManualContent {

struct ManualRow {
    const char* tag;  // Max 10 chars
    const char* text; // Max 27 chars (fits x=72..234 cleanly)
    uint8_t     tone; // 0=cyan, 1=emerald, 2=amber, 3=violet, 4=mint, 5=rose, 6=header
};

// Chapter 1: COMANDI (Global & Contextual Shortcuts)
constexpr ManualRow kChapComandi[] = {
    {"GLOBALI",    "Tasti validi ovunque:",    6},
    {"TAB",        "Scorre le 4 viste princ.", 0},
    {"1 2 3 4",    "Salta a Radar/Spet/Mod/Li",0},
    {"H oppure ?", "Apre/chiude il manuale",   0},
    {"D",          "Salva report subito su SD",1},
    {"B / G0",     "Cicla solo bande attive",  1},
    {"` (ESC)",    "Chiude scheda o TUTTE",    1},
    {"L",          "Target Lock Homing ON/OFF",2},
    {"Q",          "Squelch Auto(NF+dB)/Man.", 1},
    {"W",          "Wi-Fi: Sniff+AP/Sniff/AP", 1},
    {"P",          "Preset 315/433/868/915M",  1},
    {"R",          "Portata Radar 2/5/15/50m", 3},
    {"T",          "Waterfall 2D Comp./Esteso",0},
    {"K",          "Blackout / Pocket Logger", 4},
    {"O",          "Ordina Lista:Dist/dBm/Rec",3},
    {"V",          "Luminosita LCD + Auto-Dim",3},
    {"S",          "Pausa / Riprendi scans.",  3},
    {"Z",          "Bussola 0d + Tara IMU 3D", 3},
    {"M",          "Audio Geiger/Sonar ON/OFF",3},
    {"A",          "Rileva HW/U002/SD + NFC",  4},
    {"C",          "Pulisci lista e Waterfall",4},
    {"CONTESTO",   "Navigazione nelle viste:", 6},
    {";  e  .",    "Scorre su/giu (anche ten)",2},
    {",  e  /",    "Regola valore / sottopag.",2},
    {"INVIO",      "Apre Scheda Sorgente(1/4)",2}
};

// Chapter 2: ISPETTORE (Dedicated Source Card, Trend, Lobe & Homing)
constexpr ManualRow kChapIspettore[] = {
    {"APERTURA",   "Da 1:RADAR o 4:LISTA:",    6},
    {";/. INVIO",  "Apre Scheda Sorgente",     0},
    {",  e  /",    "Cambia 3 sottopagine",     0},
    {";  e  .",    "Cambia sorgente live",     0},
    {"ESC / BKSP", "Torna a Radar o Lista",    0},
    {"1:IDENTITA", "Nome, MAC/Codice IR, Prot",6},
    {"Pkt & Rate", "Totale pacchetti e KB/s",  1},
    {"2:POTENZA",  "RSSI, Picco, Min e SNR",   6},
    {"Sparkline",  "24 barre: AVVIC./ALLONT.", 1},
    {"3:SPAZIO",   "Distanza, Azimut, Lobo 16",6},
    {"Lobo 22.5d", "Ruota 360d: media lineare",2},
    {"Lobo %",     "Stima anti-multipath",     2},
    {"Bussola 3D", "BMI270 compensato grav.:", 3},
    {"Inclinaz.",  "Preciso anche a 45-90 deg",3},
    {"LOCK [L]",   "Fissa Radar/Sonar su 1 ID",5},
    {"DUMP [D]",   "Salva + Export GIS/WiGLE", 4}
};

// Chapter 3: RF & FILTRI (Wi-Fi Sniffer, Waterfall 2D, Squelch, Sub-GHz & Path-Loss)
constexpr ManualRow kChapFiltri[] = {
    {"WATERFALL",  "Spettrogramma 2D (2:SPET)",6},
    {"Tasto [T]",  "Compatto(22r)/Esteso(48r)",0},
    {"Asse Tempo", "6.0s storia (8 righe/sec)",0},
    {"MODI WI-FI", "Motore 2.4 GHz + Coex BLE",6},
    {"SNIFF+AP",   "Sniffer + scan AP al boot",1},
    {"SNIFFER",    "100% passivo zero-TX",     1},
    {"SOLO AP",    "Scansione classica router",1},
    {"HOP 1-13",   "Salto rapido 65ms canali", 0},
    {"LOCK CH",    "Fissa 1 canale: RSSI 40Hz",0},
    {"SQUELCH",    "Filtro soglia rumore RF:", 6},
    {"NF (dBm)",   "Rumore fondo HW filtrato", 4},
    {"AUTO +dB",   "Soglia = NF + margine (Q)",1},
    {"Manuale",    "Taglio fisso -105..-45dBm",2},
    {"SUB-GHZ",    "Analisi 300-928 MHz:",     6},
    {"SWEEP",      "32 micro-canali +/-1.6MHz",0},
    {"FISSO",      "Ascolto fisso centrobanda",2},
    {"DISTANZA",   "Modello Log-Distance (n):",6},
    {"n = 2.0",    "Aria libera / esterno",    3},
    {"n = 2.7",    "Interno casa/ufficio std.",3},
    {"n = 3.3+",   "Muri spessi / ostacoli",   3}
};

// Chapter 4: MODULI & CAP (Official Hardware, GIS Export, Pocket Logger & microSD)
constexpr ManualRow kChapModuli[] = {
    {"MICROSD",    "SPI condiviso G12 FAT32:", 6},
    {"/AETHER..",  "Cartella /AETHER_LOGS/",   4},
    {"TIMELINE",   "CSV auto 12s + nuovi ev.", 1},
    {"SUMMARY",    "Report TXT+CSV leggibile", 1},
    {"GIS/WiGLE",  "Auto con Cap U214 + Fix:", 6},
    {"WIGLE.csv",  "WigleWifi-1.4 AP + BLE",   1},
    {"Geo/KML",    "GeoJSON + GoogleEarth KML",0},
    {"POCKET [K]", "Blackout Logger da tasca:",6},
    {"LCD SLPIN",  "Spegne LCD/Audio, K=Wake", 4},
    {"UNIT U002",  "M5 Unit IR 940nm Grove:",  6},
    {"G1 Bianco",  "RX 38kHz NEC/SIRC/RC5/Sam",2},
    {"G2 Giallo",  "TX 38kHz RMT + G44 int.",  2},
    {"CAP EXT14P", "Slot posteriore SPI/UART:",6},
    {"Cap U219",   "CC1101(G5) + NFC ST25(G6)",0},
    {"Cap U214",   "SX1262 LoRa + GNSS G15/13",1},
    {"SISTEMA",    "NVS Config & Risparmio:",  6},
    {"NVS Prefs",  "Salva impostaz. in Flash", 4},
    {"Auto-Dim",   "Attenua LCD dopo 45s inat",3}
};

// Chapter 5: GLOSSARIO (Source Labels, IR Codes, GIS/SD Badges & Domain Colors)
constexpr ManualRow kChapGlossario[] = {
    {"SIGLE RF",   "Etichette sorgenti 2.4G:", 6},
    {"SMARTPH",    "Telefono in Probe Request",1},
    {"MOB STA",    "Mobile attivo (MAC rand.)",1},
    {"IOT/STA",    "Client Wi-Fi / nodo IoT",  1},
    {"HIDDEN",     "Access Point SSID occulto",2},
    {"VIDEO",      "Stream Wi-Fi >26 KB/s",    5},
    {"ESP-NOW",    "Link diretto Espressif",   0},
    {"DRONE",      "OUI DJI / Parrot / OpenID",2},
    {"AIRTAG",     "Tracker Apple FindMy BLE", 0},
    {"BADGE & SD", "Stato IR, GIS e microSD:", 6},
    {"GEO+/GEO*",  "Export WiGLE+GeoJSON+KML", 0},
    {"NEC/SIRC",   "Cod. hex telecomando U002",2},
    {"SD! / ERR",  "Avviso SD rimossa o piena",5},
    {"ULTRASUONI", "Portante MEMS 15.5-21kHz", 5},
    {"COLORI",     "Legenda 8 domini spettro:",6},
    {"Verde/Cian", "2.4G Smeraldo | SUBG Cian",1},
    {"Menta/Blu",  "NFC Menta | GNSS Azzurro", 4},
    {"Lime/Ambra", "24G Lime | IR Ambra",      2},
    {"Viola/Rosa", "UV Viola | ACUST Rosa",    3}
};

struct ManualChapter {
    const char*      tabTitle;
    const char*      fullTitle;
    const ManualRow* rows;
    int              count;
};

constexpr ManualChapter kManualChapters[5] = {
    {"COMANDI", "1/5 COMANDI",      kChapComandi,   static_cast<int>(sizeof(kChapComandi)   / sizeof(kChapComandi[0]))},
    {"SCHEDA",  "2/5 ISPETTORE",    kChapIspettore, static_cast<int>(sizeof(kChapIspettore) / sizeof(kChapIspettore[0]))},
    {"FILTRI",  "3/5 RF & FILTRI",  kChapFiltri,    static_cast<int>(sizeof(kChapFiltri)    / sizeof(kChapFiltri[0]))},
    {"MODULI",  "4/5 MODULI & CAP", kChapModuli,    static_cast<int>(sizeof(kChapModuli)    / sizeof(kChapModuli[0]))},
    {"GLOSS.",  "5/5 GLOSSARIO",    kChapGlossario, static_cast<int>(sizeof(kChapGlossario) / sizeof(kChapGlossario[0]))}
};

} // namespace ManualContent
