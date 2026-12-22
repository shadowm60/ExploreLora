// ExploreLora - passive LoRa traffic sniffer (ESP-IDF)
// ESP32 DevKit V1 + RFM96 868 MHz (SX1276) + 1.3" SH1106 I2C OLED
//
// The radio task scans a list of (frequency, SF) settings with CAD (channel
// activity detection). On a CAD hit it switches to single receive on that
// setting and queues any packet. Settings are visited in proportion to
// 1/symbol-time, so every setting gets the same share of radio time.
//
// Other radio modes listen for wireless M-Bus (meter) telegrams: T1/C1 on
// 868.95 MHz, S1 on 868.3 MHz, or both alternately, and keep a table of every
// meter heard (wmbus.c). A spectrum mode sweeps 863-870 MHz measuring signal
// strength (spectrum.c). Sensor mode decodes 868.3 MHz weather/temperature
// sensors (sensors.c); Z-Wave mode lists Z-Wave networks and nodes (zwave.c).
// The mode is chosen on the dashboard and saved in NVS.
//
// The UI task logs and decodes packets on the console, draws the OLED and
// reads the button. It runs on the other core so it never stalls the scan.
//
// Wi-Fi: dashboard + setup page served over HTTP (see wifi_mgr.c / web.c).
//
// BOOT button (GPIO0): short press = next OLED page,
//                      long press (>0.8 s) = lock on the last active setting / resume scan,
//                      very long press (>5 s) = erase Wi-Fi credentials and reboot into setup AP.

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sx1276.h"
#include "sh1106.h"
#include "wifi_mgr.h"
#include "web.h"
#include "ota.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "nvs.h"
#include "freertos/semphr.h"
#include "wmbus.h"
#include "spectrum.h"
#include "sensors.h"
#include "zwave.h"

static const char *TAG = "explore";

// ---------------- Pins ----------------
#define PIN_SCK   18
#define PIN_MISO  19
#define PIN_MOSI  23
#define PIN_NSS   5
#define PIN_RST   14
#define PIN_DIO0  26
#define PIN_SDA   21
#define PIN_SCL   22
#define PIN_BTN   0
#define OLED_ADDR 0x78  // 8-bit address (7-bit 0x3C)

// ---------------- Scan list ----------------
// Each group is one frequency/bandwidth/sync word scanned over an SF range.
// weight > 1 gives a group a bigger share of radio time.
typedef struct {
    const char *name;
    float freq_mhz;
    float bw_khz;
    uint8_t sf_min, sf_max;
    uint8_t sync;
    uint16_t preamble;
    float weight;
} scan_group_t;

static const scan_group_t groups[] = {
    {"LoRaWAN",    868.1,   125.0, 7,  12, 0x34, 8,  1.0},
    {"LoRaWAN",    868.3,   125.0, 7,  12, 0x34, 8,  1.0},
    {"LoRaWAN",    868.5,   125.0, 7,  12, 0x34, 8,  1.0},
    {"Meshtastic", 869.525, 250.0, 11, 11, 0x2B, 16, 1.0},
};
#define NGROUPS    (int)(sizeof(groups) / sizeof(groups[0]))
#define MAX_COMBOS 64

#define SUMMARY_MS 60000
#define DRAW_MS    250
#define SCREEN_ON_MS 60000  // OLED stays on this long after boot or a button press

typedef struct {
    lora_cfg_t cfg;
    int group;
    uint32_t stride_us;  // scheduler stride: symbol time / weight
    uint64_t pass;
} combo_t;

typedef struct {
    volatile uint32_t checks, cad_hits, pkts, crc_err, rx_miss, cad_timeouts;
    volatile uint64_t cad_us;
    volatile float last_rssi;
} stats_t;

static combo_t combos[MAX_COMBOS];
static stats_t stats[MAX_COMBOS];
static int ncombos = 0;
static int combo_idx[NGROUPS][13];  // [group][sf] -> combo, -1 if none

enum { EVT_PACKET, EVT_MISS, EVT_WMBUS, EVT_SENSOR, EVT_ZWAVE };

typedef struct {
    uint8_t kind;        // EVT_PACKET, EVT_MISS or EVT_WMBUS
    char wm_mode, wm_frame;  // EVT_WMBUS: 'T'/'C', 'A'/'B' 
    int8_t miss_code;    // EVT_MISS: rx_single result (0, -1, -2); EVT_SENSOR / EVT_ZWAVE: rate index
    float peak_rssi;     // EVT_MISS: peak RSSI while trying to receive
    uint16_t combo;
    uint32_t t_ms;
    sx1276_pkt_t info;
    uint8_t data[256];
} pkt_evt_t;

static QueueHandle_t pkt_q;
static volatile int lock_req = -1;       // combo to lock on, -1 = scan
static volatile int last_hit = -1;       // last combo with a CAD hit
static volatile int last_pkt = -1;       // last combo with a packet
static volatile uint32_t dropped = 0;
static float noise_floor[NGROUPS];   // dBm, measured at startup
static volatile int radio_state = 0;    // 0 = starting, 1 = ok, -1 = failed

// Radio mode: LoRa CAD scan or wireless M-Bus listen
enum {
    RADIO_LORA = 0,
    RADIO_WMBUS = 1,
    RADIO_WMBUS_S = 2,
    RADIO_WMBUS_ALT = 3,
    RADIO_SPECTRUM = 4,
    RADIO_SENSORS = 5,
    RADIO_ZWAVE = 6,
    RADIO_NMODES
};
#define IS_WMBUS(m) ((m) >= RADIO_WMBUS && (m) <= RADIO_WMBUS_ALT)
#define WMBUS_ALT_MS 15000  // "both" mode: time on each band before switching
static volatile int radio_mode = RADIO_LORA;  // what the radio task is doing
static volatile int mode_req = RADIO_LORA;    // what was asked for (saved in NVS)
static wmbus_stats_t wm_stats;

static const char *MODE_NAMES[RADIO_NMODES] = {"lora",     "wmbus",   "wmbus_s", "wmbus_alt",
                                               "spectrum", "sensors", "zwave"};
static const char *MODE_DESC[RADIO_NMODES] = {"LoRa CAD scan", "wM-Bus T1/C1 868.95 MHz", "wM-Bus S1 868.3 MHz",
                                              "wM-Bus alternating T1/C1 and S1 every 15 s",
                                              "spectrum scan (signal strength sweep)",
                                              "868.3 MHz weather/temperature sensors",
                                              "Z-Wave R2 868.40 + R3 869.85 MHz"};
static const char *mode_name(int m) { return MODE_NAMES[m]; }

static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void build_combos(void)
{
    memset(combo_idx, 0xFF, sizeof(combo_idx));
    for (int g = 0; g < NGROUPS; g++) {
        for (int sf = groups[g].sf_min; sf <= groups[g].sf_max && ncombos < MAX_COMBOS; sf++) {
            combo_t *c = &combos[ncombos];
            c->cfg = (lora_cfg_t){groups[g].name, groups[g].freq_mhz, groups[g].bw_khz,
                                  (uint8_t)sf, groups[g].sync, groups[g].preamble};
            c->group = g;
            float w = groups[g].weight > 0 ? groups[g].weight : 1.0f;
            c->stride_us = (uint32_t)(sx1276_symbol_ms(&c->cfg) * 1000.0f / w);
            c->pass = 0;
            combo_idx[g][sf] = ncombos++;
        }
    }
}

// ---------------- Radio task ----------------
static void radio_task(void *arg)
{
    static pkt_evt_t evt;
    sx1276_pins_t pins = {PIN_SCK, PIN_MISO, PIN_MOSI, PIN_NSS, PIN_RST, PIN_DIO0};
    if (sx1276_init(&pins) != ESP_OK) {
        radio_state = -1;
        vTaskDelete(NULL);
        return;
    }
    // Noise floor per group: continuous RX for 200 ms, average of RSSI samples
    for (int g = 0; g < NGROUPS; g++) {
        sx1276_set_cfg(&combos[combo_idx[g][groups[g].sf_min]].cfg);
        sx1276_rx_continuous();
        vTaskDelay(pdMS_TO_TICKS(5));
        float sum = 0;
        for (int k = 0; k < 40; k++) {
            sum += sx1276_rssi_now();
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        noise_floor[g] = sum / 40;
    }
    radio_state = 1;

    int locked_on = -1;
    for (;;) {
        // ---- Mode switch requested? ----
        static uint32_t band_since = 0;
        int mr = mode_req;
        if (mr != radio_mode) {
            if (mr == RADIO_WMBUS || mr == RADIO_WMBUS_ALT) wmbus_start(WMBUS_BAND_TC);
            else if (mr == RADIO_WMBUS_S) wmbus_start(WMBUS_BAND_S);
            else if (mr == RADIO_SPECTRUM) spectrum_start();
            else if (mr == RADIO_SENSORS) sensors_start();
            else if (mr == RADIO_ZWAVE) zwave_start();
            else sx1276_enter_lora();
            band_since = now_ms();
            locked_on = -1;
            radio_mode = mr;
        }

        // ---- 868.3 MHz sensors ----
        if (radio_mode == RADIO_SENSORS) {
            static uint8_t sb[SENSOR_FRAME_LEN];
            float rssi;
            int rate;
            if (sensors_poll(sb, &rssi, &rate) == 1) {
                evt.kind = EVT_SENSOR;
                evt.miss_code = rate;
                memcpy(evt.data, sb, SENSOR_FRAME_LEN);
                evt.info.len = SENSOR_FRAME_LEN;
                evt.info.rssi = rssi;
                evt.t_ms = now_ms();
                if (xQueueSend(pkt_q, &evt, 0) != pdTRUE) dropped++;
            } else {
                ulTaskNotifyTake(pdTRUE, 1);
            }
            continue;
        }

        // ---- Z-Wave ----
        if (radio_mode == RADIO_ZWAVE) {
            static zwave_frame_t zf;
            int r = zwave_poll(&zf);
            if (r == 1) {
                evt.kind = EVT_ZWAVE;
                evt.miss_code = zf.rate;
                memcpy(evt.data, zf.data, zf.len);
                evt.info.len = zf.len;
                evt.info.rssi = zf.rssi;
                evt.t_ms = now_ms();
                if (xQueueSend(pkt_q, &evt, 0) != pdTRUE) dropped++;
            } else if (r == 0) {
                ulTaskNotifyTake(pdTRUE, 1);
            }
            continue;
        }

        // ---- Spectrum: one sweep, then let the idle task run ----
        if (radio_mode == RADIO_SPECTRUM) {
            spectrum_sweep();
            vTaskDelay(1);
            continue;
        }

        // ---- wM-Bus: poll for telegrams ----
        if (IS_WMBUS(radio_mode)) {
            if (radio_mode == RADIO_WMBUS_ALT && now_ms() - band_since >= WMBUS_ALT_MS) {
                wmbus_start(wmbus_band() == WMBUS_BAND_S ? WMBUS_BAND_TC : WMBUS_BAND_S);
                band_since = now_ms();
            }
            static wmbus_frame_t wf;
            int r = wmbus_poll(&wf, &wm_stats);
            if (r == 0) {
                ulTaskNotifyTake(pdTRUE, 1);  // FIFO only fills after a sync: 1 ms polling is enough
            } else if (r == 1) {
                evt.kind = EVT_WMBUS;
                evt.wm_mode = wf.mode;
                evt.wm_frame = wf.frame;
                memcpy(evt.data, wf.data, wf.len);
                evt.info.len = wf.len;
                evt.info.rssi = wf.rssi;
                evt.t_ms = now_ms();
                if (xQueueSend(pkt_q, &evt, 0) != pdTRUE) dropped++;
            }
            continue;
        }

        // ---- Lock mode: continuous RX on one setting ----
        int lr = lock_req;
        if (lr >= 0) {
            if (locked_on != lr) {
                sx1276_set_cfg(&combos[lr].cfg);
                sx1276_rx_continuous();
                locked_on = lr;
            }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            if (sx1276_dio0_high() && sx1276_read_packet(evt.data, sizeof(evt.data), &evt.info)) {
                goto got_packet_locked;
            }
            continue;
        }
        locked_on = -1;

        // ---- Scan: pick the setting with the smallest pass value ----
        {
            int i = 0;
            for (int k = 1; k < ncombos; k++)
                if (combos[k].pass < combos[i].pass) i = k;
            combos[i].pass += combos[i].stride_us;

            sx1276_set_cfg(&combos[i].cfg);
            int64_t t0 = esp_timer_get_time();
            bool det = false;
            esp_err_t r = sx1276_cad(&det);
            stats[i].cad_us += esp_timer_get_time() - t0;
            stats[i].checks++;
            if (r != ESP_OK) {
                stats[i].cad_timeouts++;
                continue;
            }
            if (!det) continue;

            stats[i].cad_hits++;
            last_hit = i;
            int rr = sx1276_rx_single(evt.data, sizeof(evt.data), &evt.info);
            if (rr != 1) {
                stats[i].rx_miss++;
                evt.kind = EVT_MISS;
                evt.miss_code = rr;
                evt.peak_rssi = sx1276_rx_search_peak();
                evt.combo = i;
                evt.t_ms = now_ms();
                xQueueSend(pkt_q, &evt, 0);  // diagnostic only: drop silently if full
                continue;
            }
            evt.combo = i;
            goto got_packet;
        }

    got_packet_locked:
        evt.combo = locked_on;
    got_packet:
        evt.kind = EVT_PACKET;
        stats[evt.combo].pkts++;
        if (evt.info.crc_present && !evt.info.crc_ok) stats[evt.combo].crc_err++;
        stats[evt.combo].last_rssi = evt.info.rssi;
        last_pkt = evt.combo;
        evt.t_ms = now_ms();
        if (xQueueSend(pkt_q, &evt, 0) != pdTRUE) dropped++;
    }
}

// ---------------- Line builder (UI task) ----------------
// Log output for one event is collected here, then sent to serial and the web log together.
static char lb[1100];
static int lbn = 0;

static void lbp(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = vsnprintf(lb + lbn, sizeof(lb) - lbn, fmt, ap);
    va_end(ap);
    if (r > 0) lbn = (lbn + r < (int)sizeof(lb)) ? lbn + r : (int)sizeof(lb) - 1;
}

static void lb_flush(void)
{
    if (!lbn) return;
    fputs(lb, stdout);
    web_log(lb);
    lbn = 0;
    lb[0] = 0;
}

static float cad_rate = 0;  // CAD checks per second, updated by the UI task

// ---------------- Decoders (UI task) ----------------
static uint32_t total_pkts = 0;
static char last[4][22] = {"no packets yet", "", "", ""};

static uint32_t le32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void decode_lorawan(const uint8_t *b, size_t n)
{
    static const char *mtypes[] = {"JoinReq", "JoinAcc", "UnconfUp", "UnconfDn",
                                   "ConfUp",  "ConfDn",  "Rejoin",   "Propr"};
    if (n < 1) return;
    uint8_t mt = b[0] >> 5;
    snprintf(last[2], sizeof(last[2]), "%s", mtypes[mt]);
    lbp("  LoRaWAN %s", mtypes[mt]);

    if (mt == 0 && n >= 23) {
        // JoinRequest: JoinEUI(8) DevEUI(8) DevNonce(2), little endian
        lbp(" JoinEUI=");
        for (int i = 8; i >= 1; i--) lbp("%02X", b[i]);
        lbp(" DevEUI=");
        for (int i = 16; i >= 9; i--) lbp("%02X", b[i]);
        snprintf(last[3], sizeof(last[3]), "%02X%02X%02X%02X%02X%02X%02X%02X",
                 b[16], b[15], b[14], b[13], b[12], b[11], b[10], b[9]);
    } else if (mt >= 2 && mt <= 5 && n >= 12) {
        uint32_t addr = le32(b + 1);
        uint8_t fopts_len = b[5] & 0x0F;
        uint16_t fcnt = b[6] | (b[7] << 8);
        lbp(" DevAddr=%08lX FCnt=%u FOpts=%u", (unsigned long)addr, fcnt, fopts_len);
        size_t port_idx = 8 + fopts_len;
        if (n > port_idx + 4) lbp(" FPort=%u", b[port_idx]);
        // NetID 0x13 (The Things Network) -> DevAddr 0x26xxxxxx / 0x27xxxxxx
        if ((addr >> 25) == 0x13) lbp(" (TTN)");
        snprintf(last[3], sizeof(last[3]), "%08lX fc%u", (unsigned long)addr, fcnt);
    }
    lbp("\n");
}

static void decode_meshtastic(const uint8_t *b, size_t n)
{
    if (n < 16) return;
    // Header: dest(4) from(4) id(4) flags(1) chanHash(1) nextHop(1) relay(1)
    uint32_t dest = le32(b), from = le32(b + 4), id = le32(b + 8);
    uint8_t flags = b[12], chan = b[13];
    unsigned hop_limit = flags & 7, hop_start = (flags >> 5) & 7;
    lbp("  Meshtastic from=!%08lx to=", (unsigned long)from);
    if (dest == 0xFFFFFFFF) lbp("^all");
    else lbp("!%08lx", (unsigned long)dest);
    lbp(" id=%08lx hop=%u/%u ch=0x%02X\n", (unsigned long)id, hop_limit, hop_start, chan);

    snprintf(last[2], sizeof(last[2]), "fr !%08lx", (unsigned long)from);
    if (dest == 0xFFFFFFFF) snprintf(last[3], sizeof(last[3]), "to ^all h%u/%u", hop_limit, hop_start);
    else snprintf(last[3], sizeof(last[3]), "to !%08lx", (unsigned long)dest);
}

// Lowest SNR the SX1276 can demodulate per SF (datasheet), SF7..SF12
static float snr_limit(uint8_t sf)
{
    static const float lim[] = {-7.5f, -10.0f, -12.5f, -15.0f, -17.5f, -20.0f};
    return (sf >= 7 && sf <= 12) ? lim[sf - 7] : -20.0f;
}

static uint32_t suspect_pkts = 0;

static void log_miss(const pkt_evt_t *e)
{
    const lora_cfg_t *c = &combos[e->combo].cfg;
    static const char *why[] = {"no preamble lock", "timeout", "header but no packet"};
    int w = e->miss_code == 0 ? 0 : (e->miss_code == -1 ? 1 : 2);
    float nf = noise_floor[combos[e->combo].group];
    lbp("[%lu] cad-miss %.3fMHz SF%u peak=%.0fdBm (floor %.0f, +%.0fdB) %s\n",
           (unsigned long)(e->t_ms / 1000), c->freq_mhz, c->sf, e->peak_rssi, nf, e->peak_rssi - nf,
           why[w]);
}

static void log_packet(const pkt_evt_t *e)
{
    const lora_cfg_t *c = &combos[e->combo].cfg;
    const sx1276_pkt_t *p = &e->info;
    total_pkts++;

    const char *crc = !p->crc_present ? "NO_CRC" : (p->crc_ok ? "CRC_OK" : "CRC_BAD");
    // Noise that slipped past the 5-bit header checksum: no payload CRC to verify it,
    // and an SNR below what this SF can demodulate. LoRaWAN uplinks always carry a CRC.
    bool suspect = !p->crc_present && (p->snr < snr_limit(c->sf) || c->sync == 0x34);
    if (suspect) suspect_pkts++;
    lbp("[%lu] #%lu %s %.3fMHz SF%u BW%.0f len=%u RSSI=%.1f SNR=%.1f ferr=%.0fHz %s%s%s\n",
           (unsigned long)(e->t_ms / 1000), (unsigned long)total_pkts, c->name, c->freq_mhz, c->sf,
           c->bw_khz, (unsigned)p->len, p->rssi, p->snr, p->freq_err_hz, crc,
           suspect ? " SUSPECT_NOISE" : "", lock_req >= 0 ? " (locked)" : "");
    lbp("  hex: ");
    for (size_t i = 0; i < p->len; i++) lbp("%02X", e->data[i]);
    lbp("\n");

    snprintf(last[0], sizeof(last[0]), "%.3f SF%u %s", c->freq_mhz, c->sf,
             !p->crc_present ? "noCRC" : (p->crc_ok ? "ok" : "BADCRC"));
    snprintf(last[1], sizeof(last[1]), "%ddBm %.1fdB %uB", (int)p->rssi, p->snr, (unsigned)p->len);
    last[2][0] = last[3][0] = 0;

    if (suspect) {
        snprintf(last[0], sizeof(last[0]), "%.3f SF%u noise?", c->freq_mhz, c->sf);
        return;  // decoding random bytes only produces misleading fields
    }
    if (c->sync == 0x34) decode_lorawan(e->data, p->len);
    else if (c->sync == 0x2B) decode_meshtastic(e->data, p->len);
}

// ---------------- wM-Bus meters (UI task writes, HTTP task reads) ----------------
#define MAX_METERS 32

typedef struct {
    wmbus_header_t h;
    char mode;
    uint32_t count;
    float last_rssi;
    uint32_t last_ms;
} meter_t;

static meter_t meters[MAX_METERS];
static int nmeters = 0;
static uint32_t meters_dropped = 0;  // new meters ignored because the table was full
static SemaphoreHandle_t meters_mx;

static meter_t *meter_update(const wmbus_header_t *h, char mode, float rssi, uint32_t t)
{
    meter_t *m = NULL;
    xSemaphoreTake(meters_mx, portMAX_DELAY);
    for (int i = 0; i < nmeters; i++)
        if (!strcmp(meters[i].h.id, h->id) && !strcmp(meters[i].h.manuf, h->manuf)) m = &meters[i];
    if (!m && nmeters < MAX_METERS) {
        m = &meters[nmeters++];
        memset(m, 0, sizeof(*m));
    }
    if (m) {
        m->h = *h;
        m->mode = mode;
        m->count++;
        m->last_rssi = rssi;
        m->last_ms = t;
    } else {
        meters_dropped++;
    }
    xSemaphoreGive(meters_mx);
    return m;
}

static void log_sensor(const pkt_evt_t *e)
{
    static char buf[700];
    sensors_handle(e->data, e->miss_code, e->info.rssi, e->t_ms, buf, sizeof(buf), last);
    total_pkts++;
    lbp("%s", buf);
}

static void log_zwave(const pkt_evt_t *e)
{
    static zwave_frame_t f;
    static char buf[700];
    f.rate = e->miss_code;
    f.rssi = e->info.rssi;
    f.len = e->info.len;
    memcpy(f.data, e->data, f.len);
    zwave_handle(&f, e->t_ms, buf, sizeof(buf), last);
    total_pkts++;
    lbp("%s", buf);
}

static void log_wmbus(const pkt_evt_t *e)
{
    wmbus_header_t h;
    if (!wmbus_parse_header(e->data, e->info.len, &h)) return;
    meter_t *m = meter_update(&h, e->wm_mode, e->info.rssi, e->t_ms);
    total_pkts++;

    lbp("[%lu] wM-Bus %c1 frame %c RSSI=%.0f len=%u M=%s ID=%s ver=0x%02X type=%s(0x%02X) C=0x%02X "
        "CI=0x%02X enc=%s (#%lu from this meter)\n",
        (unsigned long)(e->t_ms / 1000), e->wm_mode, e->wm_frame, e->info.rssi, (unsigned)e->info.len,
        h.manuf, h.id, h.version, wmbus_type_name(h.type), h.type, h.c_field, h.ci, wmbus_enc_name(h.enc_mode),
        (unsigned long)(m ? m->count : 0));
    lbp("  hex: ");
    for (size_t i = 0; i < e->info.len; i++) lbp("%02X", e->data[i]);
    lbp("\n");

    snprintf(last[0], sizeof(last[0]), "wM-Bus %c1 %ddBm", e->wm_mode, (int)e->info.rssi);
    snprintf(last[1], sizeof(last[1]), "%s %s", h.manuf, h.id);
    snprintf(last[2], sizeof(last[2]), "%s", wmbus_type_name(h.type));
    snprintf(last[3], sizeof(last[3]), "enc %d, %uB", h.enc_mode, (unsigned)e->info.len);
}

// ---------------- Web API (called from the HTTP server task) ----------------
#define NVS_APP_NS "app"

void app_set_mode(int mode, const char *source)
{
    if (mode < 0 || mode >= RADIO_NMODES) return;
    mode_req = mode;
    nvs_handle_t h;
    if (nvs_open(NVS_APP_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "radio_mode", (uint8_t)mode);
        nvs_commit(h);
        nvs_close(h);
    }
    char line[96];
    snprintf(line, sizeof(line), "* radio mode: %s (%s)\n", MODE_DESC[mode], source);
    fputs(line, stdout);
    web_log(line);
}

static void load_mode(void)
{
    nvs_handle_t h;
    uint8_t m = RADIO_LORA;
    if (nvs_open(NVS_APP_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "radio_mode", &m);
        nvs_close(h);
    }
    mode_req = m < RADIO_NMODES ? m : RADIO_LORA;
}

void app_set_lock(int combo, const char *source)
{
    if (combo < -1 || combo >= ncombos) return;
    char line[96];
    if (mode_req != RADIO_LORA) {
        snprintf(line, sizeof(line), "* lock ignored: only available in LoRa mode (%s)\n", source);
        fputs(line, stdout);
        web_log(line);
        return;
    }
    if (combo < 0) snprintf(line, sizeof(line), "* scan resumed (%s)\n", source);
    else
        snprintf(line, sizeof(line), "* LOCKED on %s %.3f SF%u (%s)\n", combos[combo].cfg.name,
                 combos[combo].cfg.freq_mhz, combos[combo].cfg.sf, source);
    lock_req = combo;
    fputs(line, stdout);
    web_log(line);
}

int app_status_json(char *buf, size_t size)
{
    int n = snprintf(buf, size,
                     "{\"uptime\":%lu,\"radio\":%d,\"mode\":\"%s\",\"lock\":%d,\"cad_rate\":%.1f,\"total_pkts\":%lu,"
                     "\"suspect\":%lu,\"dropped\":%lu,\"heap\":%lu,\"wifi\":",
                     (unsigned long)(now_ms() / 1000), radio_state, mode_name(mode_req), lock_req, cad_rate,
                     (unsigned long)total_pkts, (unsigned long)suspect_pkts, (unsigned long)dropped,
                     (unsigned long)esp_get_free_heap_size());
    n += wifi_mgr_json(buf + n, size - n);
    n += snprintf(buf + n, size - n, ",\"fw\":");
    n += ota_fw_json(buf + n, size - n);
    n += snprintf(buf + n, size - n, ",\"floors\":[");
    for (int g = 0; g < NGROUPS && n < (int)size; g++)
        n += snprintf(buf + n, size - n, "%s{\"name\":\"%s\",\"freq\":%.3f,\"dbm\":%.1f}", g ? "," : "",
                      groups[g].name, groups[g].freq_mhz, noise_floor[g]);
    n += snprintf(buf + n, size - n, "],\"settings\":[");
    for (int i = 0; i < ncombos && n < (int)size; i++) {
        const stats_t *st = &stats[i];
        const lora_cfg_t *c = &combos[i].cfg;
        n += snprintf(buf + n, size - n,
                      "%s{\"name\":\"%s\",\"freq\":%.3f,\"bw\":%.0f,\"sf\":%u,\"checks\":%lu,\"hits\":%lu,"
                      "\"pkts\":%lu,\"miss\":%lu,\"crc_err\":%lu,\"last_rssi\":%.1f,\"preamble_ms\":%.1f}",
                      i ? "," : "", c->name, c->freq_mhz, c->bw_khz, c->sf, (unsigned long)st->checks,
                      (unsigned long)st->cad_hits, (unsigned long)st->pkts, (unsigned long)st->rx_miss,
                      (unsigned long)st->crc_err, st->last_rssi, sx1276_preamble_ms(c));
    }
    if (n < (int)size)
        n += snprintf(buf + n, size - n,
                      "],\"wmbus\":{\"band\":\"%s\",\"syncs\":%lu,\"ok\":%lu,\"bad_crc\":%lu,\"bad_code\":%lu,"
                      "\"meters_dropped\":%lu,\"meters\":[",
                      IS_WMBUS(radio_mode) ? wmbus_band_name(wmbus_band()) : "", (unsigned long)wm_stats.syncs,
                      (unsigned long)wm_stats.ok, (unsigned long)wm_stats.bad_crc, (unsigned long)wm_stats.bad_code,
                      (unsigned long)meters_dropped);
    uint32_t t = now_ms();
    xSemaphoreTake(meters_mx, portMAX_DELAY);
    for (int i = 0; i < nmeters && n < (int)size; i++) {
        const meter_t *m = &meters[i];
        char manuf[16];
        json_escape(manuf, sizeof(manuf), m->h.manuf);  // 5-bit letters include '\\'
        n += snprintf(buf + n, size - n,
                      "%s{\"manuf\":\"%s\",\"id\":\"%s\",\"version\":%u,\"type\":%u,\"type_name\":\"%s\","
                      "\"ci\":%u,\"enc\":%d,\"enc_name\":\"%s\",\"mode\":\"%c1\",\"count\":%lu,"
                      "\"rssi\":%.0f,\"ago_s\":%lu}",
                      i ? "," : "", manuf, m->h.id, m->h.version, m->h.type, wmbus_type_name(m->h.type),
                      m->h.ci, m->h.enc_mode, wmbus_enc_name(m->h.enc_mode), m->mode, (unsigned long)m->count,
                      m->last_rssi, (unsigned long)((t - m->last_ms) / 1000));
    }
    xSemaphoreGive(meters_mx);
    if (n < (int)size) n += snprintf(buf + n, size - n, "]},\"sensors\":");
    if (n < (int)size) n += sensors_json(buf + n, size - n, t);
    if (n < (int)size) n += snprintf(buf + n, size - n, ",\"zwave\":");
    if (n < (int)size) n += zwave_json(buf + n, size - n, t);
    if (n < (int)size) n += snprintf(buf + n, size - n, "}");
    return n < (int)size ? n : (int)size - 1;
}

// Health check for a freshly OTA-installed firmware: the radio works and the device is
// reachable (connected to the saved network, or setup AP when none is saved).
static bool app_healthy(void)
{
    return radio_state == 1 && (wifi_mgr_connected() || !wifi_mgr_has_creds());
}

// ---------------- Periodic summary ----------------
static void print_summary(uint32_t interval_ms)
{
    if (radio_mode == RADIO_SENSORS || radio_mode == RADIO_ZWAVE) {
        char lines[16][40];
        int k;
        if (radio_mode == RADIO_SENSORS) {
            printf("--- sensors summary: %lu syncs, %lu valid frames, %lu strong unknown, %d sensors (now at %s)\n",
                   (unsigned long)sensors_stats.syncs, (unsigned long)sensors_stats.frames,
                   (unsigned long)sensors_stats.unknown, sensors_count(), sensors_rate_name(sensors_current_rate()));
            k = sensors_lines(lines, 16, now_ms());
        } else {
            printf("--- Z-Wave summary: %lu syncs, %lu valid frames, %lu bad length, %lu bad checksum, %d nodes (now %s)\n",
                   (unsigned long)zwave_stats.syncs, (unsigned long)zwave_stats.frames,
                   (unsigned long)zwave_stats.bad_len, (unsigned long)zwave_stats.bad_check, zwave_node_count(),
                   zwave_profile_name());
            k = zwave_lines(lines, 16);
        }
        for (int i = 0; i < k; i++) printf("    %s\n", lines[i]);
        return;
    }
    if (radio_mode == RADIO_SPECTRUM) {
        spectrum_info_t si;
        spectrum_get_info(&si);
        printf("--- spectrum summary: %.3f-%.3f MHz, %d kHz steps, %lu sweeps (%.0f ms each), floor %.0f dBm\n",
               si.start_mhz, si.start_mhz + (si.n - 1) * si.step_khz / 1000.0f, si.step_khz,
               (unsigned long)si.sweeps, si.sweep_ms, spectrum_floor());
        int top[10];
        int k = spectrum_top(top, 10);
        if (!k) printf("    no bursts seen yet\n");
        for (int i = 0; i < k; i++)
            printf("    %.3f MHz  %5u bursts  peak %4d dBm  avg %4.0f dBm\n",
                   si.start_mhz + top[i] * si.step_khz / 1000.0f, spectrum_hits()[top[i]],
                   spectrum_peak()[top[i]], spectrum_avg()[top[i]]);
        return;
    }
    if (IS_WMBUS(radio_mode)) {
        printf("--- wM-Bus summary (%s): %lu syncs, %lu telegrams OK, %lu bad CRC, %lu bad coding, %d meters\n",
               MODE_DESC[radio_mode], (unsigned long)wm_stats.syncs, (unsigned long)wm_stats.ok,
               (unsigned long)wm_stats.bad_crc, (unsigned long)wm_stats.bad_code, nmeters);
        uint32_t t = now_ms();
        xSemaphoreTake(meters_mx, portMAX_DELAY);
        for (int i = 0; i < nmeters; i++)
            printf("    %s %s %-16s ver 0x%02X  %c1  %5lu telegrams  %4.0f dBm  last %lus ago  enc %s\n",
                   meters[i].h.manuf, meters[i].h.id, wmbus_type_name(meters[i].h.type), meters[i].h.version,
                   meters[i].mode, (unsigned long)meters[i].count, meters[i].last_rssi,
                   (unsigned long)((t - meters[i].last_ms) / 1000), wmbus_enc_name(meters[i].h.enc_mode));
        xSemaphoreGive(meters_mx);
        return;
    }
    static uint32_t prev_checks[MAX_COMBOS];
    uint32_t all = 0;
    for (int i = 0; i < ncombos; i++) all += stats[i].checks - prev_checks[i];

    printf("--- summary: %.0f CAD checks/s, %lu pkts (%lu suspect noise), %lu dropped%s\n",
           all * 1000.0f / interval_ms, (unsigned long)total_pkts, (unsigned long)suspect_pkts,
           (unsigned long)dropped,
           lock_req >= 0 ? " (LOCKED)" : "");
    printf("    setting          revisit  preamble  cad_avg  hits  pkts  miss\n");
    for (int i = 0; i < ncombos; i++) {
        const stats_t *s = &stats[i];
        const lora_cfg_t *c = &combos[i].cfg;
        uint32_t d = s->checks - prev_checks[i];
        prev_checks[i] = s->checks;
        char rev[12] = "-";
        if (d) snprintf(rev, sizeof(rev), "%.1fms", (float)interval_ms / d);
        float cad_avg = s->checks ? (float)s->cad_us / s->checks / 1000.0f : 0;
        printf("    %-4.4s %7.3f SF%-2u %8s %7.1fms %6.2fms %5lu %5lu %5lu\n", c->name, c->freq_mhz,
               c->sf, rev, sx1276_preamble_ms(c), cad_avg, (unsigned long)s->cad_hits,
               (unsigned long)s->pkts, (unsigned long)s->rx_miss);
    }
}

// ---------------- OLED ----------------
// Pages: 0 = Wi-Fi info, 1 = packets per setting, 2 = CAD hits per setting,
//        3 = last packet, 4 = scanner stats
#define NPAGES 5
static int page = 0;
static bool oled_ok = false, oled_on = false;
static uint32_t screen_off_at = 0;

// Turn the screen on (if needed) and keep it on for SCREEN_ON_MS from now
static void screen_wake(void)
{
    if (!oled_ok) return;
    if (!oled_on) {
        sh1106_power(true);
        oled_on = true;
        page = 0;  // always wake on the Wi-Fi info page
    }
    screen_off_at = now_ms() + SCREEN_ON_MS;
}

// Print s across up to two rows, wrapping at 21 characters
static int text_wrap(int row, const char *s)
{
    char part[22];
    strncpy(part, s, 21);
    part[21] = 0;
    sh1106_text(row++, 0, part, false);
    if (strlen(s) > 21 && row < 8) sh1106_text(row++, 0, s + 21, false);
    return row;
}

static void draw_info(void)
{
    char line[64];  // longer text is clipped at the screen edge
    wifi_info_t w;
    wifi_mgr_info(&w);
    snprintf(line, sizeof(line), "ExploreLora %s", esp_app_get_description()->version);
    sh1106_text(0, 0, line, true);

    int row = 2;
    if (w.connected) {
        sh1106_text(row++, 0, "WiFi:", false);
        row = text_wrap(row, w.ssid);
        sh1106_text(row++, 0, "IP:", false);
        sh1106_text(row++, 0, w.ip, false);
    } else if (w.ap_on) {
        sh1106_text(1, 0, "Setup AP:", false);
        row = text_wrap(2, w.ap_ssid);
        snprintf(line, sizeof(line), "pw %s", WIFI_AP_PASSWORD);
        sh1106_text(row++, 0, line, false);
        sh1106_text(row++, 0, "http://192.168.4.1", false);
        if (w.have_creds && row < 7) {
            snprintf(line, sizeof(line), "retry %s", w.ssid);
            sh1106_text(row++, 0, line, false);
        }
    } else if (w.have_creds) {
        sh1106_text(row++, 0, "Connecting to:", false);
        row = text_wrap(row, w.ssid);
    } else {
        sh1106_text(row++, 0, "WiFi not configured", false);
    }
    uint32_t t = now_ms();
    uint32_t left = screen_off_at > t ? (screen_off_at - t + 999) / 1000 : 0;
    snprintf(line, sizeof(line), "screen off in %lus", (unsigned long)left);
    sh1106_text(7, 0, line, false);
}

static void draw_grid(bool hits)
{
    char line[32], cell[8];
    // Columns: the first 3 groups that span several SFs. Other groups get one row each.
    int cols[3], ncols = 0;
    for (int g = 0; g < NGROUPS && ncols < 3; g++)
        if (groups[g].sf_max > groups[g].sf_min) cols[ncols++] = g;

    int n = snprintf(line, sizeof(line), "%s", hits ? "CD" : "PK");
    for (int k = 0; k < ncols; k++) n += snprintf(line + n, sizeof(line) - n, "%6.1f", groups[cols[k]].freq_mhz);
    sh1106_text(0, 0, line, true);

    int row = 1;
    if (ncols) {
        for (int sf = 7; sf <= 12; sf++, row++) {
            n = snprintf(line, sizeof(line), "%2d", sf);
            for (int k = 0; k < ncols; k++) {
                int ci = combo_idx[cols[k]][sf];
                if (ci < 0) snprintf(cell, sizeof(cell), "-");
                else snprintf(cell, sizeof(cell), "%s%lu", ci == lock_req ? "*" : "",
                              (unsigned long)(hits ? stats[ci].cad_hits : stats[ci].pkts));
                n += snprintf(line + n, sizeof(line) - n, "%6s", cell);
            }
            sh1106_text(row, 0, line, false);
        }
    }
    for (int g = 0; g < NGROUPS && row < 8; g++) {
        if (groups[g].sf_max > groups[g].sf_min) continue;
        int ci = combo_idx[g][groups[g].sf_min];
        snprintf(cell, sizeof(cell), "%s%lu", ci == lock_req ? "*" : "",
                 (unsigned long)(hits ? stats[ci].cad_hits : stats[ci].pkts));
        snprintf(line, sizeof(line), "%-4.4s %7.3f S%-2u %4s", groups[g].name, groups[g].freq_mhz,
                 groups[g].sf_min, cell);
        sh1106_text(row++, 0, line, false);
    }
}

// wM-Bus: meters with the most telegrams first
static void draw_meters(void)
{
    char line[40];
    int idx[MAX_METERS], n = 0;
    xSemaphoreTake(meters_mx, portMAX_DELAY);
    for (int i = 0; i < nmeters; i++) idx[n++] = i;
    for (int i = 1; i < n; i++)  // insertion sort by count, descending
        for (int j = i; j > 0 && meters[idx[j]].count > meters[idx[j - 1]].count; j--) {
            int tmp = idx[j];
            idx[j] = idx[j - 1];
            idx[j - 1] = tmp;
        }
    snprintf(line, sizeof(line), "wM-Bus meters: %d", nmeters);
    sh1106_text(0, 0, line, true);
    if (!n) {
        snprintf(line, sizeof(line), "listening %s", wmbus_band_name(wmbus_band()));
        sh1106_text(3, 0, line, false);
    }
    for (int k = 0; k < n && k < 7; k++) {
        const meter_t *m = &meters[idx[k]];
        // "KAM 12345678 wate  12"
        snprintf(line, sizeof(line), "%s %s %-4.4s%4lu", m->h.manuf, m->h.id, wmbus_type_name(m->h.type),
                 (unsigned long)(m->count > 9999 ? 9999 : m->count));
        sh1106_text(k + 1, 0, line, false);
    }
    xSemaphoreGive(meters_mx);
}

static void draw_wmbus_stats(void)
{
    char line[32];
    sh1106_text(0, 0, "wM-Bus listen", true);
    snprintf(line, sizeof(line), "%s%s", wmbus_band_name(wmbus_band()), radio_mode == RADIO_WMBUS_ALT ? " alt" : "");
    sh1106_text(1, 0, line, false);
    snprintf(line, sizeof(line), "syncs    %7lu", (unsigned long)wm_stats.syncs);
    sh1106_text(2, 0, line, false);
    snprintf(line, sizeof(line), "OK       %7lu", (unsigned long)wm_stats.ok);
    sh1106_text(3, 0, line, false);
    snprintf(line, sizeof(line), "bad CRC  %7lu", (unsigned long)wm_stats.bad_crc);
    sh1106_text(4, 0, line, false);
    snprintf(line, sizeof(line), "bad code %7lu", (unsigned long)wm_stats.bad_code);
    sh1106_text(5, 0, line, false);
    snprintf(line, sizeof(line), "drop %lu  up %lus", (unsigned long)dropped, (unsigned long)(now_ms() / 1000));
    sh1106_text(6, 0, line, false);
    wifi_mgr_status_line(line, sizeof(line));
    sh1106_text(7, 0, line, false);
}

// Spectrum: peak-hold bars (dim) over the latest sweep, -125..-45 dBm
static void draw_spectrum(void)
{
    char line[40];
    spectrum_info_t si;
    spectrum_get_info(&si);
    snprintf(line, sizeof(line), "%.2f-%.2f", si.start_mhz, si.start_mhz + (si.n - 1) * si.step_khz / 1000.0f);
    sh1106_text(0, 0, line, true);
    const int8_t *pk = spectrum_peak(), *cur = spectrum_cur();
    for (int x = 0; x < 128; x++) {
        int b0 = x * si.n / 128, b1 = (x + 1) * si.n / 128;
        if (b1 <= b0) b1 = b0 + 1;
        int p = -128, c = -128;
        for (int b = b0; b < b1 && b < si.n; b++) {
            if (pk[b] > p) p = pk[b];
            if (cur[b] > c) c = cur[b];
        }
        int hp = (p + 125) * 54 / 80, hc = (c + 125) * 54 / 80;  // 80 dB over 54 px
        if (hp > 54) hp = 54;
        if (hc > 54) hc = 54;
        if (hp > 0) sh1106_vline(x, 63 - hp, 63 - hp);  // peak hold: a dot
        if (hc > 0) sh1106_vline(x, 63 - hc, 63);       // current: a bar
    }
}

static void draw_spectrum_top(void)
{
    char line[40];
    spectrum_info_t si;
    spectrum_get_info(&si);
    sh1106_text(0, 0, "Most active (bursts)", true);
    int top[7];
    int k = spectrum_top(top, 7);
    if (!k) sh1106_text(3, 0, "no bursts yet", false);
    for (int i = 0; i < k; i++) {
        snprintf(line, sizeof(line), "%.3f %5u %4d", si.start_mhz + top[i] * si.step_khz / 1000.0f,
                 spectrum_hits()[top[i]], spectrum_peak()[top[i]]);
        sh1106_text(i + 1, 0, line, false);
    }
}

static void draw_spectrum_stats(void)
{
    char line[40];
    spectrum_info_t si;
    spectrum_get_info(&si);
    sh1106_text(0, 0, "Spectrum scan", true);
    snprintf(line, sizeof(line), "%.3f-%.3f", si.start_mhz, si.start_mhz + (si.n - 1) * si.step_khz / 1000.0f);
    sh1106_text(1, 0, line, false);
    snprintf(line, sizeof(line), "%d kHz, %d bins", si.step_khz, si.n);
    sh1106_text(2, 0, line, false);
    snprintf(line, sizeof(line), "sweeps %lu", (unsigned long)si.sweeps);
    sh1106_text(3, 0, line, false);
    snprintf(line, sizeof(line), "%.0f ms/sweep", si.sweep_ms);
    sh1106_text(4, 0, line, false);
    snprintf(line, sizeof(line), "floor %.0f dBm", spectrum_floor());
    sh1106_text(5, 0, line, false);
    snprintf(line, sizeof(line), "up %lus", (unsigned long)(now_ms() / 1000));
    sh1106_text(6, 0, line, false);
    wifi_mgr_status_line(line, sizeof(line));
    sh1106_text(7, 0, line, false);
}

static void draw_list(const char *title, char lines[][40], int k, const char *empty)
{
    sh1106_text(0, 0, title, true);
    if (!k) sh1106_text(3, 0, empty, false);
    for (int i = 0; i < k && i < 7; i++) sh1106_text(i + 1, 0, lines[i], false);
}

static void draw_fsk_stats(void)
{
    char line[40];
    if (radio_mode == RADIO_SENSORS) {
        sh1106_text(0, 0, "868.3 sensors", true);
        snprintf(line, sizeof(line), "rate %.21s", sensors_rate_name(sensors_current_rate()));
        sh1106_text(1, 0, line, false);
        snprintf(line, sizeof(line), "syncs   %8lu", (unsigned long)sensors_stats.syncs);
        sh1106_text(2, 0, line, false);
        snprintf(line, sizeof(line), "valid   %8lu", (unsigned long)sensors_stats.frames);
        sh1106_text(3, 0, line, false);
        snprintf(line, sizeof(line), "unknown %8lu", (unsigned long)sensors_stats.unknown);
        sh1106_text(4, 0, line, false);
        snprintf(line, sizeof(line), "sensors %8d", sensors_count());
        sh1106_text(5, 0, line, false);
    } else {
        sh1106_text(0, 0, "Z-Wave listen", true);
        sh1106_text(1, 0, zwave_profile_name(), false);
        snprintf(line, sizeof(line), "syncs   %8lu", (unsigned long)zwave_stats.syncs);
        sh1106_text(2, 0, line, false);
        snprintf(line, sizeof(line), "valid   %8lu", (unsigned long)zwave_stats.frames);
        sh1106_text(3, 0, line, false);
        snprintf(line, sizeof(line), "bad chk %8lu", (unsigned long)zwave_stats.bad_check);
        sh1106_text(4, 0, line, false);
        snprintf(line, sizeof(line), "nodes   %8d", zwave_node_count());
        sh1106_text(5, 0, line, false);
    }
    snprintf(line, sizeof(line), "up %lus", (unsigned long)(now_ms() / 1000));
    sh1106_text(6, 0, line, false);
    wifi_mgr_status_line(line, sizeof(line));
    sh1106_text(7, 0, line, false);
}

static void draw_stats(void)
{
    char line[32];
    uint32_t checks = 0, hits = 0, miss = 0;
    for (int i = 0; i < ncombos; i++) {
        checks += stats[i].checks;
        hits += stats[i].cad_hits;
        miss += stats[i].rx_miss;
    }
    uint32_t t = now_ms();
    sh1106_text(0, 0, "Scanner", true);
    int lr = lock_req;
    if (lr >= 0) snprintf(line, sizeof(line), "LOCK %.3f SF%u", combos[lr].cfg.freq_mhz, combos[lr].cfg.sf);
    else snprintf(line, sizeof(line), "SCAN %d settings", ncombos);
    sh1106_text(1, 0, line, false);
    snprintf(line, sizeof(line), "CAD/s    %6.0f", cad_rate);
    sh1106_text(2, 0, line, false);
    snprintf(line, sizeof(line), "CAD hits %6lu", (unsigned long)hits);
    sh1106_text(3, 0, line, false);
    snprintf(line, sizeof(line), "packets  %6lu", (unsigned long)total_pkts);
    sh1106_text(4, 0, line, false);
    snprintf(line, sizeof(line), "rx miss  %6lu", (unsigned long)miss);
    sh1106_text(5, 0, line, false);
    snprintf(line, sizeof(line), "drop %lu  up %lus", (unsigned long)dropped, (unsigned long)(t / 1000));
    sh1106_text(6, 0, line, false);
    wifi_mgr_status_line(line, sizeof(line));
    sh1106_text(7, 0, line, false);
}

static void draw(void)
{
    sh1106_clear();
    switch (page) {
    case 0: draw_info(); break;
    case 1:
        if (radio_mode == RADIO_SENSORS || radio_mode == RADIO_ZWAVE) {
            char lines[7][40];
            if (radio_mode == RADIO_SENSORS)
                draw_list("Sensors", lines, sensors_lines(lines, 7, now_ms()), "listening 868.3...");
            else
                draw_list("Z-Wave nodes", lines, zwave_lines(lines, 7), "listening...");
        } else if (radio_mode == RADIO_SPECTRUM) draw_spectrum();
        else if (IS_WMBUS(radio_mode)) draw_meters();
        else draw_grid(false);
        break;
    case 2:
        if (radio_mode == RADIO_SENSORS || radio_mode == RADIO_ZWAVE) draw_fsk_stats();
        else if (radio_mode == RADIO_SPECTRUM) draw_spectrum_top();
        else if (IS_WMBUS(radio_mode)) draw_wmbus_stats();
        else draw_grid(true);
        break;
    case 3:
        if (radio_mode == RADIO_SPECTRUM) {
            draw_spectrum_stats();
            break;
        }
        sh1106_text(0, 0, radio_mode == RADIO_LORA ? "Last packet" : IS_WMBUS(radio_mode) ? "Last telegram" : "Last frame",
                    true);
        for (int i = 0; i < 4; i++) sh1106_text(2 + i + (i > 1), 0, last[i], false);
        break;
    default:
        if (radio_mode == RADIO_SPECTRUM) draw_spectrum_stats();
        else if (radio_mode == RADIO_SENSORS || radio_mode == RADIO_ZWAVE) draw_fsk_stats();
        else if (IS_WMBUS(radio_mode)) draw_wmbus_stats();
        else draw_stats();
        break;
    }
    sh1106_flush();
}

// ---------------- Button ----------------
static void poll_button(void)
{
    static bool prev = true;
    static uint32_t down_at = 0;
    bool lvl = gpio_get_level(PIN_BTN);
    if (prev && !lvl) down_at = now_ms();
    if (!prev && lvl) {
        uint32_t held = now_ms() - down_at;
        if (held > 5000) {
            printf("* BOOT held >5 s: erasing Wi-Fi credentials, rebooting into setup AP\n");
            wifi_mgr_forget();
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_restart();
        } else if (held > 800) {
            screen_wake();
            if (radio_mode != RADIO_LORA) app_set_lock(-1, "button");  // logs that lock is LoRa-only
            else if (lock_req >= 0) app_set_lock(-1, "button");
            else app_set_lock(last_pkt >= 0 ? last_pkt : (last_hit >= 0 ? last_hit : ncombos - 1), "button");
        } else if (held > 30) {
            // First press only wakes the screen; later presses cycle the pages
            if (oled_on) page = (page + 1) % NPAGES;
            screen_wake();
        }
    }
    prev = lvl;
}

// ---------------- UI task ----------------
static void ui_task(void *arg)
{
    static pkt_evt_t evt;
    oled_ok = sh1106_init(PIN_SDA, PIN_SCL, OLED_ADDR) == ESP_OK;
    if (oled_ok) {
        oled_on = true;
        screen_off_at = now_ms() + SCREEN_ON_MS;
    }
    if (!oled_ok) ESP_LOGE(TAG, "OLED not found, continuing with console only");

    gpio_config_t btn = {
        .pin_bit_mask = 1ULL << PIN_BTN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&btn);

    while (radio_state == 0) vTaskDelay(pdMS_TO_TICKS(10));
    if (radio_state < 0) {
        ESP_LOGE(TAG, "radio init failed - check wiring");
        if (oled_ok) {
            sh1106_text(0, 0, "ExploreLora", true);
            sh1106_text(3, 0, "RADIO FAIL", false);
            sh1106_text(4, 0, "check wiring", false);
            sh1106_flush();
        }
        vTaskDelete(NULL);
        return;
    }

    printf("ExploreLora CAD scanner: %d settings\n", ncombos);
    for (int g = 0; g < NGROUPS; g++)
        printf("  noise floor %-10s %.3f MHz BW%.0f: %.1f dBm\n", groups[g].name, groups[g].freq_mhz,
               groups[g].bw_khz, noise_floor[g]);
    for (int i = 0; i < ncombos; i++)
        printf("  %-10s %.3f MHz BW%.0f SF%u sync 0x%02X preamble %u (%.1f ms)\n", combos[i].cfg.name,
               combos[i].cfg.freq_mhz, combos[i].cfg.bw_khz, combos[i].cfg.sf, combos[i].cfg.sync,
               combos[i].cfg.preamble, sx1276_preamble_ms(&combos[i].cfg));

    uint32_t last_draw = 0, last_summary = now_ms(), last_rate = now_ms(), prev_checks = 0;
    for (;;) {
        if (xQueueReceive(pkt_q, &evt, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (evt.kind == EVT_MISS) log_miss(&evt);
            else if (evt.kind == EVT_WMBUS) log_wmbus(&evt);
            else if (evt.kind == EVT_SENSOR) log_sensor(&evt);
            else if (evt.kind == EVT_ZWAVE) log_zwave(&evt);
            else log_packet(&evt);
            lb_flush();
        }
        poll_button();
        uint32_t t = now_ms();
        if (t - last_rate >= 1000) {
            uint32_t checks = 0;
            for (int i = 0; i < ncombos; i++) checks += stats[i].checks;
            cad_rate = (checks - prev_checks) * 1000.0f / (t - last_rate);
            prev_checks = checks;
            last_rate = t;
        }
        if (oled_on && (int32_t)(t - screen_off_at) >= 0) {
            sh1106_power(false);
            oled_on = false;
            printf("* OLED off to save power (press BOOT to wake)\n");
        }
        if (oled_on && t - last_draw >= DRAW_MS) {
            last_draw = t;
            draw();
        }
        if (t - last_summary >= SUMMARY_MS) {
            print_summary(t - last_summary);
            last_summary = t;
        }
    }
}

// ---------------- Main ----------------
void app_main(void)
{
    build_combos();
    pkt_q = xQueueCreate(8, sizeof(pkt_evt_t));
    web_log_init();
    meters_mx = xSemaphoreCreateMutex();
    sensors_init();
    zwave_init();
    wifi_mgr_start();  // non-blocking; falls back to the setup AP (also inits NVS)
    load_mode();
    web_start();
    ota_start_verify(app_healthy);
    // Radio on core 1 at high priority; UI (console, I2C, button) and Wi-Fi on core 0
    xTaskCreatePinnedToCore(radio_task, "radio", 4096, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(ui_task, "ui", 6144, NULL, 5, NULL, 0);
}
