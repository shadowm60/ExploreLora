#include "sensors.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "sx1276.h"

sensors_stats_t sensors_stats;

// ---------------- Radio ----------------
// All of these send "aa aa .. 2d d4" + data on 868.3 MHz FSK. They differ in data rate,
// so the receiver cycles through the rates.
typedef struct {
    float bps;
    const char *name;
} rate_t;

static const rate_t RATES[] = {
    {17241.0f, "17.24 kbit/s (LaCrosse TX29 etc., Fine Offset/Ecowitt)"},
    {9579.0f, "9.58 kbit/s (LaCrosse TX35 etc.)"},
    {8064.0f, "8.06 kbit/s (Bresser)"},
};
#define NRATES   (int)(sizeof(RATES) / sizeof(RATES[0]))
#define DWELL_US (8 * 1000 * 1000)  // per rate; LaCrosse sends every ~4 s, Bresser ~12 s

static int s_rate = 0;
static int64_t s_rate_since = 0;
static int64_t s_last_unknown = 0;

static void start_rate(int r)
{
    s_rate = r;
    s_rate_since = esp_timer_get_time();
    sx1276_fsk_cfg_t c = {
        .freq_mhz = 868.3f,
        .bitrate = RATES[r].bps,
        .fdev_hz = 30000.0f,
        .rxbw_reg = 0x0A,  // 100 kHz single-sideband: deviations of these sensors vary a lot
        .sync = {0x2D, 0xD4},
        .sync_len = 2,
    };
    sx1276_enter_fsk(&c);
}

void sensors_start(void) { start_rate(0); }
const char *sensors_rate_name(int r) { return r >= 0 && r < NRATES ? RATES[r].name : "?"; }
int sensors_current_rate(void) { return s_rate; }

// ---------------- Checks ----------------
static uint8_t crc8_31(const uint8_t *d, size_t n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++) c = (c & 0x80) ? (c << 1) ^ 0x31 : c << 1;
    }
    return c;
}

static uint16_t crc16_ccitt(const uint8_t *d, size_t n, uint16_t c)
{
    while (n--) {
        c ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
    }
    return c;
}

static uint8_t sum8(const uint8_t *d, size_t n)
{
    uint8_t s = 0;
    while (n--) s += *d++;
    return s;
}

typedef enum { P_NONE, P_LACROSSE, P_FINEOFFSET, P_BRESSER5, P_BRESSER6 } proto_t;

// Fine Offset / Ecowitt FSK: family byte, CRC-8 (0x31) over bytes 0..L-1 at L, sum over 0..L at L+1
typedef struct {
    uint8_t family;
    int crc_at;  // 0 = try 4..20
    const char *name;
} fo_family_t;

static const fo_family_t FO[] = {
    {0x24, 15, "WH24/WH65B weather station"},
    {0x30, 5, "WH31 temperature/humidity"},
    {0x51, 12, "WH51 soil moisture"},
    {0x41, 0, "WH41 PM2.5"},
    {0x45, 0, "WH45 CO2/PM"},
    {0x57, 0, "WH57 lightning"},
};

static const fo_family_t *fo_match(const uint8_t *b, int *crc_at)
{
    for (size_t f = 0; f < sizeof(FO) / sizeof(FO[0]); f++) {
        if (b[0] != FO[f].family) continue;
        int lo = FO[f].crc_at ? FO[f].crc_at : 4, hi = FO[f].crc_at ? FO[f].crc_at : 20;
        for (int L = lo; L <= hi; L++)
            if (crc8_31(b, L) == b[L] && sum8(b, L + 1) == b[L + 1]) {
                *crc_at = L;
                return &FO[f];
            }
    }
    return NULL;
}

static proto_t classify(const uint8_t *b, int *fo_crc_at)
{
    // LaCrosse IT+: 9 start nibble, CRC-8 (0x31) over 4 bytes in byte 4
    // plus sanity checks (BCD digits, humidity <= 106) to cut false matches on noise
    if ((b[0] >> 4) == 0x9 && crc8_31(b, 4) == b[4] && (b[2] >> 4) <= 9 && (b[2] & 0x0F) <= 9 && (b[3] & 0x7F) <= 106)
        return P_LACROSSE;
    if (fo_match(b, fo_crc_at)) return P_FINEOFFSET;
    // Bresser 5-in-1: bytes 0..12 are the bitwise inverse of bytes 13..25
    bool inv = true;
    for (int i = 0; i < 13 && inv; i++) inv = (uint8_t)(b[i] ^ b[i + 13]) == 0xFF;
    if (inv) return P_BRESSER5;
    // Bresser 6-in-1: CRC-16/XMODEM over bytes 2..17 in bytes 0..1, and bytes 2..17 sum to 0xFF
    if (crc16_ccitt(b + 2, 16, 0) == ((b[0] << 8) | b[1]) && sum8(b + 2, 16) == 0xFF) return P_BRESSER6;
    return P_NONE;
}

int sensors_poll(uint8_t *buf, float *rssi, int *rate_idx)
{
    if (esp_timer_get_time() - s_rate_since >= DWELL_US) start_rate((s_rate + 1) % NRATES);
    if (!sx1276_fsk_sync(rssi)) return 0;
    sensors_stats.syncs++;

    int timeout_ms = (int)(SENSOR_FRAME_LEN * 8 * 1000 / RATES[s_rate].bps) + 10;
    int n = sx1276_fsk_read(buf, SENSOR_FRAME_LEN, timeout_ms);
    sx1276_fsk_restart();
    if (n < SENSOR_FRAME_LEN) return 0;
    *rate_idx = s_rate;

    int fo_at;
    if (classify(buf, &fo_at) != P_NONE) {
        sensors_stats.frames++;
        return 1;
    }
    // Unknown, but strong enough to be a real transmission: report at most every 2 s
    int64_t now = esp_timer_get_time();
    if (*rssi > -95.0f && now - s_last_unknown > 2000000) {
        s_last_unknown = now;
        sensors_stats.unknown++;
        return 1;
    }
    return 0;
}

// ---------------- Sensor table ----------------
#define MAX_SENSORS 32

typedef struct {
    const char *proto;   // long name
    const char *shortn;  // 4-char name for the OLED
    uint32_t id;
    int channel;         // -1 = none
    float temp;          // NAN = none
    int hum;             // -1 = none
    int batt_low;        // -1 = unknown
    uint32_t count;
    float rssi;
    uint32_t last_ms;
    int rate;
    char detail[40];
} sensor_t;

static sensor_t s_tab[MAX_SENSORS];
static int s_n = 0;
static SemaphoreHandle_t s_mx;

void sensors_init(void) { s_mx = xSemaphoreCreateMutex(); }

static void lock(void) { xSemaphoreTake(s_mx, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_mx); }

static sensor_t *update(const sensor_t *in)
{
    lock();
    sensor_t *e = NULL;
    for (int i = 0; i < s_n; i++)
        if (s_tab[i].proto == in->proto && s_tab[i].id == in->id && s_tab[i].channel == in->channel) e = &s_tab[i];
    if (!e && s_n < MAX_SENSORS) {
        e = &s_tab[s_n++];
        memset(e, 0, sizeof(*e));
    }
    if (e) {
        uint32_t count = e->count + 1;
        *e = *in;
        e->count = count;
    }
    unlock();
    return e;
}

int sensors_count(void) { return s_n; }

// ---------------- Decoding (UI task) ----------------
void sensors_handle(const uint8_t *b, int rate, float rssi, uint32_t t, char *log, size_t logsz, char last[4][22])
{
    sensor_t s = {.channel = -1, .temp = NAN, .hum = -1, .batt_low = -1, .rssi = rssi, .last_ms = t, .rate = rate};
    int fo_at = 0;
    proto_t p = classify(b, &fo_at);
    int o = 0;

    switch (p) {
    case P_LACROSSE: {
        // SSSS DDDD | DDNx TTTT | TTTT TTTT | WHHH HHHH | CRC   (T = 3 BCD digits of (temp+40)*10)
        s.proto = "LaCrosse IT+";
        s.shortn = "LaCr";
        s.id = ((b[0] & 0x0F) << 2) | (b[1] >> 6);
        int new_batt = (b[1] >> 5) & 1;
        s.temp = ((b[1] & 0x0F) * 100 + (b[2] >> 4) * 10 + (b[2] & 0x0F)) / 10.0f - 40.0f;
        int h = b[3] & 0x7F;
        s.hum = h <= 100 ? h : -1;  // 106 = sensor has no hygrometer
        s.batt_low = b[3] >> 7;
        snprintf(s.detail, sizeof(s.detail), "%snew battery flag %d", rate == 1 ? "TX35-type, " : "", new_batt);
        break;
    }
    case P_FINEOFFSET: {
        const fo_family_t *f = fo_match(b, &fo_at);
        s.proto = "Fine Offset/Ecowitt";
        s.id = b[1];
        if (b[0] == 0x30) {  // WH31: FF II BC CT TT HH crc sum (C = channel-1, B = battery low)
            s.shortn = "WH31";
            s.channel = ((b[2] >> 4) & 7) + 1;
            s.batt_low = (b[2] >> 3) & 1;
            s.temp = (((b[2] & 3) << 8) | b[3]) / 10.0f - 40.0f;
            s.hum = b[4];
        } else if (b[0] == 0x24) {  // WH24/WH65B: temperature 11 bits offset 400 in 0.1 C, humidity byte 5
            s.shortn = "WH24";
            s.batt_low = (b[3] >> 3) & 1;
            s.temp = ((((b[3] & 7) << 8) | b[4]) - 400) / 10.0f;
            s.hum = b[5];
        } else {
            s.shortn = "FOff";
        }
        snprintf(s.detail, sizeof(s.detail), "%s (0x%02X)", f ? f->name : "?", b[0]);
        break;
    }
    case P_BRESSER5: {
        // The second half (bytes 13..25) holds the data; temperature/humidity are BCD.
        // Field positions follow rtl_433 and are not verified on real hardware here.
        s.proto = "Bresser 5-in-1";
        s.shortn = "Br5";
        s.id = b[14];
        int traw = (b[20] & 0x0F) + ((b[20] >> 4) * 10) + (b[21] & 0x0F) * 100;
        if (b[25] & 0x0F) traw = -traw;
        s.temp = traw / 10.0f;
        s.hum = (b[22] & 0x0F) + (b[22] >> 4) * 10;
        snprintf(s.detail, sizeof(s.detail), "temp/hum decode unverified");
        break;
    }
    case P_BRESSER6:
        s.proto = "Bresser 6-in-1";
        s.shortn = "Br6";
        s.id = ((uint32_t)b[2] << 24) | (b[3] << 16) | (b[4] << 8) | b[5];
        snprintf(s.detail, sizeof(s.detail), "fields not decoded yet");
        break;
    default:
        o += snprintf(log + o, logsz - o, "[%lu] unknown 868.3 FSK frame at %s, RSSI=%.0f\n  hex: ", (unsigned long)(t / 1000),
                      RATES[rate].name, rssi);
        for (int i = 0; i < SENSOR_FRAME_LEN && o < (int)logsz - 3; i++) o += snprintf(log + o, logsz - o, "%02X", b[i]);
        snprintf(log + o, logsz - o, "\n");
        return;
    }

    sensor_t *e = update(&s);
    o += snprintf(log + o, logsz - o, "[%lu] %s id=%lu", (unsigned long)(t / 1000), s.proto, (unsigned long)s.id);
    if (s.channel >= 0) o += snprintf(log + o, logsz - o, " ch=%d", s.channel);
    if (!isnan(s.temp)) o += snprintf(log + o, logsz - o, " temp=%.1fC", s.temp);
    if (s.hum >= 0) o += snprintf(log + o, logsz - o, " hum=%d%%", s.hum);
    if (s.batt_low >= 0) o += snprintf(log + o, logsz - o, " batt=%s", s.batt_low ? "LOW" : "ok");
    o += snprintf(log + o, logsz - o, " RSSI=%.0f rate=%.0f %s (#%lu)\n  hex: ", rssi, RATES[rate].bps, s.detail,
                  (unsigned long)(e ? e->count : 0));
    for (int i = 0; i < SENSOR_FRAME_LEN && o < (int)logsz - 3; i++) o += snprintf(log + o, logsz - o, "%02X", b[i]);
    snprintf(log + o, logsz - o, "\n");

    snprintf(last[0], 22, "%s %lu", s.shortn, (unsigned long)s.id);
    if (!isnan(s.temp)) snprintf(last[1], 22, "%.1f C  %d%%", s.temp, s.hum);
    else last[1][0] = 0;
    snprintf(last[2], 22, "%d dBm", (int)rssi);
    snprintf(last[3], 22, "%.21s", s.detail);
}

int sensors_json(char *buf, size_t size, uint32_t now)
{
    int o = snprintf(buf, size, "{\"syncs\":%lu,\"frames\":%lu,\"unknown\":%lu,\"rate\":\"%s\",\"list\":[",
                     (unsigned long)sensors_stats.syncs, (unsigned long)sensors_stats.frames,
                     (unsigned long)sensors_stats.unknown, RATES[s_rate].name);
    lock();
    for (int i = 0; i < s_n && o < (int)size - 300; i++) {
        const sensor_t *s = &s_tab[i];
        char temp[16] = "null";
        if (!isnan(s->temp)) snprintf(temp, sizeof(temp), "%.1f", s->temp);
        o += snprintf(buf + o, size - o,
                      "%s{\"proto\":\"%s\",\"id\":%lu,\"ch\":%d,\"temp\":%s,\"hum\":%d,\"batt_low\":%d,\"count\":%lu,"
                      "\"rssi\":%.0f,\"ago_s\":%lu,\"rate\":%.0f,\"detail\":\"%s\"}",
                      i ? "," : "", s->proto, (unsigned long)s->id, s->channel, temp, s->hum, s->batt_low,
                      (unsigned long)s->count, s->rssi, (unsigned long)((now - s->last_ms) / 1000),
                      RATES[s->rate].bps, s->detail);
    }
    unlock();
    o += snprintf(buf + o, size - o, "]}");
    return o < (int)size ? o : (int)size - 1;
}

int sensors_lines(char lines[][40], int max, uint32_t now)
{
    lock();
    int idx[MAX_SENSORS], n = 0;
    for (int i = 0; i < s_n; i++) idx[n++] = i;
    for (int i = 1; i < n; i++)  // most recently heard first
        for (int j = i; j > 0 && s_tab[idx[j]].last_ms > s_tab[idx[j - 1]].last_ms; j--) {
            int t = idx[j];
            idx[j] = idx[j - 1];
            idx[j - 1] = t;
        }
    int k = 0;
    for (; k < n && k < max; k++) {
        const sensor_t *s = &s_tab[idx[k]];
        if (!isnan(s->temp))
            snprintf(lines[k], 40, "%-4s%3lu %5.1fC %3d%%", s->shortn, (unsigned long)(s->id % 1000), s->temp,
                     s->hum < 0 ? 0 : s->hum);
        else
            snprintf(lines[k], 40, "%-4s %lu x%lu", s->shortn, (unsigned long)s->id, (unsigned long)s->count);
    }
    unlock();
    (void)now;
    return k;
}
