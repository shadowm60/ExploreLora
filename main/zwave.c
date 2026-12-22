#include "zwave.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "sx1276.h"

zwave_stats_t zwave_stats;

// ---------------- Radio ----------------
// Frames: preamble 0x55.., SOF 0xF0, then HomeID(4) Src(1) FC(2) Len(1) Dst(1) payload FCS.
// Sources disagree on which FSK tone is a '1' as seen by this chip, so both polarities are
// tried; the first frame with a valid checksum fixes the polarity for that data rate.
typedef struct {
    int rate;  // 0 = R2, 1 = R3
    float freq_mhz, bps, fdev;
    uint8_t rxbw_reg;
    int inverted;
    const char *name;
} profile_t;

static const profile_t PROFILES[] = {
    {0, 868.40f, 40000.0f, 20000.0f, 0x03, 0, "R2 40k 868.40"},       // 62.5 kHz SSB
    {0, 868.40f, 40000.0f, 20000.0f, 0x03, 1, "R2 40k 868.40 (inv)"},
    {1, 869.85f, 100000.0f, 29000.0f, 0x02, 0, "R3 100k 869.85"},     // 125 kHz SSB
    {1, 869.85f, 100000.0f, 29000.0f, 0x02, 1, "R3 100k 869.85 (inv)"},
};
#define NPROFILES (int)(sizeof(PROFILES) / sizeof(PROFILES[0]))
#define DWELL_US  (4 * 1000 * 1000)

static int s_prof = 0;
static int64_t s_since = 0;
static int s_learned[2] = {-1, -1};  // polarity per rate once a valid frame was seen

static void start_profile(int i)
{
    const profile_t *p = &PROFILES[i];
    s_prof = i;
    s_since = esp_timer_get_time();
    sx1276_fsk_cfg_t c = {
        .freq_mhz = p->freq_mhz,
        .bitrate = p->bps,
        .fdev_hz = p->fdev,
        .rxbw_reg = p->rxbw_reg,
        .sync = {p->inverted ? 0xAA : 0x55, p->inverted ? 0x0F : 0xF0},
        .sync_len = 2,
    };
    sx1276_enter_fsk(&c);
}

static int next_profile(int i)
{
    for (int k = 1; k <= NPROFILES; k++) {
        int j = (i + k) % NPROFILES;
        int learned = s_learned[PROFILES[j].rate];
        if (learned < 0 || learned == PROFILES[j].inverted) return j;
    }
    return i;
}

void zwave_start(void) { start_profile(0); }
const char *zwave_profile_name(void) { return PROFILES[s_prof].name; }

static uint16_t crc16_1d0f(const uint8_t *d, size_t n)
{
    uint16_t c = 0x1D0F;
    while (n--) {
        c ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
    }
    return c;
}

static bool check_ok(const uint8_t *b, size_t len, int rate)
{
    if (rate == 0) {  // R1/R2: XOR of all bytes, starting from 0xFF
        uint8_t x = 0xFF;
        for (size_t i = 0; i < len - 1; i++) x ^= b[i];
        return x == b[len - 1];
    }
    return crc16_1d0f(b, len - 2) == ((b[len - 2] << 8) | b[len - 1]);  // R3: CRC-CCITT, init 0x1D0F
}

int zwave_poll(zwave_frame_t *f)
{
    if (esp_timer_get_time() - s_since >= DWELL_US) start_profile(next_profile(s_prof));
    float rssi;
    if (!sx1276_fsk_sync(&rssi)) return 0;
    zwave_stats.syncs++;

    const profile_t *p = &PROFILES[s_prof];
    int ms_per_64 = (int)(64 * 8 * 1000 / p->bps) + 1;
    int result = -1;
    if (sx1276_fsk_read(f->data, 8, ms_per_64 + 5) != 8) goto out;
    if (p->inverted)
        for (int i = 0; i < 8; i++) f->data[i] = ~f->data[i];

    size_t len = f->data[7];
    size_t min = p->rate ? 11 : 10, max = p->rate ? ZWAVE_MAX_FRAME : 64;
    if (len < min || len > max) {
        zwave_stats.bad_len++;
        goto out;
    }
    if (sx1276_fsk_read(f->data + 8, len - 8, ms_per_64 * 3 + 5) != (int)(len - 8)) goto out;
    if (p->inverted)
        for (size_t i = 8; i < len; i++) f->data[i] = ~f->data[i];
    if (!check_ok(f->data, len, p->rate)) {
        zwave_stats.bad_check++;
        goto out;
    }
    s_learned[p->rate] = p->inverted;
    f->rate = p->rate;
    f->rssi = rssi;
    f->len = len;
    zwave_stats.frames++;
    result = 1;
out:
    sx1276_fsk_restart();
    return result;
}

// ---------------- Node table ----------------
#define MAX_NODES 64

typedef struct {
    uint32_t home;
    uint8_t node;
    uint32_t count;
    float rssi;
    uint32_t last_ms;
    uint8_t last_cc;   // 0 = none seen
    uint8_t rates;     // bit 0 = R2, bit 1 = R3
    bool secure;       // S0/S2 encapsulated traffic seen
} node_t;

static node_t s_nodes[MAX_NODES];
static int s_nn = 0;
static SemaphoreHandle_t s_mx;

void zwave_init(void) { s_mx = xSemaphoreCreateMutex(); }

static const char *cc_name(uint8_t cc)
{
    switch (cc) {
    case 0x00: return "NO_OPERATION";
    case 0x01: return "PROTOCOL";
    case 0x20: return "BASIC";
    case 0x25: return "SWITCH_BINARY";
    case 0x26: return "SWITCH_MULTILEVEL";
    case 0x30: return "SENSOR_BINARY";
    case 0x31: return "SENSOR_MULTILEVEL";
    case 0x32: return "METER";
    case 0x40: return "THERMOSTAT_MODE";
    case 0x43: return "THERMOSTAT_SETPOINT";
    case 0x5A: return "DEVICE_RESET_LOCALLY";
    case 0x5E: return "ZWAVEPLUS_INFO";
    case 0x60: return "MULTI_CHANNEL";
    case 0x70: return "CONFIGURATION";
    case 0x71: return "NOTIFICATION";
    case 0x72: return "MANUFACTURER_SPECIFIC";
    case 0x80: return "BATTERY";
    case 0x84: return "WAKE_UP";
    case 0x85: return "ASSOCIATION";
    case 0x86: return "VERSION";
    case 0x8E: return "MULTI_CHANNEL_ASSOCIATION";
    case 0x98: return "SECURITY (S0, encrypted)";
    case 0x9F: return "SECURITY_2 (S2, encrypted)";
    default: return "?";
    }
}

static node_t *node_update(uint32_t home, uint8_t node, float rssi, uint32_t t, uint8_t cc, int rate, bool secure)
{
    xSemaphoreTake(s_mx, portMAX_DELAY);
    node_t *e = NULL;
    for (int i = 0; i < s_nn; i++)
        if (s_nodes[i].home == home && s_nodes[i].node == node) e = &s_nodes[i];
    if (!e && s_nn < MAX_NODES) {
        e = &s_nodes[s_nn++];
        memset(e, 0, sizeof(*e));
        e->home = home;
        e->node = node;
    }
    if (e) {
        e->count++;
        e->rssi = rssi;
        e->last_ms = t;
        if (cc) e->last_cc = cc;
        e->rates |= 1 << rate;
        e->secure |= secure;
    }
    xSemaphoreGive(s_mx);
    return e;
}

int zwave_node_count(void) { return s_nn; }

// ---------------- Decoding (UI task) ----------------
void zwave_handle(const zwave_frame_t *f, uint32_t t, char *log, size_t logsz, char last[4][22])
{
    const uint8_t *b = f->data;
    uint32_t home = ((uint32_t)b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
    // R2: HomeID(4) Src FC0 FC1 Len Dst payload; sequence number in FC1 low nibble.
    // R3: HomeID(4) Src FC0 FC1 Len Seq Dst payload (G.9959 100k format; not verified on air here).
    bool r3 = f->rate == 1;
    uint8_t src = b[4], fc0 = b[5], dst = r3 ? b[9] : b[8];
    unsigned seq = r3 ? b[8] : (b[6] & 0x0F);
    int htype = fc0 & 0x0F;
    bool routed = fc0 & 0x80;
    size_t fcs = f->rate ? 2 : 1, end = f->len - fcs;

    const char *tname = htype == 1 ? "singlecast" : htype == 2 ? "multicast" : htype == 3 ? "ack" : htype == 8 ? "routed" : "?";
    size_t hdr = r3 ? 10 : 9;
    size_t pay = htype == 2 ? hdr + 29 : hdr;  // multicast: control byte + 29-byte node mask after Dst position
    uint8_t cc = 0, cmd = 0;
    bool have_cc = htype != 3 && !routed && htype != 8 && pay < end;
    if (have_cc) {
        cc = b[pay];
        cmd = pay + 1 < end ? b[pay + 1] : 0;
    }
    bool secure = have_cc && (cc == 0x98 || cc == 0x9F);
    node_t *e = node_update(home, src, f->rssi, t, cc, f->rate, secure);

    int o = snprintf(log, logsz, "[%lu] Z-Wave %s home=%08lX src=%u -> dst=%s%u type=%s seq=%u%s", (unsigned long)(t / 1000),
                     f->rate ? "R3" : "R2", (unsigned long)home, src, htype == 2 ? "multicast/" : "", htype == 2 ? 0 : dst,
                     tname, seq, (fc0 & 0x40) ? " ack_req" : "");
    if (have_cc) o += snprintf(log + o, logsz - o, " CC=0x%02X %s cmd=0x%02X", cc, cc_name(cc), cmd);
    else if (routed || htype == 8) o += snprintf(log + o, logsz - o, " (routed: payload after routing header)");
    o += snprintf(log + o, logsz - o, " RSSI=%.0f len=%u (#%lu from this node)\n  hex: ", f->rssi, (unsigned)f->len,
                  (unsigned long)(e ? e->count : 0));
    for (size_t i = 0; i < f->len && o < (int)logsz - 3; i++) o += snprintf(log + o, logsz - o, "%02X", b[i]);
    snprintf(log + o, logsz - o, "\n");

    snprintf(last[0], 22, "Z-Wave %s %ddBm", f->rate ? "R3" : "R2", (int)f->rssi);
    snprintf(last[1], 22, "home %08lX", (unsigned long)home);
    snprintf(last[2], 22, "node %u -> %u", src, dst);
    snprintf(last[3], 22, "%.21s", have_cc ? cc_name(cc) : tname);
}

int zwave_json(char *buf, size_t size, uint32_t now)
{
    int o = snprintf(buf, size,
                     "{\"syncs\":%lu,\"frames\":%lu,\"bad_len\":%lu,\"bad_check\":%lu,\"profile\":\"%s\","
                     "\"polarity\":[%d,%d],\"nodes\":[",
                     (unsigned long)zwave_stats.syncs, (unsigned long)zwave_stats.frames,
                     (unsigned long)zwave_stats.bad_len, (unsigned long)zwave_stats.bad_check, zwave_profile_name(),
                     s_learned[0], s_learned[1]);
    xSemaphoreTake(s_mx, portMAX_DELAY);
    for (int i = 0; i < s_nn && o < (int)size - 200; i++) {
        const node_t *n = &s_nodes[i];
        o += snprintf(buf + o, size - o,
                      "%s{\"home\":\"%08lX\",\"node\":%u,\"count\":%lu,\"rssi\":%.0f,\"ago_s\":%lu,\"last_cc\":\"%s\","
                      "\"rates\":\"%s%s%s\",\"secure\":%s}",
                      i ? "," : "", (unsigned long)n->home, n->node, (unsigned long)n->count, n->rssi,
                      (unsigned long)((now - n->last_ms) / 1000), n->last_cc ? cc_name(n->last_cc) : "",
                      (n->rates & 1) ? "R2" : "", (n->rates & 3) == 3 ? "+" : "", (n->rates & 2) ? "R3" : "",
                      n->secure ? "true" : "false");
    }
    xSemaphoreGive(s_mx);
    o += snprintf(buf + o, size - o, "]}");
    return o < (int)size ? o : (int)size - 1;
}

int zwave_lines(char lines[][40], int max)
{
    xSemaphoreTake(s_mx, portMAX_DELAY);
    int k = 0;
    for (; k < s_nn && k < max; k++)
        snprintf(lines[k], 40, "%08lX n%-3u x%lu", (unsigned long)s_nodes[k].home, s_nodes[k].node,
                 (unsigned long)s_nodes[k].count);
    xSemaphoreGive(s_mx);
    return k;
}
