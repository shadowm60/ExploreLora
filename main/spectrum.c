#include "spectrum.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "sx1276.h"

#define BAND_MIN_MHZ 862.0f  // the RFM96 868 module's matching network is good for roughly this range
#define BAND_MAX_MHZ 871.0f
#define BURST_DB     10      // a reading this far above the bin's average counts as a burst

// Measurement bandwidth and settling time per step size. RxBw is single-sideband,
// so the filter spans about 1.25x the step and neighbouring bins overlap a little.
typedef struct {
    int step_khz;
    uint8_t rxbw_reg;  // mantissa 16, exponent in the low bits
    int settle_us;     // PLL relock + receiver start + RSSI averaging
} step_cfg_t;

static const step_cfg_t STEPS[] = {
    {10, 0x06, 900},   //   7.8 kHz
    {25, 0x05, 500},   //  15.6 kHz
    {50, 0x04, 300},   //  31.3 kHz
    {100, 0x03, 200},  //  62.5 kHz
    {200, 0x02, 150},  // 125   kHz
};

static const step_cfg_t *find_step(int khz)
{
    for (size_t i = 0; i < sizeof(STEPS) / sizeof(STEPS[0]); i++)
        if (STEPS[i].step_khz == khz) return &STEPS[i];
    return NULL;
}

static float s_start = 863.0f;
static int s_step = 50;
static int s_n = 141;  // 863.0 .. 870.0
static const step_cfg_t *s_cfg = &STEPS[2];

static int8_t s_cur[SPEC_MAX_BINS], s_peak[SPEC_MAX_BINS], s_recent[SPEC_MAX_BINS];
static float s_avg[SPEC_MAX_BINS];
static uint16_t s_hits[SPEC_MAX_BINS];
static bool s_have_avg = false;
static volatile uint32_t s_sweeps = 0;
static volatile float s_sweep_ms = 0;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_req_range = false, s_req_reset = false;
static float s_req_start;
static int s_req_step, s_req_n;

static void clear_data(void)
{
    for (int i = 0; i < SPEC_MAX_BINS; i++) {
        s_cur[i] = s_peak[i] = s_recent[i] = -128;
        s_avg[i] = -128;
        s_hits[i] = 0;
    }
    s_have_avg = false;
    s_sweeps = 0;
}

static void configure_radio(void)
{
    sx1276_fsk_cfg_t c = {
        .freq_mhz = s_start,
        .bitrate = 4800.0f,  // irrelevant: only RSSI is used
        .fdev_hz = 5000.0f,
        .rxbw_reg = s_cfg->rxbw_reg,
        .sync = {0x2D},
        .sync_len = 1,
        .fixed_gain = true,
    };
    sx1276_enter_fsk(&c);
}

void spectrum_start(void)
{
    clear_data();
    configure_radio();
}

bool spectrum_set_range(float start, float stop, int step_khz)
{
    const step_cfg_t *sc = find_step(step_khz);
    if (!sc || start < BAND_MIN_MHZ || stop > BAND_MAX_MHZ || stop <= start) return false;
    int n = (int)((stop - start) * 1000.0f / step_khz + 0.5f) + 1;
    if (n < 2 || n > SPEC_MAX_BINS) return false;
    portENTER_CRITICAL(&s_mux);
    s_req_start = start;
    s_req_step = step_khz;
    s_req_n = n;
    s_req_range = true;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

void spectrum_reset(void)
{
    portENTER_CRITICAL(&s_mux);
    s_req_reset = true;
    portEXIT_CRITICAL(&s_mux);
}

void spectrum_sweep(void)
{
    bool range = false, reset = false;
    portENTER_CRITICAL(&s_mux);
    if (s_req_range) {
        s_start = s_req_start;
        s_step = s_req_step;
        s_n = s_req_n;
        range = true;
        s_req_range = false;
    }
    reset = s_req_reset;
    s_req_reset = false;
    portEXIT_CRITICAL(&s_mux);
    if (range) {
        s_cfg = find_step(s_step);
        clear_data();
        configure_radio();
    } else if (reset) {
        clear_data();
    }

    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < s_n; i++) {
        sx1276_fsk_tune(s_start + i * s_step / 1000.0f);
        esp_rom_delay_us(s_cfg->settle_us);
        float r = sx1276_fsk_rssi();
        int8_t v = r < -128 ? -128 : (r > 0 ? 0 : (int8_t)r);
        s_cur[i] = v;
        if (v > s_peak[i]) s_peak[i] = v;
        if (v > s_recent[i]) s_recent[i] = v;
        if (!s_have_avg) {
            s_avg[i] = v;
        } else if (v > s_avg[i] + BURST_DB) {
            s_hits[i]++;
            s_avg[i] += (v - s_avg[i]) / 256.0f;  // bursts barely move the floor
        } else {
            s_avg[i] += (v - s_avg[i]) / 32.0f;
        }
    }
    s_have_avg = true;
    float ms = (esp_timer_get_time() - t0) / 1000.0f;
    s_sweep_ms = s_sweeps ? s_sweep_ms * 0.9f + ms * 0.1f : ms;
    s_sweeps++;
}

void spectrum_get_info(spectrum_info_t *o)
{
    o->start_mhz = s_start;
    o->step_khz = s_step;
    o->n = s_n;
    o->sweeps = s_sweeps;
    o->sweep_ms = s_sweep_ms;
}

const int8_t *spectrum_peak(void) { return s_peak; }
const int8_t *spectrum_cur(void) { return s_cur; }
const float *spectrum_avg(void) { return s_avg; }
const uint16_t *spectrum_hits(void) { return s_hits; }

static int add_array_i8(char *buf, size_t size, int n, const char *name, const int8_t *a)
{
    int o = snprintf(buf, size, ",\"%s\":[", name);
    for (int i = 0; i < n && o < (int)size - 8; i++) o += snprintf(buf + o, size - o, i ? ",%d" : "%d", a[i]);
    return o + snprintf(buf + o, size - o, "]");
}

int spectrum_json(char *buf, size_t size)
{
    int n = s_n;
    static int8_t recent[SPEC_MAX_BINS];
    static int8_t avg[SPEC_MAX_BINS];
    // Take the "max since last read" and clear it (a sweep in progress may lose one reading)
    for (int i = 0; i < n; i++) {
        recent[i] = s_recent[i];
        s_recent[i] = -128;
        avg[i] = (int8_t)(s_avg[i] - 0.5f);
    }
    int o = snprintf(buf, size, "{\"start\":%.3f,\"step\":%d,\"n\":%d,\"sweeps\":%lu,\"sweep_ms\":%.1f,\"floor\":%.1f",
                     s_start, s_step, n, (unsigned long)s_sweeps, s_sweep_ms, spectrum_floor());
    o += add_array_i8(buf + o, size - o, n, "recent", recent);
    o += add_array_i8(buf + o, size - o, n, "peak", s_peak);
    o += add_array_i8(buf + o, size - o, n, "avg", avg);
    o += snprintf(buf + o, size - o, ",\"hits\":[");
    for (int i = 0; i < n && o < (int)size - 10; i++) o += snprintf(buf + o, size - o, i ? ",%u" : "%u", s_hits[i]);
    o += snprintf(buf + o, size - o, "]}");
    return o < (int)size ? o : (int)size - 1;
}

int spectrum_top(int *idx, int max)
{
    int n = s_n, k = 0;
    // local maxima of the burst count (left side >= so a plateau counts once)
    for (int i = 0; i < n; i++) {
        uint16_t h = s_hits[i];
        if (!h) continue;
        if (i > 0 && s_hits[i - 1] > h) continue;
        if (i > 0 && s_hits[i - 1] == h) continue;
        if (i < n - 1 && s_hits[i + 1] > h) continue;
        if (k < max) idx[k++] = i;
        else {
            int w = 0;  // replace the weakest
            for (int j = 1; j < k; j++)
                if (s_hits[idx[j]] < s_hits[idx[w]]) w = j;
            if (h > s_hits[idx[w]]) idx[w] = i;
        }
    }
    for (int i = 1; i < k; i++)  // sort by hits, descending
        for (int j = i; j > 0 && s_hits[idx[j]] > s_hits[idx[j - 1]]; j--) {
            int t = idx[j];
            idx[j] = idx[j - 1];
            idx[j - 1] = t;
        }
    return k;
}

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return x < y ? -1 : x > y;
}

float spectrum_floor(void)
{
    int n = s_n;
    if (!s_have_avg || n <= 0) return -128;
    float *tmp = malloc(n * sizeof(float));
    if (!tmp) return -128;
    memcpy(tmp, s_avg, n * sizeof(float));
    qsort(tmp, n, sizeof(float), cmp_float);
    float m = tmp[n / 2];
    free(tmp);
    return m;
}
