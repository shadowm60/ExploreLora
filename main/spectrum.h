// Spectrum scanner: RSSI sweep over part of 862-871 MHz (radio task only, except getters)
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define SPEC_MAX_BINS 512

void spectrum_start(void);  // configure the radio (FSK RX, fixed gain) for the current range
void spectrum_sweep(void);  // one full sweep; applies pending range/reset requests first

// Thread-safe requests (applied by the radio task before the next sweep).
// step_khz must be 10, 25, 50, 100 or 200; range must lie within 862-871 MHz.
bool spectrum_set_range(float start_mhz, float stop_mhz, int step_khz);
void spectrum_reset(void);  // clear peak hold, averages and burst counts

typedef struct {
    float start_mhz;
    int step_khz;
    int n;
    uint32_t sweeps;
    float sweep_ms;
} spectrum_info_t;
void spectrum_get_info(spectrum_info_t *info);

// Per-bin data (dBm, burst counts). Readers may see a sweep in progress; that's fine for display.
const int8_t *spectrum_peak(void);
const int8_t *spectrum_cur(void);
const float *spectrum_avg(void);
const uint16_t *spectrum_hits(void);

// JSON with all arrays; "recent" is the max since the previous call (then cleared).
int spectrum_json(char *buf, size_t n);

// Most active bins (local maxima of the burst count), best first. Returns how many.
int spectrum_top(int *idx, int max);
float spectrum_floor(void);  // median of the averages (noise floor estimate)
