// Z-Wave (ITU-T G.9959) listener, EU: R2 40 kbit/s on 868.40 MHz, R3 100 kbit/s on 869.85 MHz
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define ZWAVE_MAX_FRAME 170

typedef struct {
    int rate;        // 0 = R2 (40k), 1 = R3 (100k)
    float rssi;
    size_t len;      // MPDU length including checksum
    uint8_t data[ZWAVE_MAX_FRAME];
} zwave_frame_t;

typedef struct {
    volatile uint32_t syncs, frames, bad_len, bad_check;
} zwave_stats_t;
extern zwave_stats_t zwave_stats;

void zwave_init(void);  // once at boot (table mutex)

// ---- radio task ----
void zwave_start(void);
int zwave_poll(zwave_frame_t *f);  // 1 = valid frame, 0 = nothing, -1 = bad
const char *zwave_profile_name(void);

// ---- UI task ----
void zwave_handle(const zwave_frame_t *f, uint32_t t_ms, char *log, size_t logsz, char last[4][22]);

// ---- any task ----
int zwave_json(char *buf, size_t n, uint32_t now_ms);
int zwave_lines(char lines[][40], int max);
int zwave_node_count(void);
