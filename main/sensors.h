// 868.3 MHz FSK weather/temperature sensors (sync 0x2DD4):
// LaCrosse IT+ (TX29, TX35, ...), Fine Offset / Ecowitt (WH24, WH31, ...), Bresser 5-in-1 / 6-in-1
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define SENSOR_FRAME_LEN 32  // bytes read after each sync; longer than any supported frame

void sensors_init(void);  // once at boot (table mutex)

// ---- radio task ----
void sensors_start(void);  // FSK RX on 868.3 MHz, first data rate
// 1 = frame in buf (known protocol or strong unknown), 0 = nothing / noise.
// *rate_idx says which data rate it was received at.
int sensors_poll(uint8_t *buf, float *rssi, int *rate_idx);
const char *sensors_rate_name(int rate_idx);
int sensors_current_rate(void);

// ---- UI task ----
// Decode a frame from sensors_poll, update the sensor table, write log text.
void sensors_handle(const uint8_t *buf, int rate_idx, float rssi, uint32_t t_ms, char *log, size_t logsz,
                    char last[4][22]);

// ---- any task ----
typedef struct {
    volatile uint32_t syncs, frames, unknown;
} sensors_stats_t;
extern sensors_stats_t sensors_stats;

int sensors_json(char *buf, size_t n, uint32_t now_ms);
int sensors_count(void);
// One line per sensor for the OLED / serial summary (most recently heard first)
int sensors_lines(char lines[][40], int max, uint32_t now_ms);
