// Minimal SX1276 (RFM95/RFM96) LoRa receive + CAD driver for ESP-IDF
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef struct {
    int sck, miso, mosi, nss, rst, dio0;
} sx1276_pins_t;

typedef struct {
    const char *name;
    float freq_mhz;
    float bw_khz;
    uint8_t sf;
    uint8_t sync;
    uint16_t preamble;
} lora_cfg_t;

typedef struct {
    size_t len;
    float rssi;        // dBm
    float snr;         // dB
    float freq_err_hz;
    bool crc_present;  // sender included a payload CRC (from the LoRa header)
    bool crc_ok;
} sx1276_pkt_t;

// Must be called from the task that will use the radio: DIO0 edges notify it.
esp_err_t sx1276_init(const sx1276_pins_t *pins);

// Put the radio in standby and apply a config (only changed registers are written).
void sx1276_set_cfg(const lora_cfg_t *cfg);

// Channel activity detection on the current config.
// Returns ESP_OK and sets *detected, or ESP_ERR_TIMEOUT.
esp_err_t sx1276_cad(bool *detected);

// Single receive on the current config, used right after a CAD hit.
// Returns 1 = packet read, 0 = no preamble found (RxTimeout),
// -1 = gave up (no RxDone before deadline), -2 = header seen but no RxDone.
int sx1276_rx_single(uint8_t *buf, size_t max, sx1276_pkt_t *info);

// Continuous receive on the current config (lock mode).
void sx1276_rx_continuous(void);
bool sx1276_dio0_high(void);
// Continuous mode: returns 1 if a packet was read, 0 if none pending.
int sx1276_read_packet(uint8_t *buf, size_t max, sx1276_pkt_t *info);

// Peak RSSI (dBm) seen during the last sx1276_rx_single call.
float sx1276_rx_search_peak(void);
// Instantaneous RSSI (dBm); valid in RX modes.
float sx1276_rssi_now(void);

// ---- Modem switching ----
void sx1276_enter_lora(void);  // back to LoRa (after FSK); then call sx1276_set_cfg

// ---- FSK receive (used for wireless M-Bus) ----
typedef struct {
    float freq_mhz;
    float bitrate;       // bit/s (chip/s)
    float fdev_hz;
    uint8_t rxbw_reg;    // RegRxBw value, e.g. 0x11 = 166.7 kHz
    uint8_t sync[8];
    uint8_t sync_len;    // 1..8
    bool manchester;     // decode Manchester in hardware (payload only, not the sync word)
    bool fixed_gain;     // AGC off, LNA at max gain (steady RSSI readings for scanning)
} sx1276_fsk_cfg_t;

void sx1276_enter_fsk(const sx1276_fsk_cfg_t *cfg);  // ends in continuous FSK receive
bool sx1276_fsk_sync(float *rssi);                   // sync word seen since last restart?
int sx1276_fsk_read(uint8_t *buf, size_t n, int timeout_ms);  // bytes read, -1 = FIFO overrun
void sx1276_fsk_restart(void);                       // drop FIFO, look for the next frame
void sx1276_fsk_tune(float freq_mhz);                // retune while receiving (restarts RX with PLL lock)
float sx1276_fsk_rssi(void);

// Helpers
float sx1276_symbol_ms(const lora_cfg_t *cfg);
float sx1276_preamble_ms(const lora_cfg_t *cfg);
float sx1276_airtime_ms(const lora_cfg_t *cfg, size_t payload_len);
