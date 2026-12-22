// Wireless M-Bus (EN 13757-4) receiver: T1 + C1 on 868.95 MHz, or S1 on 868.3 MHz
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    char mode;              // 'T' (T1, 3-of-6 coded), 'C' (C1) or 'S' (S1, Manchester)
    char frame;             // 'A' or 'B' frame format
    float rssi;             // dBm at sync
    size_t len;             // bytes in data (L field + 1, CRCs removed)
    uint8_t data[256];      // L C M M A A A A A A CI ...
} wmbus_frame_t;

typedef struct {
    volatile uint32_t syncs;     // sync word matches (many are noise)
    volatile uint32_t ok;        // frames with valid CRCs
    volatile uint32_t bad_crc;   // CRC failures
    volatile uint32_t bad_code;  // invalid 3-of-6 symbols or impossible length
} wmbus_stats_t;

typedef struct {
    char manuf[4];          // 3-letter manufacturer code, e.g. "KAM"
    char id[9];             // meter ID as printed (8 BCD digits)
    uint8_t version;
    uint8_t type;           // device type (see wmbus_type_name)
    uint8_t c_field;
    uint8_t ci;             // control information (first byte after the header)
    int enc_mode;           // -1 unknown, 0 none, 5 AES-CBC, 7 AES-CBC (new IV), 13 TLS...
} wmbus_header_t;

typedef enum { WMBUS_BAND_TC = 0, WMBUS_BAND_S = 1 } wmbus_band_t;

// Configure the radio for one band (radio must be idle).
void wmbus_start(wmbus_band_t band);
wmbus_band_t wmbus_band(void);
const char *wmbus_band_name(wmbus_band_t band);  // "T1/C1 868.95", "S1 868.3"
// Poll for a frame. 1 = frame in *f, 0 = nothing yet, -1 = bad frame (counted in stats).
int wmbus_poll(wmbus_frame_t *f, wmbus_stats_t *st);

bool wmbus_parse_header(const uint8_t *d, size_t n, wmbus_header_t *h);
const char *wmbus_type_name(uint8_t type);
const char *wmbus_enc_name(int mode);
