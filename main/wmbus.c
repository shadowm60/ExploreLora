#include "wmbus.h"
#include <stdio.h>
#include <string.h>
#include "sx1276.h"

// T1: 100 kchip/s 3-of-6 coded, C1: 100 kbit/s NRZ, both 868.95 MHz, +-50 kHz deviation.
// Both are caught with sync 0x543D: for T1 it is the end of the 0101.. preamble plus the
// 0000111101 sync; for C1 it is the first half of the sync, followed by 0x54CD (frame A)
// or 0x543D (frame B).
static const sx1276_fsk_cfg_t T1C1 = {
    .freq_mhz = 868.95f,
    .bitrate = 100000.0f,
    .fdev_hz = 50000.0f,
    .rxbw_reg = 0x11,  // 166.7 kHz single-sideband
    .sync = {0x54, 0x3D},
    .sync_len = 2,
};

// S1: 32.768 kchip/s Manchester (16.384 kbit/s), 868.3 MHz, +-50 kHz. The 18-chip sync
// 000111011010010110 ends in 0x7696; data follows Manchester coded, always frame A.
static const sx1276_fsk_cfg_t S1 = {
    .freq_mhz = 868.3f,
    .bitrate = 32768.0f,
    .fdev_hz = 50000.0f,
    .rxbw_reg = 0x0A,  // 100 kHz single-sideband
    .sync = {0x76, 0x96},
    .sync_len = 2,
    .manchester = true,
};

static wmbus_band_t s_band = WMBUS_BAND_TC;
// Manchester has two conventions (1 = 10 or 1 = 01); the other one inverts every bit.
// -1 = not known yet: try both and keep the one whose CRCs pass.
static int s_s_invert = -1;

void wmbus_start(wmbus_band_t band)
{
    s_band = band;
    sx1276_enter_fsk(band == WMBUS_BAND_S ? &S1 : &T1C1);
}

wmbus_band_t wmbus_band(void) { return s_band; }

const char *wmbus_band_name(wmbus_band_t band) { return band == WMBUS_BAND_S ? "S1 868.3" : "T1/C1 868.95"; }

// ---------------- 3-of-6 decoding (T mode) ----------------
static const uint8_t ENC_3OF6[16] = {0x16, 0x0D, 0x0E, 0x0B, 0x1C, 0x19, 0x1A, 0x13,
                                     0x2C, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29};
static int8_t dec_3of6[64];

static void init_3of6(void)
{
    static bool done = false;
    if (done) return;
    memset(dec_3of6, -1, sizeof(dec_3of6));
    for (int i = 0; i < 16; i++) dec_3of6[ENC_3OF6[i]] = i;
    done = true;
}

// Decode n bytes (12 chips each) from raw. Returns false on an invalid symbol.
static bool decode_3of6(const uint8_t *raw, uint8_t *out, size_t n)
{
    size_t bit = 0;
    for (size_t i = 0; i < n; i++) {
        int nib[2];
        for (int k = 0; k < 2; k++) {
            int v = 0;
            for (int b = 0; b < 6; b++, bit++) v = (v << 1) | ((raw[bit >> 3] >> (7 - (bit & 7))) & 1);
            nib[k] = dec_3of6[v];
            if (nib[k] < 0) return false;
        }
        out[i] = (nib[0] << 4) | nib[1];
    }
    return true;
}

// ---------------- Frame layout and CRC ----------------
// Frame A: block 1 = L C M A (10 bytes) + CRC, then blocks of 16 bytes + CRC.
// L counts the bytes after L, without CRCs.
static size_t frame_a_len(uint8_t L)
{
    size_t rest = L - 9;
    return 12 + rest + 2 * ((rest + 15) / 16);
}

static uint16_t crc16(const uint8_t *d, size_t n)
{
    uint16_t crc = 0;
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x3D65 : crc << 1;
    }
    return ~crc;
}

static bool crc_ok(const uint8_t *d, size_t n)  // n data bytes followed by 2 CRC bytes
{
    return crc16(d, n) == ((d[n] << 8) | d[n + 1]);
}

// Check CRCs and copy the data without them. Returns stripped length, 0 on CRC error.
static size_t strip_a(const uint8_t *in, size_t total, uint8_t *out)
{
    if (!crc_ok(in, 10)) return 0;
    memcpy(out, in, 10);
    size_t o = 10, i = 12;
    while (i < total) {
        size_t blk = total - i - 2;
        if (blk > 16) blk = 16;
        if (!crc_ok(in + i, blk)) return 0;
        memcpy(out + o, in + i, blk);
        o += blk;
        i += blk + 2;
    }
    return o;
}

// Frame B: L counts everything after L including CRCs. Block 1+2 (up to 126 bytes)
// share one CRC; an optional block 3 has its own.
static size_t strip_b(const uint8_t *in, size_t total, uint8_t *out)
{
    if (total <= 128) {
        if (!crc_ok(in, total - 2)) return 0;
        memcpy(out, in, total - 2);
        return total - 2;
    }
    if (total < 131) return 0;  // block 3 needs at least 1 data byte + CRC
    if (!crc_ok(in, 126) || !crc_ok(in + 128, total - 130)) return 0;
    memcpy(out, in, 126);
    memcpy(out + 126, in + 128, total - 130);
    return total - 4;
}

// ---------------- Receive ----------------
#define MAX_FRAME 300                    // frame A with L = 255 plus all CRCs
static uint8_t s_raw[MAX_FRAME * 3 / 2 + 4];
static uint8_t s_dec[MAX_FRAME];

static int read_ms(size_t bytes) { return (int)(bytes / 12) + 10; }  // 12.5 bytes/ms + margin

// S1: the radio already removed the Manchester coding: 2 bytes/ms
static int poll_s1(wmbus_frame_t *f, wmbus_stats_t *st)
{
    f->mode = 'S';
    f->frame = 'A';
    if (sx1276_fsk_read(s_raw, 1, 10) != 1) return -1;

    // Frame length for each Manchester convention still in play
    size_t total[2] = {0, 0}, need = 0;
    for (int inv = 0; inv < 2; inv++) {
        if (s_s_invert >= 0 && inv != s_s_invert) continue;
        uint8_t L = inv ? (uint8_t)~s_raw[0] : s_raw[0];
        if (L < 10) continue;
        total[inv] = frame_a_len(L);
        if (total[inv] > need) need = total[inv];
    }
    if (!need) {
        st->bad_code++;
        return -1;
    }
    // Read enough for the longer candidate; after the frame the radio keeps delivering noise
    int got = sx1276_fsk_read(s_raw + 1, need - 1, (int)(need / 2) + 20);
    if (got < 0) return -1;
    size_t have = (size_t)got + 1;

    for (int inv = 0; inv < 2; inv++) {
        if (!total[inv] || have < total[inv]) continue;
        for (size_t i = 0; i < total[inv]; i++) s_dec[i] = inv ? (uint8_t)~s_raw[i] : s_raw[i];
        size_t n = strip_a(s_dec, total[inv], f->data);
        if (n) {
            s_s_invert = inv;
            f->len = n;
            return 1;
        }
    }
    st->bad_crc++;
    return -1;
}

int wmbus_poll(wmbus_frame_t *f, wmbus_stats_t *st)
{
    init_3of6();
    float rssi;
    if (!sx1276_fsk_sync(&rssi)) return 0;
    st->syncs++;

    int result = -1;
    size_t total = 0;
    uint8_t *frame = NULL;
    if (s_band == WMBUS_BAND_S) {
        result = poll_s1(f, st);
        if (result == 1) {
            f->rssi = rssi;
            st->ok++;
        }
        goto out;
    }
    if (sx1276_fsk_read(s_raw, 2, 5) != 2) goto out;

    if (s_raw[0] == 0x54 && (s_raw[1] == 0xCD || s_raw[1] == 0x3D)) {
        // C1: second half of the sync, then NRZ data starting with L
        f->mode = 'C';
        f->frame = s_raw[1] == 0xCD ? 'A' : 'B';
        if (sx1276_fsk_read(s_raw + 2, 1, 5) != 1) goto out;
        uint8_t L = s_raw[2];
        if (L < 10) {
            st->bad_code++;
            goto out;
        }
        total = f->frame == 'A' ? frame_a_len(L) : (size_t)L + 1;
        if (sx1276_fsk_read(s_raw + 3, total - 1, read_ms(total)) != (int)(total - 1)) goto out;
        frame = s_raw + 2;
    } else {
        // T1: everything after the sync is 3-of-6 coded, always frame A
        f->mode = 'T';
        f->frame = 'A';
        uint8_t L;
        if (!decode_3of6(s_raw, &L, 1) || L < 10) {
            st->bad_code++;
            goto out;
        }
        total = frame_a_len(L);
        size_t raw_len = (total * 12 + 7) / 8;
        if (sx1276_fsk_read(s_raw + 2, raw_len - 2, read_ms(raw_len)) != (int)(raw_len - 2)) goto out;
        if (!decode_3of6(s_raw, s_dec, total)) {
            st->bad_code++;
            goto out;
        }
        frame = s_dec;
    }

    size_t n = f->frame == 'A' ? strip_a(frame, total, f->data) : strip_b(frame, total, f->data);
    if (!n) {
        st->bad_crc++;
        goto out;
    }
    f->len = n;
    f->rssi = rssi;
    st->ok++;
    result = 1;
out:
    sx1276_fsk_restart();
    return result;
}

// ---------------- Header ----------------
bool wmbus_parse_header(const uint8_t *d, size_t n, wmbus_header_t *h)
{
    if (n < 11) return false;
    uint16_t m = d[2] | (d[3] << 8);
    h->manuf[0] = '@' + ((m >> 10) & 0x1F);
    h->manuf[1] = '@' + ((m >> 5) & 0x1F);
    h->manuf[2] = '@' + (m & 0x1F);
    h->manuf[3] = 0;
    // ID is 4 BCD bytes, little endian: print most significant first, as on the label
    snprintf(h->id, sizeof(h->id), "%02X%02X%02X%02X", d[7], d[6], d[5], d[4]);
    h->version = d[8];
    h->type = d[9];
    h->c_field = d[1];
    h->ci = d[10];

    // Security mode lives in the configuration word of the short/long transport header
    h->enc_mode = -1;
    if (h->ci == 0x7A && n >= 15) h->enc_mode = (d[14] >> 0) & 0x1F;       // ACC ST CFGlo CFGhi
    else if (h->ci == 0x72 && n >= 23) h->enc_mode = (d[22] >> 0) & 0x1F;  // long header
    else if (h->ci == 0x78) h->enc_mode = 0;                                // no header, plain
    return true;
}

const char *wmbus_enc_name(int mode)
{
    switch (mode) {
    case -1: return "unknown";
    case 0: return "none";
    case 5: return "AES-CBC (mode 5)";
    case 7: return "AES-CBC (mode 7)";
    case 13: return "TLS (mode 13)";
    default: return "other";
    }
}

const char *wmbus_type_name(uint8_t t)
{
    switch (t) {
    case 0x00: return "other";
    case 0x01: return "oil";
    case 0x02: return "electricity";
    case 0x03: return "gas";
    case 0x04: return "heat";
    case 0x05: return "steam";
    case 0x06: return "warm water";
    case 0x07: return "water";
    case 0x08: return "heat cost alloc";
    case 0x09: return "compressed air";
    case 0x0A:
    case 0x0B: return "cooling";
    case 0x0C: return "heat (inlet)";
    case 0x0D: return "heat/cooling";
    case 0x15: return "hot water";
    case 0x16: return "cold water";
    case 0x17: return "dual water";
    case 0x18: return "pressure";
    case 0x1A: return "smoke detector";
    case 0x1B: return "room sensor";
    case 0x1C: return "gas detector";
    case 0x25: return "radio converter";
    case 0x31: return "OMS gateway";
    case 0x36:
    case 0x37: return "radio converter";
    default: return "?";
    }
}
