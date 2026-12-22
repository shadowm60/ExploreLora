#include "sx1276.h"
#include <string.h>
#include <math.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

static const char *TAG = "sx1276";

// Registers (LoRa mode)
#define REG_FIFO             0x00
#define REG_OP_MODE          0x01
#define REG_FRF_MSB          0x06
#define REG_FRF_MID          0x07
#define REG_FRF_LSB          0x08
#define REG_LNA              0x0C
#define REG_FIFO_ADDR_PTR    0x0D
#define REG_FIFO_RX_BASE     0x0F
#define REG_FIFO_RX_CURRENT  0x10
#define REG_IRQ_FLAGS_MASK   0x11
#define REG_IRQ_FLAGS        0x12
#define REG_RX_NB_BYTES      0x13
#define REG_PKT_SNR          0x19
#define REG_PKT_RSSI         0x1A
#define REG_RSSI             0x1B
#define REG_HOP_CHANNEL      0x1C
#define REG_MODEM_CFG1       0x1D
#define REG_MODEM_CFG2       0x1E
#define REG_SYMB_TIMEOUT_LSB 0x1F
#define REG_PREAMBLE_MSB     0x20
#define REG_PREAMBLE_LSB     0x21
#define REG_MODEM_CFG3       0x26
#define REG_FEI_MSB          0x28
#define REG_DETECT_OPT       0x31
#define REG_DETECT_THRESH    0x37
#define REG_SYNC_WORD        0x39
#define REG_DIO_MAPPING1     0x40
#define REG_VERSION          0x42

#define MODE_LORA            0x80
#define MODE_SLEEP           0x00
#define MODE_STDBY           0x01
#define MODE_RX_CONT         0x05
#define MODE_RX_SINGLE       0x06
#define MODE_CAD             0x07

#define IRQ_RX_TIMEOUT       0x80
#define IRQ_RX_DONE          0x40
#define IRQ_CRC_ERR          0x20
#define IRQ_VALID_HEADER     0x10
#define IRQ_CAD_DONE         0x04
#define IRQ_CAD_DETECTED     0x01

#define DIO0_RX_DONE         0x00
#define DIO0_CAD_DONE        0x80

static spi_device_handle_t s_spi;
static int s_dio0 = -1;
static TaskHandle_t s_task;
static lora_cfg_t s_cfg;
static int64_t s_tsym_us = 1024;
static uint16_t s_symb_timeout = 16;
static int16_t s_cache[0x80];
static float s_search_peak = -200;  // peak RSSI during the last rx_single  // last value written per register, -1 = unknown

static WORD_ALIGNED_ATTR uint8_t s_zero[256];
static WORD_ALIGNED_ATTR uint8_t s_rx[256];

// ---------------- SPI ----------------
static uint8_t rd(uint8_t reg)
{
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_USE_TXDATA,
        .addr = reg & 0x7F,
        .length = 8,
        .rxlength = 8,
    };
    spi_device_polling_transmit(s_spi, &t);
    return t.rx_data[0];
}

static void wr(uint8_t reg, uint8_t val)
{
    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA,
        .addr = reg | 0x80,
        .length = 8,
        .tx_data = {val},
    };
    spi_device_polling_transmit(s_spi, &t);
    s_cache[reg & 0x7F] = val;
}

// Write only if the register does not already hold this value
static void wrc(uint8_t reg, uint8_t val)
{
    if (s_cache[reg & 0x7F] != val) wr(reg, val);
}

static void rd_burst(uint8_t reg, uint8_t *out, size_t n)
{
    if (n == 0) return;
    spi_transaction_t t = {
        .addr = reg & 0x7F,
        .length = n * 8,
        .rxlength = n * 8,
        .tx_buffer = s_zero,
        .rx_buffer = s_rx,
    };
    spi_device_polling_transmit(s_spi, &t);
    memcpy(out, s_rx, n);
}

static void IRAM_ATTR dio0_isr(void *arg)
{
    BaseType_t woken = pdFALSE;
    if (s_task) vTaskNotifyGiveFromISR(s_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static void set_mode(uint8_t mode) { wr(REG_OP_MODE, MODE_LORA | mode); }
static void clear_irq(void) { wr(REG_IRQ_FLAGS, 0xFF); }
static int64_t now_us(void) { return esp_timer_get_time(); }

// Wait until any IRQ flag in mask is set or the deadline passes. Returns the flags seen.
// If peak is given (RX modes only), track the highest RSSI seen while waiting.
static uint8_t wait_flags(uint8_t mask, int64_t deadline, float *peak)
{
    for (;;) {
        uint8_t f = rd(REG_IRQ_FLAGS);
        if (peak) {
            float r = -157 + rd(REG_RSSI);
            if (r > *peak) *peak = r;
        }
        if ((f & mask) || now_us() >= deadline) return f;
        ulTaskNotifyTake(pdTRUE, 1);  // woken early by DIO0
    }
}

// ---------------- Modem switching ----------------
// LoRa and FSK use the same register addresses for different things, so the
// register cache is thrown away on every switch. The modem can only change in sleep.

static void invalidate_cache(void)
{
    for (int i = 0; i < 0x80; i++) s_cache[i] = -1;
}

void sx1276_enter_lora(void)
{
    wr(REG_OP_MODE, MODE_SLEEP);  // FSK sleep
    vTaskDelay(pdMS_TO_TICKS(2));
    set_mode(MODE_SLEEP);         // LoRa sleep
    vTaskDelay(pdMS_TO_TICKS(2));
    set_mode(MODE_STDBY);
    invalidate_cache();

    wr(REG_FIFO_RX_BASE, 0x00);
    wr(REG_LNA, 0x23);              // max gain, HF LNA boost
    wr(REG_IRQ_FLAGS_MASK, 0x00);   // all IRQs unmasked
    wr(REG_DETECT_OPT, (rd(REG_DETECT_OPT) & 0xF8) | 0x03);  // SF7..12
    wr(REG_DETECT_THRESH, 0x0A);
    wr(REG_DIO_MAPPING1, DIO0_RX_DONE);
    clear_irq();
}

// ---------------- FSK (wireless M-Bus etc.) ----------------
#define F_REG_BITRATE_MSB    0x02
#define F_REG_FDEV_MSB       0x04
#define F_REG_RX_CONFIG      0x0D
#define F_REG_RSSI_CONFIG    0x0E
#define F_REG_RSSI_VALUE     0x11
#define F_REG_RX_BW          0x12
#define F_REG_AFC_BW         0x13
#define F_REG_PREAMBLE_DET   0x1F
#define F_REG_SYNC_CONFIG    0x27
#define F_REG_SYNC_VALUE1    0x28
#define F_REG_PACKET_CONFIG1 0x30
#define F_REG_PACKET_CONFIG2 0x31
#define F_REG_PAYLOAD_LEN    0x32
#define F_REG_FIFO_THRESH    0x35
#define F_REG_IRQ_FLAGS1     0x3E
#define F_REG_IRQ_FLAGS2     0x3F
#define F_REG_BITRATE_FRAC   0x5D

#define F_IRQ1_SYNC_MATCH    0x01
#define F_IRQ2_FIFO_LEVEL    0x20
#define F_IRQ2_FIFO_EMPTY    0x40
#define F_IRQ2_FIFO_OVERRUN  0x10

#define F_RX_CONFIG          0x0E  // AGC auto, RX trigger on preamble detect
static uint8_t s_rx_config = F_RX_CONFIG;
#define F_FIFO_CHUNK         32    // FifoLevel fires above 31 bytes

static void fsk_mode(uint8_t mode) { wr(REG_OP_MODE, mode); }  // LongRangeMode = 0, FSK, HF

void sx1276_enter_fsk(const sx1276_fsk_cfg_t *c)
{
    set_mode(MODE_SLEEP);         // LoRa sleep (harmless if already FSK)
    vTaskDelay(pdMS_TO_TICKS(2));
    fsk_mode(MODE_SLEEP);         // FSK sleep
    vTaskDelay(pdMS_TO_TICKS(2));
    fsk_mode(MODE_STDBY);
    invalidate_cache();

    uint16_t br = (uint16_t)(32e6f / c->bitrate + 0.5f);
    wr(F_REG_BITRATE_MSB, br >> 8);
    wr(F_REG_BITRATE_MSB + 1, br & 0xFF);
    wr(F_REG_BITRATE_FRAC, 0);
    uint16_t fd = (uint16_t)(c->fdev_hz / 61.03515625f + 0.5f);
    wr(F_REG_FDEV_MSB, fd >> 8);
    wr(F_REG_FDEV_MSB + 1, fd & 0xFF);

    uint64_t frf = ((uint64_t)(c->freq_mhz * 1e6) << 19) / 32000000ULL;
    wr(REG_FRF_MSB, frf >> 16);
    wr(REG_FRF_MID, frf >> 8);
    wr(REG_FRF_LSB, frf);

    wr(REG_LNA, 0x23);                 // max gain, HF LNA boost
    s_rx_config = c->fixed_gain ? 0x00 : F_RX_CONFIG;
    wr(F_REG_RX_CONFIG, s_rx_config);
    wr(F_REG_RSSI_CONFIG, c->fixed_gain ? 0x01 : 0x02);  // 4 / 8-sample RSSI smoothing
    wr(F_REG_RX_BW, c->rxbw_reg);
    wr(F_REG_AFC_BW, c->rxbw_reg);
    wr(F_REG_PREAMBLE_DET, 0xAA);      // detector on, 2 bytes, tolerance 10 chips

    // Sync word on, no auto restart (we restart after reading a frame)
    wr(F_REG_SYNC_CONFIG, 0x10 | ((c->sync_len - 1) & 0x07));
    for (int i = 0; i < c->sync_len && i < 8; i++) wr(F_REG_SYNC_VALUE1 + i, c->sync[i]);

    // fixed length, no CRC, no address filter; DcFree = 01 -> Manchester when asked for
    wr(F_REG_PACKET_CONFIG1, c->manchester ? 0x20 : 0x00);
    wr(F_REG_PACKET_CONFIG2, 0x40);    // packet mode
    wr(F_REG_PAYLOAD_LEN, 0x00);       // length 0 = unlimited: we read the FIFO ourselves
    wr(F_REG_FIFO_THRESH, F_FIFO_CHUNK - 1);

    wr(F_REG_IRQ_FLAGS2, F_IRQ2_FIFO_OVERRUN);  // clears the FIFO
    fsk_mode(MODE_RX_CONT);                     // 101 = receiver mode
}

bool sx1276_fsk_sync(float *rssi)
{
    if (!(rd(F_REG_IRQ_FLAGS1) & F_IRQ1_SYNC_MATCH)) return false;
    if (rssi) *rssi = -rd(F_REG_RSSI_VALUE) / 2.0f;
    return true;
}

int sx1276_fsk_read(uint8_t *buf, size_t n, int timeout_ms)
{
    size_t got = 0;
    int64_t deadline = now_us() + (int64_t)timeout_ms * 1000;
    while (got < n) {
        uint8_t f2 = rd(F_REG_IRQ_FLAGS2);
        if (f2 & F_IRQ2_FIFO_OVERRUN) return -1;
        if ((f2 & F_IRQ2_FIFO_LEVEL) && n - got >= F_FIFO_CHUNK) {
            rd_burst(REG_FIFO, buf + got, F_FIFO_CHUNK);
            got += F_FIFO_CHUNK;
        } else if (!(f2 & F_IRQ2_FIFO_EMPTY)) {
            buf[got++] = rd(REG_FIFO);
        } else {
            if (now_us() >= deadline) break;
            esp_rom_delay_us(100);  // ~1.2 bytes at 100 kbps
        }
    }
    return (int)got;
}

void sx1276_fsk_restart(void)
{
    wr(F_REG_IRQ_FLAGS2, F_IRQ2_FIFO_OVERRUN);  // clear FIFO
    wr(F_REG_RX_CONFIG, s_rx_config | 0x40);    // RestartRxWithoutPllLock: hunt for the next preamble
}

void sx1276_fsk_tune(float freq_mhz)
{
    uint64_t frf = ((uint64_t)(freq_mhz * 1e6) << 19) / 32000000ULL;
    wr(REG_FRF_MSB, frf >> 16);
    wr(REG_FRF_MID, frf >> 8);
    wr(REG_FRF_LSB, frf);
    wr(F_REG_RX_CONFIG, s_rx_config | 0x20);    // RestartRxWithPllLock: relock on the new frequency
}

float sx1276_fsk_rssi(void) { return -rd(F_REG_RSSI_VALUE) / 2.0f; }

// ---------------- Init ----------------
esp_err_t sx1276_init(const sx1276_pins_t *p)
{
    s_task = xTaskGetCurrentTaskHandle();
    s_dio0 = p->dio0;
    for (int i = 0; i < 0x80; i++) s_cache[i] = -1;

    spi_bus_config_t bus = {
        .mosi_io_num = p->mosi,
        .miso_io_num = p->miso,
        .sclk_io_num = p->sck,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 300,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev = {
        .address_bits = 8,
        .mode = 0,
        .clock_speed_hz = 8 * 1000 * 1000,
        .spics_io_num = p->nss,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &dev, &s_spi));

    // Hardware reset
    gpio_config_t rst = {.pin_bit_mask = 1ULL << p->rst, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&rst);
    gpio_set_level(p->rst, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(p->rst, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t ver = rd(REG_VERSION);
    if (ver != 0x12) {
        ESP_LOGE(TAG, "unexpected RegVersion 0x%02X (expected 0x12) - check wiring", ver);
        return ESP_ERR_NOT_FOUND;
    }

    sx1276_enter_lora();

    gpio_config_t io = {
        .pin_bit_mask = 1ULL << p->dio0,
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    gpio_config(&io);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(p->dio0, dio0_isr, NULL);

    ESP_LOGI(TAG, "SX1276 found");
    return ESP_OK;
}

// ---------------- Config ----------------
static uint8_t bw_code(float bw)
{
    static const float bws[] = {7.8, 10.4, 15.6, 20.8, 31.25, 41.7, 62.5, 125, 250, 500};
    for (uint8_t i = 0; i < 10; i++)
        if (bw <= bws[i] + 0.1f) return i;
    return 9;
}

float sx1276_symbol_ms(const lora_cfg_t *c) { return (float)(1 << c->sf) / c->bw_khz; }

float sx1276_preamble_ms(const lora_cfg_t *c) { return (c->preamble + 4.25f) * sx1276_symbol_ms(c); }

float sx1276_airtime_ms(const lora_cfg_t *c, size_t pl)
{
    // Semtech AN1200.13, explicit header, CRC on, CR 4/5
    float tsym = sx1276_symbol_ms(c);
    int de = tsym > 16.0f;
    float num = 8.0f * pl - 4.0f * c->sf + 28 + 16;
    float den = 4.0f * (c->sf - 2 * de);
    float n = 8 + fmaxf(ceilf(num / den) * 5, 0);
    return sx1276_preamble_ms(c) + n * tsym;
}

void sx1276_set_cfg(const lora_cfg_t *c)
{
    set_mode(MODE_STDBY);
    s_cfg = *c;
    s_tsym_us = ((int64_t)1 << c->sf) * 1000 / (int64_t)c->bw_khz;
    s_symb_timeout = c->preamble + 8;
    if (s_symb_timeout > 1023) s_symb_timeout = 1023;

    uint64_t frf = ((uint64_t)(c->freq_mhz * 1e6) << 19) / 32000000ULL;
    wrc(REG_FRF_MSB, frf >> 16);
    wrc(REG_FRF_MID, frf >> 8);
    wrc(REG_FRF_LSB, frf);

    // BW | CR 4/5 | explicit header
    wrc(REG_MODEM_CFG1, (bw_code(c->bw_khz) << 4) | (1 << 1));
    // SF | RxPayloadCrcOn | SymbTimeout(9:8)
    wrc(REG_MODEM_CFG2, (c->sf << 4) | 0x04 | ((s_symb_timeout >> 8) & 0x03));
    wrc(REG_SYMB_TIMEOUT_LSB, s_symb_timeout & 0xFF);
    // Low data rate optimize when symbol time > 16 ms, AGC on
    wrc(REG_MODEM_CFG3, (sx1276_symbol_ms(c) > 16.0f ? 0x08 : 0x00) | 0x04);

    wrc(REG_PREAMBLE_MSB, c->preamble >> 8);
    wrc(REG_PREAMBLE_LSB, c->preamble & 0xFF);
    wrc(REG_SYNC_WORD, c->sync);
}

// ---------------- CAD ----------------
esp_err_t sx1276_cad(bool *detected)
{
    wrc(REG_DIO_MAPPING1, DIO0_CAD_DONE);
    clear_irq();
    ulTaskNotifyTake(pdTRUE, 0);  // drop stale notifications
    set_mode(MODE_CAD);

    int64_t deadline = now_us() + 4 * s_tsym_us + 3000;
    uint8_t f = wait_flags(IRQ_CAD_DONE, deadline, NULL);
    clear_irq();
    if (!(f & IRQ_CAD_DONE)) {
        set_mode(MODE_STDBY);
        *detected = false;
        return ESP_ERR_TIMEOUT;
    }
    *detected = f & IRQ_CAD_DETECTED;
    return ESP_OK;  // chip is back in standby
}

// ---------------- Receive ----------------
static void read_fifo(uint8_t flags, uint8_t *buf, size_t max, sx1276_pkt_t *info)
{
    info->crc_present = rd(REG_HOP_CHANNEL) & 0x40;
    info->crc_ok = !(flags & IRQ_CRC_ERR);

    size_t len = rd(REG_RX_NB_BYTES);
    wr(REG_FIFO_ADDR_PTR, rd(REG_FIFO_RX_CURRENT));
    if (len > max) len = max;
    rd_burst(REG_FIFO, buf, len);
    info->len = len;

    info->snr = (int8_t)rd(REG_PKT_SNR) / 4.0f;
    int prssi = rd(REG_PKT_RSSI);
    info->rssi = info->snr < 0 ? -157 + prssi + info->snr : -157 + prssi * 16.0f / 15.0f;

    uint8_t fei[3];
    rd_burst(REG_FEI_MSB, fei, 3);
    int32_t fe = ((fei[0] & 0x0F) << 16) | (fei[1] << 8) | fei[2];
    if (fe & 0x80000) fe -= 0x100000;  // 20-bit signed
    info->freq_err_hz = fe * (16777216.0f / 32e6f) * (s_cfg.bw_khz / 500.0f);
}

int sx1276_rx_single(uint8_t *buf, size_t max, sx1276_pkt_t *info)
{
    wrc(REG_DIO_MAPPING1, DIO0_RX_DONE);
    wr(REG_FIFO_ADDR_PTR, 0x00);
    clear_irq();
    ulTaskNotifyTake(pdTRUE, 0);
    set_mode(MODE_RX_SINGLE);

    // Preamble search window, then once a header is seen, the max packet airtime
    int64_t deadline = now_us() + (s_symb_timeout + 4) * s_tsym_us + 2000;
    bool header = false;
    s_search_peak = -200;
    for (;;) {
        uint8_t f = wait_flags(IRQ_RX_DONE | IRQ_RX_TIMEOUT | (header ? 0 : IRQ_VALID_HEADER), deadline,
                               &s_search_peak);
        if (f & IRQ_RX_DONE) {
            read_fifo(f, buf, max, info);
            clear_irq();
            return 1;
        }
        if (f & IRQ_RX_TIMEOUT) {
            clear_irq();
            return 0;
        }
        if ((f & IRQ_VALID_HEADER) && !header) {
            header = true;
            deadline = now_us() + (int64_t)(sx1276_airtime_ms(&s_cfg, 255) * 1000) + 50000;
            continue;
        }
        if (now_us() >= deadline) {
            set_mode(MODE_STDBY);
            clear_irq();
            return header ? -2 : -1;
        }
    }
}

void sx1276_rx_continuous(void)
{
    wrc(REG_DIO_MAPPING1, DIO0_RX_DONE);
    wr(REG_FIFO_ADDR_PTR, 0x00);
    clear_irq();
    set_mode(MODE_RX_CONT);
}

bool sx1276_dio0_high(void) { return gpio_get_level(s_dio0); }

int sx1276_read_packet(uint8_t *buf, size_t max, sx1276_pkt_t *info)
{
    uint8_t f = rd(REG_IRQ_FLAGS);
    if (!(f & IRQ_RX_DONE)) return 0;
    read_fifo(f, buf, max, info);
    clear_irq();
    return 1;
}

float sx1276_rx_search_peak(void) { return s_search_peak; }

float sx1276_rssi_now(void) { return -157 + rd(REG_RSSI); }
