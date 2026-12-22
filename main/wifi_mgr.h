// Wi-Fi manager: station mode with credentials from NVS, SoftAP for setup
#pragma once
#include <stdbool.h>
#include <stddef.h>

#include "sdkconfig.h"

// WPA2 password of the setup access point (idf.py menuconfig -> ExploreLora)
#define WIFI_AP_PASSWORD CONFIG_EXPLORELORA_AP_PASSWORD

// Non-blocking. Inits NVS + Wi-Fi. With saved credentials it connects as a
// station; if that fails for 20 s (or there are none) it also opens the setup AP.
void wifi_mgr_start(void);

bool wifi_mgr_save(const char *ssid, const char *pass);
void wifi_mgr_forget(void);

bool wifi_mgr_connected(void);   // station has an IP

typedef struct {
    bool connected, ap_on, have_creds;
    char ssid[33];     // saved network
    char ip[16];
    char ap_ssid[33];  // setup AP name
} wifi_info_t;
void wifi_mgr_info(wifi_info_t *out);
bool wifi_mgr_has_creds(void);

// Short status line for the OLED (21 chars), e.g. "IP 192.168.1.42"
void wifi_mgr_status_line(char *buf, size_t n);
// JSON object describing the Wi-Fi state. Returns bytes written.
int wifi_mgr_json(char *buf, size_t n);
// Blocking scan (~2 s). JSON array of {"ssid","rssi","auth"}. Returns bytes written or -1.
int wifi_mgr_scan_json(char *buf, size_t n);
