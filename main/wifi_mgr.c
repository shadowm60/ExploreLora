#include "wifi_mgr.h"
#include <stdio.h>
#include <string.h>
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "web.h"

static const char *TAG = "wifi";

#define NVS_NS            "wifi"
#define FALLBACK_AP_US    (20 * 1000 * 1000)  // open setup AP if no IP after 20 s
#define RECONNECT_US      (5 * 1000 * 1000)

static char s_ssid[33], s_pass[65];
static bool s_have_creds = false;
static volatile bool s_connected = false;
static volatile bool s_ap_on = false;
static volatile int s_ap_clients = 0;
static char s_ip[16] = "";
static char s_ap_ssid[33] = "";
static esp_timer_handle_t s_reconnect_timer, s_fallback_timer;

static void load_creds(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t a = sizeof(s_ssid), b = sizeof(s_pass);
    if (nvs_get_str(h, "ssid", s_ssid, &a) == ESP_OK && s_ssid[0]) {
        if (nvs_get_str(h, "pass", s_pass, &b) != ESP_OK) s_pass[0] = 0;
        s_have_creds = true;
    }
    nvs_close(h);
}

bool wifi_mgr_save(const char *ssid, const char *pass)
{
    if (!ssid || !ssid[0] || strlen(ssid) > 32 || strlen(pass) > 64) return false;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = nvs_set_str(h, "ssid", ssid) == ESP_OK && nvs_set_str(h, "pass", pass) == ESP_OK &&
              nvs_commit(h) == ESP_OK;
    nvs_close(h);
    ESP_LOGI(TAG, "credentials for '%s' %s", ssid, ok ? "saved" : "NOT saved");
    return ok;
}

void wifi_mgr_forget(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_erase_all(h);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "credentials erased");
}

static void start_ap(void)
{
    if (s_ap_on) return;
    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, s_ap_ssid, sizeof(ap.ap.ssid));
    ap.ap.ssid_len = strlen(s_ap_ssid);
    strncpy((char *)ap.ap.password, WIFI_AP_PASSWORD, sizeof(ap.ap.password));
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.max_connection = 4;
    ap.ap.channel = 1;
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    s_ap_on = true;
    ESP_LOGW(TAG, "setup AP '%s' (password '%s') at http://192.168.4.1", s_ap_ssid, WIFI_AP_PASSWORD);
    char line[160];
    snprintf(line, sizeof(line), "* Wi-Fi setup AP '%s' (password '%s'), open http://192.168.4.1", s_ap_ssid,
             WIFI_AP_PASSWORD);
    web_log(line);
}

static void stop_ap(void)
{
    if (!s_ap_on || s_ap_clients > 0) return;
    esp_wifi_set_mode(WIFI_MODE_STA);
    s_ap_on = false;
    ESP_LOGI(TAG, "setup AP closed (station connected)");
}

static void reconnect_cb(void *arg)
{
    // Station retries make the radio hop channels, which drops phones on the setup AP
    if (s_ap_on && s_ap_clients > 0) {
        esp_timer_start_once(s_reconnect_timer, RECONNECT_US);
        return;
    }
    esp_wifi_connect();
}

static void fallback_cb(void *arg)
{
    if (!s_connected) start_ap();
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_START:
            if (s_have_creds) esp_wifi_connect();
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            if (s_connected) ESP_LOGW(TAG, "disconnected from '%s'", s_ssid);
            s_connected = false;
            s_ip[0] = 0;
            if (s_have_creds) esp_timer_start_once(s_reconnect_timer, RECONNECT_US);
            break;
        case WIFI_EVENT_AP_STACONNECTED:
            s_ap_clients++;
            break;
        case WIFI_EVENT_AP_STADISCONNECTED:
            if (s_ap_clients > 0) s_ap_clients--;
            if (s_connected) stop_ap();
            break;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        s_connected = true;
        ESP_LOGI(TAG, "connected to '%s', dashboard at http://%s", s_ssid, s_ip);
        char line[160];
        snprintf(line, sizeof(line), "* Wi-Fi connected to '%s', dashboard at http://%s", s_ssid, s_ip);
        web_log(line);
        stop_ap();
    }
}

void wifi_mgr_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    load_creds();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);  // we keep credentials ourselves
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), "ExploreLora-%02X%02X", mac[4], mac[5]);

    esp_timer_create_args_t rt = {.callback = reconnect_cb, .name = "wifi_rc"};
    esp_timer_create(&rt, &s_reconnect_timer);
    esp_timer_create_args_t ft = {.callback = fallback_cb, .name = "wifi_fb"};
    esp_timer_create(&ft, &s_fallback_timer);

    if (s_have_creds) {
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, s_ssid, sizeof(sta.sta.ssid));
        strncpy((char *)sta.sta.password, s_pass, sizeof(sta.sta.password));
        sta.sta.threshold.authmode = s_pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
        ESP_ERROR_CHECK(esp_wifi_start());
        esp_timer_start_once(s_fallback_timer, FALLBACK_AP_US);
        ESP_LOGI(TAG, "connecting to '%s'...", s_ssid);
    } else {
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_start());
        start_ap();
    }
}

bool wifi_mgr_connected(void) { return s_connected; }

void wifi_mgr_info(wifi_info_t *o)
{
    o->connected = s_connected;
    o->ap_on = s_ap_on;
    o->have_creds = s_have_creds;
    strncpy(o->ssid, s_have_creds ? s_ssid : "", sizeof(o->ssid) - 1);
    o->ssid[sizeof(o->ssid) - 1] = 0;
    strncpy(o->ip, s_ip, sizeof(o->ip) - 1);
    o->ip[sizeof(o->ip) - 1] = 0;
    strncpy(o->ap_ssid, s_ap_ssid, sizeof(o->ap_ssid) - 1);
    o->ap_ssid[sizeof(o->ap_ssid) - 1] = 0;
}
bool wifi_mgr_has_creds(void) { return s_have_creds; }

void wifi_mgr_status_line(char *buf, size_t n)
{
    if (s_connected) snprintf(buf, n, "IP %s", s_ip);
    else if (s_ap_on) snprintf(buf, n, "AP %s", s_ap_ssid);
    else if (s_have_creds) snprintf(buf, n, "WiFi connecting...");
    else snprintf(buf, n, "WiFi off");
}

int wifi_mgr_json(char *buf, size_t n)
{
    char ssid[80], ap[80];
    json_escape(ssid, sizeof(ssid), s_have_creds ? s_ssid : "");
    json_escape(ap, sizeof(ap), s_ap_ssid);
    int rssi = 0;
    wifi_ap_record_t rec;
    if (s_connected && esp_wifi_sta_get_ap_info(&rec) == ESP_OK) rssi = rec.rssi;
    return snprintf(buf, n,
                    "{\"connected\":%s,\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,"
                    "\"ap_on\":%s,\"ap_ssid\":\"%s\",\"ap_clients\":%d}",
                    s_connected ? "true" : "false", ssid, s_ip, rssi, s_ap_on ? "true" : "false", ap,
                    s_ap_clients);
}

int wifi_mgr_scan_json(char *buf, size_t n)
{
    wifi_scan_config_t sc = {.show_hidden = false};
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) return -1;
    uint16_t num = 20;
    wifi_ap_record_t recs[20];
    if (esp_wifi_scan_get_ap_records(&num, recs) != ESP_OK) return -1;

    int len = snprintf(buf, n, "[");
    for (int i = 0; i < num && len < (int)n - 100; i++) {
        char ssid[80];
        json_escape(ssid, sizeof(ssid), (const char *)recs[i].ssid);
        if (!ssid[0]) continue;
        len += snprintf(buf + len, n - len, "%s{\"ssid\":\"%s\",\"rssi\":%d,\"open\":%s}", len > 1 ? "," : "",
                        ssid, recs[i].rssi, recs[i].authmode == WIFI_AUTH_OPEN ? "true" : "false");
    }
    len += snprintf(buf + len, n - len, "]");
    return len;
}
