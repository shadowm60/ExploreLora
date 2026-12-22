// HTTP dashboard: status JSON, live log, lock control, Wi-Fi setup
#pragma once
#include <stddef.h>

void web_log_init(void);  // call before anything logs
void web_start(void);     // after wifi_mgr_start (needs the network stack)

// Append one log line (thread safe). Shown in the dashboard's live log.
void web_log(const char *line);

// Reboot in ~1.5 s (lets the HTTP response go out first).
void web_restart_soon(void);

// Escape a string for use inside JSON double quotes.
void json_escape(char *dst, size_t n, const char *src);

// Provided by main.c
int app_status_json(char *buf, size_t n);
void app_set_lock(int combo, const char *source);  // combo -1 = resume scan
void app_set_mode(int mode, const char *source);   // 0 = LoRa scan, 1 = wM-Bus listen
