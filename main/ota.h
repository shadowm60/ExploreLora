// Over-the-air firmware update over HTTP, with rollback protection
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "esp_http_server.h"

// POST /api/ota handler: body = raw .bin, header X-OTA-Key = CONFIG_EXPLORELORA_OTA_KEY
esp_err_t ota_http_upload(httpd_req_t *req);

// JSON object: running version/slot, pending-verify state, version in the other slot
int ota_fw_json(char *buf, size_t n);

// If this firmware was just installed by OTA, wait until healthy() stays true for
// 10 s and mark it valid; if that doesn't happen within CONFIG_EXPLORELORA_OTA_VERIFY_S,
// roll back to the previous firmware. Does nothing for USB-flashed firmware.
void ota_start_verify(bool (*healthy)(void));
