#include "ota.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "web.h"

static const char *TAG = "ota";
static volatile bool s_busy = false;

// The app description sits right after the image header and the first segment header
#define DESC_OFFSET (sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t))
#define DESC_END    (DESC_OFFSET + sizeof(esp_app_desc_t))

static bool key_ok(httpd_req_t *req)
{
    char key[80] = "";
    if (httpd_req_get_hdr_value_str(req, "X-OTA-Key", key, sizeof(key)) != ESP_OK) return false;
    const char *want = CONFIG_EXPLORELORA_OTA_KEY;
    size_t a = strlen(key), b = strlen(want);
    unsigned diff = a ^ b;
    for (size_t i = 0; i < a && i < b; i++) diff |= key[i] ^ want[i];  // constant time over the key
    return diff == 0 && b > 0;
}

static esp_err_t fail(httpd_req_t *req, const char *status, const char *msg)
{
    ESP_LOGW(TAG, "upload rejected: %s", msg);
    char line[128];
    snprintf(line, sizeof(line), "* OTA upload rejected: %s", msg);
    web_log(line);
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, msg);
}

esp_err_t ota_http_upload(httpd_req_t *req)
{
    if (!key_ok(req)) return fail(req, "403 Forbidden", "wrong or missing X-OTA-Key");
    if (s_busy) return fail(req, "409 Conflict", "another upload is in progress");

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) return fail(req, "500 Internal Server Error", "no OTA partition (flash once over USB first)");
    if (req->content_len < DESC_END || req->content_len > part->size)
        return fail(req, "400 Bad Request", "image size is wrong for this device");

    char *buf = malloc(4096);
    if (!buf) return fail(req, "500 Internal Server Error", "out of memory");
    s_busy = true;

    esp_ota_handle_t h = 0;
    bool begun = false;
    size_t total = 0, fill = 0;
    int timeouts = 0;
    const char *err = NULL;
    char version[33] = "?";

    while (total < req->content_len) {
        int r = httpd_req_recv(req, buf + fill, 4096 - fill);
        if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts < 5) continue;
        if (r <= 0) {
            err = "connection lost during upload";
            break;
        }
        timeouts = 0;
        fill += r;
        total += r;

        if (!begun) {
            if (fill < DESC_END && total < req->content_len) continue;  // need the header first
            const esp_image_header_t *ih = (const esp_image_header_t *)buf;
            const esp_app_desc_t *d = (const esp_app_desc_t *)(buf + DESC_OFFSET);
            const esp_app_desc_t *me = esp_app_get_description();
            if (ih->magic != ESP_IMAGE_HEADER_MAGIC || d->magic_word != ESP_APP_DESC_MAGIC_WORD) {
                err = "not an ESP-IDF app image (upload build/explore_lora.bin)";
                break;
            }
            if (strncmp(d->project_name, me->project_name, sizeof(d->project_name)) != 0) {
                err = "image is for a different project";
                break;
            }
            strncpy(version, d->version, sizeof(version) - 1);
            ESP_LOGI(TAG, "receiving version %s (%u bytes) into %s", version, (unsigned)req->content_len,
                     part->label);
            if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
                err = "esp_ota_begin failed";
                break;
            }
            begun = true;
        }
        if (esp_ota_write(h, buf, fill) != ESP_OK) {
            err = "flash write failed";
            break;
        }
        fill = 0;
    }
    free(buf);

    if (!err && begun) {
        esp_err_t e = esp_ota_end(h);
        begun = false;
        if (e == ESP_ERR_OTA_VALIDATE_FAILED) err = "image failed validation (corrupt upload?)";
        else if (e != ESP_OK) err = "esp_ota_end failed";
        else if (esp_ota_set_boot_partition(part) != ESP_OK) err = "could not select the new image";
    }
    if (begun) esp_ota_abort(h);
    s_busy = false;
    if (err) return fail(req, "500 Internal Server Error", err);

    char line[128];
    snprintf(line, sizeof(line), "* OTA: version %s written to %s, rebooting", version, part->label);
    ESP_LOGI(TAG, "%s", line + 2);
    web_log(line);
    snprintf(line, sizeof(line), "OK: version %s installed in %s. Rebooting...", version, part->label);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, line);
    web_restart_soon();
    return ESP_OK;
}

int ota_fw_json(char *buf, size_t n)
{
    const esp_app_desc_t *me = esp_app_get_description();
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    esp_ota_get_state_partition(run, &st);

    char other[33] = "";
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    esp_app_desc_t od;
    if (next && esp_ota_get_partition_description(next, &od) == ESP_OK) strncpy(other, od.version, sizeof(other) - 1);

    char v[80], o[80];
    json_escape(v, sizeof(v), me->version);
    json_escape(o, sizeof(o), other);
    return snprintf(buf, n,
                    "{\"version\":\"%s\",\"date\":\"%s\",\"time\":\"%s\",\"idf\":\"%s\",\"partition\":\"%s\","
                    "\"pending\":%s,\"other_version\":\"%s\"}",
                    v, me->date, me->time, me->idf_ver, run ? run->label : "?",
                    st == ESP_OTA_IMG_PENDING_VERIFY ? "true" : "false", o);
}

static bool (*s_healthy)(void);

static void verify_task(void *arg)
{
    int stable = 0;
    for (int s = 0; s < CONFIG_EXPLORELORA_OTA_VERIFY_S; s++) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        stable = s_healthy() ? stable + 1 : 0;
        if (stable >= 10) {
            esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGI(TAG, "new firmware verified, rollback cancelled");
            web_log("* OTA: new firmware verified (radio + Wi-Fi OK)");
            vTaskDelete(NULL);
            return;
        }
    }
    ESP_LOGE(TAG, "new firmware not healthy after %d s, rolling back", CONFIG_EXPLORELORA_OTA_VERIFY_S);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_ota_mark_app_invalid_rollback_and_reboot();
    vTaskDelete(NULL);  // only reached if there is nothing to roll back to
}

void ota_start_verify(bool (*healthy)(void))
{
    esp_ota_img_states_t st;
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (esp_ota_get_state_partition(run, &st) != ESP_OK || st != ESP_OTA_IMG_PENDING_VERIFY) return;
    ESP_LOGW(TAG, "running new firmware from %s: verifying for up to %d s", run->label,
             CONFIG_EXPLORELORA_OTA_VERIFY_S);
    s_healthy = healthy;
    xTaskCreatePinnedToCore(verify_task, "ota_verify", 3072, NULL, 3, NULL, 0);
}
