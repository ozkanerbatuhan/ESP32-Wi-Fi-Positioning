/*
 * WiFi RSSI locator + web UI for ESP32-S3 (ESP-IDF)
 *
 * Runs in APSTA mode:
 *   - SoftAP "ESP32-Locator-XXXX" hosts a web interface (http://192.168.4.1)
 *   - STA interface continuously scans nearby access points
 *
 * The web UI shows every nearby router's SSID, BSSID (MAC), smoothed RSSI in
 * dBm (with min/max), channel and estimated distance. It also drives a
 * calibration flow: pick an AP, enter the real distance, and the device
 * samples RSSI for 10 seconds at that spot to capture the dBm spread. Repeat
 * at different distances and the log-distance model (RSSI@1m and the path
 * loss exponent) is re-fitted automatically by linear regression.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_mac.h"

static const char *TAG = "wifi_locator";

/* ---- SoftAP config (from menuconfig) ---- */
#define AP_MAX_CONN   4

/* ---- scanning / tracking ---- */
#define MAX_APS            32
#define MAX_TRACKED        32
#define SCAN_PERIOD_MS     1500    /* normal scan cadence */
#define CALIB_SCAN_MS      300     /* faster cadence while calibrating */
#define RSSI_EMA_ALPHA     0.3f

/* ---- calibration ---- */
#define CALIB_DURATION_MS  10000
#define MAX_CALIB_POINTS   16

/* embedded web page */
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

/* ---- distance model (mutable, refined by calibration) ---- */
static float s_rssi_at_1m = -40.0f;
static float s_path_loss  = 2.7f;

static float rssi_to_distance(float rssi)
{
    return powf(10.0f, (s_rssi_at_1m - rssi) / (10.0f * s_path_loss));
}

/* ---- shared state, guarded by s_lock ---- */
typedef struct {
    uint8_t bssid[6];
    char    ssid[33];
    float   rssi_ema;
    int8_t  rssi_min, rssi_max, rssi_last;
    uint8_t channel;
    bool    in_use;
    bool    seen_this_scan;
} tracked_ap_t;

typedef struct {
    float  distance;
    float  rssi_avg;
    int8_t rssi_min, rssi_max;
    int    samples;
} calib_point_t;

static SemaphoreHandle_t s_lock;
static tracked_ap_t  s_tracked[MAX_TRACKED];
static calib_point_t s_calib_points[MAX_CALIB_POINTS];
static int  s_calib_count;

/* active 10 s measurement */
static bool    s_calib_active;
static uint8_t s_calib_bssid[6];
static uint8_t s_calib_channel;
static float   s_calib_distance;
static int64_t s_calib_start_us;
static int     s_calib_n;
static int     s_calib_sum;
static int8_t  s_calib_min, s_calib_max;

/* ---------------- tracking ---------------- */
static void track_ap(const wifi_ap_record_t *rec)
{
    tracked_ap_t *slot = NULL;
    for (int i = 0; i < MAX_TRACKED; i++) {
        if (s_tracked[i].in_use && memcmp(s_tracked[i].bssid, rec->bssid, 6) == 0) {
            s_tracked[i].rssi_ema += RSSI_EMA_ALPHA * (rec->rssi - s_tracked[i].rssi_ema);
            if (rec->rssi < s_tracked[i].rssi_min) s_tracked[i].rssi_min = rec->rssi;
            if (rec->rssi > s_tracked[i].rssi_max) s_tracked[i].rssi_max = rec->rssi;
            s_tracked[i].rssi_last = rec->rssi;
            s_tracked[i].channel = rec->primary;
            s_tracked[i].seen_this_scan = true;
            return;
        }
        if (!s_tracked[i].in_use && slot == NULL) slot = &s_tracked[i];
    }
    if (slot) {
        memcpy(slot->bssid, rec->bssid, 6);
        strlcpy(slot->ssid, (const char *)rec->ssid, sizeof(slot->ssid));
        slot->rssi_ema = rec->rssi;
        slot->rssi_min = slot->rssi_max = slot->rssi_last = rec->rssi;
        slot->channel = rec->primary;
        slot->seen_this_scan = true;
        slot->in_use = true;
    }
}

/* ---------------- model fitting ----------------
 * Fit rssi = A - 10*n*log10(d) by least squares over calibration points.
 * => A (intercept at log10(1)=0) is RSSI@1m, slope = -10*n.
 */
static void recompute_model(void)
{
    if (s_calib_count < 2) return;
    double sx = 0, sy = 0, sxy = 0, sxx = 0;
    int N = s_calib_count;
    for (int i = 0; i < N; i++) {
        double x = log10((double)s_calib_points[i].distance);
        double y = s_calib_points[i].rssi_avg;
        sx += x; sy += y; sxy += x * y; sxx += x * x;
    }
    double denom = (double)N * sxx - sx * sx;
    if (fabs(denom) < 1e-9) return;   /* all points at same distance */
    double slope = ((double)N * sxy - sx * sy) / denom;
    double intercept = (sy - slope * sx) / N;
    double n = -slope / 10.0;
    if (n < 1.0) n = 1.0;
    if (n > 6.0) n = 6.0;
    s_rssi_at_1m = (float)intercept;
    s_path_loss  = (float)n;
    ESP_LOGI(TAG, "Model updated: RSSI@1m=%.1f dBm  n=%.2f  (%d points)",
             s_rssi_at_1m, s_path_loss, N);
}

/* ---------------- scan task ---------------- */
static void do_scan(uint8_t only_channel)
{
    wifi_scan_config_t cfg = {
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .channel = only_channel,            /* 0 = all channels */
        .scan_time.active = { .min = 80, .max = 200 },
    };
    if (esp_wifi_scan_start(&cfg, true) != ESP_OK) return;

    wifi_ap_record_t recs[MAX_APS];
    uint16_t num = MAX_APS;
    if (esp_wifi_scan_get_ap_records(&num, recs) != ESP_OK) return;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MAX_TRACKED; i++) s_tracked[i].seen_this_scan = false;

    for (int i = 0; i < num; i++) {
        track_ap(&recs[i]);
        if (s_calib_active && memcmp(recs[i].bssid, s_calib_bssid, 6) == 0) {
            int8_t r = recs[i].rssi;
            if (s_calib_n == 0) { s_calib_min = s_calib_max = r; }
            else { if (r < s_calib_min) s_calib_min = r; if (r > s_calib_max) s_calib_max = r; }
            s_calib_sum += r;
            s_calib_n++;
        }
    }

    if (s_calib_active &&
        (esp_timer_get_time() - s_calib_start_us) >= (int64_t)CALIB_DURATION_MS * 1000) {
        if (s_calib_n > 0 && s_calib_count < MAX_CALIB_POINTS) {
            calib_point_t *p = &s_calib_points[s_calib_count++];
            p->distance = s_calib_distance;
            p->rssi_avg = (float)s_calib_sum / s_calib_n;
            p->rssi_min = s_calib_min;
            p->rssi_max = s_calib_max;
            p->samples  = s_calib_n;
            ESP_LOGI(TAG, "Calib point: d=%.2f m  avg=%.1f  range=%d..%d  (%d samples)",
                     p->distance, p->rssi_avg, p->rssi_min, p->rssi_max, p->samples);
            recompute_model();
        } else if (s_calib_n == 0) {
            ESP_LOGW(TAG, "Calibration: target AP never seen, point discarded");
        } else if (s_calib_count >= MAX_CALIB_POINTS) {
            ESP_LOGW(TAG, "Calibration: table is full (%d points), point discarded", MAX_CALIB_POINTS);
        }
        s_calib_active = false;
    }
    xSemaphoreGive(s_lock);
}

static void scan_task(void *arg)
{
    while (true) {
        bool calib; uint8_t ch;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        calib = s_calib_active; ch = s_calib_channel;
        xSemaphoreGive(s_lock);

        do_scan(calib ? ch : 0);
        vTaskDelay(pdMS_TO_TICKS(calib ? CALIB_SCAN_MS : SCAN_PERIOD_MS));
    }
}

/* ---------------- HTTP handlers ---------------- */
static esp_err_t root_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, index_html_start, index_html_end - index_html_start - 1);
    return ESP_OK;
}

static void mac_str(const uint8_t b[6], char out[18])
{
    snprintf(out, 18, "%02x:%02x:%02x:%02x:%02x:%02x", b[0], b[1], b[2], b[3], b[4], b[5]);
}

/* JSON-escape a string into a buffer (handles ", \\ and control chars) */
static void json_escape(const char *in, char *out, int outsz)
{
    int j = 0;
    for (int i = 0; in[i] && j < outsz - 7; i++) {
        unsigned char c = in[i];
        if (c == '"' || c == '\\') { out[j++] = '\\'; out[j++] = c; }
        else if (c < 0x20)         { j += snprintf(out + j, outsz - j, "\\u%04x", c); }
        else                       { out[j++] = c; }
    }
    out[j] = '\0';
}

static esp_err_t scan_get(httpd_req_t *req)
{
    char buf[256], esc[80];
    httpd_resp_set_type(req, "application/json");

    xSemaphoreTake(s_lock, portMAX_DELAY);

    snprintf(buf, sizeof(buf), "{\"model\":{\"rssi1m\":%.1f,\"n\":%.2f},\"calib\":{\"active\":%s",
             s_rssi_at_1m, s_path_loss, s_calib_active ? "true" : "false");
    httpd_resp_sendstr_chunk(req, buf);

    if (s_calib_active) {
        int64_t rem = (int64_t)CALIB_DURATION_MS * 1000 - (esp_timer_get_time() - s_calib_start_us);
        if (rem < 0) rem = 0;
        snprintf(buf, sizeof(buf), ",\"remaining_ms\":%lld,\"distance\":%.2f,\"n\":%d",
                 rem / 1000, s_calib_distance, s_calib_n);
        httpd_resp_sendstr_chunk(req, buf);
        if (s_calib_n > 0) {
            snprintf(buf, sizeof(buf), ",\"avg\":%.1f,\"min\":%d,\"max\":%d",
                     (float)s_calib_sum / s_calib_n, s_calib_min, s_calib_max);
            httpd_resp_sendstr_chunk(req, buf);
        }
    }
    httpd_resp_sendstr_chunk(req, "},\"aps\":[");

    bool first = true;
    for (int i = 0; i < MAX_TRACKED; i++) {
        if (!s_tracked[i].in_use || !s_tracked[i].seen_this_scan) continue;
        char mac[18]; mac_str(s_tracked[i].bssid, mac);
        json_escape(s_tracked[i].ssid, esc, sizeof(esc));
        snprintf(buf, sizeof(buf),
                 "%s{\"ssid\":\"%s\",\"bssid\":\"%s\",\"rssi\":%.1f,\"min\":%d,\"max\":%d,\"ch\":%d,\"dist\":%.2f}",
                 first ? "" : ",", esc, mac, s_tracked[i].rssi_ema,
                 s_tracked[i].rssi_min, s_tracked[i].rssi_max, s_tracked[i].channel,
                 rssi_to_distance(s_tracked[i].rssi_ema));
        httpd_resp_sendstr_chunk(req, buf);
        first = false;
    }
    httpd_resp_sendstr_chunk(req, "],\"points\":[");

    for (int i = 0; i < s_calib_count; i++) {
        snprintf(buf, sizeof(buf),
                 "%s{\"distance\":%.2f,\"avg\":%.1f,\"min\":%d,\"max\":%d,\"samples\":%d}",
                 i ? "" : "", s_calib_points[i].distance, s_calib_points[i].rssi_avg,
                 s_calib_points[i].rssi_min, s_calib_points[i].rssi_max, s_calib_points[i].samples);
        if (i) { char tmp[2] = ","; httpd_resp_sendstr_chunk(req, tmp); }
        httpd_resp_sendstr_chunk(req, buf);
    }

    xSemaphoreGive(s_lock);

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);   /* end response */
    return ESP_OK;
}

static bool parse_bssid(const char *s, uint8_t out[6])
{
    unsigned v[6];
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6)
        return false;
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)v[i];
    return true;
}

/* Minimal JSON value extractors for the tiny POST bodies we receive. */
static bool json_get_string(const char *body, const char *key, char *out, int outsz)
{
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(body, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    p = strchr(p, '"');
    if (!p) return false;
    p++;
    int j = 0;
    while (*p && *p != '"' && j < outsz - 1) out[j++] = *p++;
    out[j] = '\0';
    return j > 0;
}

static bool json_get_number(const char *body, const char *key, double *out)
{
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(body, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    *out = atof(p + 1);
    return true;
}

static esp_err_t calib_start_post(httpd_req_t *req)
{
    char buf[160];
    int len = req->content_len < (int)sizeof(buf) - 1 ? req->content_len : (int)sizeof(buf) - 1;
    int got = httpd_req_recv(req, buf, len);
    if (got <= 0) { httpd_resp_send_500(req); return ESP_FAIL; }
    buf[got] = '\0';

    char bssid_str[24];
    double dist = 0;
    uint8_t bssid[6];
    bool ok = json_get_string(buf, "bssid", bssid_str, sizeof(bssid_str)) &&
              json_get_number(buf, "distance", &dist) &&
              dist > 0 && parse_bssid(bssid_str, bssid);

    if (ok) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_calib_count >= MAX_CALIB_POINTS) {
            xSemaphoreGive(s_lock);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"The calibration table is full (16 points). Reset the points to measure again.\"}");
            return ESP_OK;
        }
        /* grab the target's current channel for fast single-channel scans */
        uint8_t ch = 0;
        for (int i = 0; i < MAX_TRACKED; i++)
            if (s_tracked[i].in_use && memcmp(s_tracked[i].bssid, bssid, 6) == 0) {
                ch = s_tracked[i].channel; break;
            }
        memcpy(s_calib_bssid, bssid, 6);
        s_calib_channel  = ch;
        s_calib_distance = (float)dist;
        s_calib_start_us = esp_timer_get_time();
        s_calib_n = 0; s_calib_sum = 0;
        s_calib_active = true;
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "Calibration started: d=%.2f m, channel %d", (float)dist, ch);
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, ok ? "{\"ok\":true}" : "{\"ok\":false}");
    return ESP_OK;
}

static esp_err_t calib_clear_post(httpd_req_t *req)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_calib_count = 0;
    s_calib_active = false;
    s_rssi_at_1m = -40.0f;
    s_path_loss  = 2.7f;
    xSemaphoreGive(s_lock);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static void start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &config));

    httpd_uri_t uris[] = {
        { .uri = "/",                 .method = HTTP_GET,  .handler = root_get },
        { .uri = "/api/scan",         .method = HTTP_GET,  .handler = scan_get },
        { .uri = "/api/calib/start",  .method = HTTP_POST, .handler = calib_start_post },
        { .uri = "/api/calib/clear",  .method = HTTP_POST, .handler = calib_clear_post },
    };
    for (int i = 0; i < (int)(sizeof(uris) / sizeof(uris[0])); i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uris[i]));
}

/* ---------------- WiFi (APSTA) ---------------- */
static void wifi_init_apsta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    if (strlen(CONFIG_AP_PASSWORD) < 8) {
        ESP_LOGE(TAG, "CONFIG_AP_PASSWORD must be at least 8 characters for WPA2 (got %d)",
                 (int)strlen(CONFIG_AP_PASSWORD));
        abort();
    }

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));

    /* An SSID has at most 32 bytes: cut a long prefix, never the MAC suffix. */
    char ssid[33];
    snprintf(ssid, sizeof(ssid), "%.27s-%02X%02X", CONFIG_AP_SSID_PREFIX, mac[4], mac[5]);

    wifi_config_t ap = {
        .ap = {
            .channel = CONFIG_AP_CHANNEL,
            .max_connection = AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    /* A 32 byte SSID fills the field, so there is no room for a terminator. */
    memcpy(ap.ap.ssid, ssid, strlen(ssid));
    ap.ap.ssid_len = strlen(ssid);
    strlcpy((char *)ap.ap.password, CONFIG_AP_PASSWORD, sizeof(ap.ap.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "SoftAP up: SSID '%s'  channel %d  -> http://192.168.4.1", ssid, CONFIG_AP_CHANNEL);
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(err);
    }

    s_lock = xSemaphoreCreateMutex();

    wifi_init_apsta();
    start_webserver();

    xTaskCreate(scan_task, "scan_task", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Ready. Connect to the board's Wi-Fi network and open http://192.168.4.1");
}
