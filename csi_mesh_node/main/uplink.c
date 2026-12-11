#include "uplink.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_crt_bundle.h"
#include "esp_websocket_client.h"
#include "motion.h"

#define SEND_PERIOD_MS 200
#define MSG_MAX        1400

static const char *TAG = "uplink";

static esp_websocket_client_handle_t s_client;
static char s_node[18];
static char s_headers[160];

static bool contains(const char *data, int len, const char *needle)
{
    int nl = strlen(needle);
    for (int i = 0; i + nl <= len; i++) {
        if (memcmp(data + i, needle, nl) == 0) {
            return true;
        }
    }
    return false;
}

static void ws_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_websocket_event_data_t *ev = data;
    switch (id) {
    case WEBSOCKET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "connected to server");
        break;
    case WEBSOCKET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "disconnected from server, will retry");
        break;
    case WEBSOCKET_EVENT_DATA:
        /* op_code 1 = text. The only command is {"t":"recal"} */
        if (ev->op_code == 1 && ev->data_len > 0 && ev->data_len < 64 &&
                contains(ev->data_ptr, ev->data_len, "\"recal\"")) {
            ESP_LOGI(TAG, "recalibrate requested by server");
            motion_recalibrate();
        }
        break;
    default:
        break;
    }
}

static int append(char *buf, int n, const char *fmt, ...)
{
    if (n < 0 || n >= MSG_MAX) {
        return -1;
    }
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(buf + n, MSG_MAX - n, fmt, ap);
    va_end(ap);
    return (w < 0 || n + w >= MSG_MAX) ? -1 : n + w;
}

static void uplink_task(void *arg)
{
    static char msg[MSG_MAX];
    static motion_link_info_t links[MOTION_MAX_LINKS];

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SEND_PERIOD_MS));
        if (!esp_websocket_client_is_connected(s_client)) {
            continue;
        }
        uint8_t ch = 0;
        wifi_second_chan_t sc;
        esp_wifi_get_channel(&ch, &sc);

        int k = motion_snapshot(links, MOTION_MAX_LINKS);
        int n = append(msg, 0, "{\"t\":\"m\",\"node\":\"%s\",\"chip\":\"%s\",\"ch\":%d,\"up\":%lld,\"heap\":%lu,\"links\":[",
                       s_node, CONFIG_IDF_TARGET, ch, esp_timer_get_time() / 1000000,
                       (unsigned long)esp_get_free_heap_size());
        for (int i = 0; i < k; i++) {
            const motion_link_info_t *l = &links[i];
            n = append(msg, n, "%s{\"src\":\"" MACSTR "\",\"k\":\"%c\",\"lvl\":%.3f,\"m\":%.3f,\"thr\":%.3f,"
                       "\"rssi\":%d,\"pps\":%.1f,\"cal\":%.1f}",
                       i ? "," : "", MAC2STR(l->src), l->kind, l->level, l->metric, l->threshold,
                       l->rssi, l->pps, l->cal_left);
        }
        n = append(msg, n, "]}");
        if (n > 0) {
            /* Generous timeout: a failed send makes the client drop and redo the TLS connection */
            esp_websocket_client_send_text(s_client, msg, n, pdMS_TO_TICKS(5000));
        }
    }
}

void uplink_start(const uint8_t self_mac[6], uint8_t channel)
{
    if (strlen(CONFIG_MESH_SERVER_URL) == 0) {
        ESP_LOGI(TAG, "no server URL set, uplink off");
        return;
    }
    snprintf(s_node, sizeof(s_node), MACSTR, MAC2STR(self_mac));
    snprintf(s_headers, sizeof(s_headers), "Authorization: Bearer %s\r\n", CONFIG_MESH_DEVICE_KEY);

    esp_websocket_client_config_t cfg = {
        .uri                  = CONFIG_MESH_SERVER_URL,
        .headers              = s_headers,
        .crt_bundle_attach    = esp_crt_bundle_attach,   /* checks the server's HTTPS certificate */
        .reconnect_timeout_ms = 5000,
        .network_timeout_ms   = 10000,
        .ping_interval_sec    = 10,
        .buffer_size          = 2048,
        .task_stack           = 6144,
    };
    s_client = esp_websocket_client_init(&cfg);
    if (!s_client) {
        ESP_LOGE(TAG, "websocket init failed");
        return;
    }
    esp_websocket_register_events(s_client, WEBSOCKET_EVENT_ANY, ws_event, NULL);
    esp_websocket_client_start(s_client);
    xTaskCreate(uplink_task, "uplink", 4096, NULL, 3, NULL);
    ESP_LOGI(TAG, "uplink to %s started", CONFIG_MESH_SERVER_URL);
}
