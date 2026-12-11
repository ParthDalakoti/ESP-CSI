/*
 * CSI Mesh Node
 *
 * Every board runs this same firmware. Each board:
 *   1. Broadcasts a small ESP-NOW packet MESH_SEND_HZ times per second.
 *   2. Records CSI from the packets of every other board running this firmware.
 *   3. If a router is configured, connects to it, pings it, and records CSI
 *      from the router's replies too.
 *
 * Output (one line per received packet, on the console):
 *   CSIA,<src_mac>,<kind P=peer R=router>,<seq>,<rssi>,<noise_floor>,<64 x 4-hex-digit amplitudes * 8>
 * Status line every 2 seconds:
 *   SELF,<own_mac>,<chip>,<channel>,<router 0/1>,<csi lines in last 2 s>,<dropped>
 *
 * Based on examples/get-started/csi_send, csi_recv and csi_recv_router.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_event.h"
#include "ping/ping_sock.h"
#include "lwip/ip4_addr.h"
#include "esp_csi_gain_ctrl.h"
#include "motion.h"
#include "uplink.h"

#define MESH_MAGIC          0x4D495343u   /* "CSIM" */
#define ESPNOW_BODY_OFFSET  15            /* same offset csi_recv uses for the ESP-NOW payload */
#define LLTF_SUBCARRIERS    64
#define QUEUE_LEN           64
#define CONNECT_TIMEOUT_MS  20000
#define GOT_IP_BIT          BIT0

static const char *TAG = "csi_mesh";

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
} mesh_pkt_t;

typedef struct {
    uint8_t  mac[6];
    char     kind;
    uint32_t seq;
    int8_t   rssi;
    int8_t   noise;
    uint16_t amp[LLTF_SUBCARRIERS];
} csi_rec_t;

static QueueHandle_t      s_queue;
static EventGroupHandle_t s_events;
static uint8_t            s_bssid[6];
static uint8_t            s_self_mac[6];
static volatile bool      s_router_mode;     /* trying to use the router */
static volatile bool      s_router_ok;       /* connected and pinging */
static volatile uint32_t  s_dropped;
static volatile uint32_t  s_lines;
static uint32_t           s_router_seq;

/* ------------------------------------------------------------------ CSI */

static void csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info->buf || info->len < LLTF_SUBCARRIERS * 2) {
        return;
    }

    csi_rec_t rec;
    if (s_router_ok && memcmp(info->mac, s_bssid, 6) == 0) {
        /* Only the router's replies to our own pings: steady rate, same path every time.
         * Frames the router sends to phones/laptops would add random noise. */
        if (memcmp(info->dmac, s_self_mac, 6) != 0) {
            return;
        }
        rec.kind = 'R';
        rec.seq  = s_router_seq++;
    } else if (info->payload && info->payload_len >= ESPNOW_BODY_OFFSET + sizeof(mesh_pkt_t)) {
        mesh_pkt_t pkt;
        memcpy(&pkt, info->payload + ESPNOW_BODY_OFFSET, sizeof(pkt));
        if (pkt.magic != MESH_MAGIC) {
            return;
        }
        rec.kind = 'P';
        rec.seq  = pkt.seq;
    } else {
        return;
    }

    const wifi_pkt_rx_ctrl_t *rx = &info->rx_ctrl;

    /* Undo automatic gain changes so amplitudes stay comparable over time.
     * The library only supports this on newer chips (not the original ESP32). */
    float comp = 1.0f;
#ifdef WIFI_CSI_PHY_GAIN_ENABLE
    static uint32_t s_gain_samples;
    uint8_t agc = 0;
    int8_t  fft = 0;
    esp_csi_gain_ctrl_get_rx_gain(rx, &agc, &fft);
    if (s_gain_samples < 100) {
        esp_csi_gain_ctrl_record_rx_gain(agc, fft);
        s_gain_samples++;
    }
    if (esp_csi_gain_ctrl_get_gain_compensation(&comp, agc, fft) != ESP_OK || !isfinite(comp) || comp <= 0) {
        comp = 1.0f;
    } else {
        /* The library compares against one baseline shared by all sources. A weak source
         * (the router) next to strong ones (nearby boards) would get scaled down to ~0 and
         * lose all detail when rounded. Keep only the *change* in gain for each source. */
        static struct { uint8_t mac[6]; float ref; } s_ref[8];
        static int s_ref_n;
        float ref = 0;
        int i;
        for (i = 0; i < s_ref_n; i++) {
            if (memcmp(s_ref[i].mac, info->mac, 6) == 0) {
                ref = s_ref[i].ref;
                break;
            }
        }
        if (i == s_ref_n && s_ref_n < 8) {
            memcpy(s_ref[s_ref_n].mac, info->mac, 6);
            s_ref[s_ref_n++].ref = ref = comp;
        }
        comp = ref > 0 ? comp / ref : 1.0f;
    }
#endif

    memcpy(rec.mac, info->mac, 6);
    rec.rssi  = rx->rssi;
    rec.noise = rx->noise_floor;
    for (int i = 0; i < LLTF_SUBCARRIERS; i++) {
        float im  = (int8_t)info->buf[2 * i];
        float re  = (int8_t)info->buf[2 * i + 1];
        float amp = sqrtf(im * im + re * re) * comp * 8.0f;
        rec.amp[i] = amp > 65535.0f ? 65535 : (uint16_t)amp;
    }

    if (xQueueSend(s_queue, &rec, 0) != pdTRUE) {
        s_dropped++;
    }
}

static void csi_init(void)
{
    /* LLTF only: it exists in every OFDM frame, from boards and routers alike */
    wifi_csi_config_t cfg = {
        .lltf_en           = true,
        .htltf_en          = false,
        .stbc_htltf2_en    = false,
        .ltf_merge_en      = false,
        .channel_filter_en = true,
        .manu_scale        = false,
        .shift             = 0,
    };
    /* No promiscuous mode: we only need frames sent to us (ESP-NOW broadcasts and the
     * router's ping replies). Capturing every frame on the channel flooded the receive
     * buffers and made the server connection stall. */
    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(csi_rx_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

/* --------------------------------------------------------------- output */

static void process_task(void *arg)
{
    static const char hex[] = "0123456789abcdef";
    static char line[64 + LLTF_SUBCARRIERS * 4 + 2];
    csi_rec_t r;

    for (;;) {
        if (xQueueReceive(s_queue, &r, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        motion_add(r.mac, r.kind, r.rssi, r.amp);
#if CONFIG_MESH_SERIAL_CSI
        int n = snprintf(line, sizeof(line), "CSIA," MACSTR ",%c,%lu,%d,%d,",
                         MAC2STR(r.mac), r.kind, (unsigned long)r.seq, r.rssi, r.noise);
        for (int i = 0; i < LLTF_SUBCARRIERS; i++) {
            uint16_t v = r.amp[i];
            line[n++] = hex[(v >> 12) & 0xF];
            line[n++] = hex[(v >> 8) & 0xF];
            line[n++] = hex[(v >> 4) & 0xF];
            line[n++] = hex[v & 0xF];
        }
        line[n++] = '\n';
        fwrite(line, 1, n, stdout);
#endif
        s_lines++;
    }
}

static void status_task(void *arg)
{
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    for (;;) {
        uint8_t ch = 0;
        wifi_second_chan_t sc;
        esp_wifi_get_channel(&ch, &sc);
        uint32_t lines = s_lines;
        s_lines = 0;
        printf("SELF," MACSTR ",%s,%d,%d,%lu,%lu\n", MAC2STR(mac), CONFIG_IDF_TARGET, ch,
               s_router_ok ? 1 : 0, (unsigned long)lines, (unsigned long)s_dropped);
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ---------------------------------------------------------------- Wi-Fi */

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED && s_router_mode) {
        s_router_ok = false;
        xEventGroupClearBits(s_events, GOT_IP_BIT);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            memcpy(s_bssid, ap.bssid, 6);
        }
        esp_wifi_set_ps(WIFI_PS_NONE);
        s_router_ok = true;
        xEventGroupSetBits(s_events, GOT_IP_BIT);
    }
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, s_self_mac));

    s_router_mode = strlen(CONFIG_MESH_WIFI_SSID) > 0;
    if (s_router_mode) {
        wifi_config_t wc = { 0 };
        strlcpy((char *)wc.sta.ssid, CONFIG_MESH_WIFI_SSID, sizeof(wc.sta.ssid));
        strlcpy((char *)wc.sta.password, CONFIG_MESH_WIFI_PASSWORD, sizeof(wc.sta.password));
        wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    }

    /* 20 MHz everywhere: works with any router and keeps all boards identical */
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    if (s_router_mode) {
        ESP_LOGI(TAG, "connecting to router \"%s\"", CONFIG_MESH_WIFI_SSID);
        esp_wifi_connect();
        EventBits_t bits = xEventGroupWaitBits(s_events, GOT_IP_BIT, pdFALSE, pdTRUE,
                                               pdMS_TO_TICKS(CONNECT_TIMEOUT_MS));
        if (bits & GOT_IP_BIT) {
            ESP_LOGI(TAG, "router connected, bssid " MACSTR, MAC2STR(s_bssid));
            return;
        }
        ESP_LOGW(TAG, "router not reachable, falling back to channel %d without router",
                 CONFIG_MESH_FALLBACK_CHANNEL);
        s_router_mode = false;
        esp_wifi_disconnect();
    }
    ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_MESH_FALLBACK_CHANNEL, WIFI_SECOND_CHAN_NONE));
}

static void ping_router_start(void)
{
    esp_netif_ip_info_t ip;
    esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_STA_DEF"), &ip);
    ESP_LOGI(TAG, "ip " IPSTR ", pinging gateway " IPSTR, IP2STR(&ip.ip), IP2STR(&ip.gw));

    esp_ping_config_t pc = ESP_PING_DEFAULT_CONFIG();
    pc.count           = 0;   /* forever */
    pc.interval_ms     = 1000 / CONFIG_MESH_PING_HZ;
    pc.timeout_ms      = 1000;
    pc.data_size       = 1;
    pc.task_stack_size = 3072;
    pc.target_addr.type = ESP_IPADDR_TYPE_V4;
    pc.target_addr.u_addr.ip4.addr = ip4_addr_get_u32(&ip.gw);

    esp_ping_callbacks_t cbs = { 0 };
    esp_ping_handle_t h = NULL;
    if (esp_ping_new_session(&pc, &cbs, &h) == ESP_OK) {
        esp_ping_start(h);
    }
}

/* -------------------------------------------------------------- ESP-NOW */

static void espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    esp_now_peer_info_t peer = {
        .channel   = 0,              /* 0 = whatever channel Wi-Fi is on */
        .ifidx     = WIFI_IF_STA,
        .encrypt   = false,
        .peer_addr = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
    };
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    esp_now_rate_config_t rate = {
        .phymode = WIFI_PHY_MODE_HT20,
        .rate    = WIFI_PHY_RATE_MCS0_LGI,
        .ersu    = false,
        .dcm     = false,
    };
    ESP_ERROR_CHECK(esp_now_set_peer_rate_config(peer.peer_addr, &rate));
}

static void send_task(void *arg)
{
    static const uint8_t bcast[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    mesh_pkt_t pkt = { .magic = MESH_MAGIC, .seq = 0 };
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000 / CONFIG_MESH_SEND_HZ);

    for (;;) {
        esp_err_t err = esp_now_send(bcast, (const uint8_t *)&pkt, sizeof(pkt));
        if (err != ESP_OK && (pkt.seq % 500) == 0) {
            ESP_LOGW(TAG, "esp_now_send: %s", esp_err_to_name(err));
        }
        pkt.seq++;
        vTaskDelayUntil(&last, period);
    }
}

/* ----------------------------------------------------------------- main */

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Routine Wi-Fi driver logs would land in the middle of CSI lines */
    esp_log_level_set("wifi", ESP_LOG_WARN);
    esp_log_level_set("wifi_init", ESP_LOG_WARN);
    esp_log_level_set("phy_init", ESP_LOG_WARN);

    s_queue  = xQueueCreate(QUEUE_LEN, sizeof(csi_rec_t));
    s_events = xEventGroupCreate();

    motion_init();
    wifi_init();
    espnow_init();
    csi_init();
    if (s_router_ok) {
        ping_router_start();
        uint8_t ch = 0;
        wifi_second_chan_t sc;
        esp_wifi_get_channel(&ch, &sc);
        uplink_start(s_self_mac, ch);
    }

    xTaskCreate(process_task, "csi_process", 4096, NULL, 4, NULL);
    xTaskCreate(status_task, "csi_status", 3072, NULL, 3, NULL);
    xTaskCreate(send_task, "csi_send", 3072, NULL, 5, NULL);

    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    ESP_LOGI(TAG, "node " MACSTR " (%s) running, router %s", MAC2STR(mac), CONFIG_IDF_TARGET,
             s_router_ok ? "ON" : "OFF");
}
