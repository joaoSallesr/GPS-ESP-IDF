#include "header.h"

static const char *TAG_WIFI = "WIFI";
static const char *TAG_TCP  = "TCP";

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG_WIFI, "WiFi lost, reconnecting");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG_WIFI, "Raw stream at " IPSTR ":%d", IP2STR(&e->ip_info.ip), RAW_TCP_PORT);
    }
}

void wifi_init(void) {
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    wifi_config_t wc = {0};
    strlcpy((char *)wc.sta.ssid, CONFIG_WIFI_SSID, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, CONFIG_WIFI_PASS, sizeof(wc.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE); // evita rajadas e atrasos por economia de energia
}

void task_tcp_server(void *pvParameters) {
    uint8_t buf[512];

    int srv = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_port        = htons(RAW_TCP_PORT),
    };
    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(srv, 1) != 0) {
        ESP_LOGE(TAG_TCP, "TCP bind/listen failed");
        vTaskDelete(NULL);
    }

    int cli = -1;
    while (true) {
        if (cli < 0) {
            // sem cliente: drena o buffer para evitar que encha (bloqueante 50 ms)
            xStreamBufferReceive(xRawStream, buf, sizeof(buf), pdMS_TO_TICKS(50));

            fd_set rf;
            FD_ZERO(&rf);
            FD_SET(srv, &rf);
            struct timeval tv = {.tv_sec = 0, .tv_usec = 0}; // poll imediato após o drain

            if (select(srv + 1, &rf, NULL, NULL, &tv) > 0) {
                cli = accept(srv, NULL, NULL);
                if (cli >= 0) {
                    // limpa dados acumulados enquanto não havia cliente
                    while (xStreamBufferReceive(xRawStream, buf, sizeof(buf), 0) > 0);
                    struct timeval snd = {.tv_sec = 2, .tv_usec = 0};
                    int            nd  = 1;
                    setsockopt(cli, SOL_SOCKET, SO_SNDTIMEO, &snd, sizeof(snd));
                    setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
                    ESP_LOGI(TAG_TCP, "Client connected");
                }
            }
            continue;
        }

        size_t n   = xStreamBufferReceive(xRawStream, buf, sizeof(buf), pdMS_TO_TICKS(100));
        size_t off = 0;
        while (off < n) {
            int w = send(cli, buf + off, n - off, 0);
            if (w < 0) {
                ESP_LOGW(TAG_TCP, "Client gone (dropped=%u)", (unsigned)atomic_load(&raw_dropped));
                close(cli);
                cli = -1;
                break;
            }
            off += w;
        }
    }
}