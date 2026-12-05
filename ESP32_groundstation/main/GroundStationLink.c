/**
 * @file GroundStationLink.c
 * @brief ESP32 Ground-Station UDP <-> UART2 transparent bridge firmware.
 *
 * Connects to the CubeSat SoftAP in STA mode, forwards raw byte streams
 * between UDP and UART2 (ground-station STM32), and sends periodic peer probes
 * so downlink telemetry begins even before uplink commands are transmitted.
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

#define WIFI_SSID          "CubeSat_UDP_AP"
#define WIFI_PASS          "cubesat123"     // Empty string selects open auth.
#define CUBESAT_AP_IP      "192.168.4.1"
#define UDP_PORT           8888
#define BUF_SIZE           512

#define ENABLE_RX_HEXDUMP  1                // 1 to log packet hex dumps, 0 to disable.
#define HEXDUMP_MAX_BYTES  64

#define UART_PORT_NUM      UART_NUM_2
#define UART_BAUD_RATE     115200
#define UART_TX_PIN        GPIO_NUM_17
#define UART_RX_PIN        GPIO_NUM_16

#define WIFI_CONNECTED_BIT BIT0

static const char *TAG = "GS_UDP_UART_BRIDGE";

static EventGroupHandle_t s_wifi_event_group = NULL;
static volatile int s_udp_sock = -1;
static volatile TickType_t s_last_udp_rx_tick = 0;

/** @brief Logs a byte buffer as an uppercase hex dump (truncated at HEXDUMP_MAX_BYTES). */
static void log_hex_dump(const char *label, const uint8_t *data, size_t len)
{
#if ENABLE_RX_HEXDUMP
    if (data == NULL || len == 0) {
        return;
    }

    size_t dump_len = (len > HEXDUMP_MAX_BYTES) ? HEXDUMP_MAX_BYTES : len;
    char hex_str[(HEXDUMP_MAX_BYTES * 3) + 1];
    size_t pos = 0;

    for (size_t i = 0; i < dump_len; i++) {
        pos += (size_t)snprintf(hex_str + pos, sizeof(hex_str) - pos, "%02X ", data[i]);
    }

    if (len > HEXDUMP_MAX_BYTES) {
        ESP_LOGI(TAG, "%s (%u B, first %u B): %s...",
                 label, (unsigned)len, (unsigned)HEXDUMP_MAX_BYTES, hex_str);
    } else {
        ESP_LOGI(TAG, "%s (%u B): %s", label, (unsigned)len, hex_str);
    }
#else
    (void)label;
    (void)data;
    (void)len;
#endif
}

/** @brief Configures UART2 (115200 8N1, no flow control) for the STM32 link. */
static void uart2_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, BUF_SIZE * 2, BUF_SIZE * 2, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, UART_TX_PIN, UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/** @brief Handles Wi-Fi STA connection, reconnect backoff, and IPv4 acquisition events. */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "Wi-Fi STA started, connecting to %s...", WIFI_SSID);
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG, "Disconnected from %s, reconnecting...", WIFI_SSID);
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected, got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/** @brief Starts Wi-Fi STA mode and connects to the CubeSat SoftAP. */
static void wifi_init_sta(void)
{
    /* Stagger radio startup slightly after boot/peripheral init */
    vTaskDelay(pdMS_TO_TICKS(1000));

    s_wifi_event_group = xEventGroupCreate();
    configASSERT(s_wifi_event_group != NULL);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    if (strlen(WIFI_PASS) == 0) {
        wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(44)); /* ~11 dBm */
}

static struct sockaddr_in make_cubesat_addr(void)
{
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(UDP_PORT);
    inet_aton(CUBESAT_AP_IP, &addr.sin_addr);
    return addr;
}

/** @brief Sends a short UDP probe so the CubeSat ESP32 learns this station's IP/port. */
static void send_peer_probe(int sock)
{
    static const char probe[] = "hello_gs";
    struct sockaddr_in dest = make_cubesat_addr();
    sendto(sock, probe, sizeof(probe) - 1U, 0, (struct sockaddr *)&dest, sizeof(dest));
    ESP_LOGI(TAG, "Sent peer registration probe to %s:%d", CUBESAT_AP_IP, UDP_PORT);
}

/** @brief Receives UDP downlink datagrams, maintains peer registration, and forwards to UART2. */
static void udp_rx_task(void *pvParameters)
{
    (void)pvParameters;
    uint8_t rx_buf[BUF_SIZE];

    while (1) {
        xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(TAG, "Failed to create socket: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        struct timeval tv = {
            .tv_sec = 2,
            .tv_usec = 0,
        };
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        struct sockaddr_in bind_addr = {
            .sin_addr.s_addr = htonl(INADDR_ANY),
            .sin_family = AF_INET,
            .sin_port = htons(UDP_PORT),
        };
        if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
            ESP_LOGE(TAG, "Failed to bind socket: errno %d", errno);
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        s_udp_sock = sock;
        ESP_LOGI(TAG, "Ground Station UDP <-> UART2 bridge ready (target %s:%d)",
                 CUBESAT_AP_IP, UDP_PORT);

        /* Register our IP/port with ESP32_commlink so CubeSat telemetry starts flowing */
        send_peer_probe(sock);

        while ((xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) != 0) {
            struct sockaddr_in source_addr;
            socklen_t socklen = sizeof(source_addr);

            int len = recvfrom(sock, rx_buf, sizeof(rx_buf), 0,
                               (struct sockaddr *)&source_addr, &socklen);
            if (len < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    /* Re-send peer probe periodically if no downlink UDP packets have arrived recently */
                    if ((xTaskGetTickCount() - s_last_udp_rx_tick) >= pdMS_TO_TICKS(5000)) {
                        send_peer_probe(sock);
                    }
                    continue;
                }
                ESP_LOGE(TAG, "recvfrom failed: errno %d", errno);
                break;
            }

            if (len > 0) {
                s_last_udp_rx_tick = xTaskGetTickCount();
                log_hex_dump("UDP RX -> UART2", rx_buf, (size_t)len);
                uart_write_bytes(UART_PORT_NUM, (const char *)rx_buf, (size_t)len);
            }
        }

        s_udp_sock = -1;
        shutdown(sock, 0);
        close(sock);
    }
    vTaskDelete(NULL);
}

/** @brief Reads UART2 uplink bytes and transmits them over UDP to the CubeSat SoftAP. */
static void uart_tx_task(void *pvParameters)
{
    (void)pvParameters;
    uint8_t uart_buf[BUF_SIZE];
    const struct sockaddr_in dest_addr = make_cubesat_addr();

    while (1) {
        int len = uart_read_bytes(UART_PORT_NUM, uart_buf, sizeof(uart_buf), pdMS_TO_TICKS(20));
        int sock = s_udp_sock;
        if (len > 0 && sock >= 0 &&
            (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) != 0) {
            log_hex_dump("UART2 RX -> UDP", uart_buf, (size_t)len);
            sendto(sock, uart_buf, (size_t)len, 0,
                   (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        }
    }
    vTaskDelete(NULL);
}

/** @brief Initializes NVS, UART2, Wi-Fi STA, and bridge tasks. */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    uart2_init();
    wifi_init_sta();

    xTaskCreate(udp_rx_task, "udp_rx", 4096, NULL, 5, NULL);
    xTaskCreate(uart_tx_task, "uart_tx", 4096, NULL, 5, NULL);
}

