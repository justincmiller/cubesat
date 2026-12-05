/**
 * @file CubeSatLink.c
 * @brief ESP32 CubeSat-side UDP <-> UART bridge firmware.
 *
 * Hosts a Wi-Fi SoftAP and bidirectionally forwards raw byte streams between
 * UDP and UART2 (STM32 controller), latching the latest UDP sender as peer.
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

/* WIFI PARAMS */
#define WIFI_SSID          "CubeSat_UDP_AP"
#define WIFI_PASS          "cubesat123"   
#define UDP_PORT           8888
#define BUF_SIZE           512

/* UART PARAMS */
#define UART_PORT_NUM      UART_NUM_2
#define UART_BAUD_RATE     115200
#define UART_TX_PIN        GPIO_NUM_17
#define UART_RX_PIN        GPIO_NUM_16

/* CONTROL PARAMS */
#define ENABLE_RX_HEXDUMP  1                // 1 to log packet hex dumps, 0 to disable.
#define HEXDUMP_MAX_BYTES  64

static const char *TAG = "UDP_UART_BRIDGE";

static int s_udp_sock = -1;
static struct sockaddr_in s_peer_addr = {0};
static bool s_has_peer = false;
static SemaphoreHandle_t s_peer_mutex = NULL; // Guards s_peer_addr and s_has_peer.



/** @brief Logs a byte buffer as a hex dump, Used for testing and debugging. */
static void log_hex_dump(const char *label, const uint8_t *data, size_t len)
{
#if ENABLE_RX_HEXDUMP
    if (data == NULL || len == 0) {
        return;
    }

    size_t dump_len = (len > HEXDUMP_MAX_BYTES) ? HEXDUMP_MAX_BYTES : len;
    /* Each byte takes 3 chars ("AA "), plus null terminator */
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

/** @brief Configures UART2 for the STM32 link. */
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

/** @brief Starts the Wi-Fi SoftAP after a short boot delay to stagger peak current. */
static void wifi_init_softap(void)
{
    /* Stagger radio startup slightly after boot/peripheral init */
    vTaskDelay(pdMS_TO_TICKS(1500));

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .password = WIFI_PASS,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    if (strlen(WIFI_PASS) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(44)); /* ~11 dBm */

    ESP_LOGI(TAG, "SoftAP started. SSID:%s IP:192.168.4.1", WIFI_SSID);
}

/** @brief Receives UDP datagrams, latches the sender as peer, and forwards bytes to UART2. */
static void udp_rx_task(void *pvParameters)
{
    uint8_t rx_buf[BUF_SIZE];

    while (1) {
        struct sockaddr_in dest_addr = {
            .sin_addr.s_addr = htonl(INADDR_ANY),
            .sin_family = AF_INET,
            .sin_port = htons(UDP_PORT),
        };

        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(TAG, "Failed to create socket: errno %d", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        int reuse = 1;
        setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

        if (bind(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) < 0) {
            ESP_LOGE(TAG, "Failed to bind socket: errno %d", errno);
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        s_udp_sock = sock;
        ESP_LOGI(TAG, "UDP <-> UART2 bridge listening on port %d", UDP_PORT);

        while (1) {
            struct sockaddr_in source_addr;
            socklen_t socklen = sizeof(source_addr);

            int len = recvfrom(sock, rx_buf, sizeof(rx_buf), 0,
                               (struct sockaddr *)&source_addr, &socklen);
            if (len < 0) {
                ESP_LOGE(TAG, "recvfrom failed: errno %d", errno);
                break;
            }

            if (len > 0) {
                if (xSemaphoreTake(s_peer_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    s_peer_addr = source_addr;
                    s_has_peer = true;
                    xSemaphoreGive(s_peer_mutex);
                }

                log_hex_dump("UDP RX -> UART2", rx_buf, (size_t)len);

                /* Forward UDP payload directly to STM32 Nucleo over UART2 */
                uart_write_bytes(UART_PORT_NUM, (const char *)rx_buf, (size_t)len);
            }
        }

        s_udp_sock = -1;
        shutdown(sock, 0);
        close(sock);
    }
    vTaskDelete(NULL);
}

/** @brief Reads UART2 bytes and forwards them over UDP to the latched peer. */
static void uart_tx_task(void *pvParameters)
{
    uint8_t uart_buf[BUF_SIZE];

    while (1) {
        int len = uart_read_bytes(UART_PORT_NUM, uart_buf, sizeof(uart_buf), pdMS_TO_TICKS(20));
        if (len > 0 && s_udp_sock >= 0) {
            log_hex_dump("UART2 RX -> UDP", uart_buf, (size_t)len);

            struct sockaddr_in peer_copy = {0};
            bool have_peer = false;

            if (xSemaphoreTake(s_peer_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                have_peer = s_has_peer;
                peer_copy = s_peer_addr;
                xSemaphoreGive(s_peer_mutex);
            }

            if (have_peer) {
                sendto(s_udp_sock, uart_buf, (size_t)len, 0,
                       (struct sockaddr *)&peer_copy, sizeof(peer_copy));
            }
        }
    }
    vTaskDelete(NULL);
}

/** @brief Initializes NVS, UART2, Wi-Fi SoftAP, and bridge tasks. */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_peer_mutex = xSemaphoreCreateMutex();
    configASSERT(s_peer_mutex != NULL);

    uart2_init();
    wifi_init_softap();

    xTaskCreate(udp_rx_task, "udp_rx", 4096, NULL, 5, NULL);
    xTaskCreate(uart_tx_task, "uart_tx", 4096, NULL, 5, NULL);
}
