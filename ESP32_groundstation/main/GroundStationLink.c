/**
 * @file GroundStationLink.c
 * @brief ESP32 Ground-Station UDP <-> UART2 transparent bridge firmware.
 *
 * @details
 * Configures the ESP32 as a Wi-Fi Station (STA) that connects to the CubeSat
 * SoftAP (`CubeSat_UDP_AP`). Once connected, two FreeRTOS tasks bidirectionally
 * bridge raw byte streams between UDP port @ref UDP_PORT and UART2 (connected to
 * the ground-station STM32 Nucleo). Sends periodic peer-registration probes so
 * the CubeSat ESP32 learns this station's IP/port even before uplink commands
 * are transmitted.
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

/* ============================================================================
 * Configuration Macros
 * ========================================================================== */

/** @name Wi-Fi Station & Network Configuration
 * @{ */
#define WIFI_SSID          "CubeSat_UDP_AP" /**< Target CubeSat SoftAP SSID. */
#define WIFI_PASS          "cubesat123"     /**< WPA2-PSK passphrase (empty string selects open auth). */
#define CUBESAT_AP_IP      "192.168.4.1"    /**< Static IPv4 address of the CubeSat SoftAP. */
#define UDP_PORT           8888             /**< UDP port used for uplink and downlink datagrams. */
#define BUF_SIZE           512              /**< Transfer buffer size in bytes for UDP and UART. */
/** @} */

/** @name Debug Hex-Dump Configuration
 * @{ */
/** @brief Set to 1 to log received UDP/UART packets as hex dumps, or 0 to disable. */
#define ENABLE_RX_HEXDUMP  1
#define HEXDUMP_MAX_BYTES  64               /**< Maximum number of bytes printed per hex dump. */
/** @} */

/** @name UART2 Hardware Configuration
 * @{ */
#define UART_PORT_NUM      UART_NUM_2       /**< ESP-IDF UART peripheral connected to STM32. */
#define UART_BAUD_RATE     115200           /**< UART2 baud rate in bps. */
#define UART_TX_PIN        GPIO_NUM_17      /**< GPIO pin mapped to UART2 TX. */
#define UART_RX_PIN        GPIO_NUM_16      /**< GPIO pin mapped to UART2 RX. */
/** @} */

/** @brief Event group bit indicating an active Wi-Fi STA connection with IPv4 address. */
#define WIFI_CONNECTED_BIT BIT0

/* ============================================================================
 * Module State
 * ========================================================================== */

static const char *TAG = "GS_UDP_UART_BRIDGE"; /**< ESP_LOG tag for this module. */

static EventGroupHandle_t s_wifi_event_group = NULL; /**< FreeRTOS event group tracking Wi-Fi connectivity. */
static volatile int s_udp_sock = -1;                 /**< Active UDP socket descriptor (-1 when closed). */
static volatile TickType_t s_last_udp_rx_tick = 0;   /**< FreeRTOS tick count of last received UDP packet. */

/* ============================================================================
 * Helper Functions
 * ========================================================================== */

/**
 * @brief Logs a byte buffer as an uppercase hexadecimal dump via ESP_LOGI.
 *
 * @details
 * Output is compiled out when @ref ENABLE_RX_HEXDUMP is 0. Buffers longer than
 * @ref HEXDUMP_MAX_BYTES are truncated with a trailing ellipsis.
 *
 * @param[in] label Descriptive prefix printed before the byte count and hex data.
 * @param[in] data  Pointer to the byte buffer to dump.
 * @param[in] len   Number of valid bytes in @p data.
 */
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

/**
 * @brief Initializes UART2 for communication with the ground-station STM32 Nucleo.
 *
 * @details
 * Configures 115200 8N1 with hardware flow control disabled, installs RX/TX ring
 * buffers of size `BUF_SIZE * 2`, and assigns @ref UART_TX_PIN and @ref UART_RX_PIN.
 */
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

/**
 * @brief ESP-IDF event handler for Wi-Fi STA and IP events.
 *
 * @details
 * Initiates connection on `WIFI_EVENT_STA_START`, clears @ref WIFI_CONNECTED_BIT
 * and schedules a reconnect on `WIFI_EVENT_STA_DISCONNECTED`, and sets
 * @ref WIFI_CONNECTED_BIT once an IPv4 address is obtained (`IP_EVENT_STA_GOT_IP`).
 *
 * @param[in] arg        Unused user argument.
 * @param[in] event_base Event base identifier (`WIFI_EVENT` or `IP_EVENT`).
 * @param[in] event_id   Specific event ID within @p event_base.
 * @param[in] event_data Event-specific payload (e.g., `ip_event_got_ip_t *`).
 */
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

/**
 * @brief Initializes the Wi-Fi driver in Station (STA) mode and starts connecting.
 *
 * @details
 * Delays 1000 ms before starting the radio, creates @ref s_wifi_event_group,
 * registers @ref wifi_event_handler for Wi-Fi and IP events, configures the STA
 * credentials from @ref WIFI_SSID and @ref WIFI_PASS, and caps TX power to ~11 dBm.
 */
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

/**
 * @brief Builds a `sockaddr_in` targeting the CubeSat SoftAP UDP endpoint.
 *
 * @return Populated IPv4 socket address for @ref CUBESAT_AP_IP on @ref UDP_PORT.
 */
static struct sockaddr_in make_cubesat_addr(void)
{
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(UDP_PORT);
    inet_aton(CUBESAT_AP_IP, &addr.sin_addr);
    return addr;
}

/**
 * @brief Sends a lightweight UDP probe packet to register with the CubeSat bridge.
 *
 * @details
 * Transmits `"hello_gs"` to @ref CUBESAT_AP_IP:@ref UDP_PORT so the CubeSat ESP32
 * latches this ground station's IP and port for downlink telemetry.
 *
 * @param[in] sock Open UDP socket descriptor used to transmit the probe.
 */
static void send_peer_probe(int sock)
{
    static const char probe[] = "hello_gs";
    struct sockaddr_in dest = make_cubesat_addr();
    sendto(sock, probe, sizeof(probe) - 1U, 0, (struct sockaddr *)&dest, sizeof(dest));
    ESP_LOGI(TAG, "Sent peer registration probe to %s:%d", CUBESAT_AP_IP, UDP_PORT);
}

/* ============================================================================
 * FreeRTOS Tasks
 * ========================================================================== */

/**
 * @brief FreeRTOS task that receives UDP downlink datagrams and writes them to UART2.
 *
 * @details
 * Waits for @ref WIFI_CONNECTED_BIT, binds a UDP socket on @ref UDP_PORT with a
 * 2-second receive timeout, and sends an initial peer probe. Forwards any received
 * UDP payload to UART2 and re-sends the peer probe if 5 seconds elapse without
 * downlink traffic. Tears down and reopens the socket on disconnect or error.
 *
 * @param[in] pvParameters Unused FreeRTOS task parameter.
 */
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

/**
 * @brief FreeRTOS task that reads UART2 uplink bytes and forwards them over UDP.
 *
 * @details
 * Polls UART2 with a 20 ms read timeout. When bytes are available, the UDP socket
 * is open, and Wi-Fi is connected (@ref WIFI_CONNECTED_BIT), transmits the raw
 * buffer to @ref CUBESAT_AP_IP:@ref UDP_PORT.
 *
 * @param[in] pvParameters Unused FreeRTOS task parameter.
 */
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

/* ============================================================================
 * Application Entry Point
 * ========================================================================== */

/**
 * @brief ESP-IDF application entry point for the Ground Station link bridge.
 *
 * @details
 * Initializes NVS flash (erasing and re-initializing if no free pages or a new
 * NVS version is detected), initializes UART2 and the Wi-Fi STA interface, and
 * spawns @ref udp_rx_task and @ref uart_tx_task.
 */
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
