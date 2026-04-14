#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "index_html.h"

static const char *TAG = "STIFFNESS";

#include "secrets.h"

#define UART_NUM            UART_NUM_1
#define TXD_PIN             GPIO_NUM_5
#define RXD_PIN             GPIO_NUM_3
#define RDE_PIN             GPIO_NUM_4
#define BAUD_RATE           115200
#define SLAVE_ADDR          0x01
#define BUF_SIZE            256

#define HX711_SCK_PIN       GPIO_NUM_2
#define HX711_DT_PIN        GPIO_NUM_1
#define HX711_GAIN_128      1
#define HX711_ERROR         0x80000000
#define COUNTS_PER_NEWTON   10691.0f

#define MAX_POINTS          5000

typedef struct {
    float force_n;
    float displacement_mm;
} DataPoint;

static DataPoint data_points[MAX_POINTS];
static int data_count = 0;
static bool collecting = false;
static int32_t hx711_tare = 0;
static float distance_tare = 0.0f;
static float live_force = 0.0f;
static float live_distance = 0.0f;

// ─── CRC16 ───────────────────────────────────────────────────────────────────
static uint16_t crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}

// ─── Linear Regression ───────────────────────────────────────────────────────
typedef struct {
    float slope;
    float intercept;
    float r_squared;
} LinearFit;

static LinearFit linear_regression(DataPoint *points, int start, int count) {
    LinearFit result = {0, 0, 0};
    if (count < 2) return result;

    float sum_x = 0, sum_y = 0, sum_xx = 0, sum_xy = 0;
    for (int i = start; i < start + count; i++) {
        float x = points[i].displacement_mm;
        float y = points[i].force_n;
        sum_x  += x;
        sum_y  += y;
        sum_xx += x * x;
        sum_xy += x * y;
    }
    float n = (float)count;
    float denom = n * sum_xx - sum_x * sum_x;
    if (fabsf(denom) < 1e-10f) return result;

    result.slope     = (n * sum_xy - sum_x * sum_y) / denom;
    result.intercept = (sum_y - result.slope * sum_x) / n;

    float mean_y = sum_y / n;
    float ss_tot = 0, ss_res = 0;
    for (int i = start; i < start + count; i++) {
        float y = points[i].force_n;
        float y_pred = result.slope * points[i].displacement_mm + result.intercept;
        ss_tot += (y - mean_y) * (y - mean_y);
        ss_res += (y - y_pred) * (y - y_pred);
    }
    if (ss_tot > 1e-10f) result.r_squared = 1.0f - ss_res / ss_tot;
    return result;
}

static int find_reversal(void) {
    if (data_count < 10) return -1;
    int reversal = 0;
    float max_disp = 0;
    for (int i = 0; i < data_count; i++) {
        float d = fabsf(data_points[i].displacement_mm);
        if (d > max_disp) {
            max_disp = d;
            reversal = i;
        }
    }
    if (reversal < 10 || reversal > data_count - 10) return -1;
    return reversal;
}

// ─── RS485 / Bojke ───────────────────────────────────────────────────────────
static void rs485_init(void) {
    gpio_set_direction(RDE_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(RDE_PIN, 0);
    uart_config_t uart_config = {
        .baud_rate  = BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);
    uart_param_config(UART_NUM, &uart_config);
    uart_set_pin(UART_NUM, TXD_PIN, RXD_PIN, RDE_PIN, UART_PIN_NO_CHANGE);
    uart_set_mode(UART_NUM, UART_MODE_RS485_HALF_DUPLEX);
}

static int read_distance(float *distance_mm) {
    uint8_t request[8];
    request[0] = SLAVE_ADDR;
    request[1] = 0x04;
    request[2] = 0x00;
    request[3] = 0x00;
    request[4] = 0x00;
    request[5] = 0x02;
    uint16_t crc = crc16(request, 6);
    request[6] = crc & 0xFF;
    request[7] = (crc >> 8) & 0xFF;

    gpio_set_level(RDE_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(1));
    uart_flush(UART_NUM);
    uart_write_bytes(UART_NUM, request, sizeof(request));
    uart_wait_tx_done(UART_NUM, pdMS_TO_TICKS(100));
    gpio_set_level(RDE_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    uart_flush_input(UART_NUM);

    uint8_t response[BUF_SIZE];
    int len = uart_read_bytes(UART_NUM, response, BUF_SIZE, pdMS_TO_TICKS(50));
    if (len < 7) return -1;

    int start = 0;
    while (start < len && response[start] != SLAVE_ADDR) start++;
    if (start >= len) return -1;

    uint16_t resp_crc = crc16(response + start, len - start - 2);
    uint16_t recv_crc = response[len-2] | (response[len-1] << 8);
    if (resp_crc != recv_crc) return -1;

    int32_t raw = (response[start+3] << 24) | (response[start+4] << 16) |
                  (response[start+5] << 8)  |  response[start+6];
    *distance_mm = raw / 1000.0f;

    if (*distance_mm > 35.0f || *distance_mm < 25.0f) return -1;
    return 0;
}

// ─── HX711 ───────────────────────────────────────────────────────────────────
static void hx711_init(void) {
    gpio_set_direction(HX711_SCK_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(HX711_DT_PIN, GPIO_MODE_INPUT);
    gpio_set_level(HX711_SCK_PIN, 0);
}

static bool hx711_is_ready(void) {
    return gpio_get_level(HX711_DT_PIN) == 0;
}

static int32_t hx711_read_raw(void) {
    int timeout = 200;
    while (!hx711_is_ready() && timeout-- > 0) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (timeout <= 0) return HX711_ERROR;

    int32_t raw = 0;
    for (int i = 0; i < 24; i++) {
        gpio_set_level(HX711_SCK_PIN, 1);
        esp_rom_delay_us(2);
        raw = (raw << 1) | gpio_get_level(HX711_DT_PIN);
        gpio_set_level(HX711_SCK_PIN, 0);
        esp_rom_delay_us(2);
    }
    for (int i = 0; i < HX711_GAIN_128; i++) {
        gpio_set_level(HX711_SCK_PIN, 1);
        esp_rom_delay_us(2);
        gpio_set_level(HX711_SCK_PIN, 0);
        esp_rom_delay_us(2);
    }
    if (raw & 0x800000) raw |= 0xFF000000;
    return raw;
}

static int32_t hx711_read_average(int samples) {
    int64_t sum = 0;
    int count = 0;
    while (count < samples) {
        int32_t val = hx711_read_raw();
        if (val != HX711_ERROR) {
            sum += val;
            count++;
        }
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    return (int32_t)(sum / samples);
}

// ─── WiFi ─────────────────────────────────────────────────────────────────────
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi disconnected, retrying...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Open http://" IPSTR " in your browser", IP2STR(&event->ip_info.ip));
    }
}

static void wifi_init(void) {
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);
    wifi_config_t wifi_config = {
        .sta = {
            .ssid     = WIFI_SSID,
            .password = WIFI_PASSWORD,
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
}

// ─── HTTP Server ──────────────────────────────────────────────────────────────
static esp_err_t handler_root(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, HTML_PAGE, strlen(HTML_PAGE));
    return ESP_OK;
}

static esp_err_t handler_start(httpd_req_t *req) {
    collecting = true;
    data_count = 0;
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

static esp_err_t handler_stop(httpd_req_t *req) {
    collecting = false;
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

static esp_err_t handler_reset(httpd_req_t *req) {
    collecting = false;
    data_count = 0;
    httpd_resp_send(req, "OK", 2);
    return ESP_OK;
}

static esp_err_t handler_data(httpd_req_t *req) {
    float stiffness_load = 0, stiffness_unload = 0, backlash = 0;
    float r2_load = 0, r2_unload = 0;

    int reversal = find_reversal();
    if (reversal > 0) {
        LinearFit load   = linear_regression(data_points, 0, reversal);
        LinearFit unload = linear_regression(data_points, reversal, data_count - reversal);
        stiffness_load   = load.slope;
        stiffness_unload = unload.slope;
        r2_load          = load.r_squared;
        r2_unload        = unload.r_squared;

        if (fabsf(load.slope) > 0.001f && fabsf(unload.slope) > 0.001f) {
            float x_load   = -load.intercept   / load.slope;
            float x_unload = -unload.intercept / unload.slope;
            backlash = fabsf(x_unload - x_load);
        }
    }

    char buf[256];
    snprintf(buf, sizeof(buf),
        "{\"force\":%.3f,\"displacement\":%.3f,"
        "\"stiffness_load\":%.3f,\"stiffness_unload\":%.3f,"
        "\"r2_load\":%.3f,\"r2_unload\":%.3f,"
        "\"backlash\":%.3f,\"count\":%d}",
        live_force, live_distance,
        stiffness_load, stiffness_unload,
        r2_load, r2_unload,
        backlash, data_count);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, strlen(buf));
    return ESP_OK;
}

static esp_err_t handler_points(httpd_req_t *req) {
    char from_str[32] = "0";
    int from = 0;
    if (httpd_req_get_url_query_str(req, from_str, sizeof(from_str)) == ESP_OK) {
        char val[16];
        if (httpd_query_key_value(from_str, "from", val, sizeof(val)) == ESP_OK) {
            from = atoi(val);
        }
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "[");
    for (int i = from; i < data_count; i++) {
        char buf[64];
        snprintf(buf, sizeof(buf), "%s{\"x\":%.3f,\"y\":%.3f}",
            i > from ? "," : "",
            data_points[i].displacement_mm,
            data_points[i].force_n);
        httpd_resp_sendstr_chunk(req, buf);
    }
    httpd_resp_sendstr_chunk(req, "]");
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static void start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    httpd_start(&server, &config);

    httpd_uri_t uris[] = {
        {.uri="/",       .method=HTTP_GET, .handler=handler_root},
        {.uri="/start",  .method=HTTP_GET, .handler=handler_start},
        {.uri="/stop",   .method=HTTP_GET, .handler=handler_stop},
        {.uri="/reset",  .method=HTTP_GET, .handler=handler_reset},
        {.uri="/data",   .method=HTTP_GET, .handler=handler_data},
        {.uri="/points", .method=HTTP_GET, .handler=handler_points},
    };
    for (int i = 0; i < 6; i++) httpd_register_uri_handler(server, &uris[i]);
    ESP_LOGI(TAG, "Web server started");
}

// ─── Main sensor task ─────────────────────────────────────────────────────────
static void sensor_task(void *pvParameters) {
    rs485_init();
    hx711_init();

    vTaskDelay(pdMS_TO_TICKS(500));
    for (int i = 0; i < 5; i++) {
        hx711_read_raw();
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    ESP_LOGI(TAG, "Taring sensors...");
    hx711_tare = hx711_read_average(10);
    ESP_LOGI(TAG, "HX711 tare: %ld", hx711_tare);

    float dist = 0;
    for (int i = 0; i < 5; i++) {
        if (read_distance(&dist) == 0) {
            distance_tare = dist;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGI(TAG, "Distance tare: %.3f mm", distance_tare);

    while (1) {
        float distance = 0;
        int32_t force_raw = hx711_read_raw();
        bool dist_ok = (read_distance(&distance) == 0);
        bool force_ok = (force_raw != HX711_ERROR);

        if (force_ok) {
            float new_force = (force_raw - hx711_tare) / COUNTS_PER_NEWTON;
            if (fabsf(new_force - live_force) < 2.0f) {
                live_force = new_force;
            }
        }
        if (dist_ok) {
            live_distance = distance - distance_tare;
        }

        if (dist_ok && force_ok && collecting && data_count < MAX_POINTS) {
            if (fabsf(live_force) < 10.0f && fabsf(live_distance) < 10.0f) {
                data_points[data_count].force_n = live_force;
                data_points[data_count].displacement_mm = live_distance;
                data_count++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ─── app_main ─────────────────────────────────────────────────────────────────
void app_main(void) {
    ESP_LOGI(TAG, "Stiffness Tester starting...");
    nvs_flash_init();
    wifi_init();
    vTaskDelay(pdMS_TO_TICKS(3000));
    start_webserver();
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, NULL);
}