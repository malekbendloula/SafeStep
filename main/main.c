#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "esp_littlefs.h"
#include "mqtt_client.h"
#include "mbedtls/base64.h"
#include "cJSON.h"
#include "vision_yolo.h"
#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"

// --- 1. Wi-Fi & MQTT Configuration (EDIT YOUR WI-FI HERE) ---
#define WIFI_SSID       CONFIG_SAFESTEP_WIFI_SSID
#define WIFI_PASS       CONFIG_SAFESTEP_WIFI_PASSWORD
#define MQTT_BROKER_URI CONFIG_SAFESTEP_MQTT_BROKER_URI
#define TOPIC_TELEMETRY "safestep/telemetry"
#define TOPIC_CMD       "safestep/cmd"
#define TOPIC_HISTORY   "safestep/history"
#define TOPIC_IMAGE     "safestep/image"    // dashboard -> ESP32 (JPEG en base64)
#define TOPIC_RESULT    "safestep/result"   // ESP32 -> dashboard (verdict YOLO)

// --- 1b. Vision (YOLO) configuration ---
#define MAX_B64           (64 * 1024)       // taille max d'une photo recue (base64)
#define CONF_TH           0.40f             // seuil de confiance des detections YOLO
#define IA_HOLD_SAFE_MS   10000             // duree d'affichage du statut IA:... (zone sure)
#define IA_HOLD_DANGER_MS 30000             // duree d'affichage d'un danger detecte

// --- 2. Hardware Pins (ESP32-S3 UNO + mbed Shield) ---
#define I2C_SDA_PIN     GPIO_NUM_8
#define I2C_SCL_PIN     GPIO_NUM_9
#define MMA7660_ADDR    0x4C
#define LM75B_ADDR      0x48

#define PIN_LCD_MOSI    GPIO_NUM_11
#define PIN_LCD_SCK     GPIO_NUM_12
#define PIN_LCD_CS      GPIO_NUM_10
#define PIN_LCD_A0      GPIO_NUM_14
#define PIN_LCD_RST     GPIO_NUM_13

#define LED_R_PIN       GPIO_NUM_20
#define LED_G_PIN       GPIO_NUM_46
#define LED_B_PIN       GPIO_NUM_21
#define SOS_BTN_PIN     GPIO_NUM_19
#define SPEAKER_PIN     GPIO_NUM_3
#define POT1_ADC_CHAN   ADC_CHANNEL_3 // IO4

static const char *TAG = "SAFESTEP";
static i2c_master_dev_handle_t mma_dev, lm75_dev;
static spi_device_handle_t spi_lcd;
static adc_oneshot_unit_handle_t adc1_handle;
static esp_mqtt_client_handle_t mqtt_client = NULL;
static SemaphoreHandle_t state_mutex;

// --- Shared Patient & System State ---
typedef struct {
    int bpm;
    int bpm_max;
    float temp_c;
    float acc_norm;
    int sos;
    bool alert;
    bool wifi_connected;
    bool mqtt_connected;
    char status[32];
} system_state_t;

static system_state_t sys_state = {
    .bpm = 75, .bpm_max = 130, .temp_c = 25.0f, .acc_norm = 1.0f,
    .sos = 0, .alert = false, .wifi_connected = false, .mqtt_connected = false,
    .status = "OK"
};

// Instant (ms) jusqu'auquel un statut "IA:..." reste affiche
static int64_t ia_expire_ms = 0;

// --- Vision state ---
static const char *DANGER_LABELS[] = {"fire", "smoke"};
static uint8_t *img_b64 = NULL;          // photo recue (base64), remplie par morceaux
static size_t img_len = 0;
static bool rx_image = false;            // le message MQTT en cours est une photo
static bool rx_ok = false;               // la photo en cours est acceptee
static volatile bool vision_busy = false;
static TaskHandle_t vision_task_h = NULL;

// --- Minimal 5x7 Font ---
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x7E,0x11,0x11,0x11,0x7E},
    {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
    {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x60,0x60,0x00,0x00},
    {0x08,0x08,0x08,0x08,0x08}
};

static int char_idx(char c) {
    if (c >= '0' && c <= '9') return 1 + (c - '0');
    switch (c) {
        case 'A': return 11; case 'B': return 12; case 'C': return 13; case 'D': return 14;
        case 'E': return 15; case 'F': return 16; case 'G': return 17; case 'H': return 18;
        case 'I': return 19; case 'L': return 20; case 'M': return 21; case 'O': return 22;
        case 'P': return 23; case 'R': return 24; case 'S': return 25; case 'T': return 26;
        case 'U': return 27; case ':': return 28; case '.': return 29; case '-': return 30;
        default:  return 0;
    }
}

// --- Hardware Helpers ---
static void set_rgb(int r, int g, int b) {
    gpio_set_level(LED_R_PIN, !r);
    gpio_set_level(LED_G_PIN, !g);
    gpio_set_level(LED_B_PIN, !b);
}

static void buzzer_tone(uint32_t freq_hz, int on) {
    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, freq_hz);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, on ? 128 : 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void lcd_send(uint8_t byte, int is_data) {
    gpio_set_level(PIN_LCD_A0, is_data);
    spi_transaction_t t = { .length = 8, .tx_buffer = &byte };
    spi_device_polling_transmit(spi_lcd, &t);
}

static void lcd_clear(void) {
    for (uint8_t p = 0; p < 4; p++) {
        lcd_send(0xB0 + p, 0); lcd_send(0x10, 0); lcd_send(0x00, 0);
        for (int c = 0; c < 128; c++) lcd_send(0x00, 1);
    }
}

static void lcd_print(uint8_t page, uint8_t x, const char *str) {
    lcd_send(0xB0 + (page & 0x03), 0);
    lcd_send(0x10 | (x >> 4), 0);
    lcd_send(0x00 | (x & 0x0F), 0);
    for (size_t i = 0; str[i] != '\0'; i++) {
        int idx = char_idx(str[i]);
        for (int col = 0; col < 5; col++) lcd_send(font5x7[idx][col], 1);
        lcd_send(0x00, 1);
    }
}

// --- LittleFS History Logger ---
static void log_event_to_flash(const char *event_name, int bpm) {
    time_t now;
    struct tm timeinfo;
    char time_buf[32];
    time(&now);
    localtime_r(&now, &timeinfo);
    strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", &timeinfo);

    FILE *f = fopen("/storage/history.csv", "a");
    if (f) {
        fprintf(f, "%s; %s; BPM=%d\n", time_buf, event_name, bpm);
        fclose(f);
        ESP_LOGI(TAG, "Logged to Flash: %s; %s; BPM=%d", time_buf, event_name, bpm);
    }
}

static void publish_history_over_mqtt(void) {
    FILE *f = fopen("/storage/history.csv", "r");
    if (!f) {
        if (mqtt_client) esp_mqtt_client_publish(mqtt_client, TOPIC_HISTORY, "NO_HISTORY_YET", 0, 1, 0);
        return;
    }
    static char buf[1024];
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    long start = size > 900 ? size - 900 : 0;
    fseek(f, start, SEEK_SET);
    size_t len = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    buf[len] = 0;

    char *p = buf;
    if (start > 0) {
        char *nl = strchr(buf, '\n');
        if (nl) p = nl + 1;
    }
    if (strlen(p) > 0 && mqtt_client) {
        esp_mqtt_client_publish(mqtt_client, TOPIC_HISTORY, p, strlen(p), 1, 0);
    } else if (mqtt_client) {
        esp_mqtt_client_publish(mqtt_client, TOPIC_HISTORY, "NO_HISTORY_YET", 0, 1, 0);
    }
}

static void set_ia_status(const char *status, int hold_ms) {
    xSemaphoreTake(state_mutex, portMAX_DELAY);
    snprintf(sys_state.status, sizeof(sys_state.status), "%s", status);
    ia_expire_ms = esp_timer_get_time() / 1000 + hold_ms;
    xSemaphoreGive(state_mutex);
}

// ===================================================================
//  VISION : YOLO11n (COCO) + feu par couleur -> voir vision_yolo.cpp
// ===================================================================

static bool is_danger_label(const char *label) {
    for (size_t k = 0; k < sizeof(DANGER_LABELS) / sizeof(*DANGER_LABELS); k++) {
        if (strcmp(label, DANGER_LABELS[k]) == 0) return true;
    }
    return false;
}

static void publish_vision_error(const char *msg) {
    char out[96];
    snprintf(out, sizeof(out), "{\"error\":\"%s\"}", msg);
    if (mqtt_client) esp_mqtt_client_publish(mqtt_client, TOPIC_RESULT, out, 0, 1, 0);
}

static void vision_task(void *arg) {
    if (!vision_init()) {
        ESP_LOGE(TAG, "YOLO non charge : verifiez la PSRAM dans menuconfig");
    }
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t0 = esp_timer_get_time();
        ESP_LOGI(TAG, "Photo recue (%u octets base64), analyse...", (unsigned)img_len);

        size_t cap = img_len * 3 / 4 + 4, jlen = 0;
        uint8_t *jpg = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!jpg) jpg = malloc(cap);

        vision_result_t r;
        memset(&r, 0, sizeof(r));
        const char *err = NULL;

        if (!jpg) {
            err = "memoire insuffisante";
        } else if (mbedtls_base64_decode(jpg, cap, &jlen, img_b64, img_len) != 0) {
            err = "base64 invalide";
        } else {
            // Liberer img_b64 avant l'inference pour maximiser la PSRAM disponible
            free(img_b64);
            img_b64 = NULL;
            if (!vision_analyse_jpeg(jpg, jlen, &r)) {
                err = "analyse impossible (modele ou PSRAM ?)";
            }
        }
        free(jpg);
        if (img_b64) { free(img_b64); img_b64 = NULL; }

        if (err) {
            ESP_LOGW(TAG, "Vision: %s", err);
            publish_vision_error(err);
            vision_busy = false;
            continue;
        }

        // Analyse du resultat : danger (feu/fumee), lit, personne dans le lit
        bool danger = false, has_bed = false, in_bed = false;
        char top[16] = "";
        const det_t *bed = NULL;

        for (int i = 0; i < r.n; i++) {
            if (r.d[i].conf >= 0 && r.d[i].conf < CONF_TH) continue;
            if (strcmp(r.d[i].label, "bed") == 0 && !bed) {
                bed = &r.d[i];
                has_bed = true;
            }
        }

        cJSON *root = cJSON_CreateObject();
        cJSON *arr = cJSON_AddArrayToObject(root, "boxes");
        for (int i = 0; i < r.n; i++) {
            const det_t *d = &r.d[i];
            if (d->conf >= 0 && d->conf < CONF_TH) continue;
            if (is_danger_label(d->label)) {
                danger = true;
                if (!top[0]) snprintf(top, sizeof(top), "%s", d->label);
            }
            if (bed && strcmp(d->label, "person") == 0) {
                float cx = d->x + d->w / 2, cy = d->y + d->h / 2;
                if (cx >= bed->x && cx <= bed->x + bed->w && cy >= bed->y && cy <= bed->y + bed->h) {
                    in_bed = true;
                }
            }
            cJSON *b = cJSON_CreateObject();
            cJSON_AddStringToObject(b, "l", d->label);
            if (d->conf >= 0) cJSON_AddNumberToObject(b, "c", d->conf);
            cJSON_AddNumberToObject(b, "x", d->x);
            cJSON_AddNumberToObject(b, "y", d->y);
            cJSON_AddNumberToObject(b, "w", d->w);
            cJSON_AddNumberToObject(b, "h", d->h);
            cJSON_AddItemToArray(arr, b);
        }

        const char *state = danger ? "danger" : (in_bed ? "bed" : (has_bed ? "bed_empty" : "safe"));
        cJSON_AddBoolToObject(root, "safe", !danger);
        cJSON_AddStringToObject(root, "state", state);
        cJSON_AddNumberToObject(root, "ms", (int)((esp_timer_get_time() - t0) / 1000));

        char *out = cJSON_PrintUnformatted(root);
        if (out && mqtt_client) esp_mqtt_client_publish(mqtt_client, TOPIC_RESULT, out, 0, 1, 0);
        ESP_LOGI(TAG, "Vision: %s", out ? out : "(vide)");
        free(out);
        cJSON_Delete(root);

        xSemaphoreTake(state_mutex, portMAX_DELAY);
        int bpm = sys_state.bpm;
        xSemaphoreGive(state_mutex);

        if (danger) {
            char st[32];
            snprintf(st, sizeof(st), "IA:DANGER_%.12s", top);
            set_ia_status(st, IA_HOLD_DANGER_MS);
            log_event_to_flash(st, bpm);
        } else if (in_bed) {
            set_ia_status("IA:AU LIT", IA_HOLD_SAFE_MS);
            log_event_to_flash("PATIENT_AU_LIT", bpm);
        } else if (has_bed) {
            set_ia_status("IA:LIT SEUL", IA_HOLD_SAFE_MS);
        } else {
            set_ia_status("IA:SAFE", IA_HOLD_SAFE_MS);
        }
        vision_busy = false;
    }
}

// Reassemble une photo recue en plusieurs morceaux MQTT
static void handle_image_chunk(esp_mqtt_event_handle_t e) {
    if (e->current_data_offset == 0) {
        rx_ok = false;
        if (vision_busy || e->total_data_len > MAX_B64) {
            ESP_LOGW(TAG, "Photo ignoree (analyse en cours ou trop grande: %d)", e->total_data_len);
            return;
        }
        free(img_b64);
        img_b64 = heap_caps_malloc(e->total_data_len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!img_b64) img_b64 = malloc(e->total_data_len + 1);
        if (!img_b64) { ESP_LOGW(TAG, "Pas de memoire pour la photo"); return; }
        rx_ok = true;
    }
    if (!rx_ok) return;
    memcpy(img_b64 + e->current_data_offset, e->data, e->data_len);
    if (e->current_data_offset + e->data_len >= e->total_data_len) {
        img_len = e->total_data_len;
        img_b64[img_len] = 0;
        rx_ok = false;
        vision_busy = true;
        xTaskNotifyGive(vision_task_h);
    }
}

// --- MQTT Event Handler ---
static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "MQTT Connected to HiveMQ!");
            sys_state.mqtt_connected = true;
            esp_mqtt_client_subscribe(mqtt_client, TOPIC_CMD, 1);
            esp_mqtt_client_subscribe(mqtt_client, TOPIC_IMAGE, 0);
            break;

        case MQTT_EVENT_DISCONNECTED:
            sys_state.mqtt_connected = false;
            break;

        case MQTT_EVENT_DATA: {
            if (event->current_data_offset == 0) {
                rx_image = (event->topic_len == (int)strlen(TOPIC_IMAGE) &&
                            strncmp(event->topic, TOPIC_IMAGE, event->topic_len) == 0);
            }
            if (rx_image) { handle_image_chunk(event); break; }

            char cmd[128] = {0};
            int copy_len = event->data_len < (int)sizeof(cmd) - 1 ? event->data_len : (int)sizeof(cmd) - 1;
            memcpy(cmd, event->data, copy_len);
            ESP_LOGI(TAG, "Received MQTT cmd: %s", cmd);

            if (strncmp(cmd, "GET_HISTORY", 11) == 0) {
                publish_history_over_mqtt();
            } else if (strncmp(cmd, "CONFIG:", 7) == 0) {
                cJSON *root = cJSON_Parse(cmd + 7);
                if (root) {
                    cJSON *bpm_item = cJSON_GetObjectItem(root, "bpm_max");
                    if (cJSON_IsNumber(bpm_item)) {
                        xSemaphoreTake(state_mutex, portMAX_DELAY);
                        sys_state.bpm_max = bpm_item->valueint;
                        xSemaphoreGive(state_mutex);

                        nvs_handle_t nvs;
                        if (nvs_open("safestep", NVS_READWRITE, &nvs) == ESP_OK) {
                            nvs_set_i32(nvs, "bpm_max", bpm_item->valueint);
                            nvs_commit(nvs);
                            nvs_close(nvs);
                        }
                        ESP_LOGI(TAG, "Updated bpm_max to %d in NVS", bpm_item->valueint);
                    }
                    cJSON_Delete(root);
                }
            } else if (strncmp(cmd, "INFER:", 6) == 0) {
                char st[32];
                snprintf(st, sizeof(st), "IA:%.28s", cmd + 6);
                set_ia_status(st, IA_HOLD_SAFE_MS);
                xSemaphoreTake(state_mutex, portMAX_DELAY);
                int bpm = sys_state.bpm;
                xSemaphoreGive(state_mutex);
                log_event_to_flash(cmd + 6, bpm);
            }
            break;
        }
        default:
            break;
    }
}

// --- Wi-Fi Event Handler ---
static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        sys_state.wifi_connected = false;
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        sys_state.wifi_connected = true;

        if (!esp_sntp_enabled()) {
            setenv("TZ", "CET-1", 1);
            tzset();
            esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
            esp_sntp_setservername(0, "pool.ntp.org");
            esp_sntp_init();
        }

        if (!mqtt_client) {
            esp_mqtt_client_config_t mqtt_cfg = {
                .broker.address.uri = MQTT_BROKER_URI,
                .buffer.size = 2048,
            };
            mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
            esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
            esp_mqtt_client_start(mqtt_client);
        }
    }
}

// --- FreeRTOS Task 1: Sensor Acquisition & Fall / Danger Detection ---
static void sensor_task(void *pvParameters) {
    bool prev_alert = false;
    while (1) {
        uint8_t reg = 0x00, acc_raw[3] = {0}, temp_raw[2] = {0};
        i2c_master_transmit_receive(mma_dev, &reg, 1, acc_raw, 3, 50);
        int8_t rx = (acc_raw[0] & 0x20) ? (acc_raw[0] | 0xC0) : (acc_raw[0] & 0x1F);
        int8_t ry = (acc_raw[1] & 0x20) ? (acc_raw[1] | 0xC0) : (acc_raw[1] & 0x1F);
        int8_t rz = (acc_raw[2] & 0x20) ? (acc_raw[2] | 0xC0) : (acc_raw[2] & 0x1F);
        float ax = rx / 21.33f, ay = ry / 21.33f, az = rz / 21.33f;
        float acc_norm = sqrtf(ax * ax + ay * ay + az * az);

        i2c_master_transmit_receive(lm75_dev, &reg, 1, temp_raw, 2, 50);
        int16_t traw = ((temp_raw[0] << 8) | temp_raw[1]) >> 5;
        if (traw & 0x0400) traw |= 0xF800;
        float temp_c = traw * 0.125f;

        int raw_adc = 0;
        adc_oneshot_read(adc1_handle, POT1_ADC_CHAN, &raw_adc);
        int bpm = (raw_adc > 10) ? (45 + (raw_adc * 115) / 4095) : 75;
        int sos = gpio_get_level(SOS_BTN_PIN);

        xSemaphoreTake(state_mutex, portMAX_DELAY);
        bool ia_danger = (strncmp(sys_state.status, "IA:DANGER", 9) == 0 &&
                          esp_timer_get_time() / 1000 <= ia_expire_ms);
        bool alert = (sos == 1) || (acc_norm > 1.8f) || (bpm > sys_state.bpm_max) || ia_danger;

        sys_state.bpm = bpm;
        sys_state.temp_c = temp_c;
        sys_state.acc_norm = acc_norm;
        sys_state.sos = sos;
        sys_state.alert = alert;

        if (alert) {
            set_rgb(1, 0, 0);
            buzzer_tone(2500, 1);
            if (!ia_danger) {
                if (sos == 1) strcpy(sys_state.status, "SOS_URGENCE");
                else if (acc_norm > 1.8f) strcpy(sys_state.status, "CHUTE_DETECTEE");
                else strcpy(sys_state.status, "BPM_ELEVE");
            }
            if (!prev_alert) {
                log_event_to_flash(sys_state.status, bpm);
            }
        } else {
            set_rgb(0, 1, 0);
            buzzer_tone(2500, 0);
            if (strncmp(sys_state.status, "IA:", 3) != 0 ||
                esp_timer_get_time() / 1000 > ia_expire_ms) {
                strcpy(sys_state.status, "OK");
            }
        }
        prev_alert = alert;
        xSemaphoreGive(state_mutex);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// --- FreeRTOS Task 2: Local LCD Update (Every 500 ms) ---
static void display_task(void *pvParameters) {
    char l1[24], l2[24], l3[24];
    while (1) {
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        snprintf(l1, sizeof(l1), "WIFI:%s MQTT:%s",
                 sys_state.wifi_connected ? "OK" : "..",
                 sys_state.mqtt_connected ? "OK" : "..");
        snprintf(l2, sizeof(l2), "BPM:%3d T:%.1fC", sys_state.bpm, sys_state.temp_c);
        snprintf(l3, sizeof(l3), "ST:%.17s", sys_state.status);
        xSemaphoreGive(state_mutex);

        lcd_clear();
        lcd_print(0, 2, l1);
        lcd_print(1, 2, l2);
        lcd_print(3, 2, l3);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// --- FreeRTOS Task 3: MQTT Telemetry Publisher (Every 5 Seconds) ---
static void mqtt_telemetry_task(void *pvParameters) {
    char payload[128];
    while (1) {
        if (sys_state.mqtt_connected && mqtt_client) {
            xSemaphoreTake(state_mutex, portMAX_DELAY);
            snprintf(payload, sizeof(payload),
                     "{\"bpm\":%d,\"temp\":%.1f,\"acc\":%.2f,\"status\":\"%s\"}",
                     sys_state.bpm, sys_state.temp_c, sys_state.acc_norm, sys_state.status);
            xSemaphoreGive(state_mutex);

            esp_mqtt_client_publish(mqtt_client, TOPIC_TELEMETRY, payload, 0, 1, 0);
            ESP_LOGI(TAG, "Published: %s", payload);
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void app_main(void) {
    state_mutex = xSemaphoreCreateMutex();

    // 1. Initialize NVS & Load Saved bpm_max
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    nvs_handle_t nvs;
    if (nvs_open("safestep", NVS_READONLY, &nvs) == ESP_OK) {
        int32_t saved_max = 130;
        if (nvs_get_i32(nvs, "bpm_max", &saved_max) == OK) sys_state.bpm_max = saved_max;
        nvs_close(nvs);
    }

    // 2. Mount LittleFS (/storage)
    esp_vfs_littlefs_conf_t fs_conf = {
        .base_path = "/storage", .partition_label = "storage",
        .format_if_mount_failed = true, .dont_mount = false
    };
    ESP_ERROR_CHECK(esp_vfs_littlefs_register(&fs_conf));

    // 3. Init GPIOs, PWM, ADC, SPI LCD, and I2C Sensors
    gpio_num_t leds[] = {LED_R_PIN, LED_G_PIN, LED_B_PIN};
    for (int i = 0; i < 3; i++) { gpio_reset_pin(leds[i]); gpio_set_direction(leds[i], GPIO_MODE_OUTPUT); }
    set_rgb(0, 0, 1);

    gpio_reset_pin(SOS_BTN_PIN);
    gpio_set_direction(SOS_BTN_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(SOS_BTN_PIN, GPIO_PULLDOWN_ONLY);

    ledc_timer_config_t t_cfg = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_8_BIT, .timer_num = LEDC_TIMER_0, .freq_hz = 2000, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&t_cfg);
    ledc_channel_config_t c_cfg = { .gpio_num = SPEAKER_PIN, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0, .duty = 0 };
    ledc_channel_config(&c_cfg);

    adc_oneshot_unit_init_cfg_t a_cfg = { .unit_id = ADC_UNIT_1 };
    adc_oneshot_new_unit(&a_cfg, &adc1_handle);
    adc_oneshot_chan_cfg_t ch_cfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    adc_oneshot_config_channel(adc1_handle, POT1_ADC_CHAN, &ch_cfg);

    spi_bus_config_t buscfg = { .mosi_io_num = PIN_LCD_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_LCD_SCK, .quadwp_io_num = -1, .quadhd_io_num = -1 };
    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    spi_device_interface_config_t devcfg = { .clock_speed_hz = 10 * 1000 * 1000, .mode = 3, .spics_io_num = PIN_LCD_CS, .queue_size = 1 };
    spi_bus_add_device(SPI2_HOST, &devcfg, &spi_lcd);

    gpio_reset_pin(PIN_LCD_A0); gpio_set_direction(PIN_LCD_A0, GPIO_MODE_OUTPUT);
    gpio_reset_pin(PIN_LCD_RST); gpio_set_direction(PIN_LCD_RST, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_LCD_RST, 0); vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(PIN_LCD_RST, 1); vTaskDelay(pdMS_TO_TICKS(50));
    const uint8_t cmds[] = {0xAE, 0xA2, 0xA0, 0xC8, 0x22, 0x2F, 0x40, 0x81, 0x17, 0xA6, 0xAF};
    for (size_t i = 0; i < sizeof(cmds); i++) lcd_send(cmds[i], 0);
    lcd_clear();

    i2c_master_bus_config_t i2c_cfg = { .clk_source = I2C_CLK_SRC_DEFAULT, .i2c_port = I2C_NUM_0, .scl_io_num = I2C_SCL_PIN, .sda_io_num = I2C_SDA_PIN, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true };
    i2c_master_bus_handle_t i2c_bus;
    i2c_new_master_bus(&i2c_cfg, &i2c_bus);
    i2c_device_config_t mma_c = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = MMA7660_ADDR, .scl_speed_hz = 100000 };
    i2c_master_bus_add_device(i2c_bus, &mma_c, &mma_dev);
    i2c_device_config_t lm75_c = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = LM75B_ADDR, .scl_speed_hz = 100000 };
    i2c_master_bus_add_device(i2c_bus, &lm75_c, &lm75_dev);
    uint8_t wake[2] = {0x07, 0x01};
    i2c_master_transmit(mma_dev, wake, 2, 100);

    // 3b. Tache vision avec pile de 24 Ko pour YOLO11n
    xTaskCreate(vision_task, "vision_task", 24576, NULL, 4, &vision_task_h);

    // 4. Initialize Wi-Fi Station
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t w_init = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&w_init);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);

    wifi_config_t wifi_config = {
        .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS }
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();

    // 5. Launch FreeRTOS Tasks
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, NULL);
    xTaskCreate(display_task, "display_task", 4096, NULL, 3, NULL);
    xTaskCreate(mqtt_telemetry_task, "mqtt_task", 4096, NULL, 4, NULL);
}