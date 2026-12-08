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
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_littlefs.h"
#include "mqtt_client.h"
#include "mbedtls/base64.h"
#include "cJSON.h"
#include "vision.h"
#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"

// --- 1. Wi-Fi & MQTT Configuration (set with `idf.py menuconfig` -> SafeStep Configuration) ---
#define WIFI_SSID       CONFIG_SAFESTEP_WIFI_SSID
#define WIFI_PASS       CONFIG_SAFESTEP_WIFI_PASSWORD
#define MQTT_BROKER_URI CONFIG_SAFESTEP_MQTT_BROKER_URI
#define TOPIC_PREFIX    CONFIG_SAFESTEP_MQTT_TOPIC_PREFIX
#define TOPIC_TELEMETRY TOPIC_PREFIX "/telemetry"
#define TOPIC_CMD       TOPIC_PREFIX "/cmd"
#define TOPIC_HISTORY   TOPIC_PREFIX "/history"
#define TOPIC_IMAGE     TOPIC_PREFIX "/image"    // dashboard -> ESP32 (JPEG en base64)
#define TOPIC_RESULT    TOPIC_PREFIX "/result"   // ESP32 -> dashboard (verdict feu/sur)

// --- 1a. Safety thresholds ---
#define BPM_MAX_MIN       40                // bornes acceptees pour bpm_max (CONFIG: / NVS)
#define BPM_MAX_MAX       220
// Chute = chute libre (norme << 1 g pendant un moment) PUIS choc, dans la seconde qui suit.
// Le simple seuil "> 1.8 g" se declenchait des qu'on bougeait l'appareil un peu vite.
// (MMA7660 : +/-1.5 g par axe, donc les chocs saturent ; la chute libre est le signe fiable.)
#define ACC_PERIOD_MS     20                // lecture de l'accelerometre a 50 Hz
#define FREEFALL_G        0.5f              // en chute libre la norme tombe vers 0 g
#define FREEFALL_MIN_MS   120               // duree minimale (= chute d'environ 7 cm)
#define IMPACT_G          1.5f              // choc a l'arrivee
#define IMPACT_WINDOW_MS  1000              // le choc doit suivre la chute libre dans la seconde
#define FALL_HOLD_MS      10000             // l'alarme de chute reste active 10 s

// --- 1c. Flash history ---
#define HISTORY_PATH      "/storage/history.csv"
#define HISTORY_OLD_PATH  "/storage/history.old.csv"
#define HISTORY_MAX_BYTES (64 * 1024)       // rotation au-dela de 64 Ko (evite de remplir la flash)

// --- 1b. Vision (fire detection) configuration ---
#define MAX_B64           (64 * 1024)       // taille max d'une photo recue (base64)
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
#define POT1_ADC_CHAN   ADC_CHANNEL_0 // IO1 = A0 (Pot1 du shield ; Pot2 = A1 = IO2). Mesure sur la carte.

static const char *TAG = "SAFESTEP";
static i2c_master_dev_handle_t mma_dev, lm75_dev;
static spi_device_handle_t spi_lcd;
static adc_oneshot_unit_handle_t adc1_handle;
static esp_mqtt_client_handle_t mqtt_client = NULL;
static SemaphoreHandle_t state_mutex;
static SemaphoreHandle_t log_mutex;      // serialise les acces a history.csv (3 taches y ecrivent)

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
static uint8_t *img_b64 = NULL;          // photo recue (base64), remplie par morceaux
static size_t img_len = 0;
static bool rx_image = false;            // le message MQTT en cours est une photo
static bool rx_ok = false;               // la photo en cours est acceptee
static volatile bool vision_busy = false;
static TaskHandle_t vision_task_h = NULL;

// --- Full printable-ASCII 5x7 font (0x20..0x7E) ---
static const uint8_t font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, // ' ' ! "
    {0x14,0x7F,0x14,0x7F,0x14}, {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, // # $ %
    {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, {0x00,0x1C,0x22,0x41,0x00}, // & ' (
    {0x00,0x41,0x22,0x1C,0x00}, {0x08,0x2A,0x1C,0x2A,0x08}, {0x08,0x08,0x3E,0x08,0x08}, // ) * +
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, // , - .
    {0x20,0x10,0x08,0x04,0x02}, {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, // / 0 1
    {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, {0x18,0x14,0x12,0x7F,0x10}, // 2 3 4
    {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, // 5 6 7
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, // 8 9 :
    {0x00,0x56,0x36,0x00,0x00}, {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, // ; < =
    {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06}, {0x32,0x49,0x79,0x41,0x3E}, // > ? @
    {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, // A B C
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, // D E F
    {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, // G H I
    {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40}, // J K L
    {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, // M N O
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, // P Q R
    {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, // S T U
    {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63}, // V W X
    {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00}, // Y Z [
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, // \ ] ^
    {0x40,0x40,0x40,0x40,0x40}, {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, // _ ` a
    {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, {0x38,0x44,0x44,0x48,0x7F}, // b c d
    {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x0C,0x52,0x52,0x52,0x3E}, // e f g
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, // h i j
    {0x7F,0x10,0x28,0x44,0x00}, {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, // k l m
    {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, {0x7C,0x14,0x14,0x14,0x08}, // n o p
    {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20}, // q r s
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, // t u v
    {0x3C,0x40,0x30,0x40,0x3C}, {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, // w x y
    {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, {0x00,0x00,0x7F,0x00,0x00}, // z { |
    {0x00,0x41,0x36,0x08,0x00}, {0x08,0x04,0x08,0x10,0x08},                              // } ~
};

static int char_idx(char c) {
    unsigned char u = (unsigned char)c;
    return (u >= 0x20 && u <= 0x7E) ? (u - 0x20) : 0;   // unknown -> space
}

// --- Hardware Helpers ---
static void set_rgb(int r, int g, int b) {
    gpio_set_level(LED_R_PIN, !r);
    gpio_set_level(LED_G_PIN, !g);
    gpio_set_level(LED_B_PIN, !b);
}

static void buzzer_tone(uint32_t freq_hz, int on) {
    // Called every 100 ms by sensor_task: only touch the LEDC peripheral when something changes
    static uint32_t last_freq = 0;
    static int last_on = -1;
    if (freq_hz != last_freq) {
        ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, freq_hz);
        last_freq = freq_hz;
        last_on = -1;   // set_freq can reset the duty cycle
    }
    if (on != last_on) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, on ? 128 : 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        last_on = on;
    }
}

static void lcd_send(uint8_t byte, int is_data) {
    gpio_set_level(PIN_LCD_A0, is_data);
    spi_transaction_t t = { .flags = SPI_TRANS_USE_TXDATA, .length = 8, .tx_data = {byte} };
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

// Pad/truncate a line to the full LCD width so old text is overwritten (no clear -> no flicker)
static void lcd_print_line(uint8_t page, const char *str) {
    char line[21];   // (128 - 2) / 6 = 21 columns
    snprintf(line, sizeof(line), "%-20.20s", str);   // pad to 20 chars, cut longer text
    lcd_print(page, 2, line);
}

// --- LittleFS History Logger ---
static void log_event_to_flash(const char *event_name, int bpm) {
    time_t now;
    struct tm timeinfo;
    char time_buf[32];
    char event[48];
    time(&now);
    localtime_r(&now, &timeinfo);
    strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", &timeinfo);

    // Event names can come from MQTT: keep the CSV well-formed (no ';' or line breaks)
    snprintf(event, sizeof(event), "%s", event_name);
    for (char *p = event; *p; p++) {
        if (*p == ';' || *p == '\n' || *p == '\r') *p = ' ';
    }

    xSemaphoreTake(log_mutex, portMAX_DELAY);
    struct stat st;
    if (stat(HISTORY_PATH, &st) == 0 && st.st_size > HISTORY_MAX_BYTES) {
        remove(HISTORY_OLD_PATH);
        rename(HISTORY_PATH, HISTORY_OLD_PATH);
    }
    FILE *f = fopen(HISTORY_PATH, "a");
    if (f) {
        fprintf(f, "%s; %s; BPM=%d\n", time_buf, event, bpm);
        fclose(f);
        ESP_LOGI(TAG, "Logged to Flash: %s; %s; BPM=%d", time_buf, event, bpm);
    } else {
        ESP_LOGW(TAG, "Cannot open %s for writing", HISTORY_PATH);
    }
    xSemaphoreGive(log_mutex);
}

static void publish_history_over_mqtt(void) {
    if (!mqtt_client) return;
    xSemaphoreTake(log_mutex, portMAX_DELAY);
    FILE *f = fopen(HISTORY_PATH, "r");
    if (!f) {
        xSemaphoreGive(log_mutex);
        esp_mqtt_client_publish(mqtt_client, TOPIC_HISTORY, "NO_HISTORY_YET", 0, 1, 0);
        return;
    }
    static char buf[1024];
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    long start = size > 900 ? size - 900 : 0;
    fseek(f, start, SEEK_SET);
    size_t len = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    xSemaphoreGive(log_mutex);
    buf[len] = 0;

    char *p = buf;
    if (start > 0) {
        char *nl = strchr(buf, '\n');
        if (nl) p = nl + 1;
    }
    if (strlen(p) > 0) {
        esp_mqtt_client_publish(mqtt_client, TOPIC_HISTORY, p, strlen(p), 1, 0);
    } else {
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
//  VISION : detection du feu par la couleur -> voir vision.c
// ===================================================================

static void publish_vision_error(const char *msg) {
    char out[96];
    snprintf(out, sizeof(out), "{\"error\":\"%s\"}", msg);
    if (mqtt_client) esp_mqtt_client_publish(mqtt_client, TOPIC_RESULT, out, 0, 1, 0);
}

static void vision_task(void *arg) {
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

        // Accept "data:image/jpeg;base64,...." as sent by browsers (canvas.toDataURL / FileReader)
        const uint8_t *b64 = img_b64;
        size_t b64_len = img_len;
        if (b64_len > 5 && memcmp(b64, "data:", 5) == 0) {
            const uint8_t *comma = memchr(b64, ',', b64_len);
            if (comma) {
                b64_len -= (size_t)(comma + 1 - b64);
                b64 = comma + 1;
            }
        }

        if (!jpg) {
            err = "memoire insuffisante";
        } else if (mbedtls_base64_decode(jpg, cap, &jlen, b64, b64_len) != 0) {
            err = "base64 invalide";
        } else {
            free(img_b64);          // liberer la photo base64 avant le decodage
            img_b64 = NULL;
            vision_analyse_jpeg(jpg, jlen, &r, &err);
        }
        free(jpg);
        if (img_b64) { free(img_b64); img_b64 = NULL; }

        if (err) {
            ESP_LOGW(TAG, "Vision: %s", err);
            publish_vision_error(err);
            vision_busy = false;
            continue;
        }

        bool danger = r.n > 0;      // seule detection possible : "fire"
        cJSON *root = cJSON_CreateObject();
        cJSON *arr = cJSON_AddArrayToObject(root, "boxes");
        for (int i = 0; i < r.n; i++) {
            const det_t *d = &r.d[i];
            cJSON *b = cJSON_CreateObject();
            cJSON_AddStringToObject(b, "l", d->label);
            cJSON_AddNumberToObject(b, "x", round(d->x * 1000.0) / 1000.0);
            cJSON_AddNumberToObject(b, "y", round(d->y * 1000.0) / 1000.0);
            cJSON_AddNumberToObject(b, "w", round(d->w * 1000.0) / 1000.0);
            cJSON_AddNumberToObject(b, "h", round(d->h * 1000.0) / 1000.0);
            cJSON_AddItemToArray(arr, b);
        }
        cJSON_AddBoolToObject(root, "safe", !danger);
        cJSON_AddStringToObject(root, "state", danger ? "danger" : "safe");
        cJSON_AddNumberToObject(root, "ms", (int)((esp_timer_get_time() - t0) / 1000));

        char *out = cJSON_PrintUnformatted(root);
        if (out && mqtt_client) esp_mqtt_client_publish(mqtt_client, TOPIC_RESULT, out, 0, 1, 0);
        ESP_LOGI(TAG, "Vision: %s", out ? out : "(vide)");
        cJSON_free(out);
        cJSON_Delete(root);

        xSemaphoreTake(state_mutex, portMAX_DELAY);
        int bpm = sys_state.bpm;
        xSemaphoreGive(state_mutex);

        if (danger) {
            set_ia_status("IA:DANGER_fire", IA_HOLD_DANGER_MS);
            log_event_to_flash("IA:DANGER_fire", bpm);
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
        if (!vision_task_h || vision_busy || e->total_data_len <= 0 || e->total_data_len > MAX_B64) {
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
    if (e->current_data_offset < 0 || e->data_len < 0 ||
        e->current_data_offset + e->data_len > e->total_data_len) {
        ESP_LOGW(TAG, "Morceau de photo invalide, photo abandonnee");
        rx_ok = false;
        return;
    }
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
            ESP_LOGI(TAG, "MQTT connected to %s", MQTT_BROKER_URI);
            xSemaphoreTake(state_mutex, portMAX_DELAY);
            sys_state.mqtt_connected = true;
            xSemaphoreGive(state_mutex);
            esp_mqtt_client_subscribe(mqtt_client, TOPIC_CMD, 1);
            esp_mqtt_client_subscribe(mqtt_client, TOPIC_IMAGE, 0);
            break;

        case MQTT_EVENT_DISCONNECTED:
            xSemaphoreTake(state_mutex, portMAX_DELAY);
            sys_state.mqtt_connected = false;
            xSemaphoreGive(state_mutex);
            rx_ok = false;   // une photo partiellement recue est perdue
            break;

        case MQTT_EVENT_DATA: {
            if (event->current_data_offset == 0) {
                rx_image = (event->topic_len == (int)strlen(TOPIC_IMAGE) &&
                            strncmp(event->topic, TOPIC_IMAGE, event->topic_len) == 0);
            }
            if (rx_image) { handle_image_chunk(event); break; }

            // Commands are short: ignore the continuation chunks of an oversized message
            // (they used to be parsed as new commands) and anything not on the cmd topic.
            if (event->current_data_offset != 0) break;
            if (!(event->topic_len == (int)strlen(TOPIC_CMD) &&
                  strncmp(event->topic, TOPIC_CMD, event->topic_len) == 0)) break;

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
                    if (!cJSON_IsNumber(bpm_item) ||
                        bpm_item->valueint < BPM_MAX_MIN || bpm_item->valueint > BPM_MAX_MAX) {
                        ESP_LOGW(TAG, "CONFIG rejete: bpm_max doit etre entre %d et %d",
                                 BPM_MAX_MIN, BPM_MAX_MAX);
                    } else {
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
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        sys_state.wifi_connected = false;
        xSemaphoreGive(state_mutex);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        sys_state.wifi_connected = true;
        xSemaphoreGive(state_mutex);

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
            if (strlen(CONFIG_SAFESTEP_MQTT_USERNAME) > 0) {
                mqtt_cfg.credentials.username = CONFIG_SAFESTEP_MQTT_USERNAME;
                mqtt_cfg.credentials.authentication.password = CONFIG_SAFESTEP_MQTT_PASSWORD;
            }
            mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
            if (!mqtt_client) {
                ESP_LOGE(TAG, "MQTT init failed (check the broker URI: %s)", MQTT_BROKER_URI);
                return;
            }
            esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
            esp_mqtt_client_start(mqtt_client);
        }
    }
}

// --- FreeRTOS Task 1: Sensor Acquisition & Fall / Danger Detection ---
static void sensor_task(void *pvParameters) {
    bool prev_alert = false;
    int64_t fall_until_ms = 0, freefall_start_ms = -1, impact_deadline_ms = 0;
    float acc_norm = 1.0f, temp_c = 25.0f;   // last good readings
    int bpm = 0, sos = 0;
    for (uint32_t tick = 0;; tick++) {
        int64_t now_ms = esp_timer_get_time() / 1000;
        uint8_t reg = 0x00, acc_raw[3] = {0}, temp_raw[2] = {0};

        // --- Accelerometre a 50 Hz + detection de chute (chute libre puis choc) ---
        // MMA7660: bit 6 (Alert) means the sample was being updated -> keep the previous value
        if (i2c_master_transmit_receive(mma_dev, &reg, 1, acc_raw, 3, 20) == ESP_OK &&
            !((acc_raw[0] | acc_raw[1] | acc_raw[2]) & 0x40)) {
            int8_t rx = (acc_raw[0] & 0x20) ? (int8_t)(acc_raw[0] | 0xC0) : (int8_t)(acc_raw[0] & 0x1F);
            int8_t ry = (acc_raw[1] & 0x20) ? (int8_t)(acc_raw[1] | 0xC0) : (int8_t)(acc_raw[1] & 0x1F);
            int8_t rz = (acc_raw[2] & 0x20) ? (int8_t)(acc_raw[2] | 0xC0) : (int8_t)(acc_raw[2] & 0x1F);
            float ax = rx / 21.33f, ay = ry / 21.33f, az = rz / 21.33f;
            acc_norm = sqrtf(ax * ax + ay * ay + az * az);
        }
        if (acc_norm < FREEFALL_G) {
            if (freefall_start_ms < 0) freefall_start_ms = now_ms;
            if (now_ms - freefall_start_ms >= FREEFALL_MIN_MS) impact_deadline_ms = now_ms + IMPACT_WINDOW_MS;
        } else {
            freefall_start_ms = -1;
            if (acc_norm > IMPACT_G && now_ms <= impact_deadline_ms) {
                ESP_LOGW(TAG, "Chute detectee : chute libre puis choc de %.2f g", acc_norm);
                fall_until_ms = now_ms + FALL_HOLD_MS;
                impact_deadline_ms = 0;
            }
        }
        bool fall = now_ms <= fall_until_ms;

        // --- Le reste toutes les 100 ms ---
        if (tick % (100 / ACC_PERIOD_MS) != 0) {
            vTaskDelay(pdMS_TO_TICKS(ACC_PERIOD_MS));
            continue;
        }
        if (tick % 10 == 0 &&   // LM75B : une conversion toutes les ~100 ms, 5 lectures/s suffisent
            i2c_master_transmit_receive(lm75_dev, &reg, 1, temp_raw, 2, 50) == ESP_OK) {
            int16_t traw = (int16_t)(((temp_raw[0] << 8) | temp_raw[1]) >> 5);
            if (traw & 0x0400) traw |= (int16_t)0xF800;
            temp_c = traw * 0.125f;
        }

        // Potentiometre -> BPM simule (45..160). Plus de valeur "75" de secours qui masquait
        // un potentiometre au minimum ou mal branche.
        int raw_adc = 0;
        if (adc_oneshot_read(adc1_handle, POT1_ADC_CHAN, &raw_adc) == ESP_OK) {
            bpm = 45 + (raw_adc * 115) / 4095;
        }
        sos = gpio_get_level(SOS_BTN_PIN);

        char log_status[32] = "";
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        bool ia_danger = (strncmp(sys_state.status, "IA:DANGER", 9) == 0 && now_ms <= ia_expire_ms);
        bool alert = (sos == 1) || fall || (bpm > sys_state.bpm_max) || ia_danger;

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
                else if (fall) strcpy(sys_state.status, "CHUTE_DETECTEE");
                else strcpy(sys_state.status, "BPM_ELEVE");
            }
            if (!prev_alert && !ia_danger) {   // IA dangers are already logged by vision_task
                snprintf(log_status, sizeof(log_status), "%s", sys_state.status);
            }
        } else {
            set_rgb(0, 1, 0);
            buzzer_tone(2500, 0);
            if (strncmp(sys_state.status, "IA:", 3) != 0 || now_ms > ia_expire_ms) {
                strcpy(sys_state.status, "OK");
            }
        }
        prev_alert = alert;
        xSemaphoreGive(state_mutex);

        // Flash I/O outside the state lock so the display/MQTT tasks are not blocked
        if (log_status[0]) log_event_to_flash(log_status, bpm);

        vTaskDelay(pdMS_TO_TICKS(ACC_PERIOD_MS));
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

        // Overwrite each line in place (clearing the whole screen every 500 ms made it flicker)
        lcd_print_line(0, l1);
        lcd_print_line(1, l2);
        lcd_print_line(3, l3);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// --- FreeRTOS Task 3: MQTT Telemetry Publisher (Every 5 Seconds) ---
static void mqtt_telemetry_task(void *pvParameters) {
    while (1) {
        xSemaphoreTake(state_mutex, portMAX_DELAY);
        bool connected = sys_state.mqtt_connected;
        system_state_t snap = sys_state;
        xSemaphoreGive(state_mutex);

        if (connected && mqtt_client) {
            // cJSON escapes the status string (it can contain text received via INFER:)
            cJSON *root = cJSON_CreateObject();
            cJSON_AddNumberToObject(root, "bpm", snap.bpm);
            // round in double precision so cJSON prints 21.3, not 21.299999237060547
            cJSON_AddNumberToObject(root, "temp", round((double)snap.temp_c * 10.0) / 10.0);
            cJSON_AddNumberToObject(root, "acc", round((double)snap.acc_norm * 100.0) / 100.0);
            cJSON_AddStringToObject(root, "status", snap.status);
            char *payload = cJSON_PrintUnformatted(root);
            cJSON_Delete(root);
            if (payload) {
                esp_mqtt_client_publish(mqtt_client, TOPIC_TELEMETRY, payload, 0, 1, 0);
                ESP_LOGI(TAG, "Published: %s", payload);
                cJSON_free(payload);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

void app_main(void) {
    state_mutex = xSemaphoreCreateMutex();
    log_mutex = xSemaphoreCreateMutex();
    if (!state_mutex || !log_mutex) {
        ESP_LOGE(TAG, "Out of memory creating mutexes");
        esp_restart();
    }

    // 1. Initialize NVS & Load Saved bpm_max
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    nvs_handle_t nvs;
    if (nvs_open("safestep", NVS_READONLY, &nvs) == ESP_OK) {
        int32_t saved_max = 130;
        if (nvs_get_i32(nvs, "bpm_max", &saved_max) == ESP_OK &&
            saved_max >= BPM_MAX_MIN && saved_max <= BPM_MAX_MAX) {
            sys_state.bpm_max = saved_max;
        }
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
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_cfg, &i2c_bus));
    i2c_device_config_t mma_c = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = MMA7660_ADDR, .scl_speed_hz = 100000 };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &mma_c, &mma_dev));
    i2c_device_config_t lm75_c = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = LM75B_ADDR, .scl_speed_hz = 100000 };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &lm75_c, &lm75_dev));
    // MMA7660: standby -> 120 echantillons/s (registre SR, modifiable seulement en standby) -> actif
    uint8_t standby[2] = {0x07, 0x00}, rate[2] = {0x08, 0x00}, wake[2] = {0x07, 0x01};
    if (i2c_master_transmit(mma_dev, standby, 2, 100) != ESP_OK ||
        i2c_master_transmit(mma_dev, rate, 2, 100) != ESP_OK ||
        i2c_master_transmit(mma_dev, wake, 2, 100) != ESP_OK) {
        ESP_LOGW(TAG, "MMA7660 accelerometer not responding (fall detection disabled)");
    }

    // 3b. Tache vision (decodage JPEG + detection du feu)
    if (xTaskCreate(vision_task, "vision_task", 8192, NULL, 4, &vision_task_h) != pdPASS) {
        vision_task_h = NULL;
        ESP_LOGE(TAG, "Cannot start vision task (not enough RAM), images will be ignored");
    }

    // 4. Initialize Wi-Fi Station
    if (strlen(WIFI_SSID) == 0) {
        ESP_LOGW(TAG, "Wi-Fi SSID is empty: set it with `idf.py menuconfig` -> SafeStep Configuration");
    }
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t w_init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&w_init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wifi_config = {
        .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS }
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // 5. Launch FreeRTOS Tasks
    if (xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, NULL) != pdPASS ||
        xTaskCreate(display_task, "display_task", 4096, NULL, 3, NULL) != pdPASS ||
        xTaskCreate(mqtt_telemetry_task, "mqtt_task", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start a core task, restarting");
        esp_restart();
    }
}