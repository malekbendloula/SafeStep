// Vision sur ESP32-S3 : YOLO11n (COCO, 80 objets, int8) + feu par la couleur.
// API verifiee dans la doc Espressif : composant espressif/coco_detect, COCODetect::run(img_t),
// dl::image::sw_decode_jpeg(). Le modele COCO ne connait PAS le feu : d'ou la detection par couleur.
#include "vision_yolo.h"

#include <math.h>
#include <new>
#include <stdio.h>
#include <string.h>

#include "coco_detect.hpp"
#include "dl_image_jpeg.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "VISION";
static COCODetect *g_detect = nullptr;

// --- Reglages ---
#define FIRE_SENS_PCT   3.0f    // surface minimale de "couleur de feu" (en % de l'image)
#define YOLO_MIN_SCORE  0.35f   // score minimal d'un objet YOLO
#define FIRE_BGR_ORDER  0       // mettre 1 si une flamme orange n'est pas detectee (ordre R/B inverse)

static const char *COCO_NAMES[80] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
    "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
    "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
    "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard",
    "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase",
    "scissors", "teddy bear", "hair drier", "toothbrush"};

extern "C" bool vision_init(void)
{
    if (g_detect) return true;
    g_detect = new (std::nothrow) COCODetect();
    if (!g_detect) {
        ESP_LOGE(TAG, "Impossible de charger YOLO (PSRAM 8 Mo requise)");
        return false;
    }
    ESP_LOGI(TAG, "Modele YOLO11n charge");
    return true;
}

static void add_det(vision_result_t *out, const char *label, float conf, float x, float y, float w, float h)
{
    if (out->n >= VISION_MAX_DET) return;
    det_t *d = &out->d[out->n++];
    snprintf(d->label, sizeof(d->label), "%s", label);
    d->conf = conf; d->x = x; d->y = y; d->w = w; d->h = h;
}

// Feu par la couleur : pixels rouge/orange/jaune vifs, regroupes en zones (grille 14x14)
static bool fire_by_color(const uint8_t *rgb, int w, int h, vision_result_t *out)
{
    const int N = 14;
    int cnt[14 * 14] = {0};
    for (int y = 0; y < h; y++) {
        const uint8_t *row = rgb + (size_t)y * w * 3;
        int cy = y * N / h;
        for (int x = 0; x < w; x++) {
#if FIRE_BGR_ORDER
            int r = row[x * 3 + 2], g = row[x * 3 + 1], b = row[x * 3];
#else
            int r = row[x * 3], g = row[x * 3 + 1], b = row[x * 3 + 2];
#endif
            if (r < 199 || g > r || g < b) continue;      // rouge dominant, vif, teinte entre rouge et jaune
            int df = r - b;
            if (df * 20 < 11 * r) continue;               // saturation >= 0.55
            if (12 * (g - b) > 11 * df) continue;         // teinte <= 55 degres
            cnt[cy * N + x * N / w]++;
        }
    }
    float cell_px = (float)w * h / (N * N);
    int need = (int)ceilf(FIRE_SENS_PCT / 100.0f * N * N);
    if (need < 1) need = 1;
    int n = 0, x0 = N, y0 = N, x1 = -1, y1 = -1;
    for (int k = 0; k < N * N; k++) {
        if (cnt[k] >= 0.3f * cell_px) {
            n++;
            int cx = k % N, cy = k / N;
            if (cx < x0) x0 = cx;
            if (cx > x1) x1 = cx;
            if (cy < y0) y0 = cy;
            if (cy > y1) y1 = cy;
        }
    }
    if (n < need) return false;
    add_det(out, "fire", -1.0f, (float)x0 / N, (float)y0 / N, (float)(x1 - x0 + 1) / N, (float)(y1 - y0 + 1) / N);
    return true;
}

static float clamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

extern "C" bool vision_analyse_jpeg(const uint8_t *jpg, size_t len, vision_result_t *out)
{
    out->n = 0;
    if (!vision_init()) return false;

    dl::image::jpeg_img_t jpeg_img = {.data = (void *)jpg, .data_len = len};
    auto img = dl::image::sw_decode_jpeg(jpeg_img, dl::image::DL_IMAGE_PIX_TYPE_RGB888);
    if (!img.data) {
        ESP_LOGE(TAG, "Decodage JPEG impossible");
        return false;
    }
    const float W = (float)img.width, H = (float)img.height;

    fire_by_color((const uint8_t *)img.data, img.width, img.height, out);   // 1) feu (couleur)

    auto &res = g_detect->run(img);                                          // 2) objets COCO (YOLO)
    for (const auto &r : res) {
        if (r.score < YOLO_MIN_SCORE || r.category < 0 || r.category >= 80) continue;
        float x1 = clamp01(r.box[0] / W), y1 = clamp01(r.box[1] / H);
        float x2 = clamp01(r.box[2] / W), y2 = clamp01(r.box[3] / H);
        add_det(out, COCO_NAMES[r.category], r.score, x1, y1, x2 - x1, y2 - y1);
    }
    heap_caps_free(img.data);
    ESP_LOGI(TAG, "%d detection(s)", out->n);
    return true;
}