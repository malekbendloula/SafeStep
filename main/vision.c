// Detection du feu par la couleur sur une photo JPEG (sans IA : rapide et peu gourmand en memoire).
// Decodage via espressif/esp_new_jpeg, avec reduction a ~320 px pour tenir dans 2 Mo de PSRAM.
#include "vision.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_jpeg_dec.h"
#include "esp_log.h"

static const char *TAG = "VISION";

#define TARGET_MAX_SIDE 320     // l'analyse se fait sur une image reduite a ~320 px
#define GRID            14      // grille de regroupement des pixels de feu
// Reglages mesures sur une vraie photo de flamme (webcam) comparee a de la peau :
// flamme : saturation ~0.41-0.49, teinte ~24-40 deg ; peau : saturation <= 0.38, teinte <= 27 deg.
#define FIRE_MIN_RED    205     // pixel lumineux
#define FIRE_MIN_SAT    42      // saturation >= 0.42 (en %)
#define FIRE_HUE_MIN    26      // teinte (degres) : au-dessus de la peau...
#define FIRE_HUE_MAX    55      // ...et en dessous du jaune-vert
#define FIRE_MIN_PCT    0.5f    // au moins 0,5 % de l'image en couleur de feu
#define FIRE_CELL_PCT   8       // une case de la grille compte si >= 8 % de ses pixels sont "feu"
#define FIRE_MIN_CELLS  2       // une flamme fine occupe peu de cases

static void add_det(vision_result_t *out, const char *label, float x, float y, float w, float h)
{
    if (out->n >= VISION_MAX_DET) return;
    det_t *d = &out->d[out->n++];
    snprintf(d->label, sizeof(d->label), "%s", label);
    d->x = x; d->y = y; d->w = w; d->h = h;
}

static inline bool is_fire_pixel(int r, int g, int b)
{
    if (r < FIRE_MIN_RED || g > r || g < b) return false;   // rouge dominant, entre rouge et jaune
    int df = r - b;
    if (df * 100 < FIRE_MIN_SAT * r) return false;           // assez sature
    int hue60 = 60 * (g - b);                                 // teinte = hue60 / df degres
    return hue60 >= FIRE_HUE_MIN * df && hue60 <= FIRE_HUE_MAX * df;
}

// Feu par la couleur : pixels orange/jaune vifs, regroupes en zones (grille 14x14)
static void fire_by_color(const uint8_t *rgb, int w, int h, vision_result_t *out)
{
    int cnt[GRID * GRID] = {0};
    int total = 0;
    for (int y = 0; y < h; y++) {
        const uint8_t *row = rgb + (size_t)y * w * 3;
        int cy = y * GRID / h;
        for (int x = 0; x < w; x++) {
            if (is_fire_pixel(row[x * 3], row[x * 3 + 1], row[x * 3 + 2])) {
                cnt[cy * GRID + x * GRID / w]++;
                total++;
            }
        }
    }
    if (total < FIRE_MIN_PCT / 100.0f * w * h) return;
    float cell_px = (float)w * h / (GRID * GRID);
    int need = FIRE_MIN_CELLS;
    int n = 0, x0 = GRID, y0 = GRID, x1 = -1, y1 = -1;
    for (int k = 0; k < GRID * GRID; k++) {
        if (cnt[k] >= FIRE_CELL_PCT / 100.0f * cell_px) {
            n++;
            int cx = k % GRID, cy = k / GRID;
            if (cx < x0) x0 = cx;
            if (cx > x1) x1 = cx;
            if (cy < y0) y0 = cy;
            if (cy > y1) y1 = cy;
        }
    }
    if (n >= need) {
        add_det(out, "fire", (float)x0 / GRID, (float)y0 / GRID,
                (float)(x1 - x0 + 1) / GRID, (float)(y1 - y0 + 1) / GRID);
    }
}

// Choisit une taille de sortie multiple de 8, <= TARGET_MAX_SIDE, reduction max 1/8 (limite du decodeur)
static void pick_scale(int w, int h, int *sw, int *sh)
{
    int side = w > h ? w : h;
    if (side <= TARGET_MAX_SIDE) { *sw = 0; *sh = 0; return; }   // pas de reduction
    float f = (float)TARGET_MAX_SIDE / side;
    if (f < 0.125f) f = 0.125f;
    *sw = ((int)(w * f) / 8) * 8;
    *sh = ((int)(h * f) / 8) * 8;
    if (*sw < 8) *sw = 8;
    if (*sh < 8) *sh = 8;
}

bool vision_analyse_jpeg(const uint8_t *jpg, size_t len, vision_result_t *out, const char **err)
{
    memset(out, 0, sizeof(*out));
    *err = NULL;

    // 1) lire l'en-tete pour connaitre la taille
    jpeg_dec_config_t cfg = DEFAULT_JPEG_DEC_CONFIG();
    jpeg_dec_handle_t dec = NULL;
    jpeg_dec_io_t io = {.inbuf = (uint8_t *)jpg, .inbuf_len = (int)len};
    jpeg_dec_header_info_t info;
    if (jpeg_dec_open(&cfg, &dec) != JPEG_ERR_OK) { *err = "decodeur JPEG indisponible"; return false; }
    jpeg_error_t e = jpeg_dec_parse_header(dec, &io, &info);
    jpeg_dec_close(dec);
    if (e != JPEG_ERR_OK) { *err = "JPEG invalide"; return false; }

    // 2) decoder en reduisant si besoin
    const int src_w = info.width, src_h = info.height;
    int sw, sh;
    pick_scale(info.width, info.height, &sw, &sh);
    cfg.scale.width = sw;
    cfg.scale.height = sh;
    if (jpeg_dec_open(&cfg, &dec) != JPEG_ERR_OK) { *err = "decodeur JPEG indisponible"; return false; }
    io = (jpeg_dec_io_t){.inbuf = (uint8_t *)jpg, .inbuf_len = (int)len};
    int out_len = 0;
    uint8_t *rgb = NULL;
    if (jpeg_dec_parse_header(dec, &io, &info) != JPEG_ERR_OK ||
        jpeg_dec_get_outbuf_len(dec, &out_len) != JPEG_ERR_OK || out_len <= 0) {
        *err = "JPEG non supporte";
    } else if (!(rgb = jpeg_calloc_align(out_len, 16))) {
        *err = "memoire insuffisante pour l'image";
    } else {
        io.outbuf = rgb;
        if (jpeg_dec_process(dec, &io) != JPEG_ERR_OK) *err = "decodage JPEG impossible";
    }
    jpeg_dec_close(dec);

    if (!*err) {
        int w = sw ? sw : src_w, h = sh ? sh : src_h;
        out->width = w;
        out->height = h;
        fire_by_color(rgb, w, h, out);
        ESP_LOGI(TAG, "Image %dx%d analysee en %dx%d : %d detection(s)",
                 src_w, src_h, w, h, out->n);
    }
    if (rgb) jpeg_free_align(rgb);
    return *err == NULL;
}
