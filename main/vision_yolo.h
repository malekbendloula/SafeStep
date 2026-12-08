#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_MAX_DET 8

typedef struct {
    char  label[16];
    float conf;            /* 0..1, ou -1 si non applicable (detection du feu par couleur) */
    float x, y, w, h;      /* boite normalisee 0..1 */
} det_t;

typedef struct {
    int n;
    det_t d[VISION_MAX_DET];
} vision_result_t;

/* Charge le modele YOLO (a appeler une fois, echoue sans assez de PSRAM) */
bool vision_init(void);

/* Decode un JPEG, detecte le feu (couleur) puis les objets COCO (YOLO11n) */
bool vision_analyse_jpeg(const uint8_t *jpg, size_t len, vision_result_t *out);

#ifdef __cplusplus
}
#endif