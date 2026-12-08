#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_MAX_DET 4

typedef struct {
    char  label[16];
    float x, y, w, h;      /* boite normalisee 0..1 */
} det_t;

typedef struct {
    int n;
    int width, height;     /* resolution analysee (apres reduction) */
    det_t d[VISION_MAX_DET];
} vision_result_t;

/* Decode un JPEG (reduit a ~320 px) et detecte le feu par la couleur.
 * Renvoie false et remplit *err si l'image ne peut pas etre analysee. */
bool vision_analyse_jpeg(const uint8_t *jpg, size_t len, vision_result_t *out, const char **err);

#ifdef __cplusplus
}
#endif
