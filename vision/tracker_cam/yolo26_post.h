/* yolo26_post.h - декодування "сирих" виходів YOLO26 (export_raw_onnx.py)
 * для tracker_cam на RV1126 (RKNN API 1.x).
 *
 * Виходи моделі (rknn_outputs_get, want_float = 1), порядок:
 *   0 box_s8  [1,4,H/8,W/8]   1 cls_s8  [1,nc,H/8,W/8]
 *   2 box_s16                 3 cls_s16
 *   4 box_s32                 5 cls_s32
 * Голова one-to-one -> NMS не потрібен, беремо top-k за ймовірністю.
 */
#ifndef YOLO26_POST_H
#define YOLO26_POST_H

typedef struct {
    float x1, y1, x2, y2;   /* пікселі входу мережі (letterbox) */
    float score;
    int cls;
} y26_det_t;

/* out[6]: вказівники на float-буфери виходів; S: розмір входу (640 / 320).
 * Повертає кількість знайдених (<= max_out), відсортовано за score. */
static inline int y26_decode(float *const out[6], int S, int nc, float thr,
                             y26_det_t *det, int max_out)
{
    static const int strides[3] = {8, 16, 32};
    int n = 0;
    for (int lv = 0; lv < 3; lv++) {
        const int s = strides[lv], H = S / s, W = S / s, HW = H * W;
        const float *box = out[2 * lv], *cls = out[2 * lv + 1];
        for (int i = 0; i < HW; i++) {
            float best = cls[i];
            int bc = 0;
            for (int c = 1; c < nc; c++)
                if (cls[c * HW + i] > best) { best = cls[c * HW + i]; bc = c; }
            if (best <= thr)
                continue;
            /* вставка у відсортований масив top-k */
            int k;
            if (n < max_out) k = n++;
            else if (det[max_out - 1].score >= best) continue;
            else k = max_out - 1;
            while (k > 0 && det[k - 1].score < best) { det[k] = det[k - 1]; k--; }
            const float ax = (float)(i % W) + 0.5f, ay = (float)(i / W) + 0.5f;
            det[k].x1 = (ax - box[0 * HW + i]) * s;
            det[k].y1 = (ay - box[1 * HW + i]) * s;
            det[k].x2 = (ax + box[2 * HW + i]) * s;
            det[k].y2 = (ay + box[3 * HW + i]) * s;
            det[k].score = best;
            det[k].cls = bc;
        }
    }
    return n;
}

/* Перехід з координат входу мережі назад у кадр камери.
 * r = масштаб letterbox, (ox, oy) = зсув (поля) або лівий верхній кут ROI. */
static inline void y26_to_frame(y26_det_t *d, int n, float r, float ox, float oy)
{
    for (int i = 0; i < n; i++) {
        d[i].x1 = (d[i].x1 - ox) / r;  d[i].x2 = (d[i].x2 - ox) / r;
        d[i].y1 = (d[i].y1 - oy) / r;  d[i].y2 = (d[i].y2 - oy) / r;
    }
}

#endif
