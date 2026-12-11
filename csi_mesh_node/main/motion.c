#include "motion.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

#define WINDOW          25                  /* ~0.5 s at 50 packets/s */
#define EVERY_N         5                   /* compute the metric every 5 packets */
#define CAL_US          (10 * 1000000LL)    /* calibration length */
#define CAL_MAX         256
#define STALE_US        (3 * 1000000LL)
#define MIN_MEAN        (2.0f * 8.0f)       /* skip unused subcarriers (amplitude < 2) */
#define THRESHOLD_GAIN  1.5f                /* threshold = 90th percentile of calm values * 1.5 */

typedef struct {
    bool     used;
    uint8_t  src[6];
    char     kind;
    int8_t   rssi;
    uint16_t frames[WINDOW][MOTION_SUBCARRIERS];
    int      head, n;
    uint32_t count;
    float    metric, threshold;
    float    cal[CAL_MAX];
    int      cal_n;
    int64_t  cal_start, last_seen;
    int64_t  rate_t;
    uint32_t rate_n;
    float    pps;
} link_t;

static link_t            s_links[MOTION_MAX_LINKS];
static SemaphoreHandle_t s_lock;

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

static float compute_metric(const link_t *l)
{
    float sum_cv = 0;
    int   used = 0;
    for (int sc = 0; sc < MOTION_SUBCARRIERS; sc++) {
        float mean = 0;
        for (int i = 0; i < l->n; i++) {
            mean += l->frames[i][sc];
        }
        mean /= l->n;
        if (mean < MIN_MEAN) {
            continue;
        }
        float var = 0;
        for (int i = 0; i < l->n; i++) {
            float d = l->frames[i][sc] - mean;
            var += d * d;
        }
        sum_cv += sqrtf(var / l->n) / mean;
        used++;
    }
    return used ? (sum_cv / used) * 100.0f : -1.0f;
}

static void reset_cal(link_t *l)
{
    l->threshold = 0;
    l->cal_n = 0;
    l->cal_start = 0;
}

void motion_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    memset(s_links, 0, sizeof(s_links));
}

static link_t *find_link(const uint8_t src[6], char kind, int64_t now)
{
    link_t *free_slot = NULL, *oldest = NULL;
    for (int i = 0; i < MOTION_MAX_LINKS; i++) {
        link_t *l = &s_links[i];
        if (l->used && l->kind == kind && memcmp(l->src, src, 6) == 0) {
            return l;
        }
        if (!l->used && !free_slot) {
            free_slot = l;
        }
        if (l->used && (!oldest || l->last_seen < oldest->last_seen)) {
            oldest = l;
        }
    }
    link_t *l = free_slot;
    if (!l && oldest && now - oldest->last_seen > STALE_US) {
        l = oldest;            /* reuse a link that went silent */
    }
    if (l) {
        memset(l, 0, sizeof(*l));
        l->used = true;
        memcpy(l->src, src, 6);
        l->kind = kind;
        l->rate_t = now;
    }
    return l;
}

void motion_add(const uint8_t src[6], char kind, int8_t rssi, const uint16_t amp[MOTION_SUBCARRIERS])
{
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_lock, portMAX_DELAY);

    link_t *l = find_link(src, kind, now);
    if (!l) {
        xSemaphoreGive(s_lock);
        return;
    }
    l->rssi = rssi;
    l->last_seen = now;
    memcpy(l->frames[l->head], amp, sizeof(l->frames[0]));
    l->head = (l->head + 1) % WINDOW;
    if (l->n < WINDOW) {
        l->n++;
    }
    l->count++;
    l->rate_n++;
    if (now - l->rate_t >= 1000000) {
        l->pps = l->rate_n * 1e6f / (now - l->rate_t);
        l->rate_n = 0;
        l->rate_t = now;
    }

    if (l->count % EVERY_N == 0 && l->n >= WINDOW / 2) {
        float m = compute_metric(l);
        if (m >= 0) {
            l->metric = m;
            if (l->threshold == 0) {
                if (l->cal_start == 0) {
                    l->cal_start = now;
                }
                if (l->cal_n < CAL_MAX) {
                    l->cal[l->cal_n++] = m;
                }
                if (now - l->cal_start >= CAL_US && l->cal_n > 10) {
                    qsort(l->cal, l->cal_n, sizeof(float), cmp_float);
                    float p90 = l->cal[(int)(l->cal_n * 0.9f)];
                    l->threshold = fmaxf(p90 * THRESHOLD_GAIN, 0.01f);
                }
            }
        }
    }
    xSemaphoreGive(s_lock);
}

int motion_snapshot(motion_link_info_t *out, int max)
{
    int64_t now = esp_timer_get_time();
    int k = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTION_MAX_LINKS && k < max; i++) {
        const link_t *l = &s_links[i];
        if (!l->used || now - l->last_seen > STALE_US) {
            continue;
        }
        motion_link_info_t *o = &out[k++];
        memcpy(o->src, l->src, 6);
        o->kind = l->kind;
        o->rssi = l->rssi;
        o->metric = l->metric;
        o->threshold = l->threshold;
        o->level = l->threshold > 0 ? l->metric / l->threshold : 0;
        o->pps = l->pps;
        if (l->threshold > 0) {
            o->cal_left = -1;
        } else if (l->cal_start == 0) {
            o->cal_left = CAL_US / 1e6f;
        } else {
            o->cal_left = fmaxf(0, (CAL_US - (now - l->cal_start)) / 1e6f);
        }
    }
    xSemaphoreGive(s_lock);
    return k;
}

void motion_recalibrate(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTION_MAX_LINKS; i++) {
        reset_cal(&s_links[i]);
    }
    xSemaphoreGive(s_lock);
}
