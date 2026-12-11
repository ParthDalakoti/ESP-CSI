/*
 * On-board motion detection, one "link" per source the board hears
 * (another board, or the router). Same maths as csi_motion_monitor/motion_monitor.py:
 * average (std / mean) of each subcarrier's amplitude over the last 25 packets,
 * compared with a threshold learned during 10 s of calibration.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define MOTION_SUBCARRIERS 64
#define MOTION_MAX_LINKS   8

typedef struct {
    uint8_t src[6];
    char    kind;        /* 'P' = board, 'R' = router */
    int8_t  rssi;
    float   metric;      /* fluctuation, % */
    float   threshold;   /* 0 while calibrating */
    float   level;       /* metric / threshold; > 1.0 means motion. 0 while calibrating */
    float   cal_left;    /* seconds of calibration left, < 0 when done */
    float   pps;         /* packets per second */
} motion_link_info_t;

void motion_init(void);

/* amp[] values are amplitude * 8, as produced in app_main.c */
void motion_add(const uint8_t src[6], char kind, int8_t rssi, const uint16_t amp[MOTION_SUBCARRIERS]);

/* Copies the links heard in the last 3 s into out[]; returns how many */
int motion_snapshot(motion_link_info_t *out, int max);

/* Start calibration again on every link (room must be still for 10 s) */
void motion_recalibrate(void);
