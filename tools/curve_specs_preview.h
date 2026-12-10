/*
 * curve_specs_preview.h — AUTO-GENERATED PREVIEW by tools/curve_geom_design.py
 * Review clearances & parameters before integrating into Core/Inc/pid.h & Core/Src/pid.c.
 *
 * Robot body : 100.0 x 80.0 mm (x_rear=-30.0, x_front=+70.0, track=76.0 mm)
 * Maze       : cell=180.0 mm, wall/post=12.0 mm, edge-midpoint anchored
 * Limits     : A_LAT_MAX=3600 mm/s^2, V_WHEEL_MAX=2000 mm/s, A_WHEEL_DIFF_MAX=3500 mm/s^2
 * Profile    : C^2 Sin^2 (L_t) -> Const Arc (L_c) -> Cos^2 (L_t), dtheta = kappa_max * (L_t + L_c)
 * Sign conv  : dir = +1 left (CCW), dir = -1 right (CW, mirror symmetric)
 */
#ifndef CURVE_SPECS_PREVIEW_H
#define CURVE_SPECS_PREVIEW_H

#include <stdint.h>

typedef enum {
    CURVE_SS90   = 0U,
    CURVE_SS180  = 1U,
    CURVE_SD45   = 2U,
    CURVE_DS45   = 3U,
    CURVE_SD135  = 4U,
    CURVE_DS135  = 5U,
    CURVE_DD90   = 6U,
    CURVE_COUNT  = 7U
} CurveType_t;

typedef struct {
    float angle_deg;      /* Total turn angle magnitude (deg): 45, 90, 135, 180 */
    float l_t_mm;         /* Entry / exit Sin^2 transition length L_t (mm)      */
    float l_c_mm;         /* Constant-curvature middle arc length L_c (mm)      */
    float kappa_max;      /* Peak curvature 1/R_min (1/mm)                      */
    float pre_mm;         /* Pre-arc straight lead-in from entry midpoint (mm)  */
    float post_mm;        /* Post-arc straight lead-out to exit midpoint (mm)   */
    float v_turn_mms;     /* Max constant center speed in MPROF_RUN (mm/s)      */
} CurveSpec_t;

static const CurveSpec_t curve_specs[CURVE_COUNT] = {
    /* CURVE_SS90 : R= 49.0mm, L_arc=154.0mm, clr=22.6/20.8mm (PASS) */
    {  90.0f,  77.00f,   0.00f, 0.0204000f,   0.00f,   0.00f,  420.1f },
    /* CURVE_SS180: R= 89.8mm, L_arc=306.2mm, clr=14.5/11.4mm (PASS) */
    { 180.0f,  23.92f, 258.35f, 0.0111298f,   0.00f,   0.00f,  355.0f },
    /* CURVE_SD45 : R=116.5mm, L_arc=183.0mm, clr=15.0/ 2.5mm (PASS) */
    {  45.0f,  91.50f,   0.00f, 0.0085836f,  85.39f,  32.67f,  647.6f },
    /* CURVE_DS45 : R=116.5mm, L_arc=183.0mm, clr=15.0/ 7.7mm (PASS) */
    {  45.0f,  91.50f,   0.00f, 0.0085836f,  32.67f,  85.39f,  647.6f },
    /* CURVE_SD135: R= 59.8mm, L_arc=202.5mm, clr=15.2/ 5.0mm (PASS) */
    { 135.0f,  61.50f,  79.50f, 0.0167106f,   1.31f,  75.86f,  464.1f },
    /* CURVE_DS135: R= 59.8mm, L_arc=202.5mm, clr=15.2/ 7.9mm (PASS) */
    { 135.0f,  61.50f,  79.50f, 0.0167106f,  75.86f,   1.31f,  464.1f },
    /* CURVE_DD90 : R= 43.0mm, L_arc=135.0mm, clr=15.1/ 7.8mm (PASS) */
    {  90.0f,  67.50f,   0.00f, 0.0232711f,  48.38f,  48.38f,  393.3f },
};

#endif /* CURVE_SPECS_PREVIEW_H */
