/**
  ******************************************************************************
  * @file    odometry.c
  * @brief   Ước lượng tư thế (x, y, θ) trong hệ toạ độ mê cung, chạy song song (thuật toán: xem odometry.h)
  *
  * Dự đoán + hiệu chỉnh chạy trong ngắt TIM9 (vài phép nhân / chia, không sin / cos, không chờ). Luồng chính chỉ đặt gốc
  * lúc xe đứng yên và đọc tư thế (tắt ngắt vài micro giây khi chép).
  ******************************************************************************
  */
#include "odometry.h"

#if ODO_ENABLE
#include "main.h"           /* __disable_irq, CONTROL_DT */
#include "pid.h"            /* Robot_Heading */
#include <math.h>

#define ODO_DEG2RAD           (3.14159265f / 180.0f)

volatile uint32_t odo_fix_n[ODO_FIX_COUNT];
/* Cùng tích phân encoder + gyro nhưng KHÔNG hiệu chỉnh, không tỉ lệ (so sánh: Odo_GetRaw, in UART khi xe dừng) */
volatile float   odo_raw_x = 0.0f, odo_raw_y = 0.0f;
#ifdef ODO_DEBUG_RAW
volatile float   odo_dbg_meas[ODO_FIX_COUNT];      /* Số đo dọc cuối cùng mỗi nguồn (mm, pha lưới) */
volatile uint8_t odo_dbg_dir[ODO_FIX_COUNT];       /* Hướng lưới (bội 45 độ, 0 = Đông) của số đo đó */
volatile uint32_t odo_dbg_seq[ODO_FIX_COUNT];      /* Đếm số đo (kể cả bị loại / không áp) */
#endif

static volatile float   odo_x = 0.0f, odo_y = 0.0f;   /* Tâm trục (mm), hệ mê cung */
static volatile float   odo_px = 1.0f, odo_py = 1.0f; /* Phương sai (mm^2) theo trục x / y (bỏ tương quan chéo) */
static volatile float   odo_h0 = 0.0f;                /* Robot_Heading() lúc đặt gốc (độ) */
static volatile float   odo_th_off = 90.0f;           /* θ = Robot_Heading() + odo_th_off (độ) */
static volatile float   odo_co = 0.0f, odo_so = 1.0f; /* cos / sin(odo_th_off) */
static volatile uint8_t odo_valid = 0U;
/* Hệ số tỉ lệ quãng đường (ước lượng online): ds thật = odo_scale x ds encoder. Giữ suốt lần bật nguồn */
static volatile float   odo_scale = 1.0f;
static volatile float   odo_dacc_x = 0.0f, odo_dacc_y = 0.0f;   /* Quãng dọc theo x / y từ lần sửa dọc trước trên trục đó */

/* Phương sai số đo mỗi nguồn (mm^2), theo thứ tự ODO_FIX_*: dọc PostEdge, chéo, ngang (không dùng), ép sau, FrontFix */
static const float odo_r_mm2[ODO_FIX_COUNT] = { ODO_R_POSTEDGE_MM2, ODO_R_DIAGPOST_MM2, 0.0f, ODO_R_BACK_MM2,
                                               ODO_R_FRONTFIX_MM2, 0.0f };

/* Hướng bội 45 độ thứ k (0 = Đông, ngược chiều kim đồng hồ) */
static const float odo_ux[8] = { 1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f, 0.0f, 0.70710678f };
static const float odo_uy[8] = { 0.0f, 0.70710678f, 1.0f, 0.70710678f, 0.0f, -0.70710678f, -1.0f, -0.70710678f };

/* Đưa e về [-p/2, p/2) */
static float Odo_Wrap(float e, float p)
{
    return e - p * floorf(e / p + 0.5f);
}
/* Hướng lưới gần nhất (bội 45 độ, hệ mê cung) của một hướng theo hệ gyro (Robot_Heading / heading_target) */
static uint8_t Odo_GridDir(float heading_deg)
{
    const int32_t k = (int32_t)floorf((heading_deg + odo_th_off) / 45.0f + 0.5f);
    return (uint8_t)(((k % 8) + 8) % 8);
}

void Odo_OriginISR(float h_grid_ref_deg)
{
    odo_h0    = h_grid_ref_deg;
    odo_valid = 0U;                                  /* Chờ luồng chính đặt ô (Odo_SetCell) */
}

void Odo_PredictISR(float ds_mm, float cos_h, float sin_h)
{
    if (ds_mm != 0.0f) {
        const float c = cos_h * odo_co - sin_h * odo_so;   /* cos(h + off) */
        const float s = sin_h * odo_co + cos_h * odo_so;   /* sin(h + off) */
        const float d = fabsf(ds_mm);
        const float dk = ds_mm * odo_scale;
        odo_x += dk * c;
        odo_y += dk * s;
        odo_dacc_x += d * fabsf(c);
        odo_dacc_y += d * fabsf(s);
        /* Phương sai lớn dần theo quãng: dọc theo hướng chạy ODO_Q_ALONG, ngang ODO_Q_LAT (mm^2 / mm) */
        odo_px += d * (ODO_Q_ALONG * c * c + ODO_Q_LAT * s * s);
        odo_py += d * (ODO_Q_ALONG * s * s + ODO_Q_LAT * c * c);
        if (odo_px > ODO_P_MAX_MM2) odo_px = ODO_P_MAX_MM2;
        if (odo_py > ODO_P_MAX_MM2) odo_py = ODO_P_MAX_MM2;
        odo_raw_x += ds_mm * c;
        odo_raw_y += ds_mm * s;
    }
}

void Odo_AlongFixISR(float s_meas_mm, float heading_tgt_deg, uint8_t kind)
{
    const uint8_t k = Odo_GridDir(heading_tgt_deg);
    if ((odo_valid == 0U) || (kind >= ODO_FIX_COUNT)) {
        return;
    }
#ifdef ODO_DEBUG_RAW
    odo_dbg_meas[kind] = s_meas_mm;
    odo_dbg_dir[kind]  = k;
    odo_dbg_seq[kind]++;
#endif
    if ((kind == ODO_FIX_DIAG) && (ODO_DIAG_FIX_ENABLE == 0)) {
        return;                                              /* DiagPost chưa tin được (lệch hệ thống, xem odometry.h) */
    }
    {
        const float ux  = odo_ux[k], uy = odo_uy[k];
        const float per = ((k & 1U) != 0U) ? ODO_DIAG_STEP_MM : ODO_CELL_MM;
        const float a   = odo_x * ux + odo_y * uy;           /* Toạ độ dọc theo hướng lưới */
        const float e   = Odo_Wrap(s_meas_mm - a, per);
        const float pa  = ux * ux * odo_px + uy * uy * odo_py;   /* Phương sai dọc */
        const float kg  = pa / (pa + odo_r_mm2[kind]);           /* Hệ số Kalman 1 chiều */
        /* Cổng: tuyệt đối ODO_ALONG_GATE_MM và theo độ bất định (|e| > ODO_GATE_NSIG x sqrt(P + R) = số đo bất thường) */
        if ((fabsf(e) > ODO_ALONG_GATE_MM) ||
            ((e * e) > (ODO_GATE_NSIG * ODO_GATE_NSIG * (pa + odo_r_mm2[kind])))) {
            /* Nới phương sai dọc: 1 số đo lạc bị bỏ, nhưng sai lệch DAI DẲNG (odometry trôi thật) được nhận sau vài lần */
            if ((k & 1U) != 0U) {
                odo_px *= ODO_GATE_INFLATE;
                odo_py *= ODO_GATE_INFLATE;
            } else if (ux != 0.0f) {
                odo_px *= ODO_GATE_INFLATE;
            } else {
                odo_py *= ODO_GATE_INFLATE;
            }
            if (odo_px > ODO_P_MAX_MM2) odo_px = ODO_P_MAX_MM2;
            if (odo_py > ODO_P_MAX_MM2) odo_py = ODO_P_MAX_MM2;
            odo_fix_n[ODO_FIX_REJECT]++;
            return;
        }
#if ODO_SCALE_EST
        {   /* Tỉ lệ quãng: sai dọc e tích luỹ trên quãng dacc (trục đang chạy) -> sai tỉ lệ e / dacc. Bước nhỏ ODO_SCALE_ETA
             * (lọc nhiễu số đo), kẹp mỗi lần ODO_SCALE_STEP_MAX, tổng [1 - ODO_SCALE_LIM, 1 + ODO_SCALE_LIM] */
            const float dacc = ((k & 1U) != 0U) ? (0.70710678f * (odo_dacc_x + odo_dacc_y))
                             : ((ux != 0.0f) ? odo_dacc_x : odo_dacc_y);
            if ((dacc >= ODO_SCALE_MIN_MM) && (kind != ODO_FIX_BACK)) {
                float r = e / dacc;
                if (r >  ODO_SCALE_STEP_MAX) r =  ODO_SCALE_STEP_MAX;
                if (r < -ODO_SCALE_STEP_MAX) r = -ODO_SCALE_STEP_MAX;
                odo_scale += ODO_SCALE_ETA * r;
                if (odo_scale > 1.0f + ODO_SCALE_LIM) odo_scale = 1.0f + ODO_SCALE_LIM;
                if (odo_scale < 1.0f - ODO_SCALE_LIM) odo_scale = 1.0f - ODO_SCALE_LIM;
            }
        }
#endif
        if ((k & 1U) != 0U) {
            odo_dacc_x = odo_dacc_y = 0.0f;
        } else if (ux != 0.0f) {
            odo_dacc_x = 0.0f;
        } else {
            odo_dacc_y = 0.0f;
        }
        odo_x += kg * e * ux;
        odo_y += kg * e * uy;
        /* Giảm phương sai phần dọc: hướng vuông góc -> đúng 1 trục; chéo -> gần đúng cả 2 trục */
        if ((k & 1U) != 0U) {
            odo_px *= 1.0f - kg;
            odo_py *= 1.0f - kg;
        } else if (ux != 0.0f) {
            odo_px *= 1.0f - kg;
        } else {
            odo_py *= 1.0f - kg;
        }
        odo_fix_n[kind]++;
    }
}

void Odo_LatFixISR(float lat_eye_mm, float head_err_deg, float heading_tgt_deg)
{
    if (odo_valid == 0U) {
        return;
    }
    {
        const uint8_t k = Odo_GridDir(heading_tgt_deg);
        if ((k & 1U) != 0U) {
            return;                                            /* Chỉ hướng vuông góc */
        }
        {
            const float nx = -odo_uy[k], ny = odo_ux[k];        /* Pháp tuyến trái */
            const float b  = odo_x * nx + odo_y * ny;          /* Toạ độ ngang (đường tâm ô = bội 180) */
            const float lat_axle = lat_eye_mm - ODO_EYE_LEVER_MM * sinf(head_err_deg * ODO_DEG2RAD);
            const float e  = Odo_Wrap(lat_axle - b, ODO_CELL_MM);
            if (fabsf(e) > ODO_LAT_GATE_MM) {
                odo_fix_n[ODO_FIX_REJECT]++;
                return;
            }
            {
                const float g = CONTROL_DT / (ODO_LAT_TAU_S + CONTROL_DT);
                odo_x += g * e * nx;
                odo_y += g * e * ny;
            }
            /* Có vách bên chắc: phương sai ngang không vượt ODO_P_LAT_WALL_MM2 */
            if (nx != 0.0f) {
                if (odo_px > ODO_P_LAT_WALL_MM2) odo_px = ODO_P_LAT_WALL_MM2;
            } else {
                if (odo_py > ODO_P_LAT_WALL_MM2) odo_py = ODO_P_LAT_WALL_MM2;
            }
            odo_fix_n[ODO_FIX_LAT]++;
        }
    }
}

void Odo_SetCell(uint8_t cx, uint8_t cy, uint8_t dir, float back_off_mm)
{
    const uint8_t k   = (uint8_t)((10U - 2U * (uint32_t)(dir & 3U)) % 8U);   /* Bắc -> 2, Đông -> 0, Nam -> 6, Tây -> 4 */
    const float   off = 45.0f * (float)k;
    __disable_irq();
    odo_th_off = off - odo_h0;
    odo_co     = cosf(odo_th_off * ODO_DEG2RAD);
    odo_so     = sinf(odo_th_off * ODO_DEG2RAD);
    odo_x      = ODO_CELL_MM * (float)cx - back_off_mm * odo_ux[k];
    odo_y      = ODO_CELL_MM * (float)cy - back_off_mm * odo_uy[k];
    odo_px     = ODO_P_START_MM2;
    odo_py     = ODO_P_START_MM2;
    odo_dacc_x = 0.0f;
    odo_dacc_y = 0.0f;
    odo_raw_x  = odo_x;
    odo_raw_y  = odo_y;
    odo_valid  = 1U;
    __enable_irq();
}

bool Odo_IsValid(void)
{
    return (odo_valid != 0U);
}

void Odo_GetPose(float *x_mm, float *y_mm, float *th_deg)
{
    float th;
    __disable_irq();
    *x_mm = odo_x;
    *y_mm = odo_y;
    th    = Robot_Heading() + odo_th_off;
    __enable_irq();
    *th_deg = th - 360.0f * floorf(th / 360.0f + 0.5f);
}

void Odo_GetRaw(float *x_mm, float *y_mm)
{
    __disable_irq();
    *x_mm = odo_raw_x;
    *y_mm = odo_raw_y;
    __enable_irq();
}

float Odo_GetScale(void)
{
    return odo_scale;
}

void Odo_GetSigma(float *sx_mm, float *sy_mm)
{
    float px, py;
    __disable_irq();
    px = odo_px;
    py = odo_py;
    __enable_irq();
    *sx_mm = sqrtf(px);
    *sy_mm = sqrtf(py);
}
#endif /* ODO_ENABLE */
