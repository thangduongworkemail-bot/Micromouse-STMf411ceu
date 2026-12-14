/**
  ******************************************************************************
  * @file    collision.c
  * @brief   Phát hiện va chạm bằng gia tốc kế MPU6500 (thuật toán + hiệu chỉnh: xem collision.h)
  *
  * Collision_Update chạy trong callback I2C (mpu6500.c, Lift_Update), mỗi mẫu IMU: O(1), không chờ, không đọc I2C.
  * Luồng chính chỉ đọc / xóa trạng thái (tắt ngắt vài micro giây khi chép) và in log.
  ******************************************************************************
  */
#include "collision.h"
#include "app_config.h"     /* APP_MAZE_LOG: log dạng sóng */
#include "main.h"           /* HAL_GetTick, UART_Print, __disable_irq */
#include <math.h>           /* sqrtf */
#include <stdio.h>          /* snprintf */

#define CL_G_MS2            9.81f
#define CL_HIST             (COLLISION_JERK_LAG_SAMPLES + 1U)   /* Vòng gia tốc động ngang cho J */
#define CL_LOG_N            (COLLISION_LOG_PRE + COLLISION_LOG_POST)

volatile uint8_t collision_detected = 0U;    /* 1: có va chạm chưa được tầng trên xử lý (Collision_Clear) */

static float    cl_raw[3][3];                /* 3 mẫu thô gần nhất [mẫu][trục] (g), trung vị 3 */
static uint8_t  cl_raw_i;
static float    cl_base[3];                  /* Nền: trọng lực + offset + phần đổi chậm (g) */
static float    cl_hx[CL_HIST], cl_hy[CL_HIST];   /* Gia tốc động ngang 2 trục các mẫu gần nhất (g) */
static uint8_t  cl_hi;
static float    cl_wx[COLLISION_WINDOW_SAMPLES], cl_wy[COLLISION_WINDOW_SAMPLES];   /* Gia tốc động ngang x dt (g.s) */
static uint8_t  cl_wp[COLLISION_WINDOW_SAMPLES];  /* 1: mẫu có D >= COLLISION_THRESHOLD_G */
static uint8_t  cl_wi;
static float    cl_sx, cl_sy;                /* Tổng cửa sổ (g.s) -> DV */
static uint8_t  cl_pulses;                   /* Số mẫu vượt ngưỡng trong cửa sổ */
static uint16_t cl_jerk_age;                 /* Số mẫu từ lần J >= COLLISION_JERK_THRESHOLD_G gần nhất */
static uint16_t cl_quiet;                    /* Số mẫu liên tiếp D < COLLISION_QUIET_G */
static uint32_t cl_n;                        /* Số mẫu đã xử lý (chưa đủ cửa sổ: chưa xét) */
static float    cl_cool_s;                   /* Còn bao lâu khóa sau 1 lần báo (s) */
static uint8_t  cl_rearmed;                  /* 1: hết khóa VÀ tín hiệu đã về bình thường -> được báo lần mới */
static float    cl_ep_d, cl_ep_j;            /* D, J lớn nhất trong đợt đang "không bình thường" */
static float    cl_d, cl_j, cl_dv;           /* Mẫu mới nhất */
static float    cl_pk_d, cl_pk_j, cl_pk_dv;  /* Lớn nhất kể từ lần print_collision trước */
static CollisionEvent cl_ev;

#if APP_MAZE_LOG
/* Log dạng sóng: vòng CL_LOG_N mẫu, kích lần đầu D >= COLLISION_QUIET_G (xe đang chạy), ghi thêm COLLISION_LOG_POST
 * mẫu rồi giữ nguyên tới khi Collision_LogPrint. Chỉ dịch khi APP_MAZE_LOG = 1 (app_config.h, 11/12/2026) */
typedef struct {
    int16_t d_mg, j_mg, dv_mms;
    uint8_t flags;                           /* bit0 armed, bit1 D >= ngưỡng, bit2 báo va chạm ở mẫu này */
} CollisionLogRec;
static CollisionLogRec cl_log[CL_LOG_N];
static uint16_t cl_log_w;                    /* Vị trí ghi tiếp (cũ nhất khi đã đầy) */
static uint16_t cl_log_post;
static volatile uint8_t cl_log_state;        /* 0 chờ kích, 1 đang ghi phần sau, 2 xong (chờ in) */
static uint32_t cl_log_t0;
#endif /* APP_MAZE_LOG */
static char msg[96];                         /* Bộ đệm in của module này */

static float CL_Median3(float a, float b, float c)
{
    return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}
#if APP_MAZE_LOG
static int16_t CL_Sat16(float x)
{
    if (x > 32767.0f) return 32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)x;
}
#endif

void Collision_Init(void)
{
    for (uint8_t i = 0U; i < COLLISION_WINDOW_SAMPLES; i++) {
        cl_wx[i] = cl_wy[i] = 0.0f;
        cl_wp[i] = 0U;
    }
    for (uint8_t i = 0U; i < CL_HIST; i++) cl_hx[i] = cl_hy[i] = 0.0f;
    cl_raw_i = cl_hi = cl_wi = 0U;
    cl_sx = cl_sy = 0.0f;
    cl_pulses = 0U;
    cl_jerk_age = 0xFFFFU;
    cl_quiet = 0U;
    cl_n = 0U;
    cl_cool_s = 0.0f;
    cl_rearmed = 0U;                         /* Phải yên 1 cửa sổ trước lần báo đầu tiên */
    cl_ep_d = cl_ep_j = 0.0f;
    cl_d = cl_j = cl_dv = 0.0f;
    cl_pk_d = cl_pk_j = cl_pk_dv = 0.0f;
#if APP_MAZE_LOG
    cl_log_w = 0U;
    cl_log_post = 0U;
    cl_log_state = 0U;
#endif
    collision_detected = 0U;
}

uint8_t Collision_Update(const float a_g[3], const float e1[3], const float e2[3], float dt, uint8_t armed, float a_cmd_g)
{
    float m[3], d[3], dx, dy, jx, jy;
    const float kb = dt / (COLLISION_BASE_TAU_S + dt);
    const float cmd_g = (a_cmd_g > 0.0f) ? a_cmd_g : 0.0f;
    const float thr_d = COLLISION_THRESHOLD_G + cmd_g;
    const float thr_quiet = COLLISION_QUIET_G + cmd_g;
    const float thr_dv = COLLISION_DV_THRESHOLD_MS + cmd_g * CL_G_MS2 * ((float)COLLISION_WINDOW_SAMPLES * dt);
    uint8_t hit, event = 0U;

    /* 1. Trung vị 3 mẫu (mẫu đầu: điền đầy, nền = mẫu đầu -> không có quá độ lúc khởi động) */
    if (cl_n == 0U) {
        for (uint8_t k = 0U; k < 3U; k++) {
            cl_raw[0][k] = cl_raw[1][k] = cl_raw[2][k] = a_g[k];
            cl_base[k] = a_g[k];
        }
    }
    for (uint8_t k = 0U; k < 3U; k++) cl_raw[cl_raw_i][k] = a_g[k];
    cl_raw_i = (uint8_t)((cl_raw_i + 1U) % 3U);
    /* 2. Gia tốc động = mẫu - nền (nền lấy trước khi cộng mẫu này), chiếu lên 2 trục nằm ngang */
    for (uint8_t k = 0U; k < 3U; k++) {
        m[k] = CL_Median3(cl_raw[0][k], cl_raw[1][k], cl_raw[2][k]);
        d[k] = m[k] - cl_base[k];
        cl_base[k] += kb * (m[k] - cl_base[k]);
    }
    dx = d[0] * e1[0] + d[1] * e1[1] + d[2] * e1[2];
    dy = d[0] * e2[0] + d[1] * e2[1] + d[2] * e2[2];
    cl_d = sqrtf(dx * dx + dy * dy);
    /* 3. J: thay đổi so với COLLISION_JERK_LAG_SAMPLES mẫu trước (ô kế tiếp trong vòng = mẫu cũ nhất) */
    cl_hx[cl_hi] = dx;
    cl_hy[cl_hi] = dy;
    cl_hi = (uint8_t)((cl_hi + 1U) % CL_HIST);
    jx = dx - cl_hx[cl_hi];
    jy = dy - cl_hy[cl_hi];
    cl_j = sqrtf(jx * jx + jy * jy);
    /* 4. Cửa sổ trượt: số mẫu vượt ngưỡng + tổng gia tốc x dt (DV) */
    hit = (cl_d >= thr_d) ? 1U : 0U;
    cl_pulses = (uint8_t)(cl_pulses - cl_wp[cl_wi] + hit);
    cl_wx[cl_wi] = dx * dt;
    cl_wy[cl_wi] = dy * dt;
    cl_wp[cl_wi] = hit;
    cl_wi = (uint8_t)((cl_wi + 1U) % COLLISION_WINDOW_SAMPLES);
    cl_sx = cl_sy = 0.0f;                    /* Cộng lại cả cửa sổ (20 phép cộng): không trôi số do cộng / trừ dần */
    for (uint8_t i = 0U; i < COLLISION_WINDOW_SAMPLES; i++) {
        cl_sx += cl_wx[i];
        cl_sy += cl_wy[i];
    }
    cl_dv = CL_G_MS2 * sqrtf(cl_sx * cl_sx + cl_sy * cl_sy);
    if (cl_j >= COLLISION_JERK_THRESHOLD_G) {
        cl_jerk_age = 0U;
    } else if (cl_jerk_age < 0xFFFFU) {
        cl_jerk_age++;
    }
    /* 5. Bình thường / đợt bất thường / khóa sau 1 lần báo */
    if (cl_d < thr_quiet) {
        if (cl_quiet < 0xFFFFU) cl_quiet++;
    } else {
        cl_quiet = 0U;
    }
    if (cl_quiet >= COLLISION_WINDOW_SAMPLES) {
        cl_ep_d = cl_ep_j = 0.0f;            /* Đã yên 1 cửa sổ: đợt mới tính lại từ đầu */
    } else {
        if (cl_d > cl_ep_d) cl_ep_d = cl_d;
        if (cl_j > cl_ep_j) cl_ep_j = cl_j;
    }
    if (cl_cool_s > 0.0f) cl_cool_s -= dt;
    if (!cl_rearmed && (cl_cool_s <= 0.0f) && (cl_quiet >= COLLISION_WINDOW_SAMPLES)) cl_rearmed = 1U;
    if (cl_n < 0xFFFFFFFFU) cl_n++;
    /* 6. Xác nhận: đủ mẫu vượt ngưỡng + có khởi đầu đột ngột + mất đủ vận tốc, trong cùng cửa sổ */
    if ((COLLISION_ENABLE != 0) && armed && cl_rearmed && (cl_n >= COLLISION_WINDOW_SAMPLES)
        && (cl_pulses >= COLLISION_CONFIRM_SAMPLES) && (cl_jerk_age < COLLISION_WINDOW_SAMPLES)
        && (cl_dv >= thr_dv)) {
        collision_detected = 1U;
        cl_ev.count++;
        cl_ev.t_ms    = HAL_GetTick();
        cl_ev.d_max_g = cl_ep_d;
        cl_ev.j_max_g = cl_ep_j;
        cl_ev.dv_ms   = cl_dv;
        cl_cool_s  = (float)COLLISION_COOLDOWN_MS / 1000.0f;
        cl_rearmed = 0U;
        event = 1U;
    }
    /* 7. Log hiệu chỉnh: lớn nhất từ lần in trước + dạng sóng quanh lần đầu D >= thr_quiet lúc armed */
    if (cl_d > cl_pk_d) cl_pk_d = cl_d;
    if (cl_j > cl_pk_j) cl_pk_j = cl_j;
    if (cl_dv > cl_pk_dv) cl_pk_dv = cl_dv;
#if APP_MAZE_LOG
    if (cl_log_state != 2U) {
        CollisionLogRec *r = &cl_log[cl_log_w];
        r->d_mg   = CL_Sat16(cl_d * 1000.0f);
        r->j_mg   = CL_Sat16(cl_j * 1000.0f);
        r->dv_mms = CL_Sat16(cl_dv * 1000.0f);
        r->flags  = (uint8_t)((armed ? 1U : 0U) | (uint8_t)(hit << 1) | (uint8_t)(event << 2));
        cl_log_w = (uint16_t)((cl_log_w + 1U) % CL_LOG_N);
        if ((cl_log_state == 0U) && armed && (cl_n >= COLLISION_WINDOW_SAMPLES) && (cl_d >= thr_quiet)) {
            cl_log_state = 1U;
            cl_log_post  = COLLISION_LOG_POST;
            cl_log_t0    = HAL_GetTick();
        } else if ((cl_log_state == 1U) && (--cl_log_post == 0U)) {
            cl_log_state = 2U;
        }
    }
#endif /* APP_MAZE_LOG */
    return event;
}

uint8_t Collision_Detected(void)
{
    return collision_detected;
}
uint8_t Collision_GetEvent(CollisionEvent *out)
{
    uint8_t det;
    __disable_irq();
    *out = cl_ev;
    det = collision_detected;
    __enable_irq();
    return det;
}
void Collision_Clear(void)
{
    collision_detected = 0U;
}

/* 9600 baud: 1 dòng ~55 ký tự mất ~60 ms */
void print_collision(void)
{
    static uint16_t lines = 0U;
    float d, j, dv, pd, pj, pdv;
    uint32_t cnt;
    uint8_t det;
    __disable_irq();
    d = cl_d;
    j = cl_j;
    dv = cl_dv;
    pd = cl_pk_d;
    pj = cl_pk_j;
    pdv = cl_pk_dv;
    cl_pk_d = cl_pk_j = cl_pk_dv = 0.0f;     /* Đỉnh tính lại cho dòng sau */
    cnt = cl_ev.count;
    det = collision_detected;
    __enable_irq();
    if ((lines++ % 50U) == 0U) UART_Print("VC,t_ms,d_g,j_g,dv_ms,d_max,j_max,dv_max,so_lan,co\r\n");
    snprintf(msg, sizeof(msg), "VC,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%lu,%u\r\n", (unsigned long)HAL_GetTick(),
             d, j, dv, pd, pj, pdv, (unsigned long)cnt, (unsigned)det);
    UART_Print(msg);
}
#if APP_MAZE_LOG
uint8_t Collision_LogReady(void)
{
    return (cl_log_state == 2U) ? 1U : 0U;
}
void Collision_LogPrint(void)
{
    if (cl_log_state != 2U) {
        UART_Print("VCLOG: chua ghi xong doan nao (cho D >= COLLISION_QUIET_G khi xe dang chay)\r\n");
        return;
    }
    snprintf(msg, sizeof(msg), "VCLOG: bat dau luc %lu ms, mau 0 = luc kich, moi mau 2 ms, nguong D %.2f J %.2f DV %.2f\r\n",
             (unsigned long)cl_log_t0, COLLISION_THRESHOLD_G, COLLISION_JERK_THRESHOLD_G, COLLISION_DV_THRESHOLD_MS);
    UART_Print(msg);
    UART_Print("VCLOG,i,d_mg,j_mg,dv_mms,co\r\n");
    for (uint16_t i = 0U; i < CL_LOG_N; i++) {
        const CollisionLogRec *r = &cl_log[(cl_log_w + i) % CL_LOG_N];
        snprintf(msg, sizeof(msg), "VCLOG,%d,%d,%d,%d,%u\r\n", (int)i - (int)(COLLISION_LOG_PRE - 1U),
                 r->d_mg, r->j_mg, r->dv_mms, (unsigned)r->flags);
        UART_Print(msg);
    }
    __disable_irq();
    cl_log_state = 0U;                       /* Cho ghi đoạn mới */
    __enable_irq();
}
#else
/* APP_MAZE_LOG = 0: không có log dạng sóng (0 byte RAM) */
uint8_t Collision_LogReady(void)
{
    return 0U;
}
void Collision_LogPrint(void)
{
}
#endif /* APP_MAZE_LOG */
