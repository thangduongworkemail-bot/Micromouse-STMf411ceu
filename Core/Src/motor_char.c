/**
  ******************************************************************************
  * @file    motor_char.c
  * @brief   Bài đo đặc tính động cơ + PID vận tốc cho động cơ mới, xem motor_char.h
  *
  * Ngắt TIM9 (Motor_Char_Tick) chạy chương trình đo và ghi log vào RAM; luồng chính chỉ bắt đầu từng bài, chờ
  * xong, rồi phân tích. Trong lúc chạy KHÔNG in gì. Hết 5 bài: dừng động cơ, chờ máy tính mở cổng COM ảo
  * (USB CDC), in CSV + tóm tắt. Mọi số in ra đều tính từ log của chính lần đo; không có số nào giả định sẵn.
  * Giới hạn của phép đo (in kèm trong báo cáo):
  *   - 1 đếm encoder = MM_PER_COUNT (~1.31 mm): vận tốc lấy trên cửa sổ dài (20-40ms), gia tốc lấy bằng khớp
  *     đường cong quãng đường - thời gian, không lấy đạo hàm từng mẫu. Encoder không thấy bánh trượt.
  *   - Gia tốc kế: trục chip X/Y (chưa biết trục nào là hướng chạy), có rung động cơ; chỉ để so với encoder.
  *   - Kê bánh = không tải: Ks, Kf, hằng số thời gian nhỏ hơn khi chạy trên sàn.
  ******************************************************************************
  */
#include "motor_char.h"
#include "pid.h"

#if APP_TEST_MOTOR_CHAR   /* app_config.h: APP_TESTS = 0 -> file rỗng, 0 byte RAM */

#include "hw_tests.h"       // Vùng đệm chung (log mẫu)
#include "mpu6500.h"
#include "adc.h"
#include "mode_manager.h"   // BUZZER_PORT / BUZZER_PIN / BUZZER_ON / BUZZER_OFF
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* ===== Log: các bài nối tiếp nhau trong 1 vùng nhớ ===== */
typedef struct {
    int16_t cnt_l, cnt_r;      /* Số đếm (đã nhân ENC_*_SIGN) từ đầu bài, đúng số Motor_Speed_Tick vừa đọc */
    int16_t pwm_l, pwm_r;      /* Duty xuất cho chu kỳ 2ms TIẾP THEO (trước MOTOR_*_SIGN) */
    int16_t ref;               /* Vận tốc đặt sau ramp (mm/s), 2 bánh luôn như nhau trong các bài; 0 khi hở vòng */
    int16_t gz;                /* yaw_rate_dps x 10 */
    int8_t  ax, ay;            /* (gia tốc kế thô - mốc đầu bài) / CHAR_IMU_DIV, trục chip, kẹp +-127 */
    uint8_t seg;               /* Đoạn chương trình (CHAR_SEG_MASK) | CHAR_F_* */
    uint8_t test;              /* Số bài */
} CharSample;
_Static_assert(sizeof(CharSample) == 16U, "CharSample phai 16 byte");
HWT_ASSERT_FITS(CharSample, CHAR_LOG_SIZE + (uint32_t)HWT_SPIN_BYTES / 16U);
_Static_assert(sizeof(CharSample) * CHAR_LOG_SIZE == HWT_CHAR_BASE_BYTES, "HWT_CHAR_BASE_BYTES khac ch_log cu");

#define CHAR_SEG_MASK   0x3FU
#define CHAR_F_LIFTED   0x40U  /* robot_lifted: động cơ bị khóa */
#define CHAR_F_ABORT    0x80U  /* Đã hủy, đang phanh */

/* ===== Chương trình đo ===== */
#define SEG_BRAKE       0U     /* Duty 0 = phanh */
#define SEG_PWM         1U     /* Duty a cho cả 2 bánh */
#define SEG_RAMP        2U     /* Duty a -> b tuyến tính */
#define SEG_SPEED       3U     /* PID vận tốc a mm/s cho cả 2 bánh (Motor_SetSpeed) */
#define SEG_COAST       4U     /* Thả trôi (cả 2 chân mức 0): quay tay bánh nhẹ */
#define SEG_PWM2        5U     /* Duty riêng: a cho bánh trái, b cho bánh phải */
#define SEGF_GUARD      1U     /* Kiểm tường trước + tổng quãng đường */
#define SEGF_DIST       2U     /* Hết đoạn khi đi được CHAR_STEP_DIST_MM */
typedef struct {
    uint8_t  kind;
    uint8_t  flags;
    int16_t  a;
    int16_t  b;
    uint16_t ticks;            /* Số chu kỳ 2ms */
} CharSeg;
#define CHAR_MAX_SEGS   32U

#define ABORT_NONE      0U
#define ABORT_LIFTED    1U
#define ABORT_DIST      2U
#define ABORT_WALL      3U
#define ABORT_TIMEOUT   4U
#define ABORT_SKIPPED   5U     /* Hết thời gian chờ mà xe vẫn bị khóa: không chạy */

#define G_MMS2          9806.65f

/* Thông tin từng bài (chương trình, vị trí trong log, hệ số PID lúc đo) */
typedef struct {
    uint32_t first, n;         /* Mẫu đầu trong vùng log, số mẫu */
    uint8_t  test, decim, abort, full, nseg, gains_sug;   /* gains_sug: 0 hệ số pid.c, 1 đề xuất (tau sàn), 2 (tau kê bánh) */
    int16_t  ax0, ay0;         /* Mốc gia tốc kế (thô) lúc đứng yên trước bài */
    CharSeg  seg[CHAR_MAX_SEGS];
    float    ks[2], ksr[2], kf[2], ka[2], kp[2], ki[2], kd[2];
} CharTest;

typedef void (*CharOut)(const char *s);

/* Log mẫu: vùng đệm chung (hw_tests.c, chủ HWT_OWNER_MOTOR_CHAR), NULL = ngắt không ghi. Dung lượng như cũ:
   CHAR_LOG_SIZE (ch_log tĩnh trước đây) + 36000 B (bộ đệm mượn của Gyro_Spin_Calibrate) = 4650 mẫu */
static CharSample       *ch_log = NULL;
static uint32_t          ch_cap = 0U;
static volatile uint32_t ch_total = 0U;           /* Số mẫu đã ghi (mọi bài) */
static CharTest          ch_tests[CHAR_N_TESTS];
static CharTest         *ch_cur = &ch_tests[0];   /* Bài đang chạy / đang phân tích */
static volatile uint8_t  ch_active = 0U;
static volatile uint8_t  ch_running = 0U;         /* Số bài đang chạy, 0 = không */
static uint8_t           ch_seg = 0U;
static uint16_t          ch_seg_tick = 0U;
static uint8_t           ch_decim_cnt = 0U;
static uint16_t          ch_prev_l = 0U, ch_prev_r = 0U;
static int32_t           ch_pos_l = 0, ch_pos_r = 0;
static float             ch_dist = 0.0f;          /* Quãng đường tâm xe từ lúc bắt đầu bài (mm) */
static float             ch_seg_dist = 0.0f;      /* Quãng đường trong đoạn đang chạy (mm) */
static uint8_t           ch_seq_done = 0U;
static uint8_t           ch_seq_tests = 0U;       /* Các bài được bật (CHAR_RUN_*) của lượt vừa chạy */
static char              ch_msg[200];
/* Phân tích bài ch_cur (Char_View) */
static uint32_t          ch_base = 0U, ch_n = 0U;
static uint8_t           ch_decim = 1U;

/* Số đo dùng cho hệ số đề xuất (trong RAM tới lúc reset) */
static uint8_t sug_sweep_ok = 0U, sug_floor_ok = 0U, sug_tau_ok = 0U, sug_tau_floor = 0U;
static float   sug_ks_sweep[2], sug_kf_sweep[2];  /* Kê bánh (không tải) */
static float   sug_ks_floor[2], sug_kf_floor[2];  /* PWM xác lập của bài PID trên sàn (có tải) */
static float   sug_tau[2];                        /* s */
static uint8_t sug_gains_applied = 0U;           /* Như CharTest.gains_sug của bài 5 */

static CharSample *Rec(uint32_t i) { return &ch_log[i]; }

/* ===== In qua USB: gom dòng thành gói ~500 byte, gửi kiểu chờ (CDC_WriteWait), không mất dòng ===== */
static char     usb_buf[512];
static uint16_t usb_len = 0U;
static uint8_t  usb_fail = 0U;                    /* Máy tính ngừng đọc: bỏ phần còn lại của lần in */

static void Usb_Flush(void)
{
    if ((usb_len > 0U) && !usb_fail) {
        if (!CDC_WriteWait((const uint8_t *)usb_buf, usb_len, CHAR_USB_TIMEOUT_MS)) usb_fail = 1U;
    }
    usb_len = 0U;
}
static void Out_Usb(const char *s)
{
    const uint16_t n = (uint16_t)strlen(s);
    if (usb_fail) return;
    if (usb_len + n > sizeof(usb_buf)) Usb_Flush();
    if (n > sizeof(usb_buf)) return;                  // Không có dòng nào dài vậy (ch_msg 200)
    memcpy(&usb_buf[usb_len], s, n);
    usb_len = (uint16_t)(usb_len + n);
}
static void Out_None(const char *s) { (void)s; }      // Phân tích ngầm giữa các bài (tính hệ số đề xuất)

static void Outf(CharOut out, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    (void)vsnprintf(ch_msg, sizeof(ch_msg), fmt, ap);
    va_end(ap);
    out(ch_msg);
}

static const char *Test_Name(uint8_t test)
{
    switch (test) {
    case CHAR_TEST_ENCODER:    return "ENCODER (quay tay)";
    case CHAR_TEST_SWEEP:      return "QUET PWM (ke banh)";
    case CHAR_TEST_STEP_STAND: return "BUOC PWM (ke banh)";
    case CHAR_TEST_STEP_FLOOR: return "BUOC PWM (tren san)";
    case CHAR_TEST_PID:        return "PID VAN TOC (tren san)";
    default:                   return "?";
    }
}

static const char *Abort_Name(uint8_t why)
{
    switch (why) {
    case ABORT_NONE:    return "xong";
    case ABORT_LIFTED:  return "HUY: xe bi khoa (nhac len / va cham)";
    case ABORT_DIST:    return "HUY: di qua CHAR_FLOOR_MAX_MM";
    case ABORT_WALL:    return "HUY: mat truoc thay tuong";
    case ABORT_TIMEOUT: return "HUY: qua gio (ngat TIM9 khong chay?)";
    case ABORT_SKIPPED: return "BO QUA: het gio cho ma xe van bi khoa";
    default:            return "?";
    }
}

/* ===== Ngắt TIM9 ===== */
static int16_t Sat16(float v)
{
    if (v > 32767.0f)  return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)v;
}
static int8_t Sat8(int32_t v)
{
    if (v > 127)  return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

static void Char_Coast(void)
{
    MOTOR_L_IN1_CCR = 0U;                              // Cả 2 chân mức 0 = thả trôi
    MOTOR_L_IN2_CCR = 0U;
    MOTOR_R_IN1_CCR = 0U;
    MOTOR_R_IN2_CCR = 0U;
}

void Motor_Char_Tick(void)
{
    if (ch_active == 0U) return;

    uint16_t cl, cr;
    Motor_EncoderCounts(&cl, &cr);                     // Đúng số Motor_Speed_Tick vừa dùng ở chu kỳ này
    const int32_t dl = ENC_L_SIGN * (int32_t)(int16_t)(uint16_t)(cl - ch_prev_l);
    const int32_t dr = ENC_R_SIGN * (int32_t)(int16_t)(uint16_t)(cr - ch_prev_r);
    ch_prev_l = cl;
    ch_prev_r = cr;
    ch_pos_l += dl;
    ch_pos_r += dr;
    const float dmm = 0.5f * ((float)dl * MM_PER_COUNT_L + (float)dr * MM_PER_COUNT_R);
    ch_dist     += dmm;
    ch_seg_dist += dmm;

    CharTest *t = ch_cur;
    // 1. An toàn: bị khóa / đi quá xa / thấy tường -> nhảy tới đoạn phanh cuối (thả trôi để quay tay thì bỏ qua)
    const CharSeg *g = &t->seg[ch_seg];
    if ((t->abort == ABORT_NONE) && (g->kind != SEG_COAST)) {
        uint8_t why = ABORT_NONE;
        if (robot_lifted) {
            why = ABORT_LIFTED;
        } else if ((g->flags & SEGF_GUARD) != 0U) {
            if (fabsf(ch_dist) > CHAR_FLOOR_MAX_MM) {
                why = ABORT_DIST;
            } else if ((g->a > 0) && (IR_F_MM() < CHAR_WALL_STOP_MM)) {
                why = ABORT_WALL;
            }
        }
        if (why != ABORT_NONE) {
            t->abort    = why;
            ch_seg      = (uint8_t)(t->nseg - 1U);     // Mọi chương trình kết thúc bằng đoạn phanh
            ch_seg_tick = 0U;
            ch_seg_dist = 0.0f;
            g = &t->seg[ch_seg];
        }
    }

    // 2. Hết đoạn (theo thời gian, hoặc theo quãng đường với SEGF_DIST)
    if ((ch_seg_tick >= g->ticks) ||
        (((g->flags & SEGF_DIST) != 0U) && (fabsf(ch_seg_dist) >= CHAR_STEP_DIST_MM))) {
        ch_seg++;
        ch_seg_tick = 0U;
        ch_seg_dist = 0.0f;
        if (ch_seg >= t->nseg) {
            Motor_Stop();
            ch_active = 0U;
            return;
        }
        g = &t->seg[ch_seg];
    }

    // 3. Lệnh cho chu kỳ tới
    if (g->kind == SEG_SPEED) {
        if (ch_seg_tick == 0U) Motor_SetSpeed((float)g->a, (float)g->a);   // PID chạy từ chu kỳ sau
    } else {
        if (motor_pid_enable) Motor_Stop();           // Hở vòng: tắt PID (ngắt không ghi đè PWM nữa)
        if (g->kind == SEG_COAST) {
            Char_Coast();
        } else if (g->kind == SEG_PWM2) {
            Motor_SetPWM(g->a, g->b);                  // Bị khóa thì Motor_SetPWM tự ép 0
        } else {
            int32_t duty = 0;
            if (g->kind == SEG_PWM) {
                duty = g->a;
            } else if (g->kind == SEG_RAMP) {
                duty = (int32_t)g->a + ((int32_t)g->b - (int32_t)g->a) * (int32_t)ch_seg_tick / (int32_t)g->ticks;
            } else {
                duty = 0;                              // SEG_BRAKE
            }
            Motor_SetPWM(duty, duty);                  // Bị khóa thì Motor_SetPWM tự ép 0
        }
    }
    ch_seg_tick++;

    // 4. Ghi mẫu
    if (++ch_decim_cnt >= t->decim) {
        ch_decim_cnt = 0U;
        if ((ch_log != NULL) && (ch_total < ch_cap)) {
            CharSample *s = Rec(ch_total);
            s->cnt_l = (int16_t)ch_pos_l;
            s->cnt_r = (int16_t)ch_pos_r;
            s->pwm_l = (int16_t)pwm_left;
            s->pwm_r = (int16_t)pwm_right;
            s->ref   = Sat16(ref_speed_left);
            s->gz    = Sat16(yaw_rate_dps * 10.0f);
            s->ax    = Sat8(((int32_t)imu_raw[0] - t->ax0) / CHAR_IMU_DIV);
            s->ay    = Sat8(((int32_t)imu_raw[1] - t->ay0) / CHAR_IMU_DIV);
            s->seg   = (uint8_t)((ch_seg & CHAR_SEG_MASK) | (robot_lifted ? CHAR_F_LIFTED : 0U) |
                                 ((t->abort != ABORT_NONE) ? CHAR_F_ABORT : 0U));
            s->test  = t->test;
            ch_total++;
            t->n++;
        } else {
            t->full = 1U;
        }
    }
}

uint8_t Motor_Char_Running(void) { return ch_running; }
/* Gỡ con trỏ log (tắt ngắt): ngắt không ghi nữa, số liệu vẫn nằm trong vùng đệm cho Motor_Char_Poll */
static void Char_Detach(void)
{
    __disable_irq();
    ch_active = 0U;
    ch_log = NULL;
    __enable_irq();
}

/* ===== Phân tích (bài ch_cur) ===== */
static void Char_View(CharTest *t)
{
    ch_cur   = t;
    ch_base  = t->first;
    ch_n     = t->n;
    ch_decim = (t->decim > 0U) ? t->decim : 1U;
}
static const CharSample *S(int32_t i) { return Rec(ch_base + (uint32_t)i); }
static float Char_Dts(void)          { return (float)ch_decim * CONTROL_DT; }
static float Char_Mpc(uint8_t w)     { return (w != 0U) ? MM_PER_COUNT_R : MM_PER_COUNT_L; }
static int16_t Char_Pwm(int32_t i, uint8_t w) { return (w != 0U) ? S(i)->pwm_r : S(i)->pwm_l; }
static int16_t Char_Ref(int32_t i)   { return S(i)->ref; }
static const char *Wheel_Name(uint8_t w) { return (w != 0U) ? "phai" : "trai"; }

/* Số đếm (đã nhân ENC_*_SIGN) từ mẫu i tới mẫu j */
static int32_t Char_Cnt(int32_t i, int32_t j, uint8_t w)
{
    return (w != 0U) ? ((int32_t)S(j)->cnt_r - (int32_t)S(i)->cnt_r) : ((int32_t)S(j)->cnt_l - (int32_t)S(i)->cnt_l);
}

/* Vận tốc trung bình từ mẫu i tới j (mm/s) */
static float Char_V(int32_t i, int32_t j, uint8_t w)
{
    if (i < 0) i = 0;
    if (j > (int32_t)ch_n - 1) j = (int32_t)ch_n - 1;
    if (j <= i) return 0.0f;
    return (float)Char_Cnt(i, j, w) * Char_Mpc(w) / ((float)(j - i) * Char_Dts());
}

static uint8_t Char_SegRange(uint8_t seg, int32_t *f, int32_t *l)
{
    *f = -1;
    *l = -1;
    for (int32_t i = 0; i < (int32_t)ch_n; i++) {
        if ((S(i)->seg & CHAR_SEG_MASK) == seg) {
            if (*f < 0) *f = i;
            *l = i;
        }
    }
    return (uint8_t)((*f >= 0) && (*l > *f));
}

/* Khớp đường thẳng y = a + b x (bình phương tối thiểu) */
typedef struct { float x[2U * CHAR_SWEEP_LEVELS + 2U]; float y[2U * CHAR_SWEEP_LEVELS + 2U]; uint8_t n; } CharFit;
static void Fit_Add(CharFit *f, float x, float y)
{
    if (f->n < (uint8_t)(2U * CHAR_SWEEP_LEVELS + 2U)) {
        f->x[f->n] = x;
        f->y[f->n] = y;
        f->n++;
    }
}
static uint8_t Fit_Solve(const CharFit *f, float *a, float *b, float *res_max)
{
    float sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
    if (f->n < 2U) return 0U;
    for (uint8_t k = 0U; k < f->n; k++) {
        sx += f->x[k]; sy += f->y[k]; sxx += f->x[k] * f->x[k]; sxy += f->x[k] * f->y[k];
    }
    const float n = (float)f->n;
    const float den = n * sxx - sx * sx;
    if (fabsf(den) < 1e-6f) return 0U;
    *b = (n * sxy - sx * sy) / den;
    *a = (sy - *b * sx) / n;
    *res_max = 0.0f;
    for (uint8_t k = 0U; k < f->n; k++) {
        const float r = fabsf(f->y[k] - (*a + *b * f->x[k]));
        if (r > *res_max) *res_max = r;
    }
    return 1U;
}

/* Gia tốc: khớp x(t) = c0 + c1 t + a t^2 / 2 trên n mẫu từ i0 (bình phương tối thiểu, double cho ổn định số) */
static float Char_FitAccel(int32_t i0, int32_t n, uint8_t w)
{
    double s[5] = { 0, 0, 0, 0, 0 }, r[3] = { 0, 0, 0 };
    if (i0 + n > (int32_t)ch_n) n = (int32_t)ch_n - i0;
    if (n < 6) return 0.0f;
    const double dts = (double)Char_Dts();
    for (int32_t k = 0; k < n; k++) {
        const double t = (double)k * dts;
        const double x = (double)Char_Cnt(i0, i0 + k, w) * (double)Char_Mpc(w);
        double tp = 1.0;
        for (int p = 0; p < 5; p++) { s[p] += tp; tp *= t; }
        r[0] += x; r[1] += x * t; r[2] += x * t * t;
    }
    // [s0 s1 s2; s1 s2 s3; s2 s3 s4] [c0 c1 c2] = r, a = 2 c2 (Cramer)
    const double m[3][3] = { { s[0], s[1], s[2] }, { s[1], s[2], s[3] }, { s[2], s[3], s[4] } };
    const double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                     - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                     + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (fabs(det) < 1e-30) return 0.0f;
    const double det2 = m[0][0] * (m[1][1] * r[2] - r[1] * m[2][1])
                      - m[0][1] * (m[1][0] * r[2] - r[1] * m[2][0])
                      + r[0] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    return (float)(2.0 * det2 / det);
}

/* Gia tốc kế: trung bình ax, ay trên [f, l] (mốc lúc đứng yên, đơn vị log) */
static void Char_ImuBase(int32_t f, int32_t l, float *bx, float *by)
{
    float sx = 0.0f, sy = 0.0f;
    for (int32_t i = f; i <= l; i++) { sx += S(i)->ax; sy += S(i)->ay; }
    *bx = sx / (float)(l - f + 1);
    *by = sy / (float)(l - f + 1);
}
/* Đỉnh |a_xy - mốc| (trung bình trượt 5 mẫu) trong n mẫu từ i0, mm/s^2 */
static float Char_ImuPeak(int32_t i0, int32_t n, float bx, float by)
{
    float peak = 0.0f;
    for (int32_t i = i0; (i + 5 <= i0 + n) && (i + 5 <= (int32_t)ch_n); i++) {
        float sx = 0.0f, sy = 0.0f;
        for (int32_t k = 0; k < 5; k++) { sx += (float)S(i + k)->ax - bx; sy += (float)S(i + k)->ay - by; }
        const float a = sqrtf(sx * sx + sy * sy) / 5.0f * (float)CHAR_IMU_DIV / ACCEL_LSB_PER_G * G_MMS2;
        if (a > peak) peak = a;
    }
    return peak;
}

static float Duty_Volt(int32_t duty) { return (float)duty / (float)PWM_PERIOD * MOTOR_SUPPLY_V; }

static void Report_Head(CharOut out)
{
    Outf(out, "=== Bai %u: %s | %lu mau x %.0f ms%s | %s ===\r\n", (unsigned)ch_cur->test, Test_Name(ch_cur->test),
         (unsigned long)ch_n, (double)(Char_Dts() * 1000.0f), ch_cur->full ? " (LOG DAY, bi cat)" : "",
         Abort_Name(ch_cur->abort));
    Outf(out, "ENCODER_CPR %.0f (%.3f/%.3f mm/dem) | PWM_MAX %d/%d (%.2f V voi pin %.2f V)\r\n",
         (double)ENCODER_CPR, (double)MM_PER_COUNT_L, (double)MM_PER_COUNT_R, PWM_MAX, PWM_PERIOD,
         (double)Duty_Volt(PWM_MAX), (double)MOTOR_SUPPLY_V);
}

/* --- Bài 1: encoder quay tay --- */
static void Report_Encoder(CharOut out)
{
    Report_Head(out);
    if (ch_n < 2U) {
        out("Khong co mau\r\n");
        return;
    }
    for (uint8_t w = 0U; w < 2U; w++) {
        const int32_t c = Char_Cnt(0, (int32_t)ch_n - 1, w);
        const float rev = (float)c / ENCODER_CPR;
        const char *verdict = "";
        /* 10 vòng theo ENCODER_CPR hiện tại, cho sai ~7% vì quay tay */
        if ((rev >= 9.3f) && (rev <= 10.7f))        verdict = " -> DUNG";
        else if ((rev >= 18.6f) && (rev <= 21.4f))  verdict = " -> GAP DOI: nhan ENCODER_CPR x2 trong pid.h";
        else if ((rev >= 4.65f) && (rev <= 5.35f))  verdict = " -> MOT NUA: chia ENCODER_CPR /2 trong pid.h";
        else if ((rev <= -9.3f) && (rev >= -10.7f)) verdict = " -> NGUOC CHIEU: doi ENC_*_SIGN (hoac quay nguoc)";
        else                                        verdict = " -> khong ro (da quay dung 10 vong theo chieu chay toi?)";
        Outf(out, "Banh %s: %ld dem = %.2f vong theo ENCODER_CPR%s\r\n", Wheel_Name(w), (long)c, (double)rev, verdict);
    }
    Outf(out, "Dung: quay dung 10 vong moi banh theo chieu chay toi -> ~%.0f dem\r\n", (double)(10.0f * ENCODER_CPR));
}

/* --- Bài 2: quét PWM --- */
static void Report_Sweep(CharOut out)
{
    int32_t f, l, f2, l2;
    CharFit fit[2][2];                                  /* [chiều][bánh] */
    float   vlast[2][2] = { { 0, 0 }, { 0, 0 } };
    const CharSeg *prog = ch_cur->seg;

    Report_Head(out);
    // 1. Ma sát tĩnh: duty lúc bánh bắt đầu quay (dốc lên) / duty cuối cùng bánh còn quay (dốc xuống).
    //    Bắt đầu quay = đếm đầu tiên, nếu 100ms sau đã đi >= 3 đếm (1 đếm lẻ do rung ở mép xung thì bỏ)
    if (Char_SegRange(1U, &f, &l) && Char_SegRange(2U, &f2, &l2)) {
        const int32_t h = (int32_t)(0.100f / Char_Dts());
        for (uint8_t w = 0U; w < 2U; w++) {
            int32_t d_start = -1, d_stop = -1;
            for (int32_t i = f; i <= l; i++) {
                const int32_t c = Char_Cnt(f, i, w);
                const int32_t c2 = Char_Cnt(f, (i + h <= l) ? i + h : l, w);
                if ((c != 0) && ((c2 >= 3) || (c2 <= -3))) { d_start = Char_Pwm(i, w); break; }
            }
            for (int32_t i = f2 + 1; i <= l2; i++) {
                if (Char_Cnt(i - 1, i, w) != 0) d_stop = Char_Pwm(i, w);
            }
            Outf(out, "Ma sat %s: bat dau quay o duty %ld (%.2f V), con quay toi duty %ld (%.2f V)%s\r\n",
                 Wheel_Name(w), (long)d_start, (double)Duty_Volt(d_start), (long)d_stop, (double)Duty_Volt(d_stop),
                 (d_start < 0) ? " - KHONG QUAY trong doc" : "");
        }
    }
    // 2. Bảng mức PWM: vận tốc xác lập = số đếm nửa sau mỗi mức
    out("Duty    V    v_trai(mm/s) v_phai(mm/s) phai/trai\r\n");
    for (uint8_t dir = 0U; dir < 2U; dir++) {
        fit[dir][0].n = 0U;
        fit[dir][1].n = 0U;
        const uint8_t base = (dir == 0U) ? 4U : (uint8_t)(4U + CHAR_SWEEP_LEVELS + 1U);
        for (uint8_t k = 0U; k < CHAR_SWEEP_LEVELS; k++) {
            const uint8_t seg = (uint8_t)(base + k);
            if (!Char_SegRange(seg, &f, &l)) continue;
            const int32_t mid = f + (l - f) / 2;
            const float vl = Char_V(mid, l, 0U), vr = Char_V(mid, l, 1U);
            const int32_t duty = prog[seg].a;
            Outf(out, "%5ld %5.2f %12.0f %12.0f %8.1f%%\r\n", (long)duty, (double)Duty_Volt(duty), (double)vl,
                 (double)vr, (fabsf(vl) > 1.0f) ? (double)(vr / vl * 100.0f) : 0.0);
            if (fabsf(vl) > CHAR_MOVE_MIN_MMS) Fit_Add(&fit[dir][0], fabsf(vl), fabsf((float)duty));
            if (fabsf(vr) > CHAR_MOVE_MIN_MMS) Fit_Add(&fit[dir][1], fabsf(vr), fabsf((float)duty));
            vlast[dir][0] = vl;
            vlast[dir][1] = vr;
        }
    }
    // 3. Khớp duty = Ks + Kf x |v| cho từng chiều, đề xuất = trung bình 2 chiều
    uint8_t ok_all = 1U;
    for (uint8_t w = 0U; w < 2U; w++) {
        float ks_sum = 0.0f, kf_sum = 0.0f;
        uint8_t n_ok = 0U;
        for (uint8_t dir = 0U; dir < 2U; dir++) {
            float a, b, res;
            if (Fit_Solve(&fit[dir][w], &a, &b, &res)) {
                Outf(out, "Khop %s chieu %s: duty = %.0f + %.4f x v (lech lon nhat %.0f PWM, %u muc)\r\n",
                     Wheel_Name(w), (dir == 0U) ? "toi" : "lui", (double)a, (double)b, (double)res, (unsigned)fit[dir][w].n);
                ks_sum += a;
                kf_sum += b;
                n_ok++;
            }
        }
        if (n_ok > 0U) {
            sug_ks_sweep[w] = ks_sum / (float)n_ok;
            sug_kf_sweep[w] = kf_sum / (float)n_ok;
        } else {
            ok_all = 0U;
        }
    }
    sug_sweep_ok = (uint8_t)(ok_all && (ch_cur->abort == ABORT_NONE));
    Outf(out, "Van toc o PWM_MAX (khong tai): toi trai %.0f phai %.0f | lui trai %.0f phai %.0f mm/s\r\n",
         (double)vlast[0][0], (double)vlast[0][1], (double)vlast[1][0], (double)vlast[1][1]);
    out("Luu y: ke banh = khong tai. Tren san Ks, Kf lon hon (lay tu bai 5)\r\n");
}

/* --- Bài 3, 4: bước PWM --- */
/* Gia tốc lớn nhất: khớp parabol trên cửa sổ 80ms trượt (bước 10ms) trong 300ms đầu của đoạn. Cửa sổ ngắn hơn
 * thì nhiễu lượng tử lớn (khớp 80ms: ~+-250 mm/s2; 40ms: ~+-1400); vì vậy động cơ có tau nhỏ (kê bánh) cho số
 * NHỎ hơn gia tốc ban đầu thật - xem đồ thị gia tốc của tools/motor_char_report.py */
static float Char_MaxAccel(int32_t f, int32_t l, uint8_t w, float sign)
{
    const float dts = Char_Dts();
    const int32_t n = (int32_t)(0.080f / dts), step = (int32_t)(0.010f / dts), span = (int32_t)(0.300f / dts);
    float best = 0.0f;
    for (int32_t i = f; (i + n <= l + 1) && (i <= f + span); i += (step > 0) ? step : 1) {
        const float a = sign * Char_FitAccel(i, n, w);
        if (a > best) best = a;
    }
    return best;
}

static void Report_Step(CharOut out, uint8_t floor)
{
    int32_t f, l, fb, lb, f0, l0;
    float   bx = 0.0f, by = 0.0f;
    float   tau_s[2][2] = { { 0, 0 }, { 0, 0 } };     /* [bước 1 / bước 2][bánh], 0 = không đo được */
    const float dts = Char_Dts();
    const CharSeg *prog = ch_cur->seg;

    Report_Head(out);
    if (Char_SegRange(0U, &f0, &l0)) Char_ImuBase(f0, l0, &bx, &by);
    for (uint8_t s = 1U; s <= 3U; s = (uint8_t)(s + 2U)) {
        if (!Char_SegRange(s, &f, &l)) continue;
        const int32_t duty = prog[s].a;
        if (prog[s].kind == SEG_PWM2) {
            Outf(out, "Buoc duty trai %ld (%.2f V) phai %ld (%.2f V) (feedforward cho %d mm/s), dai %.0f ms:\r\n",
                 (long)prog[s].a, (double)Duty_Volt(prog[s].a), (long)prog[s].b, (double)Duty_Volt(prog[s].b),
                 (s == 1U) ? CHAR_STEP_FLOOR_MMS1 : CHAR_STEP_FLOOR_MMS2, (double)((float)(l - f + 1) * dts * 1000.0f));
        } else {
            Outf(out, "Buoc duty %ld (%.2f V), dai %.0f ms:\r\n", (long)duty, (double)Duty_Volt(duty),
                 (double)((float)(l - f + 1) * dts * 1000.0f));
        }
        for (uint8_t w = 0U; w < 2U; w++) {
            // Đếm đầu tiên (gồm cả thời gian bánh đi hết 1 đếm ~1.3mm, không phải trễ điện)
            int32_t i_first = l;
            for (int32_t i = f; i <= l; i++) if (Char_Cnt(f, i, w) != 0) { i_first = i; break; }
            // Vận tốc cuối: 100ms cuối (hoặc 1/4 đoạn); đã ổn định nếu khác 100ms trước đó < max(3%, 2 đếm)
            int32_t h = (int32_t)(0.100f / dts);
            if (h > (l - f) / 4) h = (l - f) / 4;
            if (h < 1) h = 1;
            const float v_end  = Char_V(l - h, l, w);
            const float v_prev = Char_V(l - 2 * h, l - h, w);
            if (fabsf(v_end) < CHAR_MOVE_MIN_MMS) {
                Outf(out, "  %s: KHONG QUAY (v cuoi %.0f mm/s)\r\n", Wheel_Name(w), (double)v_end);
                continue;
            }
            const float tol = fmaxf(0.03f * fabsf(v_end), 2.0f * Char_Mpc(w) / ((float)h * dts));
            const uint8_t plateau = (uint8_t)(fabsf(v_end - v_prev) < tol);
            // t10 / t50 / t63 / t90 tính từ lúc đặt bước, theo vận tốc cửa sổ 20ms giữa
            const int32_t hw = (int32_t)(0.010f / dts);
            const float sign = (v_end >= 0.0f) ? 1.0f : -1.0f;
            const float ve = fabsf(v_end);
            int32_t t10 = -1, t50 = -1, t63 = -1, t90 = -1;
            for (int32_t i = f + hw; i <= l - hw; i++) {
                const float v = sign * Char_V(i - hw, i + hw, w);
                if ((t10 < 0) && (v >= 0.10f * ve)) t10 = i - f;
                if ((t50 < 0) && (v >= 0.50f * ve)) t50 = i - f;
                if ((t63 < 0) && (v >= 0.63f * ve)) t63 = i - f;
                if ((t90 < 0) && (v >= 0.90f * ve)) { t90 = i - f; break; }
            }
            // tau hiệu dụng (khi đã ổn định): v_cuoi x tau = tích phân (v_cuoi - v) dt -> x(t) = v_ss (t - tau) khi đã
            //   ổn định. Khớp đường thẳng trên 1/3 cuối đoạn (dùng quãng đường, trung bình được nhiễu lượng tử) thay
            //   cho mốc 63% (nhiễu làm vượt mốc sớm). Gồm cả trễ khởi động và đoạn bị giới hạn bám đường
            float tau = 0.0f;
            if (plateau) {
                float st = 0.0f, sx = 0.0f, stt = 0.0f, stx = 0.0f;
                const int32_t i0 = l - (l - f) / 3;
                const float n = (float)(l - i0 + 1);
                for (int32_t i = i0; i <= l; i++) {
                    const float t = (float)(i - f) * dts;
                    const float x = sign * (float)Char_Cnt(f, i, w) * Char_Mpc(w);
                    st += t; sx += x; stt += t * t; stx += t * x;
                }
                const float den = n * stt - st * st;
                if (den > 0.0f) {
                    const float vss = (n * stx - st * sx) / den;
                    const float icp = (sx - vss * st) / n;
                    if (vss > CHAR_MOVE_MIN_MMS) tau = -icp / vss;
                }
                if (tau > 0.0f) tau_s[(s == 1U) ? 0 : 1][w] = tau;
            }
            const float a050  = (t50 > 0) ? 0.5f * ve / ((float)t50 * dts) : 0.0f;
            const float a1090 = ((t10 >= 0) && (t90 > t10)) ? 0.8f * ve / ((float)(t90 - t10) * dts) : 0.0f;
            const float amax  = Char_MaxAccel(f, l, w, sign);
            char tau_str[16], a0_str[16];
            if (tau > 0.0f) {
                snprintf(tau_str, sizeof(tau_str), "%.0f", (double)(tau * 1000.0f));
                snprintf(a0_str, sizeof(a0_str), "%.0f", (double)(ve / tau));
            } else {
                snprintf(tau_str, sizeof(tau_str), "--");
                snprintf(a0_str, sizeof(a0_str), "--");
            }
            Outf(out, "  %s: dem dau %.0f ms | v cuoi %.0f mm/s%s | t10 %.0f t50 %.0f t63 %.0f t90 %.0f ms | tau %s ms\r\n",
                 Wheel_Name(w), (double)((float)(i_first - f) * dts * 1000.0f), (double)v_end,
                 plateau ? "" : " (CHUA on dinh)", (double)((float)t10 * dts * 1000.0f),
                 (double)((float)t50 * dts * 1000.0f), (double)((float)t63 * dts * 1000.0f),
                 (double)((float)t90 * dts * 1000.0f), tau_str);
            Outf(out, "        a TB 0-50%% %.0f | a TB 10-90%% %.0f | a max (khop 80ms) %.0f | v/tau %s mm/s2\r\n",
                 (double)a050, (double)a1090, (double)amax, a0_str);
        }
        // Phanh (đoạn ngay sau): vận tốc lúc phanh, thời gian + quãng đường tới lúc đứng, gia tốc hãm TB
        if (Char_SegRange((uint8_t)(s + 1U), &fb, &lb)) {
            for (uint8_t w = 0U; w < 2U; w++) {
                const float vb = Char_V(fb - (int32_t)(0.020f / dts), fb, w);
                int32_t i_stop = fb;
                for (int32_t i = fb + 1; i <= lb; i++) if (Char_Cnt(i - 1, i, w) != 0) i_stop = i;
                const float d = fabsf((float)Char_Cnt(fb, lb, w) * Char_Mpc(w));
                const float ab = (d > 0.5f) ? vb * vb / (2.0f * d) : 0.0f;
                Outf(out, "  phanh %s: tu %.0f mm/s dung sau %.0f ms, %.1f mm -> a TB %.0f mm/s2\r\n", Wheel_Name(w),
                     (double)vb, (double)((float)(i_stop - fb) * dts * 1000.0f), (double)d, (double)ab);
            }
            Outf(out, "  gia toc ke (truc chip X/Y so voi luc dung, co rung): dinh %.0f mm/s2 luc tang toc, %.0f luc phanh\r\n",
                 (double)Char_ImuPeak(f, (int32_t)(0.150f / dts), bx, by), (double)Char_ImuPeak(fb, (int32_t)(0.150f / dts), bx, by));
        }
        if (floor) {
            Outf(out, "  quang duong buoc: trai %.0f phai %.0f mm\r\n",
                 (double)((float)Char_Cnt(f, l, 0U) * MM_PER_COUNT_L), (double)((float)Char_Cnt(f, l, 1U) * MM_PER_COUNT_R));
        }
    }
    if (floor) {
        float h = 0.0f;
        for (uint32_t i = 0U; i < ch_n; i++) h += (float)S((int32_t)i)->gz * 0.1f * dts;
        Outf(out, "Huong xe doi %.1f do (gyro, ho vong khong giu huong: lech nhieu = 2 banh khac nhau)\r\n", (double)h);
    }
    // tau cho Ka, Ki đề xuất: bước 1 (duty nhỏ hơn: ít bị giới hạn bám đường, kịp ổn định), không có thì bước 2;
    // số đo trên sàn (có quán tính xe) được ưu tiên hơn kê bánh
    const uint8_t k = ((tau_s[0][0] > 0.0f) && (tau_s[0][1] > 0.0f)) ? 0U : 1U;
    if ((tau_s[k][0] > 0.0f) && (tau_s[k][1] > 0.0f)) {
        if (floor || !sug_tau_floor) {
            sug_tau[0] = tau_s[k][0];
            sug_tau[1] = tau_s[k][1];
            sug_tau_ok = 1U;
            sug_tau_floor = floor;
        }
    } else {
        out("Chua do duoc tau (buoc chua on dinh): tren san tang CHAR_STEP_DIST_MM\r\n");
    }
}

/* --- Bài 5: PID --- */
static const int16_t char_pid_speeds[] = CHAR_PID_SPEEDS;
#define CHAR_PID_N   (sizeof(char_pid_speeds) / sizeof(char_pid_speeds[0]))

static float Clip_Speed(float v)
{
    if (v > MAX_SPEED_MMS)  return MAX_SPEED_MMS;
    if (v < -MAX_SPEED_MMS) return -MAX_SPEED_MMS;
    return v;
}

static void Report_Pid(CharOut out)
{
    const float dts = Char_Dts();
    const int32_t h = (int32_t)(0.020f / dts);         /* Cửa sổ 40ms giữa: +-20ms */
    const CharTest *t = ch_cur;
    CharFit fit[2];
    float v_start = 0.0f;
    int32_t f, l;

    Report_Head(out);
    Outf(out, "He so (%s) trai: Ks %.0f Kf %.4f Ka %.5f Kp %.4f Ki %.2f | phai: Ks %.0f Kf %.4f Ka %.5f Kp %.4f Ki %.2f\r\n",
         (t->gains_sug == 1U) ? "de xuat: Ks Kf bai 2, tau bai 4" :
         (t->gains_sug == 2U) ? "de xuat: Ks Kf bai 2, tau bai 3 (ke banh, nho hon tren san)" : "trong pid.c",
         (double)t->ks[0], (double)t->kf[0],
         (double)t->ka[0], (double)t->kp[0], (double)t->ki[0], (double)t->ks[1], (double)t->kf[1], (double)t->ka[1],
         (double)t->kp[1], (double)t->ki[1]);
    Outf(out, "Do bang encoder cua so 40ms (1 dem = %.0f mm/s), on dinh = trong +-%.0f mm/s, gia toc dat %.0f mm/s2\r\n",
         (double)(MM_PER_COUNT_L / 0.040f), (double)CHAR_SETTLE_BAND_MMS, (double)MAX_ACCEL_MMS2);
    out("Muc(mm/s)  Banh t_len Vot_lo%  t_od Sai_so Dao_dong Bam_max PWM_TB PWM_max\r\n");
    fit[0].n = 0U;
    fit[1].n = 0U;
    for (uint8_t s = 1U; s <= (uint8_t)CHAR_PID_N; s++) {
        if (!Char_SegRange(s, &f, &l)) continue;
        const float v_t = Clip_Speed((float)t->seg[s].a);
        const float delta = v_t - v_start;
        const float dir = (delta >= 0.0f) ? 1.0f : -1.0f;
        const int32_t mid = f + (l - f) / 2;
        for (uint8_t w = 0U; w < 2U; w++) {
            int32_t t_rise = -1, t_settle = 0;
            float over = 0.0f, track = 0.0f, osc_s = 0.0f, osc_ss = 0.0f, pwm_s = 0.0f;
            int32_t pwm_pk = 0, osc_n = 0, pwm_n = 0;
            for (int32_t i = f; i <= l; i++) {
                const float v = Char_V(i - h, i + h, w);
                if ((t_rise < 0) && (fabsf(delta) > 1.0f) && (dir * (v - (v_start + 0.9f * delta)) >= 0.0f)) t_rise = i - f;
                if (dir * (v - v_t) > over) over = dir * (v - v_t);
                if (fabsf(v - v_t) > CHAR_SETTLE_BAND_MMS) t_settle = i - f + 1;
                const float tr = fabsf((float)Char_Ref(i) - v);
                if ((i >= f + h) && (i <= l - h) && (tr > track)) track = tr;
                int32_t p = Char_Pwm(i, w);
                if (p < 0) p = -p;
                if (p > pwm_pk) pwm_pk = p;
                if (i >= mid) {
                    pwm_s += (float)Char_Pwm(i, w);
                    pwm_n++;
                    if (i + h <= (int32_t)ch_n - 1) { osc_s += v; osc_ss += v * v; osc_n++; }
                }
            }
            const float v_ss = Char_V(mid, l, w);
            const float pwm_mean = (pwm_n > 0) ? pwm_s / (float)pwm_n : 0.0f;
            float osc = 0.0f;
            if (osc_n > 1) {
                const float m = osc_s / (float)osc_n;
                osc = sqrtf(fmaxf(osc_ss / (float)osc_n - m * m, 0.0f));
            }
            char rise_str[12], settle_str[12];
            if (t_rise >= 0) snprintf(rise_str, sizeof(rise_str), "%.0f", (double)((float)t_rise * dts * 1000.0f));
            else             snprintf(rise_str, sizeof(rise_str), "--");
            if (t_settle <= (l - f)) snprintf(settle_str, sizeof(settle_str), "%.0f", (double)((float)t_settle * dts * 1000.0f));
            else                     snprintf(settle_str, sizeof(settle_str), "--");
            Outf(out, "%4.0f->%-5.0f %-4s %5s %7.1f %5s %6.1f %8.1f %7.0f %6.0f %7ld%s\r\n", (double)v_start, (double)v_t,
                 Wheel_Name(w), rise_str, (fabsf(delta) > 1.0f) ? (double)(over * 100.0f / fabsf(delta)) : 0.0,
                 settle_str, (double)(v_ss - v_t), (double)osc, (double)track, (double)pwm_mean, (long)pwm_pk,
                 (pwm_pk >= PWM_MAX) ? " BAO HOA" : "");
            if ((v_t > 0.0f) && (v_ss > CHAR_MOVE_MIN_MMS) && (pwm_pk < PWM_MAX)) Fit_Add(&fit[w], v_ss, pwm_mean);
        }
        v_start = v_t;
    }
    out("t_len: toi 90% buoc | t_od: vao nguong on dinh | Sai_so: TB nua sau (dem encoder) | Dao_dong: do lech chuan\r\n");
    out("nua sau (gom ca nhieu luong tu ~7-16 mm/s) | Bam_max: |dat - do| lon nhat | --: khong dat trong muc\r\n");
    uint8_t ok = 1U;
    for (uint8_t w = 0U; w < 2U; w++) {
        float a, b, res;
        if (Fit_Solve(&fit[w], &a, &b, &res)) {
            Outf(out, "PWM xac lap co tai %s: duty = %.0f + %.4f x v (lech lon nhat %.0f PWM, %u muc)\r\n",
                 Wheel_Name(w), (double)a, (double)b, (double)res, (unsigned)fit[w].n);
            sug_ks_floor[w] = a;
            sug_kf_floor[w] = b;
        } else {
            ok = 0U;
        }
    }
    sug_floor_ok = (uint8_t)(ok && (t->abort == ABORT_NONE));
}

/* --- Hệ số đề xuất --- */
static uint8_t Char_Suggest(float ks[2], float kf[2], float tau[2], const char **src)
{
    if (sug_floor_ok) {
        *src = "PWM xac lap tren san (bai 5)";
    } else if (sug_sweep_ok) {
        *src = "quet PWM ke banh (bai 2, khong tai)";
    } else {
        return 0U;
    }
    for (uint8_t w = 0U; w < 2U; w++) {
        ks[w]  = sug_floor_ok ? sug_ks_floor[w] : sug_ks_sweep[w];
        kf[w]  = sug_floor_ok ? sug_kf_floor[w] : sug_kf_sweep[w];
        tau[w] = sug_tau[w];
        if (ks[w] < 0.0f) ks[w] = 0.0f;
    }
    return sug_tau_ok;
}

static void Char_PrintSuggest(CharOut out)
{
    float ks[2], kf[2], tau[2];
    const char *src = "";
    if (!Char_Suggest(ks, kf, tau, &src)) {
        Outf(out, "He so de xuat: chua du so lieu (can Ks/Kf tu bai 2 hoac 5: %s, tau tu bai 3 hoac 4: %s)\r\n",
             (sug_sweep_ok || sug_floor_ok) ? "co" : "chua", sug_tau_ok ? "co" : "chua");
        return;
    }
    Outf(out, "He so DE XUAT (Ks, Kf tu %s; tau tu %s):\r\n", src, sug_tau_floor ? "buoc tren san" : "buoc ke banh");
    for (uint8_t w = 0U; w < 2U; w++) {
        const float kp = CHAR_KP_PER_KF * kf[w];
        Outf(out, "  %s: Ks %.0f Kf %.4f Ka %.5f Kp %.4f Ki %.2f (tau %.0f ms)\r\n", Wheel_Name(w), (double)ks[w],
             (double)kf[w], (double)(kf[w] * tau[w]), (double)kp, (double)(CHAR_KI_PER_KF * kf[w] / tau[w]),
             (double)(tau[w] * 1000.0f));
    }
    out("  (Ka = Kf x tau, Kp = CHAR_KP_PER_KF x Kf, Ki = CHAR_KI_PER_KF x Kf / tau. Xem ket qua bai 5 roi chep vao\r\n");
    out("   pid_speed_left/right trong pid.c)\r\n");
}

static void Char_Report(CharOut out)
{
    switch (ch_cur->test) {
    case CHAR_TEST_ENCODER:    Report_Encoder(out); return;
    case CHAR_TEST_SWEEP:      Report_Sweep(out); break;
    case CHAR_TEST_STEP_STAND: Report_Step(out, 0U); break;
    case CHAR_TEST_STEP_FLOOR: Report_Step(out, 1U); break;
    case CHAR_TEST_PID:        Report_Pid(out); break;
    default:                   out("Bai khong co\r\n"); return;
    }
    Char_PrintSuggest(out);
}

/* ===== Trình tự ===== */
static void Prog_Add(CharTest *t, uint8_t kind, uint8_t flags, int32_t a, int32_t b, uint32_t ms)
{
    if (t->nseg < CHAR_MAX_SEGS) {
        CharSeg *g = &t->seg[t->nseg++];
        g->kind  = kind;
        g->flags = flags;
        g->a     = (int16_t)a;
        g->b     = (int16_t)b;
        g->ticks = (uint16_t)(ms / 2U);
    }
}

/* Duty feedforward (không có phản hồi) cho vận tốc v (mm/s): +-Ks (chiều lùi Ks_rev nếu có) + Kf x v, kẹp PWM_MAX */
static int32_t Ff_Duty(const PID_TypeDef *p, int32_t v)
{
    const float ks = ((v < 0) && (p->Ks_rev > 0.0f)) ? p->Ks_rev : p->Ks;
    float d = ((v < 0) ? -ks : ks) + p->Kf * (float)v;
    if (d > (float)PWM_MAX)  d = (float)PWM_MAX;
    if (d < -(float)PWM_MAX) d = -(float)PWM_MAX;
    return (int32_t)d;
}

static void Prog_Build(CharTest *t, uint8_t test)
{
    t->nseg  = 0U;
    t->decim = 1U;
    switch (test) {
    case CHAR_TEST_ENCODER:
        Prog_Add(t, SEG_COAST, 0U, 0, 0, CHAR_ENC_TIME_MS);                   // 0: quay tay
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 100U);
        t->decim = CHAR_ENC_DECIM;
        break;
    case CHAR_TEST_SWEEP: {
        const int32_t rmax = PWM_MAX * (int32_t)CHAR_SWEEP_RAMP_PCT / 100;
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 200U);                               // 0: đứng
        Prog_Add(t, SEG_RAMP, 0U, 0, rmax, CHAR_SWEEP_RAMP_MS);               // 1: dốc lên
        Prog_Add(t, SEG_RAMP, 0U, rmax, 0, CHAR_SWEEP_RAMP_MS);               // 2: dốc xuống
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 300U);                               // 3
        for (uint32_t k = 1U; k <= CHAR_SWEEP_LEVELS; k++) {                  // 4..: các mức chiều tới
            Prog_Add(t, SEG_PWM, 0U, PWM_MAX * (int32_t)k / (int32_t)CHAR_SWEEP_LEVELS, 0, CHAR_SWEEP_HOLD_MS);
        }
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 400U);
        for (uint32_t k = 1U; k <= CHAR_SWEEP_LEVELS; k++) {                  // chiều lùi
            Prog_Add(t, SEG_PWM, 0U, -PWM_MAX * (int32_t)k / (int32_t)CHAR_SWEEP_LEVELS, 0, CHAR_SWEEP_HOLD_MS);
        }
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 500U);
        t->decim = CHAR_SWEEP_DECIM;
        break;
    }
    case CHAR_TEST_STEP_STAND:
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 300U);                               // 0: mốc đứng yên
        Prog_Add(t, SEG_PWM, 0U, PWM_MAX * (int32_t)CHAR_STEP_STAND_PCT1 / 100, 0, CHAR_STEP_HOLD_STAND_MS);   // 1: bước 1
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 200U);                               // 2: phanh
        Prog_Add(t, SEG_PWM, 0U, PWM_MAX * (int32_t)CHAR_STEP_STAND_PCT2 / 100, 0, CHAR_STEP_HOLD_STAND_MS);   // 3: bước 2
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 300U);                               // 4: phanh
        break;
    case CHAR_TEST_STEP_FLOOR:
        // Duty riêng từng bánh = feedforward của PID (Ks + Kf x v) để 2 bánh cùng nhắm 1 vận tốc: cùng 1 duty thì
        // ở duty thấp 2 bánh lệch xa (Ks trái ~2 lần phải) -> xe quay vòng (mô phỏng: ~200 độ). Vẫn là bước hở vòng
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 300U);
        Prog_Add(t, SEG_PWM2, SEGF_GUARD | SEGF_DIST, Ff_Duty(&pid_speed_left, CHAR_STEP_FLOOR_MMS1),
                 Ff_Duty(&pid_speed_right, CHAR_STEP_FLOOR_MMS1), CHAR_STEP_HOLD_MS);
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 400U);
        Prog_Add(t, SEG_PWM2, SEGF_GUARD | SEGF_DIST, Ff_Duty(&pid_speed_left, CHAR_STEP_FLOOR_MMS2),
                 Ff_Duty(&pid_speed_right, CHAR_STEP_FLOOR_MMS2), CHAR_STEP_HOLD_MS);
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 500U);
        break;
    case CHAR_TEST_PID:
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 100U);
        for (uint32_t k = 0U; k < CHAR_PID_N; k++) {
            Prog_Add(t, SEG_SPEED, SEGF_GUARD, char_pid_speeds[k], 0, CHAR_PID_STAGE_MS);
        }
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 300U);
        break;
    default:
        Prog_Add(t, SEG_BRAKE, 0U, 0, 0, 100U);
        break;
    }
}

static void Beep(uint32_t ms)
{
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_ON);
    HAL_Delay(ms);
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_OFF);
}

/* Nạp tạm Ks / Kf không tải từ bài 2 vào RAM trước bài 4 (STEP_FLOOR) để Ff_Duty dùng đúng đặc tính motor mới */
static void Char_ApplySweepFF(void)
{
    PID_TypeDef *p[2] = { &pid_speed_left, &pid_speed_right };
    Motor_Stop();
    __disable_irq();
    for (uint8_t w = 0U; w < 2U; w++) {
        p[w]->Ks       = (sug_ks_sweep[w] > 0.0f) ? sug_ks_sweep[w] : 0.0f;
        p[w]->Ks_rev   = 0.0f;
        p[w]->Kf       = sug_kf_sweep[w];
        p[w]->integral = 0.0f;
    }
    __enable_irq();
}

/* Hệ số đề xuất vào pid_speed_left/right (RAM). 1 = đã nạp */
static uint8_t Char_ApplySuggested(void)
{
    float ks[2], kf[2], tau[2];
    const char *src = "";
    if (!Char_Suggest(ks, kf, tau, &src)) return 0U;
    Motor_Stop();
    __disable_irq();
    PID_TypeDef *p[2] = { &pid_speed_left, &pid_speed_right };
    for (uint8_t w = 0U; w < 2U; w++) {
        p[w]->Ks = ks[w];
        p[w]->Ks_rev = 0.0f;                         /* Đề xuất chỉ có 1 Ks cho 2 chiều */
        p[w]->Kf = kf[w];
        p[w]->Ka = kf[w] * tau[w];
        p[w]->Kp = CHAR_KP_PER_KF * kf[w];
        p[w]->Ki = CHAR_KI_PER_KF * kf[w] / tau[w];
        p[w]->integral = 0.0f;
    }
    __enable_irq();
    return 1U;
}

/* Chạy 1 bài: chờ xe hết bị khóa, đo mốc gia tốc kế, còi, chạy (ngắt TIM9 làm hết), còi. Không in gì */
static void Char_RunTest(uint8_t test)
{
    CharTest *t = &ch_tests[test - 1U];
    uint32_t total_ms = 3000U;
    const PID_TypeDef *p[2] = { &pid_speed_left, &pid_speed_right };

    memset(t, 0, sizeof(*t));
    t->test = test;
    Prog_Build(t, test);
    t->first = ch_total;
    t->gains_sug = (test == CHAR_TEST_PID) ? sug_gains_applied : 0U;
    for (uint8_t w = 0U; w < 2U; w++) {
        t->ks[w] = p[w]->Ks; t->ksr[w] = p[w]->Ks_rev; t->kf[w] = p[w]->Kf; t->ka[w] = p[w]->Ka;
        t->kp[w] = p[w]->Kp; t->ki[w] = p[w]->Ki; t->kd[w] = p[w]->Kd;
    }
    // Bê xe lên / xuống: IMU khóa động cơ tới khi xe nằm yên ~1s. Bài 1 (quay tay, thả trôi) không cần
    if (test != CHAR_TEST_ENCODER) {
        const uint32_t t0 = HAL_GetTick();
        while (robot_lifted && ((HAL_GetTick() - t0) < CHAR_READY_MAX_MS)) HAL_Delay(10);
        if (robot_lifted) {
            t->abort = ABORT_SKIPPED;
            for (uint8_t k = 0U; k < 3U; k++) { Beep(CHAR_SKIP_BEEP_MS); HAL_Delay(CHAR_SKIP_BEEP_MS); }
            return;
        }
    }
    // Mốc gia tốc kế: trung bình 50ms lúc đứng yên
    {
        int32_t sx = 0, sy = 0;
        for (uint8_t k = 0U; k < 25U; k++) { sx += imu_raw[0]; sy += imu_raw[1]; HAL_Delay(2); }
        t->ax0 = (int16_t)(sx / 25);
        t->ay0 = (int16_t)(sy / 25);
    }
    for (uint8_t k = 0U; k < t->nseg; k++) total_ms += 2U * t->seg[k].ticks;

    Beep(CHAR_BEEP_MS);                                  // Bắt đầu bài
    Motor_Stop();
    ch_seg       = 0U;
    ch_seg_tick  = 0U;
    ch_decim_cnt = (uint8_t)(t->decim - 1U);            // Ghi ngay chu kỳ đầu
    ch_dist      = 0.0f;
    ch_seg_dist  = 0.0f;
    ch_pos_l     = 0;
    ch_pos_r     = 0;
    __disable_irq();
    ch_cur = t;
    Motor_EncoderCounts(&ch_prev_l, &ch_prev_r);
    ch_running = test;
    ch_active  = 1U;
    __enable_irq();
    const uint32_t t0 = HAL_GetTick();
    while (ch_active) {
        if ((HAL_GetTick() - t0) > total_ms) {
            ch_active = 0U;
            t->abort  = ABORT_TIMEOUT;
            break;
        }
    }
    ch_running = 0U;
    Motor_Stop();
    Beep(CHAR_BEEP_MS);                                  // Hết bài
}

/* In toàn bộ CSV qua USB: chờ máy tính mở cổng COM, mỗi bài 1 khối #CH_BEGIN ... #CH_END */
static void Char_DumpAll(void)
{
    CDC_WaitHost();
    usb_fail = 0U;
    usb_len = 0U;
    // Đề xuất được tính lại theo đúng thứ tự bài khi phân tích từng bài dưới đây
    sug_sweep_ok = sug_floor_ok = sug_tau_ok = sug_tau_floor = 0U;
    uint8_t n_run = 0U;
    for (uint8_t k = 0U; k < CHAR_N_TESTS; k++) if (ch_tests[k].test != 0U) n_run++;
    Outf(Out_Usb, "#CH_ALL,%u,%lu,%lu,0x%02X\r\n", (unsigned)n_run, (unsigned long)ch_total, (unsigned long)ch_cap,
         (unsigned)ch_seq_tests);
    for (uint8_t k = 0U; (k < CHAR_N_TESTS) && !usb_fail; k++) {
        CharTest *t = &ch_tests[k];
        uint32_t sum = 0U;
        if (t->test == 0U) continue;
        Char_View(t);
        Outf(Out_Usb, "#CH_BEGIN,%u,%s\r\n", (unsigned)t->test, Test_Name(t->test));
        Outf(Out_Usb, "#CH_PARAM,ENCODER_CPR,%.3f\r\n#CH_PARAM,WHEEL_DIAMETER_L,%.3f\r\n#CH_PARAM,WHEEL_DIAMETER_R,%.3f\r\n",
             (double)ENCODER_CPR, (double)WHEEL_DIAMETER_L, (double)WHEEL_DIAMETER_R);
        Outf(Out_Usb, "#CH_PARAM,TRACK_WIDTH_MM,%.2f\r\n#CH_PARAM,PWM_PERIOD,%d\r\n#CH_PARAM,PWM_MAX,%d\r\n#CH_PARAM,MOTOR_SUPPLY_V,%.2f\r\n",
             (double)TRACK_WIDTH_MM, PWM_PERIOD, PWM_MAX, (double)MOTOR_SUPPLY_V);
        Outf(Out_Usb, "#CH_PARAM,DT_MS,%.1f\r\n#CH_PARAM,SPEED_WIN_TICKS,%d\r\n#CH_PARAM,SPEED_LPF_ALPHA,%.4f\r\n#CH_PARAM,MAX_ACCEL_MMS2,%.1f\r\n",
             (double)(Char_Dts() * 1000.0f), SPEED_WIN_TICKS, (double)SPEED_LPF_ALPHA, (double)MAX_ACCEL_MMS2);
        Outf(Out_Usb, "#CH_PARAM,MAX_SPEED_MMS,%.1f\r\n#CH_PARAM,ACCEL_LSB_PER_G,%.1f\r\n#CH_PARAM,IMU_DIV,%d\r\n#CH_PARAM,ABORT,%u\r\n#CH_PARAM,LOG_FULL,%u\r\n",
             (double)MAX_SPEED_MMS, (double)ACCEL_LSB_PER_G, CHAR_IMU_DIV, (unsigned)t->abort, (unsigned)t->full);
        Outf(Out_Usb, "#CH_PARAM,GAINS_SUGGESTED,%u\r\n", (unsigned)t->gains_sug);
        Outf(Out_Usb, "#CH_PARAM,USE_VEL_OBSERVER,%d\r\n", USE_VEL_OBSERVER);   /* So A/B vòng vận tốc (pid.h) */
        for (uint8_t w = 0U; w < 2U; w++) {
            const char c = (w != 0U) ? 'R' : 'L';
            Outf(Out_Usb, "#CH_PARAM,KS_%c,%.4f\r\n#CH_PARAM,KF_%c,%.6f\r\n#CH_PARAM,KA_%c,%.7f\r\n",
                 c, (double)t->ks[w], c, (double)t->kf[w], c, (double)t->ka[w]);
            Outf(Out_Usb, "#CH_PARAM,KP_%c,%.6f\r\n#CH_PARAM,KI_%c,%.5f\r\n#CH_PARAM,KD_%c,%.6f\r\n#CH_PARAM,KSR_%c,%.4f\r\n",
                 c, (double)t->kp[w], c, (double)t->ki[w], c, (double)t->kd[w], c, (double)t->ksr[w]);
        }
        for (uint8_t s = 0U; s < t->nseg; s++) {
            Outf(Out_Usb, "#CH_SEG,%u,%u,%u,%d,%d,%u\r\n", (unsigned)s, (unsigned)t->seg[s].kind, (unsigned)t->seg[s].flags,
                 t->seg[s].a, t->seg[s].b, (unsigned)t->seg[s].ticks);
        }
        Char_Report(Out_Usb);
        Out_Usb("CH_COLS,t_ms,seg,cnt_l,cnt_r,pwm_l,pwm_r,ref,ax,ay,gz,flags\r\n");
        for (uint32_t i = 0U; (i < ch_n) && !usb_fail; i++) {
            const CharSample *s = S((int32_t)i);
            const unsigned seg = s->seg & CHAR_SEG_MASK, fl = (s->seg >> 6) & 3U;
            Outf(Out_Usb, "CH,%lu,%u,%d,%d,%d,%d,%d,%d,%d,%d,%u\r\n", (unsigned long)(i * ch_decim * 2U), seg, s->cnt_l,
                 s->cnt_r, s->pwm_l, s->pwm_r, s->ref, s->ax, s->ay, s->gz, fl);
            sum += seg + (uint16_t)s->cnt_l + (uint16_t)s->cnt_r + (uint16_t)s->pwm_l + (uint16_t)s->pwm_r +
                   (uint16_t)s->ref + (uint16_t)(int16_t)s->ax + (uint16_t)(int16_t)s->ay + (uint16_t)s->gz + fl;
        }
        Outf(Out_Usb, "#CH_END,%lu,%lu\r\n", (unsigned long)ch_n, (unsigned long)sum);
    }
    Out_Usb("#CH_ALL_END\r\n");
    Usb_Flush();
}

void Motor_Char_Sequence(uint8_t tests)
{
    const uint32_t cap = CHAR_LOG_SIZE + (uint32_t)HWT_SPIN_BYTES / (uint32_t)sizeof(CharSample);
    CharSample *buf = (CharSample *)HwTest_BufAcquire(HWT_OWNER_MOTOR_CHAR, cap * (uint32_t)sizeof(CharSample));
    const uint8_t prev_ovr = test_override_isr;
    ch_seq_done = 0U;
    __disable_irq();                                     /* Gắn con trỏ log (ngắt chỉ ghi khi ch_active = 1) */
    ch_active = 0U;
    ch_log   = buf;
    ch_cap   = (buf != NULL) ? cap : 0U;
    ch_total = 0U;
    __enable_irq();
    memset(ch_tests, 0, sizeof(ch_tests));
    sug_sweep_ok = sug_floor_ok = sug_tau_ok = sug_tau_floor = sug_gains_applied = 0U;

    /* Tạm mượn ngắt TIM9 (chạy được cả khi APP_MAZE = 1) và bảo đảm IMU đã khởi tạo để đo gia tốc / chống nhấc */
    test_override_isr = 1U;
    if (imu_ready == 0U) {
        (void)MPU6500_Setup();
    }

    ch_seq_tests = tests;
    for (uint8_t test = 1U; test <= CHAR_N_TESTS; test++) {
        if ((tests & CHAR_RUN(test)) == 0U) continue;   // Bài tắt: bỏ hẳn
        Motor_Stop();
        HAL_Delay(CHAR_PREP_MS);                         // Chuẩn bị (đặt xe, bỏ tay ra)
        if ((test == CHAR_TEST_STEP_FLOOR) && CHAR_AUTO_GAINS && sug_sweep_ok) {
            Char_ApplySweepFF();                         // Motor mới: nạp Ks/Kf vừa đo ở bài 2 trước khi chạy bước trên sàn
        }
        if ((test == CHAR_TEST_PID) && CHAR_AUTO_GAINS && Char_ApplySuggested()) {
            sug_gains_applied = sug_tau_floor ? 1U : 2U;
        }
        Char_RunTest(test);
        // Phân tích ngầm (không in): cập nhật số đo cho hệ số đề xuất của bài sau
        Char_View(&ch_tests[test - 1U]);
        Char_Report(Out_None);
    }
    Motor_Stop();
    test_override_isr = prev_ovr;
    ch_seq_done = 1U;
    Char_DumpAll();
    Char_Detach();
}

void Motor_Char_Poll(void)
{
    static uint32_t rx_seen = 0U;
    if (!ch_seq_done) return;
    if (cdc_rx_count != rx_seen) {                       // Máy tính gửi ký tự bất kỳ: in lại
        rx_seen = cdc_rx_count;
        CharSample *buf = (CharSample *)HwTest_BufPeek(HWT_OWNER_MOTOR_CHAR);
        if (buf == NULL) {                               // Bài khác đã mượn vùng đệm: số cũ bị ghi đè
            ch_seq_done = 0U;
            return;
        }
        ch_log = buf;                                    // Chỉ đọc: ch_active = 0, ngắt không ghi
        Char_DumpAll();
        Char_Detach();
    }
}

#endif /* APP_TEST_MOTOR_CHAR */
