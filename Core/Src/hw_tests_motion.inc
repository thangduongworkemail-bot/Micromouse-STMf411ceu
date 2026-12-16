/**
  ******************************************************************************
  * @file    hw_tests_motion.inc
  * @brief   Bài test chuyển động + Gyro_Spin_Calibrate + bài test cũ (chuyển từ pid.c 11/12/2026)
  ******************************************************************************
  * KHÔNG dịch riêng: pid.c #include file này ở CUỐI (cùng 1 đơn vị dịch) để các bài test dùng được biến / hàm
  * static của pid.c mà không phải lộ chúng ra ngoài. Đuôi .inc: CubeIDE / make không dịch nó như 1 file .c.
  * Công tắc (app_config.h): APP_TEST_MOTION, APP_TEST_GYRO_CAL, APP_OLD_TESTS. Prototype: pid.h. Vùng đệm: hw_tests.h.
  *
  * Móc trong ngắt TIM9 (khai báo trước ở pid.c, rỗng khi nhóm tắt):
  *   St_Rec()            cuối bước điều khiển   (Straight_Test, Curve_Test, Back_Align_Test, Gyro_Wall_Test)
  *   WallScan_Log_ISR()  cuối bước cảm biến     (Wall_Scan_4Cells_Test)
  *   MaxPerf_Hook_ISR()  đầu bước điều khiển    (Max_Accel_Brake_Test tự điều khiển, bỏ vòng ngoài)
  *   SpinRec_ISR()       sau vòng ngoài         (Gyro_Spin_Calibrate)
  * Mỗi móc chỉ ghi khi con trỏ vùng đệm khác NULL + cờ ghi bật + chỉ số < dung lượng. Con trỏ / cờ được gắn và gỡ
  * trong __disable_irq() / __enable_irq() ở luồng chính.
  ******************************************************************************
  */

#if APP_TEST_MOTION
/* ===== GHI DỮ LIỆU CHO Straight_Test (ngắt TIM9, cuối Motor_Speed_Control) ===== */
typedef struct {
    int16_t cnt_l, cnt_r;    // Số đếm từ đầu lần chạy (đã nhân ENC_*_SIGN)
    int16_t pwm_l, pwm_r;    // Duty vừa xuất
    int16_t ref;             // Vận tốc đặt tâm xe sau ramp (mm/s)
    int16_t gz;              // yaw_rate_dps x 10
    int8_t  herr;            // (hướng đích - hướng gyro) / ST_HERR_DEG (0.1 độ), kẹp +-127 (+-12.7 độ)
    int8_t  ax, ay;          // (gia tốc kế thô - mốc đứng yên) / STRAIGHT_IMU_DIV, trục chip, kẹp +-127
    int8_t  wsteer;          // Góc lái thêm theo IR tường bên (tránh tường + cân giữa ô), 0.1 độ, kẹp +-12.7
    uint8_t flags;           // ST_F_*; bit 6-7: đoạn (đi thẳng: 0 trước, 1 chạy, 2 sau; quay tròn: 0 trước, 1 tăng tốc,
                             // 2 đều, 3 giảm tốc / sau; cua: 0 trước, 1 tiếp cận, 2 cung, 3 ra / sau)
} StRec;                     // 18 byte (có 1 byte đệm)
#define ST_F_CEIL  0x01U     // Trần sức động cơ (Straight_SpeedCeiling) đang thấp hơn tốc độ đặt
#define ST_F_SAT   0x02U     // |PWM| một bánh >= PWM_MAX - STRAIGHT_PWM_HEADROOM
#define ST_F_LIFT  0x04U     // Xe bị khóa (nhấc / va chạm)
#define ST_F_RAMP  0x08U     // Ramp tăng tốc đang bị giới hạn theo PWM còn lại (Ramp_AccelLimit < MAX_ACCEL_MMS2)
#define ST_F_DRAMP 0x10U     // Phần lái (chênh 2 bánh) đổi nhanh hơn MAX_ACCEL_MMS2: ramp cắt bớt
#define ST_HERR_DEG 0.1f     // Bước ghi lệch hướng (độ)
HWT_ASSERT_FITS(StRec, 1);
// Vùng đệm chung (hw_tests.c, chủ HWT_OWNER_ST): [st_runs: HWT_ST_META_BYTES][StRec...]. NULL: ngắt không ghi
static StRec   *st_buf = NULL;
static uint32_t st_cap = 0U;                         // Số mẫu StRec của vùng đệm (Curve_Test: 36000 + 38400 B như cũ)
static volatile uint32_t st_n = 0U;
static volatile uint8_t  st_active = 0U, st_seg = 0U, st_full = 0U;
static volatile uint8_t  st_curve = 0U;              // 1: đoạn lấy theo pha cua (St_CurvePhase) thay vì st_seg
static uint8_t St_CurvePhase(void);
static StRec *St_P(uint32_t i) { return &st_buf[i]; }
static uint8_t  st_div = 0U, st_decim = STRAIGHT_LOG_DECIM;
static int32_t  st_c0l = 0, st_c0r = 0;              // enc_pos lúc bắt đầu lần chạy
static int16_t  st_ax0 = 0, st_ay0 = 0;              // Mốc gia tốc kế (thô) lúc đứng yên

static int8_t St_Sat8(float x)
{
    if (x > 127.0f)  return 127;
    if (x < -127.0f) return -127;
    return (int8_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}
static int16_t St_Sat16(float x)
{
    if (x > 32767.0f)  return 32767;
    if (x < -32767.0f) return -32767;
    return (int16_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}
static void St_Rec(void)
{
    if (!st_active || (st_buf == NULL)) return;
    if (++st_div < st_decim) return;
    st_div = 0U;
    if (st_n >= st_cap) {
        st_full = 1U;
        return;
    }
    StRec *s = St_P(st_n);
    const int32_t pl = (pwm_left  >= 0) ? pwm_left  : -pwm_left;
    const int32_t pr = (pwm_right >= 0) ? pwm_right : -pwm_right;
    uint8_t f = (uint8_t)((st_curve ? St_CurvePhase() : st_seg) << 6);
    s->cnt_l = (int16_t)(enc_pos_left  - st_c0l);
    s->cnt_r = (int16_t)(enc_pos_right - st_c0r);
    s->pwm_l = (int16_t)pwm_left;
    s->pwm_r = (int16_t)pwm_right;
    s->ref   = St_Sat16(0.5f * (ref_speed_left + ref_speed_right));
    s->gz    = St_Sat16(yaw_rate_dps * 10.0f);
    s->herr  = St_Sat8((heading_target - Robot_Heading()) / ST_HERR_DEG);
    s->ax    = St_Sat8((float)(imu_raw[0] - st_ax0) / (float)STRAIGHT_IMU_DIV);
    s->ay    = St_Sat8((float)(imu_raw[1] - st_ay0) / (float)STRAIGHT_IMU_DIV);
    s->wsteer = St_Sat8(st_wall_deg * 10.0f);
    if ((motion_mode == MOTION_STRAIGHT) && (straight_vlim < move_speed_mms - 1.0f)) f |= ST_F_CEIL;
    if (((pl > pr) ? pl : pr) >= (PWM_MAX - STRAIGHT_PWM_HEADROOM)) f |= ST_F_SAT;
    if (robot_lifted) f |= ST_F_LIFT;
    if (st_ramp) f |= ST_F_RAMP;
    if (st_dclip) f |= ST_F_DRAMP;
    s->flags = f;
    st_n = st_n + 1U;
}
// 1: Max_Accel_Brake_Test đang điều khiển trực tiếp trong ngắt TIM9
static volatile uint8_t mp_test_active = 0U;
#endif /* APP_TEST_MOTION */

#if APP_TEST_GYRO_CAL
/* ===== GHI DỮ LIỆU CHO Gyro_Spin_Calibrate (ngắt TIM9 ghi 1 mẫu / SPIN_CAL_DECIM chu kỳ khi spin_rec_n < SPIN_CAL_MAX) ===== */
typedef struct {
    float    h;                           // Hướng theo gyro (độ, độ nhạy CŨ)
    float    dd;                          // Quãng đường bánh phải - bánh trái (mm)
    uint16_t ir;                          // IR trước-trái + trước-phải (ADC)
} SpinRec;
HWT_ASSERT_FITS(SpinRec, SPIN_CAL_MAX);
_Static_assert(sizeof(SpinRec) * SPIN_CAL_MAX == HWT_SPIN_BYTES, "HWT_SPIN_BYTES khac spin_rec cu");
static SpinRec *spin_rec = NULL;                      // Vùng đệm chung (chủ HWT_OWNER_GYRO_SPIN), NULL = không ghi
static volatile uint16_t spin_rec_n = SPIN_CAL_MAX;   // = SPIN_CAL_MAX: không ghi
static uint8_t spin_rec_div = 0;
static void SpinRec_ISR(void)
{
    if ((spin_rec != NULL) && spin_rec_n < SPIN_CAL_MAX && ++spin_rec_div >= SPIN_CAL_DECIM) {
        spin_rec_div = 0;
        SpinRec *r = &spin_rec[spin_rec_n];
        r->h  = Robot_Heading();
        r->dd = dist_right_mm - dist_left_mm;
        r->ir = adc_value[0] + adc_value[3];
        spin_rec_n++;
    }
}
#endif /* APP_TEST_GYRO_CAL */

#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
// ===== TEST / DEBUG =====
// In dữ liệu PID để chỉnh hệ số (vẽ bằng Serial Plotter): vận tốc đặt (sau ramp), đo, PWM của trái rồi phải
void print_SpeedPID(){
	snprintf(msg, sizeof(msg), "PID,%.1f,%.1f,%ld,%.1f,%.1f,%ld\r\n",
	         ref_speed_left, speed_left_mms, pwm_left,
	         ref_speed_right, speed_right_mms, pwm_right);
	CDC_Print(msg);
	HAL_Delay(20);
}
// Phân tích 1 bước thử của 1 bánh (right = 0: trái, 1: phải) rồi in 1 dòng kết quả
void PID_Test_Report(const PIDLog_TypeDef *samples, float v_start, float v_end, uint8_t right)
{
    float delta     = v_end - v_start;
    float dir       = (delta >= 0.0f) ? 1.0f : -1.0f;
    float level_90  = v_start + 0.9f * delta;  // Mốc thời gian lên: đi được 90% bước nhảy
    int   t_rise    = -1;                      // ms, -1 = chưa đạt
    int   t_settle  = 0;                       // ms, lần cuối vận tốc còn nằm ngoài ngưỡng ổn định
    float overshoot = 0.0f;                    // mm/s vượt quá đích theo chiều đang đổi
    float track_max = 0.0f;                    // |đặt - đo| lớn nhất, đo độ bám theo ramp
    int   pwm_max   = 0;
    float err_sum   = 0.0f;                    // Sai số trung bình 1/4 cuối bước (đã ổn định)
    int   err_n     = 0;

    for (int i = 0; i < PID_TEST_STAGE_LEN; i++) {
        float ref  = right ? samples[i].ref_r  : samples[i].ref_l;
        float meas = right ? samples[i].meas_r : samples[i].meas_l;
        int   pwm  = right ? samples[i].pwm_r  : samples[i].pwm_l;
        float err  = meas - v_end;

        if (t_rise < 0 && dir * (meas - level_90) >= 0.0f) t_rise = i * 2;
        if (dir * err > overshoot) overshoot = dir * err;
        if (err > PID_SETTLE_BAND || err < -PID_SETTLE_BAND) t_settle = (i + 1) * 2;
        float track = (ref > meas) ? ref - meas : meas - ref;
        if (track > track_max) track_max = track;
        if (pwm < 0) pwm = -pwm;
        if (pwm > pwm_max) pwm_max = pwm;
        if (i >= PID_TEST_STAGE_LEN * 3 / 4) {
            err_sum += err;
            err_n++;
        }
    }

    // "--" = không đạt trong thời gian của bước
    char rise_str[12], settle_str[12];
    if (t_rise >= 0) snprintf(rise_str, sizeof(rise_str), "%d", t_rise);
    else             snprintf(rise_str, sizeof(rise_str), "--");
    if (t_settle < PID_TEST_STAGE_LEN * 2) snprintf(settle_str, sizeof(settle_str), "%d", t_settle);
    else                                   snprintf(settle_str, sizeof(settle_str), "--");
    float overshoot_pct = (delta != 0.0f) ? overshoot * 100.0f / (dir * delta) : 0.0f;

    snprintf(msg, sizeof(msg), "%5.0f->%-5.0f %-4s %9s %9.1f %8s %12.1f %13.1f %7d%s\r\n",
             v_start, v_end, right ? "Phai" : "Trai", rise_str, overshoot_pct, settle_str,
             err_sum / err_n, track_max, pwm_max, (pwm_max >= PWM_MAX) ? " BAO HOA" : "");
    CDC_Print(msg);
}
// CHẠY BÀI TEST PID: đứng yên -> lần lượt các vận tốc trong pid_test_speeds[] (mỗi bước 0.4s) -> dừng.
// Ngắt TIM9 ghi mẫu mỗi 2ms, chạy xong mới phân tích và in báo cáo qua USB
// (in trực tiếp chỉ được ~50 mẫu/s, không thấy được đáp ứng của vòng PID 2ms).
// print_raw = 1: in thêm toàn bộ dữ liệu thô (dòng STEP,...) để vẽ đồ thị.
// Lưu ý: xe chạy tới ~25cm rồi lùi lại một đoạn -> để trên sàn trống hoặc kê bánh lên.
// Muốn thử bước nhảy "thật" (không ramp) thì tạm tăng MAX_ACCEL_MMS2.
HWT_ASSERT_FITS(PIDLog_TypeDef, PID_LOG_SIZE);
HWT_ASSERT_FITS(CurveLog, CURVE_LOG_N);
// Gỡ con trỏ log của bài test cũ (tắt ngắt): ngắt không ghi nữa
static void OldTest_DetachLogs(void)
{
    __disable_irq();
    pid_log_count = PID_LOG_SIZE;
    pid_log = NULL;
    cv_log_n = CURVE_LOG_N;
    cv_log = NULL;
    __enable_irq();
}
void PID_Test(uint8_t print_raw)
{
    if (!motor_hw_ok) {
        CDC_Print("\r\nLOI: chua doi PB0 -> TIM1_CH2N, PA3 -> TIM5_CH4 trong CubeMX. Dong co dang bi khoa.\r\n");
        return;
    }

    // 1. Dừng hẳn rồi chạy lần lượt các bước, ngắt TIM9 tự ghi mẫu
    Motor_SetSpeed(0.0f, 0.0f);
    HAL_Delay(500);
    // Log trong vùng đệm chung (pid_log cũ 12 KB tĩnh): gắn con trỏ + bắt đầu ghi trong tắt ngắt
    PIDLog_TypeDef *buf = (PIDLog_TypeDef *)HwTest_BufAcquire(HWT_OWNER_OLD_PID, (uint32_t)(sizeof(PIDLog_TypeDef) * PID_LOG_SIZE));
    if (buf == NULL) return;
    __disable_irq();
    pid_log = buf;
    pid_log_count = 0;
    __enable_irq();
    for (int k = 0; k < PID_TEST_STAGES; k++) {
        Motor_SetSpeed(pid_test_speeds[k], pid_test_speeds[k]);
        while (pid_log_count < (k + 1) * PID_TEST_STAGE_LEN) {}
    }
    Motor_SetSpeed(0.0f, 0.0f);

    // 2. Chờ máy tính sẵn sàng rồi mới in (dữ liệu vẫn nằm trong RAM):
    //    chạy thử trên sàn không cắm dây -> xe chạy xong đứng phanh chờ, cắm USB + mở terminal là có báo cáo
    CDC_WaitHost();

    // 3. In báo cáo: thông số đang dùng + kết quả từng bước của từng bánh
    CDC_Print("\r\n================ TEST PID VAN TOC ================\r\n");
    snprintf(msg, sizeof(msg), "Trai: Ks=%.0f Kf=%.2f Ka=%.3f Kp=%.2f Ki=%.1f Kd=%.3f | Phai: Ks=%.0f Kf=%.2f Ka=%.3f Kp=%.2f Ki=%.1f Kd=%.3f\r\n",
             pid_speed_left.Ks, pid_speed_left.Kf, pid_speed_left.Ka, pid_speed_left.Kp, pid_speed_left.Ki, pid_speed_left.Kd,
             pid_speed_right.Ks, pid_speed_right.Kf, pid_speed_right.Ka, pid_speed_right.Kp, pid_speed_right.Ki, pid_speed_right.Kd);
    CDC_Print(msg);
    snprintf(msg, sizeof(msg), "Gia toc %.0f mm/s2 | Nguong on dinh +-%.0f mm/s | Moi buoc %d ms\r\n",
             MAX_ACCEL_MMS2, PID_SETTLE_BAND, PID_TEST_STAGE_LEN * 2);
    CDC_Print(msg);
    CDC_Print("Buoc(mm/s)   Banh t_len(ms) Vot_lo(%)  t_od(ms) Sai_so(mm/s) Bam_max(mm/s) PWM_max\r\n");
    float v_start = 0.0f;
    for (int k = 0; k < PID_TEST_STAGES; k++) {
        const PIDLog_TypeDef *stage = &pid_log[k * PID_TEST_STAGE_LEN];
        PID_Test_Report(stage, v_start, pid_test_speeds[k], 0);
        PID_Test_Report(stage, v_start, pid_test_speeds[k], 1);
        v_start = pid_test_speeds[k];
    }
    CDC_Print("t_len: thoi gian dat 90% buoc | Vot_lo: % vuot qua dich | t_od: thoi gian vao nguong on dinh\r\n");
    CDC_Print("Sai_so: sai so TB 0.1s cuoi | Bam_max: lech lon nhat giua dat (ramp) va do | --: khong dat\r\n");

    // 4. Dữ liệu thô
    if (print_raw) {
        CDC_Print("STEP,t_ms,dat_trai,do_trai,pwm_trai,dat_phai,do_phai,pwm_phai\r\n");
        for (int i = 0; i < PID_LOG_SIZE; i++) {
            PIDLog_TypeDef *s = &pid_log[i];
            snprintf(msg, sizeof(msg), "STEP,%d,%d,%d,%d,%d,%d,%d\r\n", i * 2,
                     s->ref_l, s->meas_l, s->pwm_l, s->ref_r, s->meas_r, s->pwm_r);
            CDC_Print(msg);
        }
    }
    CDC_Print("================ HET TEST ================\r\n");
    OldTest_DetachLogs();
    HwTest_BufRelease(HWT_OWNER_OLD_PID);
}
// ĐI HÌNH CHỮ NHẬT: thẳng length -> quay phải 90 -> thẳng width -> quay phải 90 -> ... (4 cạnh, 4 lần quay)
// -> về đúng chỗ và hướng xuất phát. Quãng đường đo bằng encoder, hướng giữ / quay bằng gyro MPU6500.
// Đặt xe trên sàn, bấm reset rồi rút tay: xe đứng yên 1s (IMU chỉnh offset) mới chạy.
// Chạy xong đứng phanh, CHỜ máy tính mở cổng COM rồi in báo cáo (giống PID_Test).
typedef struct {
    uint8_t      turn;                    // 0: đi thẳng, 1: quay
    MotionResult result;
    float        target;                  // mm hoặc độ
    float        done;                    // Quãng đường đi được (mm) / góc đã quay (độ)
    float        head_err;                // Hướng đích - hướng thật lúc xong (độ)
    float        max_err;                 // |Lệch hướng| lớn nhất trong đoạn (độ)
    uint32_t     ms;
} MotionSeg;
#endif /* APP_OLD_TESTS */
#if APP_TEST_MOTION
// Chuỗi in ra cho từng MotionResult
static const char *const motion_result_str[] = { "OK", "dang chay", "HUY: lech huong (sai YAW_SIGN? bi va?)",
                                                 "HUY: qua thoi gian (ket banh?)", "HUY: chua san sang",
                                                 "HUY: xe bi nhac len",
                                                 "DUNG TRUOC TUONG: da can vuong goc, dat lai huong MPU",
                                                 "HUY: dung truoc tuong nhung khong can vuong goc duoc",
                                                 "HUY CUA: phia re co tuong, dung o tam o goc",
                                                 "HUY: lui khong cham tuong sau" };
#endif /* APP_TEST_MOTION */
#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
void Rectangle_Test(float length_mm, float width_mm)
{
    MotionSeg seg[8];
    uint8_t n = 0;

    if (!motor_hw_ok || !imu_ready) {
        CDC_WaitHost();
        CDC_Print("\r\nLOI: dong co bi khoa (CubeMX) hoac IMU chua san sang (MPU6500_Setup) - khong chay duoc\r\n");
        return;
    }

    // 1. Đứng yên 1s rồi lấy vị trí + hướng hiện tại làm gốc
    Motor_SetSpeed(0.0f, 0.0f);
    HAL_Delay(1000);
    Motion_Begin();

    // 2. 4 cạnh, sau mỗi cạnh quay phải 90 độ. Đoạn nào hỏng thì dừng luôn
    for (int k = 0; k < 8; k++) {
        MotionSeg *s = &seg[n++];
        float h0 = Robot_Heading(), d0 = Robot_Distance();
        uint32_t t0 = HAL_GetTick();
        uint8_t ok;
        s->turn = k & 1;
        if (!s->turn) {
            s->target = (k % 4 == 0) ? length_mm : width_mm;
            ok = Move_Straight(s->target, MOVE_SPEED_MMS);
        } else {
            s->target = -90.0f;
            ok = Turn_Right(90.0f);
        }
        s->ms       = HAL_GetTick() - t0;
        s->result   = motion_result;
        s->done     = s->turn ? Robot_Heading() - h0 : Robot_Distance() - d0;
        s->head_err = heading_target - Robot_Heading();
        s->max_err  = motion_max_err;
        if (!ok) break;
    }
    float final_x = odo_x_mm, final_y = odo_y_mm, final_err = heading_target - Robot_Heading();

    // 3. Chờ máy tính rồi in báo cáo
    CDC_WaitHost();
    CDC_Print("\r\n================ TEST HINH CHU NHAT ================\r\n");
    snprintf(msg, sizeof(msg), "Canh %.0f x %.0f mm, quay phai | thang toi da %.0f mm/s, quay toi da %.0f do/s | TRACK_WIDTH %.0f mm\r\n",
             length_mm, width_mm, MOVE_SPEED_MMS, TURN_SPEED_DPS, TRACK_WIDTH_MM);
    CDC_Print(msg);
    CDC_Print("Doan Loai   Dich      Dat_duoc  LechHuongCuoi LechMax/VuotQua t(ms) Ket qua\r\n");
    for (int k = 0; k < n; k++) {
        MotionSeg *s = &seg[k];
        const char *unit = s->turn ? "do" : "mm";
        snprintf(msg, sizeof(msg), "%3d  %-5s %+7.1f%s %+7.1f%s  %+7.2f do   %s %5.2f do %6lu %s\r\n",
                 k + 1, s->turn ? "Quay" : "Thang", s->target, unit, s->done, unit,
                 s->head_err, s->turn ? "vuot" : "lech", s->max_err, (unsigned long)s->ms, motion_result_str[s->result]);
        CDC_Print(msg);
    }
    snprintf(msg, sizeof(msg), "Vi tri cuoi (uoc luong encoder + gyro): x=%+.1f y=%+.1f mm -> cach diem xuat phat %.1f mm\r\n",
             final_x, final_y, sqrtf(final_x * final_x + final_y * final_y));
    CDC_Print(msg);
    snprintf(msg, sizeof(msg), "Huong cuoi lech %+.2f do so voi huong xuat phat\r\n", final_err);
    CDC_Print(msg);
    CDC_Print("Day la uoc luong cua chinh xe (tin encoder + gyro). Do bang thuoc vi tri / goc THAT:\r\n");
    CDC_Print("- canh that ngan/dai deu hon dich -> WHEEL_DIAMETER_L va _R moi = cu x (canh that / canh dich)\r\n");
    CDC_Print("- 4 lan quay that khong du/qua 360 do -> YAW_SCALE moi = cu x (goc that / 360) (xem pid.h)\r\n");
    CDC_Print("================ HET TEST ================\r\n");
}
#endif /* APP_OLD_TESTS */
#if APP_TEST_MOTION   /* hw_tests.h: bài test chuyển động */
// ===== BÀI TEST GHI RAM + IN USB: Straight_Test (bài 6), Curve_Test (bài 7 độ bám, bài 8 cua) - 30/11/2026, pid.h =====
// Mỗi lần chạy: ngắt TIM9 ghi StRec (St_Rec) vào bộ đệm mượn, luồng chính không in gì. Chạy hết: chờ máy tính mở cổng
// COM USB rồi in theo khung #CH_ALL / #CH_BEGIN của motor_char.c, để tools/motor_char_report.py nhận (tự dò cổng) và vẽ.
typedef struct {                          // Bài 8: hình vuông cua nối, mốc + đo bằng tường sau (Curve_Test phần B)
    uint8_t  laps, corners, done, rep;    // Vòng / lần, số cua đã ra khỏi cung, 1 = chạy hết + dừng ở P, lần thứ
    float    side, exit_final, k;         // Cạnh (mm), P cách góc A (mm), hệ số tốc độ cua
    float    ve, vm, t_laps_ms;           // Vận tốc vào / giữa cung, thời gian chạy các vòng
    float    err_max, slip_sum, slip_max; // Lệch hướng lớn nhất khi cua; tổng / lớn nhất (encoder - gyro) mỗi cung
    float    p_along, p_lat, p_herr;      // Xe tưởng lúc dừng ở P: odometry (hệ lúc xuất phát), hướng đích - gyro
    float    a_along, a_lat, a_herr;      // Xe tưởng sau khi lùi về A
    float    irl0, irr0, irf0, irl1, irr1, irf1;   // IR trái / phải / trước ở A trước / sau khi căn
    float    irl_s, irr_s, irf_s;         // IR ở A lúc bắt đầu (trước vòng đầu)
    uint8_t  stop_why;                    // Vòng chạy không hết: 1 không bắt đầu được, 2 không nối được cua, 3 dừng giữa chừng,
                                          // 4 bị khóa (nhấc / va chạm), 5 quá giờ
    uint8_t  stop_res, stop_imu;          // motion_result, imu_state lúc dừng
    float    stop_ir, stop_thr;           // IR phía rẽ + ngưỡng lúc kiểm ở cua cuối cùng
    BackAlignInfo ba0;                    // Căn mốc lúc đầu
} StSquare;
typedef struct {                          // Bài 10: MPU6500 với 1 tường (Gyro_Wall_Test)
    float    rate, spin_ms, move_ms;      // Tốc độ quay đặt (độ/s), thời gian quay, cả lần (ms)
    uint8_t  turns, rep;
    float    bias_res, noise, drift, yaw_change, static_s;   // Đứng yên: offset còn dư, nhiễu, trôi (độ/s), yaw đổi, thời gian
    uint32_t samples;
} StGyroW;
typedef struct {
    uint8_t  test, kind, result, skipped, full, decim;   // decim: 1 mẫu / decim chu kỳ 2 ms
    int8_t   dir;                         // +1 trái (CCW), -1 phải
    float    p;                           // 6: trần (mm/s); 7: gia tốc ngang đặt (mm/s^2, quay tại chỗ 0); 8: hệ số tốc độ cua
    float    v_cmd;                       // 6: trần; 7: vận tốc tâm (quay tại chỗ: vận tốc bánh); 8: trần tiếp cận / ra
    uint32_t first, n, ms;                // Mẫu: vị trí đầu, số mẫu; thời gian (6, 8: chạy; 7: phần đều)
    float    dl, dr, head_err, max_err;   // Quãng đường encoder; lệch hướng lúc dừng / lớn nhất (gyro)
    float    along, lateral;              // Vị trí cuối trong trục lúc xuất phát (encoder + gyro), ngang dương = trái
    int16_t  ax0, ay0;                    // Mốc gia tốc kế (thô) lúc đứng yên
    StSquare sq;                          // 8: hình vuông cua nối
    StGyroW  gw;                          // 10: MPU6500 với 1 tường
    BackAlignInfo ba;                     // 9: kết quả Back_Align (p: gyro giả cộng thêm, v_cmd: mm chạy tới thêm)
} StRun;
typedef struct {                          // Đi thẳng (St_Metrics)
    float vpk, t_vpk, t90, rpk;           // Vận tốc encoder lớn nhất + lúc đạt, lúc tới 90% trần (-1: không tới), ref lớn nhất
    float acc_enc, acc_imu;               // Tăng tốc TB từ lúc chạy tới đỉnh (mm/s^2)
    float vb, db, db_plan, dec_enc, dec_imu;   // Hãm: từ vb, quãng thật / dự tính, giảm tốc TB encoder / gia tốc kế
    float sat_ms, ceil_ms, ramp_ms, herr_max;
    float wall_ms, wall_max;              // Thời gian / góc lớn nhất lái thêm theo IR tường bên
    int32_t pwm_max_l, pwm_max_r;
    uint8_t brake_ok;
} StMetrics;
typedef struct {                          // Quay tròn đều (St_GripStats), trên phần đều (đoạn 2)
    float u, r_g, r_e;                    // Vận tốc tâm (mm/s), tốc độ quay gyro / encoder (rad/s)
    float a_exp, a_raw, a_imu, ratio, ratio_w, R_meas, vib, sat_ms;
    int32_t pwm_l, pwm_r;
    uint8_t ok;
} StGrip;
// Các lần chạy: đầu vùng đệm chung (HWT_ST_META_BYTES, trước đây mảng tĩnh 7.5 KB). NULL khi không mượn
static StRun  *st_runs = NULL;
HWT_ASSERT_FITS(StRun, ST_MAX_RUNS);
_Static_assert(sizeof(StRun) * ST_MAX_RUNS <= HWT_ST_META_BYTES, "HWT_ST_META_BYTES nho hon st_runs");
_Static_assert(HWT_ST_META_BYTES % 4 == 0, "StRec phai bat dau o dia chi chia het cho 4");
HWT_ASSERT_FITS(uint8_t, HWT_ST_META_BYTES + HWT_SPIN_BYTES + HWT_CHAR_BASE_BYTES);   // St_Reset(1)
static uint8_t st_nruns = 0U, st_done = 0U;
// Gỡ con trỏ vùng đệm (tắt ngắt): ngắt không ghi nữa, dữ liệu vẫn nằm trong vùng đệm cho *_Poll
static void St_Detach(void)
{
    __disable_irq();
    st_active = 0U;
    st_buf = NULL;
    st_runs = NULL;
    __enable_irq();
}
static float   st_dist = 0.0f;            // Straight_Test: quãng mỗi lần (mm)
static uint8_t st_cells = 0U;             // Curve_Test: số ô tiếp cận / ra
static float   st_h0 = 0.0f, st_l0 = 0.0f, st_r0 = 0.0f, st_ox0 = 0.0f, st_oy0 = 0.0f;   // Gốc của lần đang chạy

static uint8_t St_CurvePhase(void)        // Đoạn của mẫu khi đang cua: 1 tiếp cận, 2 cung, 3 ra / sau
{
    if (motion_mode != MOTION_CURVE) return 3U;
    if (cv_phase == CV_APPROACH) return 1U;
    if (cv_phase == CV_ARC) return 2U;
    return 3U;
}
// In qua USB: gom ~500 byte rồi gửi kiểu chờ (CDC_WriteWait), máy tính ngừng đọc quá 1 s thì bỏ phần còn lại
static char     st_usb[512];
static uint16_t st_usb_len = 0U;
static uint8_t  st_usb_fail = 0U;
static void St_Flush(void)
{
    if ((st_usb_len > 0U) && !st_usb_fail) {
        if (!CDC_WriteWait((const uint8_t *)st_usb, st_usb_len, 1000U)) st_usb_fail = 1U;
    }
    st_usb_len = 0U;
}
static void St_Out(const char *s)
{
    const uint16_t n = (uint16_t)strlen(s);
    if (st_usb_fail || (n > sizeof(st_usb))) return;
    if (st_usb_len + n > sizeof(st_usb)) St_Flush();
    memcpy(&st_usb[st_usb_len], s, n);
    st_usb_len = (uint16_t)(st_usb_len + n);
}
static void St_Outf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    (void)vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    St_Out(msg);
}
static void St_Beep(uint32_t ms)
{
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_ON);
    HAL_Delay(ms);
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, BUZZER_OFF);
}
static void St_Beeps(uint8_t n)           // n tiếng ngắn 0.1 s
{
    for (uint8_t j = 0U; j < n; j++) { St_Beep(100U); HAL_Delay(100U); }
}
static const StRec *St_S(const StRun *r, uint32_t i) { return St_P(r->first + i); }
static uint8_t St_Seg(const StRun *r, uint32_t i) { return (uint8_t)(St_S(r, i)->flags >> 6); }
// Mẫu [a, b) của đoạn seg (đoạn liên tục trong 1 lần chạy). 0: không có
static uint8_t St_SegRange(const StRun *r, uint8_t seg, uint32_t *a, uint32_t *b)
{
    uint8_t found = 0U;
    for (uint32_t i = 0U; i < r->n; i++) {
        if (St_Seg(r, i) == seg) {
            if (!found) { *a = i; found = 1U; }
            *b = i + 1U;
        }
    }
    return found;
}
static float St_X(const StRun *r, uint32_t i)            // Quãng đường tâm xe (mm) ở mẫu i
{
    const StRec *s = St_S(r, i);
    return 0.5f * ((float)s->cnt_l * MM_PER_COUNT_L + (float)s->cnt_r * MM_PER_COUNT_R);
}
static float St_Vw(const StRun *r, uint32_t i, uint32_t w)   // Vận tốc tâm xe: hiệu quãng đường +-w mẫu
{
    const uint32_t lo = (i >= w) ? i - w : 0U;
    const uint32_t hi = (i + w < r->n) ? i + w : r->n - 1U;
    if (hi <= lo) return 0.0f;
    return (St_X(r, hi) - St_X(r, lo)) / ((float)(hi - lo) * (float)r->decim * CONTROL_DT);
}
static float St_V(const StRun *r, uint32_t i) { return St_Vw(r, i, STRAIGHT_SPEED_WIN); }
#define ST_ACC_K   ((float)STRAIGHT_IMU_DIV / ACCEL_LSB_PER_G * 9806.65f)   // Đơn vị ax, ay đã ghi -> mm/s^2
// Gia tốc kế TB (mm/s^2, vector trên mặt phẳng chip X-Y) từ mẫu a tới b
static void St_ImuVec(const StRun *r, uint32_t a, uint32_t b, float *x, float *y)
{
    float sx = 0.0f, sy = 0.0f;
    *x = *y = 0.0f;
    if (b <= a) return;
    for (uint32_t i = a; i < b; i++) { sx += (float)St_S(r, i)->ax; sy += (float)St_S(r, i)->ay; }
    *x = sx / (float)(b - a) * ST_ACC_K;
    *y = sy / (float)(b - a) * ST_ACC_K;
}
static float St_ImuMean(const StRun *r, uint32_t a, uint32_t b)
{
    float x, y;
    St_ImuVec(r, a, b, &x, &y);
    return sqrtf(x * x + y * y);
}
static uint8_t St_AbortCode(const StRun *r)              // Mã ABORT cho script (như motor_char, thêm 6)
{
    if (r->skipped) return 5U;
    switch ((MotionResult)r->result) {
    case MOTION_OK:      return 0U;
    case MOTION_LIFTED:  return 1U;
    case MOTION_WALL:    return 3U;
    case MOTION_TIMEOUT: return 4U;
    case MOTION_NO_WALL: return 7U;
    default:             return 6U;
    }
}
static const char *St_ResultStr(const StRun *r)
{
    if (r->skipped) return "BO QUA (xe van bi khoa)";
    return motion_result_str[r->result];
}

// ----- Bắt đầu / kết thúc 1 lần chạy (luồng chính) -----
static StRun *St_NewRun(uint8_t test, uint8_t kind, float p, float v_cmd, int8_t dir)
{
    if ((st_runs == NULL) || (st_nruns >= ST_MAX_RUNS)) return NULL;
    StRun *r = &st_runs[st_nruns];
    st_nruns = (uint8_t)(st_nruns + 1U);
    memset(r, 0, sizeof(*r));
    r->test = test;
    r->kind = kind;
    r->p = p;
    r->v_cmd = v_cmd;
    r->dir = dir;
    r->decim = STRAIGHT_LOG_DECIM;
    r->first = st_n;
    return r;
}
// Chờ prep_ms (đặt xe, bỏ tay ra) rồi chờ hết khóa nhấc. 0: vẫn bị khóa (3 tiếng bíp ngắn)
static uint8_t St_WaitPlaced(uint32_t prep_ms)
{
    Motor_Stop();
    HAL_Delay(prep_ms);
    const uint32_t t_w = HAL_GetTick();
    while (robot_lifted && (HAL_GetTick() - t_w < STRAIGHT_TEST_READY_MAX_MS)) { }
    if (robot_lifted) {
        St_Beeps(3U);
        return 0U;
    }
    return 1U;
}
// Chờ che mắt IR trái (như nút của mode_manager) tối đa max_ms, rồi 1.5 s để bỏ tay ra. 1: có che, 0: hết giờ
static uint8_t St_WaitButton(uint32_t max_ms)
{
    const uint32_t t0 = HAL_GetTick();
    uint32_t t_on = 0U;
    uint8_t pressed = 0U;
    Motor_Stop();
    while (HAL_GetTick() - t0 < max_ms) {
        const uint16_t ir = adc_value[1];
        if (!pressed) {
            if (ir > UI_IR_PRESS_RAW) {
                if (t_on == 0U) t_on = HAL_GetTick();
                if (HAL_GetTick() - t_on >= UI_DEBOUNCE_MS) { pressed = 1U; St_Beep(100U); }
            } else {
                t_on = 0U;
            }
        } else if (ir < UI_IR_RELEASE_RAW) {
            HAL_Delay(1500U);
            return 1U;
        }
    }
    return 0U;
}
// Mốc gia tốc kế, còi, bắt đầu ghi (đoạn 0) STRAIGHT_PRE_MS
static void St_Begin(StRun *r)
{
    int32_t sx = 0, sy = 0;
    for (uint8_t j = 0U; j < 25U; j++) { sx += imu_raw[0]; sy += imu_raw[1]; HAL_Delay(2U); }
    r->ax0 = (int16_t)(sx / 25);
    r->ay0 = (int16_t)(sy / 25);
    St_Beep(STRAIGHT_TEST_BEEP_MS);                   // Bắt đầu
    st_h0 = heading_target * DEG2RAD;
    st_l0 = dist_left_mm;
    st_r0 = dist_right_mm;
    st_ox0 = odo_x_mm;
    st_oy0 = odo_y_mm;
    r->first = st_n;
    __disable_irq();
    st_ax0 = r->ax0;
    st_ay0 = r->ay0;
    st_c0l = enc_pos_left;
    st_c0r = enc_pos_right;
    st_seg = 0U;
    st_curve = 0U;
    st_decim = r->decim;
    st_div = (uint8_t)(st_decim - 1U);                // Mẫu đầu ở ngay chu kỳ sau
    st_active = 1U;
    __enable_irq();
    HAL_Delay(STRAIGHT_PRE_MS);
}
// Ghi tiếp STRAIGHT_POST_MS (đoạn post_seg), dừng ghi, lấy quãng đường / hướng / vị trí, còi
static void St_End(StRun *r, uint8_t post_seg)
{
    st_curve = 0U;
    st_seg = post_seg;
    HAL_Delay(STRAIGHT_POST_MS);
    st_active = 0U;
    r->n = st_n - r->first;
    r->full = st_full;
    r->dl = dist_left_mm - st_l0;
    r->dr = dist_right_mm - st_r0;
    r->head_err = heading_target - Robot_Heading();
    const float dx = odo_x_mm - st_ox0, dy = odo_y_mm - st_oy0;
    r->along   =  dx * cosf(st_h0) + dy * sinf(st_h0);
    r->lateral = -dx * sinf(st_h0) + dy * cosf(st_h0);
    St_Beep(STRAIGHT_TEST_BEEP_MS);                   // Hết lần chạy
}

// ===== ĐI THẲNG (bài 6) =====
static void St_Metrics(const StRun *r, StMetrics *m)
{
    const float dts = (float)r->decim * CONTROL_DT;
    uint32_t a = 0U, b = 0U, i_vpk, i_rpk, i_b = 0U, i_s = 0U;
    memset(m, 0, sizeof(*m));
    m->t90 = -1.0f;
    if (!St_SegRange(r, 1U, &a, &b) || (b <= a + 2U)) return;
    i_vpk = i_rpk = a;
    for (uint32_t i = a; i < b; i++) {
        const StRec *s = St_S(r, i);
        const float v = St_V(r, i);
        const int32_t pl = (s->pwm_l >= 0) ? s->pwm_l : -s->pwm_l, pr = (s->pwm_r >= 0) ? s->pwm_r : -s->pwm_r;
        const float he = fabsf((float)s->herr * ST_HERR_DEG);
        if (v > m->vpk) { m->vpk = v; i_vpk = i; }
        if ((float)s->ref > m->rpk) { m->rpk = (float)s->ref; i_rpk = i; }
        if ((m->t90 < 0.0f) && (v >= 0.9f * r->v_cmd)) m->t90 = (float)(i - a) * dts;
        if (s->flags & ST_F_SAT)  m->sat_ms  += dts * 1000.0f;
        if (s->flags & ST_F_CEIL) m->ceil_ms += dts * 1000.0f;
        if (s->flags & ST_F_RAMP) m->ramp_ms += dts * 1000.0f;
        if (pl > m->pwm_max_l) m->pwm_max_l = pl;
        if (pr > m->pwm_max_r) m->pwm_max_r = pr;
        if (he > m->herr_max) m->herr_max = he;
        if (s->wsteer != 0) {
            m->wall_ms += dts * 1000.0f;
            if (fabsf((float)s->wsteer * 0.1f) > m->wall_max) m->wall_max = fabsf((float)s->wsteer * 0.1f);
        }
    }
    m->t_vpk = (float)(i_vpk - a) * dts;
    if (i_vpk > a) {
        m->acc_enc = (m->vpk - St_V(r, a)) / ((float)(i_vpk - a) * dts);
        m->acc_imu = St_ImuMean(r, a, i_vpk);
    }
    // Hãm: từ lúc vận tốc đặt bắt đầu giảm sau đỉnh tới lúc vận tốc encoder < 30 mm/s
    for (uint32_t i = i_rpk; i < r->n; i++) {
        if ((i_b == 0U) && ((float)St_S(r, i)->ref < m->rpk - 30.0f)) i_b = i;
        if ((i_b != 0U) && (St_V(r, i) < 30.0f)) { i_s = i; break; }
    }
    if ((i_b != 0U) && (i_s > i_b)) {
        m->vb = St_V(r, i_b);
        m->db = St_X(r, i_s) - St_X(r, i_b);
        m->db_plan = m->vb * m->vb / (2.0f * MOVE_DECEL_MMS2);
        m->dec_enc = (m->vb - St_V(r, i_s)) / ((float)(i_s - i_b) * dts);
        m->dec_imu = St_ImuMean(r, i_b, i_s);
        m->brake_ok = 1U;
    }
}
static void St_SummaryStraight(const StRun *r, uint8_t k)
{
    StMetrics m;
    const float dc = 0.5f * (r->dl + r->dr);
    St_Metrics(r, &m);
    St_Outf("Lan %u: dich %.0f mm, tran %.0f mm/s -> %s, %lu ms (TB %.0f mm/s)%s\r\n", (unsigned)(k + 1U),
            (double)st_dist, (double)r->v_cmd, St_ResultStr(r), (unsigned long)r->ms,
            (double)((r->ms > 0U) ? fabsf(dc) * 1000.0f / (float)r->ms : 0.0f), r->full ? " | LOG DAY" : "");
    if (r->skipped || (r->n < 3U)) return;
    if (m.t90 >= 0.0f) {
        St_Outf("  Van toc encoder (+-%d mau): dinh %.0f mm/s luc %.2f s | toi 90%% tran luc %.2f s | dat lon nhat %.0f\r\n",
                STRAIGHT_SPEED_WIN, (double)m.vpk, (double)m.t_vpk, (double)m.t90, (double)m.rpk);
    } else {
        St_Outf("  Van toc encoder (+-%d mau): dinh %.0f mm/s luc %.2f s | KHONG toi 90%% tran (%.0f%%) | dat lon nhat %.0f\r\n",
                STRAIGHT_SPEED_WIN, (double)m.vpk, (double)m.t_vpk, (double)(100.0f * m.vpk / r->v_cmd), (double)m.rpk);
    }
    St_Outf("  Tang toc TB tu luc chay toi dinh: encoder %.0f, gia toc ke %.0f mm/s2 (encoder / gia toc ke %.2f)\r\n",
            (double)m.acc_enc, (double)m.acc_imu, (double)((m.acc_imu > 1.0f) ? m.acc_enc / m.acc_imu : 0.0f));
    if (m.brake_ok) {
        St_Outf("  Ham tu %.0f mm/s: quang %.0f mm (du tinh theo MOVE_DECEL %.0f: %.0f mm), TB %.0f mm/s2 | "
                "encoder %.0f, gia toc ke %.0f mm/s2 (ti so %.2f)\r\n", (double)m.vb, (double)m.db,
                (double)MOVE_DECEL_MMS2, (double)m.db_plan, (double)((m.db > 1.0f) ? m.vb * m.vb / (2.0f * m.db) : 0.0f),
                (double)m.dec_enc, (double)m.dec_imu, (double)((m.dec_imu > 1.0f) ? m.dec_enc / m.dec_imu : 0.0f));
    } else {
        St_Out("  Ham: khong tim thay doan ham (lan chay bi dung giua chung?)\r\n");
    }
    St_Outf("  PWM max trai %ld phai %ld / %d | >= PWM_MAX-%d: %.0f ms | tran suc dong co ha: %.0f ms | ramp bi gioi han: %.0f ms\r\n",
            (long)m.pwm_max_l, (long)m.pwm_max_r, PWM_MAX, STRAIGHT_PWM_HEADROOM, (double)m.sat_ms, (double)m.ceil_ms,
            (double)m.ramp_ms);
    St_Outf("  Quang duong encoder: tam %.1f mm (lech dich %+.1f) | trai %.1f | phai %.1f\r\n", (double)dc,
            (double)(dc - st_dist), (double)r->dl, (double)r->dr);
    St_Outf("  Huong (gyro): lech max %.2f do, luc dung %+.2f do | vi tri cuoi: doc %.1f mm, ngang %+.1f mm (duong = trai)\r\n",
            (double)r->max_err, (double)r->head_err, (double)r->along, (double)r->lateral);
    St_Outf("  Lai them theo IR tuong ben (tranh tuong + can giua o): %.0f ms, lon nhat %.1f do%s\r\n", (double)m.wall_ms,
            (double)m.wall_max, (m.wall_ms > 0.0f) ? " -> mat ben thay vat / tuong: xe bi lai lech theo IR" : "");
}
static void St_TableStraight(void)
{
    St_Outf("ST_SUM,=== TEST DI THANG TOC DO CAO: dich %.0f mm, PID Kp %.2f/%.2f Ka %.3f/%.3f, giu huong gyro KP %.0f KD %.2f, "
            "can giua o theo IR: %s ===\r\n", (double)st_dist, (double)pid_speed_left.Kp, (double)pid_speed_right.Kp,
            (double)pid_speed_left.Ka, (double)pid_speed_right.Ka, (double)HEADING_KP, (double)HEADING_KD,
            STRAIGHT_TEST_WALL_CENTER ? "BAT" : "TAT");
    St_Out("ST_SUM,Lan  Tran  Dinh  t90(s)  Ham_mm DuTinh  a_ham  enc/imu_ham  PWMcham_ms  Huong_max  Ngang  Ket_qua\r\n");
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        StMetrics m;
        if (r->test != 6U) continue;
        St_Metrics(r, &m);
        St_Outf("ST_SUM,%3u %5.0f %5.0f %7.2f %7.0f %6.0f %6.0f %8.2f %10.0f %10.2f %+6.1f  %s\r\n", (unsigned)(k + 1U),
                (double)r->v_cmd, (double)m.vpk, (double)m.t90, (double)m.db, (double)m.db_plan,
                (double)((m.db > 1.0f) ? m.vb * m.vb / (2.0f * m.db) : 0.0f),
                (double)((m.dec_imu > 1.0f) ? m.dec_enc / m.dec_imu : 0.0f), (double)m.sat_ms, (double)r->max_err,
                (double)r->lateral, St_ResultStr(r));
    }
    St_Out("ST_SUM,enc/imu ~1: banh khong truot (+-10% do nhieu, xe chuc dau khi ham). > 1.15 luc ham: banh truot,\r\n");
    St_Out("ST_SUM,quang ham dai hon du tinh: giam MOVE_DECEL_MMS2. Dinh < tran va PWMcham lau: het suc dong co / pin yeu\r\n");
    St_Out("ST_SUM,XE THAT DI LECH: Huong_max (gyro) nho + Ngang nho ma xe that lech nhieu -> gyro bao sai (offset, YAW_SIGN,\r\n");
    St_Out("ST_SUM,  chip nghieng) hoac luc Motion_Begin xe da dat lech. Huong_max lon -> giu huong khong theo kip (xem do thi)\r\n");
}

// ===== ĐỘ BÁM: QUAY TRÒN ĐỀU (bài 7) =====
// Vị trí gia tốc kế: quay tại chỗ (tâm xe đứng yên) đo được A_s = -r_s^2 x (vị trí chip so với tâm trục, trong trục chip).
// Lúc quay tròn đều: a_chip = a_tâm + (r^2 / r_s^2) A_s -> a_tâm = A - r^2 C, C = TB(A_s / r_s^2) (mm). |C| = chip cách tâm
// trục bao nhiêu mm. Không có lần quay tại chỗ: C = 0 (sai số ~ r^2 x khoảng cách chip)
static uint8_t St_SpinCal(float *cx, float *cy)
{
    uint8_t n = 0U;
    *cx = *cy = 0.0f;
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        uint32_t a = 0U, b = 0U;
        float x, y, rg = 0.0f;
        if ((r->test != 7U) || (r->kind != 0U) || r->skipped || !St_SegRange(r, 2U, &a, &b) || (b < a + 10U)) continue;
        for (uint32_t i = a; i < b; i++) rg += (float)St_S(r, i)->gz;
        rg = rg / (float)(b - a) * 0.1f * DEG2RAD;
        if (fabsf(rg) < 1.0f) continue;
        St_ImuVec(r, a, b, &x, &y);
        *cx += x / (rg * rg);
        *cy += y / (rg * rg);
        n++;
    }
    if (n > 0U) { *cx /= (float)n; *cy /= (float)n; }
    return n;
}
static void St_GripStats(const StRun *r, StGrip *g)
{
    const float dts = (float)r->decim * CONTROL_DT;
    uint32_t a = 0U, b = 0U;
    float cx, cy, x, y, sx2 = 0.0f, sy2 = 0.0f, rg = 0.0f;
    memset(g, 0, sizeof(*g));
    for (uint32_t i = 0U; i < r->n; i++) {
        const StRec *s = St_S(r, i);
        const int32_t pl = (s->pwm_l >= 0) ? s->pwm_l : -s->pwm_l, pr = (s->pwm_r >= 0) ? s->pwm_r : -s->pwm_r;
        if (pl > g->pwm_l) g->pwm_l = pl;
        if (pr > g->pwm_r) g->pwm_r = pr;
        if (s->flags & ST_F_SAT) g->sat_ms += dts * 1000.0f;
    }
    if (!St_SegRange(r, 2U, &a, &b) || (b < a + 10U)) return;
    const float T = (float)(b - 1U - a) * dts;
    const float vl = (float)(St_S(r, b - 1U)->cnt_l - St_S(r, a)->cnt_l) * MM_PER_COUNT_L / T;
    const float vr = (float)(St_S(r, b - 1U)->cnt_r - St_S(r, a)->cnt_r) * MM_PER_COUNT_R / T;
    for (uint32_t i = a; i < b; i++) rg += (float)St_S(r, i)->gz;
    g->u   = 0.5f * (vl + vr);
    g->r_e = (vr - vl) / TRACK_WIDTH_MM;
    g->r_g = rg / (float)(b - a) * 0.1f * DEG2RAD;
    St_ImuVec(r, a, b, &x, &y);
    for (uint32_t i = a; i < b; i++) {
        const float dx = (float)St_S(r, i)->ax * ST_ACC_K - x, dy = (float)St_S(r, i)->ay * ST_ACC_K - y;
        sx2 += dx * dx;
        sy2 += dy * dy;
    }
    g->vib = sqrtf((sx2 + sy2) / (float)(b - a));
    g->a_raw = sqrtf(x * x + y * y);
    (void)St_SpinCal(&cx, &cy);
    x -= g->r_g * g->r_g * cx;
    y -= g->r_g * g->r_g * cy;
    g->a_imu = sqrtf(x * x + y * y);
    g->a_exp = fabsf(g->u * g->r_g);
    g->ratio = (g->a_exp > 1.0f) ? g->a_imu / g->a_exp : 0.0f;
    g->ratio_w = (fabsf(g->r_e) > 0.01f) ? g->r_g / g->r_e : 0.0f;
    g->R_meas = (fabsf(g->r_g) > 0.01f) ? fabsf(g->u / g->r_g) : 0.0f;
    g->ok = 1U;
}
static void St_SummaryGrip(const StRun *r, uint8_t k)
{
    StGrip g;
    float cx, cy;
    St_GripStats(r, &g);
    if (r->kind == 0U) {
        St_Outf("Lan %u: QUAY TAI CHO %s, banh %.0f mm/s (%.0f do/s) -> %s, phan deu %lu ms%s\r\n", (unsigned)(k + 1U),
                (r->dir > 0) ? "TRAI" : "PHAI", (double)r->v_cmd,
                (double)(r->v_cmd / (0.5f * TRACK_WIDTH_MM) * RAD2DEG), St_ResultStr(r), (unsigned long)r->ms,
                r->full ? " | LOG DAY" : "");
        if (!g.ok) return;
        St_Outf("  Gyro %.0f do/s, encoder %.0f do/s (gyro / encoder %.3f) | gia toc ke %.0f mm/s2 -> chip cach tam truc %.1f mm\r\n",
                (double)(g.r_g * RAD2DEG), (double)(g.r_e * RAD2DEG), (double)g.ratio_w, (double)g.a_raw,
                (double)((fabsf(g.r_g) > 0.1f) ? g.a_raw / (g.r_g * g.r_g) : 0.0f));
        if (St_SpinCal(&cx, &cy) > 0U) {
            St_Outf("  Hieu chinh (TB cac lan quay tai cho): C = (%.1f, %.1f) mm trong truc chip\r\n", (double)cx, (double)cy);
        }
        return;
    }
    St_Outf("Lan %u: VONG TRON %s R %.0f mm, gia toc ngang dat %.0f mm/s2 (%.2f g), v %.0f mm/s -> %s, phan deu %lu ms%s\r\n",
            (unsigned)(k + 1U), (r->dir > 0) ? "TRAI" : "PHAI", (double)CURVE_TEST_GRIP_R_MM, (double)r->p,
            (double)(r->p / 9806.65f), (double)r->v_cmd, St_ResultStr(r), (unsigned long)r->ms, r->full ? " | LOG DAY" : "");
    if (!g.ok) return;
    St_Outf("  Phan deu: v tam %.0f mm/s, gyro %.0f do/s, encoder %.0f do/s (gyro / encoder %.3f), ban kinh theo gyro %.1f mm\r\n",
            (double)g.u, (double)(g.r_g * RAD2DEG), (double)(g.r_e * RAD2DEG), (double)g.ratio_w, (double)g.R_meas);
    St_Outf("  Gia toc huong tam: tinh (v x gyro) %.0f, gia toc ke %.0f (chua tru vi tri chip %.0f) mm/s2 -> ti so %.2f | "
            "rung %.0f mm/s2\r\n", (double)g.a_exp, (double)g.a_imu, (double)g.a_raw, (double)g.ratio, (double)g.vib);
    St_Outf("  PWM max trai %ld phai %ld / %d | >= PWM_MAX-%d: %.0f ms\r\n", (long)g.pwm_l, (long)g.pwm_r, PWM_MAX,
            STRAIGHT_PWM_HEADROOM, (double)g.sat_ms);
}
static void St_TableGrip(void)
{
    float cx, cy, ratio_w0 = 0.0f, a_ok = 0.0f, a_max = 0.0f;
    uint8_t n_cal = St_SpinCal(&cx, &cy), n_circ = 0U, n_slip = 0U;
    St_Outf("ST_SUM,=== DO BAM: VONG TRON DEU R %.0f mm (tam xe), gia toc ke cach tam truc %.1f mm (%u lan quay tai cho) ===\r\n",
            (double)CURVE_TEST_GRIP_R_MM, (double)sqrtf(cx * cx + cy * cy), (unsigned)n_cal);
    St_Out("ST_SUM,Lan  a_dat  v_tam  a_tinh  a_imu  imu/tinh  gyro/enc  R_gyro  rung  PWMmax  Ket_qua\r\n");
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        StGrip g;
        if ((r->test != 7U) || (r->kind != 1U)) continue;
        St_GripStats(r, &g);
        if (!g.ok) {
            St_Outf("ST_SUM,%3u %6.0f    --  khong co phan deu  %s\r\n", (unsigned)(k + 1U), (double)r->p, St_ResultStr(r));
            continue;
        }
        if (n_circ == 0U) ratio_w0 = g.ratio_w;
        n_circ++;
        const uint8_t slip_lat = (g.ratio < 0.85f);
        const uint8_t slip_lon = (fabsf(g.ratio_w - ratio_w0) > 0.05f);
        if (!slip_lat && !slip_lon && (r->result == (uint8_t)MOTION_OK) && (g.a_exp > a_ok)) a_ok = g.a_exp;
        if (slip_lat || slip_lon) n_slip++;
        if (g.a_imu > a_max) a_max = g.a_imu;
        St_Outf("ST_SUM,%3u %6.0f %6.0f %7.0f %6.0f %8.2f %9.3f %7.1f %5.0f %7ld  %s%s%s\r\n", (unsigned)(k + 1U), (double)r->p,
                (double)g.u, (double)g.a_exp, (double)g.a_imu, (double)g.ratio, (double)g.ratio_w, (double)g.R_meas,
                (double)g.vib, (long)((g.pwm_l > g.pwm_r) ? g.pwm_l : g.pwm_r), St_ResultStr(r),
                slip_lat ? " TRUOT NGANG" : "", slip_lon ? " TRUOT DOC" : "");
    }
    St_Out("ST_SUM,imu/tinh ~1: banh bam (sai so vai % do xe nghieng, gia toc ke nghieng). < 0.85: xe truot ngang (gia toc ke\r\n");
    St_Out("ST_SUM,  khong tang theo v x gyro nua). gyro/enc doi > 5% so voi lan dau: banh truot doc (hoac TRACK_WIDTH sai)\r\n");
    if (n_circ > 0U) {
        St_Outf("ST_SUM,Gia toc ngang lon nhat gia toc ke do duoc: %.0f mm/s2 (%.2f g). Bam tot toi %.0f mm/s2 (%.2f g)%s\r\n",
                (double)a_max, (double)(a_max / 9806.65f), (double)a_ok, (double)(a_ok / 9806.65f),
                (n_slip == 0U) ? ": CHUA cham gioi han bam o cac muc da chay" : "");
        St_Outf("ST_SUM,-> CURVE_A_LAT_MAX_MMS2 (dang %.0f) nen <= 0.7 x %.0f = %.0f\r\n", (double)CURVE_A_LAT_MAX_MMS2,
                (double)a_ok, (double)(0.7f * a_ok));
    }
}
// Tăng / giảm vận tốc tâm từ v0 tới v1 theo CURVE_TEST_RAMP_MMS2, 2 bánh = v x kl, v x kr (giữ đúng bán kính). 0: bị nhấc
static uint8_t St_Ramp(float kl, float kr, float v0, float v1)
{
    const uint32_t t0 = HAL_GetTick();
    float v = v0;
    while (v != v1) {
        const float t = (float)(HAL_GetTick() - t0) * 0.001f;
        v = (v1 > v0) ? fminf(v0 + CURVE_TEST_RAMP_MMS2 * t, v1) : fmaxf(v0 - CURVE_TEST_RAMP_MMS2 * t, v1);
        if (robot_lifted) return 0U;
        Motor_SetSpeed(kl * v, kr * v);
    }
    return 1U;
}
// 1 lần quay tròn đều: tăng tốc (đoạn 1), 150 ms ổn định, phần đều đủ 360 độ gyro (đoạn 2), giảm tốc + dừng (đoạn 3)
static void St_Circle(StRun *r, float kl, float kr, float v)
{
    uint8_t ok;
    St_Begin(r);
    st_seg = 1U;
    ok = St_Ramp(kl, kr, 0.0f, v);
    if (ok) {
        HAL_Delay(150U);
        const float h_s = Robot_Heading();
        const uint32_t t_s = HAL_GetTick();
        st_seg = 2U;
        while ((fabsf(Robot_Heading() - h_s) < 360.0f) && (HAL_GetTick() - t_s < CURVE_TEST_GRIP_MAX_MS) && !robot_lifted) { }
        r->ms = HAL_GetTick() - t_s;
        r->result = (uint8_t)((fabsf(Robot_Heading() - h_s) >= 360.0f) ? MOTION_OK : MOTION_TIMEOUT);
        st_seg = 3U;
        ok = St_Ramp(kl, kr, v, 0.0f);
    }
    Motor_SetSpeed(0.0f, 0.0f);
    const uint32_t t_w = HAL_GetTick();
    while ((fabsf(speed_left_mms) > 20.0f || fabsf(speed_right_mms) > 20.0f) && (HAL_GetTick() - t_w < 1000U)) { }
    if (!ok || robot_lifted) r->result = (uint8_t)MOTION_LIFTED;
    St_End(r, 3U);
}

// ===== CUA CONG: HÌNH VUÔNG NỐI TIẾP, ĐO BẰNG TƯỜNG SAU (bài 8, Curve_Test phần B) =====
// Odometry tại điểm (hệ lúc St_Begin: doc = theo hướng xuất phát, ngang dương = trái)
static void St_PoseNow(float *along, float *lat)
{
    const float dx = odo_x_mm - st_ox0, dy = odo_y_mm - st_oy0;
    *along =  dx * cosf(st_h0) + dy * sinf(st_h0);
    *lat   = -dx * sinf(st_h0) + dy * cosf(st_h0);
}
static void St_IrAvg(float *l, float *r, float *f)       // TB 100 ms IR đã lọc: trái, phải, mắt trước gần hơn
{
    float sl = 0.0f, sr = 0.0f, sf = 0.0f;
    for (uint8_t j = 0U; j < 50U; j++) {
        sl += IR_L_Filt();
        sr += IR_R_Filt();
        sf += fmaxf(IR_FL_Filt(), IR_FR_Filt());
        HAL_Delay(2U);
    }
    *l = sl / 50.0f;
    *r = sr / 50.0f;
    *f = sf / 50.0f;
}
// Vòng không chạy hết: ghi lý do (cua thứ c đang chạy), phanh, 0
static uint8_t St_SquareStop(StSquare *q, uint8_t why, uint16_t c)
{
    q->stop_why  = why;
    q->stop_res  = (uint8_t)motion_result;
    q->stop_imu  = imu_state;
    q->stop_ir   = cv_check_ir;
    q->stop_thr  = cv_check_thr;
    q->corners   = (uint8_t)((c > 0U) ? c - 1U : 0U);
    if (!robot_lifted) Motor_SetSpeed(0.0f, 0.0f);
    return 0U;
}
// Chạy liên tục `laps` vòng hình vuông cạnh S (góc ở tâm ô, A = 1 góc) bằng cua nối (Move_Straight_ChainTurn), không
// dừng ở góc nào; ra khỏi cua cuối thì đi thẳng exit_final rồi dừng (điểm P trên cạnh đầu). 1: chạy hết + dừng
static uint8_t St_SquareLaps(StRun *r, int8_t d, float S, uint8_t laps)
{
    StSquare *q = &r->sq;
    const uint16_t n = (uint16_t)(4U * laps);
    const float ve = Smooth_Turn_Speed();                  // Vận tốc vào cua (theo hệ số tốc độ đang đặt)
    const float need = cv_D_auto + ve * ve / (2.0f * MOVE_DECEL_MMS2) + 10.0f;
    const uint32_t t0 = HAL_GetTick(), t_max = 15000U + (uint32_t)n * 3000U;
    uint16_t c;
    uint8_t ex;
    q->exit_final = (need <= 0.5f * S) ? 0.5f * S : S;
    q->ve = ve;
    if (n == 0U || !Move_Straight_Begin(2.0f * S, r->v_cmd)) return St_SquareStop(q, 1U, 0U);
    ex = Motion_CurveExits();
    if (!Move_Straight_ChainTurn(d, S, (n == 1U) ? q->exit_final : S)) return St_SquareStop(q, 2U, 1U);
    q->vm = cv_v_turn;
    c = 1U;
    while (HAL_GetTick() - t0 < t_max) {
        if (robot_lifted) return St_SquareStop(q, 4U, c);
        if (Motion_CurveExits() != ex) {                    // Vừa ra khỏi cung thứ c, đang thẳng trên cạnh mới
            ex = Motion_CurveExits();
            q->corners = (uint8_t)c;
            if (cv_err_max > q->err_max) q->err_max = cv_err_max;
            q->slip_sum += cv_slip;
            if (fabsf(cv_slip) > q->slip_max) q->slip_max = fabsf(cv_slip);
            if (c >= n) break;                              // Cua cuối: đoạn thẳng tới P đang chạy
            if (!Move_Straight_ChainTurn(d, S, (c + 1U == n) ? q->exit_final : S)) {
                return St_SquareStop(q, 2U, (uint16_t)(c + 1U));   // Không nối kịp (quá nhanh / đã qua đầu cung)
            }
            c++;
        } else if (Motion_Status() != MOTION_STATUS_RUNNING) {
            return St_SquareStop(q, robot_lifted ? 4U : 3U, c);    // Dừng giữa chừng (tường trước / hủy cua / lỗi)
        }
    }
    while ((Motion_Status() == MOTION_STATUS_RUNNING) && (HAL_GetTick() - t0 < t_max)) { }
    if (Motion_Status() == MOTION_STATUS_RUNNING) return St_SquareStop(q, 5U, c);
    if (robot_lifted) return St_SquareStop(q, 4U, c);
    q->t_laps_ms = (float)(HAL_GetTick() - t0);
    return (uint8_t)((q->corners == n) &&
                     ((Motion_Status() == MOTION_STATUS_DONE) || (Motion_Status() == MOTION_STATUS_WALL)));
}
static void St_FalseContact(const BackAlignInfo *b)       // Dòng báo chạm giả (nếu có)
{
    if (b->false_contacts > 0U) {
        St_Outf("  CHAM GIA %u lan (ep ma 2 banh van lui > %.0f mm: chua toi tuong) -> lui tiep tim tuong\r\n",
                (unsigned)b->false_contacts, (double)BACK_FALSE_MM);
    }
}
static void St_SummaryCurve(const StRun *r, uint8_t k)
{
    const StSquare *q = &r->sq;
    const BackAlignInfo *b = &r->ba;
    const uint16_t n = (uint16_t)(4U * q->laps);
    St_Outf("Lan %u: HINH VUONG %s lan %u, canh %.0f mm, %u vong (%u cua noi), he so toc do %.2f -> %s, %lu ms%s\r\n",
            (unsigned)(k + 1U), (r->dir > 0) ? "TRAI" : "PHAI", (unsigned)q->rep, (double)q->side, (unsigned)q->laps,
            (unsigned)n, (double)q->k, St_ResultStr(r), (unsigned long)r->ms, r->full ? " | LOG DAY" : "");
    if (r->skipped) return;
    if (q->rep <= 1U) {
        St_Outf("  Moc (tien %.0f mm, lui cham tuong): %s, gyro lech %+.2f do\r\n", (double)CURVE_TEST_SQ_PRE_MM,
                q->ba0.contact ? ((q->ba0.result == BACK_ALIGN_OK) ? "OK" : "cham nhung chua xong") : "KHONG cham tuong",
                (double)q->ba0.gyro_err_deg);
    } else {
        St_Out("  Moc: lan lui cham tuong cuoi lan truoc\r\n");
    }
    St_Outf("  Chay: %u/%u cua, %.1f s (%.2f s/vong) | vao cung %.0f, giua cung %.0f mm/s | lech huong max khi cua %.2f do\r\n",
            (unsigned)q->corners, (unsigned)n, (double)(q->t_laps_ms * 0.001f),
            (double)((q->laps > 0U) ? q->t_laps_ms * 0.001f / (float)q->laps : 0.0f), (double)q->ve, (double)q->vm,
            (double)q->err_max);
    St_Outf("  Encoder - gyro moi cung: TB %+.2f, lon nhat %.2f do (truot, TRACK_WIDTH_MM, YAW_SCALE)\r\n",
            (double)((q->corners > 0U) ? q->slip_sum / (float)q->corners : 0.0f), (double)q->slip_max);
    St_Outf("  IR o A luc dau: trai %.0f phai %.0f truoc %.0f (mep than - vach trai %.0f phai %.0f mm, co tuong ben khi "
            "<= %.0f mm) | kiem tuong phia re khi cua: %s\r\n",
            (double)q->irl_s, (double)q->irr_s, (double)q->irf_s, (double)IR_R_RawToMM((uint16_t)q->irl_s),
            (double)IR_R_RawToMM((uint16_t)q->irr_s), (double)WALL_SIDE_PRESENT_MM, CURVE_TEST_SIDE_CHECK ? "BAT" : "TAT");
    if (!q->done) {
        static const char *const why[] = { "?", "khong bat dau duoc doan thang", "khong noi duoc cua (qua nhanh / da qua dau cung)",
                                           "dung giua chung", "xe bi khoa", "qua gio" };
        St_Outf("  DUNG o cua thu %u/%u: %s | ket qua chuyen dong: %s%s\r\n", (unsigned)(q->corners + 1U), (unsigned)n,
                why[(q->stop_why <= 5U) ? q->stop_why : 0U], motion_result_str[q->stop_res],
                (q->stop_imu == IMU_STATE_CRASHED) ? " | IMU: VA CHAM" : (q->stop_imu == IMU_STATE_PICKED_UP) ? " | IMU: BI NHAC / NGHIENG" : "");
        St_Outf("  Mat phia re luc kiem o cua do: mep than - vach %.0f mm (co tuong khi <= %.0f)%s\r\n",
                (double)q->stop_ir, (double)q->stop_thr,
                (q->stop_res == (uint8_t)MOTION_CURVE_BLOCKED) ? " -> xe tuong co tuong phia re nen huy cua" : "");
        return;
    }
    St_Outf("  XE TUONG (odometry + gyro): dung o P doc %.1f ngang %+.1f mm (dich %.0f / 0), huong lech %+.2f do\r\n",
            (double)q->p_along, (double)q->p_lat, (double)q->exit_final, (double)q->p_herr);
    St_Outf("                              lui ve A: doc %+.1f ngang %+.1f mm (dich 0 / 0), huong lech %+.2f do | IR trai %.0f phai %.0f truoc %.0f\r\n",
            (double)q->a_along, (double)q->a_lat, (double)q->a_herr, (double)q->irl0, (double)q->irr0, (double)q->irf0);
    if (!b->contact) {
        St_Out("  LUI CHAM TUONG: KHONG cham (xe lech qua xa / khong co tuong)\r\n");
        return;
    }
    St_Outf("  THAT (lui cham tuong sau %u cua): gyro sai %+.2f do (%+.3f do/cua), vi tri doc sai %+.1f mm, than xoay khi ep %+.2f do -> %s\r\n",
            (unsigned)q->corners, (double)b->gyro_err_deg, (double)((q->corners > 0U) ? b->gyro_err_deg / (float)q->corners : 0.0f),
            (double)b->pos_err_mm, (double)b->push_rot_deg, b->snapped ? "da dat lai huong" : "KHONG dat lai (qua BACK_MAX_ROT_DEG)");
    St_FalseContact(b);
    St_Outf("  Sau can: IR trai %.0f phai %.0f truoc %.0f | offset gyro %.3f -> %.3f do/s\r\n", (double)q->irl1, (double)q->irr1,
            (double)q->irf1, (double)b->bias_old_dps, (double)b->bias_new_dps);
}
static void St_TableCurve(void)
{
    float sg[2] = { 0.0f, 0.0f }, sg2[2] = { 0.0f, 0.0f }, sp[2] = { 0.0f, 0.0f }, sp2[2] = { 0.0f, 0.0f }, mg[2] = { 0.0f, 0.0f }, mp[2] = { 0.0f, 0.0f };
    uint8_t n[2] = { 0U, 0U }, laps = CURVE_TEST_SQ_LAPS;
    St_Outf("ST_SUM,=== CUA CONG: HINH VUONG CUA NOI, moi lan %u vong -> ve A -> lui cham tuong do sai so that + can lai ===\r\n",
            (unsigned)CURVE_TEST_SQ_LAPS);
    St_Out("ST_SUM,Chieu Lan  Cua    s/vong Huong_max enc-gyroTB | TUONG o A: doc  ngang  huong | THAT: gyro_sai doc_sai xoay_ep | Ket_qua\r\n");
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        const StSquare *q = &r->sq;
        const BackAlignInfo *b = &r->ba;
        if (r->test != 8U) continue;
        const uint8_t bad = (uint8_t)(fabsf(b->push_rot_deg) > ST_BAD_ROT_DEG);
        St_Outf("ST_SUM,%-5s %2u %3u/%-3u %6.2f %9.2f %+10.2f | %+13.1f %+6.1f %+6.2f | %+9.2f %+7.1f %+7.2f | %s%s\r\n",
                (r->dir > 0) ? "TRAI" : "PHAI", (unsigned)q->rep, (unsigned)q->corners, (unsigned)(4U * q->laps),
                (double)((q->laps > 0U) ? q->t_laps_ms * 0.001f / (float)q->laps : 0.0f), (double)q->err_max,
                (double)((q->corners > 0U) ? q->slip_sum / (float)q->corners : 0.0f), (double)q->a_along, (double)q->a_lat,
                (double)q->a_herr, (double)b->gyro_err_deg, (double)b->pos_err_mm, (double)b->push_rot_deg, St_ResultStr(r),
                bad ? " | CAN NGHI LOI (loai)" : "");
        if (q->done && b->contact && (b->result == BACK_ALIGN_OK) && !bad) {
            const uint8_t w = (r->dir > 0) ? 0U : 1U;
            laps = q->laps;
            sg[w] += b->gyro_err_deg;
            sg2[w] += b->gyro_err_deg * b->gyro_err_deg;
            sp[w] += b->pos_err_mm;
            sp2[w] += b->pos_err_mm * b->pos_err_mm;
            n[w]++;
        }
    }
    St_Out("ST_SUM,TUONG: xe tu tin (odometry + gyro). THAT: lui cham tuong do duoc. gyro_sai = huong gyro - phap tuyen tuong\r\n");
    St_Outf("ST_SUM,CAN NGHI LOI: than xoay > %.1f do khi ep (gyro da do la chinh xac -> luc ep vat xe lech), khong tinh vao TB\r\n",
            (double)ST_BAD_ROT_DEG);
    St_Out("ST_SUM,  (sai so huong cua lan do), doc_sai = vi tri doc that so voi tam o A (lech ngang: khong do duoc)\r\n");
    for (uint8_t w = 0U; w < 2U; w++) {
        if (n[w] == 0U) continue;
        mg[w] = sg[w] / (float)n[w];
        mp[w] = sp[w] / (float)n[w];
        St_Outf("ST_SUM,%s: %u lan, gyro_sai TB %+.2f (lech chuan %.2f) do / %u vong = %+.3f do/cua | doc_sai TB %+.1f "
                "(lech chuan %.1f) mm\r\n", (w == 0U) ? "TRAI" : "PHAI", (unsigned)n[w], (double)mg[w],
                (double)sqrtf(fmaxf(sg2[w] / (float)n[w] - mg[w] * mg[w], 0.0f)), (unsigned)laps,
                (double)(mg[w] / (4.0f * (float)laps)), (double)mp[w],
                (double)sqrtf(fmaxf(sp2[w] / (float)n[w] - mp[w] * mp[w], 0.0f)));
    }
    if ((n[0] > 0U) && (n[1] > 0U)) {
        const float eps = (mg[1] - mg[0]) / (720.0f * (float)laps);    // Gyro báo thiếu eps: mỗi vòng trái lệch -360 eps
        St_Outf("ST_SUM,Do nhay gyro (trai / phai nguoc dau): sai %+.2f %% -> YAW_SCALE goi y = %.5f / (1 - (%+.5f)) = %.5f\r\n",
                (double)(100.0f * eps), (double)yaw_scale, (double)eps, (double)(yaw_scale / (1.0f - eps)));
        St_Outf("ST_SUM,Troi huong chung 2 chieu: %+.2f do / %u vong (offset gyro troi / duoi xe khong vuong)\r\n",
                (double)(0.5f * (mg[0] + mg[1])), (unsigned)laps);
        St_Out("ST_SUM,Sau khi chep YAW_SCALE moi vao pid.h: tang CURVE_TEST_SQ_LAPS (vd 5) de do sai so don nhieu vong\r\n");
    } else {
        St_Out("ST_SUM,Can ca 2 chieu co it nhat 1 lan chay het + lui cham tuong duoc moi tach duoc sai do nhay gyro\r\n");
    }
}

// ===== LÙI CHẠM TƯỜNG SAU (bài 9, Back_Align_Test) =====
static void St_SummaryBack(const StRun *r, uint8_t k)
{
    const BackAlignInfo *b = &r->ba;
    St_Outf("Lan %u: LUI CHAM TUONG SAU%s -> %s, %lu ms%s\r\n", (unsigned)(k + 1U),
            (r->kind == 1U) ? " (gia lech gyro)" : (r->kind == 2U) ? " (gia lech vi tri)" : "",
            (b->result == BACK_ALIGN_OK) ? "OK" : St_ResultStr(r), (unsigned long)r->ms, r->full ? " | LOG DAY" : "");
    if (r->skipped) return;
    if (r->kind == 1U) St_Outf("  Gia: cong %+.1f do vao gyro (xe se lech that %+.1f do so voi tuong)\r\n", (double)r->p, (double)-r->p);
    if (r->kind == 2U) St_Outf("  Gia: chay toi them %.1f mm truoc khi lui\r\n", (double)r->v_cmd);
    if (!b->contact) {
        St_Outf("  KHONG cham tuong sau sau %.1f mm lui (BACK_MAX_MM %.0f)\r\n", (double)b->contact_mm, (double)BACK_MAX_MM);
        return;
    }
    St_Outf("  Cham sau %.1f mm lui (du tinh BACK_FWD_MM %.1f -> truc lech tam o %+.1f mm truoc khi can) | banh mat xung truoc: %s\r\n",
            (double)b->contact_mm, (double)BACK_FWD_MM, (double)b->pos_err_mm,
            (b->first_side == 1U) ? "trai" : (b->first_side == 2U) ? "phai" : "ca 2");
    St_Outf("  Ep 2 banh %.0f ms, PWM toi %.0f (+%d banh chua cham), than xoay theo encoder %+.2f do\r\n", (double)b->push_ms,
            (double)b->pivot_pwm, BACK_PUSH_EXTRA, (double)b->pivot_enc_deg);
    St_Outf("  Ep %.0f ms, than xoay %+.2f do | gyro lech tuong %+.2f do -> %s\r\n", (double)b->push_ms, (double)b->push_rot_deg,
            (double)b->gyro_err_deg, b->snapped ? "DA DAT LAI HUONG" : "KHONG dat lai (qua BACK_MAX_ROT_DEG)");
    St_FalseContact(b);
    St_Outf("  Offset gyro Z: %.3f -> %.3f do/s (%s)\r\n", (double)b->bias_old_dps, (double)b->bias_new_dps,
            b->zero_ok ? "do lai duoc" : (BACK_REZERO_GYRO ? "KHONG do lai duoc (rung / dang xoay)" : "tat BACK_REZERO_GYRO"));
}
static void St_TableBack(void)
{
    float se = 0.0f, se2 = 0.0f, sp = 0.0f, sp2 = 0.0f;
    uint8_t n = 0U, first = 1U;
    St_Out("ST_SUM,=== LUI CHAM TUONG SAU (Back_Align) ===\r\n");
    St_Out("ST_SUM,Lan  Gia_gyro Gia_mm  Cham_mm Lech_tam  Gyro_lech  Sai-gia  Xoay_ep  Ep_ms  Offset_gyro(do/s)  Ket_qua\r\n");
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        const BackAlignInfo *b = &r->ba;
        if (r->test != 9U) continue;
        const float inj = (r->kind == 1U) ? r->p : 0.0f, injp = (r->kind == 2U) ? r->v_cmd : 0.0f;
        St_Outf("ST_SUM,%3u %+8.1f %6.1f %8.1f %+8.1f %+10.2f %+8.2f %+8.2f %6.0f %8.3f->%.3f  %s\r\n", (unsigned)(k + 1U),
                (double)inj, (double)injp, (double)b->contact_mm, (double)b->pos_err_mm, (double)b->gyro_err_deg,
                (double)(b->gyro_err_deg - inj), (double)b->push_rot_deg, (double)b->push_ms, (double)b->bias_old_dps,
                (double)b->bias_new_dps, (b->result == BACK_ALIGN_OK) ? "OK" : St_ResultStr(r));
        if (b->contact && (b->result == BACK_ALIGN_OK)) {
            const float e = b->gyro_err_deg - inj, pe = b->pos_err_mm - injp;
            if (first) {
                St_Outf("ST_SUM,Lan dau: neu da dat xe DUNG tam o bang tay thi BACK_AXLE_TO_TAIL_MM = %.1f - %+.1f = %.1f mm\r\n",
                        (double)BACK_AXLE_TO_TAIL_MM, (double)b->pos_err_mm, (double)(BACK_AXLE_TO_TAIL_MM - b->pos_err_mm));
                first = 0U;
            } else {
                se += e; se2 += e * e; sp += pe; sp2 += pe * pe; n++;
            }
        }
    }
    if (n > 0U) {
        const float me = se / n, mp = sp / n;
        St_Outf("ST_SUM,Tu lan 2 (xe da duoc can lan truoc): gyro_lech - gia TB %+.2f, lech chuan %.2f do | lech_tam - gia TB %+.1f, "
                "lech chuan %.1f mm (%u lan)\r\n", (double)me, (double)sqrtf(fmaxf(se2 / n - me * me, 0.0f)), (double)mp,
                (double)sqrtf(fmaxf(sp2 / n - mp * mp, 0.0f)), (unsigned)n);
    }
    St_Out("ST_SUM,Sai-gia ~0 va lech chuan nho: can tuong lap lai duoc. Gyro_lech TB khac 0 deu: duoi xe khong vuong goc truc\r\n");
    St_Out("ST_SUM,  -> BACK_HEADING_OFFSET_DEG = TB do. Lech_tam - gia TB khac 0 sau khi do BACK_AXLE_TO_TAIL_MM: banh / CPR sai\r\n");
}

static void St_SummaryGyro(const StRun *r, uint8_t k);   // Bài 10 (Gyro_Wall_Test, bên dưới)
static void St_TableGyro(void);
// ----- In -----
static const uint8_t st_seg_kind[5][4] = { { 0U, 6U, 0U, 0U }, { 0U, 7U, 7U, 0U }, { 0U, 8U, 8U, 8U },
                                           { 0U, 9U, 9U, 9U }, { 0U, 10U, 10U, 10U } };
static void St_DumpRun(uint8_t k)
{
    const StRun *r = &st_runs[k];
    const PID_TypeDef *p[2] = { &pid_speed_left, &pid_speed_right };
    const uint8_t t = (uint8_t)((r->test >= 6U && r->test <= 10U) ? r->test - 6U : 0U);
    const uint8_t nseg = (r->test == 6U) ? 3U : 4U;
    uint32_t sum = 0U, cnt[4] = { 0U, 0U, 0U, 0U };
    if (r->test == 6U) {
        St_Outf("#CH_BEGIN,6,DI THANG lan %u: %.0f mm, tran %.0f mm/s\r\n", (unsigned)(k + 1U), (double)st_dist, (double)r->v_cmd);
    } else if (r->test == 7U) {
        St_Outf("#CH_BEGIN,7,DO BAM lan %u: %s\r\n", (unsigned)(k + 1U), (r->kind == 0U) ? "quay tai cho" : "vong tron deu");
    } else if (r->test == 8U) {
        St_Outf("#CH_BEGIN,8,HINH VUONG %s lan %u\r\n", (r->dir > 0) ? "TRAI" : "PHAI", (unsigned)(k + 1U));
    } else if (r->test == 9U) {
        St_Outf("#CH_BEGIN,9,LUI CHAM TUONG lan %u\r\n", (unsigned)(k + 1U));
    } else {
        St_Outf("#CH_BEGIN,10,MPU6500 1 TUONG lan %u\r\n", (unsigned)(k + 1U));
    }
    St_Outf("#CH_PARAM,ENCODER_CPR,%.3f\r\n#CH_PARAM,WHEEL_DIAMETER_L,%.3f\r\n#CH_PARAM,WHEEL_DIAMETER_R,%.3f\r\n",
            (double)ENCODER_CPR, (double)WHEEL_DIAMETER_L, (double)WHEEL_DIAMETER_R);
    St_Outf("#CH_PARAM,TRACK_WIDTH_MM,%.2f\r\n#CH_PARAM,PWM_PERIOD,%d\r\n#CH_PARAM,PWM_MAX,%d\r\n#CH_PARAM,MOTOR_SUPPLY_V,%.2f\r\n",
            (double)TRACK_WIDTH_MM, PWM_PERIOD, PWM_MAX, (double)MOTOR_SUPPLY_V);
    St_Outf("#CH_PARAM,DT_MS,%.1f\r\n#CH_PARAM,SPEED_WIN_TICKS,%d\r\n#CH_PARAM,SPEED_LPF_ALPHA,%.4f\r\n#CH_PARAM,MAX_ACCEL_MMS2,%.1f\r\n",
            (double)((float)r->decim * CONTROL_DT * 1000.0f), SPEED_WIN_TICKS, (double)SPEED_LPF_ALPHA, (double)MAX_ACCEL_MMS2);
    St_Outf("#CH_PARAM,MAX_SPEED_MMS,%.1f\r\n#CH_PARAM,ACCEL_LSB_PER_G,%.1f\r\n#CH_PARAM,IMU_DIV,%d\r\n#CH_PARAM,ABORT,%u\r\n#CH_PARAM,LOG_FULL,%u\r\n",
            (double)MAX_SPEED_MMS, (double)ACCEL_LSB_PER_G, STRAIGHT_IMU_DIV, (unsigned)St_AbortCode(r), (unsigned)r->full);
    St_Outf("#CH_PARAM,HERR_DEG,%.3f\r\n", (double)ST_HERR_DEG);
    St_Outf("#CH_PARAM,USE_VEL_OBSERVER,%d\r\n", USE_VEL_OBSERVER);   // So A/B vòng vận tốc (pid.h)
    St_Outf("#CH_PARAM,USE_SLIP_GUARD,%d\r\n#CH_PARAM,DIAG_FRONT_AVOID,%d\r\n", USE_SLIP_GUARD, DIAG_FRONT_AVOID_ENABLE);
#if USE_SLIP_GUARD
    St_Outf("#CH_PARAM,SLIP_EVENTS,%u\r\n#CH_PARAM,SLIP_TICKS,%lu\r\n", (unsigned)slip_guard_events,
            (unsigned long)slip_guard_ticks);
#endif
    St_Outf("#CH_PARAM,GAINS_SUGGESTED,0\r\n#CH_PARAM,RUN,%u\r\n#CH_PARAM,KIND,%u\r\n#CH_PARAM,DIR,%d\r\n#CH_PARAM,V_CMD,%.1f\r\n",
            (unsigned)(k + 1U), (unsigned)r->kind, (int)r->dir, (double)r->v_cmd);
    if (r->test == 6U) {
        St_Outf("#CH_PARAM,DIST_CMD,%.1f\r\n", (double)st_dist);
    } else if (r->test == 7U) {
        St_Outf("#CH_PARAM,A_CMD,%.1f\r\n#CH_PARAM,GRIP_R_MM,%.1f\r\n", (double)r->p, (double)CURVE_TEST_GRIP_R_MM);
    } else if (r->test == 8U) {
        St_Outf("#CH_PARAM,SPEED_K,%.3f\r\n#CH_PARAM,SQ_SIDE_MM,%.1f\r\n#CH_PARAM,LAPS,%u\r\n#CH_PARAM,EXIT_FINAL_MM,%.1f\r\n",
                (double)r->sq.k, (double)r->sq.side, (unsigned)r->sq.laps, (double)r->sq.exit_final);
        St_Outf("#CH_PARAM,REP,%u\r\n", (unsigned)r->sq.rep);
        St_Outf("#CH_PARAM,ARC_LEN_MM,%.1f\r\n#CH_PARAM,CORNERS,%u\r\n#CH_PARAM,GYRO_ERR_DEG,%.3f\r\n#CH_PARAM,POS_ERR_MM,%.2f\r\n",
                (double)CURVE_ARC_LEN_MM, (unsigned)r->sq.corners, (double)r->ba.gyro_err_deg, (double)r->ba.pos_err_mm);
    } else if (r->test == 10U) {
        St_Outf("#CH_PARAM,RATE_DPS,%.1f\r\n#CH_PARAM,TURNS,%u\r\n#CH_PARAM,REP,%u\r\n#CH_PARAM,GYRO_ERR_DEG,%.3f\r\n",
                (double)r->gw.rate, (unsigned)r->gw.turns, (unsigned)r->gw.rep, (double)r->ba.gyro_err_deg);
        St_Outf("#CH_PARAM,PUSH_ROT_DEG,%.3f\r\n#CH_PARAM,PIVOT_ENC_DEG,%.3f\r\n#CH_PARAM,BIAS_RES_DPS,%.5f\r\n#CH_PARAM,NOISE_DPS,%.4f\r\n",
                (double)r->ba.push_rot_deg, (double)r->ba.pivot_enc_deg, (double)r->gw.bias_res, (double)r->gw.noise);
    } else {
        St_Outf("#CH_PARAM,INJ_YAW_DEG,%.2f\r\n#CH_PARAM,INJ_POS_MM,%.1f\r\n#CH_PARAM,BACK_FWD_MM,%.1f\r\n#CH_PARAM,CONTACT_MM,%.1f\r\n",
                (double)((r->kind == 1U) ? r->p : 0.0f), (double)((r->kind == 2U) ? r->v_cmd : 0.0f), (double)BACK_FWD_MM,
                (double)r->ba.contact_mm);
        St_Outf("#CH_PARAM,GYRO_ERR_DEG,%.3f\r\n#CH_PARAM,PUSH_ROT_DEG,%.3f\r\n#CH_PARAM,PUSH_MS,%.0f\r\n#CH_PARAM,SNAPPED,%u\r\n",
                (double)r->ba.gyro_err_deg, (double)r->ba.push_rot_deg, (double)r->ba.push_ms, (unsigned)r->ba.snapped);
    }
    if ((r->test == 7U) || (r->test == 8U)) {                                  // Vị trí chip (St_SpinCal) để script tính lại gia tốc hướng tâm
        float cx, cy;
        const uint8_t nc = St_SpinCal(&cx, &cy);
        St_Outf("#CH_PARAM,CHIP_CX,%.2f\r\n#CH_PARAM,CHIP_CY,%.2f\r\n#CH_PARAM,CHIP_CAL_N,%u\r\n", (double)cx, (double)cy,
                (unsigned)nc);
    }
    St_Outf("#CH_PARAM,MOVE_DECEL_MMS2,%.1f\r\n#CH_PARAM,STRAIGHT_PWM_HEADROOM,%d\r\n#CH_PARAM,STRAIGHT_VLIM_MIN_MMS,%.1f\r\n",
            (double)MOVE_DECEL_MMS2, STRAIGHT_PWM_HEADROOM, (double)STRAIGHT_VLIM_MIN_MMS);
    St_Outf("#CH_PARAM,ROT_KA_FACTOR,%.3f\r\n#CH_PARAM,ROT_FRICTION_PWM,%.1f\r\n#CH_PARAM,ROT_FRICTION_LEVER_MM,%.1f\r\n",
            (double)ROT_KA_FACTOR, (double)ROT_FRICTION_PWM, (double)ROT_FRICTION_LEVER_MM);
    for (uint8_t w = 0U; w < 2U; w++) {
        const char c = (w != 0U) ? 'R' : 'L';
        St_Outf("#CH_PARAM,KS_%c,%.4f\r\n#CH_PARAM,KF_%c,%.6f\r\n#CH_PARAM,KA_%c,%.7f\r\n",
                c, (double)p[w]->Ks, c, (double)p[w]->Kf, c, (double)p[w]->Ka);
        St_Outf("#CH_PARAM,KP_%c,%.6f\r\n#CH_PARAM,KI_%c,%.5f\r\n#CH_PARAM,KD_%c,%.6f\r\n#CH_PARAM,KSR_%c,%.4f\r\n",
                c, (double)p[w]->Kp, c, (double)p[w]->Ki, c, (double)p[w]->Kd, c, (double)p[w]->Ks_rev);
    }
    for (uint32_t i = 0U; i < r->n; i++) cnt[St_Seg(r, i)]++;
    for (uint8_t s = 0U; s < nseg; s++) {
        St_Outf("#CH_SEG,%u,%u,0,%d,%d,%lu\r\n", (unsigned)s, (unsigned)st_seg_kind[t][s], (int)r->v_cmd, (int)r->p,
                (unsigned long)(cnt[s] * r->decim));
    }
    if (r->test == 6U) St_SummaryStraight(r, k);
    else if (r->test == 7U) St_SummaryGrip(r, k);
    else if (r->test == 8U) St_SummaryCurve(r, k);
    else if (r->test == 9U) St_SummaryBack(r, k);
    else St_SummaryGyro(r, k);
    St_Out("CH_COLS,t_ms,seg,cnt_l,cnt_r,pwm_l,pwm_r,ref,ax,ay,gz,herr,wsteer,flags\r\n");
    for (uint32_t i = 0U; (i < r->n) && !st_usb_fail; i++) {
        const StRec *s = St_S(r, i);
        const unsigned seg = (unsigned)(s->flags >> 6), fl = (unsigned)(s->flags & 0x3FU);
        St_Outf("CH,%lu,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u\r\n", (unsigned long)(i * r->decim * 2U), seg, s->cnt_l,
                s->cnt_r, s->pwm_l, s->pwm_r, s->ref, s->ax, s->ay, s->gz, s->herr, s->wsteer, fl);
        sum += seg + (uint16_t)s->cnt_l + (uint16_t)s->cnt_r + (uint16_t)s->pwm_l + (uint16_t)s->pwm_r + (uint16_t)s->ref +
               (uint16_t)(int16_t)s->ax + (uint16_t)(int16_t)s->ay + (uint16_t)s->gz + (uint16_t)(int16_t)s->herr +
               (uint16_t)(int16_t)s->wsteer + fl;
    }
    St_Outf("#CH_END,%lu,%lu\r\n", (unsigned long)r->n, (unsigned long)sum);
}
static void St_DumpAll(void)
{
    uint8_t has[5] = { 0U, 0U, 0U, 0U, 0U };
    uint16_t mask = 0U;
    for (uint8_t k = 0U; k < st_nruns; k++) {
        if (st_runs[k].test >= 6U && st_runs[k].test <= 10U) has[st_runs[k].test - 6U] = 1U;
    }
    for (uint8_t t = 0U; t < 5U; t++) if (has[t]) mask = (uint16_t)(mask | (1U << (5U + t)));
    CDC_WaitHost();
    st_usb_fail = 0U;
    st_usb_len = 0U;
    St_Outf("#CH_ALL,%u,%lu,%lu,0x%03X\r\n", (unsigned)st_nruns, (unsigned long)st_n, (unsigned long)st_cap, (unsigned)mask);
    if (has[0]) St_TableStraight();
    if (has[1]) St_TableGrip();
    if (has[2]) St_TableCurve();
    if (has[3]) St_TableBack();
    if (has[4]) St_TableGyro();
    for (uint8_t k = 0U; (k < st_nruns) && !st_usb_fail; k++) St_DumpRun(k);
    St_Out("#CH_ALL_END\r\n");
    St_Flush();
}
// Xong cả bài: phanh, 1 tiếng còi DÀI (khác tiếng 0.3 s cuối mỗi lần chạy) = cắm USB lấy dữ liệu, rồi chờ máy tính và in.
// In xong: gỡ con trỏ (ngắt không ghi nữa). Dữ liệu còn trong vùng đệm tới khi bài khác mượn (Straight_Test_Poll in lại)
static void St_Finish(void)
{
    Motor_Stop();
    st_done = 1U;
    St_Beep(ST_DONE_BEEP_MS);
    St_DumpAll();
    St_Detach();
}
void Straight_Test_Poll(void)
{
    static uint32_t rx_seen = 0U;
    if (!st_done) return;
    if (cdc_rx_count != rx_seen) {                       // Máy tính gửi ký tự bất kỳ: in lại
        rx_seen = cdc_rx_count;
        uint8_t *base = (uint8_t *)HwTest_BufPeek(HWT_OWNER_ST);
        if (base == NULL) {                              // Bài khác đã mượn vùng đệm: số cũ bị ghi đè
            st_done = 0U;
            return;
        }
        st_runs = (StRun *)base;                         // Chỉ đọc: st_active = 0, ngắt không ghi
        st_buf  = (StRec *)(base + HWT_ST_META_BYTES);
        St_DumpAll();
        St_Detach();
    }
}
void Curve_Test_Poll(void) { Straight_Test_Poll(); }
// Mượn vùng đệm chung, xóa các lần chạy cũ. two = 1: thêm 38400 B (như ch_log của motor_char.c trước đây)
// Bố cục: [st_runs: HWT_ST_META_BYTES][StRec x st_cap]
static void St_Reset(uint8_t two)
{
    const uint32_t rec_bytes = (uint32_t)HWT_SPIN_BYTES + (two ? (uint32_t)HWT_CHAR_BASE_BYTES : 0U);
    uint8_t *base = (uint8_t *)HwTest_BufAcquire(HWT_OWNER_ST, (uint32_t)HWT_ST_META_BYTES + rec_bytes);
    __disable_irq();
    st_active = 0U;
    st_runs = (StRun *)base;
    st_buf  = (base != NULL) ? (StRec *)(base + HWT_ST_META_BYTES) : NULL;
    st_cap  = (base != NULL) ? rec_bytes / (uint32_t)sizeof(StRec) : 0U;
    st_n = 0U;
    st_full = 0U;
    __enable_irq();
    st_done = 0U;
    st_nruns = 0U;
}
static uint8_t St_HwOk(void)
{
    if (motor_hw_ok && imu_ready) return 1U;
    CDC_WaitHost();
    CDC_Print("\r\nLOI: dong co bi khoa (CubeMX) hoac IMU chua san sang (MPU6500_Setup) - khong chay duoc\r\n");
    return 0U;
}

void Straight_Test(float dist_mm, float v_first_mms, float v_step_mms, uint8_t runs)
{
    if (!St_HwOk()) return;
    if (runs < 1U) runs = 1U;
    if (runs > STRAIGHT_TEST_MAX_RUNS) runs = STRAIGHT_TEST_MAX_RUNS;
    St_Reset(0U);
    st_dist = fabsf(dist_mm);
    const uint8_t wc_saved = wall_center;
    wall_center = STRAIGHT_TEST_WALL_CENTER;             // Sàn trống: không cân giữa ô theo IR (vật xa / phản xạ -> lái lệch)
    for (uint8_t k = 0U; k < runs; k++) {
        StRun *r = St_NewRun(6U, 0U, fabsf(v_first_mms + (float)k * v_step_mms), 0.0f, 1);
        if (r == NULL) break;
        r->v_cmd = r->p;
        if (!St_WaitPlaced(STRAIGHT_TEST_PREP_MS)) { r->skipped = 1U; continue; }
        Motion_Begin();                                   // Đứng yên: đặt lại offset gyro Z (0.5 s), lấy gốc
        St_Begin(r);
        const uint32_t timeout_ms = Straight_Prepare(dist_mm, r->v_cmd);
        st_seg = 1U;
        const uint32_t t0 = HAL_GetTick();
        if (Motion_Start(MOTION_STRAIGHT)) (void)Motion_Wait(timeout_ms);   // Không căn tường cuối đoạn
        r->ms = HAL_GetTick() - t0;
        r->result = (uint8_t)motion_result;
        r->max_err = motion_max_err;
        St_End(r, 2U);
        const float back = 0.5f * (r->dl + r->dr);
        if (STRAIGHT_TEST_RETURN && !robot_lifted && (fabsf(back) > MOVE_TOL_MM)) {
            HAL_Delay(500U);
            (void)Move_Straight(-back, STRAIGHT_TEST_RETURN_MMS);   // Lùi về vạch (lùi: không xét tường)
        }
    }
    wall_center = wc_saved;
    St_Finish();
}

// ===== BÀI TEST QUÉT TƯỜNG WALL_SCAN_TEST_CELLS Ô (8 Ô từ 15/12/2026) TỪ SÁT TƯỜNG SAU (03/12/2026) =====
// Ghi 16 byte / mẫu vào vùng đệm chung hw_tests.c. 15/12/2026: 36 KB (2250 mẫu, 4.5 s) -> WALL_SCAN_MAX_SAMPLES 4500 mẫu
// (72 KB = 9 s ở nhịp 2 ms) để đủ cho 8 ô ở >= 200 mm/s; không tốn RAM tĩnh.
typedef struct {
    uint16_t t_flags;    // [14:0] thời điểm ms (0..32767 ms), [15] cờ wall_center_in_cell (1 = giữa ô, 0 = đang kéo)
    int16_t  s_x10;      // Quãng đường đã đi tính từ vị trí xuất phát x 10 (0.1 mm)
    int16_t  v_mms;      // Vận tốc thực trung bình 2 bánh (mm/s)
    int16_t  yaw_x100;   // Góc hướng gyro so với lúc xuất phát x 100 (0.01 độ)
    uint16_t ir_fl;      // Giá trị ADC gốc mắt trước-trái (adc_value[0])
    uint16_t ir_l;       // Giá trị ADC gốc mắt trái       (adc_value[1])
    uint16_t ir_r;       // Giá trị ADC gốc mắt phải       (adc_value[2])
    uint16_t ir_fr;      // Giá trị ADC gốc mắt trước-phải (adc_value[3])
} WallScanRec;

static WallScanRec      *ws_rec_buf = NULL;
static uint16_t          ws_rec_cap = 0U;
static volatile uint16_t ws_rec_n   = 0U;
static volatile uint8_t  ws_logging = 0U;
static uint8_t           ws_decim   = 1U;
static uint8_t           ws_div     = 0U;
static uint32_t          ws_ticks   = 0U;
static float             ws_s0      = 0.0f;
static float             ws_h0      = 0.0f;
#define WALL_SCAN_BUF_BYTES ((uint32_t)WALL_SCAN_MAX_SAMPLES * (uint32_t)sizeof(WallScanRec))
HWT_ASSERT_FITS(WallScanRec, WALL_SCAN_MAX_SAMPLES);
// Gỡ con trỏ vùng đệm (tắt ngắt): ngắt không ghi nữa
static void WallScan_Detach(void)
{
    __disable_irq();
    ws_logging = 0U;
    ws_rec_buf = NULL;
    __enable_irq();
}

static void WallScan_Log_ISR(void)
{
    if ((ws_logging == 0U) || (ws_rec_buf == NULL)) return;
    const uint32_t tk = ws_ticks++;
    if (++ws_div < ws_decim) return;
    ws_div = 0U;
    if (ws_rec_n < ws_rec_cap) {
        WallScanRec *p = &ws_rec_buf[ws_rec_n++];
        const uint32_t ms = (tk * 2U <= 32767U) ? (tk * 2U) : 32767U;
        const float s = Robot_Distance() - ws_s0;
        const float v = 0.5f * (speed_left_mms + speed_right_mms);
        const float y = Robot_Heading() - ws_h0;
        p->t_flags  = (uint16_t)(ms | ((wall_center_in_cell != 0U) ? 0x8000U : 0U));
        p->s_x10    = (int16_t)Clamp(rintf(s * 10.0f), 32767.0f);
        p->v_mms    = (int16_t)Clamp(rintf(v), 32767.0f);
        p->yaw_x100 = (int16_t)Clamp(rintf(y * 100.0f), 32767.0f);
        p->ir_fl    = adc_value[0];
        p->ir_l     = adc_value[1];
        p->ir_r     = adc_value[2];
        p->ir_fr    = adc_value[3];
    }
}

void Wall_Scan_4Cells_Test(float speed_mms)
{
    char line[192];
    const float v_cmd = (speed_mms > 1.0f) ? speed_mms : WALL_SCAN_DEFAULT_MMS;

    if (!imu_ready) {
        (void)MPU6500_Setup();                            // Tự khởi tạo IMU nếu đang build với APP_MAZE = 1
    }
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("\r\n#WALL_SCAN_ERROR: dong co bi khoa hoac IMU chua san sang!\r\n");
        HAL_Delay(1000U);
        return;
    }
    // Vùng đệm chung, WALL_SCAN_MAX_SAMPLES mẫu (15/12/2026: 72000 B cho 8 ô; trước 36000 B ~2250 mẫu)
    WallScanRec *buf = (WallScanRec *)HwTest_BufAcquire(HWT_OWNER_WALLSCAN, WALL_SCAN_BUF_BYTES);
    __disable_irq();
    ws_logging = 0U;
    ws_rec_buf = buf;
    ws_rec_cap = (buf != NULL) ? (uint16_t)WALL_SCAN_MAX_SAMPLES : 0U;
    __enable_irq();
    if (ws_rec_cap == 0U) {
        UART_Print("\r\n#WALL_SCAN_ERROR: khong muon duoc bo dem RAM!\r\n");
        HAL_Delay(1000U);
        return;
    }

    while (UART_TryRead() >= 0) {}                        // Xóa ký tự thừa trong bộ đệm nhận USART
    snprintf(line, sizeof(line),
             "\r\n=== WALL SCAN %u CELLS (%.0f mm, v=%.0f mm/s, PID=MPROF_RUN/MODE2) ===\r\n"
             "Dat duoi xe ap sat tuong sau -> gui 1 ky tu USART (hoac che mat IR trai) de chay...\r\n",
             (unsigned)WALL_SCAN_TEST_CELLS, (double)WALL_SCAN_TEST_DIST_MM, (double)v_cmd);
    UART_Print(line);

    // Chờ kích hoạt bằng 1 ký tự USART HOẶC che rồi bỏ tay khỏi mắt IR trái
    {
        uint8_t hand_seen = 0U;
        uint32_t hand_t0 = 0U;
        while (1) {
            if (UART_TryRead() >= 0) break;
            if (adc_value[1] > UI_IR_PRESS_RAW) {
                if (!hand_seen) {
                    hand_seen = 1U;
                    hand_t0 = HAL_GetTick();
                } else if ((HAL_GetTick() - hand_t0) >= UI_DEBOUNCE_MS) {
                    St_Beep(150U);
                    while (adc_value[1] >= UI_IR_RELEASE_RAW) { HAL_Delay(10U); }
                    break;
                }
            } else {
                hand_seen = 0U;
            }
            HAL_Delay(10U);
        }
    }

    // Mượn ngắt TIM9, chờ tay rút hẳn + xe nằm phẳng 0.8 s, nạp PID MODE 2 (MPROF_RUN), zero lại gyro tại tường sau
    test_override_isr = 1U;
    if (!St_WaitPlaced(800U)) {
        test_override_isr = 0U;
        WallScan_Detach();
        UART_Print("#WALL_SCAN_ABORT: xe chua nam yen tren san!\r\n");
        return;
    }
    const uint8_t prof_saved = Motion_GetProfile();
    Motion_SetProfile(MPROF_RUN_MAX);                     // 16/12/2026: dùng cơ chế đề-pa & phanh Tầng 2 (MPROF_RUN_MAX: 4300->3300->1900 / 4200 + bù trượt tiền định)
    Motion_Begin();                                       // Zero gyro Z (0.5 s) + đặt gốc tại vị trí sát tường sau
    St_Beep(250U);

    const uint8_t wc_saved = wall_center;
    const uint8_t wg_saved = wall_guard;
    const uint8_t pe_saved = post_edge_enable;
    wall_center      = 1U;
    wall_guard       = 1U;
    post_edge_enable = 0U;                                // Bài đo thô từ tường sau (x0=36mm): giữ nguyên quãng encoder gốc

    __disable_irq();
    ws_decim   = (v_cmd < 200.0f) ? 2U : 1U;              // >= 200 mm/s: ghi mọi chu kỳ 2 ms (500 Hz)
    ws_div     = (uint8_t)(ws_decim - 1U);                // Ghi ngay mẫu đầu ở t = 0 ms
    ws_ticks   = 0U;
    ws_rec_n   = 0U;
    ws_s0      = Robot_Distance();
    ws_h0      = Robot_Heading();
    ws_logging = 1U;
    __enable_irq();

    const uint32_t timeout_ms = Straight_Prepare(WALL_SCAN_TEST_DIST_MM, v_cmd);
    const uint32_t t0 = HAL_GetTick();
    if (Motion_Start(MOTION_STRAIGHT)) {
        (void)Motion_Wait(timeout_ms);
    }
    const uint32_t run_ms = HAL_GetTick() - t0;
    HAL_Delay(100U);                                      // Ghi thêm 100 ms sau khi xe dừng hẳn
    ws_logging = 0U;
    Motor_Stop();

    const float s_final = Robot_Distance() - ws_s0;
    const uint8_t res   = (uint8_t)motion_result;
    Motion_SetProfile(prof_saved);
    wall_center       = wc_saved;
    wall_guard        = wg_saved;
    post_edge_enable  = pe_saved;
    test_override_isr = 0U;

    St_Beep(200U);
    HAL_Delay(120U);
    St_Beep(200U);

    // Gửi toàn bộ dữ liệu qua USART
    UART_Print("\r\n#WALL_SCAN_BEGIN\r\n");
    snprintf(line, sizeof(line),
             "#INFO,profile=MPROF_RUN_MAX,dist_cmd_mm=%.1f,dist_meas_mm=%.1f,v_cmd_mms=%.0f,ramp_mms2=%.0f,decel_mms2=%.0f,"
             "ff_slip_mm=%+.2f,run_ms=%lu,samples=%u,dt_ms=%u,result=%s\r\n",
             (double)WALL_SCAN_TEST_DIST_MM, (double)s_final, (double)v_cmd,
             (double)MP_RUN2_RAMP_MMS2, (double)MP_RUN2_DECEL_MMS2, (double)ff_slip_seg_mm,
             (unsigned long)run_ms, (unsigned)ws_rec_n, (unsigned)(ws_decim * 2U), motion_result_str[res]);
    UART_Print(line);
    snprintf(line, sizeof(line),
             "#REF,tail_to_axle_mm=%.1f,wall_ctr_l_mm=%.1f,wall_ctr_r_mm=%.1f\r\n",
             (double)BACK_AXLE_TO_TAIL_MM, (double)wall_ctr_l_mm, (double)wall_ctr_r_mm);
    UART_Print(line);
    UART_Print("t_ms,s_mm,v_mms,yaw_deg,in_center,IRFL,IRL,IRR,IRFR,dL_mm,dR_mm,dF_mm\r\n");

    for (uint16_t i = 0U; i < ws_rec_n; i++) {
        const WallScanRec *p = &ws_rec_buf[i];
        const uint16_t t_ms  = (uint16_t)(p->t_flags & 0x7FFFU);
        const uint8_t  in_c  = (uint8_t)((p->t_flags >> 15U) & 1U);
        const float    d_l   = IR_L_RawToMM(p->ir_l);
        const float    d_r   = IR_R_RawToMM(p->ir_r);
        const float    d_f   = fminf(IR_FL_RawToMM(p->ir_fl), IR_FR_RawToMM(p->ir_fr));
        snprintf(line, sizeof(line), "%u,%.1f,%d,%+.2f,%u,%u,%u,%u,%u,%.0f,%.0f,%.0f\r\n",
                 (unsigned)t_ms, (double)p->s_x10 * 0.1, (int)p->v_mms, (double)p->yaw_x100 * 0.01,
                 (unsigned)in_c, (unsigned)p->ir_fl, (unsigned)p->ir_l, (unsigned)p->ir_r, (unsigned)p->ir_fr,
                 (double)d_l, (double)d_r, (double)d_f);
        UART_Print(line);
    }
    UART_Print("#WALL_SCAN_END\r\n");
    WallScan_Detach();
    HwTest_BufRelease(HWT_OWNER_WALLSCAN);                // Không có hàm in lại
}

// ===== BÀI TEST TĂNG TỐC TỐI ĐA 5 Ô (900 mm) LÊN 4 m/s + GIẢM TỐC 3 Ô (540 mm) VỀ 0 =====
// Ghi 24 byte / mẫu vào vùng đệm chung hw_tests.c (36 KB -> ~1500 mẫu = 3.07 s ở nhịp 2 ms, không tốn RAM tĩnh).
typedef struct {
    uint16_t t_ms;
    uint8_t  phase;          // 1 = ACCEL (0..900 mm), 2 = BRAKE (>=900 mm tới dừng), 3 = SETTLE (sau khi dừng)
    uint8_t  flags;          // Bit 0: vượt 3 ô hãm (> 1440 mm), Bit 1: robot_lifted
    int16_t  s_x10;          // Quãng đường (0.1 mm)
    int16_t  v_mms;          // Vận tốc tâm xe (mm/s)
    int16_t  v_l_mms;        // Vận tốc bánh trái (mm/s)
    int16_t  v_r_mms;        // Vận tốc bánh phải (mm/s)
    int16_t  pwm_l;          // PWM trái đã xuất
    int16_t  pwm_r;          // PWM phải đã xuất
    int16_t  yaw_x100;       // Góc lệch hướng so với gốc (0.01 độ)
    int16_t  gz_x10;         // Vận tốc góc gyro Z (0.1 độ/s)
    int16_t  ax_raw;         // Gia tốc kế X trừ nền đứng yên (LSB)
    int16_t  ay_raw;         // Gia tốc kế Y trừ nền đứng yên (LSB)
} MaxPerfRec;

#define MP_TEST_RES_RUNNING   0U
#define MP_TEST_RES_OK        1U
#define MP_TEST_RES_LIFTED    2U
#define MP_TEST_RES_TIMEOUT   3U
#define MP_TEST_RES_DIST_LIM  4U
#define MP_TEST_SETTLE_TICKS  75U      // Ghi thêm 150 ms sau khi dừng hẳn
#define MP_TEST_MAX_TICKS     1750U    // Ngắt an toàn ở 3.5 s
#define MP_TEST_STOP_MMS      25.0f    // Ngưỡng cắt phanh để không bị giật lùi

static MaxPerfRec       *mp_buf        = NULL;
static uint16_t          mp_cap        = 0U;
static volatile uint16_t mp_n          = 0U;
static volatile uint8_t  mp_phase      = 0U;
static volatile uint8_t  mp_res        = MP_TEST_RES_RUNNING;
static uint16_t          mp_ticks      = 0U;
static uint16_t          mp_settle_cnt = 0U;
static float             mp_s0         = 0.0f;
static float             mp_h0         = 0.0f;
static int32_t           mp_ax0        = 0;
static int32_t           mp_ay0        = 0;
static float             mp_v_peak     = 0.0f;
static float             mp_s_vpeak    = 0.0f;
static uint16_t          mp_t_brake0   = 0U;
static float             mp_s_brake0   = 0.0f;
static float             mp_v_brake0   = 0.0f;
static uint16_t          mp_t_stop     = 0U;
static float             mp_s_stop     = 0.0f;
static float             mp_yaw_max    = 0.0f;
HWT_ASSERT_FITS(MaxPerfRec, (uint32_t)HWT_SPIN_BYTES / sizeof(MaxPerfRec));
// Gỡ con trỏ vùng đệm (tắt ngắt): ngắt không ghi nữa
static void MaxPerf_Detach(void)
{
    __disable_irq();
    mp_test_active = 0U;
    mp_buf = NULL;
    __enable_irq();
}

static void MaxPerf_Step_ISR(void)
{
    const uint16_t tk   = mp_ticks++;
    const uint16_t t_ms = (uint16_t)(tk * 2U);
    const float    s    = Robot_Distance() - mp_s0;
    const float    yaw  = Robot_Heading() - mp_h0;
    const float    vl   = speed_left_mms;
    const float    vr   = speed_right_mms;
    const float    v    = 0.5f * (vl + vr);
    int32_t        pl   = 0;
    int32_t        pr   = 0;
    float          v_tgt = 0.0f;

    // Lọc tốc độ góc gyro cho khâu D của PD giữ hướng MODE 2 (Motor_Control_Step không gọi Motion_Update khi mp_test_active)
    heading_rate_f += (CONTROL_DT / (HEADING_D_TAU_S + CONTROL_DT)) * (yaw_scale * yaw_rate_dps - heading_rate_f);

    if (fabsf(yaw) > mp_yaw_max) mp_yaw_max = fabsf(yaw);
    if (v > mp_v_peak) {
        mp_v_peak  = v;
        mp_s_vpeak = s;
    }

    // Kiểm tra an toàn chung
    if (robot_lifted != 0U) {
        PID_Reset(&pid_speed_left,  vl);
        PID_Reset(&pid_speed_right, vr);
        Motor_SetPWM(0, 0);
        mp_res         = MP_TEST_RES_LIFTED;
        mp_test_active = 0U;
        return;
    }
    if (tk >= MP_TEST_MAX_TICKS) {
        PID_Reset(&pid_speed_left,  vl);
        PID_Reset(&pid_speed_right, vr);
        Motor_SetPWM(0, 0);
        mp_res         = MP_TEST_RES_TIMEOUT;
        mp_test_active = 0U;
        return;
    }

    if (mp_phase == 1U) {
        // PHA 1: TĂNG TỐC KÍN VÒNG BẰNG PID MODE 2 (MPROF_RUN) TRONG 5 Ô ĐẦU (900 mm) LÊN 4 m/s
        if (s >= MAX_PERF_ACCEL_DIST_MM) {
            mp_phase    = 2U;
            mp_t_brake0 = t_ms;
            mp_s_brake0 = s;
            mp_v_brake0 = v;
        } else {
            v_tgt = MAX_PERF_TARGET_MMS;
        }
    }

    if (mp_phase == 2U) {
        // PHA 2: PHANH KÍN VÒNG BẰNG PID MODE 2 (MỤC TIÊU TRONG 3 Ô = 540 mm, TIẾP TỤC TỚI KHI DỪNG HẲN)
        if (s >= MAX_PERF_SAFETY_DIST_MM) {
            PID_Reset(&pid_speed_left,  vl);
            PID_Reset(&pid_speed_right, vr);
            Motor_SetPWM(0, 0);
            mp_t_stop      = t_ms;
            mp_s_stop      = s;
            mp_res         = MP_TEST_RES_DIST_LIM;
            mp_test_active = 0U;
            return;
        }
        if ((v <= MP_TEST_STOP_MMS) || ((vl <= 5.0f) && (vr <= 5.0f))) {
            PID_Reset(&pid_speed_left,  vl);
            PID_Reset(&pid_speed_right, vr);
            ref_speed_left  = 0.0f;
            ref_speed_right = 0.0f;
            pl              = 0;
            pr              = 0;
            mp_phase        = 3U;
            mp_t_stop       = t_ms;
            mp_s_stop       = s;
            mp_settle_cnt   = 0U;
        } else {
            v_tgt = 0.0f;
        }
    } else if (mp_phase == 3U) {
        // PHA 3: ĐỨNG YÊN 150 ms ĐỂ GHI ĐỦ ĐOẠN ỔN ĐỊNH SAU DỪNG
        pl = 0;
        pr = 0;
        if (++mp_settle_cnt >= MP_TEST_SETTLE_TICKS) {
            Motor_SetPWM(0, 0);
            mp_res         = MP_TEST_RES_OK;
            mp_test_active = 0U;
            return;
        }
    }

    if ((mp_phase == 1U) || (mp_phase == 2U)) {
        // 1. Vòng ngoài giữ hướng PD theo đúng thông số MODE 2 (MP->heading_kp / heading_kd / a_lat_mms2)
        const float head_err = -yaw;                                    // Dương: cần quay trái
        float w_dps = Clamp(MP->heading_kp * head_err - MP->heading_kd * heading_rate_f, HEADING_MAX_DPS);
        if (v >= 200.0f) {
            w_dps = Clamp(w_dps, MP->a_lat_mms2 / v * RAD2DEG);
        }
        const float dv = w_dps * DEG2RAD * TRACK_WIDTH_MM * 0.5f;
        target_speed_left  = v_tgt - dv;
        target_speed_right = v_tgt + dv;

        // 2. Ramp tách thành phần chung / lái giống Motor_Speed_Control: tăng tốc theo MP->ramp_mms2 + Ramp_AccelLimit chừa
        //    STRAIGHT_PWM_HEADROOM cho lái, phần lái theo MP->diff_ramp_mms2. Pha 2 hạ vận tốc tâm theo MP->decel_mms2
        //    (4500) như đường hãm MODE 2 thật (11/12/2026: trước hạ theo ramp 8000 > độ bám ~5000 -> bánh bó cứng / nhả
        //    liên tục, encoder báo dừng khi thân xe còn trượt ~0.8 m/s)
        {
            const float c_ref = 0.5f * (ref_speed_left + ref_speed_right);
            const float d_ref = 0.5f * (ref_speed_right - ref_speed_left);
            const float c_tgt = 0.5f * (target_speed_left + target_speed_right);
            const float d_tgt = 0.5f * (target_speed_right - target_speed_left);
            const float rl0 = ref_speed_left, rr0 = ref_speed_right;
            const float a_lim = MP->ramp_mms2;
            const float a_up  = fminf(Ramp_AccelLimit(&pid_speed_left,  ref_speed_left,  pwm_left,  a_prev_l, a_lim),
                                      Ramp_AccelLimit(&pid_speed_right, ref_speed_right, pwm_right, a_prev_r, a_lim));
            uint8_t up;
            const float a_dn  = (mp_phase == 2U) ? MP->decel_mms2 : a_lim;
            const float c = Ramp_Wheel(c_ref, c_tgt, a_up, a_dn, &up);
            const float d = Ramp(d_ref, d_tgt, MP->diff_ramp_mms2 * CONTROL_DT);
            if ((c == c_tgt) && (d == d_tgt)) {
                ref_speed_left  = target_speed_left;
                ref_speed_right = target_speed_right;
            } else {
                ref_speed_left  = c - d;
                ref_speed_right = c + d;
            }
            a_prev_l = (ref_speed_left  - rl0) / CONTROL_DT;
            a_prev_r = (ref_speed_right - rr0) / CONTROL_DT;
        }

        // 3. Feedforward phần quay thân xe (ROT_*) giống hệt Motor_Control_Step
        {
            const float rd   = 0.5f * (ref_speed_right - ref_speed_left);
            const float a_d  = (rd - rot_d_prev) / CONTROL_DT;
            const float rv   = 0.5f * (ref_speed_left + ref_speed_right);
            const float q    = 2.0f * rd / TRACK_WIDTH_MM * ROT_FRICTION_LEVER_MM;
            const float fr   = ROT_FRICTION_PWM * q / sqrtf(rv * rv + q * q + ROT_FRICTION_V0_MMS * ROT_FRICTION_V0_MMS);
            rot_d_prev = rd;
            pid_speed_left.ff_extra  =  pid_speed_left.Ka  * (1.0f - ROT_KA_FACTOR) * a_d - fr;
            pid_speed_right.ff_extra = -pid_speed_right.Ka * (1.0f - ROT_KA_FACTOR) * a_d + fr;
        }

        // 4. Tính PWM bằng bộ PID vận tốc MODE 2 (dùng trực tiếp PID_Compute để phanh chủ động tới ngưỡng MP_TEST_STOP_MMS)
        pl = (int32_t)PID_Compute(&pid_speed_left,  ref_speed_left,  vl, CONTROL_DT);
        pr = (int32_t)PID_Compute(&pid_speed_right, ref_speed_right, vr, CONTROL_DT);
    }

    Motor_SetPWM(pl, pr);

    // Ghi mẫu vào RAM
    if ((mp_buf != NULL) && (mp_n < mp_cap)) {
        MaxPerfRec *p = &mp_buf[mp_n++];
        const float s10 = s * 10.0f;
        const float y100 = yaw * 100.0f;
        const float gz10 = yaw_rate_dps * 10.0f;
        p->t_ms     = t_ms;
        p->phase    = mp_phase;
        p->flags    = (uint8_t)(((s >= (MAX_PERF_ACCEL_DIST_MM + MAX_PERF_BRAKE_DIST_MM)) ? 1U : 0U)
                              | ((robot_lifted != 0U) ? 2U : 0U));
        p->s_x10    = (int16_t)Clamp(s10, 32700.0f);
        p->v_mms    = (int16_t)Clamp(v, 32700.0f);
        p->v_l_mms  = (int16_t)Clamp(vl, 32700.0f);
        p->v_r_mms  = (int16_t)Clamp(vr, 32700.0f);
        p->pwm_l    = (int16_t)pl;
        p->pwm_r    = (int16_t)pr;
        p->yaw_x100 = (int16_t)Clamp(y100, 32700.0f);
        p->gz_x10   = (int16_t)Clamp(gz10, 32700.0f);
        p->ax_raw   = (int16_t)Clamp((float)((int32_t)imu_raw[0] - mp_ax0), 32700.0f);
        p->ay_raw   = (int16_t)Clamp((float)((int32_t)imu_raw[1] - mp_ay0), 32700.0f);
    }
}

void Max_Accel_Brake_Test(void)
{
    char line[448];

    if (!imu_ready) {
        (void)MPU6500_Setup();
    }
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("\r\n#MAX_PERF_ERROR: dong co bi khoa hoac IMU chua san sang!\r\n");
        HAL_Delay(1000U);
        return;
    }
    // Vùng đệm chung, 36000 B như bộ đệm mượn cũ (~1500 mẫu). Cờ mp_test_active bật sau (tắt ngắt)
    MaxPerfRec *buf = (MaxPerfRec *)HwTest_BufAcquire(HWT_OWNER_MAXPERF, (uint32_t)HWT_SPIN_BYTES);
    __disable_irq();
    mp_test_active = 0U;
    mp_buf = buf;
    mp_cap = (buf != NULL) ? (uint16_t)((uint32_t)HWT_SPIN_BYTES / (uint32_t)sizeof(MaxPerfRec)) : 0U;
    __enable_irq();
    if (mp_cap == 0U) {
        UART_Print("\r\n#MAX_PERF_ERROR: khong muon duoc bo dem RAM!\r\n");
        HAL_Delay(1000U);
        return;
    }

    while (UART_TryRead() >= 0) {}
    snprintf(line, sizeof(line),
             "\r\n=== MAX ACCEL %u CELLS (%.0f mm -> %.0f mm/s) + BRAKE %u CELLS (%.0f mm -> 0) [PID MODE 2 + MPU6500] ===\r\n"
             "Can san trong >= 2.2 m. Gui 1 ky tu USART (hoac che mat IR trai) de chay...\r\n",
             (unsigned)MAX_PERF_ACCEL_CELLS, (double)MAX_PERF_ACCEL_DIST_MM, (double)MAX_PERF_TARGET_MMS,
             (unsigned)MAX_PERF_BRAKE_CELLS, (double)MAX_PERF_BRAKE_DIST_MM);
    UART_Print(line);

    // Chờ kích hoạt bằng 1 ký tự USART HOẶC che rồi bỏ tay khỏi mắt IR trái
    {
        uint8_t hand_seen = 0U;
        uint32_t hand_t0 = 0U;
        while (1) {
            if (UART_TryRead() >= 0) break;
            if (adc_value[1] > UI_IR_PRESS_RAW) {
                if (!hand_seen) {
                    hand_seen = 1U;
                    hand_t0 = HAL_GetTick();
                } else if ((HAL_GetTick() - hand_t0) >= UI_DEBOUNCE_MS) {
                    St_Beep(150U);
                    while (adc_value[1] >= UI_IR_RELEASE_RAW) { HAL_Delay(10U); }
                    break;
                }
            } else {
                hand_seen = 0U;
            }
            HAL_Delay(10U);
        }
    }

    // Mượn ngắt TIM9, chờ xe nằm yên 0.8 s, nạp PID MODE 2 (MPROF_RUN), zero gyro 0.5 s
    test_override_isr = 1U;
    if (!St_WaitPlaced(800U)) {
        test_override_isr = 0U;
        MaxPerf_Detach();
        UART_Print("#MAX_PERF_ABORT: xe chua nam yen tren san!\r\n");
        return;
    }
    const uint8_t prof_saved = Motion_GetProfile();
    Motion_SetProfile(MPROF_RUN);
    Motion_Begin();
    motor_pid_enable = 0U;
    Motor_SetPWM(0, 0);

    // Đo nền gia tốc kế đứng yên (100 ms) để trừ thành phần nghiêng mặt sàn
    {
        int32_t sx = 0, sy = 0;
        for (uint16_t k = 0U; k < 50U; k++) {
            sx += (int32_t)imu_raw[0];
            sy += (int32_t)imu_raw[1];
            HAL_Delay(2U);
        }
        mp_ax0 = sx / 50;
        mp_ay0 = sy / 50;
    }

    St_Beep(250U);

    // Khởi tạo sạch trạng thái PID / ramp MODE 2 và bàn giao cho ngắt TIM9
    __disable_irq();
    target_speed_left  = 0.0f;
    target_speed_right = 0.0f;
    ref_speed_left     = 0.0f;
    ref_speed_right    = 0.0f;
    rot_d_prev         = 0.0f;
    a_prev_l           = 0.0f;
    a_prev_r           = 0.0f;
    heading_rate_f     = 0.0f;
    PID_Reset(&pid_speed_left,  speed_left_mms);
    PID_Reset(&pid_speed_right, speed_right_mms);
    pid_speed_left.ff_extra  = 0.0f;
    pid_speed_right.ff_extra = 0.0f;
    mp_n          = 0U;
    mp_ticks      = 0U;
    mp_settle_cnt = 0U;
    mp_s0         = Robot_Distance();
    mp_h0         = Robot_Heading();
    mp_v_peak     = 0.0f;
    mp_s_vpeak    = 0.0f;
    mp_t_brake0   = 0U;
    mp_s_brake0   = 0.0f;
    mp_v_brake0   = 0.0f;
    mp_t_stop     = 0U;
    mp_s_stop     = 0.0f;
    mp_yaw_max    = 0.0f;
    mp_res        = MP_TEST_RES_RUNNING;
    mp_phase      = 1U;
    mp_test_active = 1U;
    __enable_irq();

    while (mp_test_active != 0U) {
        HAL_Delay(5U);
    }
    Motor_Stop();
    Motion_SetProfile(prof_saved);
    test_override_isr = 0U;

    St_Beep(200U);
    HAL_Delay(120U);
    St_Beep(200U);

    // Tính tóm tắt và gửi toàn bộ dữ liệu qua USART
    const float s_final   = Robot_Distance() - mp_s0;
    const float s_stop    = (mp_s_stop > 0.1f) ? mp_s_stop : s_final;
    const float s_brk_dst = (mp_s_brake0 > 0.1f) ? (s_stop - mp_s_brake0) : 0.0f;
    const float a_acc_avg = (mp_s_brake0 > 1.0f) ? (mp_v_brake0 * mp_v_brake0 / (2.0f * mp_s_brake0)) : 0.0f;
    const float a_dec_avg = (s_brk_dst   > 1.0f) ? (mp_v_brake0 * mp_v_brake0 / (2.0f * s_brk_dst))   : 0.0f;
    const uint8_t in_brk  = (uint8_t)((mp_res == MP_TEST_RES_OK) && (s_brk_dst <= MAX_PERF_BRAKE_DIST_MM));
    const char *res_str   = "UNKNOWN";
    switch (mp_res) {
    case MP_TEST_RES_OK:       res_str = "OK";         break;
    case MP_TEST_RES_LIFTED:   res_str = "LIFTED";     break;
    case MP_TEST_RES_TIMEOUT:  res_str = "TIMEOUT";    break;
    case MP_TEST_RES_DIST_LIM: res_str = "DIST_LIMIT"; break;
    default: break;
    }

    UART_Print("\r\n#MAX_PERF_BEGIN\r\n");
    snprintf(line, sizeof(line),
             "#INFO,profile=MPROF_RUN,v_tgt_mms=%.0f,ramp_mms2=%.0f,accel_cmd_mm=%.1f,brake_target_mm=%.1f,"
             "v_peak_mms=%.1f,s_vpeak_mm=%.1f,t_brake_ms=%u,s_brake_start_mm=%.1f,v_brake_start_mms=%.1f,"
             "t_stop_ms=%u,s_stop_mm=%.1f,brake_dist_mm=%.1f,within_3cells=%u,a_acc_avg_mms2=%.0f,a_dec_avg_mms2=%.0f,"
             "yaw_max_deg=%.2f,pwm_max=%d,samples=%u,dt_ms=2,result=%s\r\n",
             (double)MAX_PERF_TARGET_MMS, (double)MP_RUN_RAMP_MMS2,
             (double)MAX_PERF_ACCEL_DIST_MM, (double)MAX_PERF_BRAKE_DIST_MM,
             (double)mp_v_peak, (double)mp_s_vpeak,
             (unsigned)mp_t_brake0, (double)mp_s_brake0, (double)mp_v_brake0,
             (unsigned)mp_t_stop, (double)s_stop,
             (double)s_brk_dst, (unsigned)in_brk,
             (double)a_acc_avg, (double)a_dec_avg,
             (double)mp_yaw_max, (int)PWM_MAX, (unsigned)mp_n, res_str);
    UART_Print(line);
    UART_Print("t_ms,phase,s_mm,v_mms,vL_mms,vR_mms,pwmL,pwmR,yaw_deg,gz_dps,ax_mms2,ay_mms2\r\n");

    const float acc_scale = 9806.65f / ACCEL_LSB_PER_G;
    for (uint16_t i = 0U; i < mp_n; i++) {
        const MaxPerfRec *p = &mp_buf[i];
        const float ax_mms2 = (float)p->ax_raw * acc_scale;
        const float ay_mms2 = (float)p->ay_raw * acc_scale;
        snprintf(line, sizeof(line), "%u,%u,%.1f,%d,%d,%d,%d,%d,%+.2f,%+.1f,%.0f,%.0f\r\n",
                 (unsigned)p->t_ms, (unsigned)p->phase, (double)p->s_x10 * 0.1,
                 (int)p->v_mms, (int)p->v_l_mms, (int)p->v_r_mms,
                 (int)p->pwm_l, (int)p->pwm_r,
                 (double)p->yaw_x100 * 0.01, (double)p->gz_x10 * 0.1,
                 (double)ax_mms2, (double)ay_mms2);
        UART_Print(line);
    }
    UART_Print("#MAX_PERF_END\r\n");
    MaxPerf_Detach();
    HwTest_BufRelease(HWT_OWNER_MAXPERF);                 // Không có hàm in lại
}
// Móc đầu bước điều khiển (pid.c Motor_Control_Step): 1 = bài test đã tự điều khiển chu kỳ này, bỏ vòng ngoài + PID
static uint8_t MaxPerf_Hook_ISR(void)
{
    if (mp_test_active == 0U) return 0U;
    MaxPerf_Step_ISR();
    return 1U;
}

// ===== BÀI TEST DÒ TOÀN BỘ TẤT CẢ CÁC Ô TRONG MAP LẶP LIÊN TỤC (03/12/2026) =====
#define FE_GRID             33U       // Lưới tương đối 33x33 tâm (16,16): đổi gốc ở bất kỳ ô nào trong map 16x16 vẫn dư +-16 ô 4 phía
#define FE_ORIGIN           16U
#define FE_CELLS            (FE_GRID * FE_GRID)
#define FE_DIST_INF         0xFFFFU
#define FE_SENSE_BEFORE_MM  115.0f    // Đọc tường sớm 115 mm trước tâm ô (đồng bộ MAZE_SENSE_BEFORE_MM, 105 -> 130 ngày 12/12/2026,
                                      // 130 -> 115 ngày 13/12/2026)
#define FE_FRONT_FAR_MM     200.0f    // Ở điểm đọc 115 mm: mũi - tường (TB 2 mắt) < 200 mm = có tường trước (có 129 / không 309)
#define FE_FRONT_NEAR_MM    51.0f     // Đứng ở tâm ô: < 51 mm = có tường trước (= MAZE_FRONT_NEAR_MM). 12/12/2026: IR -> mm
                                      // (94 ~ IR cũ 700); 13/12/2026: 94 -> 51 đồng bộ MAZE_FRONT_NEAR_MM (IR 1500)
#define FE_STOP_SHORT_MM    10.0f     // Dừng sớm 10 mm trước tâm ô có tường trước để quay tại chỗ không quệt mũi

typedef struct {
    uint8_t  walls[FE_GRID][FE_GRID];     // Bit 0..3: tường N,E,S,W; Bit 4..7: đã biết N,E,S,W
    uint8_t  visited[FE_GRID][FE_GRID];   // 1: đã đi tới ô này (hoặc ngoài biên bảo vệ)
    uint16_t dist[FE_GRID][FE_GRID];      // Khoảng cách BFS tới ô chưa thăm gần nhất
    uint16_t queue[FE_CELLS];
} FullExploreCtx;
HWT_ASSERT_FITS(FullExploreCtx, 1);   // Chỉ luồng chính dùng (ngắt không chạm)

static const int8_t fe_dx[4] = { 0, 1, 0, -1 };
static const int8_t fe_dy[4] = { 1, 0, -1, 0 };
static uint8_t fe_left(uint8_t h)     { return (uint8_t)((h + 3U) & 3U); }
static uint8_t fe_right(uint8_t h)    { return (uint8_t)((h + 1U) & 3U); }
static uint8_t fe_back(uint8_t h)     { return (uint8_t)((h + 2U) & 3U); }
static uint8_t fe_wbit(uint8_t d)     { return (uint8_t)(1U << d); }
static uint8_t fe_kbit(uint8_t d)     { return (uint8_t)(0x10U << d); }
static uint8_t fe_step_x(uint8_t x, uint8_t h, uint8_t k) { return (uint8_t)((int16_t)x + (int16_t)fe_dx[h] * (int16_t)k); }
static uint8_t fe_step_y(uint8_t y, uint8_t h, uint8_t k) { return (uint8_t)((int16_t)y + (int16_t)fe_dy[h] * (int16_t)k); }

static void FE_SetEdge(FullExploreCtx *ctx, uint8_t x, uint8_t y, uint8_t d, uint8_t has_wall)
{
    int16_t nx, ny;
    if ((x >= FE_GRID) || (y >= FE_GRID)) return;
    ctx->walls[x][y] |= fe_kbit(d);
    if (has_wall != 0U) ctx->walls[x][y] |= fe_wbit(d);
    else                ctx->walls[x][y] &= (uint8_t)(~fe_wbit(d));

    nx = (int16_t)x + (int16_t)fe_dx[d];
    ny = (int16_t)y + (int16_t)fe_dy[d];
    if ((nx >= 0) && (ny >= 0) && (nx < (int16_t)FE_GRID) && (ny < (int16_t)FE_GRID)) {
        const uint8_t od = fe_back(d);
        ctx->walls[nx][ny] |= fe_kbit(od);
        if (has_wall != 0U) ctx->walls[nx][ny] |= fe_wbit(od);
        else                ctx->walls[nx][ny] &= (uint8_t)(~fe_wbit(od));
    }
}

static void FE_ResetMap(FullExploreCtx *ctx)
{
    uint8_t x, y;
    memset(ctx, 0, sizeof(FullExploreCtx));
    // Biên bảo vệ ngoài cùng của lưới 33x33: đánh dấu đã thăm + đóng tường biên để BFS không tràn mảng
    for (x = 0U; x < FE_GRID; x++) {
        for (y = 0U; y < FE_GRID; y++) {
            if ((x == 0U) || (x == (FE_GRID - 1U)) || (y == 0U) || (y == (FE_GRID - 1U))) {
                ctx->visited[x][y] = 1U;
                if (y == (FE_GRID - 1U)) FE_SetEdge(ctx, x, y, 0U, 1U);
                if (x == (FE_GRID - 1U)) FE_SetEdge(ctx, x, y, 1U, 1U);
                if (y == 0U)             FE_SetEdge(ctx, x, y, 2U, 1U);
                if (x == 0U)             FE_SetEdge(ctx, x, y, 3U, 1U);
            }
        }
    }
}

// Flood-Fill tới TẤT CẢ các ô chưa thăm (visited == 0). Khi mọi ô liên thông trong map đã đi hết -> dist[rx][ry] == FE_DIST_INF
static void FE_FloodFill(FullExploreCtx *ctx)
{
    uint16_t head = 0U, tail = 0U;
    uint8_t x, y;
    for (x = 0U; x < FE_GRID; x++) {
        for (y = 0U; y < FE_GRID; y++) {
            if (ctx->visited[x][y] == 0U) {
                ctx->dist[x][y] = 0U;
                ctx->queue[tail++] = (uint16_t)(((uint16_t)x << 8U) | (uint16_t)y);
            } else {
                ctx->dist[x][y] = FE_DIST_INF;
            }
        }
    }
    while (head < tail) {
        const uint16_t cur = ctx->queue[head++];
        const uint8_t  cx  = (uint8_t)(cur >> 8U);
        const uint8_t  cy  = (uint8_t)(cur & 0xFFU);
        const uint16_t nd  = (uint16_t)(ctx->dist[cx][cy] + 1U);
        uint8_t d;
        for (d = 0U; d < 4U; d++) {
            if ((ctx->walls[cx][cy] & fe_wbit(d)) == 0U) {
                const int16_t nx = (int16_t)cx + (int16_t)fe_dx[d];
                const int16_t ny = (int16_t)cy + (int16_t)fe_dy[d];
                if ((nx >= 0) && (ny >= 0) && (nx < (int16_t)FE_GRID) && (ny < (int16_t)FE_GRID)) {
                    if (ctx->dist[nx][ny] > nd) {
                        ctx->dist[nx][ny] = nd;
                        ctx->queue[tail++] = (uint16_t)(((uint16_t)nx << 8U) | (uint16_t)ny);
                    }
                }
            }
        }
    }
}

// Chọn hướng giảm khoảng cách nhanh nhất tới ô chưa thăm gần nhất (ưu tiên đi thẳng h -> trái -> phải -> lùi)
static uint8_t FE_BestDir(const FullExploreCtx *ctx, uint8_t x, uint8_t y, uint8_t h)
{
    const uint8_t order[4] = { h, fe_left(h), fe_right(h), fe_back(h) };
    uint16_t best_d = FE_DIST_INF;
    uint8_t  best_h = 0xFFU;
    uint8_t  i;
    for (i = 0U; i < 4U; i++) {
        const uint8_t d = order[i];
        if ((ctx->walls[x][y] & fe_wbit(d)) == 0U) {
            const int16_t nx = (int16_t)x + (int16_t)fe_dx[d];
            const int16_t ny = (int16_t)y + (int16_t)fe_dy[d];
            if ((nx >= 0) && (ny >= 0) && (nx < (int16_t)FE_GRID) && (ny < (int16_t)FE_GRID)) {
                if (ctx->dist[nx][ny] < best_d) {
                    best_d = ctx->dist[nx][ny];
                    best_h = d;
                }
            }
        }
    }
    return best_h;
}

// Đếm số ô đi thẳng liên tiếp theo hướng h từ (x, y)
static uint8_t FE_PlanStraightCells(const FullExploreCtx *ctx, uint8_t x, uint8_t y, uint8_t h)
{
    uint8_t n = 0U;
    uint8_t cx = x, cy = y;
    if ((ctx->walls[cx][cy] & fe_wbit(h)) != 0U) return 0U;
    while (n < 15U) {
        const int16_t nx = (int16_t)cx + (int16_t)fe_dx[h];
        const int16_t ny = (int16_t)cy + (int16_t)fe_dy[h];
        if ((nx <= 0) || (ny <= 0) || (nx >= (int16_t)(FE_GRID - 1U)) || (ny >= (int16_t)(FE_GRID - 1U))) break;
        cx = (uint8_t)nx;
        cy = (uint8_t)ny;
        n++;
        // Nếu ô vừa tới chưa thăm (dist == 0): dừng gộp tại ô này, tới điểm đọc 105 mm của nó sẽ tự gộp nối tiếp
        if (ctx->visited[cx][cy] == 0U) break;
        if ((ctx->walls[cx][cy] & fe_wbit(h)) != 0U) break;
        if (FE_BestDir(ctx, cx, cy, h) != h) break;
    }
    return n;
}

// Điểm hãm về tốc độ vào cua trước ô đầu tiên chưa biết tường trước hoặc ô cuối cần rẽ 90 độ
static void FE_CalcSlowPoint(const FullExploreCtx *ctx, uint8_t x0, uint8_t y0, uint8_t h,
                             uint8_t k, uint8_t want, float v_cmd, float *slow_mm, float *slow_v)
{
    const float vt = fminf(Smooth_Turn_Speed(), v_cmd);
    uint8_t j = (uint8_t)(k + 1U);
    uint8_t found = 0U;
    while ((found == 0U) && (j <= want)) {
        const uint8_t x = fe_step_x(x0, h, j);
        const uint8_t y = fe_step_y(y0, h, j);
        if (j == want) {
            if (ctx->visited[x][y] == 0U) {
                found = 1U;                         // Ô biên chưa thăm: giữ tốc độ vào cua ở điểm đọc để sẵn sàng rẽ / dừng
            } else {
                const uint8_t td = FE_BestDir(ctx, x, y, h);
                if ((td == fe_left(h)) || (td == fe_right(h))) found = 1U;
            }
        } else if ((ctx->walls[x][y] & fe_kbit(h)) == 0U) {
            found = 1U;                             // Chưa biết tường trước của ô j
        }
        if (found == 0U) j++;
    }
    if (((uint8_t)((found != 0U ? j : want) - k) < 2U) &&
        (0.5f * (ref_speed_left + ref_speed_right) <= (vt + 5.0f))) {
        *slow_mm = 0.0f;
        *slow_v  = vt;
    } else if (found != 0U) {
        *slow_mm = (float)j * CURVE_CELL_MM - FE_SENSE_BEFORE_MM;
        *slow_v  = vt;
    } else {
        *slow_mm = 0.0f;
        *slow_v  = 0.0f;
    }
}

// ===== HỖ TRỢ DÒ MAP ĐỒNG NHẤT 100% VỚI MODE 3 & MODE 1 (solving_maze.h + mode_manager.c) =====
#define FE_ALIGN_EVERY_TURNS      0U        // = MAZE_ALIGN_EVERY_TURNS. 11/12/2026 (người dùng): 15 -> 0 = TẮT áp tường định kỳ,
                                            // chỉ lùi ép tường sau khi quay đầu ở ngõ cụt
#define FE_RECOVER_CELLS          2U        // = MAZE_RECOVER_CELLS: lỗi chuyển động -> quên 2 ô gần nhất + sửa hướng lưới, dò tiếp
                                            // (13/12/2026: 5 -> 2 đồng bộ MAZE_RECOVER_CELLS)
#define FE_RECOVER_TURN_MIN_DEG   5.0f      // = MAZE_RECOVER_TURN_MIN_DEG

// Đo mốc trung tâm 2 mắt bên trung bình 200 mẫu x 2 ms (0.4 s) lúc xe đứng yên (giống hệt MM_LedCal_FromStart của MODE 3).
// Nếu không đủ 2 vách hợp lệ: lần đầu (reset_default != 0) về SIDE_WALL_EDGE_MM (44 mm), các vòng sau giữ nguyên mốc cũ như MODE 1.
static void FE_CalibrateCenterRef_Mode3(uint8_t reset_default)
{
    float sum_l = 0.0f, sum_r = 0.0f;
    uint16_t i;
    const uint16_t samples = 200U;
    if (reset_default != 0U) {
        Wall_CenterRef_Default();
    }
    for (i = 0U; i < samples; i++) {
        sum_l += IR_L_MM();
        sum_r += IR_R_MM();
        HAL_Delay(2U);
    }
    {
        const float avg_l = sum_l / (float)samples;
        const float avg_r = sum_r / (float)samples;
        if ((avg_l >= LEDCAL_MIN_MM) && (avg_l <= LEDCAL_MAX_MM) &&
            (avg_r >= LEDCAL_MIN_MM) && (avg_r <= LEDCAL_MAX_MM) &&
            (fabsf((avg_l + avg_r) - 2.0f * SIDE_WALL_EDGE_MM) <= LEDCAL_SUM_TOL_MM)) {
            Wall_CenterRef_Set(avg_l, avg_r);
        }
    }
}

// Ghi nhận 5 ô đọc gần nhất để gỡ lỗi kiểu MODE 1 (quên tường + đánh dấu chưa thăm lại 5 ô đó)
static void FE_RecCell(uint16_t rec[FE_RECOVER_CELLS], uint8_t *rec_n, uint8_t x, uint8_t y)
{
    const uint16_t id = (uint16_t)(((uint16_t)x << 8U) | (uint16_t)y);
    uint8_t pos = *rec_n, i;
    for (i = 0U; i < *rec_n; i++) {
        if (rec[i] == id) { pos = i; break; }
    }
    if (pos == *rec_n) {
        if (*rec_n < FE_RECOVER_CELLS) (*rec_n)++;
        else pos = (uint8_t)(FE_RECOVER_CELLS - 1U);
    }
    while (pos > 0U) {
        rec[pos] = rec[pos - 1U];
        pos--;
    }
    rec[0] = id;
}

static void FE_ForgetRecent(FullExploreCtx *ctx, uint16_t rec[FE_RECOVER_CELLS], uint8_t *rec_n, uint16_t *unique_cells)
{
    uint8_t i, d;
    for (i = 0U; i < *rec_n; i++) {
        const uint8_t cx = (uint8_t)(rec[i] >> 8U);
        const uint8_t cy = (uint8_t)(rec[i] & 0xFFU);
        if ((cx > 0U) && (cx < (FE_GRID - 1U)) && (cy > 0U) && (cy < (FE_GRID - 1U))) {
            if (ctx->visited[cx][cy] != 0U) {
                ctx->visited[cx][cy] = 0U;
                if (*unique_cells > 0U) (*unique_cells)--;
            }
            for (d = 0U; d < 4U; d++) {
                const int16_t nx = (int16_t)cx + (int16_t)fe_dx[d];
                const int16_t ny = (int16_t)cy + (int16_t)fe_dy[d];
                if ((nx > 0) && (nx < (int16_t)(FE_GRID - 1U)) && (ny > 0) && (ny < (int16_t)(FE_GRID - 1U))) {
                    ctx->walls[cx][cy] &= (uint8_t)(~(fe_kbit(d) | fe_wbit(d)));
                    ctx->walls[nx][ny] &= (uint8_t)(~(fe_kbit(fe_back(d)) | fe_wbit(fe_back(d))));
                }
            }
        }
    }
    *rec_n = 0U;
}

void Maze_FullExplore_Loop_Test(float speed_mms)
{
    char line[256];
    FullExploreCtx *ctx;
    const float v_cmd = (speed_mms > 1.0f) ? speed_mms : MAZE_EXPLORE_DEFAULT_MMS;   // Mặc định 800 mm/s = MAZE_SEARCH_SPEED_MMS

    if (!imu_ready) {
        (void)MPU6500_Setup();
    }
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("\r\n#FULL_EXPLORE_ERROR: dong co bi khoa hoac IMU chua san sang!\r\n");
        HAL_Delay(1000U);
        return;
    }
    ctx = (FullExploreCtx *)HwTest_BufAcquire(HWT_OWNER_FULLEXPLORE, (uint32_t)sizeof(FullExploreCtx));   // Vùng đệm chung
    if (ctx == NULL) {
        UART_Print("\r\n#FULL_EXPLORE_ERROR: khong du bo dem RAM!\r\n");
        HAL_Delay(1000U);
        return;
    }

    while (UART_TryRead() >= 0) {}
    snprintf(line, sizeof(line),
             "\r\n=== MAZE FULL EXPLORE LOOP TEST (MODE 1 params, v=%d mm/s, v_cua=%d mm/s, L_cua=%d mm, align=%u) ===\r\n",
             (int)rintf(v_cmd), (int)rintf(Smooth_Turn_SpeedOf(MPROF_SEARCH)),
             (int)rintf(CURVE_ARC_LEN_MM), (unsigned)FE_ALIGN_EVERY_TURNS);
    UART_Print(line);
    UART_Print("Dat xe o TAM o bat ky -> gui 1 ky tu USART (hoac che mat IR trai) de chay (gui 'q' de dung)...\r\n");

    // Chờ kích hoạt bằng USART hoặc che mắt IR trái
    {
        uint8_t hand_seen = 0U;
        uint32_t hand_t0 = 0U;
        while (1) {
            const int ch = UART_TryRead();
            if (ch == 'q' || ch == 'Q') return;
            if (ch >= 0) break;
            if (adc_value[1] > UI_IR_PRESS_RAW) {
                if (hand_seen == 0U) {
                    hand_seen = 1U;
                    hand_t0 = HAL_GetTick();
                } else if ((HAL_GetTick() - hand_t0) >= UI_DEBOUNCE_MS) {
                    St_Beep(150U);
                    while (adc_value[1] >= UI_IR_RELEASE_RAW) { HAL_Delay(10U); }
                    break;
                }
            } else {
                hand_seen = 0U;
            }
            HAL_Delay(10U);
        }
    }

    test_override_isr = 1U;
    if (!St_WaitPlaced(800U)) {
        test_override_isr = 0U;
        UART_Print("#FULL_EXPLORE_ABORT: xe chua nam yen tren san!\r\n");
        return;
    }

    // Lưu trạng thái cũ và áp dụng ĐÚNG 100% toàn bộ thông số dò map của MODE 3 / MODE 1 (kể cả khi APP_MAZE = 0)
    const uint8_t prof_saved = Motion_GetProfile();
    const uint8_t wc_saved   = wall_center;
    const uint8_t wg_saved   = wall_guard;
    const uint8_t wa_saved   = wall_avoid_enable;
    const uint8_t wf_saved   = wall_frame_enable;
    const uint8_t pe_saved   = post_edge_enable;

    Motion_SetProfile(MPROF_SEARCH);                      // Hồ sơ dò map MODE 1 (decel=3400, ramp=3800, cua khóa 400/342/400)
    wall_center       = 1U;                               // FEAT_WALL_PID = 1
    wall_guard        = 1U;                               // Bảo vệ tường trước + tránh sát vách
    wall_avoid_enable = 1U;                               // FEAT_WALL_AVOID = 1
    wall_frame_enable = 1U;                               // Sửa hệ hướng gyro dọc vách bên như bản HSM
    post_edge_enable  = 1U;                               // Hiệu chỉnh dọc Encoder theo cạnh mất tường

    Motion_Begin();                                       // Zero gyro Z (0.5 s) + đặt gốc ban đầu
    FE_CalibrateCenterRef_Mode3(1U);                      // Đo mốc LED giữa ô trung bình 200 mẫu như MODE 3
    St_Beep(250U);

    // Vòng lặp vô tận các lượt quét toàn bộ map (mỗi lần quét hết 100% ô -> quay đầu 180 -> đặt gốc mới -> quét lại)
    uint8_t init_back_wall = 0U;                          // Từ vòng 2 trở đi: ghi nhớ nếu sau lưng có tường từ lần quay 180 vòng trước
    for (uint32_t round = 1U; ; round++) {
        uint8_t  rx = FE_ORIGIN, ry = FE_ORIGIN, rh = 0U; // Gốc mới (0,0) tương ứng (FE_ORIGIN, FE_ORIGIN) hướng Bắc
        uint8_t  turns_since_align = 0U;                  // Đếm số lần rẽ 90 độ liên tiếp chưa áp tường (đủ 15 mới áp tường)
        uint16_t rec_cells[FE_RECOVER_CELLS];
        uint8_t  rec_n = 0U;
        uint16_t unique_cells = 0U;
        uint8_t  stop_all = 0U;

        FE_ResetMap(ctx);
        if (init_back_wall != 0U) {
            FE_SetEdge(ctx, FE_ORIGIN, FE_ORIGIN, 2U, 1U);
        }
        post_edge_fixes  = 0U;
        wall_frame_fixes = 0U;

        while (stop_all == 0U) {
            int ch = UART_TryRead();
            if ((ch == 'q') || (ch == 'Q')) {
                stop_all = 1U;
                break;
            }
            if (robot_lifted != 0U) {
                Motor_Stop();
                UART_Print("#FULL_EXPLORE_PAUSED: xe bi nhac, dat lai dung o va huong de tiep tuc...\r\n");
                while (robot_lifted != 0U) {
                    ch = UART_TryRead();
                    if ((ch == 'q') || (ch == 'Q')) { stop_all = 1U; break; }
                    HAL_Delay(20U);
                }
                if (stop_all != 0U) break;
                (void)St_WaitPlaced(1200U);
                Motion_Begin();
            }

            // 1. Đứng tại tâm ô (rx, ry): đọc tường 3 phía & đánh dấu đã thăm (giống Decide của solving_maze.c)
            {
                const float front_mm = IR_F_RawToMM(0.5f * (IR_FL_Filt() + IR_FR_Filt()));   // TB 2 mắt -> mm
                FE_SetEdge(ctx, rx, ry, fe_left(rh),  (uint8_t)(IR_L_MM() <= WALL_SIDE_PRESENT_MM));
                FE_SetEdge(ctx, rx, ry, fe_right(rh), (uint8_t)(IR_R_MM() <= WALL_SIDE_PRESENT_MM));
                FE_SetEdge(ctx, rx, ry, rh,           (uint8_t)(front_mm < FE_FRONT_NEAR_MM));
                FE_RecCell(rec_cells, &rec_n, rx, ry);
                if (ctx->visited[rx][ry] == 0U) {
                    ctx->visited[rx][ry] = 1U;
                    unique_cells++;
                }
            }

            // 2. Tính Flood-Fill tới mọi ô chưa thăm
            FE_FloodFill(ctx);

            // 3. Nếu không còn đường tới bất kỳ ô chưa thăm nào -> ĐÃ ĐI HẾT TẤT CẢ CÁC Ô TRONG MAP!
            if (ctx->dist[rx][ry] == FE_DIST_INF) {
                const uint8_t has_front = (uint8_t)((ctx->walls[rx][ry] & fe_wbit(rh)) != 0U);
                const float u_deg = (IR_L_MM() >= IR_R_MM()) ? 180.0f : -180.0f;   // MAZE_UTURN_PICK_SIDE = 1

                St_Beep(200U);
                HAL_Delay(120U);
                St_Beep(200U);
                snprintf(line, sizeof(line),
                         "#ROUND_%lu_DONE: da di het %u o trong map (PostEdge=%u, WallFrame=%u) -> Quay dau & dat goc moi!\r\n",
                         (unsigned long)round, (unsigned)unique_cells, (unsigned)post_edge_fixes, (unsigned)wall_frame_fixes);
                UART_Print(line);

                // Đúng cơ chế MODE 3/1: tắt Wall_Align trước; quay đầu 180 độ -> nếu có tường sau lưng thì Back_Align chuẩn tâm ô
                (void)Turn_Angle(u_deg);
                if ((has_front != 0U) && (robot_lifted == 0U)) {
                    post_edge_enable = 0U;
                    (void)Back_Align();
                    post_edge_enable = 1U;
                }
                init_back_wall = has_front;
                HAL_Delay(150U);

                // Đặt vị trí & hướng hiện tại làm gốc mới, coi như bắt đầu lại chương trình từ đầu!
                if (robot_lifted == 0U) {
                    Motion_Begin();
                    FE_CalibrateCenterRef_Mode3(0U);      // Có đủ 2 vách thì cập nhật mốc giữa ô, không thì giữ mốc cũ như MODE 1
                    St_Beep(300U);
                }
                break;                                    // Sang round + 1 với bản đồ trắng tại gốc mới
            }

            // 3b. Lùi ép tường sau định kỳ sau mỗi 15 lần rẽ 90 độ liên tiếp chưa áp tường nếu trước mặt có tường (MAZE_ALIGN_EVERY_TURNS = 15)
            if ((FE_ALIGN_EVERY_TURNS > 0U) && (turns_since_align >= FE_ALIGN_EVERY_TURNS) &&
                ((ctx->walls[rx][ry] & fe_wbit(rh)) != 0U)) {
                const float u_deg = (IR_L_MM() >= IR_R_MM()) ? 180.0f : -180.0f;
                if (Turn_Angle(u_deg) != 0U) {
                    rh = fe_back(rh);
                    post_edge_enable = 0U;
                    (void)Back_Align();
                    post_edge_enable = 1U;
                    turns_since_align = 0U;
                } else if (robot_lifted == 0U) {
                    const float fix = Motion_RecoverHeading(FE_RECOVER_TURN_MIN_DEG);
                    if (fix != 0.0f) (void)Turn_Angle(fix);
                }
                continue;
            }

            // 4. Chọn hướng đi tiếp theo
            {
                const uint8_t d = FE_BestDir(ctx, rx, ry, rh);
                if (d == 0xFFU) {
                    ctx->dist[rx][ry] = FE_DIST_INF;
                    continue;
                }
                if (d != rh) {
                    const uint8_t rel = (uint8_t)((d + 4U - rh) & 3U);
                    uint8_t turn_ok;
                    if (rel == 2U) {                      // Ngõ cụt: quay đầu 180 độ + Back_Align (MAZE_BACK_ALIGN_ON_UTURN = 1)
                        const uint8_t has_fw = (uint8_t)((ctx->walls[rx][ry] & fe_wbit(rh)) != 0U);
                        const float u_deg = (IR_L_MM() >= IR_R_MM()) ? 180.0f : -180.0f;
                        turn_ok = Turn_Angle(u_deg);
                        rh = fe_back(rh);
                        if ((turn_ok != 0U) && (has_fw != 0U)) {
                            post_edge_enable = 0U;
                            (void)Back_Align();
                            post_edge_enable = 1U;
                            turns_since_align = 0U;
                        }
                    } else {                              // Rẽ tại chỗ 90 độ
                        turn_ok = Turn_Angle((rel == 3U) ? 90.0f : -90.0f);
                        rh = d;
                        turns_since_align++;
                    }
                    if ((turn_ok == 0U) && (robot_lifted == 0U)) {   // Gỡ lỗi như MODE 1
                        HAL_Delay(300U);
                        FE_ForgetRecent(ctx, rec_cells, &rec_n, &unique_cells);
                        {
                            const float fix = Motion_RecoverHeading(FE_RECOVER_TURN_MIN_DEG);
                            if (fix != 0.0f) (void)Turn_Angle(fix);
                        }
                    }
                    continue;
                }
            }

            // 5. Đi thẳng liên tục nhiều ô + đọc tường động + nối cua cong Curve90
            {
                uint8_t  st_x0 = rx, st_y0 = ry, st_h = rh;
                uint8_t  st_cells = FE_PlanStraightCells(ctx, st_x0, st_y0, st_h);
                uint8_t  st_sensed = 0U, st_curving = 0U;
                uint8_t  ch_k = 0U, ch_h = 0U, ch_cells = 0U, ch_exits = 0U;
                float    slow_mm = 0.0f, slow_v = 0.0f, dist_cmd;
                uint32_t seg_t0 = HAL_GetTick();

                if (st_cells == 0U) st_cells = 1U;
                FE_CalcSlowPoint(ctx, st_x0, st_y0, st_h, 0U, st_cells, v_cmd, &slow_mm, &slow_v);
                dist_cmd = (float)st_cells * CURVE_CELL_MM;
                if ((ctx->walls[fe_step_x(st_x0, st_h, st_cells)][fe_step_y(st_y0, st_h, st_cells)] & fe_wbit(st_h)) != 0U) {
                    dist_cmd -= FE_STOP_SHORT_MM;
                }
                if (!Move_Straight_Begin(dist_cmd, v_cmd)) {
                    HAL_Delay(20U);
                    continue;
                }
                Move_Straight_SetSlowPoint(slow_mm, slow_v);

                while (Motion_Status() == MOTION_STATUS_RUNNING) {
                    ch = UART_TryRead();
                    if ((ch == 'q') || (ch == 'Q')) {
                        Motor_Stop();
                        stop_all = 1U;
                        break;
                    }
                    if (robot_lifted != 0U) {
                        Motor_Stop();
                        break;
                    }
                    if ((HAL_GetTick() - seg_t0) > 15000U) {
                        Motor_SetSpeed(0.0f, 0.0f);
                        motion_result = MOTION_TIMEOUT;
                        break;
                    }

                    // 5a. Vừa thoát cung cua nối -> sang đoạn thẳng mới từ ô góc mà không dừng
                    if ((st_curving != 0U) && (Motion_CurveExits() != ch_exits)) {
                        const uint8_t cx = fe_step_x(st_x0, st_h, ch_k);
                        const uint8_t cy = fe_step_y(st_y0, st_h, ch_k);
                        FE_SetEdge(ctx, cx, cy, ch_h, 0U);
                        st_x0      = cx;
                        st_y0      = cy;
                        st_h       = ch_h;
                        st_sensed  = 0U;
                        st_curving = 0U;
                        seg_t0     = HAL_GetTick();
                        FE_FloodFill(ctx);
                        st_cells   = FE_PlanStraightCells(ctx, st_x0, st_y0, st_h);
                        if (st_cells == 0U) st_cells = (ch_cells >= 1U) ? ch_cells : 1U;
                        FE_CalcSlowPoint(ctx, st_x0, st_y0, st_h, 0U, st_cells, v_cmd, &slow_mm, &slow_v);
                        dist_cmd = (float)st_cells * CURVE_CELL_MM;
                        if ((ctx->walls[fe_step_x(st_x0, st_h, st_cells)][fe_step_y(st_y0, st_h, st_cells)] & fe_wbit(st_h)) != 0U) {
                            dist_cmd -= FE_STOP_SHORT_MM;
                        }
                        Move_Straight_SetTarget(dist_cmd);
                        Move_Straight_SetSlowPoint(slow_mm, slow_v);
                    }
                    if (st_curving != 0U) {
                        continue;
                    }

                    // 5b. Đọc tường từng ô ở 105 mm trước tâm ô k -> gộp thẳng hoặc nối cua cong Curve90
                    while ((st_curving == 0U) && (st_sensed < st_cells) &&
                           (Move_Straight_Traveled() >= (((float)st_sensed + 1.0f) * CURVE_CELL_MM - FE_SENSE_BEFORE_MM))) {
                        const uint8_t k  = (uint8_t)(st_sensed + 1U);
                        const uint8_t cx = fe_step_x(st_x0, st_h, k);
                        const uint8_t cy = fe_step_y(st_y0, st_h, k);
                        uint8_t want = k;
                        st_sensed = k;

                        FE_SetEdge(ctx, cx, cy, fe_left(st_h),  (uint8_t)(IR_L_MM() <= WALL_SIDE_PRESENT_MM));
                        FE_SetEdge(ctx, cx, cy, fe_right(st_h), (uint8_t)(IR_R_MM() <= WALL_SIDE_PRESENT_MM));
                        FE_SetEdge(ctx, cx, cy, st_h,           (uint8_t)(IR_F_RawToMM(0.5f * (IR_FL_Filt() + IR_FR_Filt())) < FE_FRONT_FAR_MM));
                        FE_RecCell(rec_cells, &rec_n, cx, cy);
                        if (ctx->visited[cx][cy] == 0U) {
                            ctx->visited[cx][cy] = 1U;
                            unique_cells++;
                        }

                        FE_FloodFill(ctx);
                        if ((FE_ALIGN_EVERY_TURNS > 0U) && (turns_since_align >= FE_ALIGN_EVERY_TURNS) &&
                            ((ctx->walls[cx][cy] & fe_wbit(st_h)) != 0U)) {
                            // Đủ 15 lần rẽ liên tiếp chưa áp tường và ô k có tường trước: dừng ở tâm ô k để lùi ép tường căn lại như MODE 1
                            want = k;
                        } else if (ctx->dist[cx][cy] != FE_DIST_INF) {
                            const uint8_t nd = FE_BestDir(ctx, cx, cy, st_h);
                            if (nd == st_h) {
                                want = (uint8_t)(k + FE_PlanStraightCells(ctx, cx, cy, st_h));
                            } else if ((nd == fe_left(st_h)) || (nd == fe_right(st_h))) {
                                const uint8_t m = FE_PlanStraightCells(ctx, cx, cy, nd);
                                if (m >= 1U) {
                                    const int8_t tdir = (nd == fe_left(st_h)) ? 1 : -1;
                                    const uint8_t ex0 = Motion_CurveExits();
                                    if (Move_Straight_ChainTurn(tdir, (float)k * CURVE_CELL_MM, (float)m * CURVE_CELL_MM) != 0U) {
                                        ch_exits   = ex0;
                                        ch_k       = k;
                                        ch_h       = nd;
                                        ch_cells   = m;
                                        st_curving = 1U;
                                        turns_since_align++;
                                        seg_t0     = HAL_GetTick();
                                        break;
                                    }
                                }
                            }
                        }
                        st_cells = want;
                        FE_CalcSlowPoint(ctx, st_x0, st_y0, st_h, k, st_cells, v_cmd, &slow_mm, &slow_v);
                        dist_cmd = (float)st_cells * CURVE_CELL_MM;
                        if ((ctx->walls[fe_step_x(st_x0, st_h, st_cells)][fe_step_y(st_y0, st_h, st_cells)] & fe_wbit(st_h)) != 0U) {
                            dist_cmd -= FE_STOP_SHORT_MM;
                        }
                        Move_Straight_SetTarget(dist_cmd);
                        Move_Straight_SetSlowPoint(slow_mm, slow_v);
                    }
                }

                if (stop_all != 0U) break;

                // 5c. Đoạn chạy đã dừng hẳn: chốt tọa độ ô thực tế theo quãng đã đi + xử lý gỡ lỗi MODE 1 nếu có
                {
                    const uint8_t mstat = Motion_Status();
                    if ((st_curving != 0U) && (Motion_CurveExits() == ch_exits)) {
                        if (mstat == MOTION_STATUS_CURVE_BLOCKED) {
                            rx = fe_step_x(st_x0, st_h, ch_k);
                            ry = fe_step_y(st_y0, st_h, ch_k);
                            rh = st_h;
                            if (turns_since_align > 0U) turns_since_align--;
                            FE_SetEdge(ctx, rx, ry, ch_h, 1U);
                        } else {
                            const float tr = Move_Straight_Traveled();
                            if (tr < (float)ch_k * CURVE_CELL_MM) {
                                int16_t ak = (int16_t)floorf(tr / CURVE_CELL_MM + 0.5f);
                                if (ak < 0) ak = 0;
                                if (ak > (int16_t)ch_k) ak = (int16_t)ch_k;
                                rx = fe_step_x(st_x0, st_h, (uint8_t)ak);
                                ry = fe_step_y(st_y0, st_h, (uint8_t)ak);
                                rh = st_h;
                            } else {
                                rx = fe_step_x(st_x0, st_h, ch_k);
                                ry = fe_step_y(st_y0, st_h, ch_k);
                                rh = ch_h;
                            }
                        }
                    } else {
                        if (st_curving != 0U) {
                            const uint8_t cx = fe_step_x(st_x0, st_h, ch_k);
                            const uint8_t cy = fe_step_y(st_y0, st_h, ch_k);
                            FE_SetEdge(ctx, cx, cy, ch_h, 0U);
                            st_x0     = cx;
                            st_y0     = cy;
                            st_h      = ch_h;
                            st_cells  = ch_cells;
                            st_sensed = 0U;
                        }
                        {
                            int16_t ak = (int16_t)floorf(Move_Straight_Traveled() / CURVE_CELL_MM + 0.5f);
                            if (ak < 0) ak = 0;
                            if (ak > (int16_t)st_cells) ak = (int16_t)st_cells;
                            while (st_sensed > (uint8_t)ak) {
                                const uint8_t ux = fe_step_x(st_x0, st_h, st_sensed);
                                const uint8_t uy = fe_step_y(st_y0, st_h, st_sensed);
                                if (ctx->visited[ux][uy] != 0U) {
                                    ctx->visited[ux][uy] = 0U;
                                    if (unique_cells > 0U) unique_cells--;
                                }
                                st_sensed--;
                            }
                            rx = fe_step_x(st_x0, st_h, (uint8_t)ak);
                            ry = fe_step_y(st_y0, st_h, (uint8_t)ak);
                            rh = st_h;
                        }
                    }
                    if (mstat == MOTION_STATUS_WALL) {
                        FE_SetEdge(ctx, rx, ry, rh, 1U);
                    } else if ((mstat == MOTION_STATUS_FAIL) && (robot_lifted == 0U)) {
                        // Gỡ lỗi chuyển động giống hệt MODE 1: chờ xe đứng yên, quên 5 ô gần nhất, căn lại hướng lưới bội 90 độ
                        HAL_Delay(300U);
                        FE_ForgetRecent(ctx, rec_cells, &rec_n, &unique_cells);
                        {
                            const float fix = Motion_RecoverHeading(FE_RECOVER_TURN_MIN_DEG);
                            if (fix != 0.0f) (void)Turn_Angle(fix);
                        }
                    }
                }
            }
        }

        if (stop_all != 0U) {
            break;
        }
    }

    Motor_Stop();
    Motion_SetProfile(prof_saved);
    wall_center       = wc_saved;
    wall_guard        = wg_saved;
    wall_avoid_enable = wa_saved;
    wall_frame_enable = wf_saved;
    post_edge_enable  = pe_saved;
    test_override_isr = 0U;
    UART_Print("#FULL_EXPLORE_STOPPED\r\n");
}

void Back_Align_Test(uint8_t runs)
{
    if (!St_HwOk()) return;
    if (runs < 1U) runs = 1U;
    if (runs > STRAIGHT_TEST_MAX_RUNS) runs = STRAIGHT_TEST_MAX_RUNS;
    St_Reset(0U);
    St_Beeps(2U);                                         // Đặt xe ở TÂM 1 ô, tường sau lưng, che mắt IR trái để chạy
    for (uint8_t k = 0U; k < runs; k++) {
        const uint8_t kind = (uint8_t)(k % 3U);           // 0 thường, 1 giả lệch gyro, 2 giả lệch vị trí
        const float inj = ((k / 3U) % 2U == 0U) ? BACK_TEST_YAW_DEG : -BACK_TEST_YAW_DEG;
        StRun *r = St_NewRun(9U, kind, (kind == 1U) ? inj : 0.0f, (kind == 2U) ? BACK_TEST_POS_MM : 0.0f, 1);
        if (r == NULL) break;
        (void)St_WaitButton(CURVE_TEST_WAIT_MS);
        if (!St_WaitPlaced(500U)) { r->skipped = 1U; continue; }
        if (k == 0U) Motion_Begin();                      // Hướng đích = hướng lúc đặt (tường sau = pháp tuyến)
        if (kind == 1U) {                                 // Gyro báo lệch inj: giữ hướng sẽ xoay xe THẬT đi -inj
            __disable_irq();
            yaw_angle += inj / yaw_scale;
            __enable_irq();
        } else if (kind == 2U) {
            (void)Move_Straight(BACK_TEST_POS_MM, 150.0f);
        }
        St_Begin(r);
        const uint32_t t0 = HAL_GetTick();
        uint8_t res = BACK_ALIGN_FAILED;
        st_seg = 1U;
        if (Back_Align_Begin()) {
            while ((res = Back_Align_Poll()) == BACK_ALIGN_BUSY) {
                st_seg = (motion_mode == MOTION_BACK) ? ((ba_phase == BA_APPROACH) ? 1U : 2U) : 3U;
            }
        }
        r->ms = HAL_GetTick() - t0;
        r->ba = *Back_Align_Info();
        r->result = (uint8_t)((res == BACK_ALIGN_OK) ? MOTION_OK : (!r->ba.contact ? MOTION_NO_WALL : motion_result));
        r->max_err = motion_max_err;
        St_End(r, 3U);
        if (robot_lifted) continue;
    }
    St_Finish();
}

// ===== MPU6500 VỚI 1 TƯỜNG (bài 10, Gyro_Wall_Test) =====
// Đứng yên GW_STATIC_MS ngay sau khi áp tường: offset còn dư (theo hướng xe), nhiễu, trôi nửa sau - nửa đầu. Đọc mẫu thô
// imu_raw[6] mỗi lần IMU có mẫu mới (500 Hz)
static void St_GyroStatic(StGyroW *g, uint32_t ms)
{
    const uint32_t t0 = HAL_GetTick();
    const float yaw0 = Robot_Heading();
    const float off0 = gyro_z_offset;     // Chụp offset TRƯỚC 10 s đứng yên (tránh imu_still kéo offset che mất bias_res)
    uint32_t last = imu_sample_count, n = 0U, n_half = 0U;
    double s = 0.0, s2 = 0.0, s_half = 0.0;
    while (HAL_GetTick() - t0 < ms) {
        if (imu_sample_count != last) {
            const double gz = (double)imu_raw[6];
            last = imu_sample_count;
            s += gz;
            s2 += gz * gz;
            n++;
            if (HAL_GetTick() - t0 < ms / 2U) { s_half = s; n_half = n; }
        }
    }
    g->static_s = (float)ms * 0.001f;
    g->yaw_change = Robot_Heading() - yaw0;
    if ((n < 10U) || (n_half == 0U) || (n_half >= n)) return;
    {
        const double mean = s / (double)n, var = s2 / (double)n - mean * mean;
        const double m1 = s_half / (double)n_half, m2 = (s - s_half) / (double)(n - n_half);
        const float k = yaw_scale * (float)YAW_SIGN / 16.4f;      // Thô (LSB) -> độ/s theo hướng xe
        g->bias_res = k * (float)(mean - (double)off0);
        g->noise    = (float)(sqrt((var > 0.0) ? var : 0.0) / 16.4);
        g->drift    = k * (float)(m2 - m1);
        g->samples  = n;
    }
}
static void St_SummaryGyro(const StRun *r, uint8_t k)
{
    const StGyroW *g = &r->gw;
    const BackAlignInfo *b = &r->ba;
    if (r->kind == 0U) {
        St_Outf("Lan %u: DUNG YEN %.0f s sau khi ap tuong (%lu mau IMU) -> %s\r\n", (unsigned)(k + 1U), (double)g->static_s,
                (unsigned long)g->samples, St_ResultStr(r));
        St_Outf("  Offset gyro Z con du %+.4f do/s (theo huong xe) | nhieu %.3f do/s | troi nua sau - nua dau %+.4f do/s | "
                "yaw doi %+.3f do (dung yen thi yaw bi giu)\r\n", (double)g->bias_res, (double)g->noise, (double)g->drift,
                (double)g->yaw_change);
        St_Outf("  Moc ap tuong: %s, gyro lech %+.2f do, xoay khi can %+.2f do (gyro) / %+.2f do (encoder)\r\n",
                (b->result == BACK_ALIGN_OK) ? "OK" : "HONG", (double)b->gyro_err_deg, (double)b->push_rot_deg,
                (double)b->pivot_enc_deg);
        return;
    }
    St_Outf("Lan %u: QUAY TAI CHO %s %u vong o %.0f do/s (lan %u) -> %s, quay %.2f s, ca lan %.1f s\r\n", (unsigned)(k + 1U),
            (r->dir > 0) ? "TRAI" : "PHAI", (unsigned)g->turns, (double)g->rate, (unsigned)g->rep, St_ResultStr(r),
            (double)(g->spin_ms * 0.001f), (double)(g->move_ms * 0.001f));
    if (!b->contact) return;
    St_Outf("  Can: ep 2 banh %.0f ms, PWM toi %.0f | %s\r\n", (double)b->push_ms, (double)b->pivot_pwm,
            b->snapped ? "da dat lai huong" : "KHONG dat lai huong");
    St_Outf("  Ap tuong lai: gyro sai %+.3f do tren %+.0f do that -> gyro doc x %.5f | can: xoay %+.2f do (gyro) / %+.2f do "
            "(encoder), ep %.0f ms | offset %.3f -> %.3f do/s\r\n", (double)b->gyro_err_deg,
            (double)(360.0f * (float)g->turns * (float)r->dir),
            (double)(1.0f + b->gyro_err_deg / (360.0f * (float)g->turns * (float)r->dir)), (double)b->push_rot_deg,
            (double)b->pivot_enc_deg, (double)b->push_ms, (double)b->bias_old_dps, (double)b->bias_new_dps);
    St_FalseContact(b);
}
static void St_TableGyro(void)
{
    static const float rates[GW_N_RATES] = GW_RATES;
    float se[GW_N_RATES][2], se2[GW_N_RATES][2], st[GW_N_RATES][2];
    uint8_t n[GW_N_RATES][2], turns = GW_TURNS, n_eps = 0U;
    float eps_sum = 0.0f, eps_min = 1.0f, eps_max = -1.0f;
    memset(se, 0, sizeof(se)); memset(se2, 0, sizeof(se2)); memset(st, 0, sizeof(st)); memset(n, 0, sizeof(n));
    St_Out("ST_SUM,=== MPU6500 VOI 1 TUONG: ap tuong -> quay tai cho dung 360 do x n -> ap tuong lai, gyro sai bao nhieu ===\r\n");
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        if ((r->test == 10U) && (r->kind == 0U)) {
            St_Outf("ST_SUM,Dung yen %.0f s: offset con du %+.4f do/s, nhieu %.3f do/s, troi %+.4f do/s\r\n",
                    (double)r->gw.static_s, (double)r->gw.bias_res, (double)r->gw.noise, (double)r->gw.drift);
        }
    }
    St_Out("ST_SUM,Toc_do Chieu Lan  Quay_s  Ca_lan_s  Gyro_sai  Gyro_doc_x  Xoay_can_gyro Xoay_can_enc  Ket_qua\r\n");
    for (uint8_t k = 0U; k < st_nruns; k++) {
        const StRun *r = &st_runs[k];
        const StGyroW *g = &r->gw;
        const BackAlignInfo *b = &r->ba;
        if ((r->test != 10U) || (r->kind != 1U)) continue;
        const float tot = 360.0f * (float)g->turns * (float)r->dir;
        const uint8_t bad = (uint8_t)(fabsf(b->push_rot_deg) > ST_BAD_ROT_DEG);
        St_Outf("ST_SUM,%6.0f %-5s %3u %7.2f %9.1f %+9.3f %11.5f %+14.2f %+12.2f  %s%s\r\n", (double)g->rate,
                (r->dir > 0) ? "TRAI" : "PHAI", (unsigned)g->rep, (double)(g->spin_ms * 0.001f), (double)(g->move_ms * 0.001f),
                (double)b->gyro_err_deg, (double)(1.0f + b->gyro_err_deg / tot), (double)b->push_rot_deg,
                (double)b->pivot_enc_deg, St_ResultStr(r), bad ? " | CAN NGHI LOI (loai)" : "");
        if ((r->result == (uint8_t)MOTION_OK) && !bad) {
            for (uint8_t i = 0U; i < GW_N_RATES; i++) {
                if (fabsf(rates[i] - g->rate) < 0.5f) {
                    const uint8_t w = (r->dir > 0) ? 0U : 1U;
                    se[i][w] += b->gyro_err_deg;
                    se2[i][w] += b->gyro_err_deg * b->gyro_err_deg;
                    st[i][w] += g->move_ms * 0.001f;
                    n[i][w]++;
                    turns = g->turns;
                }
            }
        }
    }
    St_Out("ST_SUM,gyro_sai = huong gyro luc ap tuong lai - huong that (phap tuyen tuong + 360 x n). Gyro_doc_x > 1: gyro doc du\r\n");
    St_Outf("ST_SUM,CAN NGHI LOI: than xoay > %.1f do khi ep (luc ep vat xe lech khoi vuong), khong tinh vao TB\r\n",
            (double)ST_BAD_ROT_DEG);
    for (uint8_t i = 0U; i < GW_N_RATES; i++) {
        if ((n[i][0] == 0U) || (n[i][1] == 0U)) continue;
        const float ml = se[i][0] / (float)n[i][0], mr = se[i][1] / (float)n[i][1];
        const float sl = sqrtf(fmaxf(se2[i][0] / (float)n[i][0] - ml * ml, 0.0f));
        const float sr = sqrtf(fmaxf(se2[i][1] / (float)n[i][1] - mr * mr, 0.0f));
        const float eps = (mr - ml) / (720.0f * (float)turns);        // YAW_SCALE moi = cu x (1 + eps)
        const float tmean = 0.5f * (st[i][0] / (float)n[i][0] + st[i][1] / (float)n[i][1]);
        const float eps_l = -ml / (360.0f * (float)turns);
        const float eps_r =  mr / (360.0f * (float)turns);
        St_Outf("ST_SUM,%.0f do/s: trai %+.3f (lech chuan %.3f, YAW_SCALE_LEFT~%.5f), phai %+.3f (%.3f, YAW_SCALE_RIGHT~%.5f) -> do nhay sai %+.3f %%, troi chung %+.3f do "
                "= %+.4f do/s\r\n", (double)rates[i], (double)ml, (double)sl, (double)(yaw_scale_left * yaw_scale / (1.0f - eps_l)),
                (double)mr, (double)sr, (double)(yaw_scale_right * yaw_scale / (1.0f - eps_r)), (double)(-100.0f * eps),
                (double)(0.5f * (ml + mr)), (double)((tmean > 0.1f) ? 0.5f * (ml + mr) / tmean : 0.0f));
        eps_sum += eps;
        if (eps < eps_min) eps_min = eps;
        if (eps > eps_max) eps_max = eps;
        n_eps++;
    }
    if (n_eps > 0U) {
        const float eps = eps_sum / (float)n_eps;
        St_Outf("ST_SUM,=> YAW_SCALE goi y = %.5f / (1 - (%+.5f)) = %.5f (TB %u toc do; chep vao pid.h)\r\n", (double)yaw_scale,
                (double)eps, (double)(yaw_scale / (1.0f - eps)), (unsigned)n_eps);
        St_Outf("ST_SUM,Do nhay doi theo toc do quay: %.3f %% (lon nhat - nho nhat). < 0.1 %%: tuyen tinh, 1 YAW_SCALE la du\r\n",
                (double)(100.0f * (eps_max - eps_min)));
    } else {
        St_Out("ST_SUM,Can moi toc do co it nhat 1 lan TRAI va 1 lan PHAI chay xong moi tach duoc do nhay / troi\r\n");
    }
    St_Out("ST_SUM,Troi chung (cung dau 2 chieu) = offset gyro con du x thoi gian chay (so voi dong 'Dung yen' o tren) hoac\r\n");
    St_Out("ST_SUM,  duoi xe khong vuong / can tuong lech deu. Lech chuan = do lap lai cua can tuong + gyro\r\n");
}
void Gyro_Wall_Test(uint8_t reps)
{
    static const float rates[GW_N_RATES] = GW_RATES;
    uint8_t ok = 1U;
    if (!St_HwOk()) return;
    if (reps < 1U) reps = 1U;
    if (reps > 3U) reps = 3U;                             // 1 + 3 x 3 x 2 = 19 lần <= ST_MAX_RUNS
    St_Reset(1U);
    test_override_isr = 1U;                               // Cho phép chạy cả khi APP_MAZE = 1
    const uint8_t wc_saved = wall_center;
    const uint8_t wa_saved = wall_avoid_enable;
    const uint8_t wg_saved = wall_guard;
    const uint8_t wf_saved = wall_frame_enable;
    const uint8_t pe_saved = post_edge_enable;
    wall_center = 0U;
    wall_avoid_enable = 0U;
    wall_guard = 0U;
    wall_frame_enable = 0U;
    post_edge_enable = 0U;
    St_Beeps(2U);                                         // Đặt xe đuôi áp tường, che mắt IR trái để chạy
    (void)St_WaitButton(CURVE_TEST_WAIT_MS);
    if (St_WaitPlaced(500U)) {
        Motion_Begin();
        (void)Move_Straight(CURVE_TEST_SQ_PRE_MM, 150.0f);       // Đuôi đang áp tường: tiến ra rồi lùi chạm làm mốc
        ok = Back_Align();
        if (!ok) St_Beeps(3U);
        {
            StRun *r = St_NewRun(10U, 0U, 0.0f, 0.0f, 1);
            if (r != NULL) {
                r->decim = GW_DECIM;
                r->ba = *Back_Align_Info();
                St_Begin(r);
                St_GyroStatic(&r->gw, GW_STATIC_MS);
                r->result = (uint8_t)(ok ? MOTION_OK : MOTION_NO_WALL);
                St_End(r, 0U);
            }
        }
        for (uint8_t rep = 0U; ok && (rep < reps); rep++) {
            for (uint8_t i = 0U; ok && (i < GW_N_RATES); i++) {
                for (uint8_t j = 0U; ok && (j < 2U); j++) {
                    const int8_t d = (j == 0U) ? 1 : -1;
                    StRun *r = St_NewRun(10U, 1U, rates[i], (float)GW_TURNS, d);
                    if (r == NULL) { ok = 0U; break; }
                    r->decim = GW_DECIM;
                    r->gw.rate = rates[i];
                    r->gw.turns = GW_TURNS;
                    r->gw.rep = (uint8_t)(rep + 1U);
                    St_Begin(r);
                    const uint32_t t0 = HAL_GetTick();
                    st_seg = 1U;
                    uint8_t m = Move_Straight(GW_SPIN_FWD_MM, 150.0f);   // Ra xa tường cho đủ chỗ quay
                    st_seg = 2U;
                    if (m) {
                        const uint32_t ts = HAL_GetTick();
                        turn_speed_dps = rates[i];
                        m = Turn_Angle((float)d * 360.0f * (float)GW_TURNS);
                        turn_speed_dps = TURN_SPEED_DPS;
                        r->gw.spin_ms = (float)(HAL_GetTick() - ts);
                    }
                    st_seg = 3U;
                    if (m) m = Move_Straight(-(GW_SPIN_FWD_MM - 20.0f), 150.0f); // Lùi chừa 20 mm trước khi Back_Align áp tường
                    if (m) m = Back_Align();                             // Áp tường lại: hướng thật = mốc + 360 x n
                    r->ba = *Back_Align_Info();
                    r->gw.move_ms = (float)(HAL_GetTick() - t0);
                    r->result = (uint8_t)(m ? MOTION_OK : ((motion_result == MOTION_OK) ? MOTION_ABORT : motion_result));
                    if (m == 0U && !r->ba.contact && (r->ba.result != 0U)) r->result = (uint8_t)MOTION_NO_WALL;
                    St_End(r, 3U);
                    if (!m) {
                        St_Beeps(3U);                     // Xe không còn ở tường: dừng bài
                        ok = 0U;
                    } else {
                        HAL_Delay(500U);
                    }
                }
            }
        }
    }
    turn_speed_dps    = TURN_SPEED_DPS;
    wall_center       = wc_saved;
    wall_avoid_enable = wa_saved;
    wall_guard        = wg_saved;
    wall_frame_enable = wf_saved;
    post_edge_enable  = pe_saved;
    St_Finish();
    test_override_isr = 0U;
}

void Curve_Test(int8_t dir, uint8_t cells, uint8_t grip_runs, uint8_t curve_runs)
{
    if (!St_HwOk()) return;
    if (cells < 1U) cells = 1U;
    if (cells > 3U) cells = 3U;
    if (grip_runs > CURVE_TEST_MAX_LEVELS) grip_runs = CURVE_TEST_MAX_LEVELS;
    if (curve_runs > CURVE_TEST_MAX_LEVELS) curve_runs = CURVE_TEST_MAX_LEVELS;
    St_Reset(1U);
    st_cells = cells;
    const uint8_t wc_saved = wall_center;
    wall_center = STRAIGHT_TEST_WALL_CENTER;             // Sàn trống: không cân giữa ô theo IR ở đoạn ra cua
    // ----- Phần A: độ bám (quay tại chỗ hiệu chỉnh gia tốc kế + vòng tròn đều) -----
    if (grip_runs > 0U) {
        const float h = 0.5f * TRACK_WIDTH_MM, R = CURVE_TEST_GRIP_R_MM;
        const float v_spin = CURVE_TEST_SPIN_DPS * DEG2RAD * h;
        uint8_t placed = St_WaitPlaced(STRAIGHT_TEST_PREP_MS);
        if (placed) Motion_Begin();
        for (uint8_t j = 0U; j < 2U; j++) {               // Quay tại chỗ trái rồi phải
            const int8_t d = (j == 0U) ? 1 : -1;
            StRun *r = St_NewRun(7U, 0U, 0.0f, v_spin, d);
            if (r == NULL) break;
            r->decim = CURVE_TEST_GRIP_DECIM;
            if (!placed || ((j > 0U) && !St_WaitPlaced(2000U))) { r->skipped = 1U; continue; }
            St_Circle(r, -(float)d, (float)d, v_spin);
        }
        for (uint8_t k = 0U; k < grip_runs; k++) {
            const float a = CURVE_TEST_GRIP_A0_MMS2 + (float)k * CURVE_TEST_GRIP_DA_MMS2;
            const int8_t d = (dir != 0) ? ((dir > 0) ? 1 : -1) : (((k & 1U) == 0U) ? 1 : -1);
            StRun *r = St_NewRun(7U, 1U, a, sqrtf(a * R), d);
            if (r == NULL) break;
            r->decim = CURVE_TEST_GRIP_DECIM;
            if (!St_WaitPlaced(2000U)) { r->skipped = 1U; continue; }
            St_Circle(r, 1.0f - (float)d * h / R, 1.0f + (float)d * h / R, r->v_cmd);
        }
    }
    // ----- Phần B: hình vuông cua nối, đuôi xe áp tường làm mốc. Mỗi chiều curve_runs lần, mỗi lần CURVE_TEST_SQ_LAPS
    //       vòng -> về A -> đọc -> lùi chạm tường căn (= mốc của lần sau) -> đọc. Trái rồi phải -----
    if (curve_runs > 0U) {
        const float S = (float)cells * CURVE_CELL_MM;
        const uint8_t sc_saved = curve_side_check;
        curve_side_check = CURVE_TEST_SIDE_CHECK;         // Sàn trống: mắt bên đọc vật xa / phản xạ -> hủy cua nhầm
        St_Beeps(2U);                                     // Đặt xe đuôi áp tường, che mắt IR trái để chạy
        for (uint8_t j = 0U; j < 2U; j++) {
            const int8_t d = (j == 0U) ? 1 : -1;
            BackAlignInfo ref;
            if (((dir > 0) && (d < 0)) || ((dir < 0) && (d > 0))) continue;   // dir: 0 cả 2 chiều, 1 trái, -1 phải
            (void)St_WaitButton(CURVE_TEST_WAIT_MS);
            if (!St_WaitPlaced(500U)) continue;
            Motion_Begin();
            // Mốc: đuôi đang áp tường -> tiến một đoạn -> lùi chạm tường: vuông góc, gyro chuẩn, đúng tâm ô A
            (void)Move_Straight(CURVE_TEST_SQ_PRE_MM, 150.0f);
            (void)Back_Align();
            ref = *Back_Align_Info();
            if (ref.result != BACK_ALIGN_OK) St_Beeps(3U);     // Mốc không được (vẫn chạy, báo cáo ghi lại)
            for (uint8_t i = 0U; i < curve_runs; i++) {
                StRun *r = St_NewRun(8U, (d > 0) ? 1U : 2U, CURVE_TEST_SQ_K, CURVE_TEST_VMAX_PER_K * CURVE_TEST_SQ_K, d);
                if (r == NULL) break;
                StSquare *q = &r->sq;
                q->laps = CURVE_TEST_SQ_LAPS;
                q->rep = (uint8_t)(i + 1U);
                q->side = S;
                q->k = CURVE_TEST_SQ_K;
                q->ba0 = ref;                             // Mốc của lần này (lần đầu: căn lúc đầu, sau: căn cuối lần trước)
                r->decim = CURVE_TEST_SQ_DECIM;
                St_IrAvg(&q->irl_s, &q->irr_s, &q->irf_s);
                Curve_SetSpeedScale(q->k);
                St_Begin(r);
                const uint32_t t0 = HAL_GetTick();
                st_seg = 1U;
                q->done = St_SquareLaps(r, d, S, q->laps);
                r->max_err = q->err_max;
                if (!robot_lifted) Motor_SetSpeed(0.0f, 0.0f);
                Curve_SetSpeedScale(1.0f);
                HAL_Delay(300U);
                St_PoseNow(&q->p_along, &q->p_lat);       // Xe tưởng: dừng ở P
                q->p_herr = heading_target - Robot_Heading();
                if (q->done && !robot_lifted) {
                    st_seg = 2U;
                    (void)Move_Straight(-q->exit_final, 200.0f);   // Lùi về A (trên cạnh đầu)
                    HAL_Delay(300U);
                    St_PoseNow(&q->a_along, &q->a_lat);   // Xe tưởng: về đúng A
                    q->a_herr = heading_target - Robot_Heading();
                    St_IrAvg(&q->irl0, &q->irr0, &q->irf0);
                    st_seg = 3U;
                    (void)Back_Align();                   // Thật: lùi chạm tường đo sai số của lần này, rồi sửa
                    r->ba = *Back_Align_Info();
                    HAL_Delay(200U);
                    St_IrAvg(&q->irl1, &q->irr1, &q->irf1);
                }
                r->ms = HAL_GetTick() - t0;
                if (!q->done) {
                    r->result = (uint8_t)((motion_result == MOTION_OK) ? MOTION_ABORT : motion_result);
                } else if (r->ba.result != BACK_ALIGN_OK) {
                    r->result = (uint8_t)(r->ba.contact ? MOTION_TIMEOUT : MOTION_NO_WALL);
                } else {
                    r->result = (uint8_t)MOTION_OK;
                }
                St_End(r, 3U);
                if (r->result != (uint8_t)MOTION_OK) {    // Xe không còn ở tường: thôi chiều này, 3 tiếng bíp
                    St_Beeps(3U);
                    break;
                }
                ref = r->ba;
                HAL_Delay(1000U);
            }
            if (robot_lifted) break;
        }
        curve_side_check = sc_saved;
    }
    Curve_SetSpeedScale(1.0f);
    wall_center = wc_saved;
    St_Finish();
}

// ===== BÀI TEST SÀN GỖ CHO BỘ 7 CUNG CUA C^2 & HÀNH LANG CHÉO ZÍC-ZẮC (09/12/2026, chạy được ở cả APP_MAZE 0 & 1) =====
static uint8_t QTest_RunStraightSeg(float dist_mm, float v_max_mms, float v_end_mms, uint8_t is_diag, float edge_off_mm, uint8_t stop_end)
{
    const float spd = fmaxf(fabsf(v_max_mms), 50.0f);
    const uint32_t to_ms = MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * fmaxf(dist_mm, 1.0f) / fminf(spd, STRAIGHT_VLIM_MIN_MMS));
    float pe_off = 0.5f * CURVE_CELL_MM - edge_off_mm;
    while (pe_off < 0.0f) { pe_off += CURVE_CELL_MM; }
    __disable_irq();
    move_start_mm          = (q_chain_active != 0U) ? (q_next_origin_mm - q_next_ds_corr) : Robot_Distance();
    move_target_mm         = fmaxf(dist_mm, 1.0f);
    move_speed_mms         = spd;
    straight_vlim          = spd;
    straight_vpeak         = 0.5f * (ref_speed_left + ref_speed_right);
    straight_diag_mode     = (uint8_t)(is_diag != 0U);
    straight_diag_edge_off = edge_off_mm;
    straight_pe_off_mm     = (is_diag == 0U) ? pe_off : 0.0f;
    straight_diag_lat_mm   = (is_diag != 0U) ? q_next_lat_mm : 0.0f;
    straight_diag_s_prev   = Robot_Distance() - move_start_mm;
    straight_chain_next    = (uint8_t)(stop_end == 0U);
    q_chain_active         = (uint8_t)(stop_end == 0U);
    q_next_origin_mm       = move_start_mm + move_target_mm;
    q_next_ds_corr         = 0.0f;
    q_next_lat_mm          = 0.0f;
    cv_q_arc               = 0U;
    cv_q_done              = 0U;
    ff_ref_mm              = 0.0f;   // Bài test không có bản đồ: không sửa theo tường trước (FrontFix, 13/12/2026)
    move_slow_mm           = (stop_end == 0U) ? move_target_mm : 0.0f;
    move_slow_v            = (stop_end == 0U) ? fmaxf(v_end_mms, 50.0f) : 0.0f;
    move_wall              = (uint8_t)((is_diag == 0U) && (stop_end != 0U) && (wall_guard != 0U));
    motion_abort_deg       = MOTION_ABORT_DEG;
    PostEdge_Reset();
    DiagPost_Reset();
    __enable_irq();
    if (!Motion_Start(MOTION_STRAIGHT)) return 0U;
    return Motion_Wait(to_ms);
}

static uint8_t QTest_RunArcSeg(CurveType_t type, int8_t dir, float vt_mms)
{
    const CurveSpec_t *sp = Curve_GetSpec(type);
    const float l_arc = 2.0f * sp->l_t_mm + sp->l_c_mm;
    const float vt = (vt_mms > 0.0f) ? vt_mms : Curve_SpecSpeed(type, mp_sel);
    const uint32_t to_ms = MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * l_arc / fmaxf(vt, 100.0f));
    Curve_Params();
    __disable_irq();
    cv_q_arc            = 1U;
    cv_q_type           = (uint8_t)type;
    cv_q_done           = 0U;
    cv_dir              = (dir >= 0) ? 1.0f : -1.0f;
    cv_start            = (q_chain_active != 0U) ? (q_next_origin_mm - q_next_ds_corr) : Robot_Distance();
    cv_L                = l_arc;
    cv_h0               = heading_target;
    cv_s_arc0           = 0.0f;
    cv_s_arc1           = l_arc;
    cv_s_end            = l_arc;
    cv_v_turn           = vt;
    cv_v_entry = cv_v_exit = cv_v_max = cv_v_cap = vt;
    Curve_QueueSelectTab(type, vt);       // Chung với Motion_LoadQueueArc (RUN: bảng riêng từng loại cua, 11/12/2026)
    cv_phase            = CV_ARC;
    cv_s_prev           = Robot_Distance() - cv_start;
    cv_x = cv_xr = cv_yr = 0.0f;
    cv_y = cv_elat       = ((type == CURVE_DS45) || (type == CURVE_DS135) || (type == CURVE_DD90))
                         ? Clamp(straight_diag_lat_mm, 10.0f) : 0.0f;
    cv_wff_f            = 0.0f;
    cv_enc0             = (dist_right_mm - dist_left_mm) / TRACK_WIDTH_MM * RAD2DEG;
    cv_gyro0            = Robot_Heading();
    cv_err_max = cv_elat_max = cv_wheel_max = cv_slip = cv_err_exit = 0.0f;
    straight_diag_mode  = 0U;
    straight_diag_lat_mm = 0.0f;
    straight_chain_next = 0U;
    q_chain_active      = 1U;
    q_next_origin_mm    = cv_start + l_arc;
    q_next_ds_corr      = 0.0f;
    q_next_lat_mm       = 0.0f;
    motion_abort_deg    = (sp->angle_deg > 100.0f) ? (MOTION_ABORT_DEG + 10.0f) : MOTION_ABORT_DEG;
    __enable_irq();
    if (!Motion_Start(MOTION_CURVE)) return 0U;
    return Motion_Wait(to_ms);
}

void Curve7_Single_Test(CurveType_t type, int8_t dir, float speed_scale)
{
    static const char *const cnames[CURVE_COUNT] = {
        "SS90", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90", "SS90_WIDE"
    };
    const CurveSpec_t *sp = Curve_GetSpec(type);
    const float k = (speed_scale > 0.2f) ? speed_scale : 1.0f;
    const uint8_t enter_diag = (uint8_t)((type == CURVE_DS45) || (type == CURVE_DS135) || (type == CURVE_DD90));
    const uint8_t exit_diag  = (uint8_t)((type == CURVE_SD45) || (type == CURVE_SD135) || (type == CURVE_DD90));
    const float lead_in  = (enter_diag ? DIAG_STEP_MM : (0.5f * CURVE_CELL_MM)) + sp->pre_mm;
    const float lead_out = sp->post_mm + (exit_diag ? DIAG_STEP_MM : (0.5f * CURVE_CELL_MM));
    char line[160];
    uint8_t ok;

    if (!St_HwOk()) return;
    snprintf(line, sizeof(line), "\r\n=== CURVE7 SINGLE TEST: %s (%s, scale=%.2f) — che IR trai de chay ===\r\n",
             cnames[(uint8_t)type < (uint8_t)CURVE_COUNT ? (uint8_t)type : 0U], (dir >= 0) ? "TRAI" : "PHAI", (double)k);
    UART_Print(line);
    (void)St_WaitButton(30000U);

    test_override_isr = 1U;
    if (!St_WaitPlaced(800U)) {
        test_override_isr = 0U;
        UART_Print("#CURVE7_ABORT: xe chua nam yen!\r\n");
        return;
    }
    const uint8_t prof_saved = Motion_GetProfile();
    Motion_SetProfile(MPROF_BASE);
    Motion_Begin();
    St_Beep(200U);

    const float vt = k * Curve_SpecSpeed(type, MPROF_BASE);
    const float vmax = fmaxf(vt * 1.25f, 300.0f);
    q_chain_active = 0U;
    q_next_ds_corr = 0.0f;
    uint8_t step = 1U;
    ok = QTest_RunStraightSeg(lead_in, vmax, vt, enter_diag, 0.0f, 0U);
    if (ok) { step = 2U; ok = QTest_RunArcSeg(type, (dir >= 0) ? 1 : -1, vt); }
    if (ok) { step = 3U; ok = QTest_RunStraightSeg(lead_out, vmax, 0.0f, exit_diag, sp->post_mm, 1U); }
    const uint8_t res_code = (uint8_t)motion_result;
    Motor_Stop();

    const float final_herr = heading_target - Robot_Heading();
    Motion_SetProfile(prof_saved);
    straight_diag_mode = straight_chain_next = cv_q_arc = q_chain_active = 0U;
    test_override_isr = 0U;
    St_Beeps(ok ? 2U : 3U);

    snprintf(line, sizeof(line),
             "#CURVE7,%s,dir=%d,vt=%.1f,ok=%u,res=%u,step=%u,err_exit=%+.2f,err_final=%+.2f,elat_max=%.2f,slip=%+.2f,v_whl_max=%.0f\r\n",
             cnames[(uint8_t)type < (uint8_t)CURVE_COUNT ? (uint8_t)type : 0U], (dir >= 0) ? 1 : -1,
             (double)vt, (unsigned)ok, (unsigned)res_code, (unsigned)step, (double)cv_err_exit, (double)final_herr,
             (double)cv_elat_max, (double)cv_slip, (double)cv_wheel_max);
    UART_Print(line);
}

void Diag_Zigzag_Test(uint8_t diag_steps, float v_straight_mms, uint8_t with_dd90)
{
    const CurveSpec_t *sd45 = Curve_GetSpec(CURVE_SD45);
    const CurveSpec_t *ds45 = Curve_GetSpec(CURVE_DS45);
    const CurveSpec_t *dd90 = Curve_GetSpec(CURVE_DD90);
    const uint8_t k_steps = (diag_steps < 1U) ? 2U : diag_steps;
    const float v_st = (v_straight_mms > 200.0f) ? v_straight_mms : 800.0f;
    char line[160];
    uint8_t ok;

    if (!St_HwOk()) return;
    snprintf(line, sizeof(line), "\r\n=== DIAG ZIGZAG TEST: steps=%u, v=%.0f mm/s, dd90=%u — che IR trai de chay ===\r\n",
             (unsigned)k_steps, (double)v_st, (unsigned)with_dd90);
    UART_Print(line);
    (void)St_WaitButton(30000U);

    test_override_isr = 1U;
    if (!St_WaitPlaced(800U)) {
        test_override_isr = 0U;
        UART_Print("#ZIGZAG_ABORT: xe chua nam yen!\r\n");
        return;
    }
    const uint8_t prof_saved = Motion_GetProfile();
    Motion_SetProfile(MPROF_RUN);
    Motion_Begin();
    St_Beep(200U);

    const float v_45 = fminf(Curve_SpecSpeed(CURVE_SD45, MPROF_RUN), v_st);
    const float v_dd = fminf(Curve_SpecSpeed(CURVE_DD90, MPROF_RUN), v_st);
    q_chain_active = 0U;
    q_next_ds_corr = 0.0f;

    // 90 mm từ tâm ô xuất phát tới biên ô + pre(SD45) -> SD45(+1) -> DIAG(k) [-> DD90(-1) -> DIAG(k)] -> DS45(-1/+1) -> 90 mm dừng
    uint8_t step = 1U;
    ok = QTest_RunStraightSeg(0.5f * CURVE_CELL_MM + sd45->pre_mm, v_st, v_45, 0U, 0.0f, 0U);
    if (ok) { step = 2U; ok = QTest_RunArcSeg(CURVE_SD45, 1, v_45); }
    if (with_dd90 != 0U) {
        const float d1 = sd45->post_mm + (float)k_steps * DIAG_STEP_MM + dd90->pre_mm;
        const float d2 = dd90->post_mm + (float)k_steps * DIAG_STEP_MM + ds45->pre_mm;
        if (ok) { step = 3U; ok = QTest_RunStraightSeg(d1, v_st, v_dd, 1U, sd45->post_mm, 0U); }
        if (ok) { step = 4U; ok = QTest_RunArcSeg(CURVE_DD90, -1, v_dd); }
        if (ok) { step = 5U; ok = QTest_RunStraightSeg(d2, v_st, v_45, 1U, dd90->post_mm, 0U); }
        if (ok) { step = 6U; ok = QTest_RunArcSeg(CURVE_DS45, -1, v_45); }
    } else {
        const float d1 = sd45->post_mm + (float)k_steps * DIAG_STEP_MM + ds45->pre_mm;
        if (ok) { step = 3U; ok = QTest_RunStraightSeg(d1, v_st, v_45, 1U, sd45->post_mm, 0U); }
        if (ok) { step = 4U; ok = QTest_RunArcSeg(CURVE_DS45, 1, v_45); }
    }
    if (ok) { step = 7U; ok = QTest_RunStraightSeg(ds45->post_mm + 0.5f * CURVE_CELL_MM, v_st, 0.0f, 0U, 0.0f, 1U); }
    const uint8_t res_code = (uint8_t)motion_result;
    Motor_Stop();

    const float final_herr = heading_target - Robot_Heading();
    Motion_SetProfile(prof_saved);
    straight_diag_mode = straight_chain_next = cv_q_arc = q_chain_active = 0U;
    test_override_isr = 0U;
    St_Beeps(ok ? 2U : 3U);

    snprintf(line, sizeof(line), "#ZIGZAG,steps=%u,dd90=%u,v=%.0f,ok=%u,res=%u,step=%u,herr_final=%+.2f,pe_fixes=%u\r\n",
             (unsigned)k_steps, (unsigned)with_dd90, (double)v_st, (unsigned)ok,
             (unsigned)res_code, (unsigned)step, (double)final_herr, (unsigned)post_edge_fixes);
    UART_Print(line);
}
#endif /* APP_TEST_MOTION */

#if APP_TEST_GYRO_CAL   /* hw_tests.h: Gyro_Spin_Calibrate */
// ===== TỰ HIỆU CHỈNH ĐỘ NHẠY GYRO BẰNG CÁCH QUAY (Gyro_Spin_Calibrate) =====
// Tín hiệu IR (làm mịn 5 mẫu ~7 độ), nhân pol để đỉnh tường luôn là cực ĐẠI (mạch có thể cho giá trị giảm khi gần)
static float Spin_Signal(uint32_t i, uint32_t n, float pol)
{
    uint32_t a = (i >= 2) ? i - 2 : 0, b = (i + 2 < n) ? i + 2 : n - 1;
    float s = 0.0f;
    for (uint32_t j = a; j <= b; j++) s += spin_rec[j].ir;
    return pol * s / (float)(b - a + 1);
}
// Tìm đỉnh tường trong cửa sổ hướng [lo, hi). Vị trí đỉnh = trọng tâm phần tín hiệu trên 70% (chính xác hơn
// lấy 1 mẫu lớn nhất). Trả 1 nếu có đỉnh rõ, nằm trọn trong cửa sổ; h, dd = hướng gyro, chênh quãng 2 bánh tại đỉnh
static uint8_t Spin_FindPeak(uint32_t n, float lo, float hi, float pol, float *h, float *dd, float *contrast)
{
    uint32_t i0 = n, i1 = 0, i_max = n;
    float s_max = -1e9f, s_min = 1e9f;
    for (uint32_t i = 0; i < n; i++) {
        if (spin_rec[i].h < lo || spin_rec[i].h >= hi) continue;
        if (i < i0) i0 = i;
        i1 = i + 1;
        float s = Spin_Signal(i, n, pol);
        if (s > s_max) { s_max = s; i_max = i; }
        if (s < s_min) s_min = s;
    }
    *contrast = (i_max < n) ? s_max - s_min : 0.0f;
    if (i_max >= n || *contrast < SPIN_CAL_MIN_CONTRAST) return 0;
    float thr = s_min + 0.7f * (s_max - s_min);
    uint32_t a = i_max, b = i_max;
    while (a > i0 && Spin_Signal(a - 1, n, pol) > thr) a--;
    while (b + 1 < i1 && Spin_Signal(b + 1, n, pol) > thr) b++;
    if (a == i0 || b + 1 == i1) return 0;          // Đỉnh bị cắt ở mép cửa sổ -> không tin
    float w_sum = 0.0f, h_sum = 0.0f, d_sum = 0.0f;
    for (uint32_t i = a; i <= b; i++) {
        float w = Spin_Signal(i, n, pol) - thr;
        w_sum += w;
        h_sum += w * spin_rec[i].h;
        d_sum += w * spin_rec[i].dd;
    }
    *h  = h_sum / w_sum;
    *dd = d_sum / w_sum;
    return 1;
}
void Gyro_Spin_Calibrate(uint8_t turns)
{
    float peak_h[11], peak_dd[11], contrast_min = 1e9f;
    if (turns < 2) turns = 2;
    if (turns > 10) turns = 10;
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("\r\nLOI: dong co bi khoa (CubeMX) hoac IMU chua san sang (MPU6500_Setup) - khong chay duoc\r\n");
        HAL_Delay(1000);
        return;
    }
    snprintf(msg, sizeof(msg), "\r\nHieu chinh gyro: dat xe cach tuong 3-10cm, mui huong vao tuong. Xe se quay trai %u vong.\r\n"
             "Gui 1 ky tu de bat dau...\r\n", turns);
    UART_WaitStart(msg);

    // 1. Đứng yên 1s, đo lại offset gyro, lấy hướng ban đầu
    Motor_SetSpeed(0.0f, 0.0f);
    HAL_Delay(1000);
    Motion_Begin();
    float scale_old = yaw_scale, h0 = Robot_Heading();

    // 2. Quay trái đều SPIN_CAL_DPS, ghi dữ liệu, đủ (turns + 1) vòng + 180 độ thì dừng
    float total = (turns + 1) * 360.0f + 180.0f;
    float v = SPIN_CAL_DPS * DEG2RAD * TRACK_WIDTH_MM * 0.5f;
    // Vùng đệm chung (36000 B như spin_rec cũ): gắn con trỏ + bật ghi trong tắt ngắt
    SpinRec *buf = (SpinRec *)HwTest_BufAcquire(HWT_OWNER_GYRO_SPIN, (uint32_t)HWT_SPIN_BYTES);
    if (buf == NULL) {
        UART_Print("\r\nLOI: khong muon duoc vung dem RAM (hw_tests.c)\r\n");
        return;
    }
    __disable_irq();
    spin_rec = buf;
    spin_rec_div = 0;
    spin_rec_n = 0;
    __enable_irq();
    Motor_SetSpeed(-v, v);
    uint32_t t0 = HAL_GetTick(), limit_ms = (uint32_t)(total / SPIN_CAL_DPS * 2000.0f) + 3000U;
    while (Robot_Heading() - h0 < total && HAL_GetTick() - t0 < limit_ms && spin_rec_n < SPIN_CAL_MAX) {}
    Motor_SetSpeed(0.0f, 0.0f);
    uint32_t n = spin_rec_n;
    spin_rec_n = SPIN_CAL_MAX;            // Ngừng ghi
    HAL_Delay(600);                       // Chờ dừng hẳn
    float h_end = Robot_Heading();

    // 3. Chiều tín hiệu: đỉnh tường là cực đại hay cực tiểu (xét 1 vòng, bỏ 90 độ đầu lúc mới quay)
    float mean = 0.0f, mx = 0.0f, mn = 1e9f;
    uint32_t cnt = 0;
    for (uint32_t i = 0; i < n; i++) {
        if (spin_rec[i].h < h0 + 90.0f || spin_rec[i].h >= h0 + 450.0f) continue;
        float s = spin_rec[i].ir;
        mean += s;
        cnt++;
        if (s > mx) mx = s;
        if (s < mn) mn = s;
    }
    float pol = (cnt > 0 && mx - mean / cnt >= mean / cnt - mn) ? 1.0f : -1.0f;

    // 4. Đỉnh vòng đầu (trong 1 vòng bất kỳ sau 90 độ đầu), rồi lần theo từng vòng: +360 độ +- cửa sổ
    const char *err = NULL;
    uint8_t found = Spin_FindPeak(n, h0 + 90.0f, h0 + 450.0f, pol, &peak_h[0], &peak_dd[0], &contrast_min);
    if (!found) err = "khong thay dinh tuong ro (dat gan tuong hon? IR co doc duoc khong?)";
    for (uint8_t k = 1; k <= turns && !err; k++) {
        float c;
        float expect = peak_h[k - 1] + 360.0f;
        if (!Spin_FindPeak(n, expect - SPIN_CAL_WINDOW_DEG, expect + SPIN_CAL_WINDOW_DEG, pol, &peak_h[k], &peak_dd[k], &c))
            err = "mat dinh tuong o 1 vong (xe bi xe dich? co vat la?)";
        if (c < contrast_min) contrast_min = c;
    }
    if (n >= SPIN_CAL_MAX && !err) err = "het bo nho ghi (giam so vong)";

    UART_Print("\r\n================ HIEU CHINH GYRO BANG CACH TU QUAY ================\r\n");
    snprintf(msg, sizeof(msg), "Quay trai %u vong @%.0f do/s | %lu mau | IR truoc %s khi gan tuong\r\n",
             turns, SPIN_CAL_DPS, (unsigned long)n, (pol > 0.0f) ? "TANG" : "GIAM");
    UART_Print(msg);

    float scale_k = 1.0f;                 // Hệ số sửa độ nhạy: góc thật / góc gyro
    if (!err) {
        float gyro_deg = peak_h[turns] - peak_h[0];
        scale_k = turns * 360.0f / gyro_deg;
        float d_min = 1e9f, d_max = -1e9f;
        for (uint8_t k = 1; k <= turns; k++) {
            float d = peak_h[k] - peak_h[k - 1];
            if (d < d_min) d_min = d;
            if (d > d_max) d_max = d;
            snprintf(msg, sizeof(msg), "  Vong %2u: dinh tuong o %+9.2f do gyro (cach vong truoc %.2f)\r\n", k, peak_h[k] - h0, d);
            UART_Print(msg);
        }
        float track = (peak_dd[turns] - peak_dd[0]) / (turns * 2.0f * 3.14159265f);
        if (fabsf(scale_k - 1.0f) > 0.08f) err = "sai so > 8% -> bat thuong, khong ap dung";
        snprintf(msg, sizeof(msg), "Gyro do %u vong THAT = %.2f do (dung ra %u) -> gyro %s %.3f%% | do tuong phan IR %.0f\r\n",
                 turns, gyro_deg, turns * 360, (gyro_deg > turns * 360.0f) ? "doc NHIEU" : "doc IT",
                 fabsf(gyro_deg / (turns * 360.0f) - 1.0f) * 100.0f, contrast_min);
        UART_Print(msg);
        snprintf(msg, sizeof(msg), "Do on dinh: moi vong lech nhau toi da %.2f do | TRACK_WIDTH hieu dung khi quay: %.1f mm (dang dung %.1f)\r\n",
                 d_max - d_min, track, TRACK_WIDTH_MM);
        UART_Print(msg);
    }
    // 5. Áp dụng độ nhạy mới rồi quay về hướng ban đầu (góc thật đã quay = góc gyro x hệ số mới)
    if (!err) {
        yaw_scale = scale_old * scale_k;
        snprintf(msg, sizeof(msg), "YAW_SCALE: %.5f -> %.5f  (DA AP DUNG. Chep vao pid.h: #define YAW_SCALE %.5ff)\r\n",
                 scale_old, yaw_scale, yaw_scale);
    } else {
        snprintf(msg, sizeof(msg), "THAT BAI: %s -> giu YAW_SCALE %.5f\r\n", err, scale_old);
    }
    UART_Print(msg);
    float turned = (h_end - h0) * scale_k;                       // Góc thật đã quay
    float back = -(turned - 360.0f * roundf(turned / 360.0f));   // Còn lệch so với hướng ban đầu
    Motion_Begin();                       // Đo lại offset, hướng gốc mới theo độ nhạy mới
    uint8_t ok = Turn_Angle(back);
    snprintf(msg, sizeof(msg), "Quay ve huong ban dau: %+.2f do -> %s%s\r\n", back, ok ? "OK" : "LOI",
             err ? " (theo gyro CHUA hieu chinh -> co the lech)" : "");
    UART_Print(msg);
    UART_Print("================ HET ================\r\n");
    __disable_irq();                      // Gỡ con trỏ vùng đệm: ngắt không ghi nữa
    spin_rec_n = SPIN_CAL_MAX;
    spin_rec = NULL;
    __enable_irq();
    HwTest_BufRelease(HWT_OWNER_GYRO_SPIN);
}
#endif /* APP_TEST_GYRO_CAL */

#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
// ===== THỬ CUA CONG 90 ĐỘ (ngoài floodfill, xem pid.h) =====
// Xe đứng TÂM 1 ô, nhìn thẳng hành lang; ô góc cách 'cells' ô phía trước, mở phía rẽ. Đứng yên 1s, đo lại gyro, cua
// (tiếp cận -> rẽ -> dừng ở tâm ô sau cua), rồi in báo cáo qua UART (HC-05, không cần cáp USB)
void Smooth_Turn_Test(int8_t dir, uint8_t cells, float v_max_mms, uint8_t print_log)
{
    const float sgn = (dir > 0) ? 1.0f : -1.0f;
    const float approach = (float)((cells > 0U) ? cells : 1U) * CURVE_CELL_MM;
    uint32_t t0, ms;
    MotionResult result;
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("LOI: dong co bi khoa (CubeMX) hoac IMU chua san sang - khong chay duoc\r\n");
        return;
    }
    Motor_SetSpeed(0.0f, 0.0f);
    HAL_Delay(1000);
    Motion_Begin();
    // Log trong vùng đệm chung (cv_log cũ 10.8 KB tĩnh): gắn con trỏ + bắt đầu ghi trong tắt ngắt
    CurveLog *buf = (CurveLog *)HwTest_BufAcquire(HWT_OWNER_OLD_CURVE, (uint32_t)(sizeof(CurveLog) * CURVE_LOG_N));
    if (buf == NULL) return;
    __disable_irq();
    cv_log     = buf;
    cv_log_div = 0;
    cv_log_n   = 0;                               // Bắt đầu ghi log
    __enable_irq();
    t0 = HAL_GetTick();
    if (!Smooth_Turn_Begin(dir, approach, CURVE_CELL_MM, 0.0f, v_max_mms)) {
        OldTest_DetachLogs();
        UART_Print("LOI: khong bat dau cua duoc (xe bi nhac / chua san sang / khong du cho)\r\n");
        return;
    }
    while (Motion_Status() == MOTION_STATUS_RUNNING && HAL_GetTick() - t0 < 10000U) {
    }
    ms = HAL_GetTick() - t0;
    if (Motion_Status() == MOTION_STATUS_RUNNING) {
        Motor_SetSpeed(0.0f, 0.0f);
        motion_result = MOTION_TIMEOUT;
    }
    result = motion_result;
    cv_log_n = (cv_log_n < CURVE_LOG_N) ? cv_log_n : CURVE_LOG_N;
    {
        const uint16_t n = cv_log_n;
        cv_log_n = CURVE_LOG_N;                   // Dừng ghi

        UART_Print("\r\n================ TEST CUA CONG 90 ================\r\n");
        snprintf(msg, sizeof(msg), "Cua %s: %s | %lu ms | cung L %.0f mm, bat dau %.1f mm truoc tam o goc, R min %.1f mm\r\n",
                 (dir > 0) ? "TRAI" : "PHAI",
                 (result == MOTION_WALL) ? "DUNG TRUOC TUONG (<= WALL_TARGET_MM, khong can)" : motion_result_str[result],
                 (unsigned long)ms, cv_L, cv_D, cv_L / CV_PI);
        UART_Print(msg);
        snprintf(msg, sizeof(msg), "Van toc: vao/ra cung %.0f, giua cung %.0f mm/s (tu tinh), tiep can / ra toi da %.0f | banh nhanh nhat %.0f mm/s\r\n",
                 cv_v_entry, cv_v_turn, cv_v_max, cv_wheel_max);
        UART_Print(msg);
        snprintf(msg, sizeof(msg), "Huong (gyro): lech luc dung %+.2f do | lech lon nhat %.2f do | encoder - gyro trong cung %+.1f do\r\n",
                 cv_err_exit, cv_err_max, cv_slip);
        UART_Print(msg);
        snprintf(msg, sizeof(msg), "Vi tri (odometry, he luc dau, x toi / y trai): %.1f / %+.1f mm (dich %.1f / %+.1f) | lech ngang lon nhat %.1f mm\r\n",
                 cv_x, cv_y, approach, sgn * CURVE_CELL_MM, cv_elat_max);
        UART_Print(msg);
        if (cv_edge_seen) {
            snprintf(msg, sizeof(msg), "Mep tuong ben phia re: truc cach tam o goc %.1f mm (-> CURVE_EDGE_POS_MM)%s\r\n",
                     cv_s_corner - cv_edge_corr - cv_s_edge, (cv_edge_corr != 0.0f) ? " | da sua vi tri" : "");
        } else {
            snprintf(msg, sizeof(msg), "Mep tuong ben phia re: khong thay (hanh lang vao khong co tuong phia re)\r\n");
        }
        UART_Print(msg);
        if (print_log) {
            UART_Print("CUA,s_mm,goc_mau,goc,lech_ngang_mm,vtrai_dat,vphai_dat,vtrai,vphai,w_mau\r\n");
            for (uint16_t i = 0; i < n; i++) {
                const CurveLog *r = &cv_log[i];
                snprintf(msg, sizeof(msg), "CUA,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d\r\n", r->s / 10.0f, r->th_ref / 10.0f,
                         r->th / 10.0f, r->elat / 10.0f, r->vl_ref, r->vr_ref, r->vl, r->vr, r->w_ff);
                UART_Print(msg);
            }
        }
        UART_Print("================ HET ================\r\n");
    }
    OldTest_DetachLogs();
    HwTest_BufRelease(HWT_OWNER_OLD_CURVE);
}
#endif /* APP_OLD_TESTS */
