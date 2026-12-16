/**
  ******************************************************************************
  * @file    pid.c
  * @brief   Động cơ + encoder + PID vận tốc 2 bánh + vòng ngoài chuyển động (bài test: hw_tests_motion.inc)
  *
  * Phần cứng (CubeMX):
  *   Trái : PWM TIM1 CH2N (PB0 = IN1) + CH3N (PB1 = IN2), encoder TIM3 (PB4/PB5)
  *   Phải : PWM TIM5 CH4  (PA3 = IN1) + CH3  (PA2 = IN2), encoder TIM2 (PA0/PA1)
  * Luồng chạy:
  *   main: Motor_Init() -> Motor_SetSpeed(...) bất cứ lúc nào
  *   ngắt TIM9 (2ms): Motor_Speed_Tick() -> đọc encoder -> quãng đường -> vòng ngoài (Motion_Update)
  *                    -> ramp -> PID -> Motor_SetPWM
  ******************************************************************************
  */
#include "pid.h"
#include "mpu6500.h"        // yaw_angle, imu_ready cho giữ hướng / quay
#include "adc.h"            // adc_value[]: IR trước làm mốc cho Gyro_Spin_Calibrate
#include <math.h>           // sqrtf, fabsf, sinf, cosf
#include <stdio.h>          // snprintf
#include <string.h>         // memset, strlen, memcpy (Straight_Test)
#include <stdarg.h>         // va_list (Straight_Test in qua USB)
#include "mode_manager.h"   // BUZZER_PORT / BUZZER_PIN, UI_IR_* (còi, nút IR trái của Straight_Test / Curve_Test)
#include "odometry.h"       // 13/12/2026: tư thế hệ mê cung chạy song song (ODO_*_ISR; bản test: macro rỗng)
#if APP_TESTS
#include "hw_tests.h"       // Vùng đệm chung của bài test (hw_tests_motion.inc ở cuối file)
#endif
#if APP_MAZE
#include "robot_hsm.h"      // HSM: trạng thái xe (g_robot.state) chọn cơ chế chuyển động, xong pha chỉ báo sự kiện
#define MOTION_HSM 1
#else
#define MOTION_HSM 0        // Bản test: API chặn cũ (Move_Straight, Turn_Angle...) tự quản lý motion_mode
#endif

#define DEG2RAD               (3.14159265f / 180.0f)

extern TIM_HandleTypeDef htim1;           // main.c (CubeMX)
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;

// proces Data CNT encoder
static uint16_t prev_cnt_left = 0;
static uint16_t prev_cnt_right = 0;
//
// PID VẬN TỐC
// Feedforward PWM = Ks (theo chiều) + Kf * vận tốc đặt + Ka * gia tốc đặt
// ===== ĐỘNG CƠ MỚI 6V, 70 đếm/vòng (29/11/2026): đo bằng motor_char.c, xe trên GIÁ KÊ (KHÔNG TẢI) =====
// Dữ liệu: docs/motor-data/2026-11-29_lan2_ke-banh.txt + _lan3_ke-banh.txt (bài 2 quét PWM, bài 3 bước PWM). Mức
// đứng yên còn kẹt (|v| < 100 mm/s) không đưa vào khớp. Khớp duty = Ks + Kf x |v| trên các mức xác lập, TB 2 lần:
//   trái: tới 178 + 0.607 v (lần 2: 191, lần 3: 165), lùi 334 + 0.570 v (339 / 329): chiều lùi cần thêm ~150 PWM,
//         lặp lại ở cả 2 lần; từ đứng yên chiều lùi kẹt tới duty -433 .. -650
//   phải: tới  88 + 0.554 v, lùi 93 + 0.554 v (2 lần lệch < 1%)
//   tau không tải (bước PWM, khớp quãng đường): trái 56-59 ms -> 57, phải 66-67 ms -> 66
// Chọn (29/11/2026, so 9 + 5 bộ trên mô phỏng có mô hình bánh lấy từ số đo trên, kể cả chiều lùi bánh trái):
//   Ks trái 220 (giữa 2 chiều: theo chiều tới thì vọt lố ít nhất khi nhẹ tải, theo TB 2 chiều thì tốt hơn khi nặng)
//   Kf: trái 0.597, phải 0.554;  Ka = Kf x tau
//   Kp = 3 x Kf, Ki = Kf / tau (= Ki của quy tắc cũ Kp = Kf, Ki = Kp / tau; chỉ tăng Kp)
//   Sai số RMS bài 5 (trái) khi tải trên sàn = kê bánh / tau x2 / tau x3: 20 / 21 / 35 mm/s, mọi mức vào ổn định
//   (Kp = Kf: 24 / 36 / 61, 0 / 2 / 5 mức không ổn định). PWM rung TB 10-11 / chu kỳ (Kp = Kf: 4.5; động cơ cũ
//   chạy tốt với 11-57). Kp tới 6 x Kf vẫn ổn định trên mô phỏng -> dư ~2 lần. Mô phỏng không có rơ bánh răng /
//   xung encoder lệch: bánh rít hoặc rung trên xe thật thì hạ Kp về 2 x Kf (trái 1.19, phải 1.11)
// ===== TRÊN SÀN (30/11/2026, docs/motor-data/2026-11-30_lan4_san.txt, CHAR_RUN_FLOOR, chạy với bộ kê bánh ở trên) =====
//   Bài 4 bước 1 (duty 458 / 312) bánh KHÔNG quay. Bước 2 (757 / 589), khớp bậc 1 + trễ lên quãng đường 800 ms:
//     trái v_ss ~621 mm/s, tau ~820 ms, trễ 24 ms; phải v_ss ~537, tau ~630 ms, trễ 44 ms (lệch RMS 1.0 / 0.8 mm)
//     -> tau sàn ~10-14 lần kê bánh (khối lượng xe qua hộp số tỉ số thấp), Ks sàn = duty - Kf v_ss ~384 / 292
//   Bài 5 với bộ kê bánh: RMS 100 / 100 mm/s, vọt lố 44-46 % ở 400->600, nhiều mức không ổn định, trái không
//   tới -300. Mô phỏng bộ đó trên mô hình sàn này: 115 / 98 (khớp xe thật) -> mô hình dùng được để chọn hệ số.
// Chọn (30/11/2026, mô phỏng: mô hình sàn trên + tau x0.6 / x1.4 + Ks -20 / +20 %, chiều lùi trái = Ks lùi kê + phần
// tăng trên sàn): Ks 384 / 292, Kf 0.607 / 0.554, Kp = 6 Kf, Ki = Kp / tau sàn, Ka = 0.85 Kf tau sàn
//   RMS trái / phải: danh định 13 / 8, xấu nhất (tau x0.6) 40 / 37 mm/s; PWM rung TB 21-30 / chu kỳ
//   (bộ kê bánh: 115 / 98, xấu nhất 143; Kp 3 Kf, Ki Kf / tau: 20 / 9, xấu nhất 67; Kp 10 Kf, Ka x0.7: xấu nhất 35
//   nhưng rung 32-41; Ka = 1.0 Kf tau: xấu nhất 56 khi tau thật nhỏ hơn, 0.7: 52 khi lớn hơn -> lấy 0.85)
//   Ka gấp ~12 lần không tải -> chạy bài 5 trên GIÁ KÊ sẽ vọt lố nhiều; bộ này chỉ dành cho xe trên sàn.
//   tau sàn chỉ từ 1 bước chưa ổn định (sai ~+-30 %): chạy lại CHAR_RUN_FLOOR để kiểm (bài 5 dùng bộ này).
// Bộ kê bánh trước đó (29/11): trái 220 / 0.597 / 0.0340 / 1.79 / 10.5, phải 91 / 0.554 / 0.0366 / 1.66 / 8.4.
// Các bộ trên đo lúc encoder TI1 + ENCODER_CPR 70. 01/12/2026: TI12 + ENCODER_CPR 140 = cùng mm/s thật -> hệ số GIỮ
// NGUYÊN (kê bánh cùng ngày, đã quy về 140: trái tới 148 + 0.594 v, phải 80 + 0.546 v, tau 60 / 66 ms - khớp lần 2, 3).
// Nếu đổi lại TI1 mà quên ENCODER_CPR 70 thì vận tốc đo chỉ còn 1/2 -> vòng vận tốc chạy gấp đôi tốc độ đặt.
// ===== BỘ HIỆN TẠI (01/12/2026, người dùng: "điều chỉnh thông số pid cho phù hợp dữ liệu") =====
// Dữ liệu: 2 lần kê bánh CHAR_RUN_STAND cùng ngày (tools/logs/char_20261201_093054 + _094105, firmware còn 70 -> quy
// về 140 bằng cách chia vận tốc 2). Khớp duty = Ks + Kf |v| (|v| >= 100), TB 2 lần:
//   trái tới 152 + 0.602 v (148 / 157), LÙI 504 + 0.485 v (486 / 522): chiều lùi cần thêm ~350 PWM ở tốc độ thấp,
//         từ đứng yên kẹt tới duty -650 (lùi 13 mm/s). Lần 2, 3 (29/11) chỉ thêm ~150 -> bánh trái lùi đang KẸT DẦN
//   phải tới 119 + 0.549 v (80 / 158, 2 lần cách 10 phút lệch nhiều), lùi 119 + 0.540 v
//   tau kê bánh 54-60 / 66-69 ms (như cũ). Kf khớp bộ cũ trong 1% -> Kf giữ nguyên
// Mô phỏng (scratchpad charsim tune3.py, bài 5 trên sàn: kê bánh như trên + sàn 30/11 tau 0.82 / 0.63 s, Ks sàn 384 / 292,
// chiều lùi trái = Ks lùi kê + phần tăng trên sàn = 736; biến thể tau x0.6 / x1.4, Ks sàn -20 / +20 %, Ks theo kê 01/12):
//   bộ cũ (Kp 6 Kf, Ka 0.85 Kf tau, Ks 1 chiều): RMS trái danh định 25 mm/s, bước 0 -> -300 trái KHÔNG ổn định
//     (sai số 51 mm/s), xấu nhất 47
//   + Ks_rev trái 660 (736 / 600 cũng thử; 660 cân giữa các biến thể): danh định 11, lùi trái sai -5 mm/s, xấu nhất 45
//   + Kp 10 Kf, Ki = Kp / tau sàn, Ka 0.7 Kf tau sàn (CHỌN): danh định 9.9 / 8.2, xấu nhất 30 / 26 (tau x1.4), vọt lố
//     <= 19 %, PWM rung TB 21-25 / chu kỳ. Trước đây (70 đếm/vòng) bộ này rung 32-41 nên chưa dùng; 140 đếm/vòng
//     nhiễu lượng tử còn 1/2 -> rung bằng bộ cũ lúc 70 (21-30). Kp 8 Kf: xấu nhất 37-42
//   Bánh rít / rung trên xe thật: về Kp 6 Kf (trái 3.64 / Ki 4.44 / Ka 0.423, phải 3.32 / 5.27 / 0.297), giữ Ks_rev.
//   Chưa chạy trên xe; tau sàn vẫn từ 1 bước chưa ổn định (30/11). Bánh trái lùi kẹt là lỗi CƠ KHÍ, Ks_rev chỉ bù.
//   Lần kê bánh 09:59 (firmware 140 + bộ này): trái lùi chỉ còn 302 + 0.587 v (thêm ~145 như 29/11, sáng nay ~350)
//   -> ma sát lùi trái THAY ĐỔI giữa các lần. Mô phỏng 2 mức (thêm 145 / 350): Ks_rev 530 / 600 / 660 cho RMS trái
//   danh định 11.1 / 12.6 / 14.5 và 12.5 / 10.6 / 9.9, sai lùi -5 / -13 / -24 và +13 / +6 / -2 mm/s -> lấy 600 (giữa)
//   Dự trữ ổn định tuyến tính (scratchpad charsim margins.py: PI rời rạc + ZOH + bậc 1 + cửa sổ 10 + lọc 0.3): trên SÀN
//   PM 69-80 độ, GM 15-24 dB (tau sàn x0.6 .. x1.4); trên GIÁ KÊ (tau 60 / 71 ms) PM 0-8 độ, GM 0.1-1.3 dB = gần dao
//   động (mô phỏng bài 5 kê bánh: vọt 53-82 %, có mức không ổn định) -> KHÔNG chạy bài 5 / PID trên giá kê với bộ này
// ===== Động cơ CŨ (700 đếm/vòng, tới 10/2026), giữ để đối chiếu: Ks 80/85, Kf 4.98/5.12, Ka 0.174/0.176, Kp 5, Ki 150 =====
// Lấy từ PID_Test kiểu đẩy/phanh (6 lần chạy, PWM khi đã ổn định):
//   trái: ~832 @155, ~1058 @200, ~1523 @297 mm/s -> Ks ~ 80, Kf ~ 4.85
//   phải: ~852 @155, ~1070 @200, ~1555 @297 mm/s -> Ks ~ 85, Kf ~ 4.95  (chiều lùi đối xứng)
//   hằng số thời gian động cơ ~35 ms (mô phỏng khớp với báo cáo đo) -> Ka = Kf * 0.035 ~ 0.17
//   (bánh đứng yên cần ~450-500 PWM mới quay; Ka lúc bắt đầu tăng tốc đã bù phần này)
//   Khâu I bù phần sai lệch còn lại (pin yếu, tải nặng...). Kp, Ki: chỉnh tiếp bằng PID_Test()
// Bánh nhỏ hơn thì cùng PWM cho ra ít mm/s hơn -> Kf, Ka, Kp, Ki tỉ lệ nghịch với đường kính bánh
// Các số trên đo khi còn tính bánh 30mm; nay dùng đường kính hiệu dụng (pid.h) -> Kf, Ka nhân 30/D để
// PWM ra vẫn như cũ: trái 30/29.24, phải 30/29.03 (Kp, Ki lệch ~3% không đáng kể, giữ nguyên)
// Kp, Ki (10/10/2026, 8 lần PID_Test với 1.5/30): bánh phải bám tốt mọi lần (RMS ~6.5 mm/s = nhiễu lượng tử),
// bánh TRÁI mỗi vòng bánh (~92mm) có 1 chỗ KẸT CƠ KHÍ: tụt còn 25-45% vận tốc dù PWM thừa 500-1000 so với
// feedforward (RMS 25-44 mm/s). Kp 1.5 / Ki 30 quá chậm (băng thông ~6 rad/s) -> chỗ kẹt qua rồi mới bù xong.
// 5/150: Ki/Kp = 30 ~ 1/tau động cơ (35ms) -> vòng kín ~ bậc 1, tau ~ 35ms. Mô phỏng khớp data:
//   bánh trái kẹt: RMS 34 -> 21 mm/s, tụt thấp nhất 23% -> 63% vận tốc đặt; bánh tốt: không xấu đi
//   (vẫn ổn khi tau 25-50ms và trễ thêm 2 chu kỳ). Đổi lại PWM rung theo nhiễu encoder ~12 -> ~43 mỗi 2ms
//   (~1.4% duty, động cơ lọc mất). Chỗ kẹt phải sửa cơ khí, PID chỉ giảm được ảnh hưởng.
// Đã sửa cơ khí bánh trái, đo lại 24 lần với 5/150: cả 2 bánh RMS 6.1-6.6 mm/s (chỉ còn nhiễu lượng tử),
//   0 mẫu lệch > 35 mm/s, sai số xác lập |TB| < 2.6 mm/s, Bam_max 18-32, 2 bánh như nhau -> giữ 5/150.
// 05/12/2026 (Khôi phục bộ Lần 8 đã kiểm chứng thực tế trên sàn: RMS 18.6 / 18.0 mm/s, TB |dPWM| 21.9 / 19.0,
//   lùi -300 mm/s sai -1.7 / +4.2 mm/s, dừng về 0 vọt lố 0%. Lần 9 thử hạ Ka theo tau bước 1 bị xấu hơn 2.5x -> giữ Lần 8).
// 11/12/2026 (người dùng: "hạ ks_rev để chuẩn bị cho bài test 4,5"): Ks_rev trái 425 -> 0 (= Ks 350 cả 2 chiều).
//   Lần 11 kê bánh (docs/motor-data/2026-12-11_lan11_ke-banh_report.md): trái lùi 94 + 0.4962 v, tới 89 + 0.5007 v
//   -> chiều lùi chỉ cần thêm ~5 PWM (lần 7: +92, lần 6: +73), kẹt lùi bánh trái đã hết sau khi sửa cọ bánh.
//   CHƯA kiểm trên sàn: chạy CHAR_RUN_FLOOR, so bài 5 bước 0 -> -300 với lần 10 (sai -1.7 mm/s). Lùi trái hụt tốc
//   rõ (sai > +20 mm/s, bước lùi không vào ngưỡng ổn định) thì đặt lại 425.
//   12/12/2026: sửa dấu tiêu chí (trước ghi "< -20"): firmware tính sai = v_ss - v_t, lùi -300 mà chỉ đạt -280 là +20
//   (docs/motor-data/2026-12-11_lan12_san_ksrev0_report.md). Lần 12 lùi trái sai -12.9 mm/s -> giữ Ks_rev 0.
PID_TypeDef pid_speed_left  = { .Ks = 350.0f, .Ks_rev = 0.0f,   .Kf = 0.509f, .Ka = 0.292f, .Kp = 5.09f, .Ki = 6.21f, .Kd = 0.0f, .out_min = -PWM_MAX, .out_max = PWM_MAX };
PID_TypeDef pid_speed_right = { .Ks = 270.0f, .Ks_rev = 0.0f,   .Kf = 0.505f, .Ka = 0.223f, .Kp = 5.05f, .Ki = 8.02f, .Kd = 0.0f, .out_min = -PWM_MAX, .out_max = PWM_MAX };
uint8_t motor_hw_ok = 0;                   // 1: PB0/PA3 đã là chân PWM (CubeMX), 0: khóa động cơ
volatile float target_speed_left  = 0.0f;  // Vận tốc mong muốn (mm/s), đặt bằng Motor_SetSpeed()
volatile float target_speed_right = 0.0f;
float ref_speed_left  = 0.0f;              // Vận tốc đặt sau bộ tăng/giảm tốc dần, đưa vào PID
float ref_speed_right = 0.0f;
volatile uint8_t motor_pid_enable = 0;     // 1: chạy vòng PID, 0: tắt PID và thả động cơ
float speed_left_mms  = 0.0f;              // Vận tốc đo đã lọc (mm/s)
float speed_right_mms = 0.0f;
int32_t pwm_left = 0, pwm_right = 0;       // Duty đang xuất (-PWM_MAX..PWM_MAX)
#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
// Ghi đáp ứng cho PID_Test(): ngắt TIM9 ghi 1 mẫu / 2ms khi pid_log != NULL và pid_log_count < PID_LOG_SIZE
static PIDLog_TypeDef *pid_log = NULL;     // Vùng đệm chung (hw_tests.c), PID_Test gắn / gỡ
static volatile uint16_t pid_log_count = PID_LOG_SIZE;  // = PID_LOG_SIZE: không ghi
// Vận tốc đặt của từng bước thử (mm/s): tăng tốc, tăng khi đang chạy, giảm, đảo chiều, dừng
static const float pid_test_speeds[PID_TEST_STAGES] = { 200.0f, 300.0f, 150.0f, -150.0f, 0.0f };
#endif /* APP_OLD_TESTS */

// Vòng ngoài (ngắt TIM9 ghi, luồng chính đọc)
float dist_left_mm = 0.0f, dist_right_mm = 0.0f;
float odo_x_mm = 0.0f, odo_y_mm = 0.0f;
// MOTION_HOLD: đứng giữ hướng + lùi khỏi tường quá gần + tự căn vuông góc với tường trước (Hold_Update)
typedef enum { MOTION_IDLE, MOTION_STRAIGHT, MOTION_TURN, MOTION_HOLD, MOTION_CURVE, MOTION_BACK } MotionMode;
// MOTION_WALL: đi thẳng bị tường trước chặn (ngắt đặt) / đã căn xong (Wall_Align đặt)
// MOTION_CURVE_BLOCKED: cua cong hủy vì phía rẽ có tường, xe dừng ở tâm ô góc
typedef enum { MOTION_OK, MOTION_RUNNING, MOTION_ABORT, MOTION_TIMEOUT, MOTION_NOT_READY, MOTION_LIFTED,
               MOTION_WALL, MOTION_WALL_FAIL, MOTION_CURVE_BLOCKED, MOTION_NO_WALL } MotionResult;   // NO_WALL: Back_Align
static volatile MotionMode   motion_mode   = MOTION_IDLE;
static volatile MotionResult motion_result = MOTION_OK;
static volatile float heading_target   = 0.0f;   // Hướng cần giữ / cần quay tới (độ, TUYỆT ĐỐI -> sai số không cộng dồn)
static volatile float move_start_mm    = 0.0f;   // Quãng đường tâm xe lúc bắt đầu đoạn đi thẳng
static volatile float move_target_mm   = 0.0f;
static volatile float move_speed_mms   = MOVE_SPEED_MMS;   // Tốc độ tối đa của đoạn đi thẳng đang chạy
static float straight_vlim  = MOVE_SPEED_MMS;   // Trần vận tốc theo sức động cơ (Straight_SpeedCeiling)
static float straight_vpeak = 0.0f;             // Vận tốc đặt (sau ramp) lớn nhất đã đạt trong đoạn đi thẳng này
static volatile float move_slow_mm     = 0.0f;   // Điểm hãm (Move_Straight_SetSlowPoint): từ đây v <= move_slow_v
static volatile float move_slow_v      = 0.0f;   // <= 0: không có điểm hãm
static volatile uint8_t move_wall      = 0;      // 1: đoạn đi thẳng này dừng trước tường + tránh tường bên
static volatile float motion_abort_deg = MOTION_ABORT_DEG;
static volatile float motion_max_err   = 0.0f;   // Báo cáo: đi thẳng = |lệch hướng| lớn nhất, quay = góc vượt quá đích lớn nhất
static volatile float motion_turn_dir  = 1.0f;   // Chiều quay đang chạy: 1 trái, -1 phải
uint8_t wall_guard = 1;
uint8_t wall_avoid_enable = AVOID_ENABLE;
volatile uint32_t wall_avoid_ticks = 0U;
volatile float wall_avoid_min_gap = 99.0f;
float   turn_speed_dps = TURN_SPEED_DPS;      // Tốc độ quay tại chỗ tối đa (Turn_Angle), Gyro_Wall_Test đổi
uint8_t curve_side_check = 1;              // 1: cua cong kiểm tường phía rẽ (có tường: hủy cua). Curve_Test tắt
uint8_t wall_center = 1;
volatile float wall_ctr_l_mm = SIDE_WALL_EDGE_MM;   // Mốc giữa ô theo LED (pid.h LEDCAL_*): MODE 3 đo, MODE 1 / 2 nạp Flash
volatile float wall_ctr_r_mm = SIDE_WALL_EDGE_MM;
static float   lat_est_mm = 0.0f;                // 12/12/2026: lệch ngang ước lượng (mm, + = trái), giữ qua lúc dừng
static uint8_t lat_est_ok = 0U;                  //   1: đã có số đo vách bên trong đoạn thẳng này (Motion_GetLateralMM)
static float   lat_s_prev = 0.0f;                //   quãng chu kỳ trước (cộng dồn trôi ngang theo sai số hướng)
static float wall_center_e = 0.0f;               // Lệch ngang đã lọc (mm, dương = lệch trái, xem WALL_CENTER_; 11/12/2026: mm)
volatile uint8_t wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;   // 1: đang đi giữa ô (MPU+Encoder), 0: IR đang kéo về giữa
#if APP_TESTS
volatile uint8_t test_override_isr = 0U;         // 1: bài test độc lập tạm mượn ngắt TIM9 (chạy được cả khi APP_MAZE = 1)
#endif
// ===== MÓC CỦA BÀI TEST TRONG NGẮT TIM9 (định nghĩa ở hw_tests_motion.inc, include cuối file). Nhóm tắt: rỗng =====
#if APP_TEST_MOTION
static void    St_Rec(void);                     // Straight_Test / Curve_Test...: ghi 1 mẫu (cuối bước điều khiển)
static void    WallScan_Log_ISR(void);           // Wall_Scan_4Cells_Test: ghi 1 mẫu (cuối bước cảm biến)
static uint8_t MaxPerf_Hook_ISR(void);           // Max_Accel_Brake_Test: 1 = bài test tự điều khiển chu kỳ này
#define HWT_ST_REC()          St_Rec()
#define HWT_WALLSCAN_LOG()    WallScan_Log_ISR()
#define HWT_MAXPERF_STEP()    MaxPerf_Hook_ISR()
#else
#define HWT_ST_REC()          ((void)0)
#define HWT_WALLSCAN_LOG()    ((void)0)
#define HWT_MAXPERF_STEP()    (0U)
#endif
#if APP_TEST_GYRO_CAL
static void    SpinRec_ISR(void);                // Gyro_Spin_Calibrate: ghi 1 mẫu / SPIN_CAL_DECIM chu kỳ
#define HWT_SPIN_REC()        SpinRec_ISR()
#else
#define HWT_SPIN_REC()        ((void)0)
#endif
uint8_t wall_frame_enable = MOTION_HSM;          // Sửa hệ hướng theo vách bên (pid.h WALL_FRAME_*): chỉ bản mê cung
volatile uint16_t wall_frame_fixes = 0U;
volatile float wall_frame_last_deg = 0.0f;
uint8_t post_edge_enable = ((MOTION_HSM != 0) && (POST_EDGE_ENABLE != 0)) ? 1U : 0U;   // Hiệu chỉnh dọc theo cạnh mất tường
// PostEdge đang chạy: cờ lúc dịch POST_EDGE_ENABLE (pid.h, 12/12/2026) VÀ biến lúc chạy post_edge_enable
#define PE_ACTIVE()   ((POST_EDGE_ENABLE != 0) && (post_edge_enable != 0U))
volatile uint16_t post_edge_fixes = 0U;
volatile float post_edge_last_mm = 0.0f;
static void  PostEdge_Reset(void);
static float PostEdge_Update(float s, float v_mms, uint8_t shift_s_origin);
static float heading_grid_ref = 0.0f;     // Hướng lúc đặt gốc: các hướng lưới mê cung = heading_grid_ref + k x 90
static float wall_gain = 0.0f;                  // Độ nhạy căn tường g (r / độ) đã đo, 0 = chưa đo (xem pid.h)
static float wall_gain_ir = 0.0f;                // TB 2 mắt trước lúc đo g (g đổi theo khoảng cách)
static float heading_rate_f = 0.0f;              // Tốc độ quay (gyro) đã lọc cho khâu D (độ/s, dương = trái)
#if USE_SLIP_GUARD
// Chống trượt bánh (pid.h USE_SLIP_GUARD, 12/12/2026): Traj_Observer_Step_2ms đặt, ramp + PID_Compute đọc
static float   slip_scale   = 1.0f;               // Hệ số gia tốc ramp (1 hoặc SLIP_ACCEL_SCALE)
static uint8_t pid_i_freeze = 0U;                 // 1: PID_Compute không cộng dồn khâu I
volatile uint32_t slip_guard_ticks  = 0U;
volatile uint16_t slip_guard_events = 0U;
static void Traj_Observer_Step_2ms(void);
#define SLIP_K  slip_scale
#else
#define SLIP_K  1.0f
#endif
static volatile uint8_t hold_active = 0;         // Đứng giữ hướng: 1 = đang quay về hướng đích
static uint8_t heading_set = 0;                  // 0: chưa lấy hướng gốc
float yaw_scale = YAW_SCALE;                     // Độ nhạy gyro đang dùng (Gyro_Spin_Calibrate sửa lúc chạy)
// Kết thúc chuyển động: bản test -> motion_mode = IDLE + motion_result; HSM -> chỉ báo sự kiện cho bộ phân xử
static uint16_t mo_settle_ticks = 0;            // Đếm đứng yên sau khi tới đích (MOTION_SETTLE_MS)
static uint8_t  turn_arrived = 0;               // Quay tại chỗ: đã vào TURN_TOL_DEG, chốt tới khi trôi quá TURN_RETRY_DEG (11/12/2026)
static uint8_t  pid_running = 0;                // PID vận tốc đang xuất PWM
#if MOTION_HSM
static uint8_t  mech_done = 0;                  // Đã báo xong chuyển động của trạng thái hiện tại: giữ vận tốc 0
static uint8_t  straight_brake = 0;             // ST_STRAIGHT_BRAKE "dừng ngay" (tường trước): tiến 0, chỉ giữ hướng
static uint8_t  straight_arrived_evt = 0;       // Đã báo EVT_PHASE_DONE "tới đích" của đoạn thẳng này
static uint8_t  straight_in_brake = 0;          // Trạng thái HSM hiện tại là ST_STRAIGHT_BRAKE (Motion_PID_Step_2ms)
static uint8_t  straight_hit = 0;               // Trong ST_STRAIGHT_BRAKE đã vào MOVE_TOL_MM ít nhất 1 lần (pid.h MOVE_RETRY_MM)
volatile uint8_t motor_output_enable = 1;       // FEAT_MOTOR_OUTPUT: 0 = mọi CCR TIM1 / TIM5 = 0 (thả trôi)
#endif

#if APP_TEST_MOTION || APP_TEST_GYRO_CAL || APP_OLD_TESTS
static char msg[200];                      // Bộ đệm in USB của bài test (hw_tests_motion.inc); lõi không in
#endif

static void Curve_Params(void);            // Cua cong: D + bảng vận tốc dọc cung (tính 1 lần, xem CUA CONG bên dưới)

// ===== HỒ SƠ TỐC ĐỘ (pid.h MPROF_*): hãm / ramp / giới hạn cua / vòng ngoài theo giai đoạn mê cung =====
static const MotionProfile mprof[MPROF_N] = {
    { MOVE_DECEL_MMS2, MAX_ACCEL_MMS2, CURVE_WHEEL_MAX_MMS, CURVE_A_LAT_MAX_MMS2, CURVE_A_WHEEL_MAX_MMS2,
      CURVE_EXIT_ACCEL_MMS2, HEADING_KP, HEADING_KD, WALL_CENTER_MAX_DEG, 0.0f, MAX_ACCEL_MMS2 },       // BASE
    { MP_SEARCH_DECEL_MMS2, MP_SEARCH_RAMP_MMS2, MP_SEARCH_WHEEL_MAX_MMS, MP_SEARCH_A_LAT_MMS2, MP_SEARCH_A_WHEEL_MMS2,
      MP_SEARCH_EXIT_ACCEL_MMS2, HEADING_KP, HEADING_KD, WALL_CENTER_MAX_DEG, MP_SEARCH_CURVE_VMAX_MMS,
      MP_SEARCH_RAMP_MMS2 },                                                                             // SEARCH (MODE 1/3)
    { MP_RUN_DECEL_MMS2, MP_RUN_RAMP_MMS2, MP_RUN_WHEEL_MAX_MMS, MP_RUN_A_LAT_MMS2, MP_RUN_A_WHEEL_MMS2,
      MP_RUN_EXIT_ACCEL_MMS2, MP_RUN_HEADING_KP, MP_RUN_HEADING_KD, MP_RUN_WALL_CTR_MAX_DEG, MP_RUN_CURVE_VMAX_MMS,
      MP_RUN_DIFF_RAMP_MMS2 },                                                                           // RUN (MODE 2 Tầng 1: Ổn định)
    { MP_RUN2_DECEL_MMS2, MP_RUN2_RAMP_MMS2, MP_RUN2_WHEEL_MAX_MMS, MP_RUN2_A_LAT_MMS2, MP_RUN2_A_WHEEL_MMS2,
      MP_RUN2_EXIT_ACCEL_MMS2, MP_RUN_HEADING_KP, MP_RUN_HEADING_KD, MP_RUN_WALL_CTR_MAX_DEG, MP_RUN2_CURVE_VMAX_MMS,
      MP_RUN2_DIFF_RAMP_MMS2 },                                                                          // RUN_MAX (MODE 2 Tầng 2: Tối đa)
};
typedef struct { float Kf, Ka, Kp, Ki; } SpeedPidGain;
static const SpeedPidGain pid_gain_search_l = { 0.509f, 0.292f, 5.09f, 6.21f };                   // Lần 8 (BASE / SEARCH)
static const SpeedPidGain pid_gain_search_r = { 0.505f, 0.223f, 5.05f, 8.02f };
static const SpeedPidGain pid_gain_run_l    = { MP_RUN_PID_KF_L, MP_RUN_PID_KA_L, MP_RUN_PID_KP_L, MP_RUN_PID_KI_L };
static const SpeedPidGain pid_gain_run_r    = { MP_RUN_PID_KF_R, MP_RUN_PID_KA_R, MP_RUN_PID_KP_R, MP_RUN_PID_KI_R };
static volatile uint8_t mp_sel = MPROF_BASE;        // Hồ sơ đang dùng (luồng chính đổi khi đứng yên, ngắt đọc)
#define MP                    (&mprof[mp_sel])

// ===== ĐIỀU KHIỂN ĐỘNG CƠ =====
// Kiểm tra CubeMX đã đổi PB0 -> TIM1_CH2N, PA3 -> TIM5_CH4 chưa.
// Chưa đổi mà vẫn xuất PWM kiểu mới thì IN1 kẹt ở 0, IN2 = 100% -> xe chạy tới hết tốc!
uint8_t Motor_PinsConfigured(void)
{
    uint8_t pb0_ok = (((GPIOB->MODER  >> (0 * 2)) & 0x3) == 0x2)            // PB0 ở chế độ AF
                  && (((GPIOB->AFR[0] >> (0 * 4)) & 0xF) == GPIO_AF1_TIM1);
    uint8_t pa3_ok = (((GPIOA->MODER  >> (3 * 2)) & 0x3) == 0x2)            // PA3 ở chế độ AF
                  && (((GPIOA->AFR[0] >> (3 * 4)) & 0xF) == GPIO_AF2_TIM5);
    return pb0_ok && pa3_ok;
}
// Xuất duty có dấu (-PWM_MAX..PWM_MAX) cho 1 động cơ, driver kiểu IN1/IN2, cả 2 chân là PWM:
//   duty >= 0: IN2 = 1, IN1 = 0 trong |duty| -> chạy tới (0,1) / phanh (1,1)
//   duty <  0: IN1 = 1, IN2 = 0 trong |duty| -> chạy lùi (1,0) / phanh (1,1)
//   duty =  0: phanh (1,1)
// Ghi chân lên 100% trước để lúc đổi chiều, trạng thái trung gian luôn là phanh (1,1)
void Motor_Write(volatile uint32_t *ccr_in1, volatile uint32_t *ccr_in2, int32_t duty)
{
    if (!motor_hw_ok) {                     // Chưa đổi chân trong CubeMX: giữ IN2 = 0 -> thả trôi
        *ccr_in1 = 0;
        *ccr_in2 = 0;
        return;
    }
    if (duty > PWM_MAX)  duty = PWM_MAX;
    if (duty < -PWM_MAX) duty = -PWM_MAX;

    if (duty >= 0) {
        *ccr_in2 = PWM_PERIOD;
        *ccr_in1 = (uint32_t)(PWM_PERIOD - duty);
    } else {
        *ccr_in1 = PWM_PERIOD;
        *ccr_in2 = (uint32_t)(PWM_PERIOD + duty);  // = PWM_PERIOD - |duty|
    }
}
// Xuất duty cho cả 2 động cơ, dương = chạy tới, 0 = phanh. Xe đang bị nhấc: luôn phanh
void Motor_SetPWM(int32_t left, int32_t right)
{
#if MOTION_HSM
    // HSM: tắt FEAT_MOTOR_OUTPUT -> KHÔNG BAO GIỜ ghi CCR khác 0 (IN1 = IN2 = 0: thả trôi, đẩy xe bằng tay được).
    // Nhấc xe / va chạm do bộ phân xử xử lý (PAUSED: phanh trong 2 ms), không chặn ở đây (FEAT_LIFT_DETECT tắt thì chạy)
    if (!motor_output_enable) {
        pwm_left = pwm_right = 0;
        MOTOR_L_IN1_CCR = 0U;
        MOTOR_L_IN2_CCR = 0U;
        MOTOR_R_IN1_CCR = 0U;
        MOTOR_R_IN2_CCR = 0U;
        return;
    }
#else
    if (robot_lifted) left = right = 0;
#endif
    pwm_left  = left;
    pwm_right = right;
    Motor_Write(&MOTOR_L_IN1_CCR, &MOTOR_L_IN2_CCR, MOTOR_L_SIGN * left);
    Motor_Write(&MOTOR_R_IN1_CCR, &MOTOR_R_IN2_CCR, MOTOR_R_SIGN * right);
}
// Bật PWM 4 kênh (20kHz) + 2 encoder, kiểm tra chân, rồi phanh 2 động cơ.
// Gọi 1 lần trong main TRƯỚC khi bật ngắt TIM9.
void Motor_Init(void)
{
    // Timer 1 (Base đếm) 20kHz cho bên trái
    HAL_TIM_Base_Start(&htim1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);   // IN1 trái  (PB0)
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);   // IN2 trái  (PB1)
    // Timer 5 (Base đếm) 20kHz cho bên phải
    HAL_TIM_Base_Start(&htim5);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);      // IN1 phải (PA3)
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);      // IN2 phải (PA2)
    // IN1, IN2 cùng timer và để preload CCR (mặc định CubeMX) -> 2 chân đổi duty cùng lúc ở cuối chu kỳ PWM
    // Chỉ cho chạy động cơ khi CubeMX đã đổi PB0/PA3 sang chân PWM
    motor_hw_ok = Motor_PinsConfigured();
    // Kích Hoạt TIMER cho ENCODER: TIM2 bên phải, TIM3 bên trái
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    prev_cnt_left  = TIM3->CNT;
    prev_cnt_right = TIM2->CNT;
    //Tắt Động Cơ: IN1 = 1, IN2 = 1 -> phanh (chưa đổi chân trong CubeMX thì thả trôi)
    Motor_SetPWM(0, 0);
    Curve_Params();                                 // Bảng vận tốc dọc cung cua (tính 1 lần, trước khi bật ngắt TIM9)
}

// ===== PID =====
float PID_Compute(PID_TypeDef *pid, float setpoint, float measure, float dt)
{
    float error = setpoint - measure;

    // Khâu D lấy theo giá trị đo thay vì sai số -> không bị giật khi đổi vận tốc đặt
    float derivative = -(measure - pid->prev_measure) / dt;
    pid->prev_measure = measure;

    // Feedforward lo phần lớn PWM ngay từ đầu, PID chỉ bù sai lệch -> bám vận tốc đặt nhanh hơn
    //   Ks: vượt ma sát theo chiều quay, Kf: tỉ lệ với vận tốc, Ka: tỉ lệ với gia tốc (động cơ có quán tính)
    float accel = (setpoint - pid->prev_setpoint) / dt;
    pid->prev_setpoint = setpoint;
    float feedforward = pid->Kf * setpoint + pid->Ka * accel + pid->ff_extra;
    if (setpoint > 0.0f) {
        const float k = (setpoint < PID_KS_BLEND_MMS) ? (setpoint / PID_KS_BLEND_MMS) : 1.0f;
        feedforward += pid->Ks * k;
    } else if (setpoint < 0.0f) {
        const float ks_r = (pid->Ks_rev > 0.0f) ? pid->Ks_rev : pid->Ks;
        const float k = (-setpoint < PID_KS_BLEND_MMS) ? (-setpoint / PID_KS_BLEND_MMS) : 1.0f;
        feedforward -= ks_r * k;
    }
    float integral_new = pid->integral + pid->Ki * error * dt;
#if USE_SLIP_GUARD
    if (pid_i_freeze) integral_new = pid->integral;      // Đang trượt bánh: đóng băng khâu I (không đụng PWM)
#endif
    float out = feedforward + pid->Kp * error + integral_new + pid->Kd * derivative;

    // Anti-windup: output bão hòa mà sai số còn đẩy tiếp cùng chiều thì không cộng dồn khâu I
    if (out > pid->out_max) {
        out = pid->out_max;
        if (error < 0.0f) pid->integral = integral_new;
    } else if (out < pid->out_min) {
        out = pid->out_min;
        if (error > 0.0f) pid->integral = integral_new;
    } else {
        pid->integral = integral_new;
    }
    return out;
}
void PID_Reset(PID_TypeDef *pid, float measure)
{
    pid->integral = 0.0f;
    pid->prev_measure = measure;
    pid->prev_setpoint = 0.0f;
}
// PID cho 1 bánh. Vận tốc đặt = 0 thì dừng hẳn và xả tích phân để xe không tự bò
int32_t Wheel_PID(PID_TypeDef *pid, float target, float measure)
{
    if (target == 0.0f) {
        PID_Reset(pid, measure);
        return 0;
    }
    return (int32_t)PID_Compute(pid, target, measure, CONTROL_DT);
}
// Đưa dần current về target, mỗi lần đổi tối đa max_step
float Ramp(float current, float target, float max_step)
{
    if (target > current + max_step) return current + max_step;
    if (target < current - max_step) return current - max_step;
    return target;
}
// Gia tốc tối đa khi TĂNG |vận tốc đặt| của 1 bánh (vận tốc đặt v, PWM vừa xuất pwm, gia tốc ramp chu kỳ trước a_prev):
// phần PWM không phải để tăng tốc (|pwm| theo chiều chạy - Ka a_prev = FF tốc độ + P + I + lái) cộng Ka a không vượt
// PWM_MAX - STRAIGHT_PWM_HEADROOM (xem pid.h) -> PWM giữ ở ngưỡng, còn STRAIGHT_PWM_HEADROOM để lái. Lấy PWM THẬT nên
// tự theo pin / tải / tau thật (mô phỏng: chỉ theo mô hình Ks + Kf v + I thì pin yếu 20% ở trần 1600 lệch hướng 24 độ).
// Âm (vận tốc đặt giảm dần dù đích cao hơn) khi đã quá ngưỡng, chỉ trên STRAIGHT_VLIM_MIN_MMS (bánh kẹt ở tốc độ thấp
// không làm vận tốc đặt đổi chiều). Ka = 0 hoặc v = 0: a_lim
static float Ramp_AccelLimit(const PID_TypeDef *p, float v, int32_t pwm, float a_prev, float a_lim)
{
    float a = a_lim;
    if ((p->Ka > 0.0f) && (v != 0.0f)) {
        const float dir  = (v > 0.0f) ? 1.0f : -1.0f;
        const float base = dir * ((float)pwm - p->Ka * a_prev);
        a = ((float)(PWM_MAX - STRAIGHT_PWM_HEADROOM) - base) / p->Ka;
        if (a > a_lim)  a = a_lim;
        if (a < -a_lim) a = -a_lim;
        if ((a < 0.0f) && (fabsf(v) <= STRAIGHT_VLIM_MIN_MMS)) a = 0.0f;
    }
    return a;
}
// 1 bánh: |vận tốc đặt| đang tăng thì bước a_up, đang giảm thì a_lim. *up = 1 nếu đang tăng
static float Ramp_Wheel(float ref, float target, float a_up, float a_lim, uint8_t *up)
{
    const float d = target - ref;
    *up = (uint8_t)(((d > 0.0f) && (ref >= 0.0f)) || ((d < 0.0f) && (ref <= 0.0f)));
    return Ramp(ref, target, (*up ? a_up : a_lim) * CONTROL_DT);
}
// Giới hạn ramp vận tốc đặt: đi thẳng / cua theo hồ sơ tốc độ (MPROF_*, BASE = MAX_ACCEL_MMS2), chế độ khác MAX_ACCEL_MMS2
static float Ramp_Limit(void)
{
    const MotionMode m = motion_mode;
    return ((m == MOTION_STRAIGHT) || (m == MOTION_CURVE)) ? MP->ramp_mms2 : MAX_ACCEL_MMS2;
}
// Đề-pa theo đường cong mô-men 3 vùng (16/12/2026, chỉ áp dụng khi tăng tốc thẳng ở MPROF_RUN / MPROF_RUN_MAX):
// bám sát dưới đường cong kéo động cơ 8.3 V để không bão hòa PID +3000 PWM và triệt wheelspin ở tốc độ 900..1950 mm/s.
static float Ramp_LimitAtSpeed(float v_abs, float a_lim)
{
    if ((motion_mode != MOTION_STRAIGHT) || !MPROF_IS_RUN(mp_sel)) {
        return a_lim;
    }
    const float v1 = (mp_sel == MPROF_RUN_MAX) ? MP_RUN2_RAMP_V1_MMS : MP_RUN_RAMP_V1_MMS;
    const float v2 = (mp_sel == MPROF_RUN_MAX) ? MP_RUN2_RAMP_V2_MMS : MP_RUN_RAMP_V2_MMS;
    const float v3 = (mp_sel == MPROF_RUN_MAX) ? MP_RUN2_RAMP_V3_MMS : MP_RUN_RAMP_V3_MMS;
    const float a1 = (mp_sel == MPROF_RUN_MAX) ? MP_RUN2_RAMP_A1_MMS2 : MP_RUN_RAMP_A1_MMS2;
    const float a2 = (mp_sel == MPROF_RUN_MAX) ? MP_RUN2_RAMP_A2_MMS2 : MP_RUN_RAMP_A2_MMS2;
    const float a3 = (mp_sel == MPROF_RUN_MAX) ? MP_RUN2_RAMP_A3_MMS2 : MP_RUN_RAMP_A3_MMS2;
    float a_spd;
    if (v_abs <= v1) {
        a_spd = a1;
    } else if (v_abs <= v2) {
        a_spd = a1 + (a2 - a1) * ((v_abs - v1) / (v2 - v1));
    } else if (v_abs < v3) {
        a_spd = a2 + (a3 - a2) * ((v_abs - v2) / (v3 - v2));
    } else {
        a_spd = a3;
    }
    return fminf(a_spd, a_lim);
}
// Giới hạn ramp phần lái (phải - trái) / 2: đi thẳng / cua theo hồ sơ (RUN tách riêng khỏi ramp tâm xe, 11/12/2026)
static float Ramp_DiffLimit(void)
{
    const MotionMode m = motion_mode;
    return ((m == MOTION_STRAIGHT) || (m == MOTION_CURVE)) ? MP->diff_ramp_mms2 : MAX_ACCEL_MMS2;
}

// Biến lõi dùng chung với phần ghi của bài test (St_Rec, hw_tests_motion.inc)
static uint8_t  st_ramp = 0U, st_dclip = 0U;          // Ramp tăng tốc bị giới hạn theo PWM / phần lái bị ramp cắt bớt
static int32_t  enc_pos_left = 0, enc_pos_right = 0;   // Số đếm cộng dồn (đã nhân ENC_*_SIGN), Motor_Speed_Control
static float    st_wall_deg = 0.0f;                    // Góc lái thêm theo IR tường bên chu kỳ này (Motion_Update)
static float    rot_d_prev = 0.0f;                     // Phần lái (phải - trái) / 2 của vận tốc đặt chu kỳ trước (ROT_*)
static float    a_prev_l = 0.0f, a_prev_r = 0.0f;      // Gia tốc ramp của chu kỳ trước (mm/s^2), reset khi tắt PID / phanh
static float    head_i_dps  = 0.0f;                    // Khâu I giữ hướng khi đi thẳng (độ/s, pid.h HEADING_KI)
static uint8_t  avoid_active = 0U;                     // Đang né tường / vật (Wall_Avoid): phần lái đổi nhanh hơn

static void Motion_Update(void);
// Vòng PID vận tốc, gọi trong ngắt TIM9 mỗi 2ms với số xung encoder vừa đếm được
// 1. CẢM BIẾN (cả 2 bản): encoder -> vận tốc, quãng đường, odometry, lọc IR. HSM: bước 1 của ngắt TIM9
static void Motor_Sensors_Update(int16_t delta_left, int16_t delta_right)
{
    // 1. Đổi xung -> mm/s: quãng đường SPEED_WIN_TICKS chu kỳ gần nhất / thời gian đó, rồi lọc thông thấp
    //    (1 xung trong 2ms = MM_PER_COUNT / 2ms: ~328 mm/s với 140 số đếm/vòng -> lấy hiệu 1 chu kỳ thì nhiễu rất lớn)
    float raw_left  = ENC_L_SIGN * delta_left  * MM_PER_COUNT_L / CONTROL_DT;   // Cộng quãng đường (+ bộ quan sát)
    float raw_right = ENC_R_SIGN * delta_right * MM_PER_COUNT_R / CONTROL_DT;
    enc_pos_left  += ENC_L_SIGN * delta_left;
    enc_pos_right += ENC_R_SIGN * delta_right;
#if USE_VEL_OBSERVER
    // Bộ quan sát alpha-beta (pid.h USE_VEL_OBSERVER). Giữ e = x_ước_lượng - x_encoder (mm, nhỏ) thay cho vị trí tuyệt
    // đối -> float không mất độ chính xác khi chạy xa. a_prev_* = gia tốc vận tốc đặt đã áp trong chu kỳ vừa đo (ramp
    // chu kỳ trước; 0 khi tắt PID / phanh). Sai lệch r = quãng encoder - quãng dự đoán; e mới = -(1 - ALPHA) r
    {
        static float obs_e_l = 0.0f, obs_e_r = 0.0f;
        const float dt2 = 0.5f * CONTROL_DT * CONTROL_DT;
        const float r_l = raw_left  * CONTROL_DT - (obs_e_l + speed_left_mms  * CONTROL_DT + a_prev_l * dt2);
        const float r_r = raw_right * CONTROL_DT - (obs_e_r + speed_right_mms * CONTROL_DT + a_prev_r * dt2);
        speed_left_mms  += a_prev_l * CONTROL_DT + (VEL_OBS_BETA / CONTROL_DT) * r_l;
        speed_right_mms += a_prev_r * CONTROL_DT + (VEL_OBS_BETA / CONTROL_DT) * r_r;
        obs_e_l = -(1.0f - VEL_OBS_ALPHA) * r_l;
        obs_e_r = -(1.0f - VEL_OBS_ALPHA) * r_r;
    }
#else
    static int32_t win_left[SPEED_WIN_TICKS], win_right[SPEED_WIN_TICKS];   // Vị trí của SPEED_WIN_TICKS chu kỳ trước
    static uint8_t win_idx = 0;
    // Ở MPROF_RUN / MPROF_RUN_MAX khi tốc độ > 600 mm/s dùng cửa sổ 5 chu kỳ (10 ms) giảm 5 ms trễ pha vòng vận tốc; chậm giữ 10 chu kỳ
    const uint8_t fast_win = (uint8_t)(MPROF_IS_RUN(mp_sel) && (fabsf(speed_left_mms + speed_right_mms) > 1200.0f));
    const uint8_t w_ticks  = fast_win ? MP_RUN_SPEED_WIN_TICKS : (uint8_t)SPEED_WIN_TICKS;
    const uint8_t w_ref    = fast_win ? (uint8_t)((win_idx + SPEED_WIN_TICKS - MP_RUN_SPEED_WIN_TICKS) % SPEED_WIN_TICKS) : win_idx;
    float win_left_mms  = (float)(enc_pos_left  - win_left[w_ref])  * MM_PER_COUNT_L / ((float)w_ticks * CONTROL_DT);
    float win_right_mms = (float)(enc_pos_right - win_right[w_ref]) * MM_PER_COUNT_R / ((float)w_ticks * CONTROL_DT);
    win_left[win_idx]  = enc_pos_left;
    win_right[win_idx] = enc_pos_right;
    win_idx = (uint8_t)((win_idx + 1U) % SPEED_WIN_TICKS);
    speed_left_mms  += SPEED_LPF_ALPHA * (win_left_mms  - speed_left_mms);
    speed_right_mms += SPEED_LPF_ALPHA * (win_right_mms - speed_right_mms);
#endif

    // 1b. Quãng đường = cộng dồn vận tốc encoder x 2ms. Dùng vận tốc CHƯA lọc: tổng đúng bằng
    //     số xung x mm/xung, không bị trễ của bộ lọc (vận tốc đã lọc làm quãng đường hụt ~1.4mm khi chạy 300mm/s)
    dist_left_mm  += raw_left  * CONTROL_DT;
    dist_right_mm += raw_right * CONTROL_DT;
    float d_center = 0.5f * (raw_left + raw_right) * CONTROL_DT;
    if (d_center != 0.0f) {               // Vị trí ước lượng: tâm xe đi d_center theo hướng gyro
        const float h  = Robot_Heading() * DEG2RAD;
        const float ch = cosf(h), sh = sinf(h);
        odo_x_mm += d_center * ch;
        odo_y_mm += d_center * sh;
        ODO_PREDICT_ISR(d_center, ch, sh);    // 13/12/2026: tư thế hệ mê cung (odometry.c), dùng lại cos / sin
    }

    // 1c. Lọc nhiễu IR (vòng ngoài dùng để dừng trước tường / tránh tường bên / căn tường)
    IR_Tick();
    HWT_WALLSCAN_LOG();                   // Wall_Scan_4Cells_Test đang ghi (APP_TEST_MOTION)
}
static void Motor_Control_Step(void);
// Bản test (APP_MAZE 0 hoặc test_override_isr = 1): ngắt TIM9 -> Motor_Speed_Tick -> đây (cảm biến + điều khiển)
void Motor_Speed_Control(int16_t delta_left, int16_t delta_right)
{
    Motor_Sensors_Update(delta_left, delta_right);
#if MOTION_HSM
    if (TEST_OVR_ACTIVE())
#endif
    {
        static uint8_t lifted_prev = 0;
        if (robot_lifted && (motor_pid_enable || motion_mode != MOTION_IDLE)) Motion_OnLifted();
        if (lifted_prev && !robot_lifted) Motion_OnPlaced();
        lifted_prev = robot_lifted;
    }
    Motor_Control_Step();
}
// 2-6. ĐIỀU KHIỂN: vòng ngoài (theo motion_mode) + ramp + PID vận tốc + PWM. HSM: bước 3 của ngắt TIM9
static void Motor_Control_Step(void)
{
    if (HWT_MAXPERF_STEP() != 0U) {       // Max_Accel_Brake_Test tự điều khiển (APP_TEST_MOTION)
        return;
    }

    // 1e. Vòng ngoài đang đi thẳng / quay thì nó đặt vận tốc cho 2 bánh
    Motion_Update();
#if USE_SLIP_GUARD
    Traj_Observer_Step_2ms();                       // Phát hiện trượt bánh: hệ số gia tốc ramp + đóng băng khâu I
#endif

    // 1f. Gyro_Spin_Calibrate đang ghi: hướng gyro + chênh quãng đường 2 bánh + IR trước (APP_TEST_GYRO_CAL)
    HWT_SPIN_REC();

    // 2. PID tắt: thả động cơ đúng 1 lần (để main vẫn test PWM tay được), giữ PID sạch
    if (!motor_pid_enable) {
        if (pid_running) {
            Motor_SetPWM(0, 0);
            pid_running = 0;
        }
        ref_speed_left  = 0.0f;
        ref_speed_right = 0.0f;
        rot_d_prev      = 0.0f;
        a_prev_l        = 0.0f;
        a_prev_r        = 0.0f;
        PID_Reset(&pid_speed_left,  speed_left_mms);
        PID_Reset(&pid_speed_right, speed_right_mms);
        st_ramp = st_dclip = 0U;
        HWT_ST_REC();
        return;
    }
    pid_running = 1;

    // 3. Vận tốc đặt tăng/giảm dần (tránh trượt bánh và bão hòa PWM), tách 2 thành phần:
    //    - chung (tâm xe, (trái + phải) / 2): Ramp_Limit (đi thẳng / cua: theo hồ sơ tốc độ, còn lại MAX_ACCEL_MMS2), lúc
    //      tăng tốc còn giới hạn theo PWM còn lại của bánh chặt hơn (Ramp_AccelLimit)
    //    - lệch (lái, (phải - trái) / 2): Ramp_Limit riêng (hồ sơ SEARCH / RUN >= gia tốc lệch trong cung)
    //    Trước 30/11/2026 ramp từng bánh: lúc 2 bánh cùng đang tăng tốc, phần sửa hướng +-dv chỉ nằm ở vận tốc đích (cao
    //    hơn vận tốc đặt nhiều) nên bị ramp nuốt mất, giữ hướng gần như tắt suốt lúc tăng tốc (mô phỏng trần 1600 trên
    //    2 m: lệch hướng 5 độ, lệch ngang 50 mm). Quay tại chỗ (chung = 0) vẫn ramp như cũ
    {
        const float c_ref = 0.5f * (ref_speed_left + ref_speed_right);
        const float d_ref = 0.5f * (ref_speed_right - ref_speed_left);
        const float c_tgt = 0.5f * (target_speed_left + target_speed_right);
        const float d_tgt = 0.5f * (target_speed_right - target_speed_left);
        const float rl0 = ref_speed_left, rr0 = ref_speed_right;
        const float a_lim = Ramp_Limit() * SLIP_K;     // SLIP_K: < 1 khi đang trượt bánh (USE_SLIP_GUARD)
        const float a_up_cap = Ramp_LimitAtSpeed(fabsf(c_ref), a_lim);
        const float a_up  = fminf(Ramp_AccelLimit(&pid_speed_left,  ref_speed_left,  pwm_left,  a_prev_l, a_up_cap),
                                  Ramp_AccelLimit(&pid_speed_right, ref_speed_right, pwm_right, a_prev_r, a_up_cap));
        uint8_t up;
        const float c = Ramp_Wheel(c_ref, c_tgt, a_up, a_lim, &up);
        const float a_dl = Ramp_DiffLimit() * SLIP_K;
        const float a_av = (motion_mode == MOTION_CURVE) ? (AVOID_DIFF_ACCEL_MMS2 * AVOID_CURVE_GAIN) : AVOID_DIFF_ACCEL_MMS2;
        const float a_d = avoid_active ? fmaxf(a_av, a_dl) : a_dl;     // Đang né: lái nhanh hơn (trong cua x1.2)
        const float d = Ramp(d_ref, d_tgt, a_d * CONTROL_DT);
        if ((c == c_tgt) && (d == d_tgt)) {        // Đã tới: lấy đúng số đích (0 phải đúng 0 để Wheel_PID phanh hẳn)
            ref_speed_left  = target_speed_left;
            ref_speed_right = target_speed_right;
        } else {
            ref_speed_left  = c - d;
            ref_speed_right = c + d;
        }
        a_prev_l = (ref_speed_left  - rl0) / CONTROL_DT;
        a_prev_r = (ref_speed_right - rr0) / CONTROL_DT;
        st_ramp = (uint8_t)((a_up < a_lim) && up);
        st_dclip = (uint8_t)(fabsf(d_tgt - d_ref) > a_d * CONTROL_DT + 0.01f);
    }

    // 3b. Feedforward phần QUAY của thân xe (xem ROT_* ở pid.h): Ka mỗi bánh trong PID_Compute tính theo gia tốc của
    //     bánh đó = gia tốc chung -+ gia tốc lái; ở đây trả lại (1 - ROT_KA_FACTOR) x phần lái, cộng bù ma sát chống quay
    {
        const float d   = 0.5f * (ref_speed_right - ref_speed_left);
        const float a_d = (d - rot_d_prev) / CONTROL_DT;
        const float v   = 0.5f * (ref_speed_left + ref_speed_right);
        const float q   = 2.0f * d / TRACK_WIDTH_MM * ROT_FRICTION_LEVER_MM;   // Vận tốc ngang điểm trượt (mm/s)
        const float fr  = ROT_FRICTION_PWM * q / sqrtf(v * v + q * q + ROT_FRICTION_V0_MMS * ROT_FRICTION_V0_MMS);
        rot_d_prev = d;
        pid_speed_left.ff_extra  =  pid_speed_left.Ka  * (1.0f - ROT_KA_FACTOR) * a_d - fr;   // Quay trái: trái lùi bớt
        pid_speed_right.ff_extra = -pid_speed_right.Ka * (1.0f - ROT_KA_FACTOR) * a_d + fr;
    }

    // 4. Tính PID và xuất PWM
    Motor_SetPWM(Wheel_PID(&pid_speed_left,  ref_speed_left,  speed_left_mms),
                 Wheel_PID(&pid_speed_right, ref_speed_right, speed_right_mms));

#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
    // 5. Đang chạy PID_Test() thì ghi lại mẫu này
    if ((pid_log != NULL) && (pid_log_count < PID_LOG_SIZE)) {
        PIDLog_TypeDef *s = &pid_log[pid_log_count];
        s->ref_l  = (int16_t)ref_speed_left;
        s->meas_l = (int16_t)speed_left_mms;
        s->pwm_l  = (int16_t)pwm_left;
        s->ref_r  = (int16_t)ref_speed_right;
        s->meas_r = (int16_t)speed_right_mms;
        s->pwm_r  = (int16_t)pwm_right;
        pid_log_count++;
    }
#endif /* APP_OLD_TESTS */
    HWT_ST_REC();                          // 6. Straight_Test đang ghi (APP_TEST_MOTION)
}
// Ngắt TIM9 mỗi 2ms: đếm xung encoder vừa chạy được rồi chạy vòng PID vận tốc
void Motor_Speed_Tick(void)
{
    uint16_t curr_cnt_left = TIM3->CNT;
    uint16_t curr_cnt_right = TIM2->CNT;

    int16_t delta_pulse_left = (int16_t)(curr_cnt_left - prev_cnt_left);
    int16_t delta_pulse_right = (int16_t)(curr_cnt_right - prev_cnt_right);

    prev_cnt_left = curr_cnt_left;
    prev_cnt_right = curr_cnt_right;

    Motor_Speed_Control(delta_pulse_left, delta_pulse_right);
}
// Số đếm TIM3 (trái) / TIM2 (phải) mà Motor_Speed_Tick vừa đọc ở chu kỳ này (chưa nhân ENC_*_SIGN)
void Motor_EncoderCounts(uint16_t *left, uint16_t *right)
{
    *left  = prev_cnt_left;
    *right = prev_cnt_right;
}
// ĐẶT VẬN TỐC MONG MUỐN cho 2 bánh (mm/s, dương = chạy tới, âm = chạy lùi)
// Gọi lúc nào cũng được; xe tăng/giảm tốc dần tới giá trị mới. Đặt (0, 0) để giảm tốc rồi dừng.
// Hủy đoạn Move_Straight / Turn_Angle đang chạy (nếu có).
void Motor_SetSpeed(float left_mms, float right_mms)
{
    if (left_mms  >  MAX_SPEED_MMS) left_mms  =  MAX_SPEED_MMS;
    if (left_mms  < -MAX_SPEED_MMS) left_mms  = -MAX_SPEED_MMS;
    if (right_mms >  MAX_SPEED_MMS) right_mms =  MAX_SPEED_MMS;
    if (right_mms < -MAX_SPEED_MMS) right_mms = -MAX_SPEED_MMS;

    motion_mode        = MOTION_IDLE;          // Trước khi ghi vận tốc: ngắt không ghi đè lại nữa
    if (robot_lifted) {                        // Xe đang bị nhấc: không cho chạy
        Motor_Stop();
        return;
    }
    target_speed_left  = left_mms;
    target_speed_right = right_mms;
    motor_pid_enable   = 1;
}
// Dừng ngay: tắt PID và phanh 2 động cơ (không giảm tốc dần)
void Motor_Stop(void)
{
    motion_mode        = MOTION_IDLE;
    motor_pid_enable   = 0;
    target_speed_left  = 0.0f;
    target_speed_right = 0.0f;
    Motor_SetPWM(0, 0);
}

// ===== VÒNG NGOÀI: ĐI ĐÚNG QUÃNG ĐƯỜNG + GIỮ HƯỚNG / QUAY BẰNG GYRO =====
// Chạy trong ngắt TIM9 ngay trước PID vận tốc, ra vận tốc đặt cho 2 bánh:
//   đi thẳng : v theo quãng đường còn lại (giảm tốc vừa kịp dừng đúng chỗ) +- phần sửa hướng theo gyro
//   quay     : 2 bánh ngược chiều, tốc độ quay theo góc còn lại
// Hướng đích là TUYỆT ĐỐI (cộng dồn từ Motion_Begin): góc quay lệch 1 độ thì đoạn đi thẳng sau tự sửa,
// lần quay sau vẫn nhắm đúng góc gốc -> sai số không cộng dồn qua các góc của hình chữ nhật.
float Robot_Heading(void)
{
    return yaw_scale * yaw_angle;
}
static float Robot_Distance(void)         // Quãng đường tâm xe (mm)
{
    return 0.5f * (dist_left_mm + dist_right_mm);
}
static float Clamp(float x, float limit)
{
    if (x >  limit) return  limit;
    if (x < -limit) return -limit;
    return x;
}
// Vận tốc theo khoảng còn lại: tối đa v_max, gần đích giảm theo v = sqrt(2 * a * s) để vừa dừng đúng đích
// (còn lại âm = đã vượt qua -> chạy ngược lại)
static float Motion_Profile(float remaining, float v_max, float decel)
{
    float v = sqrtf(2.0f * decel * fabsf(remaining));
    if (v > v_max) v = v_max;
    return (remaining >= 0.0f) ? v : -v;
}
// Đường hãm tới điểm DỪNG theo hồ sơ tốc độ, 2 bậc (pid.h MP_STOP_TAIL_MMS): xa thì hãm MP->decel tới MP_STOP_TAIL_MMS
// ở r_t = tail^2 / (2 MOVE_DECEL_MMS2) trước đích, gần hơn r_t hãm nhẹ MOVE_DECEL_MMS2. Hồ sơ BASE (hãm = MOVE_DECEL): như cũ
static float Stop_Profile(float remaining, float v_max)
{
    const float d = MP->decel_mms2, d0 = MOVE_DECEL_MMS2;
    const float r = fabsf(remaining), r_t = MP_STOP_TAIL_MMS * MP_STOP_TAIL_MMS / (2.0f * d0);
    float v;
    if (d <= d0) return Motion_Profile(remaining, v_max, d);
    v = (r <= r_t) ? sqrtf(2.0f * d0 * r) : sqrtf(MP_STOP_TAIL_MMS * MP_STOP_TAIL_MMS + 2.0f * d * (r - r_t));
    if (v > v_max) v = v_max;
    return (remaining >= 0.0f) ? v : -v;
}
// KẾT THÚC CHUYỂN ĐỘNG (ngắt). Bản test: motion_mode = IDLE + motion_result (API chặn đọc). HSM: KHÔNG đổi trạng thái,
// chỉ báo bộ phân xử (Robot_MotionReport: event_flags + kết quả MRES_*), rồi giữ vận tốc 0 tới khi trạng thái đổi
static void Motion_Finish(MotionResult r, uint32_t evt, uint8_t mres)
{
#if MOTION_HSM
    if (!TEST_OVR_ACTIVE()) {
        motion_result = r;
        if (!mech_done) {
            mech_done = 1;
            Robot_MotionReport(evt, mres);
        }
        return;
    }
#endif
    (void)evt;
    (void)mres;
    motion_mode   = MOTION_IDLE;
    motion_result = r;
}
#if MOTION_HSM
#define MFIN(r, evt, mres)    Motion_Finish((r), (evt), (mres))
#define MEVT(evt)             Robot_RaiseEvent(evt)
#else
#define MFIN(r, evt, mres)    Motion_Finish((r), 0U, 0U)      // evt / mres không dùng ở bản test
#define MEVT(evt)             ((void)0)
#endif
// Vận tốc tối đa khi thấy tường trước (front_mm = mm mũi - tường, mắt trước gần hơn): từ move_speed_mms ở WALL_SLOW_MM
// giảm tới WALL_APPROACH_MMS ở WALL_TARGET_MM. 12/12/2026: v^2 tuyến tính theo khoảng cách mm (hãm đều); trước nội suy
// theo 1/sqrt(IR) làm khoảng cách gần đúng
static float Wall_SpeedLimit(float front_mm)
{
    float v_max = move_speed_mms, v_min = WALL_APPROACH_MMS;
    if (front_mm >= WALL_SLOW_MM) return v_max;
    if (MPROF_IS_RUN(mp_sel)) {
        // 16/12/2026 (chỉ MODE 2 SPEED_RUN): đường bao hãm đúng theo gia tốc MP->decel_mms2, không trải cố định 114.5 mm
        // -> không hãm sớm vô ích ở đoạn dừng tốc độ trung bình và không tạo bậc tụt tốc so với Stop_Profile tại 140 mm.
        const float d_rem = fmaxf(front_mm - WALL_TARGET_MM, 0.0f);
        const float v_phys = sqrtf(v_min * v_min + 2.0f * MP->decel_mms2 * d_rem);
        return fminf(v_max, v_phys);
    }
    // BASE / SEARCH (MODE 1 / MODE 3 / lượt về): giữ nguyên 100 % công thức cũ để có biên an toàn cho tường bất ngờ
    // Đặt nhanh hơn STRAIGHT_VLIM_MIN_MMS: động cơ có thể không chạy tới move_speed_mms -> dựng đường hãm từ vận tốc đã
    // đạt thật. Dựng theo số đặt (vd 1000 trong khi xe chỉ chạy ~550) thì hãm quá muộn: mô phỏng đâm tường
    if (v_max > STRAIGHT_VLIM_MIN_MMS) v_max = fmaxf(STRAIGHT_VLIM_MIN_MMS, straight_vpeak);
    if (v_max <= v_min) return v_max;
    float frac = (front_mm - WALL_TARGET_MM) / (WALL_SLOW_MM - WALL_TARGET_MM);   // 1: ở WALL_SLOW_MM, 0: WALL_TARGET_MM
    if (frac < 0.0f) frac = 0.0f;
    return sqrtf(v_min * v_min + (v_max * v_max - v_min * v_min) * frac);
}
// Trần vận tốc đi thẳng theo SỨC ĐỘNG CƠ (xem STRAIGHT_PWM_HEADROOM, pid.h), gọi mỗi 2ms lúc đang đi thẳng.
// Bánh nào gần hết PWM: trần = vận tốc thật đang chạy (không dưới STRAIGHT_VLIM_MIN_MMS); không thì nâng dần tới số đặt
// Đang tăng tốc (vận tốc đặt tâm sau ramp còn thấp hơn đích quá 2 bước ramp): không hạ trần, Ramp_AccelLimit đã giữ
// PWM. Hạ trần ở đây lúc tăng tốc thì khâu P / I vượt ngưỡng chốc lát là trần tụt về vận tốc đang chạy rồi chỉ nâng lại
// STRAIGHT_VLIM_RISE_MMS2 (mô phỏng 30/11/2026: trần 1600 trên 2 m chỉ đạt ~1080 mm/s)
static float Straight_SpeedCeiling(void)
{
    const uint8_t is_run = (uint8_t)MPROF_IS_RUN(mp_sel);
    int32_t p_chk;
    if (is_run != 0U) {
        // 16/12/2026 (chỉ MODE 2 SPEED_RUN): chỉ xét PWM cùng chiều di chuyển để không hạ trần giả khi đang phanh âm
        const int32_t pl = (move_target_mm >= 0.0f) ? pwm_left  : -pwm_left;
        const int32_t pr = (move_target_mm >= 0.0f) ? pwm_right : -pwm_right;
        p_chk = (pl > pr) ? pl : pr;
    } else {
        // BASE / SEARCH (MODE 1 / MODE 3 / lượt về): giữ nguyên 100 % logic cũ
        const int32_t pl = (pwm_left  >= 0) ? pwm_left  : -pwm_left;
        const int32_t pr = (pwm_right >= 0) ? pwm_right : -pwm_right;
        p_chk = (pl > pr) ? pl : pr;
    }
    const uint8_t ramping = (0.5f * fabsf(target_speed_left + target_speed_right) -
                             0.5f * fabsf(ref_speed_left + ref_speed_right)) > 2.0f * Ramp_Limit() * CONTROL_DT;
    const float rise = (is_run != 0U) ? MP_RUN_VLIM_RISE_MMS2 : STRAIGHT_VLIM_RISE_MMS2;
    float ref;
    if (!ramping && (p_chk >= (PWM_MAX - STRAIGHT_PWM_HEADROOM))) {
        straight_vlim = fminf(straight_vlim, fmaxf(0.5f * fabsf(speed_left_mms + speed_right_mms), STRAIGHT_VLIM_MIN_MMS));
    } else {
        straight_vlim = fminf(straight_vlim + rise * CONTROL_DT, move_speed_mms);
    }
    ref = 0.5f * fabsf(ref_speed_left + ref_speed_right);
    if (ref > straight_vpeak) straight_vpeak = ref;
    return straight_vlim;
}
// Cân giữa ô (đi thẳng tới, xem WALL_CENTER_ ở pid.h): góc lái thêm (độ, dương = sang trái) từ 2 mắt bên.
// v: vận tốc đặt hiện tại, front: mắt trước gần hơn. Không có tường bên / tường trước quá gần: 0 (chỉ giữ hướng gyro)
// ----- SỬA HỆ HƯỚNG THEO VÁCH BÊN (pid.h WALL_FRAME_*), mỗi chu kỳ khi đi thẳng -----
typedef struct { float s0, n, sx, sz, sxx, sxz, szz; } WallFrameFit;   // Hồi quy z theo x = s - s0
static WallFrameFit wf_fit[2];                   // 0 vách trái, 1 vách phải
static float wf_yb = 0.0f, wf_s_prev = 0.0f, wf_h = 0.0f;   // Dời ngang tin theo gyro, quãng / hướng đích chu kỳ trước
static float wf_pending_deg = 0.0f;                         // Góc sửa hệ hướng đang chờ xả từ từ (WALL_FRAME_SLEW_DEG / 2 ms)
static uint8_t wf_on = 0U;
static void Wall_FrameSlew(void)
{
    if (wf_pending_deg != 0.0f) {
        const float step = Clamp(wf_pending_deg, WALL_FRAME_SLEW_DEG);
        yaw_angle      -= step / yaw_scale;
        wf_pending_deg -= step;
        if (fabsf(wf_pending_deg) < 1e-4f) wf_pending_deg = 0.0f;
    }
}
static void Wall_FrameFitReset(WallFrameFit *f)
{
    f->n = f->sx = f->sz = f->sxx = f->sxz = f->szz = 0.0f;
}
static void Wall_FrameReset(void)
{
    Wall_FrameFitReset(&wf_fit[0]);
    Wall_FrameFitReset(&wf_fit[1]);
    wf_on = 0U;
}
static void Wall_FrameUpdate(float v, float front_mm)
{
    const float s = Robot_Distance();
    const float beta = Robot_Heading() - heading_target;           // Lệch hướng xe tin (độ, gồm lái cân giữa / né)
    uint8_t side;
    if (!wall_frame_enable || v < WALL_FRAME_MIN_MMS || front_mm < WALL_CENTER_FRONT_MM || fabsf(beta) > 10.0f ||
        (wf_on && (heading_target != wf_h || fabsf(s - wf_s_prev) > 10.0f))) {
        Wall_FrameReset();                                          // Đổi đoạn / hướng / ngắt quãng: bắt đầu lại
        if (!wall_frame_enable || v < WALL_FRAME_MIN_MMS || front_mm < WALL_CENTER_FRONT_MM || fabsf(beta) > 10.0f) return;
    }
    if (!wf_on) {
        wf_on = 1U;
        wf_yb = 0.0f;
    } else {
        wf_yb += (s - wf_s_prev) * sinf(beta * DEG2RAD);
    }
    wf_s_prev = s;
    wf_h = heading_target;
    for (side = 0U; side < 2U; side++) {
        WallFrameFit *f = &wf_fit[side];
        const float d = (side != 0U) ? IR_R_MM() : IR_L_MM();
        float x, z;
        if (d > WALL_FRAME_PRESENT_MM) {
            Wall_FrameFitReset(f);
            continue;
        }
        // 11/12/2026: bù ĐÒN BẨY MẮT. Mắt bên nhìn vách ở SIDE_EYE_LOOK_MM (91.5 mm) trước trục: xe xoay lệch beta thì số
        // đọc đổi ngay -91.5 x beta (cả 2 bên, cùng dấu trong z) trong khi dời ngang trục wf_yb chưa đổi. Lái cân giữa ô
        // làm beta đổi trong cửa sổ (vd 2 -> 0 độ trên 150 mm) -> hệ số góc lệch ~1.2 độ (mô phỏng chochi 11/12: sửa SAI hệ
        // hướng 0.7 - 1.15 độ rồi trôi dần trong chuỗi cua bậc thang). Cộng lại 91.5 x sin(beta) thì z chỉ còn lệch hệ hướng
        z = ((side != 0U) ? (wf_yb - d) : (wf_yb + d)) + SIDE_EYE_LOOK_MM * sinf(beta * DEG2RAD);   // Hệ số góc = sin(lệch hệ)
        if (f->n == 0.0f) f->s0 = s;
        x = s - f->s0;
        f->n += 1.0f; f->sx += x; f->sz += z; f->sxx += x * x; f->sxz += x * z; f->szz += z * z;
        if (x >= WALL_FRAME_WIN_MM && f->n >= (float)WALL_FRAME_MIN_N) {
            const float den = f->n * f->sxx - f->sx * f->sx;
            if (den > 1e-3f) {
                const float b = (f->n * f->sxz - f->sx * f->sz) / den;
                const float a = (f->sz - b * f->sx) / f->n;
                const float rss = f->szz - a * f->sz - b * f->sxz;
                const float rms = sqrtf(fmaxf(rss, 0.0f) / f->n);
                const float e_deg = asinf(Clamp(b, 0.5f)) * (180.0f / 3.14159265f);
                if (rms <= WALL_FRAME_RES_MM && fabsf(e_deg) <= WALL_FRAME_MAX_DEG) {
                    const float corr = WALL_FRAME_GAIN * e_deg;
                    wf_pending_deg += corr;                         // Tích lũy để Wall_FrameSlew xả dần (tránh bước nhảy 40 dps)
                    wall_frame_last_deg = corr;
                    wall_frame_fixes++;
                    Wall_FrameReset();                              // Hệ hướng vừa đổi: đo lại từ đầu
                    return;
                }
            }
            Wall_FrameFitReset(f);
        }
    }
}
// ----- HIỆU CHỈNH VỊ TRÍ DỌC ENCODER THEO CẠNH MẤT TƯỜNG (pid.h POST_EDGE_*) -----
// Không gán đè dist_left_mm / dist_right_mm; chỉ dịch gốc đoạn thẳng move_start_mm (hoặc mốc cua cv_s_*).
// 14/12/2026: dùng thẳng adc_value[] (OVS 10 mẫu / 2 ms, bỏ trung vị 3 dư thừa -> trễ 2.0 ms), lọc nền ir_base/d_base
// theo quãng đường (12 mm), giữ d_ref theo LED CAL (wall_ctr_l/r_mm), bù góc lệch hướng thân xe (cổng +-4 độ), tách
// done_cell riêng 2 bên + trộn Kalman 1D theo phương sai dọc pe_p_mm2 và phương sai riêng 2 mắt (R_L=30, R_R=8 mm^2).
typedef struct {
    uint8_t  ri;
    uint8_t  armed;
    float    ring_ir[8];
    float    ring_d[8];
    float    sig_prev;
    float    wall_mm;
    float    ir_base;
    float    d_base;
    float    drop_mm;
    uint8_t  pend;         // Đã cắt ngưỡng 50% ir_base, chờ xác nhận khoảng mở (> SIDE_WALL_DETECT_MM)
    int16_t  pend_k;       // Cột k của lần chờ
    int16_t  done_cell;    // Cột k gần nhất đã sửa của RIÊNG bên này (mắt trái không chặn mắt phải)
    float    pend_err;     // Sai số dọc thô tính lúc tụt (mm)
    float    pend_mm;      // Quãng đã đi từ lúc tụt
} PostEdgeSide;
static PostEdgeSide pe_side[2];
static float   pe_s_prev       = 0.0f;
static float   pe_p_mm2        = POST_EDGE_P_INIT_MM2;   // Phương sai dọc hiện tại của đoạn (Kalman 1D)
static float   pe_raw_err_last = 0.0f;                   // Sai số thô chưa nhân gain K để cấp cho ODO_ALONG_FIX_ISR
static uint8_t pe_init         = 0U;

static void SideWallHold_Reset(void);
static void PostEdge_Reset(void)
{
    pe_init         = 0U;
    pe_p_mm2        = POST_EDGE_P_INIT_MM2;
    pe_raw_err_last = 0.0f;
    pe_side[0].armed     = pe_side[1].armed     = 0U;
    pe_side[0].pend      = pe_side[1].pend      = 0U;
    pe_side[0].done_cell = pe_side[1].done_cell = -1;
    pe_side[0].wall_mm   = pe_side[1].wall_mm   = 0.0f;
    SideWallHold_Reset();                   // 11/12/2026: gốc đoạn thẳng mới -> bộ theo dõi vách / xung cột cũng làm lại
}

static float PostEdge_Update(float s, float v_mms, uint8_t shift_s_origin)
{
    float corr_total = 0.0f;
    float raw_w_sum  = 0.0f;
    float raw_inv_v  = 0.0f;
    uint8_t corr_n   = 0U;
    float ds;
    uint8_t side;

    if (!PE_ACTIVE() || (v_mms < POST_EDGE_MIN_SPEED_MMS)) {
        pe_init = 0U;
        return 0.0f;
    }
    if (pe_init == 0U) {
        for (side = 0U; side < 2U; side++) {
            PostEdgeSide *p = &pe_side[side];
            const uint16_t raw = (side == 0U) ? adc_value[1] : adc_value[2];
            const float d = (side == 0U) ? IR_L_RawToMM(raw) : IR_R_RawToMM(raw);
            uint8_t j;
            p->ri    = 0U;
            p->armed = 0U;
            for (j = 0U; j < 8U; j++) {
                p->ring_ir[j] = (float)raw;
                p->ring_d[j]  = d;
            }
            p->sig_prev = (float)raw;
            p->pend     = 0U;
            p->ir_base  = (float)raw;
            p->d_base   = d;
            p->wall_mm  = 0.0f;
            p->drop_mm  = 0.0f;
        }
        pe_s_prev = s;
        pe_init   = 1U;
        return 0.0f;
    }
    ds = s - pe_s_prev;
    if ((ds < 0.0f) || (ds > 20.0f)) {
        pe_s_prev = s;
        return 0.0f;
    }
    pe_p_mm2 = fminf(pe_p_mm2 + POST_EDGE_Q_MM2_PER_MM * ds, 2500.0f);

    {
        const float head_err_deg = Robot_Heading() - heading_target;
        const float alpha_base   = fminf(ds / POST_EDGE_BASE_TAU_MM, 0.40f);
        int32_t lag_i = (int32_t)(POST_EDGE_BASE_LAG_MM / fmaxf(ds, 0.5f) + 0.5f);
        if (lag_i < 1) lag_i = 1;
        if (lag_i > 7) lag_i = 7;

        for (side = 0U; side < 2U; side++) {
            PostEdgeSide *p = &pe_side[side];
            const uint16_t raw = (side == 0U) ? adc_value[1] : adc_value[2];
            const float sig    = (float)raw;
            const float d      = (side == 0U) ? IR_L_RawToMM(raw) : IR_R_RawToMM(raw);
            const uint8_t idx_old = (uint8_t)((p->ri + 8U - (uint8_t)lag_i) & 7U);
            const float old_ir = p->ring_ir[idx_old];
            const float old_d  = p->ring_d[idx_old];

            // Chỉ sửa khi đi từ CÓ tường sang KHÔNG tường: sau khi cắt sườn xuống 50% ir_base (pend = 1),
            // mắt phải xác nhận thực sự mở (d > SIDE_WALL_DETECT_MM) trong vòng POST_EDGE_OPEN_SPAN_MM mới sửa.
            if (p->pend != 0U) {
                p->pend_mm += ds;
                if (d > SIDE_WALL_DETECT_MM) {                  // Đã xác nhận khoảng mở (> 80 mm)
                    p->pend = 0U;
                    if (p->pend_k != p->done_cell) {
                        const float r_var = (side == 0U) ? POST_EDGE_R_L_MM2 : POST_EDGE_R_R_MM2;
                        float kg          = pe_p_mm2 / (pe_p_mm2 + r_var);
                        if ((mp_sel == MPROF_RUN_MAX) && (v_mms >= MP_RUN2_PE_V_MIN_MMS) && (kg < MP_RUN2_PE_MIN_KG)) {
                            kg = MP_RUN2_PE_MIN_KG;             // Tầng 2: xóa mạnh >= 75% độ trượt ngay sườn mất tường đầu tiên
                        }
                        const float raw_e = p->pend_err - corr_total;
                        const float c_s   = kg * raw_e;
                        corr_total += c_s;
                        pe_p_mm2   *= (1.0f - kg);
                        raw_w_sum  += p->pend_err / r_var;
                        raw_inv_v  += 1.0f / r_var;
                        corr_n++;
                        p->done_cell = p->pend_k;
                    }
                } else if ((p->pend_mm > POST_EDGE_OPEN_SPAN_MM) ||
                           ((p->pend_mm > 6.0f) && (d <= POST_EDGE_PLATEAU_MAX_MM) &&
                            (sig >= POST_EDGE_PLATEAU_FRAC * p->ir_base))) {
                    p->pend = 0U;                               // Vẫn còn vách (nối vách / cột giữa 2 vách): bỏ
                } else {
                    /* Đang chờ mắt ra khỏi sườn tới vùng mở > 80 mm */
                }
            }
            p->ring_ir[p->ri] = sig;
            p->ring_d[p->ri]  = d;
            p->ri = (uint8_t)((p->ri + 1U) & 7U);

            // Chỉ coi là đang nằm trên mặt bằng vách khi d <= POST_EDGE_PLATEAU_MAX_MM VÀ IR chưa bắt đầu tụt sườn
            if ((d <= POST_EDGE_PLATEAU_MAX_MM) &&
                ((p->wall_mm == 0.0f) || (sig >= POST_EDGE_PLATEAU_FRAC * p->ir_base))) {
                if (p->wall_mm == 0.0f) {
                    p->ir_base = sig;
                    p->d_base  = d;
                } else if (old_d <= (POST_EDGE_PLATEAU_MAX_MM - 4.0f)) {
                    p->ir_base += alpha_base * (old_ir - p->ir_base);
                    p->d_base  += alpha_base * (old_d  - p->d_base);
                }
                p->wall_mm += ds;
                p->drop_mm  = 0.0f;
                if (p->wall_mm >= POST_EDGE_MIN_WALL_MM) {
                    p->armed = 1U;
                }
            } else if (p->armed != 0U) {
                const float thr = POST_EDGE_DROP_FRAC * p->ir_base;
                p->drop_mm += ds;
                if ((p->sig_prev >= thr) && (sig < thr) && (p->drop_mm <= POST_EDGE_DROP_SPAN_MM)) {
                    const float frac = (p->sig_prev > sig) ? ((p->sig_prev - thr) / (p->sig_prev - sig)) : 0.0f;
                    const float s_cross = (pe_s_prev + frac * ds) - (v_mms * POST_EDGE_IR_DELAY_S);
                    const int16_t k = (int16_t)floorf((s_cross + 0.5f * CURVE_CELL_MM) / CURVE_CELL_MM);
                    const float d_ref  = (side == 0U) ? wall_ctr_l_mm         : wall_ctr_r_mm;
                    const float pe_off = (side == 0U) ? POST_EDGE_OFFSET_L_MM : POST_EDGE_OFFSET_R_MM;
                    const float pe_tan = (side == 0U) ? POST_EDGE_TAN_L       : POST_EDGE_TAN_R;
                    if ((k >= 0) && (k != p->done_cell) &&
                        (fabsf(p->d_base - d_ref) <= POST_EDGE_MAX_LAT_MM) &&
                        (fabsf(head_err_deg) <= POST_EDGE_MAX_HEAD_DEG)) {
                        // Mũi quay trái (head_err_deg > 0): mắt trái nhìn ngắn lại -> s_true TĂNG (+1); mắt phải nhìn xa hơn -> s_true GIẢM (-1)
                        const float yaw_sgn  = (side == 0U) ? 1.0f : -1.0f;
                        const float yaw_corr = yaw_sgn * (p->d_base * (1.0f + pe_tan * pe_tan) + POST_EDGE_EYE_W_MM) *
                                               (head_err_deg * DEG2RAD);
                        const float s_true   = (float)k * CURVE_CELL_MM + pe_off
                                             - pe_tan * (p->d_base - d_ref) + yaw_corr;
                        const float err      = s_cross - s_true;
                        const float max_corr = ((mp_sel == MPROF_RUN_MAX) && (v_mms >= MP_RUN2_PE_V_MIN_MMS))
                                             ? MP_RUN2_PE_MAX_CORR_MM : POST_EDGE_MAX_CORR_MM;
                        if (fabsf(err) <= max_corr) {
                            p->pend     = 1U;
                            p->pend_k   = k;
                            p->pend_err = err;
                            p->pend_mm  = 0.0f;
                        }
                    }
                    p->armed   = 0U;
                    p->wall_mm = 0.0f;
                } else if (p->drop_mm > POST_EDGE_DROP_SPAN_MM) {
                    p->armed   = 0U;
                    p->wall_mm = 0.0f;
                }
            } else {
                p->wall_mm = 0.0f;
            }
            p->sig_prev = sig;
        }
    }
    pe_s_prev = s;
    if (corr_n > 0U) {
        if (shift_s_origin != 0U) {
            pe_s_prev -= corr_total;
            // Nếu bên kia đang chờ xác nhận mở (pend = 1), dịch pend_err theo đúng lượng vừa sửa để tránh cộng chồng
            for (side = 0U; side < 2U; side++) {
                if (pe_side[side].pend != 0U) {
                    pe_side[side].pend_err -= corr_total;
                }
            }
        }
        pe_raw_err_last   = (raw_inv_v > 0.0f) ? (raw_w_sum / raw_inv_v) : corr_total;
        post_edge_fixes++;
        post_edge_last_mm = corr_total;
        return corr_total;
    }
    return 0.0f;
}

// ----- BỘ THEO DÕI VÁCH BÊN THEO QUÃNG ĐƯỜNG (pid.h WALL_HOLD_*; 12/12/2026 bỏ nhận biết / đồng bộ theo cột đơn lẻ) -----
// Chạy trong ngắt TIM9, chỉ đoạn thẳng vuông góc. s = quãng theo lưới ô (0 ở tâm ô bắt đầu, k*180 ở tâm ô k)
// 12/12/2026: 2 cửa sổ theo quãng đường cho mỗi ô k - CÓ vách [k*180 - 140, k*180 - 105] và KHÔNG vách
// [k*180 - 180, k*180 - 130] (13/12/2026: CÓ [k*180 - 125, k*180 - 115], KHÔNG [k*180 - 180, k*180 - 115], cửa sổ CÓ
// lấy 5 mẫu mới nhất thay vì chốt nhóm đầu, xem pid.h WALL_HOLD_WIN_*). Người dùng (12/12): chỉ cần TRUNG BÌNH 5 MẪU LIÊN TIẾP trong cửa sổ thỏa là chốt ngay,
// không đếm cả quãng quét -> 1 vòng đệm 5 mẫu dùng chung (uint8 mm) + mỗi cửa sổ vài byte cờ. Cửa sổ có tường: trung bình
// <= SIDE_WALL_DETECT_MM -> có vách; cửa sổ không tường: trung bình > SIDE_WALL_DETECT_MM -> không vách. Mỗi cửa sổ chốt
// kết quả ô cũ khi sang ô mới (luồng chính đọc muộn vẫn được)
#define SWIN_WALL  0U
#define SWIN_OPEN  1U
typedef struct {
    int16_t k;             // Ô đang theo dõi
    uint8_t n;             // Số mẫu đã lấy trong cửa sổ của ô k (bão hòa 255)
    uint8_t hit;           // bit0 trái / bit1 phải: đã có trung bình 5 mẫu thỏa
    int16_t lk;            // Ô đã chốt
    uint8_t lok;           // Ô đã chốt có đủ SIDE_WIN_AVG_N mẫu
    uint8_t lhit;
} SideWin_t;
static SideWin_t     swin[2];
static const float   swin_start[2] = { WALL_HOLD_WIN_START_MM, OPEN_HOLD_WIN_START_MM };
static const float   swin_end[2]   = { WALL_HOLD_WIN_END_MM,   OPEN_HOLD_WIN_END_MM };
static uint8_t       sw_ring[2][SIDE_WIN_AVG_N];   // 5 mẫu gần nhất mỗi mắt (mm, kẹp 255)
static uint8_t       sw_ring_i = 0U;
static float   swh_s_prev = 0.0f;
static uint8_t swh_init = 0U;

static void SideWallHold_Reset(void)
{
    uint8_t w;
    swh_init = 0U;
    for (w = 0U; w < 2U; w++) {
        swin[w].k    = -1;
        swin[w].n    = 0U;
        swin[w].hit  = 0U;
        swin[w].lk   = -1;
        swin[w].lok  = 0U;
        swin[w].lhit = 0U;
    }
}
// Gốc quãng đường vừa bị dịch corr (PostEdge): s mới = s cũ - corr
static void SideWallHold_Shift(float corr)
{
    swh_s_prev -= corr;
}
// Kết quả cửa sổ w cho ô cell_k (đang theo dõi hoặc đã chốt): trả 1 khi đủ 5 mẫu, *hit = bit trái / phải. Gọi khi đã tắt ngắt
static uint8_t SideWin_Get(const SideWin_t *w, int16_t cell_k, uint8_t *hit)
{
    uint8_t ok = 0U;
    if ((w->k == cell_k) && (w->n >= SIDE_WIN_AVG_N)) {
        *hit = w->hit;
        ok = 1U;
    } else if ((w->lk == cell_k) && (w->lok != 0U)) {
        *hit = w->lhit;
        ok = 1U;
    } else {
        /* Không đủ dữ liệu */
    }
    return ok;
}
// Mỗi 2 ms (đang tiến): đẩy mẫu vào vòng đệm, cửa sổ nào đủ 5 mẫu bên trong thì xét trung bình 5 mẫu
static void SideWallHold_Update(float s)
{
    // Trung bình > ngưỡng <=> tổng > N x ngưỡng (SIDE_WALL_DETECT_MM 80 mm, cả 2 mắt)
    const uint16_t thr_sum[2] = { (uint16_t)((float)SIDE_WIN_AVG_N * SIDE_WALL_DETECT_MM),
                                  (uint16_t)((float)SIDE_WIN_AVG_N * SIDE_WALL_DETECT_MM) };
    uint16_t sum[2] = { 0U, 0U };
    float    ds;
    uint8_t  i;
    uint8_t  w;

    if (swh_init == 0U) {
        swh_s_prev = s;
        swh_init   = 1U;
        return;
    }
    ds = s - swh_s_prev;
    swh_s_prev = s;
    if ((ds <= 0.0f) || (ds > 20.0f)) {
        return;                                         // Đứng / lùi / gốc nhảy: không tính
    }
    {
        const float d0 = IR_L_RawToMM(IR_L_MedRaw());
        const float d1 = IR_R_RawToMM(IR_R_MedRaw());
        sw_ring[0][sw_ring_i] = (uint8_t)fminf(fmaxf(d0, 0.0f), 255.0f);
        sw_ring[1][sw_ring_i] = (uint8_t)fminf(fmaxf(d1, 0.0f), 255.0f);
        sw_ring_i = (uint8_t)((sw_ring_i + 1U) % SIDE_WIN_AVG_N);
    }
    for (i = 0U; i < 2U; i++) {
        uint8_t j;
        for (j = 0U; j < SIDE_WIN_AVG_N; j++) {
            sum[i] = (uint16_t)(sum[i] + sw_ring[i][j]);
        }
    }
    for (w = 0U; w < 2U; w++) {
        SideWin_t *p = &swin[w];
        const int16_t k = (int16_t)floorf((s + swin_start[w]) / CURVE_CELL_MM);
        if (k != p->k) {
            if (p->k >= 1) {                            // Chốt ô cũ
                p->lk   = p->k;
                p->lok  = (uint8_t)(p->n >= SIDE_WIN_AVG_N);
                p->lhit = p->hit;
            }
            p->k   = k;
            p->n   = 0U;
            p->hit = 0U;
        }
        if (s <= ((float)k * CURVE_CELL_MM - swin_end[w])) {
            if (p->n < 255U) {
                p->n++;
            }
            if (p->n >= SIDE_WIN_AVG_N) {               // 5 mẫu gần nhất đều nằm trong cửa sổ
                if (w == SWIN_WALL) {
                    // 13/12/2026: cửa sổ có tường theo 5 mẫu MỚI NHẤT (ghi đè), lúc đóng = 5 mẫu cuối, xa cột phía sau
                    // nhất. Chốt nhóm đầu (gần cột) đọc nhầm đuôi chùm tia ở cột thành vách (ô 2 sau cua)
                    p->hit = 0U;
                }
                for (i = 0U; i < 2U; i++) {
                    const uint8_t open = (uint8_t)(sum[i] > thr_sum[i]);
                    if (open == (uint8_t)(w == SWIN_OPEN)) {
                        p->hit |= (uint8_t)(1U << i);
                    }
                }
            }
        }
    }
}

bool Motion_GetLateralMM(float *lat_mm)
{
    bool ok;
    __disable_irq();
    ok = (lat_est_ok != 0U);
    *lat_mm = lat_est_mm;
    __enable_irq();
    return ok;
}

bool Motion_GetSideWallConfirmed(uint8_t cell_k, bool *has_left, bool *has_right)
{
    uint8_t wh = 0U;
    uint8_t oh = 0U;
    uint8_t wv;
    uint8_t ov;
    bool    has[2];
    uint8_t i;
    __disable_irq();
    wv = SideWin_Get(&swin[SWIN_WALL], (int16_t)cell_k, &wh);
    ov = SideWin_Get(&swin[SWIN_OPEN], (int16_t)cell_k, &oh);
    __enable_irq();
    if ((wv == 0U) && (ov == 0U)) {
        return false;                                   // Ô này không đủ dữ liệu: người gọi tự đọc trực tiếp
    }
    for (i = 0U; i < 2U; i++) {
        const uint8_t bit = (uint8_t)(1U << i);
        if ((wv != 0U) && ((wh & bit) != 0U)) {
            has[i] = true;                              // Cửa sổ có tường: 5 mẫu cuối TB <= 80 -> có vách (thắng khi mâu thuẫn)
        } else if ((ov != 0U) && ((oh & bit) != 0U)) {
            has[i] = false;                             // Cửa sổ không tường: trung bình 5 mẫu > 80 -> không vách
        } else if (wv != 0U) {
            has[i] = false;                             // Cửa sổ có tường đủ mẫu, 5 mẫu cuối TB > 80
        } else {
            has[i] = true;                              // Chỉ cửa sổ không tường đủ mẫu, chưa lần nào > 100
        }
    }
    *has_left  = has[0];
    *has_right = has[1];
    return true;
}

// ===== ĐỒNG BỘ TRỤ GÓC & TRÁNH TRỤ KHI CHẠY THẲNG CHÉO 45 ĐỘ (09/12/2026) =====
static uint8_t straight_diag_mode     = 0U;     // 1: đang chạy thẳng chéo 45 độ (tắt Wall_Center / Wall_Frame / dừng tường trước)
static float   straight_diag_edge_off = 90.0f;  // Khoảng cách từ gốc đoạn thẳng tới trung điểm cạnh kế tiếp (mm; tâm ô = 90 mm)
static float   straight_pe_off_mm     = 0.0f;   // Độ lệch pha từ tâm ô cho PostEdge_Update trên đoạn thẳng vuông góc (mm)
static float   straight_diag_lat_mm   = 0.0f;   // Lệch ngang odometry tích phân trên đoạn thẳng chéo (+ = lệch trái, mm)
static float   straight_diag_s_prev   = 0.0f;   // Quãng đường chu kỳ trước để tích phân straight_diag_lat_mm
static uint8_t straight_chain_next    = 0U;     // 1: cuối đoạn thẳng chuyển thẳng sang phần tử kế của run_queue[] ở tốc độ move_slow_v
static uint8_t q_chain_active         = 0U;     // 1: đang nối chuỗi run_queue[] liên tục (giữ gốc quãng đường không trượt lượng tử)
static float   q_next_origin_mm       = 0.0f;   // Gốc quãng đường chính xác cho phần tử kế tiếp trong run_queue[]
static float   q_next_ds_corr         = 0.0f;   // Lượng bù dọc chiếu từ sai số ngang cuối cung trước
static float   q_next_lat_mm          = 0.0f;   // Lệch ngang cuối cung truyền sang đoạn chéo / cung kế tiếp (mm)
// FrontFix (13/12/2026, pid.h FRONT_FIX_*): mốc mắt trước lúc bắt đầu cung kế (0 = không), tổng / số mẫu sai số, đã chốt
static float   ff_ref_mm              = 0.0f;
static float   ff_sum                 = 0.0f;
static uint8_t ff_n                   = 0U;
static uint8_t ff_done                = 0U;
volatile uint16_t ff_fix_n = 0U, ff_skip_n = 0U;
volatile float    ff_last_mm = 0.0f;
static float   ff_slip_seg_mm         = 0.0f;   // Tổng bù trượt tiền định đã cộng trong đoạn thẳng hiện tại (Tầng 2, kẹp +-20 mm)

typedef struct {
    uint8_t in_peak;
    float   d_min;
    float   u_at_min;
    int16_t done_step;
} DiagPostSide;
static DiagPostSide dp_side[2];
static int8_t       dp_last_sgn       = 0;      // Dấu sai số đỉnh trụ chéo trước (+1 / -1) cho cổng 2 đỉnh Tầng 2

#if MOTION_HSM || APP_TEST_MOTION   /* Chỉ hàng đợi MODE 2 (HSM) và Diag_Zigzag_Test gọi: bản test không có bài test thì không dịch */
static void DiagPost_Reset(void)
{
    dp_side[0].in_peak   = dp_side[1].in_peak   = 0U;
    dp_side[0].d_min     = dp_side[1].d_min     = 999.0f;
    dp_side[0].u_at_min  = dp_side[1].u_at_min  = 0.0f;
    dp_side[0].done_step = dp_side[1].done_step = -100;
    dp_last_sgn          = 0;
}
#endif

// Bắt cực tiểu khoảng cách (đỉnh phản xạ) khi tia mắt bên quét ngang qua trụ góc 12x12 mm mỗi bước chéo 127.28 mm.
// 14/12/2026: đọc IR_L_MedMM()/IR_R_MedMM() (OVS 10 mẫu 2 ms, không qua IIR -> đỉnh sắc nét, trễ 2.0 ms khớp adc.c mới),
// tách done_step riêng 2 bên và thêm cổng góc lệch hướng +-POST_EDGE_MAX_HEAD_DEG.
static float DiagPost_Update(float s, float v_mms)
{
    const float u = s - straight_diag_edge_off;
    const float head_err_deg = Robot_Heading() - heading_target;
    float corr_sum = 0.0f;
    uint8_t corr_n = 0U;
    uint8_t side;

    if ((post_edge_enable == 0U) || (v_mms < POST_EDGE_MIN_SPEED_MMS)) {
        return 0.0f;
    }
    for (side = 0U; side < 2U; side++) {
        DiagPostSide *p = &dp_side[side];
        const float d = (side == 0U) ? IR_L_MedMM() : IR_R_MedMM();
        if (d <= DIAG_POST_DETECT_MM) {
            if ((p->in_peak == 0U) || (d < p->d_min)) {
                p->in_peak  = 1U;
                p->d_min    = d;
                p->u_at_min = u - (v_mms * DIAG_POST_IR_DELAY_S);  // Bù trễ LED + OVS 2 ms ngay tại thời điểm đỉnh
            }
        } else if ((p->in_peak != 0U) && (d >= DIAG_POST_RELEASE_MM)) {
            // Đã vừa lướt qua đỉnh trụ tại u_at_min: tính tầm nhìn riêng từng mắt có bù độ lệch ngang (d_min - 15.2)
            const float look_base = (side == 0U) ? DIAG_POST_LOOK_L_MM : DIAG_POST_LOOK_R_MM;
            const float tan_side  = (side == 0U) ? POST_EDGE_TAN_L     : POST_EDGE_TAN_R;
            const float look_mm   = look_base + tan_side * (p->d_min - DIAG_POST_REF_MM);
            const float m_f       = floorf((p->u_at_min + look_mm) / DIAG_STEP_MM);
            const int16_t m       = (int16_t)m_f;
            const float u_exp     = ((float)m + 0.5f) * DIAG_STEP_MM - look_mm;
            const float err       = p->u_at_min - u_exp;
            const int8_t err_sgn  = (err > 0.0f) ? (int8_t)1 : (int8_t)-1;
            const float abs_err   = fabsf(err);
            const uint8_t tier2   = (uint8_t)(mp_sel == MPROF_RUN_MAX);
            const uint8_t in_gate = (uint8_t)((abs_err <= DIAG_POST_MAX_CORR_MM) ||
                                              ((tier2 != 0U) && (abs_err <= MP_RUN2_DP_MAX_CORR_MM) && (err_sgn == dp_last_sgn)));
            if ((m >= 0) && (m != p->done_step) && (in_gate != 0U) &&
                (fabsf(head_err_deg) <= POST_EDGE_MAX_HEAD_DEG)) {
                const float dp_gain = (tier2 != 0U) ? MP_RUN2_DP_GAIN : DIAG_POST_GAIN;
                corr_sum += dp_gain * err;
                corr_n++;
                p->done_step = m;
            }
            dp_last_sgn = (abs_err <= MP_RUN2_DP_MAX_CORR_MM) ? err_sgn : (int8_t)0;
            p->in_peak = 0U;
            p->d_min   = 999.0f;
        } else {
            /* Chờ ra hẳn vùng đỉnh trụ */
        }
    }
    if (corr_n > 0U) {
        const float corr = corr_sum / (float)corr_n;
        // Nếu bên kia đang giữ đỉnh (in_peak = 1), dịch u_at_min theo lượng vừa sửa để tránh cộng chồng
        for (side = 0U; side < 2U; side++) {
            if (dp_side[side].in_peak != 0U) {
                dp_side[side].u_at_min -= corr;
            }
        }
        post_edge_fixes++;
        post_edge_last_mm = corr;
        return corr;
    }
    return 0.0f;
}

// Đẩy xe dịch ngang ra khỏi hàng trụ góc khi chạy thẳng chéo (14/12/2026):
// Dùng cả 2 mắt bên (IR_L_MedMM / IR_R_MedMM < DIAG_PILLAR_TRIG_MM = 13.5 mm) và 2 mắt trước (1 mắt < DIAG_FRONT_TRIG_MM
// = 80 mm ĐỒNG THỜI mắt trước còn lại > DIAG_FRONT_OTHER_MIN_MM = 140 mm -> chắc chắn là trụ 1 bên, không phải tường chắn).
// KHÔNG chỉnh heading_target và KHÔNG bơm xung góc trực tiếp vào w_pd: chỉ cập nhật lệch ngang straight_diag_lat_mm
// (+ = sát trụ trái -> dịch sang phải; - = sát trụ phải -> dịch sang trái) để khâu hồi vị ngang lat_deg dịch xe theo
// quỹ đạo chữ S ra ngoài rồi tự duỗi thẳng lại đúng góc 45 độ.
static void Diag_PillarAvoid(void)
{
    const float dl = IR_L_MedMM();
    const float dr = IR_R_MedMM();
    float push_r = 0.0f;   // Đe dọa bên TRÁI -> cần dịch sang PHẢI (+straight_diag_lat_mm)
    float push_l = 0.0f;   // Đe dọa bên PHẢI -> cần dịch sang TRÁI (-straight_diag_lat_mm)

    if (dl < DIAG_PILLAR_TRIG_MM) {
        float d_eff = DIAG_PILLAR_TRIG_MM - dl;
        if (dl <= IR_SIDE_NEAR_MM) d_eff = fmaxf(d_eff, DIAG_SIDE_NEAR_PUSH_MM);
        push_r = d_eff;
    }
    if (dr < DIAG_PILLAR_TRIG_MM) {
        float d_eff = DIAG_PILLAR_TRIG_MM - dr;
        if (dr <= IR_SIDE_NEAR_MM) d_eff = fmaxf(d_eff, DIAG_SIDE_NEAR_PUSH_MM);
        push_l = d_eff;
    }
#if DIAG_FRONT_AVOID_ENABLE
    {
        const float dfl = IR_FL_MM();
        const float dfr = IR_FR_MM();
        // Chỉ kích hoạt khi đúng 1 mắt trước < 80 mm VÀ mắt trước còn lại > 140 mm (thoáng -> không phải tường chắn)
        if ((dfl < DIAG_FRONT_TRIG_MM) && (dfr > DIAG_FRONT_OTHER_MIN_MM)) {
            const float fl_push = fminf(DIAG_FRONT_LAT_K * (DIAG_FRONT_TRIG_MM - dfl), DIAG_FRONT_LAT_MAX_MM);
            if (fl_push > push_r) push_r = fl_push;
        }
        if ((dfr < DIAG_FRONT_TRIG_MM) && (dfl > DIAG_FRONT_OTHER_MIN_MM)) {
            const float fr_push = fminf(DIAG_FRONT_LAT_K * (DIAG_FRONT_TRIG_MM - dfr), DIAG_FRONT_LAT_MAX_MM);
            if (fr_push > push_l) push_l = fr_push;
        }
    }
#endif
    if ((push_r > 0.0f) || (push_l > 0.0f)) {
        const float net = push_r - push_l;
        if (net > 0.0f) {
            if (straight_diag_lat_mm < net) straight_diag_lat_mm = fminf(net, 15.0f);
        } else if (net < 0.0f) {
            if (straight_diag_lat_mm > net) straight_diag_lat_mm = fmaxf(net, -15.0f);
        }
        avoid_active = 1U;
    }
}

void Wall_CenterRef_Set(float l_mm, float r_mm)
{
    __disable_irq();
    wall_ctr_l_mm = l_mm;
    wall_ctr_r_mm = r_mm;
    __enable_irq();
}
void Wall_CenterRef_Default(void)
{
    Wall_CenterRef_Set(SIDE_WALL_EDGE_MM, SIDE_WALL_EDGE_MM);
}
// Vách bên side (0 trái, 1 phải) đọc d: khóa nhanh sau WALL_CENTER_STABLE_FAST_MM (12 mm) khi ngoài cửa sổ cột VÀ
// vách phẳng (d_max - d_min <= 5 mm); trong vùng cột hoặc vách đang xiên dùng ngưỡng dự phòng WALL_CENTER_STABLE_MM (30 mm)
// để tuyệt đối không nhận nhầm xung cột 18-25 mm và không xung đột với PostCenter_Update.
static uint8_t wc_solid[2]     = { 0U, 0U };
static uint8_t wc_locked[2]    = { 0U, 0U };   // 1: đã xác nhận vách dọc chắc (giữ liền mạch khi đi qua khe/cột)
static float   wc_from_mm[2]   = { 0.0f, 0.0f };
static float   wc_flat_from[2] = { 0.0f, 0.0f };
static float   wc_dmin[2]      = { 0.0f, 0.0f };
static float   wc_dmax[2]      = { 0.0f, 0.0f };
static float   wc_dprev[2]     = { 0.0f, 0.0f };
static float   wc_hist_s[2][2] = { { 0.0f, 0.0f }, { 0.0f, 0.0f } };   // Mốc quãng đường 5..10 mm trước cho mở khóa vách sớm
static float   wc_hist_d[2][2] = { { 0.0f, 0.0f }, { 0.0f, 0.0f } };
static uint8_t wc_active       = 0U;           // 1: Wall_CenterOffset đang bám ít nhất 1 vách dọc chắc
static uint8_t Wall_CenterSideStable(uint8_t side, float d, float s_grid, uint8_t use_phase_gate)
{
    const float dist = Robot_Distance();
    if (d > WALL_CENTER_SOLID_MM) {
        wc_solid[side]  = 0U;
        wc_locked[side] = 0U;
        return 0U;
    }
    if (wc_solid[side] == 0U) {
        wc_solid[side]     = 1U;
        wc_locked[side]    = 0U;
        wc_from_mm[side]   = dist;
        wc_flat_from[side] = dist;
        wc_dmin[side]      = d;
        wc_dmax[side]      = d;
        wc_dprev[side]     = d;
        wc_hist_s[side][0] = wc_hist_s[side][1] = dist;
        wc_hist_d[side][0] = wc_hist_d[side][1] = d;
        return 0U;
    }
    if (wc_locked[side] != 0U) {
#if WALL_CENTER_UNLOCK_ENABLE
        {
            const float d_ctr = (side == 0U) ? wall_ctr_l_mm : wall_ctr_r_mm;
            const float span  = dist - wc_hist_s[side][0];
            if ((span >= (0.5f * WALL_CENTER_UNLOCK_SPAN_MM)) &&
                (d > (d_ctr + WALL_CENTER_UNLOCK_CTR_OFF_MM)) &&
                (d >= wc_dprev[side]) &&
                ((d - wc_hist_d[side][0]) >= WALL_CENTER_UNLOCK_RISE_MM)) {
                wc_solid[side]  = 0U;
                wc_locked[side] = 0U;
                wc_dprev[side]  = d;
                return 0U;
            }
            if ((dist - wc_hist_s[side][1]) >= (0.5f * WALL_CENTER_UNLOCK_SPAN_MM)) {
                wc_hist_s[side][0] = wc_hist_s[side][1];
                wc_hist_d[side][0] = wc_hist_d[side][1];
                wc_hist_s[side][1] = dist;
                wc_hist_d[side][1] = d;
            }
        }
#endif
        wc_dprev[side] = d;
        return 1U;
    }
    // Đang trên sườn lên/xuống dốc (|d - d_prev| > 2.5 mm) hoặc dải phẳng vượt 5 mm -> dời mốc đo đoạn phẳng
    if (fabsf(d - wc_dprev[side]) > WALL_CENTER_STEP_MAX_MM) {
        wc_flat_from[side] = dist;
        wc_dmin[side]      = d;
        wc_dmax[side]      = d;
    } else {
        if (d < wc_dmin[side]) wc_dmin[side] = d;
        if (d > wc_dmax[side]) wc_dmax[side] = d;
        if ((wc_dmax[side] - wc_dmin[side]) > WALL_CENTER_FLAT_MM) {
            wc_flat_from[side] = dist;
            wc_dmin[side]      = d;
            wc_dmax[side]      = d;
        }
    }
    wc_dprev[side] = d;

    {
        uint8_t in_post_win = 0U;
        if (use_phase_gate != 0U) {
            const int16_t k = (int16_t)floorf((s_grid + 0.5f * CURVE_CELL_MM - POST_CENTER_PEAK_MM) / CURVE_CELL_MM);
            if (k >= 0) {
                const float s_ref = (float)k * CURVE_CELL_MM
                                  + ((side == 0U) ? POST_CENTER_PEAK_L_MM : POST_CENTER_PEAK_R_MM);
                if (fabsf(s_grid - s_ref) <= WALL_CENTER_POST_WIN_MM) {
                    in_post_win = 1U;
                }
            }
        }
        if (((in_post_win == 0U) && ((dist - wc_flat_from[side]) >= WALL_CENTER_STABLE_FAST_MM)) ||
            ((dist - wc_from_mm[side]) >= WALL_CENTER_STABLE_MM)) {
            wc_locked[side]    = 1U;
            wc_hist_s[side][0] = wc_hist_s[side][1] = dist;
            wc_hist_d[side][0] = wc_hist_d[side][1] = d;
            return 1U;
        }
    }
    return 0U;
}
// Khâu I giữ hướng khi đi thẳng (pid.h HEADING_KI, 12/12/2026). e_deg: sai số hướng gồm góc cân giữa (độ, dương = cần
// quay trái), v: vận tốc đặt (mm/s). Trả phần cộng vào lệnh lái (độ/s). Đứng yên (không tích) khi đang né, khi đứng/phanh
// tới 0 hoặc khi |e| lớn (vừa ra cung)
static float Straight_HeadI(float e_deg, float v)
{
    if (v > 0.0f && !avoid_active && fabsf(e_deg) < HEADING_I_ERR_MAX_DEG) {
        head_i_dps = Clamp(head_i_dps + HEADING_KI * e_deg * CONTROL_DT, HEADING_I_MAX_DPS);
    }
    return head_i_dps;
}
// Căn tâm theo đỉnh cột / cột tường ngang (PostCenter_Update, 13/12/2026, pid.h POST_CENTER_*):
// Chụp riêng cực tiểu dL_min / dR_min trong cửa sổ quét quanh mỗi cột k khi KHÔNG có tường dọc chắc,
// sau khi ra khỏi cửa sổ cột mới chốt lệnh dịch ngang nhẹ (xả mềm trong POST_CENTER_SPAN_MM = 110 mm).
#if POST_CENTER_ENABLE
static int16_t pc_cell        = -1;
static int16_t pc_done_cell   = -1;
static float   pc_dmin[2]     = { 999.0f, 999.0f };
static uint8_t pc_seen[2]     = { 0U, 0U };
static float   pc_lat_err_mm  = 0.0f;   // Lệch ngang ước lượng từ cột (mm, dương = lệch TRÁI)
static float   pc_rem_mm      = 0.0f;   // Quãng xả mềm còn lại (mm)
static float   pc_s_prev      = 0.0f;
static uint8_t pc_s_init      = 0U;
static void PostCenter_Reset(void)
{
    pc_cell      = -1;
    pc_done_cell = -1;
    pc_dmin[0]   = pc_dmin[1] = 999.0f;
    pc_seen[0]   = pc_seen[1] = 0U;
    pc_lat_err_mm = 0.0f;
    pc_rem_mm    = 0.0f;
    pc_s_init    = 0U;
}
#endif

// Thôi cân giữa ô (cua, chạy chéo, đứng yên...): xóa bộ lọc + bộ đếm vách chắc (sang hành lang mới phải thấy vách lại từ đầu)
static void Wall_CenterReset(void)
{
    wall_center_e = 0.0f;
    wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
    wc_solid[0] = wc_solid[1] = 0U;
    wc_locked[0] = wc_locked[1] = 0U;
    wc_active = 0U;
#if POST_CENTER_ENABLE
    PostCenter_Reset();
#endif
}
// Góc lái thêm (độ, dương = trái) để kéo xe về giữa ô theo vách bên. 11/12/2026: 1 vách kéo cả 2 chiều; 12/12/2026 vùng chết
// liên tục 10 mm, kẹp 1.95 độ (MP->wall_ctr_max_deg); 13/12/2026: khóa nhanh 12 mm ngoài vùng cột + kiểm độ phẳng <= 5 mm.
// s_grid & use_phase_gate: truyền khi đi thẳng vuông góc để không nhận vách mới ngay trong cửa sổ cột.
static float Wall_CenterOffset(float v, float front_mm, float s_grid, uint8_t use_phase_gate)
{
    const float dl = IR_L_MM(), dr = IR_R_MM();          // Mép thân - vách trái / phải (mm, bảng mắt bên)
    const uint8_t st_l = Wall_CenterSideStable(0U, dl, s_grid, use_phase_gate);
    const uint8_t st_r = Wall_CenterSideStable(1U, dr, s_grid, use_phase_gate);
    float err_mm;
    if ((front_mm < WALL_CENTER_FRONT_MM) || (!st_l && !st_r)) {
        wall_center_e = 0.0f;
        wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
        wc_active = 0U;
        return 0.0f;
    }
    wc_active = 1U;
    {
        const float el = wall_ctr_l_mm - dl;             // Dương = quá gần trái (lệch trái)
        const float er = dr - wall_ctr_r_mm;             // Dương = quá xa phải (lệch trái)
        if (st_l && st_r) {
            err_mm = 0.5f * (el + er);
        } else if (st_l) {
            err_mm = fmaxf(el, -WALL_CENTER_PULL_MAX_MM);   // Kéo lại gần vách trái tối đa PULL_MAX
        } else {
            err_mm = fminf(er, WALL_CENTER_PULL_MAX_MM);    // Kéo lại gần vách phải tối đa PULL_MAX
        }
        // 13/12/2026: odometry nhận lệch ngang ĐO ĐƯỢC (không kẹp PULL_MAX) ở mắt bên, chỉ khi đi thẳng vuông góc
        if ((use_phase_gate != 0U) && (straight_diag_mode == 0U)) {
            ODO_LAT_FIX_ISR((st_l && st_r) ? (0.5f * (el + er)) : (st_l ? el : er), Robot_Heading() - heading_target,
                            heading_target);
        }
    }
    wall_center_e += (CONTROL_DT / (WALL_CENTER_TAU_S + CONTROL_DT)) * (err_mm - wall_center_e);
#if POST_CENTER_ENABLE
    pc_lat_err_mm = 0.0f;                                // Đã có tường dọc chắc -> tắt lệnh chỉnh tâm theo cột
    pc_rem_mm     = 0.0f;
    // 16/12/2026 (Wall_Scan Lần 8): khóa luôn cột biên của ô hiện tại để khi vừa thoát WALL -> OPEN (wc_active 1 -> 0)
    // trong cửa sổ cột, PostCenter không bắt nhầm sườn tụt của tường dọc rồi bẻ lệch suốt ô mở kế tiếp.
    if (use_phase_gate != 0U) {
        const int16_t k_wall = (int16_t)floorf((s_grid + 0.5f * CURVE_CELL_MM - POST_CENTER_PEAK_MM) / CURVE_CELL_MM);
        if (k_wall >= 0) {
            pc_done_cell = k_wall;
            pc_cell      = k_wall;
        }
    }
    pc_dmin[0] = pc_dmin[1] = 999.0f;
    pc_seen[0] = pc_seen[1] = 0U;
    pc_s_init  = 0U;
#endif
    lat_est_mm = wall_center_e;                          // 12/12/2026: ước lượng lệch ngang cho lúc dừng (quay đầu)
    lat_est_ok = 1U;
    {
        // 14/12/2026: vùng chết liên tục tách theo hồ sơ (MODE 2 MPROF_RUN/MAX: 3.5 mm để vào cua SD45/SD135 đúng khe;
        // BASE/SEARCH: 6.0 mm cho êm). Giữ nguyên điểm đo mắt bên ở mũi (+70 mm) để bảo toàn khâu dẫn pha tự nhiên.
        const float db    = MPROF_IS_RUN(mp_sel) ? MP_RUN_WALL_CTR_DEADBAND_MM : WALL_CENTER_DEADBAND_MM;
        const float e_db  = (wall_center_e >  db) ? (wall_center_e - db)
                          : (wall_center_e < -db) ? (wall_center_e + db) : 0.0f;
        const float v_eff = fmaxf(v, WALL_CENTER_V_MIN_MMS);
        const float sn    = Clamp(-WALL_CENTER_RATE_INV_S * e_db / v_eff, 0.5f);           // sin(góc lái thêm)
        const float k_v   = fminf(v / WALL_CENTER_FULL_MMS, 1.0f);                         // Chậm thì lái ít (đứng: 0)
        wall_center_in_cell = (fabsf(wall_center_e) <= db) ? WALL_CENTER_STATE_IN_CENTER : WALL_CENTER_STATE_CORRECT;
        return Clamp(asinf(sn) / DEG2RAD, MP->wall_ctr_max_deg) * k_v;
    }
}

#if POST_CENTER_ENABLE
// Chỉnh tâm nhẹ theo đỉnh cột / cột tường ngang trên đoạn thẳng vuông góc khi KHÔNG có tường dọc chắc.
// s_grid = traveled + straight_pe_off_mm (0 ở tâm ô bắt đầu, k*180 ở tâm ô k). Trả góc lái thêm (độ, dương = trái).
static float PostCenter_Update(float v, float front_mm, float s_grid)
{
    if ((front_mm < WALL_CENTER_FRONT_MM) || (v <= 0.0f)) {
        pc_lat_err_mm = 0.0f;
        pc_rem_mm     = 0.0f;
        pc_s_init     = 0U;
        return 0.0f;
    }
    if (pc_s_init == 0U) {
        pc_s_prev = s_grid;
        pc_s_init = 1U;
    }
    const float ds = s_grid - pc_s_prev;
    pc_s_prev = s_grid;
    if ((ds < -5.0f) || (ds > 20.0f)) {
        pc_lat_err_mm = 0.0f;
        pc_rem_mm     = 0.0f;
        return 0.0f;
    }

    // Xác định ô k có cột gần nhất quanh s_grid (15/12/2026: đặt tâm quanh đỉnh cột POST_CENTER_PEAK_L/R_MM thay vì sườn xuống)
    const int16_t k = (int16_t)floorf((s_grid + 0.5f * CURVE_CELL_MM - POST_CENTER_PEAK_MM) / CURVE_CELL_MM);
    if ((k >= 0) && (k != pc_done_cell)) {
        const float s_ref_l = (float)k * CURVE_CELL_MM + POST_CENTER_PEAK_L_MM;
        const float s_ref_r = (float)k * CURVE_CELL_MM + POST_CENTER_PEAK_R_MM;
        const float win_end = fmaxf(s_ref_l, s_ref_r) + POST_CENTER_WIN_HALF_MM;
        const float dl = IR_L_MM();
        const float dr = IR_R_MM();

        if (k != pc_cell) {
            pc_cell    = k;
            pc_dmin[0] = pc_dmin[1] = 999.0f;
            pc_seen[0] = pc_seen[1] = 0U;
        }
        // Chụp riêng cực tiểu từng bên trong cửa sổ riêng của bên đó (khử lệch pha 8-21 mm giữa 2 mắt)
        if (fabsf(s_grid - s_ref_l) <= POST_CENTER_WIN_HALF_MM) {
            if ((dl <= POST_CENTER_DETECT_MM) && (dl < pc_dmin[0])) {
                pc_dmin[0] = dl;
                pc_seen[0] = 1U;
            }
        }
        if (fabsf(s_grid - s_ref_r) <= POST_CENTER_WIN_HALF_MM) {
            if ((dr <= POST_CENTER_DETECT_MM) && (dr < pc_dmin[1])) {
                pc_dmin[1] = dr;
                pc_seen[1] = 1U;
            }
        }
        // Ra khỏi cửa sổ cột k (cả 2 bên đã đi qua đỉnh cột): chốt lệnh chỉnh ngang cho ô mở kế tiếp
        if ((s_grid > win_end) && (k != pc_done_cell)) {
            float e_post = 0.0f;
            const uint8_t close_l = (uint8_t)(pc_seen[0] && (pc_dmin[0] < POST_CENTER_PUSH_MM));
            const uint8_t close_r = (uint8_t)(pc_seen[1] && (pc_dmin[1] < POST_CENTER_PUSH_MM));
            if (close_l && (!close_r || (pc_dmin[0] < pc_dmin[1]))) {
                e_post = POST_CENTER_PUSH_MM - pc_dmin[0];             // Quá gần cột trái -> dương (lệch trái, bẻ phải)
            } else if (close_r) {
                e_post = -(POST_CENTER_PUSH_MM - pc_dmin[1]);          // Quá gần cột phải -> âm (lệch phải, bẻ trái)
            } else if (pc_seen[0] && pc_seen[1]) {
                // Cả 2 bên đều thấy cột nhưng chưa sát (<46): chỉ cân nếu chênh > POST_CENTER_PAIR_DB_MM (16 mm)
                const float diff = pc_dmin[1] - pc_dmin[0];            // Dương = gần trái hơn phải (lệch trái)
                if (diff > POST_CENTER_PAIR_DB_MM) {
                    e_post = 0.5f * (diff - POST_CENTER_PAIR_DB_MM);
                } else if (diff < -POST_CENTER_PAIR_DB_MM) {
                    e_post = 0.5f * (diff + POST_CENTER_PAIR_DB_MM);
                }
            }
            if (e_post != 0.0f) {
                pc_lat_err_mm = Clamp(e_post, POST_CENTER_MAX_ERR_MM);
                pc_rem_mm     = POST_CENTER_SPAN_MM;
                lat_est_mm    = pc_lat_err_mm;
                lat_est_ok    = 1U;
            }
            pc_done_cell = k;
        }
    }

    // Xả mềm góc lái trong POST_CENTER_SPAN_MM sau cột để xe lướt êm về giữa ô mở
    if ((pc_rem_mm <= 0.0f) || (pc_lat_err_mm == 0.0f)) {
        return 0.0f;
    }
    if (ds > 0.0f) {
        pc_rem_mm = fmaxf(0.0f, pc_rem_mm - ds);
    }
    {
        const float decay = pc_rem_mm / POST_CENTER_SPAN_MM;
        const float e_now = pc_lat_err_mm * decay;
        const float v_eff = fmaxf(v, WALL_CENTER_V_MIN_MMS);
        const float sn    = Clamp(-POST_CENTER_RATE_INV_S * e_now / v_eff, 0.25f);
        const float k_v   = fminf(v / WALL_CENTER_FULL_MMS, 1.0f);
        const float max_d = fminf(POST_CENTER_MAX_DEG, MP->wall_ctr_max_deg);
        return Clamp(asinf(sn) / DEG2RAD, max_d) * k_v;
    }
}
#endif
// ===== ĐỨNG GIỮ HƯỚNG + TƯỜNG TRƯỚC (MOTION_HOLD, chạy trong ngắt TIM9 mỗi 2ms) =====
// Đứng yên giữ hướng (xoay tay thì quay về). Có wall_guard:
//   - mắt trước gần hơn WALL_STOP_MM: lùi chậm (vẫn giữ hướng) tới xa hơn WALL_TARGET_MM -> luôn xa hơn WALL_STOP_MM
//   - CÓ TƯỜNG = cả 2 mắt trước <= WALL_PRESENT_MM (85 mm). Xe đứng yên: còn xa thì tiến chậm tới ~WALL_TARGET_MM,
//     dừng, tự căn vuông góc, rồi đo lại offset gyro Z và ĐẶT LẠI HƯỚNG MPU: hướng vuông góc với tường = hướng đang
//     giữ (ws_href)
// Căn tường (mô hình gần vuông góc: lệch r = (FL - FR)/(FL + FR) = g x (hướng - hướng vuông góc)):
//   WS_IDLE  chờ đứng yên WALL_SETTLE_MS. Mắt gần hơn < đích - WALL_DIST_TOL_MM: lùi về đích; > đích + WALL_DIST_START_MM:
//            tiến tới đích (phanh sớm theo tốc độ tiến lại gần như khi đi thẳng). Đúng khoảng cách thì đo
//   WS_MEAS  đo r trung bình WALL_MEAS_N mẫu. g chưa biết: quay thử WALL_PROBE_DEG, đo lại -> g (cả chiều).
//            Còn lệch -r/g: đủ nhỏ -> WS_ZERO, chưa -> quay chỉnh (WS_TURN), đo lại, cập nhật g theo cát tuyến
//   WS_TURN  quay chỉnh nhỏ: ít nhất HOLD_MIN_DPS, phanh sớm bù đoạn trôi, vượt đích là dừng (không quay ngược)
//   WS_ZERO  đo lại offset gyro Z (như MPU6500_ZeroGyroZ, không chặn) rồi đặt hướng -> WS_DONE
//   WS_DONE  đã vuông góc. Bị xoay tay / tường lệch > WALL_REALIGN_DEG / mất tường -> WS_IDLE (căn lại khi có tường)
//   WS_FAIL  không căn được: giữ hướng cũ, MPU không đổi. Thử lại khi mất tường rồi có lại
typedef enum { WS_IDLE, WS_MEAS, WS_TURN, WS_ZERO, WS_DONE, WS_FAIL } WallState;
static volatile WallState ws = WS_IDLE;
static volatile uint8_t ws_force = 0;     // Wall_Align đang chờ: không thấy tường -> WS_FAIL (thay vì chờ mãi)
static uint8_t  ws_backing = 0;           // Đang lùi ra xa tường
static uint8_t  ws_approach = 0;          // Đang tiến lại gần tường (tới WALL_TARGET_MM)
static float    ws_appr_mm;               // Quãng đường lúc bắt đầu tiến (giới hạn WALL_APPROACH_MAX_MM)
static uint16_t ws_still = 0;             // Số chu kỳ 2 bánh đứng yên liên tục
static uint16_t ws_busy = 0;              // Số chu kỳ đang căn (có tường, chưa xong / hỏng), giới hạn WALL_ALIGN_MAX_MS
static uint16_t ws_n = 0;                 // Đếm mẫu / chu kỳ trong WS_MEAS, WS_TURN, WS_ZERO
static float    ws_fl, ws_fr;             // Tổng IR khi đo
static float    ws_r, ws_h;               // Lần đo trước: lệch r, hướng gyro
static float    ws_h0;                    // Hướng lúc bắt đầu căn (giới hạn WALL_ALIGN_MAX_DEG)
static float    ws_href;                  // Hướng đang giữ = hướng sẽ gán cho pháp tuyến tường
static float    ws_hperp;                 // Hướng gyro lúc vuông góc (hệ trước khi đặt lại)
static float    ws_prev_step, ws_dir, ws_rf;
static float    wa_href;                  // Căn tường trước: hướng xe được lệnh đi = hướng gán cho pháp tuyến tường
static uint8_t  ws_it, ws_probe, ws_latched;
static uint32_t wz_last;                  // WS_ZERO: imu_sample_count lần trước
static float    wz_sum, wz_sq, wz_half;

static void Wall_Reset(void)              // Gọi khi bắt đầu MOTION_HOLD (ngắt chưa chạy chế độ này)
{
    ws          = WS_IDLE;
    ws_backing  = 0;
    ws_approach = 0;
    ws_still    = 0;
    ws_busy     = 0;
}
static void Wall_Fail(void)
{
    wall_gain      = 0.0f;                // Lần sau đo lại g
    heading_target = ws_href;             // Về hướng đang giữ trước khi căn
    ws = WS_FAIL;
}
static void Wall_TurnTo(float h)
{
    heading_target = h;
    ws_dir     = (h >= Robot_Heading()) ? 1.0f : -1.0f;
    ws_latched = 0;
    ws_n       = 0;
    ws         = WS_TURN;
}
static void Wall_StartMeas(void)
{
    ws_fl = ws_fr = 0.0f;
    ws_n  = 0;
    ws    = WS_MEAS;
}
// Hướng vuông góc với tường = ws_href. Xe còn lệch (Robot_Heading - ws_hperp) so với vuông góc (< WALL_ALIGN_ACCEPT_DEG)
// -> giữ phần lệch đó. yaw_angle chỉ bị ghi trong ngắt (cùng mức ưu tiên với ngắt I2C) -> không cần tắt ngắt
static void Wall_SetHeading(void)
{
    yaw_angle      = (ws_href + Robot_Heading() - ws_hperp) / yaw_scale;
    heading_target = ws_href;
    ws = WS_DONE;
}
// Đo xong WALL_MEAS_N mẫu: quay thử / quay chỉnh / xong
static void Wall_Evaluate(void)
{
    float fl = ws_fl / ws_n, fr = ws_fr / ws_n, h = Robot_Heading();
    if (IR_F_RawToMM(fminf(fl, fr)) > WALL_PRESENT_MM) {    // Mắt xa hơn (thang IRFR -> mm) quá mốc có tường
        Wall_Fail();
        return;
    }
    float r = (fl - fr) / (fl + fr) - WALL_R_OFFSET;
    if (wall_gain == 0.0f) {
        if (!ws_probe) {                  // Chưa biết g: quay thử, gyro đo góc đã quay thật
            ws_r = r;
            ws_h = h;
            ws_probe = 1;
            Wall_TurnTo(h + WALL_PROBE_DEG);
            return;
        }
        ws_probe = 0;
        float g = (fabsf(h - ws_h) >= 0.5f * WALL_PROBE_DEG) ? (r - ws_r) / (h - ws_h) : 0.0f;
        if (fabsf(g) < WALL_MIN_GAIN) {   // Không quay được / IR gần như không đổi khi quay: không phải tường phẳng
            Wall_Fail();
            return;
        }
        wall_gain    = g;
        wall_gain_ir = 0.5f * (fl + fr);
    } else if (ws_it > 0 && fabsf(h - ws_h) > 1.0f) {
        // Bước quay đủ lớn: cập nhật g theo cát tuyến, chỉ nhận giá trị cùng chiều và không quá khác (nhiễu)
        float g = (r - ws_r) / (h - ws_h);
        if (g * wall_gain > 0.0f && fabsf(g) > 0.5f * fabsf(wall_gain) && fabsf(g) < 2.0f * fabsf(wall_gain)) {
            wall_gain    = g;
            wall_gain_ir = 0.5f * (fl + fr);
        }
    }
    float step = -r / wall_gain;          // Còn phải quay (độ)
    // Xong: lệch < WALL_ALIGN_TOL_DEG, hoặc lần quay vừa rồi đã vượt qua vuông góc (đổi chiều) mà còn lệch
    // < WALL_ALIGN_ACCEPT_DEG: bánh cần ~470 PWM mới nhích nên lần quay nhỏ nhất ~1.5 độ, quay tiếp chỉ vọt qua lại
    if (fabsf(step) < WALL_ALIGN_TOL_DEG || (fabsf(step) < WALL_ALIGN_ACCEPT_DEG && step * ws_prev_step < 0.0f)) {
        ws_hperp = h + step;
        ws_rf    = r;
#if WALL_REZERO_GYRO
        wz_sum = wz_sq = wz_half = 0.0f;
        wz_last = imu_sample_count;
        ws_n = 0;
        ws   = WS_ZERO;
#else
        Wall_SetHeading();
#endif
        return;
    }
    if (ws_it >= WALL_ALIGN_ITERS || fabsf(h + step - ws_h0) > WALL_ALIGN_MAX_DEG) {
        Wall_Fail();
        return;
    }
    ws_prev_step = step;
    ws_r = r;
    ws_h = h;
    ws_it++;
    Wall_TurnTo(h + step);
}
// Đo lại offset gyro Z không chặn: TB GYRO_REZERO_SAMPLES mẫu thô (kiểm tra nhiễu + nửa đầu/nửa sau như
// MPU6500_ZeroGyroZ; bị chạm / xoay chậm thì giữ offset cũ), rồi đặt hướng
static void Wall_ZeroTick(void)
{
    if (imu_sample_count == wz_last) return;   // Chờ mẫu IMU mới
    wz_last = imu_sample_count;
    float g = imu_raw[6];
    wz_sum += g;
    wz_sq  += g * g;
    if (++ws_n == GYRO_REZERO_SAMPLES / 2) wz_half = wz_sum;
    if (ws_n < GYRO_REZERO_SAMPLES) return;
    float mean  = wz_sum / ws_n, var = wz_sq / ws_n - mean * mean;
    float drift = (wz_half - (wz_sum - wz_half)) / (GYRO_REZERO_SAMPLES / 2) / 16.4f;
    if (!(var > 0.0f && sqrtf(var) / 16.4f > GYRO_CAL_MAX_STD_DPS) && fabsf(drift) <= GYRO_CAL_MAX_DRIFT_DPS)
        gyro_z_offset = mean;
    Wall_SetHeading();
}
// MOTION_HOLD mỗi 2ms: ra vận tốc tiến v + tốc độ quay w. head_err, w_pd: lệch hướng + PD giữ hướng,
// fl, fr: IR 2 mắt trước (thang IRFR, cho cân bằng khi căn); d_fl, d_fr: mm mũi - tường; front_appr: tốc độ tiến lại
// gần tường của mắt gần hơn (mm/s, dương = đang lại gần) (Motion_Update)
static void Hold_Update(float head_err, float w_pd, float fl, float fr, float d_fl, float d_fr, float front_appr,
                        float *v, float *w)
{
    const float front_mm = fminf(d_fl, d_fr);      // 12/12/2026: mốc theo mm mũi - tường (trước: IR)
    uint8_t wall  = wall_guard && fmaxf(d_fl, d_fr) <= WALL_PRESENT_MM;
    uint8_t still = fabsf(speed_left_mms) < MOTION_STOP_MMS && fabsf(speed_right_mms) < MOTION_STOP_MMS;
    if (!still) ws_still = 0;
    else if (ws_still < 0xFFFF) ws_still++;

    // 0. Giới hạn thời gian căn: có tường (hoặc Wall_Align đang chờ) mà quá WALL_ALIGN_MAX_MS chưa xong -> thôi căn.
    //    Chưa quay chỉnh (WS_IDLE: đang tiến / lùi / chờ đứng yên) thì hướng đích chưa bị đổi -> chỉ báo hỏng
    if ((wall || ws_force) && ws != WS_DONE && ws != WS_FAIL) {
        if (++ws_busy > WALL_ALIGN_MAX_MS / 2) {
            ws_approach = 0;
            ws_backing  = 0;                  // Quá gần (< WALL_STOP_MM) thì bước 1 vẫn bật lùi lại ở chu kỳ sau
            if (ws == WS_IDLE) ws = WS_FAIL;
            else Wall_Fail();
        }
    } else {
        ws_busy = 0;
    }

    // 1. Quá gần tường trước: lùi chậm, giữ hướng, tới xa hơn WALL_TARGET_MM thì thôi. Xong thì căn lại
    if (wall_guard && front_mm < WALL_STOP_MM) ws_backing = 1;
    if (ws_backing) {
        if (!wall_guard || front_mm > WALL_TARGET_MM) {
            ws_backing = 0;
        } else {
            *v = -WALL_CREEP_MMS;
            *w = Clamp(w_pd, HEADING_MAX_DPS);
            if (ws != WS_FAIL) ws = WS_IDLE;
            ws_approach = 0;
            return;
        }
    }
    // 1b. Tường còn xa: tiến chậm, giữ hướng, sắp tới WALL_TARGET_MM (tính cả đoạn trôi khi phanh) thì dừng.
    //     Mất tường thì thôi; đi quá WALL_APPROACH_MAX_MM mà chưa tới (tường lùi theo?) thì thôi căn
    if (ws_approach) {
        if (!wall || front_mm - fmaxf(front_appr, 0.0f) * WALL_STOP_LEAD_S <= WALL_TARGET_MM) {
            ws_approach = 0;
        } else if (fabsf(Robot_Distance() - ws_appr_mm) > WALL_APPROACH_MAX_MM) {
            ws_approach = 0;
            Wall_Fail();
        } else {
            *v = WALL_CREEP_MMS;
            *w = Clamp(w_pd, HEADING_MAX_DPS);
            return;
        }
    }
    // 2. Đang quay chỉnh để căn tường: phanh SỚM một đoạn = tốc độ quay x WALL_TURN_COAST_S (đoạn trôi khi phanh),
    //    vào đó hoặc đã vượt đích là dừng hẳn. Đứng yên rồi thì lấy hướng thật làm đích (góc thật do gyro đo) và đo
    if (ws == WS_TURN) {
        if (++ws_n > WALL_TURN_TIMEOUT_MS / 2) {             // Kẹt bánh: thôi căn
            Wall_Fail();
            return;
        }
        if (fabsf(head_err) < WALL_TURN_TOL_DEG + fabsf(heading_rate_f) * WALL_TURN_COAST_S || head_err * ws_dir < 0.0f)
            ws_latched = 1;
        if (!ws_latched) {
            *w = Motion_Profile(head_err, TURN_SPEED_DPS, TURN_DECEL_DPS2);
            if (fabsf(*w) < HOLD_MIN_DPS) *w = (head_err > 0.0f) ? HOLD_MIN_DPS : -HOLD_MIN_DPS;
        } else if (ws_still >= WALL_SETTLE_MS / 2) {
            heading_target = Robot_Heading();
            Wall_StartMeas();
        }
        return;
    }
    // 3. Giữ hướng: lệch nhỏ thì phanh đứng yên, lệch > HOLD_START_DEG (xoay tay, va) thì quay về (ít nhất
    //    HOLD_MIN_DPS để thắng ma sát tĩnh), về trong HOLD_TOL_DEG thì phanh. Bị xoay thì căn tường lại sau đó
    float a = fabsf(head_err);
    if (a > HOLD_START_DEG) hold_active = 1;
    else if (a < HOLD_TOL_DEG) hold_active = 0;
    if (hold_active) {
        *w = w_pd;
        if (*w * head_err > 0.0f && fabsf(*w) < HOLD_MIN_DPS)     // Đang quay về: không chậm hơn mức tối thiểu
            *w = (head_err > 0.0f) ? HOLD_MIN_DPS : -HOLD_MIN_DPS;
        *w = Clamp(*w, HOLD_MAX_DPS);
        if (ws != WS_FAIL) ws = WS_IDLE;
        return;
    }
    // 4. Đứng yên: căn tường trước
    if (!wall_guard) return;
    float r = (fl + fr > 1.0f) ? (fl - fr) / (fl + fr) - WALL_R_OFFSET : 0.0f;
    switch (ws) {
    case WS_IDLE:
        if (ws_still < WALL_SETTLE_MS / 2) break;
        ws_href = heading_target;
        if (!wall) {
            if (ws_force) Wall_Fail();
            break;
        }
        if (front_mm < WALL_TARGET_MM - WALL_DIST_TOL_MM) {    // Quá đích: lùi về đích trước (quay căn đưa 1 mắt lại gần)
            ws_backing = 1;
            break;
        }
        if (front_mm > WALL_TARGET_MM + WALL_DIST_START_MM) {  // Còn xa: tiến tới đích trước
            ws_approach = 1;
            ws_appr_mm  = Robot_Distance();
            break;
        }
        // g đo ở khoảng cách khác nhiều (TB 2 mắt lệch > 30%) thì đo lại: g đổi theo khoảng cách, mắt gắn chụm vào
        // còn có thể đổi chiều
        if (wall_gain != 0.0f && fabsf(0.5f * (fl + fr) - wall_gain_ir) > 0.3f * wall_gain_ir) wall_gain = 0.0f;
        ws_h0 = Robot_Heading();
        ws_it = 0;
        ws_probe = 0;
        ws_prev_step = 0.0f;
        Wall_StartMeas();
        break;
    case WS_MEAS:
        if (!still) {
            ws = WS_IDLE;
            break;
        }
        ws_fl += fl;
        ws_fr += fr;
        if (++ws_n >= WALL_MEAS_N) Wall_Evaluate();
        break;
    case WS_ZERO:
        if (!still) ws = WS_IDLE;
        else Wall_ZeroTick();
        break;
    case WS_DONE:                         // Theo dõi: tường bị xoay đi / dời xa gần / mất tường thì căn lại
        if (!wall) {
            ws = WS_IDLE;
            break;
        }
        ws_rf += 0.02f * (r - ws_rf);     // ~0.1s
        if (wall_gain == 0.0f || fabsf(ws_rf / wall_gain) > WALL_REALIGN_DEG
            || fabsf(0.5f * (fl + fr) - wall_gain_ir) > 0.3f * wall_gain_ir) ws = WS_IDLE;
        break;
    case WS_FAIL:
        if (!wall) ws = WS_IDLE;
        break;
    default:
        break;
    }
}
// ===== CUA CONG 90 ĐỘ (MOTION_CURVE, xem CURVE_ ở pid.h) =====
#define CV_PI                 3.14159265f
#define RAD2DEG               (180.0f / CV_PI)
typedef enum { CV_APPROACH, CV_ARC, CV_EXIT, CV_STOP } CurvePhase;   // CV_STOP: phía rẽ có tường, dừng ở tâm ô góc
static volatile uint8_t cv_phase = CV_APPROACH;
static float   cv_dir = 1.0f;            // +1 trái, -1 phải
static float   cv_start, cv_h0;          // Quãng đường + hướng đích (độ) lúc bắt đầu
static float   cv_L, cv_D;               // Chiều dài cung, đầu cung cách tâm ô góc (mm)
static float   cv_s_sense, cv_s_arc0, cv_s_arc1, cv_s_end, cv_s_corner;   // Các mốc quãng đường (mm)
static float   cv_v_turn, cv_v_max;      // Vận tốc giữa cung (chậm nhất) / trần tiếp cận + ra
static float   cv_v_entry, cv_v_exit;    // Vận tốc ở đầu / cuối cung (bảng cv_vprof, nhanh hơn giữa cung)
static float   cv_prof_k = 1.0f;         // Thu nhỏ bảng theo v_turn đặt (nhỏ hơn tự tính); 1 = theo bảng
static float   cv_v_cap;                 // Pha C / dừng: trần tốc độ, tăng dần sau khi ổn định
static float   cv_s_prev, cv_x, cv_y, cv_xr, cv_yr;   // Vị trí thật (odometry) / mẫu, hệ lúc bắt đầu: x tới, y trái (mm)
static float   cv_elat;                  // Lệch ngang so với quỹ đạo mẫu (mm, dương = lệch trái)
static float   cv_wff_f;                 // Vận tốc góc mẫu đã lọc như heading_rate_f (khâu D)
static uint8_t cv_checked, cv_blocked, cv_settled, cv_side_prev, cv_edge_seen;
static float   cv_s_edge, cv_edge_corr;
static float   cv_check_ir = 0.0f, cv_check_thr = 0.0f;   // Mép thân - vách phía rẽ (mm) + ngưỡng lúc kiểm (báo cáo)
static uint8_t cv_ref_why = 0U, cv_ref_emg = 0U;          // Lý do Motion_ChainCurve từ chối (0:BRAKE/FEAT, 1:EXIT, 2:LATE, 3:FAST)
static float   cv_ref_room = 0.0f;                        // Quãng còn lại tới đầu cung lúc từ chối (mm)
static float   cv_enc0, cv_gyro0;        // Lúc vào cung: góc theo encoder / gyro (độ) -> cv_slip lúc ra cung
static float   cv_v_app;                 // Pha A: trần tốc độ tiếp cận (rồi hãm theo sqrt về cv_v_entry ở đầu cung)
static uint8_t cv_chain = 0;             // 1: cua nối từ đoạn thẳng (Move_Straight_ChainTurn), ra cung thì đi thẳng tiếp
static float   cv_exit_mm;               // Cua nối: đích đoạn thẳng sau cua, tính từ tâm ô góc (mm)
static volatile uint8_t cv_exits = 0;    // Số lần cua nối đã ra cung, sang đoạn thẳng mới (Motion_CurveExits)
static float   cv_D_auto = 0.0f;         // D tự tính (Curve_Params, tính 1 lần; cùng L cho mọi hồ sơ)
static float   cv_D_out = 0.0f;          // Tâm ô góc -> cuối cung dọc hành lang ra (cua đối xứng = cv_D; cua khẩn cấp khác)
// CUA KHẨN CẤP MODE 1 (pid.h CURVE_EMG_*, 12/12/2026): C^2 lệch sin^2 (L1) -> cos^2 (L2), chân vào 180 - D, chân ra D
#define CV_KIND_NORMAL        0U
#define CV_KIND_WIDE          1U
#define CV_KIND_EMG           2U
static uint8_t cv_emg = 0U;              // 1: lần cua đang chạy là cua khẩn cấp
static float   cv_emg_l1 = 0.0f, cv_emg_l2 = 0.0f, cv_emg_km = 0.0f;   // Hình học (Curve_EmgGeom, tính 1 lần)
static float   cv_D_emg_in = 0.0f, cv_D_emg_out = 0.0f;
volatile uint16_t curve_emg_n = 0U;          // Số cua khẩn cấp đã nhận
volatile uint16_t curve_emg_refused_n = 0U;  // Số lần từ chối (lệnh tới quá trễ / xe quá nhanh)
volatile uint16_t curve_force_fast_n = 0U;   // Nối cua bắt buộc (force) mà xe nhanh hơn đường hãm (12/12/2026)
// Vận tốc tâm lớn nhất dọc cung (mm/s) tại u = i / CV_PROF_N, tự tính 1 lần (Curve_Params) cho TỪNG hồ sơ tốc độ (MPROF_*)
// theo giới hạn cua của hồ sơ đó. cv_vprof / cv_vt_auto = bảng / vận tốc giữa cung của hồ sơ đang chọn
#define CV_PROF_N             70                // L 140 -> 2 mm / điểm
#define CV_PROF_SUB           8                 // Bước con khi quét (0.25 mm)
static float   cv_vprof_tab[MPROF_N][CV_PROF_N + 1];
static float   cv_vt_tab[MPROF_N];
// Cung rộng (CURVE_WIDE_LEN_MM, chỉ chạy nhanh): bảng riêng theo hồ sơ RUN + MP_WIDE_A_WHEEL_MMS2, D riêng
static float   cv_vprof_wide[CV_PROF_N + 1];
static float   cv_vt_wide = 0.0f, cv_D_wide = 0.0f;
// Cua khẩn cấp (12/12/2026): bảng riêng theo từng hồ sơ (như cung 140)
static float   cv_vprof_emg[MPROF_N][CV_PROF_N + 1];
static float   cv_vt_emg[MPROF_N];
// Bảng của lần cua đang chạy (Curve_Setup chọn): bảng hồ sơ đang chọn (cung 140) hoặc cung rộng
static const float *cv_tab = cv_vprof_tab[0];
static float   cv_tab_vt = 0.0f;
// Cung đang dựng bảng (Curve_ProfileC2): đoạn chuyển tiếp, đoạn cung tròn, độ cong đỉnh, khóa vận tốc (0 = không khóa)
static float   cvp_lt = 0.5f * CURVE_ARC_LEN_MM, cvp_lc = 0.0f, cvp_km = CV_PI / CURVE_ARC_LEN_MM, cvp_lock = 0.0f;
static float   cvp_lt2 = 0.5f * CURVE_ARC_LEN_MM;   // Đoạn chuyển tiếp RA (cos^2); = cvp_lt trừ cua khẩn cấp (12/12/2026)
// Bảng vận tốc dọc cung hồ sơ RUN / RUN_MAX cho từng loại cua hàng đợi MODE 2 (dùng chung 1 vùng nhớ, tự dựng lại
// khi đổi giữa Tầng 1 MPROF_RUN và Tầng 2 MPROF_RUN_MAX lúc đứng yên -> tiết kiệm ~2.3 KB RAM)
static float   cv_vprof_run[CURVE_SS90_WIDE][CV_PROF_N + 1];
static uint8_t cv_run_prof_built = 0xFFU;
static void    Curve_BuildRunTabs(uint8_t prof_idx);
static const float *Curve_RunTab(CurveType_t type, uint8_t prof_idx);
#define cv_vprof              (cv_vprof_tab[mp_sel])
#define cv_vt_auto            (cv_vt_tab[mp_sel])
// Hệ số tốc độ cua (Curve_SetSpeedScale, Curve_Test): bánh ngoài x k, mọi giới hạn gia tốc x k^2 -> bảng vận tốc x k, cùng
// đường đi (mọi hồ sơ). 1 = theo hồ sơ. cv_k_built: hệ số của các bảng đang có
static float   cv_speed_k = 1.0f, cv_k_built = 0.0f;
// Thống kê cho báo cáo
static float   cv_err_max, cv_elat_max, cv_wheel_max, cv_slip, cv_err_exit;
#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
// Log cho Smooth_Turn_Test: 1 mẫu / 2 chu kỳ (4ms)
typedef struct {
    int16_t s, th_ref, th, elat;          // s, elat: 0.1mm; th_ref, th: 0.1 độ so với h0
    int16_t vl_ref, vr_ref, vl, vr;       // mm/s
    int16_t w_ff;                         // độ/s
} CurveLog;
static CurveLog *cv_log = NULL;                  // Vùng đệm chung (hw_tests.c), Smooth_Turn_Test gắn / gỡ
static volatile uint16_t cv_log_n = CURVE_LOG_N;   // = CURVE_LOG_N: không ghi
static uint8_t cv_log_div = 0;
#endif /* APP_OLD_TESTS */

// Góc mẫu (rad, 0..pi/2) và độ cong (1/mm) theo u = (s - đầu cung) / L, profile sin^2
static float Curve_Theta(float u)
{
    return 0.5f * CV_PI * u - 0.25f * sinf(2.0f * CV_PI * u);
}
static float Curve_Kappa(float u)
{
    float s = sinf(CV_PI * u);
    return (CV_PI / cv_L) * s * s;
}

// ===== BẢNG 7 (+1 CUNG RỘNG) CUNG CUA TỔNG QUÁT C^2 (Sin^2 - Const Arc - Sin^2) CHO MODE 2 =====
static uint8_t cv_q_arc  = 0U;    // 1: đang chạy pha CV_ARC thuần từ hàng đợi run_queue[] (theo CurveSpec_t)
static uint8_t cv_q_type = 0U;    // CurveType_t đang chạy
static uint8_t cv_q_done = 0U;    // 1: đã phát EVT_PHASE_DONE ở cuối cung của hàng đợi
static uint8_t cv_q_tab  = 0U;    // 1: vận tốc dọc cung theo bảng cv_tab (x cv_prof_k), 0: giữ cv_v_turn hằng (Curve_QueueSelectTab)

static const CurveSpec_t curve_specs[CURVE_COUNT] = {
    /* CURVE_SS90     : R= 49.0mm, L_arc=154.0mm, clr=22.6/20.8mm */
    {  90.0f,  77.00f,   0.00f, ( 90.0f * DEG2RAD) /  77.00f,   0.00f,   0.00f, 420.1f },
    /* CURVE_SS180    : R= 89.8mm, L_arc=306.2mm, clr=14.5/11.4mm */
    { 180.0f,  23.92f, 258.35f, (180.0f * DEG2RAD) / 282.27f,   0.00f,   0.00f, 355.0f },
    /* CURVE_SD45     : R=116.5mm, L_arc=183.0mm, clr=15.0/ 2.5mm */
    {  45.0f,  91.50f,   0.00f, ( 45.0f * DEG2RAD) /  91.50f,  85.39f,  32.67f, 647.6f },
    /* CURVE_DS45     : R=116.5mm, L_arc=183.0mm, clr=15.0/ 7.7mm */
    {  45.0f,  91.50f,   0.00f, ( 45.0f * DEG2RAD) /  91.50f,  32.67f,  85.39f, 647.6f },
    /* CURVE_SD135    : R= 59.8mm, L_arc=202.5mm, clr=15.2/ 5.0mm */
    { 135.0f,  61.50f,  79.50f, (135.0f * DEG2RAD) / 141.00f,   1.31f,  75.86f, 464.1f },
    /* CURVE_DS135    : R= 59.8mm, L_arc=202.5mm, clr=15.2/ 7.9mm */
    { 135.0f,  61.50f,  79.50f, (135.0f * DEG2RAD) / 141.00f,  75.86f,   1.31f, 464.1f },
    /* CURVE_DD90     : R= 43.0mm, L_arc=135.0mm, clr=15.1/ 7.8mm */
    {  90.0f,  67.50f,   0.00f, ( 90.0f * DEG2RAD) /  67.50f,  48.38f,  48.38f, 393.3f },
    /* CURVE_SS90_WIDE: R= 70.0mm, L_arc=220.0mm, clr=27.5/25.0mm */
    {  90.0f, 110.00f,   0.00f, ( 90.0f * DEG2RAD) / 110.00f, 141.43f, 141.43f, 502.1f }
};

const CurveSpec_t *Curve_GetSpec(CurveType_t type)
{
    const uint8_t idx = ((uint8_t)type < (uint8_t)CURVE_COUNT) ? (uint8_t)type : 0U;
    return &curve_specs[idx];
}

float Curve_SpecSpeed(CurveType_t type, uint8_t profile_idx)
{
    const CurveSpec_t *sp = Curve_GetSpec(type);
#if (CURVE7_USE_MPROF_LIMITS != 0)
    const uint8_t p_idx = (profile_idx < MPROF_N) ? profile_idx : (uint8_t)MPROF_BASE;
    const MotionProfile *P = Motion_ProfileOf(p_idx);
    if (MPROF_IS_RUN(p_idx)) {             // 16/12/2026: mọi loại cua MODE 2 (Tầng 1 & Tầng 2) = vận tốc đầu bảng dọc cung
        return Curve_RunTab(type, p_idx)[0];
    }
    if (type == CURVE_SS90) {
        Curve_Params();
        return cv_vprof_tab[p_idx][0];
    }
    {
        const float h      = 0.5f * TRACK_WIDTH_MM;
        const float k_max  = sp->kappa_max;
        const float dk_max = (0.5f * CV_PI * k_max) / sp->l_t_mm;
        const float aw     = P->a_wheel_mms2;
        const float k2     = cv_speed_k * cv_speed_k;
        float v = cv_speed_k * P->wheel_max_mms / (1.0f + k_max * h);
        if (k_max > 1e-7f) {
            v = fminf(v, sqrtf(k2 * P->a_lat_mms2 / k_max));
        }
        if (dk_max > 1e-9f) {
            v = fminf(v, sqrtf(k2 * aw / (dk_max * h)));
        }
        if (P->curve_vmax_mms > 0.0f) {
            v = fminf(v, cv_speed_k * P->curve_vmax_mms);
        }
        return v;
    }
#else
    (void)profile_idx;
    return cv_speed_k * sp->v_turn_safe_mms;
#endif
}

// Tính đồng thời góc tích phân mẫu th_rad(s) và độ cong tức thời kappa(s) cho mô hình C^2 (Sin^2 - Const - Cos^2).
// 12/12/2026: đoạn chuyển tiếp vào l1 và ra l2 có thể khác nhau (cua khẩn cấp); cua đối xứng l1 = l2 = l_t
static void Curve_EvalC2A(float s_arc, float l1, float l_c, float l2, float k_max, float *th_rad, float *kappa)
{
    const float l_arc = l1 + l_c + l2;
    if (s_arc <= 0.0f) {
        *th_rad = 0.0f;
        *kappa  = 0.0f;
    } else if (s_arc >= l_arc) {
        *th_rad = k_max * (0.5f * l1 + l_c + 0.5f * l2);
        *kappa  = 0.0f;
    } else if (s_arc < l1) {
        const float sn = sinf(0.5f * CV_PI * s_arc / l1);
        *kappa  = k_max * sn * sn;
        *th_rad = k_max * (0.5f * s_arc - (l1 / (2.0f * CV_PI)) * sinf(CV_PI * s_arc / l1));
    } else if (s_arc < (l1 + l_c)) {
        *kappa  = k_max;
        *th_rad = k_max * (0.5f * l1 + (s_arc - l1));
    } else {
        const float s2 = s_arc - l1 - l_c;
        const float cs = cosf(0.5f * CV_PI * s2 / l2);
        *kappa  = k_max * cs * cs;
        *th_rad = k_max * (0.5f * l1 + l_c + 0.5f * s2 + (l2 / (2.0f * CV_PI)) * sinf(CV_PI * s2 / l2));
    }
}
static void Curve_EvalC2(float s_arc, float l_t, float l_c, float k_max, float *th_rad, float *kappa)
{
    Curve_EvalC2A(s_arc, l_t, l_c, l_t, k_max, th_rad, kappa);
}
// Khoảng cách đầu cung -> tâm ô góc dọc hành lang vào (= tâm ô góc -> cuối cung dọc hành lang ra, đối xứng)
static float Curve_D(float L)
{
    float sum = 0.0f;
    for (int i = 0; i < 100; i++) sum += cosf(Curve_Theta((i + 0.5f) / 100.0f));
    return L * sum / 100.0f;
}
// Mắt bên phía rẽ thấy tường (cùng ngưỡng mm với Wall_CenterOffset)
static float Curve_TurnSideMM(void)
{
    return (cv_dir > 0.0f) ? IR_L_MM() : IR_R_MM();
}
static uint8_t Curve_TurnSideWall(void)
{
    return (uint8_t)(Curve_TurnSideMM() <= WALL_SIDE_PRESENT_MM);
}
// ----- VẬN TỐC DỌC CUNG (bảng cv_vprof_tab, 1 bảng / hồ sơ tốc độ P) -----
// Tại điểm u của cung (h = b/2, k = độ cong, k' = dk/ds, a = gia tốc tâm): bánh ngoài v (1 + k h) <= P.wheel_max,
// gia tốc ngang v^2 k <= P.a_lat, gia tốc 2 bánh a (1 +- k h) +- v^2 k' h trong +-P.a_wheel,
// |a| <= P.decel (hãm) / P.exit_accel (tăng) (BASE = MOVE_DECEL_MMS2, CURVE_*). Độ cong lớn nhất ở giữa cung nên chỉ giữa cung bị bánh
// ngoài chặn; đầu / cuối cung (k = 0) nhanh hơn: xe hãm dần trong nửa đầu cung, tăng tốc lại trong nửa sau
// Độ cong + tốc độ đổi độ cong tại u của cung đang dựng bảng (cvp_*: chạy trước khi Curve_Setup đặt cv_L). Dạng C^2
// tổng quát sin^2 - cung tròn - cos^2 (như Curve_EvalC2); cung sin^2 thuần dài L = l_t = L/2, l_c = 0, k_max = pi/L
static void Curve_KDK(float u, float *k, float *dk)
{
    const float s = u * (cvp_lt + cvp_lc + cvp_lt2), w = 0.5f * CV_PI / cvp_lt, w2 = 0.5f * CV_PI / cvp_lt2;
    if ((u <= 0.0f) || (u >= 1.0f)) {
        *k = *dk = 0.0f;
    } else if (s < cvp_lt) {
        const float sn = sinf(w * s);
        *k  = cvp_km * sn * sn;
        *dk = cvp_km * w * sinf(2.0f * w * s);
    } else if (s < (cvp_lt + cvp_lc)) {
        *k  = cvp_km;
        *dk = 0.0f;
    } else {
        const float x = w2 * (s - cvp_lt - cvp_lc), cs = cosf(x);
        *k  = cvp_km * cs * cs;
        *dk = -cvp_km * w2 * sinf(2.0f * x);
    }
}
// Vận tốc lớn nhất tại u nếu giữ nguyên vận tốc (a = 0), hồ sơ P
static float Curve_VPoint(const MotionProfile *P, float u)
{
    const float h = 0.5f * TRACK_WIDTH_MM;
    float k, dk, v;
    Curve_KDK(u, &k, &dk);
    const float k2 = cv_speed_k * cv_speed_k;
    v = cv_speed_k * P->wheel_max_mms / (1.0f + k * h);
    if (k > 1e-7f) v = fminf(v, sqrtf(k2 * P->a_lat_mms2 / k));
    if (fabsf(dk) > 1e-9f) v = fminf(v, sqrtf(k2 * P->a_wheel_mms2 / (fabsf(dk) * h)));
    if (P->curve_vmax_mms > 0.0f) v = fminf(v, cv_speed_k * P->curve_vmax_mms);
    if (cvp_lock > 0.0f) v = fminf(v, cv_speed_k * cvp_lock);
    return v;
}
// Độ lớn gia tốc tâm cho phép tại (u, v): brake = 1 hãm, 0 tăng tốc
static float Curve_AccelLimit(const MotionProfile *P, float u, float v, uint8_t brake)
{
    const float k2 = cv_speed_k * cv_speed_k;
    const float h = 0.5f * TRACK_WIDTH_MM, aw = k2 * P->a_wheel_mms2;
    float k, dk, q, a;
    Curve_KDK(u, &k, &dk);
    q = v * v * dk * h;                                     // Gia tốc bánh do đổi độ cong: ngoài +q, trong -q
    if (brake) {
        a = k2 * P->decel_mms2;
        a = fminf(a, (aw + q) / (1.0f + k * h));            // Bánh ngoài: -a (1 + k h) + q >= -aw
        a = fminf(a, (aw - q) / (1.0f - k * h));            // Bánh trong: -a (1 - k h) - q >= -aw
    } else {
        a = k2 * P->exit_accel_mms2;
        a = fminf(a, (aw - q) / (1.0f + k * h));            // Bánh ngoài:  a (1 + k h) + q <= aw
        a = fminf(a, (aw + q) / (1.0f - k * h));            // Bánh trong:  a (1 - k h) - q <= aw
    }
    return fmaxf(a, 0.0f);
}
// Quét ngược (mỗi điểm còn hãm kịp về các điểm sau) rồi quét xuôi (tăng tốc kịp từ các điểm trước), hồ sơ P -> vp.
// Cung C^2 (l_t, l_c, k_max), khóa vận tốc lock (0 = chỉ theo hồ sơ)
static void Curve_ProfileC2A(const MotionProfile *P, float *vp, float l1, float l_c, float l2, float k_max, float lock)
{
    const float du = 1.0f / (float)(CV_PROF_N * CV_PROF_SUB), ds = (l1 + l_c + l2) * du;
    float v;
    int   i, j;
    cvp_lt = l1;
    cvp_lt2 = l2;
    cvp_lc = l_c;
    cvp_km = k_max;
    cvp_lock = lock;
    for (i = 0; i <= CV_PROF_N; i++) vp[i] = Curve_VPoint(P, (float)i / (float)CV_PROF_N);
    v = vp[CV_PROF_N];
    for (i = CV_PROF_N - 1; i >= 0; i--) {
        for (j = CV_PROF_SUB - 1; j >= 0; j--) {
            const float u = (float)(i * CV_PROF_SUB + j) * du;
            v = fminf(sqrtf(v * v + 2.0f * Curve_AccelLimit(P, u, v, 1U) * ds), Curve_VPoint(P, u));
        }
        vp[i] = fminf(vp[i], v);
        v = vp[i];
    }
    v = vp[0];
    for (i = 1; i <= CV_PROF_N; i++) {
        for (j = 1; j <= CV_PROF_SUB; j++) {
            const float u = (float)((i - 1) * CV_PROF_SUB + j) * du;
            v = fminf(sqrtf(v * v + 2.0f * Curve_AccelLimit(P, u, v, 0U) * ds), Curve_VPoint(P, u));
        }
        vp[i] = fminf(vp[i], v);
        v = vp[i];
    }
    cvp_lock = 0.0f;
    cvp_lt2  = cvp_lt;
}
static void Curve_ProfileC2(const MotionProfile *P, float *vp, float l_t, float l_c, float k_max, float lock)
{
    Curve_ProfileC2A(P, vp, l_t, l_c, l_t, k_max, lock);
}
// Cung sin^2 thuần dài L, không khóa riêng (bảng hồ sơ cung 130, Curve_Setup)
static void Curve_Profile(const MotionProfile *P, float *vp, float L)
{
    Curve_ProfileC2(P, vp, 0.5f * L, 0.0f, CV_PI / L, 0.0f);
}
// Cua khẩn cấp (12/12/2026): tọa độ điểm cuối (X dọc hành lang vào, Y dọc hành lang ra) của cung C^2 lệch l1 / l2
// (không đoạn tròn, góc 90 độ: k_max = pi / (l1 + l2))
static void Curve_EmgLegs(float l1, float l2, float *X, float *Y)
{
    const float L = l1 + l2, km = CV_PI / L;
    float x = 0.0f, y = 0.0f;
    int   i;
    for (i = 0; i < 100; i++) {
        float th, k;
        Curve_EvalC2A(((float)i + 0.5f) * L / 100.0f, l1, 0.0f, l2, km, &th, &k);
        x += cosf(th);
        y += sinf(th);
    }
    *X = x * L / 100.0f;
    *Y = y * L / 100.0f;
}
// Tìm l1 / l2 để chân vào = CURVE_CELL_MM - D (bắt đầu đúng điểm ra của cua thường) và chân ra = D (ra như cua thường).
// Chia đôi theo tỉ lệ r = l1 / L (X / Y tăng theo r) rồi co giãn L. Cần cv_D_auto. ~3000 lần sin/cos, chỉ 1 lần lúc khởi động
static void Curve_EmgGeom(void)
{
    const float a = CURVE_CELL_MM - cv_D_auto, b = cv_D_auto;
    float lo = 0.2f, hi = 0.8f, r = 0.5f, X = 1.0f, Y = 1.0f, T;
    int   it;
    for (it = 0; it < 30; it++) {
        r = 0.5f * (lo + hi);
        Curve_EmgLegs(r, 1.0f - r, &X, &Y);
        if ((X / Y) < (a / b)) lo = r; else hi = r;
    }
    Curve_EmgLegs(r, 1.0f - r, &X, &Y);
    T = a / X;
    cv_emg_l1    = r * T;
    cv_emg_l2    = (1.0f - r) * T;
    cv_emg_km    = CV_PI / T;
    cv_D_emg_in  = a;
    cv_D_emg_out = Y * T;
}
// D, bảng vận tốc dọc cung và vận tốc giữa cung (chậm nhất) của MỌI hồ sơ. Chỉ phụ thuộc hằng số và cv_speed_k: tính 1
// lần (Motor_Init, trước khi bật ngắt), tính lại khi Curve_SetSpeedScale đổi hệ số
// Dựng bảng 7+1 cung MODE 2 theo đúng Tầng 1 (MPROF_RUN) hoặc Tầng 2 (MPROF_RUN_MAX) — dùng chung 1 vùng RAM
static void Curve_BuildRunTabs(uint8_t prof_idx)
{
    static const float run1_lock[CURVE_SS90_WIDE] = {
        MP_RUN_VMAX_SS90, MP_RUN_VMAX_SS180, MP_RUN_VMAX_SD45, MP_RUN_VMAX_DS45,
        MP_RUN_VMAX_SD135, MP_RUN_VMAX_DS135, MP_RUN_VMAX_DD90
    };
    static const float run2_lock[CURVE_SS90_WIDE] = {
        MP_RUN2_VMAX_SS90, MP_RUN2_VMAX_SS180, MP_RUN2_VMAX_SD45, MP_RUN2_VMAX_DS45,
        MP_RUN2_VMAX_SD135, MP_RUN2_VMAX_DS135, MP_RUN2_VMAX_DD90
    };
    const uint8_t rp = (prof_idx == MPROF_RUN_MAX) ? (uint8_t)MPROF_RUN_MAX : (uint8_t)MPROF_RUN;
    const float *lock = (rp == MPROF_RUN_MAX) ? run2_lock : run1_lock;
    int i;
    uint8_t t;
    if ((cv_run_prof_built == rp) && (cv_k_built == cv_speed_k)) return;
    cv_run_prof_built = rp;
    {
        MotionProfile pw = mprof[rp];             // Cung rộng: theo tầng RUN/RUN_MAX đang chọn
        pw.a_wheel_mms2 = (rp == MPROF_RUN_MAX) ? MP_RUN2_WIDE_A_WHEEL_MMS2 : MP_WIDE_A_WHEEL_MMS2;
        Curve_ProfileC2(&pw, cv_vprof_wide, 0.5f * CURVE_WIDE_LEN_MM, 0.0f, CV_PI / CURVE_WIDE_LEN_MM,
                        (rp == MPROF_RUN_MAX) ? MP_RUN2_VMAX_WIDE : MP_RUN_VMAX_WIDE);
        cv_vt_wide = cv_vprof_wide[0];
        for (i = 1; i <= CV_PROF_N; i++) cv_vt_wide = fminf(cv_vt_wide, cv_vprof_wide[i]);
        cv_D_wide = Curve_D(CURVE_WIDE_LEN_MM);
    }
    for (t = 0U; t < (uint8_t)CURVE_SS90_WIDE; t++) {
        const CurveSpec_t *sp = &curve_specs[t];
        Curve_ProfileC2(&mprof[rp], cv_vprof_run[t], sp->l_t_mm, sp->l_c_mm, sp->kappa_max, lock[t]);
    }
}
static void Curve_Params(void)
{
    int i;
    uint8_t p;
    if ((cv_D_auto > 0.0f) && (cv_k_built == cv_speed_k)) return;
    cv_k_built        = cv_speed_k;
    cv_run_prof_built = 0xFFU;                    // Bắt dựng lại bảng 7+1 cung theo hệ số tốc độ mới
    cv_D_auto         = Curve_D(CURVE_ARC_LEN_MM);
    if (cv_emg_l1 <= 0.0f) Curve_EmgGeom();       // Hình học cua khẩn cấp không phụ thuộc hệ số tốc độ
    for (p = 0U; p < MPROF_N; p++) {
        Curve_Profile(&mprof[p], cv_vprof_tab[p], CURVE_ARC_LEN_MM);
        cv_vt_tab[p] = cv_vprof_tab[p][0];
        for (i = 1; i <= CV_PROF_N; i++) cv_vt_tab[p] = fminf(cv_vt_tab[p], cv_vprof_tab[p][i]);
        Curve_ProfileC2A(&mprof[p], cv_vprof_emg[p], cv_emg_l1, 0.0f, cv_emg_l2, cv_emg_km, 0.0f);
        cv_vt_emg[p] = cv_vprof_emg[p][0];
        for (i = 1; i <= CV_PROF_N; i++) cv_vt_emg[p] = fminf(cv_vt_emg[p], cv_vprof_emg[p][i]);
    }
    Curve_BuildRunTabs(MPROF_IS_RUN(mp_sel) ? mp_sel : (uint8_t)MPROF_RUN);
}
// Bảng vận tốc dọc cung hồ sơ RUN / RUN_MAX của loại cua type (cung hàng đợi MODE 2)
static const float *Curve_RunTab(CurveType_t type, uint8_t prof_idx)
{
    Curve_Params();
    Curve_BuildRunTabs(prof_idx);
    if ((uint8_t)type >= (uint8_t)CURVE_SS90_WIDE) return cv_vprof_wide;
    return cv_vprof_run[(uint8_t)type];
}
// Chọn bảng vận tốc dọc cung cho cung hàng đợi (Motion_LoadQueueArc, QTest_RunArcSeg; gọi SAU khi đã đặt cv_v_* = vt),
// vt = vận tốc đầu cung được phép. Hồ sơ RUN / RUN_MAX: bảng riêng của loại cua, thu nhỏ theo vt / đầu bảng. Hồ sơ khác: SS90 theo
// bảng cung 130 của hồ sơ, các loại còn lại giữ vt hằng cả cung (như trước 11/12/2026)
static void Curve_QueueSelectTab(CurveType_t type, float vt)
{
    int i;
    float v_top;
    if (MPROF_IS_RUN(mp_sel)) {
        cv_tab   = Curve_RunTab(type, mp_sel);
        cv_q_tab = 1U;
    } else {
        cv_tab   = cv_vprof;
        cv_q_tab = (uint8_t)(type == CURVE_SS90);
    }
    if (cv_q_tab == 0U) {
        cv_prof_k = 1.0f;
        return;
    }
    cv_prof_k = (cv_tab[0] > 1.0f) ? fminf(vt / cv_tab[0], 1.0f) : 1.0f;
    v_top = cv_tab[0];                    // Trần Curve_ArcSpeed = đỉnh bảng (SS180: đỉnh ở đoạn cung tròn giữa, > đầu cung)
    for (i = 1; i <= CV_PROF_N; i++) v_top = fmaxf(v_top, cv_tab[i]);
    cv_v_max   = cv_prof_k * v_top;
    cv_v_entry = cv_prof_k * cv_tab[0];
    cv_v_exit  = cv_prof_k * cv_tab[CV_PROF_N];
}
// Vận tốc tâm của lần cua này tại u: bảng (nội suy) x hệ số thu nhỏ, không quá trần (gọi trong ngắt)
static float Curve_ArcSpeed(float u)
{
    float x = u * (float)CV_PROF_N, v;
    int   i;
    if (x <= 0.0f) {
        v = cv_tab[0];
    } else if (x >= (float)CV_PROF_N) {
        v = cv_tab[CV_PROF_N];
    } else {
        i = (int)x;
        v = cv_tab[i] + (cv_tab[i + 1] - cv_tab[i]) * (x - (float)i);
    }
    return fminf(cv_prof_k * v, cv_v_max);
}
// Vận tốc ở đầu cung nếu cua với vận tốc giữa cung vt và trần v_max (như Curve_Setup tính). kind: CV_KIND_*
static float Curve_EntrySpeed(float vt, float v_max, uint8_t kind)
{
    const float *tab = (kind == CV_KIND_WIDE) ? cv_vprof_wide : (kind == CV_KIND_EMG) ? cv_vprof_emg[mp_sel] : cv_vprof;
    const float  tvt = (kind == CV_KIND_WIDE) ? cv_vt_wide : (kind == CV_KIND_EMG) ? cv_vt_emg[mp_sel] : cv_vt_auto;
    const float  k = (tvt > 0.0f) ? fminf(vt / tvt, 1.0f) : 1.0f;
    return fminf(k * tab[0], fmaxf(v_max, vt));
}
// Đặt các mốc cua (chung cho Smooth_Turn_Begin và Move_Straight_ChainTurn). start = Robot_Distance() ứng với s = 0,
// corner_mm: tâm ô góc, exit_mm: tâm ô góc -> điểm dừng trên hướng mới. Hướng gốc = hướng đích đang giữ
// kind: CV_KIND_WIDE cung rộng CURVE_WIDE_LEN_MM (chỉ chạy nhanh, Motion_ChainCurve), CV_KIND_EMG cua khẩn cấp (12/12/2026,
// ngay sau cua nối), CV_KIND_NORMAL cung CURVE_ARC_LEN_MM theo hồ sơ đang chọn
static void Curve_Setup(int8_t dir, float start, float corner_mm, float exit_mm, float vt, float v_max, uint8_t kind)
{
    const uint8_t wide = (uint8_t)(kind == CV_KIND_WIDE);
    cv_emg      = (uint8_t)(kind == CV_KIND_EMG);
    cv_dir      = (dir > 0) ? 1.0f : -1.0f;
    cv_L        = wide ? CURVE_WIDE_LEN_MM : cv_emg ? (cv_emg_l1 + cv_emg_l2) : CURVE_ARC_LEN_MM;
    cv_D        = wide ? cv_D_wide : cv_emg ? cv_D_emg_in : cv_D_auto;
    cv_D_out    = cv_emg ? cv_D_emg_out : cv_D;
    cv_tab      = wide ? cv_vprof_wide : cv_emg ? cv_vprof_emg[mp_sel] : cv_vprof;
    cv_tab_vt   = wide ? cv_vt_wide : cv_emg ? cv_vt_emg[mp_sel] : cv_vt_auto;
    cv_prof_k   = (cv_tab_vt > 0.0f) ? fminf(vt / cv_tab_vt, 1.0f) : 1.0f;   // vt nhỏ hơn tự tính: thu nhỏ cả bảng
    cv_v_max    = fmaxf(v_max, vt);
    cv_v_turn   = fminf(cv_prof_k * cv_tab_vt, cv_v_max);
    cv_v_entry  = Curve_ArcSpeed(0.0f);
    cv_v_exit   = Curve_ArcSpeed(1.0f);
    cv_v_cap    = cv_v_entry;
    cv_v_app    = (corner_mm <= CURVE_CELL_MM) ? cv_v_entry : cv_v_max;   // Tiếp cận 1 ô từ đứng yên: không quá v đầu cung
    cv_start    = start;
    cv_h0       = heading_target;                 // Hướng TUYỆT ĐỐI đang giữ (không lấy hướng đo -> không reset góc)
    cv_s_corner = corner_mm;
    cv_s_arc0   = corner_mm - cv_D;
    cv_s_arc1   = cv_s_arc0 + cv_L;
    cv_s_end    = cv_s_arc1 + (exit_mm - cv_D_out);
    cv_s_sense  = fminf(corner_mm - CURVE_SENSE_BEFORE_MM, cv_s_arc0 - 2.0f);
    cv_phase    = CV_APPROACH;
    cv_s_prev = cv_x = cv_y = cv_xr = cv_yr = cv_elat = cv_wff_f = 0.0f;
    cv_checked = cv_blocked = cv_settled = cv_edge_seen = 0;
    cv_side_prev = Curve_TurnSideWall();
    cv_s_edge = cv_edge_corr = 0.0f;
    cv_err_max = cv_elat_max = cv_wheel_max = cv_slip = cv_err_exit = 0.0f;
    cv_chain    = 0;
    cv_q_arc    = 0U;
    cv_q_done   = 0U;
}
// Cua nối (cv_chain), vừa ra khỏi cung (trong ngắt): chuyển sang ĐI THẲNG theo hướng mới, không dừng, không đổi vận tốc.
// Gốc đoạn mới = tâm ô góc: chiếu thêm lượng lệch dọc thực tế ds_exit = cv_dir * (cv_y - cv_yr) để lượt cua liên tiếp
// ngay ở ô kế bên (zíc-zắc / chữ U) giữ chuẩn tâm ô mà không bị tích lũy sai số ngang -> dọc.
static void Curve_ChainExitParams(void)
{
    const float ds_exit = Clamp(cv_dir * (cv_y - cv_yr), 15.0f);
    heading_target = cv_h0 + cv_dir * 90.0f;     // = hướng mẫu cuối cung (liên tục)
    move_start_mm  = cv_start + cv_s_arc1 - (cv_D_out + ds_exit);
    move_target_mm = cv_exit_mm;
    move_speed_mms = cv_v_max;
    straight_vlim  = cv_v_max;
    straight_vpeak = 0.5f * (ref_speed_left + ref_speed_right);
    move_wall      = wall_guard;
    move_slow_mm   = 0.0f;                        // Giữ vận tốc cuối cung tới khi luồng chính đặt điểm hãm mới
    move_slow_v    = cv_v_exit;
    cv_chain       = 0;
    cv_exits++;
    ff_slip_seg_mm = 0.0f;
    PostEdge_Reset();                             // Sang hành lang mới: khởi tạo lại bộ bắt cạnh cột
}
#if !MOTION_HSM
static void Curve_ChainExit(void)
{
    Curve_ChainExitParams();
    motion_mode = MOTION_STRAIGHT;
}
#endif
// ===== CUNG HÀNG ĐỢI MODE 2: KẾT THÚC THEO GYRO + NÉ VA CHẠM TRONG CUNG (11/12/2026, pid.h CQ_*) =====
volatile uint16_t cq_early_n      = 0U;     // Số cung kết thúc SỚM (gyro đủ góc trước khi hết chiều dài cung)
volatile uint16_t cq_extend_n     = 0U;     // Số cung KÉO DÀI rồi đủ góc
volatile uint16_t cq_extend_max_n = 0U;     // Số cung kéo dài hết CQ_GYRO_EXTEND_MM vẫn chưa đủ góc
volatile float    cq_end_s_mm     = 0.0f;   // Cung gần nhất: quãng lúc kết thúc - chiều dài cung (âm = sớm, dương = kéo dài)
volatile uint32_t cq_avoid_ticks  = 0U;     // Số chu kỳ 2 ms đã né trong cung hàng đợi
#if (CQ_AVOID_ENABLE != 0)
// Số đọc mắt bên NHỎ NHẤT (mm) khi chạy đúng quỹ đạo: [loại cua][1/10 cung][0 mắt phía rẽ, 1 mắt phía ngoài].
// Mô phỏng hsmsim 11/12/2026, đã bật kết thúc cung theo gyro + cân giữa ô mới (13 mê cung thi + mê cung nhỏ 5x4 + mê cung
// chữ U cho SS180; mắt bên = bảng adc.c, tia xiên tính như vách vuông góc nên số đọc thật ở góc xiên thường XA hơn -> ngưỡng
// thiên an toàn). Băng 9 gồm cả phần kéo dài. Đổi hình học cua / mắt bên / bảng mắt thì đo lại
static const uint8_t cq_avoid_nom[CURVE_COUNT][10][2] = {
    /* CURVE_SS90      */ { {142, 35}, {139, 36}, {136, 42}, {131, 36}, {127, 16}, {108, 12}, { 74, 12}, { 56, 18}, { 48, 26}, { 46, 31} },
    /* CURVE_SS180     */ { {137, 43}, {129, 41}, {124, 13}, {124, 10}, {127, 10}, {145, 23}, {163, 43}, {115, 23}, { 74, 22}, { 47, 26} },
    /* CURVE_SD45      */ { { 40, 36}, { 87, 38}, {139, 42}, {136, 48}, {131, 62}, {127, 87}, {123, 68}, {119, 49}, {116, 34}, {107, 12} },
    /* CURVE_DS45      */ { { 65, 56}, { 97, 43}, {113, 31}, {107, 23}, { 88, 20}, { 70, 20}, { 56, 22}, { 48, 27}, { 43, 32}, { 42, 35} },
    /* CURVE_SD135     */ { {142, 41}, {137, 43}, {131, 35}, {127, 13}, {127, 10}, {150, 11}, {138, 25}, {131, 57}, {108, 78}, {107, 56} },
    /* CURVE_DS135     */ { {108, 23}, {102, 14}, { 99, 13}, {103, 17}, {123, 34}, {161, 18}, {118, 11}, { 79, 11}, { 56, 18}, { 51, 28} },
    /* CURVE_DD90      */ { {117, 46}, {113, 37}, {112, 32}, {138, 32}, {143, 37}, {131, 53}, {124, 79}, {121, 55}, {119, 42}, {111, 23} },
    /* CURVE_SS90_WIDE */ { {162, 41}, {158, 42}, {159, 47}, {164, 56}, {150, 25}, {109, 18}, { 75, 18}, { 57, 22}, { 49, 29}, { 47, 35} }
};
// Ngưỡng né (mm) từ số đọc chuẩn: chuẩn - CQ_AVOID_MARGIN_MM, tối đa CQ_AVOID_CAP_MM; dưới CQ_AVOID_MIN_MM -> 0 (tắt)
static float CurveQ_AvoidThr(uint8_t nom)
{
    const float thr = fminf((float)nom - CQ_AVOID_MARGIN_MM, CQ_AVOID_CAP_MM);
    return (thr >= CQ_AVOID_MIN_MM) ? thr : 0.0f;
}
// Góc lái thêm (độ, dương = trái) để né vách / cột trong cung hàng đợi tại quãng s của cung; 0 = không né.
// Mắt phía ngoài quá gần -> lái về phía rẽ; mắt phía rẽ quá gần -> lái ra ngoài. Đặt avoid_active (phần lái đổi nhanh)
static float CurveQ_Avoid(float s)
{
    const uint8_t t = (cv_q_type < (uint8_t)CURVE_COUNT) ? cv_q_type : 0U;
    int b = (cv_L > 1.0f) ? (int)(10.0f * s / cv_L) : 0;
    if (b < 0) b = 0;
    if (b > 9) b = 9;
    {
        const float d_in   = (cv_dir > 0.0f) ? IR_L_MM() : IR_R_MM();
        const float d_out  = (cv_dir > 0.0f) ? IR_R_MM() : IR_L_MM();
        const float thr_in  = CurveQ_AvoidThr(cq_avoid_nom[t][b][0]);
        const float thr_out = CurveQ_AvoidThr(cq_avoid_nom[t][b][1]);
        float push = 0.0f;                                    // mm thiếu khe, dương = cần lái về phía rẽ
        if ((thr_in > 0.0f) && (d_in < thr_in)) {
            push -= thr_in - d_in;
            if (d_in < wall_avoid_min_gap) wall_avoid_min_gap = d_in;
        }
        if ((thr_out > 0.0f) && (d_out < thr_out)) {
            push += thr_out - d_out;
            if (d_out < wall_avoid_min_gap) wall_avoid_min_gap = d_out;
        }
        if (push == 0.0f) {
            return 0.0f;
        }
        avoid_active = 1U;
        wall_avoid_ticks++;
        cq_avoid_ticks++;
        return Clamp(cv_dir * CQ_AVOID_DEG_PER_MM * push, CQ_AVOID_MAX_DEG);
    }
}
#endif /* CQ_AVOID_ENABLE */
// Mỗi 2ms trong Motion_Update: ra v, w (độ/s). Trả 1 = tới điểm dừng, 0 = đang chạy, 2 = đã dừng vì tường trước,
// 3 = cua nối vừa ra khỏi cung, đã chuyển sang MOTION_STRAIGHT (v, w chưa tính)
static uint8_t Curve_Update(float front_mm, uint8_t front_both_stop, float *v_out, float *w_out)
{
    float s = Robot_Distance() - cv_start;
    const float ds = s - cv_s_prev;
    float u, th_rel, kappa = 0.0f, v, lat_deg = 0.0f;
    uint8_t arrived = 0;
    cv_s_prev = s;

    // 0. NHÁNH CUNG CUA TỔNG QUÁT C^2 TRỰC TIẾP TỪ HÀNG ĐỢI run_queue[] (MODE 2 / bài test 7 cung)
    if (cv_q_arc != 0U) {
        const CurveSpec_t *sp = Curve_GetSpec((CurveType_t)cv_q_type);
        float avoid_deg = 0.0f, w_ext = 0.0f;
        if (cv_q_done != 0U) {
            th_rel = sp->angle_deg * DEG2RAD;      // Đã kết thúc (kể cả sớm theo gyro): giữ hướng cuối cung chờ đoạn kế
            kappa  = 0.0f;
        } else {
            Curve_EvalC2(s, sp->l_t_mm, sp->l_c_mm, sp->kappa_max, &th_rel, &kappa);
        }
        heading_target = cv_h0 + cv_dir * th_rel * RAD2DEG;
        if (cv_q_tab != 0U) {
            const float u_arc = (cv_L > 1e-3f) ? fminf(fmaxf(s / cv_L, 0.0f), 1.0f) : 0.0f;
            v = Curve_ArcSpeed(u_arc);
        } else {
            v = cv_v_turn;
        }

        {
            const float a  = (Robot_Heading() - cv_h0) * DEG2RAD;
            const float ar = (heading_target - cv_h0) * DEG2RAD;
            float ex, ey;
            cv_x  += ds * cosf(a);
            cv_y  += ds * sinf(a);
            cv_xr += ds * cosf(ar);
            cv_yr += ds * sinf(ar);
            ex = cv_x - cv_xr;
            ey = cv_y - cv_yr;
            cv_elat = -ex * sinf(ar) + ey * cosf(ar);
        }
        lat_deg = Clamp(-CURVE_LAT_KP_DEG_PER_MM * cv_elat, CURVE_LAT_MAX_DEG);
        if ((cv_q_done == 0U) && (s >= cv_L)) {
            // Đang KÉO DÀI (hết cung, gyro chưa đủ góc): chỉ quay nốt góc. Khâu lệch ngang ở đây giữ xe lệch hướng ngược
            // chiều -> không bao giờ đủ góc (mô phỏng: kéo hết 20 mm vẫn thiếu 1 độ); lệch ngang vẫn chuyển sang đoạn sau
            lat_deg = 0.0f;
            w_ext   = Clamp((heading_target - Robot_Heading()) / CQ_GYRO_EXTEND_TAU_S, CQ_GYRO_EXTEND_MAX_DPS);
        }
        Wall_CenterReset();
#if (CQ_AVOID_ENABLE != 0)
        // Né va chạm trong cung theo mắt bên (ngưỡng riêng từng loại cua / đoạn cung / mắt, pid.h CQ_AVOID_*). Đang né về 1
        // phía thì bỏ phần sửa lệch ngang odometry ngược chiều (odometry không thấy trượt, đừng kéo xe lại về phía vách)
        if ((cv_q_done == 0U) && (v > 0.0f)) {
            avoid_deg = CurveQ_Avoid(s);
            if (avoid_deg * lat_deg < 0.0f) {
                lat_deg = 0.0f;
            }
        }
#endif

        // Kết thúc cung (11/12/2026, pid.h CQ_GYRO_*): gyro đủ góc (sớm hơn encoder) / hết cung và đủ góc / kéo dài tối đa
        if (cv_q_done == 0U) {
            const float   th_gyro = cv_dir * (Robot_Heading() - cv_h0);          // Góc đã quay theo gyro (độ, chiều cua)
            const uint8_t gyro_ok = (uint8_t)(th_gyro >= (sp->angle_deg - CQ_GYRO_TOL_DEG));
            if ((gyro_ok && (s >= CQ_GYRO_MIN_FRAC * cv_L)) || (s >= cv_L + CQ_GYRO_EXTEND_MM)) {
                const float phi = cv_dir * sp->angle_deg * DEG2RAD;
                float xe = cv_x, ye = cv_y, xre = cv_xr, yre = cv_yr, ex, ey;
                if (s < cv_L) {
                    // Kết thúc sớm: so 2 vị trí ở cuối cung mẫu. Xe đi thẳng theo hướng cuối phần còn lại (cv_L - s), mẫu
                    // đi nốt đoạn cong còn lại (tích phân điểm giữa CQ_REF_STEPS bước) -> bù dọc / lệch ngang đúng như cũ
                    const float rest = cv_L - s, h = rest / (float)CQ_REF_STEPS;
                    uint8_t k;
                    xe += rest * cosf(phi);
                    ye += rest * sinf(phi);
                    for (k = 0U; k < CQ_REF_STEPS; k++) {
                        float th_k, kp_k;
                        Curve_EvalC2(s + ((float)k + 0.5f) * h, sp->l_t_mm, sp->l_c_mm, sp->kappa_max, &th_k, &kp_k);
                        xre += h * cosf(cv_dir * th_k);
                        yre += h * sinf(cv_dir * th_k);
                    }
                    cq_early_n++;
                } else if (!gyro_ok) {
                    cq_extend_max_n++;                        // Kéo dài hết CQ_GYRO_EXTEND_MM vẫn chưa đủ góc
                } else if (s > cv_L + 0.5f) {
                    cq_extend_n++;                            // Kéo dài rồi đủ góc
                }
                cq_end_s_mm = s - cv_L;
                ex = xe - xre;
                ey = ye - yre;
                cv_q_done      = 1U;
                heading_target = cv_h0 + cv_dir * sp->angle_deg;   // Đoạn kế giữ đúng hướng cuối (kết thúc sớm: mẫu chưa tới)
                kappa          = 0.0f;
                lat_deg        = 0.0f;
                avoid_deg      = 0.0f;
                w_ext          = 0.0f;
                cv_elat        = -ex * sinf(phi) + ey * cosf(phi);
                q_next_ds_corr = Clamp(ex * cosf(phi) + ey * sinf(phi), 12.0f);
                q_next_lat_mm  = Clamp(cv_elat, 10.0f);
                cv_slip        = ((dist_right_mm - dist_left_mm) / TRACK_WIDTH_MM * RAD2DEG - cv_enc0) - (Robot_Heading() - cv_gyro0);
                cv_err_exit    = heading_target - Robot_Heading();
                cv_exits++;
#if MOTION_HSM
                if (!TEST_OVR_ACTIVE()) {
                    MEVT(EVT_PHASE_DONE);
                } else {
                    arrived = 4U;   // Bản test nối chuỗi: kết thúc mượt ở đúng tốc độ cuối cung, không phanh về 0
                }
#else
                arrived = 4U;       // Bản test nối chuỗi: kết thúc mượt ở đúng tốc độ cuối cung, không phanh về 0
#endif
            }
        }

        {
            const float v_ref = 0.5f * (ref_speed_left + ref_speed_right);
            const float w_ff  = cv_dir * kappa * v_ref * RAD2DEG;
            const float h_ref = MPROF_IS_RUN(mp_sel) ? (heading_target - w_ff * MP_RUN_CURVE_LEAD_S) : heading_target;
            const float err   = h_ref + lat_deg + avoid_deg - Robot_Heading();
            cv_wff_f += (CONTROL_DT / (HEADING_D_TAU_S + CONTROL_DT)) * (w_ff - cv_wff_f);
            *w_out = w_ff + w_ext + Clamp(MP->heading_kp * err - MP->heading_kd * (heading_rate_f - cv_wff_f), HEADING_MAX_DPS);
            *v_out = v;
            if (fabsf(heading_target - Robot_Heading()) > cv_err_max) cv_err_max = fabsf(heading_target - Robot_Heading());
            if (fabsf(cv_elat) > cv_elat_max) cv_elat_max = fabsf(cv_elat);
            if (fabsf(target_speed_left) > cv_wheel_max) cv_wheel_max = fabsf(target_speed_left);
            if (fabsf(target_speed_right) > cv_wheel_max) cv_wheel_max = fabsf(target_speed_right);
        }
        return arrived;
    }

    // 1. PHA A: hiệu chỉnh vị trí dọc bằng cạnh mất tường (PostEdge_Update chạy xuyên suốt CV_APPROACH, dịch cv_start
    //    tương tự MOTION_STRAIGHT để có thể sửa nhiều cột mà không cộng chồng sai số; fallback CURVE_EDGE_POS_MM cho cua đơn)
    if (cv_phase == CV_APPROACH) {
        uint8_t wall = Curve_TurnSideWall();
        if (PE_ACTIVE() && (s < cv_s_arc0 - 8.0f)) {
            const float pe_corr = PostEdge_Update(s, 0.5f * (speed_left_mms + speed_right_mms), 1U);
            if ((pe_corr != 0.0f) && ((s - pe_corr) < cv_s_arc0)) {
                cv_start     += pe_corr;
                s            -= pe_corr;
                cv_s_prev     = s;
                cv_edge_seen  = 1;
                cv_s_edge     = s;
                cv_edge_corr += pe_corr;
            }
        } else if (!PE_ACTIVE() && !cv_edge_seen && cv_side_prev && !wall && s > cv_s_arc0 - 2.0f * CURVE_CELL_MM) {
            cv_edge_seen = 1;
            cv_s_edge = s;
            if (CURVE_EDGE_POS_MM > 0.0f) {
                float corr = (s + CURVE_EDGE_POS_MM) - cv_s_corner;   // Tâm ô góc thật lệch so với tính theo encoder
                if (fabsf(corr) <= CURVE_EDGE_MAX_CORR_MM && s < cv_s_arc0 + corr) {
                    cv_edge_corr = corr;
                    cv_s_corner += corr; cv_s_sense += corr; cv_s_arc0 += corr; cv_s_arc1 += corr; cv_s_end += corr;
                }
            }
        }
        cv_side_prev = wall;
        if (!cv_checked && s >= cv_s_sense) {
            cv_checked   = 1;
            cv_check_ir  = Curve_TurnSideMM();
            cv_check_thr = WALL_SIDE_PRESENT_MM;
            if (wall_guard && curve_side_check && wall) {              // Phía rẽ có tường: không cua, dừng ở tâm ô góc
                cv_blocked = 1;
                cv_phase   = CV_STOP;
                cv_s_end   = cv_s_corner;
                MEVT(EVT_CURVE_BLOCKED);                               // HSM: ENTRY -> ST_STRAIGHT_BRAKE (dừng ở tâm ô góc)
            }
        }
        if (cv_phase == CV_APPROACH && s >= cv_s_arc0) {
            float y0 = 0.0f;
            const float d_out = (cv_dir > 0.0f) ? IR_R_MM() : IR_L_MM();
            cv_phase  = CV_ARC;
            MEVT(EVT_PHASE_DONE);                                      // HSM: ST_CURVE_ENTRY -> ST_CURVE_ARC
            cv_enc0   = (dist_right_mm - dist_left_mm) / TRACK_WIDTH_MM * RAD2DEG;
            cv_gyro0  = Robot_Heading();
            // Khởi tạo lệch ngang đầu cung y0 từ vách lưng ô góc (nếu có vách <= 60 mm, kẹp +-12 mm) để khâu bám ngang
            // trong cung đưa xe hội tụ về đúng tâm hành lang ra, đồng thời chiếu chính xác sang quãng đường dọc khi ra cung
            if (d_out <= 60.0f) {
                const float d_ref = (cv_dir > 0.0f) ? wall_ctr_r_mm : wall_ctr_l_mm;
                y0 = (cv_dir > 0.0f) ? (d_out - d_ref) : (d_ref - d_out);
                y0 = Clamp(y0, 12.0f);
            }
#if (CURVE_Y0_FROM_LAT != 0)
            else {
                // 13/12/2026: không có vách lưng -> lệch ngang ước lượng trên đoạn tiếp cận (+ = trái, cùng chiều y0)
                y0 = Clamp(lat_est_mm, CURVE_Y0_LAT_MAX_MM);
            }
#endif
            cv_x = cv_xr = cv_yr = 0.0f;
            cv_y = cv_elat = y0;
        }
    }
    if (cv_phase == CV_ARC && s >= cv_s_arc1) {
        cv_phase = CV_EXIT;
        cv_v_cap = cv_v_exit;                      // Pha C bắt đầu từ vận tốc cuối cung
        cv_slip  = ((dist_right_mm - dist_left_mm) / TRACK_WIDTH_MM * RAD2DEG - cv_enc0) - (Robot_Heading() - cv_gyro0);
        MEVT(EVT_PHASE_DONE);                      // HSM: ARC -> EXIT, cua nối -> bộ phân xử nạp đoạn thẳng sau cua (2 ms sau;
                                                   // chu kỳ này pha ra vẫn chạy đúng v cuối cung, hướng h0 +- 90)
#if MOTION_HSM
        if (TEST_OVR_ACTIVE() && cv_chain) {
            Curve_ChainExitParams();
            motion_mode = MOTION_STRAIGHT;
            return 3;
        }
#else
        if (cv_chain) {                            // Cua nối: đi thẳng tiếp ngay (Motion_Update tính tiếp chu kỳ này)
            Curve_ChainExit();
            return 3;
        }
#endif
    }

    // 2. HƯỚNG MẪU theo quãng đường (liên tục qua 3 pha), độ cong chỉ khác 0 trong cung
    u = (cv_phase == CV_STOP) ? 0.0f : (s - cv_s_arc0) / cv_L;
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    if (cv_emg != 0U) {                           // Cua khẩn cấp: C^2 lệch (12/12/2026)
        float k_e;
        Curve_EvalC2A(u * cv_L, cv_emg_l1, 0.0f, cv_emg_l2, cv_emg_km, &th_rel, &k_e);
        if (cv_phase == CV_ARC) kappa = k_e;
    } else {
        th_rel = Curve_Theta(u);
        if (cv_phase == CV_ARC) kappa = Curve_Kappa(u);
    }
    heading_target = cv_h0 + cv_dir * th_rel * RAD2DEG;

    // 3. VẬN TỐC TÂM XE theo quãng đường: tiếp cận hãm về vận tốc đầu cung, trong cung theo bảng (chậm nhất giữa cung)
    if (cv_phase == CV_APPROACH) {
        v = fminf(cv_v_app, sqrtf(cv_v_entry * cv_v_entry + 2.0f * MP->decel_mms2 * fmaxf(cv_s_arc0 - s, 0.0f)));
    } else if (cv_phase == CV_ARC) {
        v = Curve_ArcSpeed(u);
    } else {
        float err = fabsf(heading_target - Robot_Heading());
        if (cv_phase == CV_EXIT && !cv_settled && err < CURVE_SETTLE_DEG && fabsf(cv_elat) < CURVE_SETTLE_MM) cv_settled = 1;
        if (cv_phase == CV_EXIT && cv_settled) cv_v_cap = fminf(cv_v_cap + MP->exit_accel_mms2 * CONTROL_DT, cv_v_max);
        v = fminf(cv_v_cap, Stop_Profile(fmaxf(cv_s_end - s, 0.0f), cv_v_cap));
        if (cv_phase == CV_EXIT) cv_err_exit = heading_target - Robot_Heading();
        arrived = (cv_s_end - s) < MOVE_TOL_MM;
        if (arrived) v = 0.0f;
    }
    // Tường trước (không xét trong cung: mắt trước đang quét ngang; 14/12/2026: chỉ dừng khẩn khi CẢ 2 mắt trước <= ngưỡng)
    if (wall_guard && cv_phase != CV_ARC && v > 0.0f) {
        if (front_both_stop != 0U) {
            target_speed_left = target_speed_right = 0.0f;
            MFIN(cv_blocked ? MOTION_CURVE_BLOCKED : MOTION_WALL, EVT_FRONT_WALL_STOP,   // Đã hủy cua: dừng trước tường ô góc
                 cv_blocked ? MRES_CURVE_BLOCKED : MRES_FRONT_WALL);
            return 2;
        }
        if (cv_phase == CV_EXIT) v = fminf(v, Wall_SpeedLimit(front_mm));
    }

    // 4. VỊ TRÍ: odometry thật (s encoder x hướng gyro) và quỹ đạo mẫu, cùng s, hệ lúc bắt đầu -> lệch ngang
    {
        const float a  = (Robot_Heading() - cv_h0) * DEG2RAD;
        const float ar = (heading_target - cv_h0) * DEG2RAD;
        float ex, ey;
        cv_x  += ds * cosf(a);
        cv_y  += ds * sinf(a);
        cv_xr += ds * cosf(ar);
        cv_yr += ds * sinf(ar);
        ex = cv_x - cv_xr;
        ey = cv_y - cv_yr;
        cv_elat = -ex * sinf(ar) + ey * cosf(ar);
    }

    // 5. SỬA LỆCH NGANG (cộng vào hướng đích lái, không vào hướng mẫu): tiếp cận / dừng = cân giữa ô theo tường bên như đi
    //    thẳng; cung + đầu pha ra = về quỹ đạo mẫu theo odometry; pha ra đủ CURVE_EXIT_BLEND_MM = theo tường bên nếu có
    if (cv_phase == CV_APPROACH || cv_phase == CV_STOP) {
        if (wall_center && v > 0.0f) lat_deg = Wall_CenterOffset(v, front_mm, 0.0f, 0U);
    } else {
        float c = 0.0f;
        lat_deg = Clamp(-CURVE_LAT_KP_DEG_PER_MM * cv_elat, CURVE_LAT_MAX_DEG);
        if (cv_phase == CV_EXIT && s - cv_s_arc1 > CURVE_EXIT_BLEND_MM && wall_center && v > 0.0f) c = Wall_CenterOffset(v, front_mm, 0.0f, 0U);
        else Wall_CenterReset();
        if (c != 0.0f) lat_deg = c;
    }

    // 6. VẬN TỐC GÓC = mẫu k(s) v (theo vận tốc tâm đang đặt cho bánh, sau ramp) + PD hướng (khâu D so với mẫu)
    {
        const float v_ref = 0.5f * (ref_speed_left + ref_speed_right);
        const float w_ff  = cv_dir * kappa * v_ref * RAD2DEG;
        const float h_ref = (MPROF_IS_RUN(mp_sel) && (cv_phase == CV_ARC))
                          ? (heading_target - w_ff * MP_RUN_CURVE_LEAD_S) : heading_target;
        const float err   = h_ref + lat_deg - Robot_Heading();
        cv_wff_f += (CONTROL_DT / (HEADING_D_TAU_S + CONTROL_DT)) * (w_ff - cv_wff_f);
        *w_out = w_ff + Clamp(MP->heading_kp * err - MP->heading_kd * (heading_rate_f - cv_wff_f), HEADING_MAX_DPS);
        *v_out = v;

        // 7. Thống kê + log
        if (fabsf(heading_target - Robot_Heading()) > cv_err_max) cv_err_max = fabsf(heading_target - Robot_Heading());
        if (cv_phase != CV_APPROACH && fabsf(cv_elat) > cv_elat_max) cv_elat_max = fabsf(cv_elat);
        if (fabsf(target_speed_left) > cv_wheel_max) cv_wheel_max = fabsf(target_speed_left);
        if (fabsf(target_speed_right) > cv_wheel_max) cv_wheel_max = fabsf(target_speed_right);
#if APP_OLD_TESTS   /* bài test động cơ cũ (app_config.h) */
        if ((cv_log != NULL) && cv_log_n < CURVE_LOG_N && ++cv_log_div >= 2) {
            CurveLog *r = &cv_log[cv_log_n++];
            cv_log_div = 0;
            r->s      = (int16_t)(s * 10.0f);
            r->th_ref = (int16_t)((heading_target - cv_h0) * 10.0f);
            r->th     = (int16_t)((Robot_Heading() - cv_h0) * 10.0f);
            r->elat   = (int16_t)(cv_elat * 10.0f);
            r->vl_ref = (int16_t)ref_speed_left;
            r->vr_ref = (int16_t)ref_speed_right;
            r->vl     = (int16_t)speed_left_mms;
            r->vr     = (int16_t)speed_right_mms;
            r->w_ff   = (int16_t)w_ff;
        }
#endif /* APP_OLD_TESTS */
    }
    return arrived;
}
// ===== LÙI CHẠM TƯỜNG SAU (MOTION_BACK, ngắt TIM9; xem Back_Align ở pid.h) =====
// BA_APPROACH: lùi BACK_APPROACH_MMS giữ hướng, chờ 1 bánh không có xung BACK_STALL_MS (chạm, sau khi cả 2 bánh đã lùi
// BACK_MIN_MOVE_MM) -> BA_PUSH (hở vòng, PID tắt): ÉP CẢ 2 BÁNH lùi liên tục, PWM tăng dần BACK_PUSH_PWM0 -> BACK_PUSH_DUTY,
// bánh bên CHƯA chạm thêm BACK_PUSH_EXTRA (tới BACK_PUSH_PWM_MAX) để kéo thân xoay áp phẳng. Ép ít nhất BACK_PUSH_MIN_MS,
// xong khi gyro đứng BACK_STILL_MS (hoặc hết BACK_PUSH_MAX_MS) -> BA_SETTLE: phanh, đứng yên -> xong.
// (30/11/2026, người dùng: "chỉ 1 bên chạm thì xe tự dừng không ép nữa, để thời gian lùi cả 2 bánh ép tường dài hơn".
// Bản trước dừng xoay khi bánh tự do lăn 1 chút rồi khựng + gyro đứng: khựng do ma sát sàn bị tưởng là đã áp phẳng)
typedef enum { BA_APPROACH, BA_PUSH, BA_SETTLE } BackPhase;
static volatile uint8_t ba_phase = BA_APPROACH;
static float    ba_start_mm = 0.0f, ba_href = 0.0f;           // Quãng đường + hướng đích lúc bắt đầu
static float    ba_contact_mm = 0.0f, ba_h_contact = 0.0f, ba_h_end = 0.0f, ba_pivot_enc = 0.0f;
static uint16_t ba_ticks = 0U, ba_push_ticks = 0U, ba_settle_ticks = 0U, ba_pivot_ticks = 0U, ba_still_ticks = 0U;
static float    ba_pivot_pwm = 0.0f;                           // PWM ép (2 bánh) đang đặt, tăng dần
static uint16_t ba_idle_l = 0U, ba_idle_r = 0U;                // Chu kỳ liên tiếp không có xung encoder mỗi bánh
static int32_t  ba_pos_l = 0, ba_pos_r = 0;                    // enc_pos lần trước (đếm chu kỳ không có xung)
static int32_t  ba_l0 = 0, ba_r0 = 0, ba_lc = 0, ba_rc = 0;    // enc_pos lúc bắt đầu / lúc chạm
static uint8_t  ba_side = 0U;
static uint8_t  ba_armed = 0U, ba_false = 0U;                  // Đã cho xét chạm / số lần chạm giả
static uint16_t ba_arm_ticks = 0U;                             // Chu kỳ lùi từ lúc bắt đầu / từ lần chạm giả
static void Back_Update(float head_err)
{
    const uint16_t stall = BACK_STALL_MS / 2;
    if (enc_pos_left != ba_pos_l) { ba_pos_l = enc_pos_left; ba_idle_l = 0U; } else if (ba_idle_l < 0xFFFFU) ba_idle_l++;
    if (enc_pos_right != ba_pos_r) { ba_pos_r = enc_pos_right; ba_idle_r = 0U; } else if (ba_idle_r < 0xFFFFU) ba_idle_r++;
    if (ba_ticks < 0xFFFFU) ba_ticks++;
    if (ba_phase == BA_APPROACH) {
        const float back = ba_start_mm - Robot_Distance();
        const float ml = fabsf((float)(enc_pos_left - ba_l0) * MM_PER_COUNT_L);
        const float mr = fabsf((float)(enc_pos_right - ba_r0) * MM_PER_COUNT_R);
        if (back > BACK_MAX_MM) {                         // Không có tường sau
            target_speed_left = target_speed_right = 0.0f;
            MFIN(MOTION_NO_WALL, EVT_PHASE_DONE, MRES_NO_WALL);
            return;
        }
        if ((float)ba_ticks * CONTROL_DT * 1000.0f > BACK_MAX_MM / BACK_APPROACH_MMS * 1000.0f + 2000.0f) {
            target_speed_left = target_speed_right = 0.0f;   // Kẹt (vd bánh không quay được)
            MFIN(MOTION_TIMEOUT, EVT_MOTION_DONE, MRES_FAILED);
            return;
        }
        // Cho xét chạm khi CẢ 2 bánh đã lùi đủ nhanh (lúc khởi động trên sàn bánh còn chậm, xung thưa như bánh khựng),
        // hoặc đã lùi BACK_ARM_MS (xe bắt đầu sát tường thì không bao giờ đạt vận tốc)
        if (ba_arm_ticks < 0xFFFFU) ba_arm_ticks++;
        if ((-speed_left_mms >= BACK_ARM_FRAC * BACK_APPROACH_MMS) && (-speed_right_mms >= BACK_ARM_FRAC * BACK_APPROACH_MMS)) {
            ba_armed = 1U;
        }
        if (ba_arm_ticks >= BACK_ARM_MS / 2) ba_armed = 1U;
        // Đuôi chạm tường: 1 bánh mất xung. Chỉ xét khi CẢ 2 bánh đã lùi được (bánh khựng lúc khởi động không tính là chạm)
        if (ba_armed && (ml >= BACK_MIN_MOVE_MM) && (mr >= BACK_MIN_MOVE_MM) &&
            ((ba_idle_l >= stall) || (ba_idle_r >= stall))) {
            ba_contact_mm  = back;
            ba_h_contact   = Robot_Heading();
            ba_side        = (uint8_t)(((ba_idle_l >= stall) ? 1U : 0U) | ((ba_idle_r >= stall) ? 2U : 0U));
            ba_lc          = enc_pos_left;
            ba_rc          = enc_pos_right;
            ba_phase       = BA_PUSH;                     // Ép hở vòng: PID tắt, tự đặt PWM
            ba_push_ticks  = 0U;
            ba_still_ticks = 0U;
            ba_pivot_pwm   = BACK_PUSH_PWM0;
            target_speed_left = target_speed_right = 0.0f;
            motor_pid_enable = 0;
            return;
        }
        const float w  = Clamp(HEADING_KP * head_err - HEADING_KD * heading_rate_f, HEADING_MAX_DPS);
        const float dv = w * DEG2RAD * TRACK_WIDTH_MM * 0.5f;
        target_speed_left  = -BACK_APPROACH_MMS - dv;
        target_speed_right = -BACK_APPROACH_MMS + dv;
        return;
    }
    if (ba_phase == BA_PUSH) {
        float pl, pr;
        ba_push_ticks++;
        {   // Chạm giả: CẢ 2 bánh vẫn lùi tiếp (tường thật: bánh bên chạm gần như đứng) -> lùi tìm tường tiếp bằng PID
            const float bl = -(float)(enc_pos_left  - ba_lc) * MM_PER_COUNT_L;
            const float br = -(float)(enc_pos_right - ba_rc) * MM_PER_COUNT_R;
            if ((bl > BACK_FALSE_MM) && (br > BACK_FALSE_MM)) {
                if (++ba_false > BACK_FALSE_MAX) {
                    Motor_SetPWM(0, 0);
                    MFIN(MOTION_WALL_FAIL, EVT_PHASE_DONE, MRES_WALL_FAIL);
                    return;
                }
                ba_phase     = BA_APPROACH;
                ba_armed     = 0U;
                ba_arm_ticks = 0U;
                ba_idle_l    = ba_idle_r = 0U;
                motor_pid_enable = 1;
                return;
            }
        }
        ba_pivot_pwm = fminf(ba_pivot_pwm + BACK_PUSH_RATE * CONTROL_DT, (float)BACK_PUSH_DUTY);
        pl = pr = ba_pivot_pwm;
        // Lực thêm cho bánh bên chưa chạm CHỈ BACK_PUSH_EXTRA_MS đầu (kéo thân xoay vào tường). Sau đó 2 bánh đều: lực lệch
        // 1 bên kéo dài vặn xe lệch khỏi vuông khi cả 2 góc đuôi đã chạm (xe thật 30/11: 3/18 lần xoay thêm 3.4-9.8 độ)
        if (ba_push_ticks < BACK_PUSH_EXTRA_MS / 2) {
            if (ba_side == 1U) pr = fminf(pr + (float)BACK_PUSH_EXTRA, (float)BACK_PUSH_PWM_MAX);   // Trái chạm trước: phải kéo
            if (ba_side == 2U) pl = fminf(pl + (float)BACK_PUSH_EXTRA, (float)BACK_PUSH_PWM_MAX);
        }
        Motor_SetPWM(-(int32_t)pl, -(int32_t)pr);
        if (fabsf(yaw_scale * yaw_rate_dps) < BACK_SQUARE_DPS) { if (ba_still_ticks < 0xFFFFU) ba_still_ticks++; }
        else ba_still_ticks = 0U;
        if (fabsf(Robot_Heading() - ba_h_contact) > BACK_PIVOT_MAX_DEG) {   // Xoay quá nhiều: chạm cột / tường không phẳng
            Motor_SetPWM(0, 0);
            MFIN(MOTION_WALL_FAIL, EVT_PHASE_DONE, MRES_WALL_FAIL);
            return;
        }
        if (((ba_push_ticks >= BACK_PUSH_MIN_MS / 2) && (ba_still_ticks >= BACK_STILL_MS / 2)) ||
            (ba_push_ticks >= BACK_PUSH_MAX_MS / 2)) {
            ba_pivot_ticks = ba_push_ticks;
            ba_pivot_enc   = (((float)(enc_pos_right - ba_rc) * MM_PER_COUNT_R) -
                              ((float)(enc_pos_left - ba_lc) * MM_PER_COUNT_L)) / TRACK_WIDTH_MM * RAD2DEG;
            Motor_SetPWM(0, 0);                           // Phanh
            ba_phase = BA_SETTLE;
            ba_settle_ticks = 0U;
        }
        return;
    }
    Motor_SetPWM(0, 0);                                   // BA_SETTLE
    if (++ba_settle_ticks >= BACK_SETTLE_MS / 2) {
        ba_h_end      = Robot_Heading();
        ODO_ALONG_FIX_ISR(-BACK_FWD_MM, heading_target, ODO_FIX_BACK);   // Đuôi áp tường: trục cách tâm ô BACK_FWD_MM
        MFIN(MOTION_OK, EVT_PHASE_DONE, MRES_DONE);          // HSM: ST_ALIGN_BACK_PUSH -> ST_ALIGN_BACK_ZERO
    }
}
// ===== NÉ TƯỜNG / VẬT TỨC THỜI (ngắt TIM9, xem AVOID_* ở pid.h) =====
static float    av_c[2]    = { 99.0f, 99.0f };   // Khe mép thân - vách ở mũi theo mắt trái / phải (mm)
static float    av_rate[2] = { 0.0f, 0.0f };     // dc/dt đã lọc (mm/s)
static uint16_t av_seen[2] = { 0U, 0U };         // Số chu kỳ liên tục thấy vách
static void Wall_AvoidReset(void)
{
    av_seen[0] = av_seen[1] = 0U;
    av_rate[0] = av_rate[1] = 0.0f;
}
// Khe né khi đi thẳng không chéo cho bên s (0 trái, 1 phải), xem AVOID_STRAIGHT_GAP_MM ở pid.h (12/12/2026)
static float Avoid_StraightGap(uint8_t s)
{
    const float ref = (s == 0U) ? wall_ctr_l_mm : wall_ctr_r_mm;
    const float db  = MPROF_IS_RUN(mp_sel) ? MP_RUN_WALL_CTR_DEADBAND_MM : WALL_CENTER_DEADBAND_MM;
    const float g   = fminf(AVOID_STRAIGHT_GAP_MM, ref - db - AVOID_STRAIGHT_CTR_MARGIN_MM);
    return fmaxf(g, AVOID_GAP_MM);
}
// Trộn lệnh né khẩn w_av vào w_dps (độ/s): mượt liên tục tại w_av = 0; khi w_pd đang kéo NGƯỢC CHIỀU (đâm về phía vách)
// thì giảm dần w_pd về 0 trong 40 độ/s (~2 mm thiếu khe) để PD không triệt tiêu lệnh né tường khẩn sau cua.
static float Wall_AvoidMix(float w_dps, float w_av)
{
    if (w_av == 0.0f) return w_dps;
    if (w_dps * w_av < 0.0f) {
        const float alpha = fminf(fabsf(w_av) / 40.0f, 1.0f);
        return (1.0f - alpha) * w_dps + w_av;
    }
    return w_dps + w_av;
}
// Trả tốc độ quay né (độ/s, dương = trái); đặt avoid_active. v: vận tốc tâm xe đo được,
// head_err: hướng đích - hướng gyro. straight: 1 = đi thẳng không chéo (khe Avoid_StraightGap), 0 = pha vào / ra cung
// (khe AVOID_CURVE_GAP_MM, hệ số x AVOID_CURVE_GAIN). 14/12/2026: đọc IR_L_MedMM()/IR_R_MedMM() giảm trễ IIR ~1.3 ms,
// kích hoạt ngay ở chu kỳ đầu sau cua khi khe đo < gap (32 mm thẳng / 28 mm cua).
static float Wall_Avoid(float v, float head_err, uint8_t straight)
{
    float w = 0.0f;
    const float kg = straight ? 1.0f : AVOID_CURVE_GAIN;
    if (!wall_avoid_enable || !wall_guard || (v < AVOID_MIN_MMS)) {
        Wall_AvoidReset();
        return 0.0f;
    }
    {
        const float psi = -head_err * DEG2RAD;              // Dương: xe quay TRÁI so với hướng đích -> khép vào vách trái
        for (uint8_t s = 0U; s < 2U; s++) {
            float c = (s == 0U) ? IR_L_MedMM() : IR_R_MedMM(); // Khe mép thân - vách ở mũi (nhanh ~1.5-2 ms, không trễ IIR)
            const float gap = straight ? Avoid_StraightGap(s) : AVOID_CURVE_GAP_MM;
            float close, cp;
            if (c > WALL_SIDE_PRESENT_MM) {                 // Bên này không có vách
                av_seen[s] = 0U;
                av_rate[s] = 0.0f;
                continue;
            }
            // Mắt bão hòa (tới / quá điểm gần nhất của bảng, 10 mm): coi như SÁT vách (0 mm) để tạo lực né cực đại
            if (c <= IR_SIDE_NEAR_MM) c = 0.0f;
            if (av_seen[s] < AVOID_RATE_HOLD_MS / 2U) {     // Vách vừa hiện: giữ 0 trong 10 ms tránh gai nhảy bậc
                av_rate[s] = 0.0f;
            } else {
                av_rate[s] += (CONTROL_DT / (AVOID_RATE_TAU_S / kg + CONTROL_DT)) * ((c - av_c[s]) / CONTROL_DT - av_rate[s]);
            }
            av_c[s] = c;
            if (av_seen[s] < 0xFFFFU) av_seen[s]++;
            close = v * sinf((s == 0U) ? psi : -psi);       // Tốc độ khép theo gyro (tức thời ở chu kỳ đầu sau cua)
            if (av_seen[s] >= AVOID_SETTLE_MS / 2U) close = fmaxf(close, fminf(-av_rate[s], 0.5f * v));
            cp = c - fmaxf(close, 0.0f) * AVOID_LOOK_S;
            {
                // Đi thẳng: kích hoạt NGAY khi khe đo < gap (32 mm) hoặc khe dự đoán < AVOID_GAP_MM (15 mm).
                // Pha vào / ra cung: kích hoạt NGAY khi khe đo < gap (28 mm) hoặc khe dự đoán < gap (vì cp <= c).
                const float def = straight ? fmaxf(gap - c, AVOID_GAP_MM - cp) : fmaxf(gap - c, gap - cp);
                if (def > 0.0f) {
                    const float a = AVOID_KP_DPS_PER_MM * kg * def;
                    w += (s == 0U) ? -a : a;                // Vách trái: quay phải
                    if (cp < wall_avoid_min_gap) wall_avoid_min_gap = cp;
                }
            }
        }
    }
    w = Clamp(w, fminf(AVOID_MAX_DPS * kg, MP->a_lat_mms2 / v * RAD2DEG));
    if (w != 0.0f) {
        avoid_active = 1U;
        wall_avoid_ticks++;
    }
    return w;
}
#if USE_SLIP_GUARD
// ===== CHỐNG TRƯỢT BÁNH (ngắt TIM9 mỗi 2 ms, xem USE_SLIP_GUARD / SLIP_* ở pid.h, 12/12/2026) =====
// Chỉ đặt slip_scale (ramp) và pid_i_freeze (PID_Compute); không ghi PWM, không đổi trạng thái HSM
static void Traj_Observer_Step_2ms(void)
{
    static float    g_lag = 0.0f, g_f = 0.0f, e_f = 0.0f;   // Gyro qua tầng trễ / đã lọc; encoder đã lọc (độ/s)
    static uint16_t hit = 0U, clean = 0U, settle = 0U;
    static uint8_t  active = 0U;
    const MotionMode m  = motion_mode;
    const float      vc = 0.5f * (speed_left_mms + speed_right_mms);
    const float      we = (speed_right_mms - speed_left_mms) / TRACK_WIDTH_MM * RAD2DEG;
    g_lag += (CONTROL_DT / (SLIP_ENC_LAG_S + CONTROL_DT)) * (heading_rate_f - g_lag);
    g_f   += (CONTROL_DT / (SLIP_TAU_S + CONTROL_DT)) * (g_lag - g_f);
    e_f   += (CONTROL_DT / (SLIP_TAU_S + CONTROL_DT)) * (we - e_f);
    if (m != MOTION_STRAIGHT) settle = 0U;
    else if (settle < SLIP_SETTLE_MS / 2) settle++;
    if ((settle < SLIP_SETTLE_MS / 2) || (fabsf(vc) < SLIP_V_MIN_MMS)) {
        hit = clean = 0U;
        active = 0U;
    } else {
        const uint8_t over = (uint8_t)(fabsf(e_f - g_f) > SLIP_DPS_MIN + SLIP_FRAC * fabsf(g_f));
        if (!active) {
            hit = over ? (uint16_t)(hit + 1U) : 0U;
            if (hit >= SLIP_HOLD_MS / 2) {
                active = 1U;
                clean  = 0U;
                slip_guard_events++;
            }
        } else {
            clean = over ? 0U : (uint16_t)(clean + 1U);
            if (clean >= SLIP_RELEASE_MS / 2) {
                active = 0U;
                hit    = 0U;
            }
        }
    }
    slip_scale   = active ? SLIP_ACCEL_SCALE : 1.0f;
    pid_i_freeze = active;
    if (active) slip_guard_ticks++;
}
#endif
// FrontFix (pid.h FRONT_FIX_*): gọi mỗi 2 ms trên đoạn thẳng vuông góc nối vào cung của run_queue[]. Trả lượng dời gốc
// đoạn (cộng vào move_start_mm như PostEdge; âm = xe đã đi xa hơn encoder tưởng), 0 = chưa / không sửa
static float FrontFix_Update(float traveled, float v_mms, float d_fl, float d_fr)
{
    float corr = 0.0f;
    const float r_odo    = move_target_mm - traveled;        // Còn lại tới đầu cung theo encoder
    const uint8_t tier2  = (uint8_t)(mp_sel == MPROF_RUN_MAX);
    const float ff_win   = (tier2 != 0U) ? MP_RUN2_FF_WIN_MM      : FRONT_FIX_WIN_MM;
    const float ff_gate  = (tier2 != 0U) ? MP_RUN2_FF_GATE_MM     : FRONT_FIX_GATE_MM;
    const float ff_mcorr = (tier2 != 0U) ? MP_RUN2_FF_MAX_CORR_MM : FRONT_FIX_MAX_CORR_MM;
    if ((ff_ref_mm <= 0.0f) || (ff_done != 0U)) {
        return 0.0f;
    }
    if ((r_odo <= ff_win) && (v_mms > FRONT_FIX_MIN_MMS) && (fabsf(d_fl - d_fr) <= FRONT_FIX_EYE_DIFF_MM) &&
        (fabsf(Robot_Heading() - heading_target) <= FRONT_FIX_HEAD_DEG)) {
        const float d_now = 0.5f * (d_fl + d_fr) - v_mms * FRONT_FIX_LAG_S;   // Bù trễ lọc IR (đang tiến lại gần)
        const float e     = r_odo - (d_now - ff_ref_mm);                      // > 0: xe gần tường hơn encoder tưởng (trễ)
        if (fabsf(e) <= ff_gate) {
            ff_sum += e;
            if (ff_n < 255U) ff_n++;
        }
    }
    if (r_odo <= FRONT_FIX_APPLY_MM) {
        ff_done = 1U;
        if (ff_n >= FRONT_FIX_MIN_N) {
            const float e_avg = ff_sum / (float)ff_n;
            if (fabsf(e_avg) <= ff_mcorr) {
                corr       = -FRONT_FIX_GAIN * e_avg;
                ff_last_mm = corr;
                ff_fix_n++;
            } else {
                ff_skip_n++;
            }
        } else {
            ff_skip_n++;
        }
    }
    return corr;
}
static void Motion_Update(void)
{
    // Xả từ từ góc sửa hệ hướng từ Wall_FrameUpdate (tránh nhảy bậc yaw_angle trong 1 chu kỳ 2 ms)
    Wall_FrameSlew();
    // Tốc độ quay đã lọc cho khâu D (lọc cả lúc không chạy -> bắt đầu đoạn nào cũng đã sẵn giá trị đúng).
    // Lọc để nhiễu rung gyro không làm vận tốc đặt 2 bánh nhảy mỗi 2ms (Ka của PID vận tốc nhân lên thành giật)
    heading_rate_f += (CONTROL_DT / (HEADING_D_TAU_S + CONTROL_DT)) * (yaw_scale * yaw_rate_dps - heading_rate_f);
    // 12/12/2026: mắt trước theo mm mũi - tường (bảng adc.c). front_mm = mắt gần tường hơn, front_appr = tốc độ tiến lại
    // gần tường đã lọc (mm/s, dương = d đang giảm), cho giảm tốc & căn tường. 14/12/2026: dừng khẩn trước tường yêu cầu
    // CẢ 2 mắt trước (d_fl và d_fr sau bù trễ WALL_STOP_LEAD_S) đều <= WALL_TARGET_MM -> tránh 1 mắt quẹt cột gây phanh giả.
    // ir_fl / ir_fr (thang IRFR) chỉ tính trong nhánh MOTION_HOLD (căn vuông góc) để tránh gọi powf() thừa mỗi 2 ms.
    static float front_prev = 0.0f, front_appr = 0.0f;
    static float front_prev_fl = 0.0f, front_appr_fl = 0.0f;
    static float front_prev_fr = 0.0f, front_appr_fr = 0.0f;
    const float d_fl = IR_FL_MM(), d_fr = IR_FR_MM();
    const float front_mm = fminf(d_fl, d_fr);
    const float k_fr = CONTROL_DT / (WALL_RATE_TAU_S + CONTROL_DT);
    front_appr    += k_fr * ((front_prev    - front_mm) / CONTROL_DT - front_appr);
    front_appr_fl += k_fr * ((front_prev_fl - d_fl)     / CONTROL_DT - front_appr_fl);
    front_appr_fr += k_fr * ((front_prev_fr - d_fr)     / CONTROL_DT - front_appr_fr);
    front_prev     = front_mm;
    front_prev_fl  = d_fl;
    front_prev_fr  = d_fr;
    // 16/12/2026: đoạn thẳng DỪNG (straight_chain_next == 0, vd cuối đích MODE 2 / ngõ cụt) khi đã vào tầm đo
    // tuyến tính (<= WALL_SLOW_MM = 140 mm) dùng quãng phanh đúng theo Ramp_Wheel: c_ref^2/(2*Ramp_Limit) + 4 ms trễ
    // (dùng ref_speed tức thời để không bị trễ cửa sổ vận tốc 10 ms khi đang hãm -> dừng sát WALL_TARGET_MM = 25.5 mm).
    const float v_ref_pos  = fmaxf(0.5f * (ref_speed_left + ref_speed_right), 0.0f);
    const float a_brk_stop = Ramp_Limit();
    const float vfl_p      = fmaxf(front_appr_fl, 0.0f);
    const float vfr_p      = fmaxf(front_appr_fr, 0.0f);
    const uint8_t stop_seg = (uint8_t)((motion_mode == MOTION_STRAIGHT) && (straight_chain_next == 0U));
    float lead_fl = vfl_p * WALL_STOP_LEAD_S;
    float lead_fr = vfr_p * WALL_STOP_LEAD_S;
    if ((stop_seg != 0U) && (a_brk_stop > 100.0f) && (d_fl <= WALL_SLOW_MM) && (d_fr <= WALL_SLOW_MM)) {
        const float q_lead = v_ref_pos * 0.004f + (v_ref_pos * v_ref_pos) / (2.0f * a_brk_stop);
        if (vfl_p > 50.0f) lead_fl = fmaxf(lead_fl, q_lead);
        if (vfr_p > 50.0f) lead_fr = fmaxf(lead_fr, q_lead);
    }
    const uint8_t front_both_stop = (uint8_t)(
        ((d_fl - lead_fl) <= WALL_TARGET_MM) &&
        ((d_fr - lead_fr) <= WALL_TARGET_MM));
    avoid_active = 0U;                                    // Wall_Avoid / Diag_PillarAvoid đặt lại nếu chu kỳ này đang né
    {
        // 12/12/2026: ước lượng lệch ngang (Motion_GetLateralMM). Vào đi thẳng: làm lại từ đầu; quay / cua / lùi: bỏ.
        // Đi thẳng vuông góc: cộng trôi ngang ds x sin(lệch hướng), số đo vách bên (Wall_CenterOffset) ghi đè
        static uint8_t lat_mode_prev = (uint8_t)MOTION_IDLE;
        const float dist_now = Robot_Distance();
        if ((uint8_t)motion_mode != lat_mode_prev) {
            if (motion_mode == MOTION_STRAIGHT) {
                lat_est_mm = 0.0f;
                lat_est_ok = 0U;
            } else if ((motion_mode == MOTION_TURN) || (motion_mode == MOTION_CURVE) || (motion_mode == MOTION_BACK)) {
                lat_est_ok = 0U;
            } else {
                /* Đứng / giữ: giữ nguyên */
            }
            lat_mode_prev = (uint8_t)motion_mode;
        } else if (motion_mode == MOTION_STRAIGHT) {
            const float ds = dist_now - lat_s_prev;
            if (straight_diag_mode != 0U) {
                lat_est_ok = 0U;
            } else if ((ds > 0.0f) && (ds < 20.0f)) {
                lat_est_mm += ds * sinf((Robot_Heading() - heading_target) * DEG2RAD);
            } else {
                /* Đứng / lùi: không cộng */
            }
        } else {
            /* Giữ nguyên */
        }
        lat_s_prev = dist_now;
    }
    if (motion_mode == MOTION_IDLE) {
        mo_settle_ticks = 0;
        Wall_CenterReset();
        Wall_AvoidReset();
        return;
    }
#if MOTION_HSM
    if ((!TEST_OVR_ACTIVE()) && mech_done) {         // Đã báo xong: đứng yên chờ bộ phân xử đổi trạng thái (<= 2 ms)
        target_speed_left = target_speed_right = 0.0f;
        return;
    }
#endif

    float head_err = heading_target - Robot_Heading();   // Dương: cần quay sang trái
    float v = 0.0f, w_dps = 0.0f;
    uint8_t arrived = 0;
    uint8_t q_chain_done = 0U;

    if (motion_mode == MOTION_HOLD) {
        // Bị xoay quá nửa vòng: quay về theo đường ngắn nhất. Dời đích đúng bội 360 độ (vẫn cùng hướng),
        // giữ hướng đích liên tục cho các lệnh Turn_Angle / Move_Straight sau
        while (head_err >  180.0f) { heading_target -= 360.0f; head_err -= 360.0f; }
        while (head_err < -180.0f) { heading_target += 360.0f; head_err += 360.0f; }
    }
    float err_stat = (motion_mode == MOTION_TURN) ? -motion_turn_dir * head_err : fabsf(head_err);
    if (err_stat > motion_max_err) motion_max_err = err_stat;
    // Lệch hướng quá motion_abort_deg -> hủy (sai YAW_SIGN / quay vượt): chỉ còn với quay tại chỗ và cua. ĐI THẲNG không
    // hủy theo lệch hướng nữa (25/10/2026, người dùng: xe báo lỗi lệch 30 độ sau khi quay liên tục); va chạm do
    // collision.c (MPU6500) phát hiện, kẹt bánh do giới hạn thời gian của đoạn
    if (motion_mode == MOTION_BACK) {                 // Lùi chạm tường sau: tự đặt vận tốc / PWM, tự kết thúc
        Back_Update(head_err);
        return;
    }
    if (motion_mode != MOTION_HOLD && motion_mode != MOTION_STRAIGHT && fabsf(head_err) > motion_abort_deg) {
        target_speed_left = target_speed_right = 0.0f;
        MFIN(MOTION_ABORT, 0U, MRES_ABORT);              // HSM: FAULT_MOTION_ABORT -> lỗi
        return;
    }
    if (motion_mode == MOTION_CURVE) {
        // Cua cong: tiếp cận -> cung -> ra (Curve_Update tự đặt hướng đích theo quãng đường)
        uint8_t r = Curve_Update(front_mm, front_both_stop, &v, &w_dps);
        if (r == 2) return;                       // Dừng vì tường trước
        if (r == 4) q_chain_done = 1U;            // Bản test nối chuỗi: ra cung mượt không phanh
        arrived = (r == 1);
        if (r == 3) head_err = heading_target - Robot_Heading();   // Cua nối xong: đi thẳng tiếp ngay chu kỳ này
    }
    if (motion_mode != MOTION_STRAIGHT) head_i_dps = 0.0f;   // Khâu I chỉ sống trong một lần đi thẳng
    // PD giữ hướng (theo hồ sơ tốc độ MP->heading_kp / heading_kd)
    float w_pd = MP->heading_kp * head_err - MP->heading_kd * heading_rate_f;
    st_wall_deg = 0.0f;
    if (motion_mode == MOTION_STRAIGHT) {
        float traveled  = Robot_Distance() - move_start_mm;
        const float v_meas_avg = 0.5f * (speed_left_mms + speed_right_mms);
#if MP_RUN2_FF_SLIP_ENABLE
        // 16/12/2026 (MODE 2 Tầng 2 MPROF_RUN_MAX): bù trượt tiền định khi gia tốc đặt vượt ngưỡng bám 3500 mm/s^2
        // (+ = wheelspin lúc đề-pa, encoder đếm dư -> tăng move_start_mm; - = skid lúc phanh, encoder đếm thiếu -> giảm move_start_mm)
        if ((mp_sel == MPROF_RUN_MAX) && (v_meas_avg > 100.0f)) {
            const float a_ref   = 0.5f * (a_prev_l + a_prev_r);
            const float ds_tick = v_meas_avg * CONTROL_DT;
            float d_slip = 0.0f;
            if (a_ref > MP_RUN2_SLIP_ACC_THR) {
                d_slip = MP_RUN2_SLIP_ACC_K * (a_ref - MP_RUN2_SLIP_ACC_THR) * ds_tick;
            } else if ((a_ref < -MP_RUN2_SLIP_BRK_THR) && (v_meas_avg > MP_RUN2_SLIP_BRK_VMIN)) {
                const float exc_brk = fminf(-a_ref - MP_RUN2_SLIP_BRK_THR, 1000.0f);
                d_slip = -MP_RUN2_SLIP_BRK_K * exc_brk * ds_tick;
            }
            if (d_slip != 0.0f) {
                const float next_slip = Clamp(ff_slip_seg_mm + d_slip, MP_RUN2_SLIP_SEG_MAX_MM);
                const float applied   = next_slip - ff_slip_seg_mm;
                if (applied != 0.0f) {
                    ff_slip_seg_mm        = next_slip;
                    move_start_mm        += applied;
                    q_next_origin_mm     += applied;
                    traveled             -= applied;
                    straight_diag_s_prev -= applied;
                    if (straight_diag_mode == 0U) {
                        SideWallHold_Shift(applied);
                    }
                }
            }
        }
#endif
        // Hiệu chỉnh vị trí dọc: vuông góc dùng cạnh mất tường (PostEdge_Update theo pha tâm ô), chéo 45 độ dùng đỉnh trụ góc (DiagPost_Update)
        if (straight_diag_mode != 0U) {
            const float ds_diag = traveled - straight_diag_s_prev;
            straight_diag_s_prev = traveled;
            if ((ds_diag > -10.0f) && (ds_diag < 20.0f)) {
                straight_diag_lat_mm += ds_diag * sinf((Robot_Heading() - heading_target) * DEG2RAD);
            }
            {
                const float dp_corr = DiagPost_Update(traveled, v_meas_avg);
                if (dp_corr != 0.0f) {
                    // Odometry: sai số ĐẦY ĐỦ dp_corr / dp_g; pha chéo thật = u - sai số + nửa bước (trụ ở pha 0)
                    ODO_ALONG_FIX_ISR(traveled - straight_diag_edge_off -
                                      dp_corr / ((mp_sel == MPROF_RUN_MAX) ? MP_RUN2_DP_GAIN : DIAG_POST_GAIN) +
                                      0.5f * DIAG_STEP_MM,
                                      heading_target, ODO_FIX_DIAG);
                    move_start_mm        += dp_corr;
                    q_next_origin_mm     += dp_corr;
                    traveled             -= dp_corr;
                    straight_diag_s_prev  = traveled;
                    ff_slip_seg_mm        = 0.0f;
                }
            }
        } else {
            // 11/12/2026: s < 0 = đang chạy từ tường sau về tâm ô bắt đầu (start_off_mm): hướng + vị trí vừa chuẩn theo
            // tường, không bắt cạnh cột (và không sửa hệ hướng, xem Wall_FrameUpdate bên dưới)
            if (PE_ACTIVE() && (move_target_mm >= 0.5f * CURVE_CELL_MM) && (traveled >= 0.0f)) {
                const float s_before = traveled + straight_pe_off_mm;
                const float pe_corr  = PostEdge_Update(s_before, v_meas_avg, 1U);
                if (pe_corr != 0.0f) {
                    move_start_mm    += pe_corr;
                    q_next_origin_mm += pe_corr;
                    traveled         -= pe_corr;
                    ff_slip_seg_mm    = 0.0f;
                    SideWallHold_Shift(pe_corr);
                    // Truyền pha đo THÔ (chưa nhân gain Kalman của PostEdge) cho odometry.c để không giảm biên độ 2 lần
                    ODO_ALONG_FIX_ISR(s_before - pe_raw_err_last, heading_target, ODO_FIX_ALONG);
                }
            }
            // Theo dõi vách bên ô k theo quãng (bộ giải đọc ở điểm đọc; 12/12/2026 cửa sổ 140 -> 105 mm, không còn cột đơn lẻ)
            SideWallHold_Update(traveled + straight_pe_off_mm);
            if (straight_chain_next != 0U) {
                // 13/12/2026: đoạn nối vào cung của run_queue[] -> sửa điểm bắt đầu cung theo tường trước (FrontFix)
                const float ff_corr = FrontFix_Update(traveled, v_meas_avg, d_fl, d_fr);
                if (ff_corr != 0.0f) {
                    move_start_mm    += ff_corr;
                    q_next_origin_mm += ff_corr;
                    traveled         -= ff_corr;
                    ff_slip_seg_mm    = 0.0f;
                    pe_p_mm2          = fminf(pe_p_mm2, POST_EDGE_P_FRONT_MM2);
                    SideWallHold_Shift(ff_corr);
                    ODO_ALONG_FIX_ISR(traveled + straight_pe_off_mm, heading_target, ODO_FIX_FRONT);   // Pha dọc vừa sửa (FrontFix)
                }
            }
        }
        float remaining = move_target_mm - traveled;
        if (straight_chain_next != 0U) {
            // Đoạn thẳng nối tiếp trong run_queue[]: tới đích thì phát EVT_PHASE_DONE ngay mà KHÔNG phanh về 0
            arrived = 0U;
#if MOTION_HSM
            if (!TEST_OVR_ACTIVE()) {
                if ((remaining <= 0.0f) && !straight_arrived_evt) {
                    straight_arrived_evt = 1;
                    MEVT(EVT_PHASE_DONE);
                }
            } else if (remaining <= 0.0f) {
                q_chain_done = 1U;
            }
#else
            if (remaining <= 0.0f) {
                q_chain_done = 1U;
            }
#endif
        } else {
            arrived = fabsf(remaining) < MOVE_TOL_MM;
#if MOTION_HSM
            if (!TEST_OVR_ACTIVE()) {
                if (straight_brake) {                         // ST_STRAIGHT_BRAKE "dừng ngay" (tường trước): tiến 0, giữ hướng
                    arrived = 1;                              // ... chỉ khi còn chạy; chậm rồi thì phanh hẳn (pid.h)
                    w_dps   = (fabsf(v_meas_avg) > STRAIGHT_BRAKE_HOLD_MMS)
                            ? Clamp(w_pd, HEADING_MAX_DPS) : 0.0f;
                } else if (straight_in_brake) {               // ST_STRAIGHT_BRAKE hãm tới đích: chốt "đã tới" có trễ (pid.h)
                    if (arrived) straight_hit = 1;
                    if (straight_hit) arrived = fabsf(remaining) < MOVE_RETRY_MM;
                } else if (arrived && !straight_arrived_evt) {// ST_STRAIGHT_CRUISE tới đích -> bộ phân xử sang BRAKE
                    straight_arrived_evt = 1;
                    MEVT(EVT_PHASE_DONE);
                }
            }
#endif
        }
        if (!arrived) {
            if (straight_chain_next != 0U) {
                const float ve = fmaxf(move_slow_v, 1.0f);
                v = fminf(move_speed_mms, sqrtf(ve * ve + 2.0f * MP->decel_mms2 * fmaxf(remaining, 0.0f)));
            } else {
                v = Stop_Profile(remaining, move_speed_mms);
                if (v > 0.0f && move_slow_v > 0.0f)           // Điểm hãm: tới đó đúng move_slow_v
                    v = fminf(v, sqrtf(move_slow_v * move_slow_v + 2.0f * MP->decel_mms2 * fmaxf(move_slow_mm - traveled, 0.0f)));
            }
            v = Clamp(v, Straight_SpeedCeiling());            // Đặt quá sức động cơ: chừa PWM để còn lái được
            if ((straight_diag_mode == 0U) && move_wall && v > 0.0f) {
                // Tường trước (chỉ khi chạy vuông góc; 14/12/2026: chỉ dừng khẩn khi CẢ 2 mắt trước <= ngưỡng)
                if (front_both_stop != 0U) {
                    target_speed_left = target_speed_right = 0.0f;
                    MFIN(MOTION_WALL, EVT_FRONT_WALL_STOP, MRES_FRONT_WALL);
                    return;
                }
                // 16/12/2026 (chỉ MODE 2 SPEED_RUN): đoạn nối cua run_queue[] không để Wall_SpeedLimit bóp tốc độ đầu cung
                // trước tường ô góc (chốt phanh khẩn front_both_stop vẫn hoạt động); MODE 1/3 & đoạn dừng giữ nguyên.
                if (!((straight_chain_next != 0U) && MPROF_IS_RUN(mp_sel))) {
                    v = fminf(v, Wall_SpeedLimit(front_mm));
                }
            }
            if (straight_diag_mode != 0U) {
                // Chạy thẳng chéo: tắt Wall_FrameUpdate, Wall_CenterOffset & Wall_Avoid; giữ giữa kênh chéo bằng phản hồi
                // dịch ngang song song (straight_diag_lat_mm). Diag_PillarAvoid dùng cả mắt bên + mắt trước IRFL/IRFR để
                // đẩy xe dịch ngang ra khỏi hàng trụ mà KHÔNG đổi heading_target và KHÔNG bơm xung góc trực tiếp.
                Wall_CenterReset();
                Wall_AvoidReset();
                if (v > 0.0f) {
                    Diag_PillarAvoid();
                    {
                        const float v_eff   = fmaxf(fabsf(v_meas_avg), 400.0f);
                        const float lat_deg = Clamp(-(DIAG_LAT_RATE_INV_S / v_eff) * RAD2DEG * straight_diag_lat_mm, DIAG_LAT_MAX_DEG);
                        st_wall_deg += lat_deg;
                        w_pd += MP->heading_kp * lat_deg;
                    }
                }
                w_pd += Straight_HeadI(head_err + st_wall_deg, v);
                w_dps = Clamp(w_pd, HEADING_MAX_DPS);
            } else {
                // Hệ hướng gyro theo vách bên (pid.h WALL_FRAME_*): chỉ sửa yaw_angle, không vào lệnh lái chu kỳ này.
                // s < 0 (vừa rời tường sau, 11/12/2026): hướng vừa đặt theo tường, bỏ qua (Wall_FrameUpdate tự làm lại
                // cửa sổ khi quãng nhảy > 10 mm)
                if (traveled >= 0.0f) {
                    Wall_FrameUpdate(v_meas_avg, front_mm);
                }
                // Cân giữa ô theo tường bên (khóa nhanh 12 mm ngoài cửa sổ cột + phẳng <= 5 mm; dự phòng theo đỉnh cột khi mở)
                if (wall_center && v > 0.0f) {
                    const float s_grid = traveled + straight_pe_off_mm;
                    float c_deg = Wall_CenterOffset(v, front_mm, s_grid, (uint8_t)(traveled >= 0.0f));
#if POST_CENTER_ENABLE
                    if ((wc_active == 0U) && (traveled >= 0.0f)) {
                        c_deg = PostCenter_Update(v, front_mm, s_grid);
                    }
#endif
                    st_wall_deg += c_deg;
                    w_pd += MP->heading_kp * c_deg;
                } else {
                    Wall_CenterReset();
                }
                // Né tường tức thời theo mắt bên: tính TRƯỚC Straight_HeadI để avoid_active kịp đóng băng khâu I ngay chu kỳ này;
                // kích hoạt từ khe 32 mm và triệt tiêu PD ngược chiều khi sát vách
                {
                    float w_av = 0.0f;
                    if (move_wall && v > 0.0f) {
                        w_av = Wall_Avoid(v_meas_avg, head_err, 1U);
                    } else {
                        Wall_AvoidReset();
                    }
                    w_pd += Straight_HeadI(head_err + st_wall_deg, v);
                    w_dps = Wall_AvoidMix(Clamp(w_pd, HEADING_MAX_DPS), w_av);
                }
            }
            if (v >= 200.0f) {
                w_dps = Clamp(w_dps, MP->a_lat_mms2 / v * RAD2DEG);
            }
        }
    } else if (motion_mode == MOTION_CURVE) {
        // v, w đã tính ở trên (Curve_Update). Trong đoạn cung: reset av_seen/av_rate để thoát cung bắt sạch từ đầu.
        // Ngoài đoạn cung (vào / ra cua): né tức thời theo mắt bên (khe 28 mm) và triệt tiêu PD ngược chiều nếu sát vách.
        if (cv_phase != CV_ARC && v > 0.0f) {
            w_dps = Wall_AvoidMix(w_dps, Wall_Avoid(0.5f * (speed_left_mms + speed_right_mms), heading_target - Robot_Heading(), 0U));
            if (v >= 200.0f) {
                w_dps = Clamp(w_dps, MP->a_lat_mms2 / v * RAD2DEG);
            }
        } else {
            Wall_AvoidReset();
        }
    } else if (motion_mode == MOTION_HOLD) {
        // Đứng giữ hướng + tường trước (Hold_Update). Không bao giờ xong: giữ tới lệnh chuyển động khác
        const float ir_fl = IR_FL_Filt(), ir_fr = IR_FR_Filt();
        Wall_AvoidReset();
        arrived = 0;
        Hold_Update(head_err, w_pd, ir_fl, ir_fr, d_fl, d_fr, front_appr, &v, &w_dps);
#if MOTION_HSM
        if (ws_force && (ws == WS_DONE || ws == WS_FAIL)) {     // ST_ALIGN_FRONT_WALL: căn xong / không căn được
            const uint8_t ok = (uint8_t)(ws == WS_DONE);
            if (!ok) heading_target = wa_href;                  // Lệnh sau vẫn tính theo hướng cũ
            v = w_dps = 0.0f;
            MFIN(ok ? MOTION_WALL : MOTION_WALL_FAIL, EVT_MOTION_DONE, ok ? MRES_DONE : MRES_FAILED);
        }
#endif
    } else {
        // Quay tại chỗ: chốt "tới đích" có trễ (TURN_TOL_DEG vào / TURN_RETRY_DEG ra) -> chốt rồi thì vận tốc đặt đúng 0
        // (PID phanh hẳn), không ra lệnh quay ngược cho mỗi lần vọt qua đích vài phần độ (lắc mãi, 11/12/2026)
        const float a_err = fabsf(head_err);
        Wall_AvoidReset();
        if (a_err < TURN_TOL_DEG) turn_arrived = 1;
        else if (a_err > TURN_RETRY_DEG) turn_arrived = 0;
        arrived = turn_arrived;
        if (!arrived) w_dps = Motion_Profile(head_err, turn_speed_dps, TURN_DECEL_DPS2);
    }

    // Quay trái (w > 0): bánh phải nhanh hơn bánh trái. Tới đích thì đặt đúng 0 -> PID phanh hẳn
    // Đi thẳng không giới hạn MAX_SPEED_MMS (trần theo sức động cơ đã áp ở trên)
    float dv = w_dps * DEG2RAD * TRACK_WIDTH_MM * 0.5f;
    if (motion_mode == MOTION_STRAIGHT || motion_mode == MOTION_CURVE) {
        target_speed_left  = v - dv;
        target_speed_right = v + dv;
    } else {
        target_speed_left  = Clamp(v - dv, MAX_SPEED_MMS);
        target_speed_right = Clamp(v + dv, MAX_SPEED_MMS);
    }

    if (q_chain_done != 0U) {
        // Bản test nối chuỗi (Curve7_Single_Test / Diag_Zigzag_Test): bàn giao ngay cho đoạn kế ở đúng vận tốc hiện tại
        motion_result = MOTION_OK;
        motion_mode   = MOTION_IDLE;
        return;
    }

    // Xong: đã tới đích và 2 bánh đứng yên liên tục MOTION_SETTLE_MS (dừng mà trôi quá đích thì sửa tiếp)
    if (arrived && fabsf(speed_left_mms) < MOTION_STOP_MMS && fabsf(speed_right_mms) < MOTION_STOP_MMS) {
        if (++mo_settle_ticks >= MOTION_SETTLE_MS / 2) {
            const uint8_t blk = (uint8_t)(motion_mode == MOTION_CURVE && cv_blocked);
            MFIN(blk ? MOTION_CURVE_BLOCKED : MOTION_OK, EVT_MOTION_DONE, blk ? MRES_CURVE_BLOCKED : MRES_DONE);
        }
    } else {
        mo_settle_ticks = 0;
    }
}
// Lấy vị trí + hướng hiện tại làm gốc. Gọi lúc xe đứng yên, trước một chuỗi Move_Straight / Turn_Angle.
// Chỉnh lại offset gyro Z trước (0.5s): offset sai (vd hiệu chỉnh lúc bật nguồn bị xoay nhẹ) thì PID giữ
// hướng sẽ giữ đúng cái hướng SAI đó -> xe quay đều suốt đoạn đường (đã gặp: lệch 2.68 độ/s -> quay ~12 độ/m)
void Motion_Begin(void)
{
    Motor_SetSpeed(0.0f, 0.0f);
    MPU6500_ZeroGyroZ();                  // Bánh quay / bị chạm thì giữ offset cũ
    Motion_SetOrigin();
}
// Như Motion_Begin nhưng KHÔNG đo lại gyro (không chặn). Mode Manager đo lại gyro trước bằng MPU6500_ZeroGyroZ_Start/Poll
void Motion_SetOrigin(void)
{
    Motor_SetSpeed(0.0f, 0.0f);
    heading_target = Robot_Heading();
    heading_grid_ref = heading_target;
    odo_x_mm = 0.0f;
    odo_y_mm = 0.0f;
    heading_set = 1;
}
// XE BỊ NHẤC (gọi trong ngắt IMU, mpu6500.c): hủy chuyển động đang chạy, tắt PID, phanh 2 bánh ngay.
// Hàm đang chờ (Move_Straight, Turn_Angle...) trả về 0, kết quả "xe bi nhac len"
void Motion_OnLifted(void)
{
    if (motion_mode != MOTION_IDLE) motion_result = MOTION_LIFTED;
    Motor_Stop();
}
// XE VỪA ĐẶT XUỐNG (gọi trong ngắt IMU, yaw đã về 0): hướng + vị trí lúc đặt xuống làm gốc
void Motion_OnPlaced(void)
{
    heading_target = Robot_Heading();
    heading_set    = 1;
    odo_x_mm       = 0.0f;
    odo_y_mm       = 0.0f;
}
// Bắt đầu 1 đoạn (không chờ). 0: động cơ bị khóa / IMU chưa sẵn sàng / xe đang bị nhấc
static uint8_t Motion_Start(MotionMode mode)
{
    if (!motor_hw_ok || !imu_ready) {
        motion_result = MOTION_NOT_READY;
        return 0;
    }
    if (robot_lifted) {
        motion_result = MOTION_LIFTED;
        return 0;
    }
    motion_max_err   = 0.0f;
    hold_active      = 0;
    turn_arrived     = 0;
    if (mode == MOTION_HOLD) Wall_Reset();
    motion_result    = MOTION_RUNNING;
    motion_mode      = mode;              // Ghi cuối cùng: các thông số đã sẵn sàng khi ngắt đọc
    return 1;
}
// Chờ ngắt TIM9 báo xong (luồng chính)
static uint8_t Motion_Wait(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (motion_mode != MOTION_IDLE) {
        if (HAL_GetTick() - t0 > timeout_ms) {
            Motor_SetSpeed(0.0f, 0.0f);       // Hủy, giảm tốc rồi dừng
            motion_result = MOTION_TIMEOUT;
            break;
        }
    }
    if (motion_result == MOTION_ABORT) Motor_Stop();   // Lệch hướng bất thường: phanh ngay
    return motion_result == MOTION_OK;
}
// Chuẩn bị đoạn đi thẳng, trả về thời gian tối đa: MOTION_TIMEOUT_MS + 2 lần thời gian chạy hết đoạn
// ở tốc độ tối đa (đoạn dài không bị cắt)
static uint32_t Straight_Prepare(float dist_mm, float speed_mms)
{
    if (!heading_set) Motion_Begin();
    Motor_SetSpeed(0.0f, 0.0f);           // Bật PID vận tốc (vòng ngoài sẽ đặt vận tốc)
    move_start_mm    = Robot_Distance();
    move_target_mm   = dist_mm;
    move_speed_mms   = speed_mms;
    straight_vlim    = speed_mms;
    straight_vpeak   = 0.0f;
    move_slow_v      = 0.0f;                           // Không có điểm hãm (Move_Straight_SetSlowPoint đặt)
    move_wall        = wall_guard && dist_mm > 0.0f;   // Chỉ có mắt trước: lùi thì không xét tường
    motion_abort_deg = MOTION_ABORT_DEG;
    straight_diag_mode  = 0U;
    straight_pe_off_mm  = 0.0f;
    straight_diag_lat_mm = 0.0f;
    straight_diag_s_prev = 0.0f;
    straight_chain_next = 0U;
    q_chain_active      = 0U;
    cv_ref_why          = 0U;
    ff_slip_seg_mm      = 0.0f;
    PostEdge_Reset();
    // Thời gian tính theo tốc độ <= STRAIGHT_VLIM_MIN_MMS: đặt quá sức động cơ thì xe chạy chậm hơn số đặt, không bị
    // cắt ngang
    return MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * fabsf(dist_mm) / fminf(speed_mms, STRAIGHT_VLIM_MIN_MMS));
}
uint8_t Move_Straight(float dist_mm, float speed_mms)
{
    speed_mms = fabsf(speed_mms);                 // Không giới hạn tốc độ (chỉ sức động cơ, Straight_SpeedCeiling)
    if (speed_mms < 1.0f || fabsf(dist_mm) < MOVE_TOL_MM) {
        // Tốc độ 0 hoặc quãng đường 0: ĐỨNG GIỮ HƯỚNG + tường trước (lùi khi gần hơn WALL_STOP_MM, tự căn vuông góc,
        // đặt lại MPU), chạy nền trong ngắt, không chờ. Đang giữ rồi thì để yên -> gọi lặp trong while(1) được
        if (motion_mode == MOTION_HOLD) return 1;
        if (!heading_set) Motion_Begin();
        Motor_SetSpeed(0.0f, 0.0f);
        return Motion_Start(MOTION_HOLD);
    }
    uint32_t timeout_ms = Straight_Prepare(dist_mm, speed_mms);
    if (!Motion_Start(MOTION_STRAIGHT)) return 0;
    uint8_t ok = Motion_Wait(timeout_ms);
    // Bị tường trước chặn giữa đường, hoặc đi đủ quãng đường mà trước mặt có tường (cả 2 mắt <= WALL_PRESENT_MM):
    // tiến / lùi tới WALL_TARGET_MM, căn vuông góc, đặt lại hướng MPU
    uint8_t wall_ahead = ok && move_wall && fmaxf(IR_FL_MM(), IR_FR_MM()) <= WALL_PRESENT_MM;
    if (motion_result != MOTION_WALL && !wall_ahead) return ok;
    // Giữ |lệch hướng| lớn nhất của đoạn đi thẳng cho báo cáo
    float max_err = motion_max_err;
    ok = Wall_Align();
    motion_max_err = max_err;
    return ok ? 2 : 0;
}
uint8_t Turn_Angle(float deg)
{
    if (!heading_set) Motion_Begin();
    if (!Turn_Angle_Begin(deg)) return 0;
    return Motion_Wait(MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * fabsf(deg) / turn_speed_dps));
}
// Quay KHÔNG CHẶN: bắt đầu rồi trả về ngay, theo dõi bằng Motion_Status() (RUNNING -> DONE / FAIL), người gọi tự
// giới hạn thời gian. 0: không quay được (động cơ khóa / IMU chưa sẵn sàng / bị nhấc), hướng đích giữ nguyên
uint8_t Turn_Angle_Begin(float deg)
{
    if (!heading_set) Motion_SetOrigin();
    Motor_SetSpeed(0.0f, 0.0f);
    heading_target  += deg;
    motion_turn_dir  = (deg >= 0.0f) ? 1.0f : -1.0f;
    motion_abort_deg = fabsf(deg) + MOTION_ABORT_DEG;   // Quay ngược chiều quá MOTION_ABORT_DEG -> sai dấu gyro
    if (!Motion_Start(MOTION_TURN)) {
        heading_target -= deg;
        return 0;
    }
    return 1;
}
uint8_t Turn_Left(float deg)
{
    if (fabsf(deg - 90.0f) < 1.0f) {
        if (!Smooth_Turn_Left_90()) return 0;
        return Motion_Wait(MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * (2.0f * CURVE_CELL_MM) / CURVE_V_MAX_MMS));
    }
    return Turn_Angle(deg);
}

uint8_t Turn_Right(float deg)
{
    if (fabsf(deg - 90.0f) < 1.0f) {
        if (!Smooth_Turn_Right_90()) return 0;
        return Motion_Wait(MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * (2.0f * CURVE_CELL_MM) / CURVE_V_MAX_MMS));
    }
    return Turn_Angle(-deg);
}

// ===== CUA CONG 90 ĐỘ: bắt đầu (không chờ), xem pid.h =====
uint8_t Smooth_Turn_Begin(int8_t dir, float approach_mm, float exit_mm, float v_turn_mms, float v_max_mms)
{
    float vt;
    Curve_Params();
    if (dir == 0 || approach_mm < cv_D_auto + 1.0f || exit_mm < cv_D_auto) return 0;   // Không đủ chỗ cho cung
    vt = cv_vt_auto;
    if (v_turn_mms > 0.0f) vt = fminf(vt, v_turn_mms);
    if (!heading_set) Motion_SetOrigin();
    Motor_SetSpeed(0.0f, 0.0f);                   // Bật PID vận tốc, hủy lệnh đang chạy
    Curve_Setup(dir, Robot_Distance(), approach_mm, exit_mm, vt, fabsf(v_max_mms), 0U);
    move_start_mm    = cv_start;                  // Move_Straight_Traveled tính từ lúc bắt đầu cua
    move_speed_mms   = cv_v_max;                  // Wall_SpeedLimit ở pha ra
    motion_abort_deg = MOTION_ABORT_DEG;
    PostEdge_Reset();
    return Motion_Start(MOTION_CURVE);
}
uint8_t Smooth_Turn_Left_90(void)
{
    return Smooth_Turn_Begin(1, CURVE_CELL_MM, CURVE_CELL_MM, 0.0f, CURVE_V_MAX_MMS);
}
uint8_t Smooth_Turn_Right_90(void)
{
    return Smooth_Turn_Begin(-1, CURVE_CELL_MM, CURVE_CELL_MM, 0.0f, CURVE_V_MAX_MMS);
}
// ===== CUA CONG NỐI TIẾP TỪ ĐOẠN THẲNG ĐANG CHẠY (không dừng, xem pid.h) =====
// Đổi chế độ ngay trong lúc ngắt bị tắt: cùng gốc quãng đường (giữ nguyên lịch sử PostEdge từ đoạn thẳng!),
// bắt mềm tới CURVE_CHAIN_MIN_MM (-6 mm) để không bị từ chối khi lỡ trôi nhẹ qua đầu cung
uint8_t Move_Straight_ChainTurn(int8_t dir, float corner_mm, float exit_mm)
{
    uint8_t ok = 0;
    Curve_Params();
    if (dir == 0 || exit_mm < cv_D_auto) return 0;
    __disable_irq();
    if (motion_mode == MOTION_STRAIGHT && move_target_mm > 0.0f) {
        const float s          = Robot_Distance() - move_start_mm;
        const float v          = 0.5f * (ref_speed_left + ref_speed_right);
        const float vt         = fminf(cv_vt_auto, move_speed_mms);        // Giữa cung
        const float ve         = Curve_EntrySpeed(vt, move_speed_mms, 0U); // Đầu cung
        const float room       = corner_mm - cv_D_auto - s;               // Còn bao nhiêu mm tới đầu cung (âm nhẹ = bắt mềm)
        const float brake_room = fmaxf(room, 0.0f);
        if (room >= CURVE_CHAIN_MIN_MM &&
            v <= sqrtf(ve * ve + 2.0f * MP->decel_mms2 * brake_room) + CURVE_CHAIN_V_TOL_MMS) {
            Curve_Setup(dir, move_start_mm, corner_mm, exit_mm, vt, move_speed_mms, 0U);
            cv_s_prev  = s;
            cv_v_app   = fminf(fmaxf(v, ve), cv_v_max);              // Không tăng tốc rồi hãm lại trước cung
            cv_v_cap   = cv_v_app;                                   // Phía rẽ có tường: hãm từ tốc độ đang chạy
            cv_exit_mm = exit_mm;
            cv_chain   = 1;
            motion_mode = MOTION_CURVE;
            ok = 1;
        }
    }
    __enable_irq();
    return ok;
}
uint8_t Motion_CurveExits(void)
{
    return cv_exits;
}
float Smooth_Turn_Speed(void)
{
    Curve_Params();
    return cv_vprof[0];                           // Vận tốc vào cua (đầu cung) của hồ sơ đang chọn
}
float Smooth_Turn_SpeedOf(uint8_t p)
{
    Curve_Params();
    return (p < MPROF_N) ? cv_vprof_tab[p][0] : 0.0f;
}
float Smooth_Turn_MidSpeedOf(uint8_t p)
{
    Curve_Params();
    return (p < MPROF_N) ? cv_vt_tab[p] : 0.0f;
}
float Smooth_Turn_WideSpeed(void)
{
    Curve_Params();
    return cv_vprof_wide[0];
}
float Curve_WideD(void)
{
    Curve_Params();
    return cv_D_wide;
}
float Curve_NormalD(void)
{
    Curve_Params();
    return cv_D_auto;
}
// Hồ sơ tốc độ (pid.h MPROF_*). Đổi khi xe đứng yên: tự nạp bộ PID vận tốc riêng & bảng 7+1 cung cho MPROF_RUN / MPROF_RUN_MAX
void Motion_SetProfile(uint8_t p)
{
    if (p >= MPROF_N) return;
    if (MPROF_IS_RUN(p)) {
        Curve_Params();
        Curve_BuildRunTabs(p);
    }
    const SpeedPidGain *gl = MPROF_IS_RUN(p) ? &pid_gain_run_l : &pid_gain_search_l;
    const SpeedPidGain *gr = MPROF_IS_RUN(p) ? &pid_gain_run_r : &pid_gain_search_r;
    __disable_irq();
    mp_sel = p;
    pid_speed_left.Kf  = gl->Kf;  pid_speed_left.Ka  = gl->Ka;
    pid_speed_left.Kp  = gl->Kp;  pid_speed_left.Ki  = gl->Ki;
    pid_speed_right.Kf = gr->Kf;  pid_speed_right.Ka = gr->Ka;
    pid_speed_right.Kp = gr->Kp;  pid_speed_right.Ki = gr->Ki;
    __enable_irq();
}
uint8_t Motion_GetProfile(void)
{
    return mp_sel;
}
const MotionProfile *Motion_ProfileOf(uint8_t p)
{
    return &mprof[(p < MPROF_N) ? p : MPROF_BASE];
}

// ===== ĐI THẲNG KHÔNG CHỜ (solving_maze.c: chạy liên tục nhiều ô, kéo dài / rút ngắn đoạn đang chạy) =====
// Cùng chế độ MOTION_STRAIGHT với Move_Straight (PD giữ hướng gyro, hãm theo quãng còn lại, dừng trước tường, tránh
// tường bên) nhưng trả về ngay. Luồng chính đọc quãng đã đi, đổi đích bất cứ lúc nào: ngắt TIM9 tính lại vận tốc theo
// quãng còn lại mỗi 2ms -> kéo dài thì xe chạy tiếp không giảm tốc, rút ngắn thì xe hãm vừa kịp dừng ở đích mới.
// Không tự căn tường khi xong (Move_Straight có), không giới hạn thời gian (người gọi tự kiểm tra)
uint8_t Move_Straight_Begin(float dist_mm, float speed_mms)
{
    speed_mms = fabsf(speed_mms);                 // Không giới hạn tốc độ, như Move_Straight
    if (speed_mms < 1.0f) return 0;
    (void)Straight_Prepare(dist_mm, speed_mms);
    return Motion_Start(MOTION_STRAIGHT);
}
// Đổi quãng đường đích (tính từ lúc Move_Straight_Begin) khi đang chạy. Ghi 1 float 32-bit: nguyên tử với ngắt
void Move_Straight_SetTarget(float dist_mm)
{
    move_target_mm = dist_mm;
}
// Điểm hãm của đoạn đang chạy (xem pid.h). 2 số ghi cùng lúc: tắt ngắt để ngắt không đọc 1 cặp lẫn cũ / mới
void Move_Straight_SetSlowPoint(float dist_mm, float v_mms)
{
    __disable_irq();
    move_slow_mm = dist_mm;
    move_slow_v  = (v_mms > 0.0f) ? v_mms : 0.0f;
    __enable_irq();
}
// Quãng đường tâm xe đã đi từ lúc Move_Straight_Begin (mm). Tắt ngắt để 2 bánh cùng 1 chu kỳ
float Move_Straight_Traveled(void)
{
    __disable_irq();
    float d = Robot_Distance() - move_start_mm;
    __enable_irq();
    return d;
}
// Trạng thái đoạn chuyển động gần nhất (MOTION_STATUS_*, pid.h)
uint8_t Motion_Status(void)
{
    if (motion_mode != MOTION_IDLE) return MOTION_STATUS_RUNNING;
    switch (motion_result) {
    case MOTION_OK:            return MOTION_STATUS_DONE;
    case MOTION_WALL:          return MOTION_STATUS_WALL;
    case MOTION_CURVE_BLOCKED: return MOTION_STATUS_CURVE_BLOCKED; // <-- THÊM DÒNG NÀY
    default:                   return MOTION_STATUS_FAIL;
    }
}
// ===== LÙI CHẠM TƯỜNG SAU: phần luồng chính (Back_Align, xem pid.h) =====
typedef enum { BP_IDLE, BP_BACK, BP_ZERO, BP_FWD, BP_RETURN } BackPollState;
static BackPollState bp_state = BP_IDLE;
static uint32_t bp_t0 = 0U;                             // Lúc Back_Align_Begin (giới hạn BACK_ALIGN_TIMEOUT_MS)
static BackAlignInfo ba_info;
const BackAlignInfo *Back_Align_Info(void) { return &ba_info; }
uint8_t Back_Align_Begin(void)
{
    if (!heading_set) Motion_SetOrigin();
    Motor_SetSpeed(0.0f, 0.0f);
    memset(&ba_info, 0, sizeof(ba_info));
    __disable_irq();
    ba_href     = heading_target;
    ba_start_mm = Robot_Distance();
    ba_phase    = BA_APPROACH;
    ba_ticks    = 0U;
    ba_pos_l    = enc_pos_left;
    ba_pos_r    = enc_pos_right;
    ba_l0       = enc_pos_left;
    ba_r0       = enc_pos_right;
    ba_idle_l   = ba_idle_r = 0U;
    ba_side     = 0U;
    ba_armed    = ba_false = 0U;
    ba_arm_ticks = 0U;
    ba_pivot_ticks = 0U;
    ba_pivot_enc   = 0.0f;
    ba_pivot_pwm   = 0.0f;
    __enable_irq();
    if (!Motion_Start(MOTION_BACK)) {
        bp_state = BP_IDLE;
        ba_info.result = BACK_ALIGN_FAILED;
        return 0;
    }
    bp_state = BP_BACK;
    bp_t0 = HAL_GetTick();
    return 1;
}
static uint8_t Back_Done(uint8_t res)
{
    bp_state = BP_IDLE;
    ba_info.result = res;
    if (!robot_lifted) Motor_SetSpeed(0.0f, 0.0f);       // PID bật, vận tốc 0: phanh đứng yên
    return res;
}
static uint8_t Back_Forward(void)                        // Áp tường xong: chạy tới tâm ô
{
    if (robot_lifted || !Move_Straight_Begin(BACK_FWD_MM, BACK_FWD_MMS)) return Back_Done(BACK_ALIGN_FAILED);
    bp_state = BP_FWD;
    return BACK_ALIGN_BUSY;
}
uint8_t Back_Align_Poll(void)
{
    if ((bp_state != BP_IDLE) && (HAL_GetTick() - bp_t0 > BACK_ALIGN_TIMEOUT_MS)) {   // Kẹt ở bước nào đó
        Motor_Stop();
        bp_state = BP_IDLE;
        ba_info.result = BACK_ALIGN_FAILED;
        return BACK_ALIGN_FAILED;
    }
    switch (bp_state) {
    case BP_BACK:
        if (motion_mode != MOTION_IDLE) return BACK_ALIGN_BUSY;
        if (motion_result == MOTION_OK) {
            ba_info.contact      = 1U;
            ba_info.first_side   = ba_side;
            ba_info.false_contacts = ba_false;
            ba_info.contact_mm   = ba_contact_mm;
            ba_info.pos_err_mm   = ba_contact_mm - BACK_FWD_MM;
            ba_info.push_rot_deg = ba_h_end - ba_h_contact;
            ba_info.gyro_err_deg = ba_h_end - ba_href - BACK_HEADING_OFFSET_DEG;
            ba_info.push_ms      = (float)ba_pivot_ticks * CONTROL_DT * 1000.0f;   // Thời gian ép 2 bánh
            ba_info.pivot_ms     = ba_info.push_ms;
            ba_info.pivot_enc_deg = ba_pivot_enc;
            ba_info.pivot_pwm    = ba_pivot_pwm;
            ba_info.bias_old_dps = ba_info.bias_new_dps = gyro_z_offset / 16.4f;
            if ((fabsf(ba_info.push_rot_deg) <= BACK_MAX_ROT_DEG) && (fabsf(ba_info.gyro_err_deg) <= BACK_MAX_ROT_DEG)) {
                __disable_irq();                          // yaw_angle ghi trong ngắt I2C: tắt ngắt khi đặt
                yaw_angle      = (ba_href + BACK_HEADING_OFFSET_DEG) / yaw_scale;
                heading_target = ba_href;
                __enable_irq();
                ba_info.snapped = 1U;
            }
            if (BACK_REZERO_GYRO) {
                MPU6500_ZeroGyroZ_Start();                // Đang áp tường, phanh: đứng yên tuyệt đối
                bp_state = BP_ZERO;
                return BACK_ALIGN_BUSY;
            }
            return Back_Forward();
        }
        if (motion_result == MOTION_WALL_FAIL) {          // Chạm 1 góc nhưng xoay không áp phẳng được / chạm giả mãi
            ba_info.contact      = 1U;
            ba_info.false_contacts = ba_false;
            ba_info.first_side   = ba_side;
            ba_info.contact_mm   = ba_contact_mm;
            ba_info.push_rot_deg = Robot_Heading() - ba_h_contact;
            ba_info.pivot_ms     = (float)ba_push_ticks * CONTROL_DT * 1000.0f;
            ba_info.pivot_pwm    = ba_pivot_pwm;
            return Back_Done(BACK_ALIGN_FAILED);
        }
        if (motion_result == MOTION_NO_WALL) {            // Không có tường: chạy về chỗ cũ
            const float back = ba_start_mm - Robot_Distance();
            ba_info.contact_mm = back;
            if (!robot_lifted && (back > MOVE_TOL_MM) && Move_Straight_Begin(back, BACK_FWD_MMS)) {
                bp_state = BP_RETURN;
                return BACK_ALIGN_BUSY;
            }
        }
        return Back_Done(BACK_ALIGN_FAILED);
    case BP_ZERO: {
        const uint8_t z = MPU6500_ZeroGyroZ_Poll();
        if (z == GYRO_ZERO_RUNNING) return BACK_ALIGN_BUSY;
        ba_info.zero_ok = (uint8_t)(z == (uint8_t)HAL_OK);
        ba_info.bias_new_dps = gyro_z_offset / 16.4f;
        return Back_Forward();
    }
    case BP_FWD:
    case BP_RETURN: {
        const uint8_t s = Motion_Status();
        const uint8_t fwd = (uint8_t)(bp_state == BP_FWD);
        if (s == MOTION_STATUS_RUNNING) return BACK_ALIGN_BUSY;
        return Back_Done((fwd && ((s == MOTION_STATUS_DONE) || (s == MOTION_STATUS_WALL))) ? BACK_ALIGN_OK : BACK_ALIGN_FAILED);
    }
    case BP_IDLE:
    default:
        return (ba_info.result != 0U) ? ba_info.result : BACK_ALIGN_FAILED;
    }
}
void Back_Align_Abort(void)
{
    if (bp_state == BP_IDLE) return;
    Motor_Stop();
    bp_state = BP_IDLE;
    ba_info.result = BACK_ALIGN_FAILED;
}
uint8_t Back_Align(void)
{
    uint8_t r;
    if (!Back_Align_Begin()) return 0;
    while ((r = Back_Align_Poll()) == BACK_ALIGN_BUSY) { }
    return (uint8_t)(r == BACK_ALIGN_OK);
}
// ===== TỰ CĂN THEO TƯỜNG TRƯỚC, CHỜ XONG (Wall_Align, xem pid.h) =====
// Dùng đúng chế độ đứng giữ hướng (MOTION_HOLD, căn tường chạy trong ngắt - Hold_Update), chờ tới khi căn xong
// (WS_DONE) / không căn được (WS_FAIL), rồi thôi giữ, phanh đứng yên như các lệnh chặn khác
uint8_t Wall_Align(void)
{
    uint8_t r;
    if (!heading_set) Motion_Begin();
    if (!Wall_Align_Begin()) return 0;
    while ((r = Wall_Align_Poll()) == WALL_ALIGN_BUSY) {
    }
    return r == WALL_ALIGN_OK;
}
// Bản KHÔNG CHẶN (giải mê cung): Begin rồi gọi Poll mỗi vòng lặp tới khi khác WALL_ALIGN_BUSY.
// Poll trả kết quả đúng 1 lần (lần đó thôi giữ, phanh đứng yên); gọi tiếp sau đó trả WALL_ALIGN_FAILED
static uint32_t wa_t0;
static uint8_t  wa_active = 0;
uint8_t Wall_Align_Begin(void)
{
    if (!heading_set) Motion_SetOrigin();
    wa_href = heading_target;
    Motor_SetSpeed(0.0f, 0.0f);
    ws_force = 1;                                 // Không thấy tường -> WS_FAIL ngay (không chờ mãi)
    if (!Motion_Start(MOTION_HOLD)) {
        ws_force = 0;
        return 0;
    }
    wa_t0     = HAL_GetTick();
    wa_active = 1;
    return 1;
}
uint8_t Wall_Align_Poll(void)
{
    if (!wa_active) return WALL_ALIGN_FAILED;
    if (motion_mode == MOTION_HOLD && ws != WS_DONE && ws != WS_FAIL && HAL_GetTick() - wa_t0 < WALL_ALIGN_TIMEOUT_MS)
        return WALL_ALIGN_BUSY;
    uint8_t ok = (motion_mode == MOTION_HOLD && ws == WS_DONE);
    wa_active = 0;
    ws_force  = 0;
    Motor_SetSpeed(0.0f, 0.0f);
    if (!ok) {
        if (motion_result != MOTION_LIFTED && motion_result != MOTION_NOT_READY) motion_result = MOTION_WALL_FAIL;
        heading_target = wa_href;                 // Lệnh sau vẫn tính theo hướng cũ
        return WALL_ALIGN_FAILED;
    }
    motion_result = MOTION_WALL;
    return WALL_ALIGN_OK;
}

float Motion_RecoverHeading(float min_deg)
{
    float d = 0.0f;
    __disable_irq();
    const float g = heading_grid_ref + 90.0f * roundf((heading_target - heading_grid_ref) / 90.0f);
    const float h = Robot_Heading();
    if (fabsf(g - h) < min_deg) {
        heading_target = g;
    } else {
        heading_target = h;                       // Lệnh quay tại chỗ cộng d vào: quay xong hướng đích = g
        d = g - h;
    }
    __enable_irq();
    return d;
}

#if MOTION_HSM
// ===== HSM: CƠ CHẾ CHUYỂN ĐỘNG THEO TRẠNG THÁI XE (robot_hsm.c). Mọi hàm dưới đây CHỈ gọi trong ngắt TIM9 =====
// Robot_DecideNextState chốt chuyển trạng thái -> gọi Motion_Load* nạp tham số; mỗi chu kỳ Motion_PID_Step_2ms(state)
// suy ra cơ chế (motion_mode) từ trạng thái rồi chạy vòng ngoài + ramp + PID. Xong pha / gặp tường / cua bị chặn:
// pid.c chỉ bật sự kiện (MEVT / MFIN), không tự đổi trạng thái
static MotionMode Motion_ModeOf(RobotState_t st)
{
    switch (st) {
    case ST_STRAIGHT_CRUISE:
    case ST_STRAIGHT_BRAKE:
    case ST_ALIGN_BACK_FWD:   return MOTION_STRAIGHT;
    case ST_CURVE_ENTRY:
    case ST_CURVE_ARC:
    case ST_CURVE_EXIT:       return MOTION_CURVE;
    case ST_PIVOT_TURN_90:
    case ST_PIVOT_UTURN_180:  return MOTION_TURN;
    case ST_ALIGN_FRONT_WALL: return MOTION_HOLD;
    case ST_ALIGN_BACK_PUSH:  return MOTION_BACK;
    default:                  return MOTION_IDLE;
    }
}
static void Motion_ResetMech(void)
{
    mech_done            = 0;
    straight_brake       = 0;
    straight_arrived_evt = 0;
    mo_settle_ticks      = 0;
    motion_max_err       = 0.0f;
    hold_active          = 0;
    turn_arrived         = 0;
    ws_force             = 0;
    motion_result        = MOTION_RUNNING;
    motor_pid_enable     = 1;                 // PID vận tốc chạy, vận tốc đặt ramp từ chỗ đang đứng
}
// Bước 1: encoder -> vận tốc / quãng đường / odometry, lọc IR
void Motor_Sensors_Tick(void)
{
    const uint16_t cl = TIM3->CNT, cr = TIM2->CNT;
    const int16_t dl = (int16_t)(cl - prev_cnt_left), dr = (int16_t)(cr - prev_cnt_right);
    prev_cnt_left  = cl;
    prev_cnt_right = cr;
    Motor_Sensors_Update(dl, dr);
}
// Bước 3 (trạng thái dùng PID / ép tường sau): cơ chế theo trạng thái, wall_pid = FEAT_WALL_PID (cân giữa ô)
void Motion_PID_Step_2ms(RobotState_t st, uint8_t wall_pid)
{
    motion_mode = Motion_ModeOf(st);
    straight_in_brake = (uint8_t)(st == ST_STRAIGHT_BRAKE);
    if (!straight_in_brake) straight_hit = 0;
    wall_center = wall_pid;
    Motor_Control_Step();
    if (!motor_output_enable) {               // Không xuất ra động cơ: không để tích phân dồn (đẩy tay)
        pid_speed_left.integral  = 0.0f;
        pid_speed_right.integral = 0.0f;
    }
}
// Bước 3 (trạng thái tĩnh: BOOT / STANDBY / STATIC / BACK_ZERO / PAUSED / ERROR): phanh, xả PID
void Motion_BrakeHold(void)
{
    motion_mode        = MOTION_IDLE;
    motor_pid_enable   = 0;
    pid_running        = 0;
    target_speed_left  = target_speed_right = 0.0f;
    ref_speed_left     = ref_speed_right = 0.0f;
    rot_d_prev         = 0.0f;
    a_prev_l           = 0.0f;
    a_prev_r           = 0.0f;
    wf_pending_deg     = 0.0f;
    st_ramp = st_dclip = 0U;
    avoid_active       = 0U;
    mo_settle_ticks    = 0;
    straight_diag_mode  = 0U;
    straight_chain_next = 0U;
    cv_q_arc            = 0U;
    cv_q_done           = 0U;
    q_chain_active      = 0U;
    PID_Reset(&pid_speed_left,  speed_left_mms);
    PID_Reset(&pid_speed_right, speed_right_mms);
    Motor_SetPWM(0, 0);                       // Phanh 2 chân cao (FEAT_MOTOR_OUTPUT tắt: Motor_SetPWM thả trôi)
    HWT_ST_REC();
}
// Hướng + vị trí hiện tại làm gốc (bắt đầu lượt / chạy tiếp sau tạm dừng)
void Motion_SetOriginISR(void)
{
    wf_pending_deg = 0.0f;
    heading_target = Robot_Heading();
    heading_grid_ref = heading_target;
    odo_x_mm = 0.0f;
    odo_y_mm = 0.0f;
    heading_set = 1;
    ODO_ORIGIN_ISR(heading_grid_ref);         // Odometry hệ mê cung: chốt hướng lưới, luồng chính đặt ô (Odo_SetCell)
}
// ST_STRAIGHT_CRUISE từ ST_RUN_DECIDE. Trả giới hạn thời gian (ms) như Straight_Prepare.
// start_off_mm (11/12/2026): trục đang ở TRƯỚC tâm ô bắt đầu chừng này (áp đuôi tường sau: BACK_FWD_MM) -> gốc dời lên
// phía trước, s = Robot_Distance() - move_start_mm bắt đầu ở -start_off_mm, bằng 0 lúc trục qua tâm ô. Mọi mốc theo lưới
// ô (điểm đọc, điểm hãm, nối cua, PostEdge) giữ nguyên pha
uint32_t Motion_LoadStraight(float dist_mm, float speed_mms, float slow_mm, float slow_v, float start_off_mm)
{
    speed_mms = fabsf(speed_mms);
    if (speed_mms < 1.0f) speed_mms = 1.0f;
    move_start_mm    = Robot_Distance() + start_off_mm;
    move_target_mm   = dist_mm;
    move_speed_mms   = speed_mms;
    straight_vlim    = speed_mms;
    straight_vpeak   = 0.0f;
    move_slow_mm     = slow_mm;
    move_slow_v      = (slow_v > 0.0f) ? slow_v : 0.0f;
    move_wall        = wall_guard && dist_mm > 0.0f;
    motion_abort_deg = MOTION_ABORT_DEG;
    straight_diag_mode  = 0U;
    straight_pe_off_mm  = 0.0f;
    straight_diag_lat_mm = 0.0f;
    straight_diag_s_prev = 0.0f;
    straight_chain_next = 0U;
    q_chain_active      = 0U;
    cv_ref_why          = 0U;
    ff_slip_seg_mm      = 0.0f;
    PostEdge_Reset();
    Motion_ResetMech();
    // Quãng thật phải chạy = dist_mm + start_off_mm (từ tường sau): tính cả vào giới hạn thời gian, không quá giờ giả
    return MOTION_TIMEOUT_MS +
           (uint32_t)(2000.0f * (fabsf(dist_mm) + fabsf(start_off_mm)) / fminf(speed_mms, STRAIGHT_VLIM_MIN_MMS));
}
// Đang CRUISE: đổi đích (kéo dài / rút ngắn) + điểm hãm. Đích đổi thì cho báo "tới đích" lại
void Motion_UpdateStraight(float dist_mm, float slow_mm, float slow_v)
{
    if (dist_mm != move_target_mm) straight_arrived_evt = 0;
    move_target_mm = dist_mm;
    move_slow_mm   = slow_mm;
    move_slow_v    = (slow_v > 0.0f) ? slow_v : 0.0f;
}
// ST_STRAIGHT_BRAKE từ CRUISE: now = 1 dừng ngay (tường trước), 0 = hãm theo đích (đã tới đích)
void Motion_LoadBrake(uint8_t now)
{
    straight_brake       = now;
    straight_arrived_evt = 1;
    mech_done            = 0;
    mo_settle_ticks      = 0;
    motor_pid_enable     = 1;
}
// ST_STRAIGHT_BRAKE từ cua (cùng gốc quãng đường cua): now = 0 cua bị chặn -> hãm tới tâm ô góc, 1 = tường trước
void Motion_LoadBrakeFromCurve(uint8_t now)
{
    move_start_mm    = cv_start;
    move_target_mm   = now ? (Robot_Distance() - cv_start) : cv_s_corner;
    move_speed_mms   = cv_v_max;
    straight_vlim    = cv_v_max;
    straight_vpeak   = 0.5f * (ref_speed_left + ref_speed_right);
    move_slow_v      = 0.0f;
    move_wall        = wall_guard;
    motion_abort_deg = MOTION_ABORT_DEG;
    Motion_LoadBrake(now);
}
// Đang CRUISE: nối cua cong trên cùng gốc quãng đường (như Move_Straight_ChainTurn). dir +1 trái, -1 phải.
// 1 = nhận (-> ST_CURVE_ENTRY), 0 = không kịp (đã qua đầu cung / quá nhanh để hãm về v đầu cung)
// emg (12/12/2026): cua khẩn cấp ngay sau cua nối (đầu cung = điểm ra cung trước, pid.h CURVE_EMG_*), nhận trễ tới
// CURVE_EMG_LATE_MM sau đầu cung
uint8_t Motion_ChainCurve(int8_t dir, float corner_mm, float exit_mm, uint8_t wide, uint8_t emg, uint8_t force)
{
    uint8_t kind;
    Curve_Params();
#if (CURVE_EMG_ENABLE == 0)
    emg = 0U;
#endif
    kind = (emg != 0U) ? CV_KIND_EMG : (wide != 0U) ? CV_KIND_WIDE : CV_KIND_NORMAL;
    {
        const float D_out = (kind == CV_KIND_EMG) ? cv_D_emg_out : (kind == CV_KIND_WIDE) ? cv_D_wide : cv_D_auto;
        if (dir == 0 || exit_mm < D_out || move_target_mm <= 0.0f) {
            cv_ref_why  = 1U;
            cv_ref_emg  = (uint8_t)(kind == CV_KIND_EMG);
            cv_ref_room = 0.0f;
            return 0;
        }
    }
    {
        const float D_in       = (kind == CV_KIND_EMG) ? cv_D_emg_in : (kind == CV_KIND_WIDE) ? cv_D_wide : cv_D_auto;
        const float vt_tab     = (kind == CV_KIND_EMG) ? cv_vt_emg[mp_sel] : (kind == CV_KIND_WIDE) ? cv_vt_wide : cv_vt_auto;
        const float s          = Robot_Distance() - move_start_mm;
        const float v          = 0.5f * (ref_speed_left + ref_speed_right);
        const float vt         = fminf(vt_tab, move_speed_mms);
        const float ve         = Curve_EntrySpeed(vt, move_speed_mms, kind);
        const float room       = corner_mm - D_in - s;
        const float brake_room = fmaxf(room, 0.0f);
        const float room_min   = (kind == CV_KIND_EMG) ? -CURVE_EMG_LATE_MM : CURVE_CHAIN_MIN_MM;
        const uint8_t too_fast = (v > sqrtf(ve * ve + 2.0f * MP->decel_mms2 * brake_room) + CURVE_CHAIN_V_TOL_MMS) ? 1U : 0U;
        // 12/12/2026: force (dò map MODE 1 / 3, solving_maze.h MAZE_EXPLORE_FORCE_CURVE): quá nhanh vẫn nhận, đoạn tiếp
        // cận hãm hết mức rồi vào cung (có thể nhanh hơn bảng). Lệnh tới quá trễ (room < room_min) vẫn từ chối
        if (room < room_min || ((too_fast != 0U) && (force == 0U))) {
            cv_ref_why  = (room < room_min) ? 2U : 3U;
            cv_ref_emg  = (uint8_t)(kind == CV_KIND_EMG);
            cv_ref_room = room;
            if (kind == CV_KIND_EMG) curve_emg_refused_n++;
            return 0;
        }
        cv_ref_why = 0U;
        if (too_fast != 0U) curve_force_fast_n++;
        if (kind == CV_KIND_EMG) curve_emg_n++;
        Curve_Setup(dir, move_start_mm, corner_mm, exit_mm, vt, move_speed_mms, kind);
        cv_s_prev  = s;
        cv_v_app   = fminf(fmaxf(v, ve), cv_v_max);
        cv_v_cap   = cv_v_app;
        cv_exit_mm = exit_mm;
        cv_chain   = 1;
    }
    mech_done       = 0;
    mo_settle_ticks = 0;
    motor_pid_enable = 1;
    return 1;
}
void Motion_GetCurveDiag(uint8_t *ref_why, uint8_t *ref_emg, float *ref_room_mm,
                         uint8_t *blk_emg, float *blk_ir_mm)
{
    if (ref_why != NULL)     *ref_why     = cv_ref_why;
    if (ref_emg != NULL)     *ref_emg     = cv_ref_emg;
    if (ref_room_mm != NULL) *ref_room_mm = cv_ref_room;
    if (blk_emg != NULL)     *blk_emg     = cv_emg;
    if (blk_ir_mm != NULL)   *blk_ir_mm   = cv_check_ir;
}
// ST_CURVE_ENTRY từ ST_RUN_DECIDE (đứng yên ở tâm ô): như Smooth_Turn_Begin. 0: không đủ chỗ
uint8_t Motion_LoadCurve(int8_t dir, float approach_mm, float exit_mm, float v_turn_mms, float v_max_mms)
{
    float vt;
    Curve_Params();
    if (dir == 0 || approach_mm < cv_D_auto + 1.0f || exit_mm < cv_D_auto) return 0;
    vt = cv_vt_auto;
    if (v_turn_mms > 0.0f) vt = fminf(vt, v_turn_mms);
    Curve_Setup(dir, Robot_Distance(), approach_mm, exit_mm, vt, fabsf(v_max_mms), 0U);
    move_start_mm    = cv_start;
    move_speed_mms   = cv_v_max;
    motion_abort_deg = MOTION_ABORT_DEG;
    PostEdge_Reset();
    Motion_ResetMech();
    return 1;
}
// ST_CURVE_ARC -> ST_STRAIGHT_CRUISE (cua nối ra khỏi cung): đoạn thẳng theo hướng mới, gốc = tâm ô góc
void Motion_LoadChainExit(void)
{
    Curve_ChainExitParams();
    cv_ref_why           = 0U;
    straight_brake       = 0;
    straight_arrived_evt = 0;
    mech_done            = 0;
    mo_settle_ticks      = 0;
}
// ST_PIVOT_*: quay tại chỗ deg (dương = trái), hướng đích tuyệt đối cộng dồn như Turn_Angle_Begin
void Motion_LoadPivot(float deg)
{
    heading_target  += deg;
    motion_turn_dir  = (deg >= 0.0f) ? 1.0f : -1.0f;
    motion_abort_deg = fabsf(deg) + MOTION_ABORT_DEG;
    Motion_ResetMech();
}
// ST_ALIGN_FRONT_WALL: chế độ đứng giữ hướng + căn tường trước (Hold_Update), không thấy tường -> hỏng ngay
void Motion_LoadAlignFront(void)
{
    wa_href = heading_target;
    Motion_ResetMech();
    Wall_Reset();
    ws_force = 1;
}
// ST_ALIGN_BACK_PUSH: lùi chạm tường sau rồi ép (Back_Update), như Back_Align_Begin
void Motion_LoadAlignBack(void)
{
    memset(&ba_info, 0, sizeof(ba_info));
    ba_href        = heading_target;
    ba_start_mm    = Robot_Distance();
    ba_phase       = BA_APPROACH;
    ba_ticks       = 0U;
    ba_pos_l       = enc_pos_left;
    ba_pos_r       = enc_pos_right;
    ba_l0          = enc_pos_left;
    ba_r0          = enc_pos_right;
    ba_idle_l      = ba_idle_r = 0U;
    ba_side        = 0U;
    ba_armed       = ba_false = 0U;
    ba_arm_ticks   = 0U;
    ba_pivot_ticks = 0U;
    ba_pivot_enc   = 0.0f;
    ba_pivot_pwm   = 0.0f;
    Motion_ResetMech();
}
// ST_ALIGN_BACK_PUSH -> ST_ALIGN_BACK_ZERO (đã áp phẳng): số liệu + ĐẶT LẠI HƯỚNG (pháp tuyến tường = hướng đang giữ).
// Trong ngắt TIM9, cùng mức ưu tiên ngắt I2C (ghi yaw_angle) -> không cần tắt ngắt
void Motion_AlignBackSnap(void)
{
    ba_info.contact        = 1U;
    ba_info.first_side     = ba_side;
    ba_info.false_contacts = ba_false;
    ba_info.contact_mm     = ba_contact_mm;
    ba_info.pos_err_mm     = ba_contact_mm - BACK_FWD_MM;
    ba_info.push_rot_deg   = ba_h_end - ba_h_contact;
    ba_info.gyro_err_deg   = ba_h_end - ba_href - BACK_HEADING_OFFSET_DEG;
    ba_info.push_ms        = (float)ba_pivot_ticks * CONTROL_DT * 1000.0f;
    ba_info.pivot_ms       = ba_info.push_ms;
    ba_info.pivot_enc_deg  = ba_pivot_enc;
    ba_info.pivot_pwm      = ba_pivot_pwm;
    ba_info.bias_old_dps   = ba_info.bias_new_dps = gyro_z_offset / 16.4f;
    if ((fabsf(ba_info.push_rot_deg) <= BACK_MAX_ROT_DEG) && (fabsf(ba_info.gyro_err_deg) <= BACK_MAX_ROT_DEG) &&
        (fabsf(ba_info.gyro_err_deg) >= BACK_SNAP_MIN_DEG)) {             // Lệch nhỏ: tin gyro (pid.h BACK_SNAP_MIN_DEG)
        yaw_angle      = (ba_href + BACK_HEADING_OFFSET_DEG) / yaw_scale;
        heading_target = ba_href;
        ba_info.snapped = 1U;
    }
}
// Zero gyro ở ST_ALIGN_BACK_ZERO xong
void Motion_AlignBackZeroDone(uint8_t ok)
{
    ba_info.zero_ok      = ok;
    ba_info.bias_new_dps = gyro_z_offset / 16.4f;
}
// ST_ALIGN_BACK_FWD: đi thẳng dist_mm (tới tâm ô sau khi ép, hoặc về chỗ cũ khi không chạm tường)
void Motion_LoadAlignBackFwd(float dist_mm)
{
    (void)Motion_LoadStraight(dist_mm, BACK_FWD_MMS, 0.0f, 0.0f, 0.0f);
}
float Motion_BackReturnDist(void)
{
    return ba_start_mm - Robot_Distance();
}
void Motion_QueueResetISR(void)
{
    straight_diag_mode  = 0U;
    straight_pe_off_mm  = 0.0f;
    straight_diag_lat_mm = 0.0f;
    straight_diag_s_prev = 0.0f;
    straight_chain_next = 0U;
    cv_q_arc            = 0U;
    cv_q_done           = 0U;
    q_chain_active      = 0U;
    q_next_origin_mm    = 0.0f;
    q_next_ds_corr      = 0.0f;
    q_next_lat_mm       = 0.0f;
    ff_ref_mm           = 0.0f;
}
uint32_t Motion_LoadQueueStraight(float dist_mm, float v_max_mms, float v_end_mms, uint8_t is_diag, float diag_edge_off_mm, uint8_t stop_at_end,
                                  float front_ref_mm)
{
    const float spd = fmaxf(fabsf(v_max_mms), 1.0f);
    float pe_off = 0.5f * CURVE_CELL_MM - diag_edge_off_mm;
    while (pe_off < 0.0f) { pe_off += CURVE_CELL_MM; }
    move_start_mm          = (q_chain_active != 0U) ? (q_next_origin_mm - q_next_ds_corr) : Robot_Distance();
    move_target_mm         = fmaxf(dist_mm, 1.0f);
    move_speed_mms         = spd;
    straight_vlim          = spd;
    straight_vpeak         = 0.5f * (ref_speed_left + ref_speed_right);
    straight_diag_mode     = (uint8_t)(is_diag != 0U);
    straight_diag_edge_off = diag_edge_off_mm;
    straight_pe_off_mm     = (is_diag == 0U) ? pe_off : 0.0f;
    straight_diag_lat_mm   = (is_diag != 0U) ? q_next_lat_mm : 0.0f;
    straight_diag_s_prev   = Robot_Distance() - move_start_mm;
    straight_chain_next    = (uint8_t)(stop_at_end == 0U);
    q_chain_active         = (uint8_t)(stop_at_end == 0U);
    q_next_origin_mm       = move_start_mm + move_target_mm;
    q_next_ds_corr         = 0.0f;
    q_next_lat_mm          = 0.0f;
    cv_q_arc               = 0U;
    cv_q_done              = 0U;
    ff_ref_mm              = ((is_diag == 0U) && (stop_at_end == 0U)) ? front_ref_mm : 0.0f;   // FrontFix (13/12/2026)
    ff_sum                 = 0.0f;
    ff_n                   = 0U;
    ff_done                = 0U;
    ff_slip_seg_mm         = 0.0f;
    if (stop_at_end == 0U) {
        move_slow_mm = move_target_mm;
        move_slow_v  = fmaxf(v_end_mms, 50.0f);
    } else {
        move_slow_mm = 0.0f;
        move_slow_v  = 0.0f;
    }
    move_wall        = (uint8_t)((is_diag == 0U) && (wall_guard != 0U));
    motion_abort_deg = MOTION_ABORT_DEG;
    PostEdge_Reset();
    DiagPost_Reset();
    Motion_ResetMech();
    return MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * move_target_mm / fminf(spd, STRAIGHT_VLIM_MIN_MMS));
}
uint32_t Motion_LoadQueueArc(CurveType_t type, int8_t dir, float v_turn_mms)
{
    const CurveSpec_t *sp = Curve_GetSpec(type);
    const float l_arc = 2.0f * sp->l_t_mm + sp->l_c_mm;
    const float vt = (v_turn_mms > 0.0f) ? v_turn_mms : Curve_SpecSpeed(type, mp_sel);
    float y0 = 0.0f;
#if CURVE_ELAT_CARRY_ENABLE
    const float y_carry = CURVE_ELAT_CARRY_K * q_next_lat_mm;   // Lệch ngang cuối cung trước (0 nếu đoạn trước là đường thẳng)
#else
    const float y_carry = 0.0f;
#endif
    Curve_Params();
    cv_q_arc         = 1U;
    cv_q_type        = (uint8_t)type;
    cv_q_done        = 0U;
    cv_dir           = (dir >= 0) ? 1.0f : -1.0f;
    cv_start         = (q_chain_active != 0U) ? (q_next_origin_mm - q_next_ds_corr) : Robot_Distance();
    cv_L             = l_arc;
    cv_h0            = heading_target;
    cv_s_arc0        = 0.0f;
    cv_s_arc1        = l_arc;
    cv_s_end         = l_arc;
    cv_v_turn        = vt;
    cv_v_entry       = vt;
    cv_v_exit        = vt;
    cv_v_max         = vt;
    cv_v_cap         = vt;
    Curve_QueueSelectTab(type, vt);
    if ((type == CURVE_DS45) || (type == CURVE_DS135) || (type == CURVE_DD90)) {
        // Sau đoạn chéo: straight_diag_lat_mm (y_carry = 0); ngay sau cung: y_carry (straight_diag_lat_mm đã = 0)
        y0 = Clamp(straight_diag_lat_mm + y_carry, 10.0f);
    } else {
        const float d_out = (cv_dir > 0.0f) ? IR_R_MM() : IR_L_MM();
        if ((d_out <= 60.0f) && (IR_F_MM() > WALL_CENTER_FRONT_MM)) {   // 12/12/2026: mắt trước theo mm
            const float d_ref = (cv_dir > 0.0f) ? wall_ctr_r_mm : wall_ctr_l_mm;
            y0 = (cv_dir > 0.0f) ? (d_out - d_ref) : (d_ref - d_out);
            y0 = Clamp(y0, 12.0f);
        } else {
            y0 = Clamp(y_carry, 10.0f);                     // 13/12/2026: không có vách lưng -> lệch cuối cung trước
        }
    }
    cv_phase         = CV_ARC;
    cv_s_prev        = Robot_Distance() - cv_start;
    cv_x = cv_xr = cv_yr = 0.0f;
    cv_y = cv_elat       = y0;
    cv_wff_f         = 0.0f;
    cv_enc0          = (dist_right_mm - dist_left_mm) / TRACK_WIDTH_MM * RAD2DEG;
    cv_gyro0         = Robot_Heading();
    cv_err_max = cv_elat_max = cv_wheel_max = cv_slip = cv_err_exit = 0.0f;
    straight_diag_mode  = 0U;
    straight_diag_lat_mm = 0.0f;
    straight_chain_next = 0U;
    q_chain_active      = 1U;
    q_next_origin_mm    = cv_start + l_arc;
    q_next_ds_corr      = 0.0f;
    q_next_lat_mm       = 0.0f;
    motion_abort_deg    = (sp->angle_deg > 100.0f) ? (MOTION_ABORT_DEG + 10.0f) : MOTION_ABORT_DEG;
    Motion_ResetMech();
    return MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * l_arc / fmaxf(vt, 100.0f));
}
#endif /* MOTION_HSM */

// Hệ số tốc độ cua (bánh ngoài x k, gia tốc x k^2), 1 = theo hồ sơ. Curve_Test / Curve7_Single_Test dùng
void Curve_SetSpeedScale(float k)
{
    if (k < 0.5f) k = 0.5f;
    if (k > 3.0f) k = 3.0f;
    if (motion_mode == MOTION_CURVE) return;           // Không đổi bảng giữa lúc đang cua
    cv_speed_k = k;
    Curve_Params();
}

/* ===== BÀI TEST (hw_tests_motion.inc, 11/12/2026) =====
   Cùng đơn vị dịch với pid.c: bài test dùng được biến static ở trên mà không phải lộ ra ngoài. APP_TESTS = 0: không có */
#if APP_TEST_MOTION || APP_TEST_GYRO_CAL || APP_OLD_TESTS
#include "hw_tests_motion.inc"
#endif
