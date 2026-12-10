/**
  ******************************************************************************
  * @file    pid.c
  * @brief   Động cơ + encoder + PID vận tốc 2 bánh + bài test PID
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
#include "motor_char.h"     // Motor_Char_BorrowBuffer (Curve_Test mượn thêm bộ đệm)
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
PID_TypeDef pid_speed_left  = { .Ks = 350.0f, .Ks_rev = 425.0f, .Kf = 0.509f, .Ka = 0.292f, .Kp = 5.09f, .Ki = 6.21f, .Kd = 0.0f, .out_min = -PWM_MAX, .out_max = PWM_MAX };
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
// Ghi đáp ứng cho PID_Test(): ngắt TIM9 ghi 1 mẫu / 2ms khi pid_log_count < PID_LOG_SIZE
static PIDLog_TypeDef pid_log[PID_LOG_SIZE];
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
static float wall_center_e = 0.0f;               // Lệch ngang tương đối đã lọc (dương = lệch trái, xem WALL_CENTER_)
volatile uint8_t wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;   // 1: đang đi giữa ô (MPU+Encoder), 0: IR đang kéo về giữa
volatile uint8_t test_override_isr = 0U;         // 1: bài test độc lập tạm mượn ngắt TIM9 (chạy được cả khi APP_MAZE = 1)
static void WallScan_Log_ISR(void);
static volatile uint8_t mp_test_active = 0U;          // 1: Max_Accel_Brake_Test đang điều khiển trực tiếp trong ngắt TIM9
static void MaxPerf_Step_ISR(void);
uint8_t wall_frame_enable = MOTION_HSM;          // Sửa hệ hướng theo vách bên (pid.h WALL_FRAME_*): chỉ bản mê cung
volatile uint16_t wall_frame_fixes = 0U;
volatile float wall_frame_last_deg = 0.0f;
uint8_t post_edge_enable = MOTION_HSM;           // Hiệu chỉnh vị trí dọc theo cạnh mất tường (pid.h POST_EDGE_*)
volatile uint16_t post_edge_fixes = 0U;
volatile float post_edge_last_mm = 0.0f;
static void  PostEdge_Reset(void);
static float PostEdge_Update(float s, float v_mms, uint8_t shift_s_origin);
static float heading_grid_ref = 0.0f;     // Hướng lúc đặt gốc: các hướng lưới mê cung = heading_grid_ref + k x 90
static float wall_gain = 0.0f;                  // Độ nhạy căn tường g (r / độ) đã đo, 0 = chưa đo (xem pid.h)
static float wall_gain_ir = 0.0f;                // TB 2 mắt trước lúc đo g (g đổi theo khoảng cách)
static float heading_rate_f = 0.0f;              // Tốc độ quay (gyro) đã lọc cho khâu D (độ/s, dương = trái)
static volatile uint8_t hold_active = 0;         // Đứng giữ hướng: 1 = đang quay về hướng đích
static uint8_t heading_set = 0;                  // 0: chưa lấy hướng gốc
float yaw_scale = YAW_SCALE;                     // Độ nhạy gyro đang dùng (Gyro_Spin_Calibrate sửa lúc chạy)
// Kết thúc chuyển động: bản test -> motion_mode = IDLE + motion_result; HSM -> chỉ báo sự kiện cho bộ phân xử
static uint16_t mo_settle_ticks = 0;            // Đếm đứng yên sau khi tới đích (MOTION_SETTLE_MS)
static uint8_t  pid_running = 0;                // PID vận tốc đang xuất PWM
#if MOTION_HSM
static uint8_t  mech_done = 0;                  // Đã báo xong chuyển động của trạng thái hiện tại: giữ vận tốc 0
static uint8_t  straight_brake = 0;             // ST_STRAIGHT_BRAKE "dừng ngay" (tường trước): tiến 0, chỉ giữ hướng
static uint8_t  straight_arrived_evt = 0;       // Đã báo EVT_PHASE_DONE "tới đích" của đoạn thẳng này
static uint8_t  straight_in_brake = 0;          // Trạng thái HSM hiện tại là ST_STRAIGHT_BRAKE (Motion_PID_Step_2ms)
static uint8_t  straight_hit = 0;               // Trong ST_STRAIGHT_BRAKE đã vào MOVE_TOL_MM ít nhất 1 lần (pid.h MOVE_RETRY_MM)
volatile uint8_t motor_output_enable = 1;       // FEAT_MOTOR_OUTPUT: 0 = mọi CCR TIM1 / TIM5 = 0 (thả trôi)
#endif

// Ghi dữ liệu cho Gyro_Spin_Calibrate (ngắt TIM9 ghi 1 mẫu / SPIN_CAL_DECIM chu kỳ khi spin_rec_n < SPIN_CAL_MAX)
typedef struct {
    float    h;                           // Hướng theo gyro (độ, độ nhạy CŨ)
    float    dd;                          // Quãng đường bánh phải - bánh trái (mm)
    uint16_t ir;                          // IR trước-trái + trước-phải (ADC)
} SpinRec;
static SpinRec spin_rec[SPIN_CAL_MAX];
static volatile uint16_t spin_rec_n = SPIN_CAL_MAX;   // = SPIN_CAL_MAX: không ghi

// Cho bài đo khác (motor_char.c) mượn bộ đệm 36KB của Gyro_Spin_Calibrate lúc nó không chạy.
// Trả NULL nếu đang hiệu chỉnh. Gyro_Spin_Calibrate chạy sau đó sẽ ghi đè dữ liệu của bên mượn
void *Spin_BorrowBuffer(uint32_t *bytes)
{
    if (spin_rec_n < SPIN_CAL_MAX) {
        *bytes = 0U;
        return NULL;
    }
    *bytes = (uint32_t)sizeof(spin_rec);
    return spin_rec;
}
static uint8_t spin_rec_div = 0;

static char msg[200];                      // Bộ đệm in USB của module này

static void Curve_Params(void);            // Cua cong: D + bảng vận tốc dọc cung (tính 1 lần, xem CUA CONG bên dưới)

// ===== HỒ SƠ TỐC ĐỘ (pid.h MPROF_*): hãm / ramp / giới hạn cua / vòng ngoài theo giai đoạn mê cung =====
static const MotionProfile mprof[MPROF_N] = {
    { MOVE_DECEL_MMS2, MAX_ACCEL_MMS2, CURVE_WHEEL_MAX_MMS, CURVE_A_LAT_MAX_MMS2, CURVE_A_WHEEL_MAX_MMS2,
      CURVE_EXIT_ACCEL_MMS2, HEADING_KP, HEADING_KD, WALL_CENTER_MAX_DEG, 0.0f },                       // BASE
    { MP_SEARCH_DECEL_MMS2, MP_SEARCH_RAMP_MMS2, MP_SEARCH_WHEEL_MAX_MMS, MP_SEARCH_A_LAT_MMS2, MP_SEARCH_A_WHEEL_MMS2,
      MP_SEARCH_EXIT_ACCEL_MMS2, HEADING_KP, HEADING_KD, WALL_CENTER_MAX_DEG, MP_SEARCH_CURVE_VMAX_MMS }, // SEARCH (MODE 1/3)
    { MP_RUN_DECEL_MMS2, MP_RUN_RAMP_MMS2, MP_RUN_WHEEL_MAX_MMS, MP_RUN_A_LAT_MMS2, MP_RUN_A_WHEEL_MMS2,
      MP_RUN_EXIT_ACCEL_MMS2, MP_RUN_HEADING_KP, MP_RUN_HEADING_KD, MP_RUN_WALL_CTR_MAX_DEG, MP_RUN_CURVE_VMAX_MMS }, // RUN (MODE 2)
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

// ===== GHI DỮ LIỆU CHO Straight_Test (ngắt TIM9, cuối Motor_Speed_Control) =====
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
static StRec   *st_buf = NULL, *st_buf2 = NULL;     // Bộ đệm Gyro_Spin_Calibrate (+ ch_log của motor_char cho Curve_Test)
static uint32_t st_cap1 = 0U, st_cap = 0U;          // Số mẫu bộ đệm 1, tổng
static volatile uint32_t st_n = 0U;
static volatile uint8_t  st_active = 0U, st_seg = 0U, st_full = 0U;
static volatile uint8_t  st_curve = 0U;              // 1: đoạn lấy theo pha cua (St_CurvePhase) thay vì st_seg
static uint8_t St_CurvePhase(void);
static StRec *St_P(uint32_t i) { return (i < st_cap1) ? &st_buf[i] : &st_buf2[i - st_cap1]; }
static uint8_t  st_ramp = 0U, st_dclip = 0U, st_div = 0U, st_decim = STRAIGHT_LOG_DECIM;
static int32_t  enc_pos_left = 0, enc_pos_right = 0;   // Số đếm cộng dồn (đã nhân ENC_*_SIGN), Motor_Speed_Control
static int32_t  st_c0l = 0, st_c0r = 0;                // enc_pos lúc bắt đầu lần chạy
static int16_t  st_ax0 = 0, st_ay0 = 0;                // Mốc gia tốc kế (thô) lúc đứng yên
static float    st_wall_deg = 0.0f;                    // Góc lái thêm theo IR tường bên chu kỳ này (Motion_Update)
static float    rot_d_prev = 0.0f;                     // Phần lái (phải - trái) / 2 của vận tốc đặt chu kỳ trước (ROT_*)
static float    a_prev_l = 0.0f, a_prev_r = 0.0f;      // Gia tốc ramp của chu kỳ trước (mm/s^2), reset khi tắt PID / phanh
static uint8_t  avoid_active = 0U;                     // Đang né tường / vật (Wall_Avoid): phần lái đổi nhanh hơn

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
    if (!st_active) return;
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
static void Motion_Update(void);
// Vòng PID vận tốc, gọi trong ngắt TIM9 mỗi 2ms với số xung encoder vừa đếm được
// 1. CẢM BIẾN (cả 2 bản): encoder -> vận tốc, quãng đường, odometry, lọc IR. HSM: bước 1 của ngắt TIM9
static void Motor_Sensors_Update(int16_t delta_left, int16_t delta_right)
{
    // 1. Đổi xung -> mm/s: quãng đường SPEED_WIN_TICKS chu kỳ gần nhất / thời gian đó, rồi lọc thông thấp
    //    (1 xung trong 2ms = MM_PER_COUNT / 2ms: ~328 mm/s với 140 số đếm/vòng -> lấy hiệu 1 chu kỳ thì nhiễu rất lớn)
    static int32_t win_left[SPEED_WIN_TICKS], win_right[SPEED_WIN_TICKS];   // Vị trí của SPEED_WIN_TICKS chu kỳ trước
    static uint8_t win_idx = 0;
    float raw_left  = ENC_L_SIGN * delta_left  * MM_PER_COUNT_L / CONTROL_DT;   // Chỉ dùng cộng quãng đường
    float raw_right = ENC_R_SIGN * delta_right * MM_PER_COUNT_R / CONTROL_DT;
    enc_pos_left  += ENC_L_SIGN * delta_left;
    enc_pos_right += ENC_R_SIGN * delta_right;
    // Ở MPROF_RUN khi tốc độ > 600 mm/s dùng cửa sổ 5 chu kỳ (10 ms) giảm 5 ms trễ pha vòng vận tốc; chậm giữ 10 chu kỳ
    const uint8_t fast_win = (uint8_t)((mp_sel == MPROF_RUN) && (fabsf(speed_left_mms + speed_right_mms) > 1200.0f));
    const uint8_t w_ticks  = fast_win ? MP_RUN_SPEED_WIN_TICKS : (uint8_t)SPEED_WIN_TICKS;
    const uint8_t w_ref    = fast_win ? (uint8_t)((win_idx + SPEED_WIN_TICKS - MP_RUN_SPEED_WIN_TICKS) % SPEED_WIN_TICKS) : win_idx;
    float win_left_mms  = (float)(enc_pos_left  - win_left[w_ref])  * MM_PER_COUNT_L / ((float)w_ticks * CONTROL_DT);
    float win_right_mms = (float)(enc_pos_right - win_right[w_ref]) * MM_PER_COUNT_R / ((float)w_ticks * CONTROL_DT);
    win_left[win_idx]  = enc_pos_left;
    win_right[win_idx] = enc_pos_right;
    win_idx = (uint8_t)((win_idx + 1U) % SPEED_WIN_TICKS);
    speed_left_mms  += SPEED_LPF_ALPHA * (win_left_mms  - speed_left_mms);
    speed_right_mms += SPEED_LPF_ALPHA * (win_right_mms - speed_right_mms);

    // 1b. Quãng đường = cộng dồn vận tốc encoder x 2ms. Dùng vận tốc CHƯA lọc: tổng đúng bằng
    //     số xung x mm/xung, không bị trễ của bộ lọc (vận tốc đã lọc làm quãng đường hụt ~1.4mm khi chạy 300mm/s)
    dist_left_mm  += raw_left  * CONTROL_DT;
    dist_right_mm += raw_right * CONTROL_DT;
    float d_center = 0.5f * (raw_left + raw_right) * CONTROL_DT;
    if (d_center != 0.0f) {               // Vị trí ước lượng: tâm xe đi d_center theo hướng gyro
        float h = Robot_Heading() * DEG2RAD;
        odo_x_mm += d_center * cosf(h);
        odo_y_mm += d_center * sinf(h);
    }

    // 1c. Lọc nhiễu IR (vòng ngoài dùng để dừng trước tường / tránh tường bên / căn tường)
    IR_Tick();
    WallScan_Log_ISR();
}
static void Motor_Control_Step(void);
// Bản test (APP_MAZE 0 hoặc test_override_isr = 1): ngắt TIM9 -> Motor_Speed_Tick -> đây (cảm biến + điều khiển)
void Motor_Speed_Control(int16_t delta_left, int16_t delta_right)
{
    Motor_Sensors_Update(delta_left, delta_right);
#if MOTION_HSM
    if (test_override_isr != 0U)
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
    if (mp_test_active != 0U) {
        MaxPerf_Step_ISR();
        return;
    }

    // 1e. Vòng ngoài đang đi thẳng / quay thì nó đặt vận tốc cho 2 bánh
    Motion_Update();

    // 1f. Gyro_Spin_Calibrate đang ghi: hướng gyro + chênh quãng đường 2 bánh + IR trước
    if (spin_rec_n < SPIN_CAL_MAX && ++spin_rec_div >= SPIN_CAL_DECIM) {
        spin_rec_div = 0;
        SpinRec *r = &spin_rec[spin_rec_n];
        r->h  = Robot_Heading();
        r->dd = dist_right_mm - dist_left_mm;
        r->ir = adc_value[0] + adc_value[3];
        spin_rec_n++;
    }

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
        St_Rec();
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
        const float a_lim = Ramp_Limit();
        const float a_up  = fminf(Ramp_AccelLimit(&pid_speed_left,  ref_speed_left,  pwm_left,  a_prev_l, a_lim),
                                  Ramp_AccelLimit(&pid_speed_right, ref_speed_right, pwm_right, a_prev_r, a_lim));
        uint8_t up;
        const float c = Ramp_Wheel(c_ref, c_tgt, a_up, a_lim, &up);
        const float a_d = avoid_active ? fmaxf(AVOID_DIFF_ACCEL_MMS2, a_lim) : a_lim;   // Đang né: lái nhanh hơn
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
    if (pid_log_count < PID_LOG_SIZE) {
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
    St_Rec();                              // 6. Straight_Test đang ghi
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
    if (test_override_isr == 0U) {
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
// Vận tốc tối đa khi thấy tường trước (IR front, thang IRFR): từ move_speed_mms ở WALL_SLOW_IR giảm tới
// WALL_APPROACH_MMS ở WALL_TARGET_IR. Nội suy v^2 theo 1/sqrt(IR) (~ khoảng cách nếu IR ~ 1/d^2) -> hãm gần đều
static float Wall_SpeedLimit(float front)
{
    float v_max = move_speed_mms, v_min = WALL_APPROACH_MMS;
    if (front <= WALL_SLOW_IR) return v_max;
    // Đặt nhanh hơn STRAIGHT_VLIM_MIN_MMS: động cơ có thể không chạy tới move_speed_mms -> dựng đường hãm từ vận tốc đã
    // đạt thật. Dựng theo số đặt (vd 1000 trong khi xe chỉ chạy ~550) thì hãm quá muộn: mô phỏng đâm tường
    if (v_max > STRAIGHT_VLIM_MIN_MMS) v_max = fmaxf(STRAIGHT_VLIM_MIN_MMS, straight_vpeak);
    if (v_max <= v_min) return v_max;
    float u_t = 1.0f / sqrtf(WALL_TARGET_IR), u_s = 1.0f / sqrtf(WALL_SLOW_IR);
    float frac = (1.0f / sqrtf(front) - u_t) / (u_s - u_t);   // 1: ở WALL_SLOW_IR, 0: ở WALL_TARGET_IR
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
    const int32_t pl = (pwm_left  >= 0) ? pwm_left  : -pwm_left;
    const int32_t pr = (pwm_right >= 0) ? pwm_right : -pwm_right;
    const uint8_t ramping = (0.5f * fabsf(target_speed_left + target_speed_right) -
                             0.5f * fabsf(ref_speed_left + ref_speed_right)) > 2.0f * Ramp_Limit() * CONTROL_DT;
    float ref;
    if (!ramping && (((pl > pr) ? pl : pr) >= (PWM_MAX - STRAIGHT_PWM_HEADROOM))) {
        straight_vlim = fminf(straight_vlim, fmaxf(0.5f * fabsf(speed_left_mms + speed_right_mms), STRAIGHT_VLIM_MIN_MMS));
    } else {
        straight_vlim = fminf(straight_vlim + STRAIGHT_VLIM_RISE_MMS2 * CONTROL_DT, move_speed_mms);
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
static void Wall_FrameUpdate(float v, float front)
{
    const float s = Robot_Distance();
    const float beta = Robot_Heading() - heading_target;           // Lệch hướng xe tin (độ, gồm lái cân giữa / né)
    uint8_t side;
    if (!wall_frame_enable || v < WALL_FRAME_MIN_MMS || front > WALL_CENTER_FRONT_IR || fabsf(beta) > 10.0f ||
        (wf_on && (heading_target != wf_h || fabsf(s - wf_s_prev) > 10.0f))) {
        Wall_FrameReset();                                          // Đổi đoạn / hướng / ngắt quãng: bắt đầu lại
        if (!wall_frame_enable || v < WALL_FRAME_MIN_MMS || front > WALL_CENTER_FRONT_IR || fabsf(beta) > 10.0f) return;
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
        z = (side != 0U) ? (wf_yb - d) : (wf_yb + d);              // Hệ số góc theo s = sin(lệch hệ hướng)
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
// Chỉ bắt cạnh MẤT TƯỜNG (Có tường >= 40 mm -> Không tường, IR trung vị 3 mẫu tụt qua 0.5 * IR_base):
//   s_thật = k*180 + 4.5 - 0.364 * (d_base - mốc_giữa_ô); cửa sổ bảo vệ |corr| <= 20 mm, tối đa 1 lần / cột k.
typedef struct {
    uint16_t hist[3];
    uint8_t  hi;
    uint8_t  ri;
    uint8_t  armed;
    float    ring_ir[8];
    float    ring_d[8];
    float    med_prev;
    float    wall_mm;
    float    ir_base;
    float    d_base;
    float    drop_mm;
} PostEdgeSide;
static PostEdgeSide pe_side[2];
static float   pe_s_prev    = 0.0f;
static int16_t pe_done_cell = -1;
static uint8_t pe_init      = 0U;

static void PostEdge_Reset(void)
{
    pe_init      = 0U;
    pe_done_cell = -1;
    pe_side[0].armed = pe_side[1].armed = 0U;
    pe_side[0].wall_mm = pe_side[1].wall_mm = 0.0f;
}

static float PostEdge_Update(float s, float v_mms, uint8_t shift_s_origin)
{
    float corr_sum = 0.0f;
    uint8_t corr_n = 0U;
    int16_t trig_cell = -1;
    float ds;
    uint8_t side;

    if ((post_edge_enable == 0U) || (v_mms < POST_EDGE_MIN_SPEED_MMS)) {
        pe_init = 0U;
        return 0.0f;
    }
    if (pe_init == 0U) {
        for (side = 0U; side < 2U; side++) {
            PostEdgeSide *p = &pe_side[side];
            const uint16_t raw = (side == 0U) ? adc_value[1] : adc_value[2];
            const float d = (side == 0U) ? IR_L_RawToMM(raw) : IR_R_RawToMM(raw);
            uint8_t j;
            p->hist[0] = p->hist[1] = p->hist[2] = raw;
            p->hi = 0U;
            p->ri = 0U;
            p->armed = 0U;
            for (j = 0U; j < 8U; j++) {
                p->ring_ir[j] = (float)raw;
                p->ring_d[j]  = d;
            }
            p->med_prev = (float)raw;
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

    for (side = 0U; side < 2U; side++) {
        PostEdgeSide *p = &pe_side[side];
        const uint16_t raw = (side == 0U) ? adc_value[1] : adc_value[2];
        const float d = (side == 0U) ? IR_L_RawToMM(raw) : IR_R_RawToMM(raw);
        uint16_t a, b, c;
        float med, old_ir, old_d;

        p->hist[p->hi] = raw;
        p->hi = (uint8_t)((p->hi + 1U) % 3U);
        a = p->hist[0]; b = p->hist[1]; c = p->hist[2];
        if (a > b) { uint16_t t = a; a = b; b = t; }
        if (b > c) { b = c; }
        med = (float)((a > b) ? a : b);

        old_ir = p->ring_ir[p->ri];
        old_d  = p->ring_d[p->ri];
        p->ring_ir[p->ri] = med;
        p->ring_d[p->ri]  = d;
        p->ri = (uint8_t)((p->ri + 1U) % 8U);

        if (d <= POST_EDGE_PLATEAU_MAX_MM) {
            if (p->wall_mm == 0.0f) {
                p->ir_base = med;
                p->d_base  = d;
            } else if (old_d <= (POST_EDGE_PLATEAU_MAX_MM - 4.0f)) {
                p->ir_base += 0.08f * (old_ir - p->ir_base);
                p->d_base  += 0.08f * (old_d  - p->d_base);
            }
            p->wall_mm += ds;
            p->drop_mm  = 0.0f;
            if (p->wall_mm >= POST_EDGE_MIN_WALL_MM) {
                p->armed = 1U;
            }
        } else if (p->armed != 0U) {
            const float thr = POST_EDGE_DROP_RATIO * p->ir_base;
            p->drop_mm += ds;
            if ((p->med_prev >= thr) && (med < thr) && (p->drop_mm <= POST_EDGE_DROP_SPAN_MM)) {
                const float frac = (p->med_prev > med) ? ((thr - p->med_prev) / (med - p->med_prev)) : 0.0f;
                const float s_cross = (pe_s_prev + frac * ds) - ds;   // Bù trễ 1 chu kỳ của trung vị 3 mẫu
                const int16_t k = (int16_t)floorf((s_cross + 0.5f * CURVE_CELL_MM) / CURVE_CELL_MM);
                if ((k >= 0) && (k != pe_done_cell)) {
                    const float d_ref = (side == 0U) ? wall_ctr_l_mm : wall_ctr_r_mm;
                    const float s_true = (float)k * CURVE_CELL_MM + POST_EDGE_OFFSET_MM
                                       - SIDE_EYE_TAN * (p->d_base - d_ref);
                    const float err = s_cross - s_true;
                    if (fabsf(err) <= POST_EDGE_MAX_CORR_MM) {
                        corr_sum += err;
                        corr_n++;
                        trig_cell = k;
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
        p->med_prev = med;
    }
    pe_s_prev = s;
    if (corr_n > 0U) {
        const float corr = corr_sum / (float)corr_n;
        if (shift_s_origin != 0U) {
            pe_s_prev -= corr;
        }
        pe_done_cell = trig_cell;
        post_edge_fixes++;
        post_edge_last_mm = corr;
        return corr;
    }
    return 0.0f;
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

typedef struct {
    uint8_t in_peak;
    float   d_min;
    float   u_at_min;
} DiagPostSide;
static DiagPostSide dp_side[2];
static int16_t      dp_done_step = -100;

static void DiagPost_Reset(void)
{
    dp_side[0].in_peak = dp_side[1].in_peak = 0U;
    dp_side[0].d_min   = dp_side[1].d_min   = 999.0f;
    dp_side[0].u_at_min = dp_side[1].u_at_min = 0.0f;
    dp_done_step = -100;
}

// Bắt cực tiểu khoảng cách (đỉnh phản xạ) khi tia mắt bên quét ngang qua trụ góc 12x12 mm mỗi bước chéo 127.28 mm.
// Trả về lượng dịch move_start_mm (mm, đã nhân DIAG_POST_GAIN); không có trụ hoặc ngoài cửa sổ -> 0.
static float DiagPost_Update(float s, float v_mms)
{
    const float u = s - straight_diag_edge_off;
    float corr_sum = 0.0f;
    uint8_t corr_n = 0U;
    uint8_t side;

    if ((post_edge_enable == 0U) || (v_mms < POST_EDGE_MIN_SPEED_MMS)) {
        return 0.0f;
    }
    for (side = 0U; side < 2U; side++) {
        DiagPostSide *p = &dp_side[side];
        const float d = (side == 0U) ? IR_L_MM() : IR_R_MM();
        if (d <= DIAG_POST_DETECT_MM) {
            if ((p->in_peak == 0U) || (d < p->d_min)) {
                p->in_peak  = 1U;
                p->d_min    = d;
                p->u_at_min = u;
            }
        } else if ((p->in_peak != 0U) && (d >= DIAG_POST_RELEASE_MM)) {
            // Đã vừa lướt qua đỉnh trụ tại u_at_min: đối chiếu với vị trí lý thuyết (m + 0.5)*DIAG_STEP_MM - DIAG_POST_LOOK_MM
            const float m_f = floorf(((p->u_at_min + DIAG_POST_LOOK_MM) / DIAG_STEP_MM));
            const int16_t m = (int16_t)m_f;
            const float u_exp = ((float)m + 0.5f) * DIAG_STEP_MM - DIAG_POST_LOOK_MM;
            const float err = p->u_at_min - u_exp;
            if ((m >= 0) && (m != dp_done_step) && (fabsf(err) <= DIAG_POST_MAX_CORR_MM)) {
                corr_sum += DIAG_POST_GAIN * err;
                corr_n++;
                dp_done_step = m;
            }
            p->in_peak = 0U;
            p->d_min   = 999.0f;
        } else {
            /* Chờ ra hẳn vùng đỉnh trụ */
        }
    }
    if (corr_n > 0U) {
        const float corr = corr_sum / (float)corr_n;
        post_edge_fixes++;
        post_edge_last_mm = corr;
        return corr;
    }
    return 0.0f;
}

// Giữ khoảng hở an toàn với hai hàng trụ góc khi chạy thẳng chéo (khe chuẩn ở đỉnh trụ ~15.2 mm):
// chỉ bẻ nhẹ góc lái hướng đích (tối đa +-DIAG_PILLAR_MAX_DEG) khi 1 mắt bên đọc quá sát trụ (< DIAG_PILLAR_TRIG_MM).
static float Diag_PillarAvoid(void)
{
    const float dl = IR_L_MM();
    const float dr = IR_R_MM();
    float steer_deg = 0.0f;
    if (dl < DIAG_PILLAR_TRIG_MM) {
        steer_deg -= DIAG_PILLAR_KP_DEG_MM * (DIAG_PILLAR_SAFE_MM - dl);  // Sát trụ trái -> bẻ nhẹ sang phải (âm)
    }
    if (dr < DIAG_PILLAR_TRIG_MM) {
        steer_deg += DIAG_PILLAR_KP_DEG_MM * (DIAG_PILLAR_SAFE_MM - dr);  // Sát trụ phải -> bẻ nhẹ sang trái (dương)
    }
    return Clamp(steer_deg, DIAG_PILLAR_MAX_DEG);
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
static float Wall_CenterOffset(float v, float front)
{
    const float dl = IR_L_MM(), dr = IR_R_MM();          // Mép thân - vách trái / phải (mm, bảng mắt bên)
    const uint8_t has_l = dl <= WALL_SIDE_PRESENT_MM;
    const uint8_t has_r = dr <= WALL_SIDE_PRESENT_MM;
    if (front > WALL_CENTER_FRONT_IR || (!has_l && !has_r)) {
        wall_center_e = 0.0f;
        wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
        return 0.0f;
    }
    // Chế độ chỉ đẩy ra khi QUÁ GẦN tường (dl < mốc_trái - 10 hoặc dr < mốc_phải - 10):
    //   - Không bao giờ kéo xe lao về phía khoảng hở cột khi d đang tăng ở mép tường (44 -> 79 mm).
    //   - Khi cả 2 bên đều có vách ổn định (<= 68 mm), sai số tính trung bình 2 vách; khi chỉ 1 vách, chỉ tính phần quá gần.
    const float push_l_mm = has_l ? fmaxf(wall_ctr_l_mm - dl, 0.0f) : 0.0f;   // Dương = quá gần trái -> lái sang phải
    const float push_r_mm = has_r ? fminf(dr - wall_ctr_r_mm, 0.0f) : 0.0f;   // Âm    = quá gần phải -> lái sang trái
    const uint8_t both_solid = (uint8_t)(dl <= 68.0f && dr <= 68.0f);
    const float err_mm = both_solid ? (0.5f * ((wall_ctr_l_mm - dl) + (dr - wall_ctr_r_mm))) : (push_l_mm + push_r_mm);

    const uint8_t trig_l = has_l && ((wall_ctr_l_mm - dl) > WALL_CENTER_DEADBAND_MM);
    const uint8_t trig_r = has_r && ((wall_ctr_r_mm - dr) > WALL_CENTER_DEADBAND_MM);
    if (wall_center_in_cell == WALL_CENTER_STATE_IN_CENTER) {
        if (trig_l || trig_r) {
            wall_center_in_cell = WALL_CENTER_STATE_CORRECT;
        } else {
            wall_center_e = 0.0f;
            return 0.0f;
        }
    } else {
        if ((!trig_l && !trig_r) && (fabsf(err_mm) <= WALL_CENTER_RETURN_MM)) {
            wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
            wall_center_e = 0.0f;
            return 0.0f;
        }
    }
    const float err_eff = (err_mm > 0.0f) ? fmaxf(err_mm - WALL_CENTER_RETURN_MM, 0.0f)
                                          : fminf(err_mm + WALL_CENTER_RETURN_MM, 0.0f);
    const float e = err_eff / SIDE_EYE_WALL_MM;
    wall_center_e += (CONTROL_DT / (WALL_CENTER_TAU_S + CONTROL_DT)) * (e - wall_center_e);
    const float k_v = fminf(v / WALL_CENTER_FULL_MMS, 1.0f);   // Chậm thì lái ít (đứng yên: 0)
    return Clamp(-WALL_CENTER_KP * wall_center_e, MP->wall_ctr_max_deg) * k_v;
}
// ===== ĐỨNG GIỮ HƯỚNG + TƯỜNG TRƯỚC (MOTION_HOLD, chạy trong ngắt TIM9 mỗi 2ms) =====
// Đứng yên giữ hướng (xoay tay thì quay về). Có wall_guard:
//   - mắt trước > WALL_STOP_IR: lùi chậm (vẫn giữ hướng) tới dưới WALL_TARGET_IR -> luôn IR < WALL_STOP_IR
//   - CÓ TƯỜNG = cả 2 mắt trước >= WALL_PRESENT_IR (800). Xe đứng yên: còn xa thì tiến chậm tới ~WALL_TARGET_IR,
//     dừng, tự căn vuông góc, rồi đo lại offset gyro Z và ĐẶT LẠI HƯỚNG MPU: hướng vuông góc với tường = hướng đang
//     giữ (ws_href)
// Căn tường (mô hình gần vuông góc: lệch r = (FL - FR)/(FL + FR) = g x (hướng - hướng vuông góc)):
//   WS_IDLE  chờ đứng yên WALL_SETTLE_MS. Mắt gần hơn > đích + WALL_DIST_TOL_IR: lùi về đích; < đích - WALL_DIST_START_IR:
//            tiến tới đích (phanh sớm theo tốc độ tăng IR như khi đi thẳng). Đúng khoảng cách thì đo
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
static uint8_t  ws_approach = 0;          // Đang tiến lại gần tường (tới WALL_TARGET_IR)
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
    if (fminf(fl, fr) < WALL_PRESENT_IR) {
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
// front_rate: tốc độ tăng IR mắt trước gần hơn (/s) (Motion_Update)
static void Hold_Update(float head_err, float w_pd, float fl, float fr, float front_rate, float *v, float *w)
{
    float front   = fmaxf(fl, fr);
    uint8_t wall  = wall_guard && fminf(fl, fr) >= WALL_PRESENT_IR;
    uint8_t still = fabsf(speed_left_mms) < MOTION_STOP_MMS && fabsf(speed_right_mms) < MOTION_STOP_MMS;
    if (!still) ws_still = 0;
    else if (ws_still < 0xFFFF) ws_still++;

    // 0. Giới hạn thời gian căn: có tường (hoặc Wall_Align đang chờ) mà quá WALL_ALIGN_MAX_MS chưa xong -> thôi căn.
    //    Chưa quay chỉnh (WS_IDLE: đang tiến / lùi / chờ đứng yên) thì hướng đích chưa bị đổi -> chỉ báo hỏng
    if ((wall || ws_force) && ws != WS_DONE && ws != WS_FAIL) {
        if (++ws_busy > WALL_ALIGN_MAX_MS / 2) {
            ws_approach = 0;
            ws_backing  = 0;                  // Quá gần (> WALL_STOP_IR) thì bước 1 vẫn bật lùi lại ở chu kỳ sau
            if (ws == WS_IDLE) ws = WS_FAIL;
            else Wall_Fail();
        }
    } else {
        ws_busy = 0;
    }

    // 1. Quá gần tường trước: lùi chậm, giữ hướng, tới dưới WALL_TARGET_IR thì thôi. Xong thì căn lại
    if (wall_guard && front > WALL_STOP_IR) ws_backing = 1;
    if (ws_backing) {
        if (!wall_guard || front < WALL_TARGET_IR) {
            ws_backing = 0;
        } else {
            *v = -WALL_CREEP_MMS;
            *w = Clamp(w_pd, HEADING_MAX_DPS);
            if (ws != WS_FAIL) ws = WS_IDLE;
            ws_approach = 0;
            return;
        }
    }
    // 1b. Tường còn xa: tiến chậm, giữ hướng, sắp tới WALL_TARGET_IR (tính cả đoạn trôi khi phanh) thì dừng.
    //     Mất tường thì thôi; đi quá WALL_APPROACH_MAX_MM mà chưa tới (tường lùi theo?) thì thôi căn
    if (ws_approach) {
        if (!wall || front + fmaxf(front_rate, 0.0f) * WALL_STOP_LEAD_S >= WALL_TARGET_IR) {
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
        if (front > WALL_TARGET_IR + WALL_DIST_TOL_IR) {    // Quá đích: lùi về đích trước (quay căn đưa 1 mắt lại gần ~4%)
            ws_backing = 1;
            break;
        }
        if (front < WALL_TARGET_IR - WALL_DIST_START_IR) {  // Còn xa: tiến tới đích trước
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
static float   cv_enc0, cv_gyro0;        // Lúc vào cung: góc theo encoder / gyro (độ) -> cv_slip lúc ra cung
static float   cv_v_app;                 // Pha A: trần tốc độ tiếp cận (rồi hãm theo sqrt về cv_v_entry ở đầu cung)
static uint8_t cv_chain = 0;             // 1: cua nối từ đoạn thẳng (Move_Straight_ChainTurn), ra cung thì đi thẳng tiếp
static float   cv_exit_mm;               // Cua nối: đích đoạn thẳng sau cua, tính từ tâm ô góc (mm)
static volatile uint8_t cv_exits = 0;    // Số lần cua nối đã ra cung, sang đoạn thẳng mới (Motion_CurveExits)
static float   cv_D_auto = 0.0f;         // D tự tính (Curve_Params, tính 1 lần; cùng L cho mọi hồ sơ)
// Vận tốc tâm lớn nhất dọc cung (mm/s) tại u = i / CV_PROF_N, tự tính 1 lần (Curve_Params) cho TỪNG hồ sơ tốc độ (MPROF_*)
// theo giới hạn cua của hồ sơ đó. cv_vprof / cv_vt_auto = bảng / vận tốc giữa cung của hồ sơ đang chọn
#define CV_PROF_N             70                // L 140 -> 2 mm / điểm
#define CV_PROF_SUB           8                 // Bước con khi quét (0.25 mm)
static float   cv_vprof_tab[MPROF_N][CV_PROF_N + 1];
static float   cv_vt_tab[MPROF_N];
// Cung rộng (CURVE_WIDE_LEN_MM, chỉ chạy nhanh): bảng riêng theo hồ sơ RUN + MP_WIDE_A_WHEEL_MMS2, D riêng
static float   cv_vprof_wide[CV_PROF_N + 1];
static float   cv_vt_wide = 0.0f, cv_D_wide = 0.0f;
// Bảng của lần cua đang chạy (Curve_Setup chọn): bảng hồ sơ đang chọn (cung 140) hoặc cung rộng
static const float *cv_tab = cv_vprof_tab[0];
static float   cv_tab_vt = 0.0f;
static float   cvp_L = CURVE_ARC_LEN_MM;  // Chiều dài cung đang dựng bảng (Curve_Profile)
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
static CurveLog cv_log[CURVE_LOG_N];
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
    if ((type == CURVE_SS90_WIDE) && (p_idx == MPROF_RUN)) {
        Curve_Params();
        return cv_vprof_wide[0];
    }
    if (type == CURVE_SS90) {
        Curve_Params();
        return cv_vprof_tab[p_idx][0];
    }
    {
        const float h      = 0.5f * TRACK_WIDTH_MM;
        const float k_max  = sp->kappa_max;
        const float dk_max = (0.5f * CV_PI * k_max) / sp->l_t_mm;
        const float aw     = ((type == CURVE_SS90_WIDE) && (p_idx == MPROF_RUN)) ? MP_WIDE_A_WHEEL_MMS2 : P->a_wheel_mms2;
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

// Tính đồng thời góc tích phân mẫu th_rad(s) và độ cong tức thời kappa(s) cho mô hình C^2 (Sin^2 - Const - Cos^2)
static void Curve_EvalC2(float s_arc, float l_t, float l_c, float k_max, float *th_rad, float *kappa)
{
    const float l_arc = 2.0f * l_t + l_c;
    if (s_arc <= 0.0f) {
        *th_rad = 0.0f;
        *kappa  = 0.0f;
    } else if (s_arc >= l_arc) {
        *th_rad = k_max * (l_t + l_c);
        *kappa  = 0.0f;
    } else if (s_arc < l_t) {
        const float sn = sinf(0.5f * CV_PI * s_arc / l_t);
        *kappa  = k_max * sn * sn;
        *th_rad = k_max * (0.5f * s_arc - (l_t / (2.0f * CV_PI)) * sinf(CV_PI * s_arc / l_t));
    } else if (s_arc < (l_t + l_c)) {
        *kappa  = k_max;
        *th_rad = k_max * (0.5f * l_t + (s_arc - l_t));
    } else {
        const float s2 = s_arc - l_t - l_c;
        const float cs = cosf(0.5f * CV_PI * s2 / l_t);
        *kappa  = k_max * cs * cs;
        *th_rad = k_max * (0.5f * l_t + l_c + 0.5f * s2 + (l_t / (2.0f * CV_PI)) * sinf(CV_PI * s2 / l_t));
    }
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
// Độ cong + tốc độ đổi độ cong tại u (theo cvp_L, chiều dài cung đang dựng bảng: chạy trước khi Curve_Setup đặt cv_L)
static void Curve_KDK(float u, float *k, float *dk)
{
    const float km = CV_PI / cvp_L, sn = sinf(CV_PI * u);
    *k  = km * sn * sn;
    *dk = km * km * sinf(2.0f * CV_PI * u);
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
// Quét ngược (mỗi điểm còn hãm kịp về các điểm sau) rồi quét xuôi (tăng tốc kịp từ các điểm trước), hồ sơ P -> vp
static void Curve_Profile(const MotionProfile *P, float *vp, float L)
{
    const float du = 1.0f / (float)(CV_PROF_N * CV_PROF_SUB), ds = L * du;
    float v;
    int   i, j;
    cvp_L = L;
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
}
// D, bảng vận tốc dọc cung và vận tốc giữa cung (chậm nhất) của MỌI hồ sơ. Chỉ phụ thuộc hằng số và cv_speed_k: tính 1
// lần (Motor_Init, trước khi bật ngắt), tính lại khi Curve_SetSpeedScale đổi hệ số
static void Curve_Params(void)
{
    int i;
    uint8_t p;
    if ((cv_D_auto > 0.0f) && (cv_k_built == cv_speed_k)) return;
    cv_k_built = cv_speed_k;
    for (p = 0U; p < MPROF_N; p++) {
        Curve_Profile(&mprof[p], cv_vprof_tab[p], CURVE_ARC_LEN_MM);
        cv_vt_tab[p] = cv_vprof_tab[p][0];
        for (i = 1; i <= CV_PROF_N; i++) cv_vt_tab[p] = fminf(cv_vt_tab[p], cv_vprof_tab[p][i]);
    }
    {
        MotionProfile pw = mprof[MPROF_RUN];      // Cung rộng: hồ sơ RUN, gia tốc bánh riêng
        pw.a_wheel_mms2 = MP_WIDE_A_WHEEL_MMS2;
        Curve_Profile(&pw, cv_vprof_wide, CURVE_WIDE_LEN_MM);
        cv_vt_wide = cv_vprof_wide[0];
        for (i = 1; i <= CV_PROF_N; i++) cv_vt_wide = fminf(cv_vt_wide, cv_vprof_wide[i]);
        cv_D_wide = Curve_D(CURVE_WIDE_LEN_MM);
    }
    cvp_L      = CURVE_ARC_LEN_MM;
    cv_D_auto  = Curve_D(CURVE_ARC_LEN_MM);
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
// Vận tốc ở đầu cung nếu cua với vận tốc giữa cung vt và trần v_max (như Curve_Setup tính)
static float Curve_EntrySpeed(float vt, float v_max, uint8_t wide)
{
    const float *tab = wide ? cv_vprof_wide : cv_vprof;
    const float  tvt = wide ? cv_vt_wide : cv_vt_auto;
    const float  k = (tvt > 0.0f) ? fminf(vt / tvt, 1.0f) : 1.0f;
    return fminf(k * tab[0], fmaxf(v_max, vt));
}
// Đặt các mốc cua (chung cho Smooth_Turn_Begin và Move_Straight_ChainTurn). start = Robot_Distance() ứng với s = 0,
// corner_mm: tâm ô góc, exit_mm: tâm ô góc -> điểm dừng trên hướng mới. Hướng gốc = hướng đích đang giữ
// wide: cung rộng CURVE_WIDE_LEN_MM (chỉ chạy nhanh, Motion_ChainCurve), 0: cung CURVE_ARC_LEN_MM theo hồ sơ đang chọn
static void Curve_Setup(int8_t dir, float start, float corner_mm, float exit_mm, float vt, float v_max, uint8_t wide)
{
    cv_dir      = (dir > 0) ? 1.0f : -1.0f;
    cv_L        = wide ? CURVE_WIDE_LEN_MM : CURVE_ARC_LEN_MM;
    cv_D        = wide ? cv_D_wide : cv_D_auto;
    cv_tab      = wide ? cv_vprof_wide : cv_vprof;
    cv_tab_vt   = wide ? cv_vt_wide : cv_vt_auto;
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
    cv_s_end    = cv_s_arc1 + (exit_mm - cv_D);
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
    move_start_mm  = cv_start + cv_s_arc1 - (cv_D + ds_exit);
    move_target_mm = cv_exit_mm;
    move_speed_mms = cv_v_max;
    straight_vlim  = cv_v_max;
    straight_vpeak = 0.5f * (ref_speed_left + ref_speed_right);
    move_wall      = wall_guard;
    move_slow_mm   = 0.0f;                        // Giữ vận tốc cuối cung tới khi luồng chính đặt điểm hãm mới
    move_slow_v    = cv_v_exit;
    cv_chain       = 0;
    cv_exits++;
    PostEdge_Reset();                             // Sang hành lang mới: khởi tạo lại bộ bắt cạnh cột
}
#if !MOTION_HSM
static void Curve_ChainExit(void)
{
    Curve_ChainExitParams();
    motion_mode = MOTION_STRAIGHT;
}
#endif
// Mỗi 2ms trong Motion_Update: ra v, w (độ/s). Trả 1 = tới điểm dừng, 0 = đang chạy, 2 = đã dừng vì tường trước,
// 3 = cua nối vừa ra khỏi cung, đã chuyển sang MOTION_STRAIGHT (v, w chưa tính)
static uint8_t Curve_Update(float front, float front_rate, float *v_out, float *w_out)
{
    float s = Robot_Distance() - cv_start;
    const float ds = s - cv_s_prev;
    float u, th_rel, kappa = 0.0f, v, lat_deg = 0.0f;
    uint8_t arrived = 0;
    cv_s_prev = s;

    // 0. NHÁNH CUNG CUA TỔNG QUÁT C^2 TRỰC TIẾP TỪ HÀNG ĐỢI run_queue[] (MODE 2 / bài test 7 cung)
    if (cv_q_arc != 0U) {
        const CurveSpec_t *sp = Curve_GetSpec((CurveType_t)cv_q_type);
        Curve_EvalC2(s, sp->l_t_mm, sp->l_c_mm, sp->kappa_max, &th_rel, &kappa);
        heading_target = cv_h0 + cv_dir * th_rel * RAD2DEG;
        if (((cv_q_type == (uint8_t)CURVE_SS90_WIDE) && (mp_sel == MPROF_RUN)) || (cv_q_type == (uint8_t)CURVE_SS90)) {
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
        wall_center_e = 0.0f;
        wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;

        if ((s >= cv_L) && (cv_q_done == 0U)) {
            const float phi = cv_dir * sp->angle_deg * DEG2RAD;
            const float ds_exit = (cv_x - cv_xr) * cosf(phi) + (cv_y - cv_yr) * sinf(phi);
            cv_q_done      = 1U;
            q_next_ds_corr = Clamp(ds_exit, 12.0f);
            q_next_lat_mm  = Clamp(cv_elat, 10.0f);
            cv_slip        = ((dist_right_mm - dist_left_mm) / TRACK_WIDTH_MM * RAD2DEG - cv_enc0) - (Robot_Heading() - cv_gyro0);
            cv_err_exit    = heading_target - Robot_Heading();
            cv_exits++;
#if MOTION_HSM
            if (test_override_isr == 0U) {
                MEVT(EVT_PHASE_DONE);
            } else {
                arrived = 4U;   // Bản test nối chuỗi: kết thúc mượt ở đúng tốc độ cuối cung, không phanh về 0
            }
#else
            arrived = 4U;       // Bản test nối chuỗi: kết thúc mượt ở đúng tốc độ cuối cung, không phanh về 0
#endif
        }

        {
            const float v_ref = 0.5f * (ref_speed_left + ref_speed_right);
            const float w_ff  = cv_dir * kappa * v_ref * RAD2DEG;
            const float h_ref = (mp_sel == MPROF_RUN) ? (heading_target - w_ff * MP_RUN_CURVE_LEAD_S) : heading_target;
            const float err   = h_ref + lat_deg - Robot_Heading();
            cv_wff_f += (CONTROL_DT / (HEADING_D_TAU_S + CONTROL_DT)) * (w_ff - cv_wff_f);
            *w_out = w_ff + Clamp(MP->heading_kp * err - MP->heading_kd * (heading_rate_f - cv_wff_f), HEADING_MAX_DPS);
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
        if ((post_edge_enable != 0U) && (s < cv_s_arc0 - 8.0f)) {
            const float pe_corr = PostEdge_Update(s, 0.5f * (speed_left_mms + speed_right_mms), 1U);
            if ((pe_corr != 0.0f) && ((s - pe_corr) < cv_s_arc0)) {
                cv_start     += pe_corr;
                s            -= pe_corr;
                cv_s_prev     = s;
                cv_edge_seen  = 1;
                cv_s_edge     = s;
                cv_edge_corr += pe_corr;
            }
        } else if ((post_edge_enable == 0U) && !cv_edge_seen && cv_side_prev && !wall && s > cv_s_arc0 - 2.0f * CURVE_CELL_MM) {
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
        if ((test_override_isr != 0U) && cv_chain) {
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
    th_rel = Curve_Theta(u);
    if (cv_phase == CV_ARC) kappa = Curve_Kappa(u);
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
    // Tường trước (không xét trong cung: mắt trước đang quét ngang)
    if (wall_guard && cv_phase != CV_ARC && v > 0.0f) {
        if (front + fmaxf(front_rate, 0.0f) * WALL_STOP_LEAD_S >= WALL_TARGET_IR) {
            target_speed_left = target_speed_right = 0.0f;
            MFIN(cv_blocked ? MOTION_CURVE_BLOCKED : MOTION_WALL, EVT_FRONT_WALL_STOP,   // Đã hủy cua: dừng trước tường ô góc
                 cv_blocked ? MRES_CURVE_BLOCKED : MRES_FRONT_WALL);
            return 2;
        }
        if (cv_phase == CV_EXIT) v = fminf(v, Wall_SpeedLimit(front));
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
        if (wall_center && v > 0.0f) lat_deg = Wall_CenterOffset(v, front);
    } else {
        float c = 0.0f;
        lat_deg = Clamp(-CURVE_LAT_KP_DEG_PER_MM * cv_elat, CURVE_LAT_MAX_DEG);
        if (cv_phase == CV_EXIT && s - cv_s_arc1 > CURVE_EXIT_BLEND_MM && wall_center && v > 0.0f) c = Wall_CenterOffset(v, front);
        else { wall_center_e = 0.0f; wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER; }
        if (c != 0.0f) lat_deg = c;
    }

    // 6. VẬN TỐC GÓC = mẫu k(s) v (theo vận tốc tâm đang đặt cho bánh, sau ramp) + PD hướng (khâu D so với mẫu)
    {
        const float v_ref = 0.5f * (ref_speed_left + ref_speed_right);
        const float w_ff  = cv_dir * kappa * v_ref * RAD2DEG;
        const float h_ref = ((mp_sel == MPROF_RUN) && (cv_phase == CV_ARC))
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
        if (cv_log_n < CURVE_LOG_N && ++cv_log_div >= 2) {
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
        MFIN(MOTION_OK, EVT_PHASE_DONE, MRES_DONE);          // HSM: ST_ALIGN_BACK_PUSH -> ST_ALIGN_BACK_ZERO
    }
}
// ===== NÉ TƯỜNG / VẬT TỨC THỜI (ngắt TIM9, xem AVOID_* ở pid.h) =====
static float    av_c[2]    = { 99.0f, 99.0f };   // Khe mép thân - vách ở mũi theo mắt trái / phải (mm)
static float    av_rate[2] = { 0.0f, 0.0f };     // dc/dt đã lọc (mm/s)
static uint16_t av_seen[2] = { 0U, 0U };         // Số chu kỳ liên tục thấy vách
// Trả tốc độ quay né (độ/s, dương = trái) cộng vào lệnh lái; đặt avoid_active. v: vận tốc tâm xe đo được,
// head_err: hướng đích - hướng gyro
static float Wall_Avoid(float v, float head_err)
{
    float w = 0.0f;
    if (!wall_avoid_enable || !wall_guard || (v < AVOID_MIN_MMS)) {
        av_seen[0] = av_seen[1] = 0U;
        return 0.0f;
    }
    {
        const float psi = -head_err * DEG2RAD;              // Dương: xe quay TRÁI so với hướng đích -> khép vào vách trái
        for (uint8_t s = 0U; s < 2U; s++) {
            float c = (s == 0U) ? IR_L_MM() : IR_R_MM();   // Khe mép thân - vách ở mũi (bảng mắt bên, mm)
            float close, cp;
            if (c > WALL_SIDE_PRESENT_MM) {                 // Bên này không có vách
                av_seen[s] = 0U;
                continue;
            }
            // Mắt bão hòa (tới / quá điểm gần nhất của bảng, 10 mm): không biết gần hơn bao nhiêu -> coi như SÁT vách.
            // Kẹp ở 10 mm thì lệnh né chỉ 15 x (15 - 10) = 75 độ/s < HEADING_MAX_DPS 90 của PD giữ hướng: mô phỏng
            // xe lao 20-30 độ vào vách (hệ gyro lệch) đi xuyên vách. Coi 0 mm: 225 độ/s, thắng PD
            if (c <= IR_SIDE_NEAR_MM) c = 0.0f;
            if (av_seen[s] < AVOID_RATE_HOLD_MS / 2U) {        // Vách vừa hiện: bước nhảy khoảng cách không phải lao vào
                av_rate[s] = 0.0f;
            } else {
                av_rate[s] += (CONTROL_DT / (AVOID_RATE_TAU_S + CONTROL_DT)) * ((c - av_c[s]) / CONTROL_DT - av_rate[s]);
            }
            av_c[s] = c;
            if (av_seen[s] < 0xFFFFU) av_seen[s]++;
            close = v * sinf((s == 0U) ? psi : -psi);       // Tốc độ khép theo gyro (mm/s, dương = lại gần)
            if (av_seen[s] >= AVOID_SETTLE_MS / 2) close = fmaxf(close, fminf(-av_rate[s], 0.5f * v));
            cp = c - fmaxf(close, 0.0f) * AVOID_LOOK_S;
            if (cp < AVOID_GAP_MM) {
                const float a = AVOID_KP_DPS_PER_MM * (AVOID_GAP_MM - cp);
                w += (s == 0U) ? -a : a;                    // Vách trái: quay phải
                if (cp < wall_avoid_min_gap) wall_avoid_min_gap = cp;
            }
        }
    }
    w = Clamp(w, fminf(AVOID_MAX_DPS, MP->a_lat_mms2 / v * RAD2DEG));
    if (w != 0.0f) {
        avoid_active = 1U;
        wall_avoid_ticks++;
    }
    return w;
}
static void Motion_Update(void)
{
    // Xả từ từ góc sửa hệ hướng từ Wall_FrameUpdate (tránh nhảy bậc yaw_angle trong 1 chu kỳ 2 ms)
    Wall_FrameSlew();
    // Tốc độ quay đã lọc cho khâu D (lọc cả lúc không chạy -> bắt đầu đoạn nào cũng đã sẵn giá trị đúng).
    // Lọc để nhiễu rung gyro không làm vận tốc đặt 2 bánh nhảy mỗi 2ms (Ka của PID vận tốc nhân lên thành giật)
    heading_rate_f += (CONTROL_DT / (HEADING_D_TAU_S + CONTROL_DT)) * (yaw_scale * yaw_rate_dps - heading_rate_f);
    // Mắt trước gần tường hơn (thang IRFR) + tốc độ tăng đã lọc (/s), cho dừng trước tường
    static float front_prev = 0.0f, front_rate = 0.0f;
    float ir_fl = IR_FL_Filt(), ir_fr = IR_FR_Filt();
    float front = fmaxf(ir_fl, ir_fr);
    front_rate += (CONTROL_DT / (WALL_RATE_TAU_S + CONTROL_DT)) * ((front - front_prev) / CONTROL_DT - front_rate);
    front_prev  = front;
    avoid_active = 0U;                                    // Wall_Avoid đặt lại nếu chu kỳ này đang né
    if (motion_mode == MOTION_IDLE) {
        mo_settle_ticks = 0;
        wall_center_e = 0.0f;
        wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
        return;
    }
#if MOTION_HSM
    if ((test_override_isr == 0U) && mech_done) {         // Đã báo xong: đứng yên chờ bộ phân xử đổi trạng thái (<= 2 ms)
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
        uint8_t r = Curve_Update(front, front_rate, &v, &w_dps);
        if (r == 2) return;                       // Dừng vì tường trước
        if (r == 4) q_chain_done = 1U;            // Bản test nối chuỗi: ra cung mượt không phanh
        arrived = (r == 1);
        if (r == 3) head_err = heading_target - Robot_Heading();   // Cua nối xong: đi thẳng tiếp ngay chu kỳ này
    }
    // PD giữ hướng (theo hồ sơ tốc độ MP->heading_kp / heading_kd)
    float w_pd = MP->heading_kp * head_err - MP->heading_kd * heading_rate_f;
    st_wall_deg = 0.0f;
    if (motion_mode == MOTION_STRAIGHT) {
        float traveled  = Robot_Distance() - move_start_mm;
        const float v_meas_avg = 0.5f * (speed_left_mms + speed_right_mms);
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
                    move_start_mm        += dp_corr;
                    q_next_origin_mm     += dp_corr;
                    traveled             -= dp_corr;
                    straight_diag_s_prev  = traveled;
                }
            }
        } else if ((post_edge_enable != 0U) && (move_target_mm >= 0.5f * CURVE_CELL_MM)) {
            const float pe_corr = PostEdge_Update(traveled + straight_pe_off_mm, v_meas_avg, 1U);
            if (pe_corr != 0.0f) {
                move_start_mm    += pe_corr;
                q_next_origin_mm += pe_corr;
                traveled         -= pe_corr;
            }
        }
        float remaining = move_target_mm - traveled;
        if (straight_chain_next != 0U) {
            // Đoạn thẳng nối tiếp trong run_queue[]: tới đích thì phát EVT_PHASE_DONE ngay mà KHÔNG phanh về 0
            arrived = 0U;
#if MOTION_HSM
            if (test_override_isr == 0U) {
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
            if (test_override_isr == 0U) {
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
                // Tường trước (chỉ khi chạy vuông góc; chạy chéo tắt để không dừng giả vào vách bậc thang trước điểm rẽ)
                if (front + fmaxf(front_rate, 0.0f) * WALL_STOP_LEAD_S >= WALL_TARGET_IR) {
                    target_speed_left = target_speed_right = 0.0f;
                    MFIN(MOTION_WALL, EVT_FRONT_WALL_STOP, MRES_FRONT_WALL);
                    return;
                }
                v = fminf(v, Wall_SpeedLimit(front));
            }
            if (straight_diag_mode != 0U) {
                // Chạy thẳng chéo: tắt Wall_FrameUpdate & Wall_CenterOffset; giữ giữa kênh chéo bằng phản hồi lệch ngang
                // odometry (triệt lệch motor trái/phải khi tăng tốc gắt) kết hợp bẻ nhẹ tránh trụ khi quá sát
                wall_center_e = 0.0f;
                wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
                if (v > 0.0f) {
                    const float p_deg = Diag_PillarAvoid();
                    if (p_deg != 0.0f) {
                        straight_diag_lat_mm = Clamp(straight_diag_lat_mm - 0.15f * p_deg, 15.0f);
                    }
                    {
                        const float v_eff   = fmaxf(fabsf(v_meas_avg), 400.0f);
                        const float lat_deg = Clamp(-(DIAG_LAT_RATE_INV_S / v_eff) * RAD2DEG * straight_diag_lat_mm, DIAG_LAT_MAX_DEG);
                        const float tot_deg = Clamp(lat_deg + p_deg, DIAG_PILLAR_MAX_DEG);
                        st_wall_deg += tot_deg;
                        w_pd += MP->heading_kp * tot_deg;
                    }
                }
                w_dps = Clamp(w_pd, HEADING_MAX_DPS);
            } else {
                // Hệ hướng gyro theo vách bên (pid.h WALL_FRAME_*): chỉ sửa yaw_angle, không vào lệnh lái chu kỳ này
                Wall_FrameUpdate(v_meas_avg, front);
                // Cân giữa ô theo tường bên: cũng chỉ cộng vào lệnh lái, hướng đích gyro giữ nguyên
                if (wall_center && v > 0.0f) {
                    const float c_deg = Wall_CenterOffset(v, front);
                    st_wall_deg += c_deg;
                    w_pd += MP->heading_kp * c_deg;
                } else {
                    wall_center_e = 0.0f;
                    wall_center_in_cell = WALL_CENTER_STATE_IN_CENTER;
                }
                w_dps = Clamp(w_pd, HEADING_MAX_DPS);
                // Né tường tức thời theo mắt bên: cộng NGOÀI giới hạn PD
                if (move_wall && v > 0.0f) {
                    w_dps += Wall_Avoid(v_meas_avg, head_err);
                }
            }
            if (v >= 200.0f) {
                w_dps = Clamp(w_dps, MP->a_lat_mms2 / v * RAD2DEG);
            }
        }
    } else if (motion_mode == MOTION_CURVE) {
        // v, w đã tính ở trên (Curve_Update). Ngoài đoạn cung: né theo mắt bên và kẹp tổng theo bám ngang
        if (cv_phase != CV_ARC && v > 0.0f) {
            w_dps += Wall_Avoid(0.5f * (speed_left_mms + speed_right_mms), heading_target - Robot_Heading());
            if (v >= 200.0f) {
                w_dps = Clamp(w_dps, MP->a_lat_mms2 / v * RAD2DEG);
            }
        }
    } else if (motion_mode == MOTION_HOLD) {
        // Đứng giữ hướng + tường trước (Hold_Update). Không bao giờ xong: giữ tới lệnh chuyển động khác
        arrived = 0;
        Hold_Update(head_err, w_pd, ir_fl, ir_fr, front_rate, &v, &w_dps);
#if MOTION_HSM
        if (ws_force && (ws == WS_DONE || ws == WS_FAIL)) {     // ST_ALIGN_FRONT_WALL: căn xong / không căn được
            const uint8_t ok = (uint8_t)(ws == WS_DONE);
            if (!ok) heading_target = wa_href;                  // Lệnh sau vẫn tính theo hướng cũ
            v = w_dps = 0.0f;
            MFIN(ok ? MOTION_WALL : MOTION_WALL_FAIL, EVT_MOTION_DONE, ok ? MRES_DONE : MRES_FAILED);
        }
#endif
    } else {
        arrived = fabsf(head_err) < TURN_TOL_DEG;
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
    PostEdge_Reset();
    // Thời gian tính theo tốc độ <= STRAIGHT_VLIM_MIN_MMS: đặt quá sức động cơ thì xe chạy chậm hơn số đặt, không bị
    // cắt ngang
    return MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * fabsf(dist_mm) / fminf(speed_mms, STRAIGHT_VLIM_MIN_MMS));
}
uint8_t Move_Straight(float dist_mm, float speed_mms)
{
    speed_mms = fabsf(speed_mms);                 // Không giới hạn tốc độ (chỉ sức động cơ, Straight_SpeedCeiling)
    if (speed_mms < 1.0f || fabsf(dist_mm) < MOVE_TOL_MM) {
        // Tốc độ 0 hoặc quãng đường 0: ĐỨNG GIỮ HƯỚNG + tường trước (lùi khi IR > WALL_STOP_IR, tự căn vuông góc,
        // đặt lại MPU), chạy nền trong ngắt, không chờ. Đang giữ rồi thì để yên -> gọi lặp trong while(1) được
        if (motion_mode == MOTION_HOLD) return 1;
        if (!heading_set) Motion_Begin();
        Motor_SetSpeed(0.0f, 0.0f);
        return Motion_Start(MOTION_HOLD);
    }
    uint32_t timeout_ms = Straight_Prepare(dist_mm, speed_mms);
    if (!Motion_Start(MOTION_STRAIGHT)) return 0;
    uint8_t ok = Motion_Wait(timeout_ms);
    // Bị tường trước chặn giữa đường, hoặc đi đủ quãng đường mà trước mặt có tường (cả 2 mắt >= WALL_PRESENT_IR):
    // tiến / lùi tới WALL_TARGET_IR, căn vuông góc, đặt lại hướng MPU
    uint8_t wall_ahead = ok && move_wall && fminf(IR_FL_Filt(), IR_FR_Filt()) >= WALL_PRESENT_IR;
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
// Hồ sơ tốc độ (pid.h MPROF_*). Đổi khi xe đứng yên: tự nạp bộ PID vận tốc riêng cho MPROF_RUN (MODE 2)
void Motion_SetProfile(uint8_t p)
{
    if (p >= MPROF_N) return;
    const SpeedPidGain *gl = (p == MPROF_RUN) ? &pid_gain_run_l : &pid_gain_search_l;
    const SpeedPidGain *gr = (p == MPROF_RUN) ? &pid_gain_run_r : &pid_gain_search_r;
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
    St_Rec();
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
}
// ST_STRAIGHT_CRUISE từ ST_RUN_DECIDE. Trả giới hạn thời gian (ms) như Straight_Prepare
uint32_t Motion_LoadStraight(float dist_mm, float speed_mms, float slow_mm, float slow_v)
{
    speed_mms = fabsf(speed_mms);
    if (speed_mms < 1.0f) speed_mms = 1.0f;
    move_start_mm    = Robot_Distance();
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
    PostEdge_Reset();
    Motion_ResetMech();
    return MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * fabsf(dist_mm) / fminf(speed_mms, STRAIGHT_VLIM_MIN_MMS));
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
uint8_t Motion_ChainCurve(int8_t dir, float corner_mm, float exit_mm, uint8_t wide)
{
    Curve_Params();
    {
        const float D = wide ? cv_D_wide : cv_D_auto;
        if (dir == 0 || exit_mm < D || move_target_mm <= 0.0f) return 0;
    }
    {
        const float s          = Robot_Distance() - move_start_mm;
        const float v          = 0.5f * (ref_speed_left + ref_speed_right);
        const float vt         = fminf(wide ? cv_vt_wide : cv_vt_auto, move_speed_mms);
        const float ve         = Curve_EntrySpeed(vt, move_speed_mms, wide);
        const float room       = corner_mm - (wide ? cv_D_wide : cv_D_auto) - s;
        const float brake_room = fmaxf(room, 0.0f);
        if (room < CURVE_CHAIN_MIN_MM || v > sqrtf(ve * ve + 2.0f * MP->decel_mms2 * brake_room) + CURVE_CHAIN_V_TOL_MMS) return 0;
        Curve_Setup(dir, move_start_mm, corner_mm, exit_mm, vt, move_speed_mms, wide);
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
    (void)Motion_LoadStraight(dist_mm, BACK_FWD_MMS, 0.0f, 0.0f);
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
}
uint32_t Motion_LoadQueueStraight(float dist_mm, float v_max_mms, float v_end_mms, uint8_t is_diag, float diag_edge_off_mm, uint8_t stop_at_end)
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
    if ((type == CURVE_SS90_WIDE) && (mp_sel == MPROF_RUN)) {
        cv_tab    = cv_vprof_wide;
        cv_prof_k = (cv_vprof_wide[0] > 1.0f) ? fminf(vt / cv_vprof_wide[0], 1.0f) : 1.0f;
    } else if (type == CURVE_SS90) {
        cv_tab    = cv_vprof;
        cv_prof_k = (cv_vprof[0] > 1.0f) ? fminf(vt / cv_vprof[0], 1.0f) : 1.0f;
    } else {
        cv_tab    = cv_vprof;
        cv_prof_k = 1.0f;
    }
    if ((type == CURVE_DS45) || (type == CURVE_DS135) || (type == CURVE_DD90)) {
        y0 = Clamp(straight_diag_lat_mm, 10.0f);
    } else {
        const float d_out = (cv_dir > 0.0f) ? IR_R_MM() : IR_L_MM();
        const float f_max = fmaxf(IR_FL_Filt(), IR_FR_Filt());
        if ((d_out <= 60.0f) && (f_max < WALL_CENTER_FRONT_IR)) {
            const float d_ref = (cv_dir > 0.0f) ? wall_ctr_r_mm : wall_ctr_l_mm;
            y0 = (cv_dir > 0.0f) ? (d_out - d_ref) : (d_ref - d_out);
            y0 = Clamp(y0, 12.0f);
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
void PID_Test(uint8_t print_raw)
{
    if (!motor_hw_ok) {
        CDC_Print("\r\nLOI: chua doi PB0 -> TIM1_CH2N, PA3 -> TIM5_CH4 trong CubeMX. Dong co dang bi khoa.\r\n");
        return;
    }

    // 1. Dừng hẳn rồi chạy lần lượt các bước, ngắt TIM9 tự ghi mẫu
    Motor_SetSpeed(0.0f, 0.0f);
    HAL_Delay(500);
    pid_log_count = 0;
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
// Chuỗi in ra cho từng MotionResult
static const char *const motion_result_str[] = { "OK", "dang chay", "HUY: lech huong (sai YAW_SIGN? bi va?)",
                                                 "HUY: qua thoi gian (ket banh?)", "HUY: chua san sang",
                                                 "HUY: xe bi nhac len",
                                                 "DUNG TRUOC TUONG: da can vuong goc, dat lai huong MPU",
                                                 "HUY: dung truoc tuong nhung khong can vuong goc duoc",
                                                 "HUY CUA: phia re co tuong, dung o tam o goc",
                                                 "HUY: lui khong cham tuong sau" };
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
static StRun   st_runs[ST_MAX_RUNS];
static uint8_t st_nruns = 0U, st_done = 0U;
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
    if (st_nruns >= ST_MAX_RUNS) return NULL;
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
// Xong cả bài: phanh, 1 tiếng còi DÀI (khác tiếng 0.3 s cuối mỗi lần chạy) = cắm USB lấy dữ liệu, rồi chờ máy tính và in
static void St_Finish(void)
{
    Motor_Stop();
    st_done = 1U;
    St_Beep(ST_DONE_BEEP_MS);
    St_DumpAll();
}
void Straight_Test_Poll(void)
{
    static uint32_t rx_seen = 0U;
    if (!st_done) return;
    if (cdc_rx_count != rx_seen) {                       // Máy tính gửi ký tự bất kỳ: in lại
        rx_seen = cdc_rx_count;
        St_DumpAll();
    }
}
void Curve_Test_Poll(void) { Straight_Test_Poll(); }
// Mượn bộ đệm, xóa các lần chạy cũ. two = 1: mượn thêm ch_log của motor_char.c
static void St_Reset(uint8_t two)
{
    uint32_t b1 = 0U, b2 = 0U;
    st_buf  = (StRec *)Spin_BorrowBuffer(&b1);
    st_cap1 = (st_buf != NULL) ? b1 / (uint32_t)sizeof(StRec) : 0U;
    st_buf2 = two ? (StRec *)Motor_Char_BorrowBuffer(&b2) : NULL;
    st_cap  = st_cap1 + ((st_buf2 != NULL) ? b2 / (uint32_t)sizeof(StRec) : 0U);
    st_n = 0U;
    st_full = 0U;
    st_done = 0U;
    st_nruns = 0U;
    memset(st_runs, 0, sizeof(st_runs));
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

// ===== BÀI TEST QUÉT TƯỜNG 4 Ô TỪ SÁT TƯỜNG SAU (03/12/2026) =====
// Ghi 16 byte / mẫu vào bộ đệm mượn từ Spin_BorrowBuffer (36 KB -> ~2250 mẫu = 4.5 s ở nhịp 2 ms, không tốn RAM tĩnh).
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

static void WallScan_Log_ISR(void)
{
    if (ws_logging == 0U) return;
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
    char line[160];
    uint32_t buf_bytes = 0U;
    const float v_cmd = (speed_mms > 1.0f) ? speed_mms : WALL_SCAN_DEFAULT_MMS;

    if (!imu_ready) {
        (void)MPU6500_Setup();                            // Tự khởi tạo IMU nếu đang build với APP_MAZE = 1
    }
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("\r\n#WALL_SCAN_ERROR: dong co bi khoa hoac IMU chua san sang!\r\n");
        HAL_Delay(1000U);
        return;
    }
    ws_rec_buf = (WallScanRec *)Spin_BorrowBuffer(&buf_bytes);
    ws_rec_cap = (ws_rec_buf != NULL) ? (uint16_t)(buf_bytes / (uint32_t)sizeof(WallScanRec)) : 0U;
    if (ws_rec_cap == 0U) {
        UART_Print("\r\n#WALL_SCAN_ERROR: khong muon duoc bo dem RAM!\r\n");
        HAL_Delay(1000U);
        return;
    }

    while (UART_TryRead() >= 0) {}                        // Xóa ký tự thừa trong bộ đệm nhận USART
    snprintf(line, sizeof(line),
             "\r\n=== WALL SCAN 4 CELLS (%.0f mm, v=%.0f mm/s, PID=MPROF_RUN/MODE2) ===\r\n"
             "Dat duoi xe ap sat tuong sau -> gui 1 ky tu USART (hoac che mat IR trai) de chay...\r\n",
             (double)WALL_SCAN_TEST_DIST_MM, (double)v_cmd);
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
        UART_Print("#WALL_SCAN_ABORT: xe chua nam yen tren san!\r\n");
        return;
    }
    const uint8_t prof_saved = Motion_GetProfile();
    Motion_SetProfile(MPROF_RUN);                         // Dùng trọn bộ PID & vòng ngoài MODE 2 (chạy được cả APP_MAZE 0 & 1)
    Motion_Begin();                                       // Zero gyro Z (0.5 s) + đặt gốc tại vị trí sát tường sau
    St_Beep(250U);

    const uint8_t wc_saved = wall_center;
    const uint8_t wg_saved = wall_guard;
    const uint8_t pe_saved = post_edge_enable;
    wall_center      = 1U;
    wall_guard       = 1U;
    post_edge_enable = 0U;                                // Bài đo thô từ tường sau (x0=36mm): giữ nguyên quãng encoder gốc

    ws_decim   = (v_cmd < 200.0f) ? 2U : 1U;              // >= 200 mm/s: ghi mọi chu kỳ 2 ms (500 Hz)
    ws_div     = (uint8_t)(ws_decim - 1U);                // Ghi ngay mẫu đầu ở t = 0 ms
    ws_ticks   = 0U;
    ws_rec_n   = 0U;
    ws_s0      = Robot_Distance();
    ws_h0      = Robot_Heading();
    ws_logging = 1U;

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
             "#INFO,profile=MPROF_RUN,dist_cmd_mm=%.1f,dist_meas_mm=%.1f,v_cmd_mms=%.0f,ramp_mms2=%.0f,decel_mms2=%.0f,"
             "run_ms=%lu,samples=%u,dt_ms=%u,result=%s\r\n",
             (double)WALL_SCAN_TEST_DIST_MM, (double)s_final, (double)v_cmd,
             (double)MP_RUN_RAMP_MMS2, (double)MP_RUN_DECEL_MMS2,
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
}

// ===== BÀI TEST TĂNG TỐC TỐI ĐA 5 Ô (900 mm) LÊN 4 m/s + GIẢM TỐC 3 Ô (540 mm) VỀ 0 =====
// Ghi 24 byte / mẫu vào bộ đệm mượn từ Spin_BorrowBuffer (36 KB -> ~1536 mẫu = 3.07 s ở nhịp 2 ms, không tốn RAM tĩnh).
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

        // 2. Ramp tách thành phần chung / lái theo MP->ramp_mms2 + Ramp_AccelLimit chừa STRAIGHT_PWM_HEADROOM cho lái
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
            const float c = Ramp_Wheel(c_ref, c_tgt, a_up, a_lim, &up);
            const float d = Ramp(d_ref, d_tgt, a_lim * CONTROL_DT);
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
    if (mp_n < mp_cap) {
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
    uint32_t buf_bytes = 0U;

    if (!imu_ready) {
        (void)MPU6500_Setup();
    }
    if (!motor_hw_ok || !imu_ready) {
        UART_Print("\r\n#MAX_PERF_ERROR: dong co bi khoa hoac IMU chua san sang!\r\n");
        HAL_Delay(1000U);
        return;
    }
    mp_buf = (MaxPerfRec *)Spin_BorrowBuffer(&buf_bytes);
    mp_cap = (mp_buf != NULL) ? (uint16_t)(buf_bytes / (uint32_t)sizeof(MaxPerfRec)) : 0U;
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
}

// ===== BÀI TEST DÒ TOÀN BỘ TẤT CẢ CÁC Ô TRONG MAP LẶP LIÊN TỤC (03/12/2026) =====
#define FE_GRID             33U       // Lưới tương đối 33x33 tâm (16,16): đổi gốc ở bất kỳ ô nào trong map 16x16 vẫn dư +-16 ô 4 phía
#define FE_ORIGIN           16U
#define FE_CELLS            (FE_GRID * FE_GRID)
#define FE_DIST_INF         0xFFFFU
#define FE_SENSE_BEFORE_MM  105.0f    // Đọc tường sớm 105 mm trước tâm ô (đồng bộ với MAZE_SENSE_BEFORE_MM & cung L=130)
#define FE_FRONT_FAR_IR     400.0f    // TB 2 mắt trước ở điểm đọc 105 mm: > 400 = có tường trước
#define FE_FRONT_NEAR_IR    700.0f    // TB 2 mắt trước khi đứng ở tâm ô: > 700 = có tường trước
#define FE_STOP_SHORT_MM    10.0f     // Dừng sớm 10 mm trước tâm ô có tường trước để quay tại chỗ không quệt mũi

typedef struct {
    uint8_t  walls[FE_GRID][FE_GRID];     // Bit 0..3: tường N,E,S,W; Bit 4..7: đã biết N,E,S,W
    uint8_t  visited[FE_GRID][FE_GRID];   // 1: đã đi tới ô này (hoặc ngoài biên bảo vệ)
    uint16_t dist[FE_GRID][FE_GRID];      // Khoảng cách BFS tới ô chưa thăm gần nhất
    uint16_t queue[FE_CELLS];
} FullExploreCtx;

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
#define FE_ALIGN_EVERY_TURNS      15U       // = MAZE_ALIGN_EVERY_TURNS: quay 15 lần rẽ 90 độ liên tiếp chưa áp tường mới áp tường 1 lần
#define FE_RECOVER_CELLS          5U        // = MAZE_RECOVER_CELLS: lỗi chuyển động -> quên 5 ô gần nhất + sửa hướng lưới, dò tiếp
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
    uint32_t buf_bytes = 0U;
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
    ctx = (FullExploreCtx *)Spin_BorrowBuffer(&buf_bytes);
    if ((ctx == NULL) || (buf_bytes < (uint32_t)sizeof(FullExploreCtx))) {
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
                const float front_ir = 0.5f * (IR_FL_Filt() + IR_FR_Filt());
                FE_SetEdge(ctx, rx, ry, fe_left(rh),  (uint8_t)(IR_L_MM() <= WALL_SIDE_PRESENT_MM));
                FE_SetEdge(ctx, rx, ry, fe_right(rh), (uint8_t)(IR_R_MM() <= WALL_SIDE_PRESENT_MM));
                FE_SetEdge(ctx, rx, ry, rh,           (uint8_t)(front_ir > FE_FRONT_NEAR_IR));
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
            if ((turns_since_align >= FE_ALIGN_EVERY_TURNS) && ((ctx->walls[rx][ry] & fe_wbit(rh)) != 0U)) {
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
                        FE_SetEdge(ctx, cx, cy, st_h,           (uint8_t)(0.5f * (IR_FL_Filt() + IR_FR_Filt()) > FE_FRONT_FAR_IR));
                        FE_RecCell(rec_cells, &rec_n, cx, cy);
                        if (ctx->visited[cx][cy] == 0U) {
                            ctx->visited[cx][cy] = 1U;
                            unique_cells++;
                        }

                        FE_FloodFill(ctx);
                        if ((turns_since_align >= FE_ALIGN_EVERY_TURNS) && ((ctx->walls[cx][cy] & fe_wbit(st_h)) != 0U)) {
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

void Curve_SetSpeedScale(float k)
{
    if (k < 0.5f) k = 0.5f;
    if (k > 3.0f) k = 3.0f;
    if (motion_mode == MOTION_CURVE) return;           // Không đổi bảng giữa lúc đang cua
    cv_speed_k = k;
    Curve_Params();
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
    if ((type == CURVE_SS90_WIDE) && (mp_sel == MPROF_RUN)) {
        cv_tab    = cv_vprof_wide;
        cv_prof_k = (cv_vprof_wide[0] > 1.0f) ? fminf(vt / cv_vprof_wide[0], 1.0f) : 1.0f;
    } else if (type == CURVE_SS90) {
        cv_tab    = cv_vprof;
        cv_prof_k = (cv_vprof[0] > 1.0f) ? fminf(vt / cv_vprof[0], 1.0f) : 1.0f;
    } else {
        cv_tab    = cv_vprof;
        cv_prof_k = 1.0f;
    }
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
    spin_rec_div = 0;
    spin_rec_n = 0;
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
}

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
    cv_log_div = 0;
    cv_log_n   = 0;                               // Bắt đầu ghi log
    t0 = HAL_GetTick();
    if (!Smooth_Turn_Begin(dir, approach, CURVE_CELL_MM, 0.0f, v_max_mms)) {
        cv_log_n = CURVE_LOG_N;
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
                 (result == MOTION_WALL) ? "DUNG TRUOC TUONG (IR >= WALL_TARGET_IR, khong can)" : motion_result_str[result],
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
}
#endif /* APP_OLD_TESTS */
