/**
  ******************************************************************************
  * @file    motor_char.h
  * @brief   Bài đo đặc tính động cơ + PID vận tốc (động cơ mới 6V, 70 đếm/vòng, 29/11/2026)
  *
  * Motor_Char_Sequence(tests) chạy NỐI TIẾP các bài được bật (CHAR_RUN_*: tất cả, chỉ bài 1-3 kê bánh, chỉ bài 4-5
  * trên sàn, hoặc từng bài), theo thứ tự 1 -> 5, không in gì trong lúc chạy:
  *   chờ CHAR_PREP_MS (chuẩn bị) -> còi CHAR_BEEP_MS -> bài -> còi CHAR_BEEP_MS -> chờ ... -> bài 5 -> còi
  *   -> dừng động cơ -> chờ máy tính mở cổng COM ảo (USB OTG FS, lớp CDC, PA11/PA12) -> in TOÀN BỘ dạng CSV.
  * Trong lúc chạy, ngắt TIM9 (Motor_Char_Tick, ngay sau Motor_Speed_Tick) chạy chương trình đo của bài
  * (phanh / thả trôi / PWM cố định / dốc PWM / PID vận tốc) và chỉ ghi mẫu vào RAM: số đếm encoder đúng như
  * Motor_Speed_Tick vừa đọc, duty, vận tốc đặt, gia tốc kế, gyro Z. Không dùng UART / HC-05.
  * Sau đó Motor_Char_Poll() (trong while(1)): máy tính gửi 1 ký tự bất kỳ qua USB -> in lại CSV.
  *
  * Các bài (đặt xe theo đúng thứ tự này):
  *   1 ENCODER     : xe trên GIÁ KÊ, động cơ thả trôi CHAR_ENC_TIME_MS: quay tay mỗi bánh đúng 10 vòng giữa 2 tiếng
  *                   còi -> kiểm ENCODER_CPR (~10 x ENCODER_CPR đếm, 140 từ khi đổi TI12 01/12/2026)
  *   2 SWEEP       : GIÁ KÊ. Dốc PWM 0 -> 50% -> 0 (ma sát tĩnh), 10 mức PWM mỗi chiều -> PWM - vận tốc, Ks + Kf.v
  *                   (không tải), vận tốc tối đa, lệch 2 bánh
  *   3 STEP_STAND  : GIÁ KÊ. Bước PWM CHAR_STEP_STAND_PCT1/2 (50% rồi 100%), mỗi bước xong phanh -> tau, gia tốc, phanh (không tải)
  *   (khoảng chuẩn bị trước bài 4: bê xe xuống SÀN, chừa >= 1.5m đường thẳng phía trước)
  *   4 STEP_FLOOR  : SÀN. Như 3 nhưng duty mỗi bánh = feedforward cho CHAR_STEP_FLOOR_MMS1/2 (400 rồi 900 mm/s),
  *                   mỗi bước dừng khi đi được CHAR_STEP_DIST_MM -> gia tốc / phanh có tải, tau có tải
  *   5 PID         : SÀN. PID vận tốc qua các mức CHAR_PID_SPEEDS (CHAR_AUTO_GAINS: dùng hệ số đề xuất từ bài 2 + 4;
  *                   bài 2 không chạy trong lượt này thì không có đề xuất -> dùng hệ số trong pid.c)
  * Bê xe lên / xuống làm IMU khóa động cơ ("bị nhấc"): bài chỉ bắt đầu khi xe đã nằm yên ~1s (chờ tối đa
  * CHAR_READY_MAX_MS, không được thì bỏ bài: 3 tiếng bíp ngắn thay cho 2 tiếng 0.3s).
  * Hệ số đề xuất: Ks, Kf (bài 5 có tải, không có thì bài 2), Ka = Kf x tau, Kp = CHAR_KP_PER_KF x Kf, Ki = CHAR_KI_PER_KF x Kf / tau
  * (tau từ bài 4, không có thì bài 3). Chỉ nạp vào RAM; chép vào pid.c bằng tay sau khi xem kết quả.
  * Máy tính: tools/motor_char_report.py --port COMx (lưu CSV, tạo báo cáo HTML). Quy trình: docs/motor-characterization.md
  * Chặn luồng chính: KHÔNG dùng lúc chạy mê cung.
  ******************************************************************************
  */
#ifndef MOTOR_CHAR_H
#define MOTOR_CHAR_H

#include "main.h"
#include <stdint.h>

#define CHAR_TEST_ENCODER      1U
#define CHAR_TEST_SWEEP        2U
#define CHAR_TEST_STEP_STAND   3U
#define CHAR_TEST_STEP_FLOOR   4U
#define CHAR_TEST_PID          5U
#define CHAR_N_TESTS           5U

/* Chọn bài cho Motor_Char_Sequence(tests): bit (k - 1) = bài k. Bài tắt thì bỏ hẳn (không chờ, không còi, không in) */
#define CHAR_RUN(test)         (1U << ((test) - 1U))
#define CHAR_RUN_ENCODER       CHAR_RUN(CHAR_TEST_ENCODER)
#define CHAR_RUN_SWEEP         CHAR_RUN(CHAR_TEST_SWEEP)
#define CHAR_RUN_STEP_STAND    CHAR_RUN(CHAR_TEST_STEP_STAND)
#define CHAR_RUN_STEP_FLOOR    CHAR_RUN(CHAR_TEST_STEP_FLOOR)
#define CHAR_RUN_PID           CHAR_RUN(CHAR_TEST_PID)
#define CHAR_RUN_STAND         (CHAR_RUN_ENCODER | CHAR_RUN_SWEEP | CHAR_RUN_STEP_STAND)   /* Bài 1-3: kê bánh */
#define CHAR_RUN_FLOOR         (CHAR_RUN_STEP_FLOOR | CHAR_RUN_PID)                        /* Bài 4-5: trên sàn */
#define CHAR_RUN_ALL           (CHAR_RUN_STAND | CHAR_RUN_FLOOR)

/* Trình tự */
#define CHAR_PREP_MS           5000U    /* Chuẩn bị trước mỗi bài (đặt xe, bỏ tay ra) */
#define CHAR_BEEP_MS           300U     /* Còi lúc bắt đầu và lúc kết thúc mỗi bài */
#define CHAR_SKIP_BEEP_MS      100U     /* Bỏ bài (xe vẫn bị khóa): 3 tiếng ngắn chừng này */
#define CHAR_READY_MAX_MS      15000U   /* Hết chuẩn bị mà xe còn bị khóa: chờ thêm tối đa chừng này */
#define CHAR_AUTO_GAINS        1        /* 1: trước bài 5 nạp hệ số đề xuất (RAM), 0: dùng hệ số trong pid.c */
#define CHAR_USB_TIMEOUT_MS    1000U    /* In CSV: máy tính không đọc trong chừng này -> dừng in, chờ xin lại */

/* Bộ nhớ log: CHAR_LOG_SIZE mẫu riêng + mượn bộ đệm Gyro_Spin_Calibrate (36 KB = 2250 mẫu), 16 byte / mẫu */
#define CHAR_LOG_SIZE          2400U    /* 37.5 KB. Cả 5 bài cần tối đa ~4500 mẫu */
#define CHAR_IMU_DIV           32       /* Gia tốc kế ghi (thô - mốc đầu bài) / 32: 7.8 mg / đơn vị, +-1 g */

/* An toàn khi chạy trên sàn (bài 4, 5) */
#define CHAR_FLOOR_MAX_MM      1200.0f  /* Tổng quãng đường (tâm xe) vượt mức này -> phanh, hủy bài */
#define CHAR_WALL_STOP_IR      1000.0f  /* Đang chạy tới mà mắt trước (thang IRFR) vượt mức này -> phanh, hủy bài.
                                           Chỉ là chặn cuối: ở >1 m/s không kịp dừng trước tường, phải chừa đường trống */
/* Bài 1 ENCODER */
#define CHAR_ENC_TIME_MS       15000U   /* Thời gian quay tay */
#define CHAR_ENC_DECIM         50U      /* 1 mẫu / 100ms */
/* Bài 2 SWEEP */
#define CHAR_SWEEP_RAMP_PCT    50U      /* Dốc đo ma sát tĩnh: 0 -> chừng này % PWM_MAX -> 0 */
#define CHAR_SWEEP_RAMP_MS     1500U    /* Thời gian mỗi nửa dốc */
#define CHAR_SWEEP_LEVELS      10U      /* Số mức PWM mỗi chiều: PWM_MAX x k / CHAR_SWEEP_LEVELS */
#define CHAR_SWEEP_HOLD_MS     500U     /* Giữ mỗi mức (nửa sau dùng đo vận tốc xác lập) */
#define CHAR_SWEEP_DECIM       10U      /* 1 mẫu / 20ms (bài dài ~14.4s) */
/* Bài 3, 4 STEP (1 mẫu / 2ms) */
#define CHAR_STEP_HOLD_STAND_MS 400U    /* Bài 3 (kê bánh): mỗi bước PWM */
#define CHAR_STEP_STAND_PCT1   50U      /* Bài 3: bước 1, 2 = chừng này % PWM_MAX */
#define CHAR_STEP_STAND_PCT2   100U
#define CHAR_STEP_HOLD_MS      800U     /* Bài 4 (sàn): mỗi bước PWM tối đa chừng này */
#define CHAR_STEP_DIST_MM      500.0f   /* Bài 4: mỗi bước PWM dừng khi đi được chừng này */
/* Bài 4: vận tốc nhắm của 2 bước (mm/s), duty mỗi bánh = feedforward Ks + Kf x v của PID (vẫn hở vòng). 30/11/2026:
 * động cơ mới không tải ~3.3 m/s ở 100%, bước 50% (~1.5 m/s) chưa kịp ổn định trong CHAR_STEP_DIST_MM nên không đo
 * được tau trên sàn; cùng 1 duty cho 2 bánh thì ở duty thấp xe quay vòng (Ks trái ~2 lần phải). 400 / 900 mm/s ~ 20 /
 * 35% duty */
#define CHAR_STEP_FLOOR_MMS1   400
#define CHAR_STEP_FLOOR_MMS2   900
/* Bài 5 PID (1 mẫu / 2ms) */
#define CHAR_PID_STAGE_MS      350U     /* Mỗi mức vận tốc */
#define CHAR_PID_SPEEDS        { 200, 400, 600, 300, 0, -300, 0 }   /* mm/s, bị kẹp ở MAX_SPEED_MMS */
#define CHAR_SETTLE_BAND_MMS   40.0f    /* Ngưỡng "đã ổn định" (vận tốc encoder cửa sổ 40ms: 1 đếm = 16 mm/s với 140 đếm/vòng) */
/* Phân tích */
#define CHAR_MOVE_MIN_MMS      20.0f    /* Mức có vận tốc dưới chừng này coi như bánh chưa quay (không đưa vào khớp) */
#define CHAR_KP_PER_KF         3.0f     /* Đề xuất Kp = Kf x số này. 29/11/2026: 3 (so trên mô phỏng có mô hình từ số đo
                                           kê bánh, xem pid.c); bộ của động cơ cũ đã kiểm trên xe là 1 (Kp 5 / Kf ~5) */
#define CHAR_KI_PER_KF         1.0f     /* Đề xuất Ki = Kf / tau x số này (bằng quy tắc cũ Ki = Kp / tau khi Kp = Kf) */

void    Motor_Char_Tick(void);              /* Ngắt TIM9, ngay sau Motor_Speed_Tick(). Không làm gì khi không đo */
void    Motor_Char_Sequence(uint8_t tests); /* Chặn: các bài được bật trong tests (CHAR_RUN_*) theo thứ tự 1 -> 5,
                                               rồi chờ máy tính mở cổng COM USB và in CSV */
void    Motor_Char_Poll(void);              /* Gọi liên tục trong while(1): máy tính gửi 1 ký tự qua USB -> in lại */
uint8_t Motor_Char_Running(void);           /* Bài đang chạy (1-5), 0 = không chạy */
/* Cho bài test khác (Curve_Test, pid.c) mượn bộ đệm ch_log (CHAR_LOG_SIZE x 16 byte) khi không có bài nào đang chạy.
   NULL nếu đang chạy. Số liệu motor_char chưa in lại sẽ bị ghi đè */
void *Motor_Char_BorrowBuffer(uint32_t *bytes);

#endif /* MOTOR_CHAR_H */
