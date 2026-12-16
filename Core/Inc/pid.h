/**
  ******************************************************************************
  * @file    pid.h
  * @brief   Động cơ (DRV8833 kiểu đẩy/phanh) + encoder + PID vận tốc 2 bánh + bài test PID
  ******************************************************************************
  */
#ifndef PID_H
#define PID_H

#include "main.h"
#include "app_config.h"     // APP_MAZE, APP_TESTS, APP_TEST_*, APP_OLD_TESTS
#include <stdbool.h>        // bool (Motion_GetSideWallConfirmed)

// Bài test độc lập tạm mượn ngắt TIM9 (chạy được cả khi APP_MAZE = 1): main.c / robot_hsm.c chạy Motor_Speed_Tick thay
// cho HSM khi cờ này bật. APP_TESTS = 0: không có cờ, TEST_OVR_ACTIVE() luôn 0 (nhánh test bị bỏ lúc dịch)
#if APP_TESTS
extern volatile uint8_t test_override_isr;
#define TEST_OVR_ACTIVE()     (test_override_isr != 0U)
#else
#define TEST_OVR_ACTIVE()     (0)
#endif

// ===== PID VẬN TỐC ĐỘNG CƠ =====  (CONTROL_DT = 2ms nằm trong main.h)
// Đường kính HIỆU DỤNG từng bánh (mm): bánh cao su bị nén dưới sức nặng xe nên lăn nhỏ hơn 30mm danh định.
// Đo ngày 09/10/2026 (6 lần đi thẳng 1m): xe báo 998.8mm mà thực tế ~970mm (thiếu 3cm)
//   -> trung bình 30 x 970/998.8 = 29.13; gyro giữ thẳng mà encoder báo quay trái ~5.4 độ/m
//   -> bánh phải nhỏ hơn bánh trái ~0.72%
// Chỉnh tiếp: đi thiếu/thừa -> nhân CẢ 2 với (quãng đường thật / quãng đường xe báo);
//   lệch 2 bánh (gyro giữ thẳng mà bánh phải đi nhiều hơn x%) -> trái nhân (1 + x/200), phải nhân (1 - x/200)
// 12/12/2026: hiệu chỉnh từ 2 lượt Wall_Scan_4Cells_Test liên tiếp (8/8 cặp cạnh trái/phải, lên/xuống cho chu kỳ
//   2 ô = 381.6 mm thay vì 360.0 mm -> dư +6.0 %): 30.0 x 360.0 / 381.6 = 28.30 mm (hiệu dụng lăn trên sàn)
// 15/12/2026: hiệu chỉnh từ 2 lượt Wall_Scan cột đơn liên tiếp (4 chuỗi L1/R1/L2/R2 ở 28.30 mm cho chu kỳ 174.60 +- 0.20 mm/ô
//   thay vì 180.0 mm -> thiếu -3.00 %, -5.40 mm/ô): 28.30 x 180.0 / 174.60 = 29.17 mm -> đặt 29.15 mm
#define WHEEL_DIAMETER_L      29.15f
#define WHEEL_DIAMETER_R      29.15f
// Động cơ mới (29/11/2026, người dùng: 70 xung / vòng). Là số TIM3/TIM2 đếm được khi bánh quay 1 vòng ở chế độ
// encoder hiện tại. 01/12/2026 người dùng đổi CubeMX sang TIM_ENCODERMODE_TI12 (đếm cả 2 cạnh của 2 kênh A, B;
// trước: TI1, chỉ kênh A = 70) -> 140. Kiểm trên giá kê cùng ngày: ở mọi mức duty vận tốc báo ra gấp 2.0 lần các lần
// đo trước (PWM_MAX: 6720 / 7627 so với 3374 / 3757 mm/s), tau không đổi -> đúng gấp đôi số đếm, không phải động cơ
// nhanh hơn. Bài 1 (Motor_Char_Sequence): quay tay bánh đúng 10 vòng phải ra ~10 x ENCODER_CPR
#define ENCODER_CPR           140.0f          // Số đếm encoder / 1 vòng bánh (TI1: 70; động cơ cũ 700)
#define MM_PER_COUNT_L        (3.14159265f * WHEEL_DIAMETER_L / ENCODER_CPR)
#define MM_PER_COUNT_R        (3.14159265f * WHEEL_DIAMETER_R / ENCODER_CPR)
// Vận tốc đo = quãng đường của SPEED_WIN_TICKS chu kỳ 2ms gần nhất / thời gian đó, rồi lọc SPEED_LPF_ALPHA.
// 140 đếm/vòng (TI12): 1 đếm trong 2ms = ~328 mm/s; cửa sổ 10 (20ms) + lọc 0.3: 1 đếm = 33 mm/s, trễ ~14ms.
// (Lúc chọn cửa sổ 10 là 70 đếm/vòng: 1 đếm = 66 mm/s, nhiễu ~8-23 mm/s - tính lượng tử, chưa đo; giờ nhiễu còn ~1/2.)
// 1 = lấy hiệu 1 chu kỳ như động cơ cũ
#define SPEED_WIN_TICKS       10
#define SPEED_LPF_ALPHA      0.3f            // Hệ số lọc thông thấp vận tốc đo (0..1, nhỏ = lọc mạnh)
// BỘ QUAN SÁT VẬN TỐC alpha-beta (12/12/2026, kế hoạch tối ưu vòng vận tốc: so A/B với cửa sổ trượt; ghi đè bằng -D).
//   0: cửa sổ SPEED_WIN_TICKS (MPROF_RUN trên 600 mm/s: MP_RUN_SPEED_WIN_TICKS) + lọc SPEED_LPF_ALPHA như cũ
//   1: mỗi bánh ước lượng vị trí x và vận tốc v: dự đoán x += v dt + a_ref dt^2 / 2, v += a_ref dt (a_ref = gia tốc
//      ramp vận tốc đặt của chu kỳ vừa đo), sửa theo r = x_encoder - x_dự_đoán: x += VEL_OBS_ALPHA r, v += VEL_OBS_BETA r / dt.
//      Bỏ bước nhảy đổi cửa sổ ở 600 mm/s. Mô phỏng mở (scratchpad obs_sim.py: bánh bám trễ bậc 1 15-60 ms, lượng tử
//      0.635 mm / đếm): nhiễu xác lập như cửa sổ (RMS 300 mm/s: 11.3 / 10.8; 1500 mm/s: 12.2 / 13.3), sai số lúc ramp
//      MODE 2 (5000 / 4500 mm/s^2) nhỏ hơn ~3 lần (RMS 15 / 47 mm/s). Lợi ích CHỈ nhờ a_ref: bỏ a_ref thì như cũ (54);
//      phần gia tốc thật khác a_ref (kẹt, trượt, va, PWM bão hòa) vẫn trễ (ALPHA / BETA - 0.5) dt = 13 ms như cửa sổ.
//      Không sửa sai số xác lập +10..20 mm/s của Lần 12: đó là feedforward Ks dư, không phải trễ đo. CHƯA chạy trên xe
#ifndef USE_VEL_OBSERVER
#define USE_VEL_OBSERVER      0
#endif
// Cực kép z = 0.75 (tắt dần 7 ms): ALPHA = 1 - z^2, BETA = (1 - z)^2. Mô phỏng z 0.60 .. 0.85: 0.70 - 0.75 sai số nhỏ nhất
#define VEL_OBS_ALPHA         0.4375f
#define VEL_OBS_BETA          0.0625f
// CHỐNG TRƯỢT BÁNH (12/12/2026, kế hoạch nâng cấp quỹ đạo mục 2.2; khung, mặc định TẮT, ghi đè bằng -D):
// Traj_Observer_Step_2ms() (ngắt TIM9, sau vòng ngoài) so tốc độ quay theo encoder w_enc = (vR - vL) / TRACK_WIDTH_MM với
// gyro (heading_rate_f). Gyro qua thêm 1 tầng trễ SLIP_ENC_LAG_S (bù trễ cửa sổ vận tốc encoder), rồi cả 2 qua cùng bộ lọc
// SLIP_TAU_S. |hiệu| > SLIP_DPS_MIN + SLIP_FRAC x |w_gyro| liên tục SLIP_HOLD_MS -> ĐANG TRƯỢT: gia tốc đặt của ramp (chung,
// lệch; phần lái khẩn cấp của Wall_Avoid giữ nguyên) x SLIP_ACCEL_SCALE và đóng băng khâu I của PID vận tốc 2 bánh. Hết
// sau SLIP_RELEASE_MS sạch. KHÔNG đụng PWM: chỉ đổi gia tốc vận tốc đặt + khâu I. Chỉ xét khi ĐI THẲNG (cả chéo), đã vào
// đoạn thẳng SLIP_SETTLE_MS và |v tâm| >= SLIP_V_MIN_MMS (cua, quay tại chỗ, căn tường, lùi áp tường: tắt). Mô phỏng 13
// mê cung (không có trượt dọc) khi xét cả cua: báo nhầm 5-18 lần / mê cung, trong cung MODE 2 540-800 mm/s tốc độ quay
// encoder = 1.5-1.8 x gyro (bánh trượt ngang) và 20-40 ms đầu đoạn thẳng ngay sau cua. GIỚI HẠN: 2 bánh trượt như nhau
// (tăng tốc / phanh gắt thẳng) không tạo hiệu tốc độ quay -> không thấy; chỉ bắt được trượt lệch 1 bánh. Ngưỡng chưa đo
#ifndef USE_SLIP_GUARD
#define USE_SLIP_GUARD        0
#endif
#define SLIP_ENC_LAG_S        0.009f          // Trễ cửa sổ vận tốc 10 chu kỳ: (10 - 1) / 2 x 2 ms
#define SLIP_TAU_S            0.02f           // Lọc chung 2 tín hiệu tốc độ quay (s)
#define SLIP_DPS_MIN          40.0f           // Ngưỡng hiệu tốc độ quay tối thiểu (độ/s)
#define SLIP_FRAC             0.25f           // + phần tỉ lệ theo |tốc độ quay gyro|
#define SLIP_HOLD_MS          20              // Vượt ngưỡng liên tục chừng này mới coi là trượt
#define SLIP_RELEASE_MS       60              // Dưới ngưỡng liên tục chừng này thì thôi
#define SLIP_V_MIN_MMS        150.0f
#define SLIP_SETTLE_MS        100             // Bỏ qua chừng này đầu mỗi đoạn thẳng (quá độ quay lúc ra cua)
#define SLIP_ACCEL_SCALE      0.85f           // Hệ số gia tốc ramp khi đang trượt
// Không giới hạn điện áp 6V nữa (04/12/2026): cho phép xuất tối đa 100% duty = PWM_PERIOD (= 3000, full áp pin MOTOR_SUPPLY_V)
#define PWM_ARR               2999            // = ARR của TIM1 và TIM5 (version1.ioc)
#define PWM_PERIOD            (PWM_ARR + 1)   // CCR = PWM_PERIOD: chân ở mức cao 100%
#define MOTOR_RATED_V         MOTOR_SUPPLY_V  // Bỏ giới hạn 6V -> dùng toàn bộ áp nguồn
#define MOTOR_SUPPLY_V        8.3f            // Điện áp pin 2S lúc đầy (người dùng, 29/11/2026)
#define PWM_MAX               PWM_PERIOD      // Duty tối đa 100% (= 3000; trước giới hạn 6V = 2168)
// Các số "~550 mm/s ở PWM_MAX" / "~470 PWM" trong comment cũ là của động cơ cũ (700 số đếm/vòng, duty tới 100%).
// Động cơ mới: ~3300-3700 mm/s không tải ở PWM_MAX, trên sàn Ks 384/292, quay tại chỗ thêm ~650 PWM/bánh (ROT_*).
// Ks/Kf/Ka/Kp/Ki (pid.c) đã đo lại cho động cơ mới trên sàn (motor_char.c, 30/11/2026)
// Giới hạn vận tốc đặt của Motor_SetSpeed / quay / giữ hướng (mm/s). Move_Straight KHÔNG bị giới hạn bởi số này
// (xem STRAIGHT_PWM_HEADROOM). 600 -> 2000 (30/11/2026, người dùng): động cơ mới trên sàn tới ~2600 mm/s (bánh trái,
// chừa 200 PWM) khi pin như lúc đo, ~2000 khi pin tụt 20% (mô hình từ docs/motor-data, chưa chạy thật tới đó)
#define MAX_SPEED_MMS         2000.0f
// ===== TEST PID (PID_Test) =====
#define PID_TEST_STAGES       5               // Số bước thử, vận tốc từng bước ở mảng pid_test_speeds[]
#define PID_TEST_STAGE_LEN    200             // Số mẫu mỗi bước (200 x 2ms = 0.4s)
#define PID_LOG_SIZE          (PID_TEST_STAGES * PID_TEST_STAGE_LEN)  // 1000 mẫu x 12 byte = 12KB RAM
#define PID_SETTLE_BAND       20.0f           // Ngưỡng coi là đã ổn định (mm/s). Động cơ cũ (700/vòng): nhiễu encoder ~±12 mm/s.
                                              // 70/vòng: nhiễu lớn hơn nhiều, phải đo lại trước khi tin số "t_od"
#define MAX_ACCEL_MMS2        3500.0f         // Gia tốc tối đa khi đổi vận tốc đặt (mm/s^2, nâng từ 2000 -> 3500 ngày 07/12/2026, < 4000 ngưỡng trượt bánh)
// Lúc TĂNG |vận tốc đặt|, ramp còn bị giới hạn để Ks + Kf|v| + I + Ka a <= PWM_MAX - STRAIGHT_PWM_HEADROOM
// (Ramp_AccelLimit, pid.c; cùng 1 giới hạn cho 2 bánh để đi thẳng không lệch). Động cơ mới trên sàn Ka ~0.42:
// 2000 mm/s^2 cần ~850 PWM -> từ ~1200 mm/s (bánh trái) ramp 2000 làm bão hòa PWM, mất chỗ để giữ hướng.
// Dưới ~1200 mm/s giới hạn này không tác dụng (cua, quay, mê cung như cũ). Hết PWM: vận tốc đặt đứng lại
// Driver kiểu IN1/IN2: GPIO nối IN1, chân PWM nối IN2
// Cả IN1 và IN2 đều là PWM trên cùng 1 timer -> mỗi chu kỳ là đẩy/phanh (slow decay) ở CẢ 2 chiều
// (CubeMX: PB0 = TIM1_CH2N, PA3 = TIM5_CH4)
#define MOTOR_L_IN1_CCR       (TIM1->CCR2)    // Trái: IN1 = PB0 (TIM1 CH2N)
#define MOTOR_L_IN2_CCR       (TIM1->CCR3)    //       IN2 = PB1 (TIM1 CH3N)
#define MOTOR_R_IN1_CCR       (TIM5->CCR4)    // Phải: IN1 = PA3 (TIM5 CH4)
#define MOTOR_R_IN2_CCR       (TIM5->CCR3)    //       IN2 = PA2 (TIM5 CH3)
// Mạch này: IN1 = 0, IN2 = PWM là chạy tới -> duty dương = chạy tới
// Đổi thành -1 nếu bánh quay lùi khi duty dương
#define MOTOR_L_SIGN          (1)
#define MOTOR_R_SIGN          (1)
// Đổi thành -1 nếu xe chạy tới mà vận tốc đo ra âm
#define ENC_L_SIGN            (1)
#define ENC_R_SIGN            (1)

// ===== VÒNG NGOÀI: ĐI THẲNG (ENCODER) + GIỮ HƯỚNG / QUAY (GYRO) =====
// Kích thước xe (đo 10/10/2026): mép trong 2 bánh cách nhau 72mm, mép ngoài 80mm (bánh rộng 4mm)
//   -> tâm 2 bánh cách nhau (72 + 80) / 2 = 76mm. Xe dài 100mm, trục bánh (điểm giữa 2 bánh) cách 1 đầu xe 30mm
//   -> điểm xa trục nhất cách 70mm theo chiều dọc; quay tại chỗ quét bán kính ~sqrt(70^2 + 40^2) = 81mm
//   (nếu thân rộng 80mm tới tận đầu xe; ô mê cung 180mm, tường 12mm -> nửa lối đi 84mm: còn ~3mm)
// TRACK_WIDTH chỉ đổi tốc độ quay -> chênh tốc 2 bánh (tốc độ quay / độ mạnh sửa hướng); góc cuối do GYRO quyết định,
// sai vài mm không làm lệch góc. Gyro đặt ở đâu trên xe cũng đo cùng 1 tốc độ quay (vật rắn)
#define TRACK_WIDTH_MM        76.0f           // Khoảng cách giữa tâm 2 bánh (mm)
                                              // (chỉ ảnh hưởng tốc độ quay/sửa hướng, góc cuối cùng do gyro quyết định)
// Hướng xe = YAW_SCALE * yaw_angle, dương = quay trái. Chiều của yaw chỉnh bằng YAW_SIGN trong mpu6500.h
// (sai dấu: quay tại chỗ / cua lệch > MOTION_ABORT_DEG thì tự dừng và báo lỗi; đi thẳng không còn hủy theo lệch hướng)
// Hiệu chỉnh độ nhạy gyro (MPU6500 sai số tới +-3%: 4 lần quay 90 có thể lệch thật tới ~10 độ dù xe tưởng đúng).
// Cách chỉnh: chạy Rectangle_Test, đo góc THẬT xe đã quay tổng cộng (4 lần quay phải = 360 nếu đúng)
//   YAW_SCALE mới = YAW_SCALE cũ x (góc thật / 360). Ví dụ xe về chỗ cũ mà mũi còn lệch trái 7 độ
//   (mới quay thật 353) -> YAW_SCALE = 1.0 x 353/360 = 0.981
// Hoặc TỰ ĐỘNG: Gyro_Spin_Calibrate(10) - xe tự quay 10 vòng, lấy tường làm mốc, tính và áp dụng ngay
// (biến yaw_scale), in số mới để chép vào đây (mất khi reset nếu không chép)
#define YAW_SCALE             1.0000f   // 07/12/2026: đã tách riêng YAW_SCALE_LEFT / YAW_SCALE_RIGHT trong mpu6500.h
                                        // (nhân trực tiếp lúc tích phân), giữ YAW_SCALE = 1.0 làm hệ số phụ cho Gyro_Spin_Calibrate
// Gyro_Spin_Calibrate: quay tại chỗ, mỗi lần mũi xe đối diện tường thì IR trước (FL+FR) đạt đỉnh = đúng 1 vòng
// thật. So góc gyro giữa đỉnh vòng đầu và vòng cuối với N x 360 độ -> độ nhạy gyro (quán tính không ảnh hưởng:
// chỉ lấy vị trí các đỉnh lúc đang quay đều, không dùng chỗ dừng)
#define SPIN_CAL_DPS          150.0f          // Tốc độ quay (độ/s)
#define SPIN_CAL_DECIM        5               // Ghi 1 mẫu / 5 chu kỳ 2ms (10ms ~ 1.5 độ ở 150 độ/s)
#define SPIN_CAL_MAX          3000            // Số mẫu tối đa (12 byte/mẫu = 36KB, đủ cho 10 vòng)
#define SPIN_CAL_MIN_CONTRAST 100.0f           // Đỉnh IR phải cao hơn nền ít nhất chừng này (số ADC) mới tin
#define SPIN_CAL_WINDOW_DEG   45.0f           // Tìm đỉnh vòng sau trong +-45 độ quanh chỗ dự kiến
#define MOVE_SPEED_MMS        250.0f          // Vận tốc đi thẳng mặc định (Rectangle_Test, ví dụ trong main)
#define MOVE_DECEL_MMS2       1000.0f         // Gia tốc hãm dùng để tính điểm giảm tốc (< MAX_ACCEL_MMS2 để bánh kịp bám)
#define MOVE_TOL_MM           2.0f            // Sai số quãng đường chấp nhận
// ĐI THẲNG KHÔNG GIỚI HẠN TỐC ĐỘ (người dùng 18/10/2026): Move_Straight chạy đúng tốc độ đặt, chỉ bị chặn bởi sức
// động cơ (~550 mm/s ở PWM_MAX theo số đo PID_Test, phụ thuộc pin). Đặt quá sức động cơ thì 2 bánh cùng hết PWM ->
// không còn chỗ lệch tốc 2 bánh để giữ hướng (mô phỏng 1000 mm/s: lệch ngang 43mm, quệt tường bên). Nên: bánh nào
// còn < STRAIGHT_PWM_HEADROOM tới PWM_MAX thì hạ trần vận tốc về tốc độ thật đang chạy, hết bão hòa thì nâng trần lại
// dần theo STRAIGHT_VLIM_RISE_MMS2. Trần không xuống dưới STRAIGHT_VLIM_MIN_MMS -> đặt <= số đó chạy y như trước
#define STRAIGHT_PWM_HEADROOM 200             // PWM chừa cho khâu sửa hướng + PID (> rung PWM đo được ~104/chu kỳ)
// Sàn của trần trên, cũng là ngưỡng "đặt nhanh hơn mức chắc chắn chạy tới" của Wall_SpeedLimit và tốc độ tính giới
// hạn thời gian đoạn thẳng. Trước 30/11/2026 là MAX_SPEED_MMS (600); tách ra khi nâng MAX_SPEED_MMS
#define STRAIGHT_VLIM_MIN_MMS 600.0f
#define STRAIGHT_VLIM_RISE_MMS2 300.0f        // BASE / SEARCH (MODE 1/3): nâng trần lại chậm để không vọt bão hòa
#ifndef MP_RUN_VLIM_RISE_MMS2
#define MP_RUN_VLIM_RISE_MMS2   500.0f        // MODE 2 (MPROF_RUN/MAX): hồi nhanh hơn sau xung lái (Ka*500 = +130 PWM < 200 headroom)
#endif
// PD GIỮ HƯỚNG (gyro MPU6500): dùng khi đi thẳng và khi đứng giữ hướng (Move_Straight với tốc độ 0).
// Ra tốc độ sửa hướng w (độ/s) -> 2 bánh +-w*TRACK_WIDTH/2:
//   w = KP*lệch - KD*tốc độ quay (gyro, lọc thông thấp HEADING_D_TAU_S)
//   P kéo về hướng đích, D hãm lúc đang quay về -> không vọt lố. Không dùng I: lệch xác lập do 2 bánh
//   không đều = (tốc độ quay gây lệch) / KP, rất nhỏ (bánh lệch 1% @250mm/s: ~0.1 độ)
// Lịch sử: 09/10/2026 bỏ D vì xe giật: gyro Z rung ~6 độ/s (do chỗ kẹt bánh trái, nay đã sửa) đi thẳng
// vào vận tốc đặt mỗi 2ms, khâu Ka của PID vận tốc nhân thành PWM nhảy. Nay D dùng tốc độ quay ĐÃ LỌC.
// 10/10/2026 P 10 -> PD 20/0.5 (mô phỏng code thật, động cơ khớp PID_Test sau khi sửa bánh):
//   va lệch 5 độ giữa đường: đỉnh 4.3 -> 3.1 độ, về +-0.5 độ sau 240 -> 150 ms, không vọt lố;
//   bánh trái to hơn 1%: lệch ngang 3.3 -> 1.7 mm/m; PWM thay đổi mỗi 2ms 49 -> 51 (gyro rung 6 độ/s: 66)
//   Đứng giữ hướng, xoay tay 3..270 độ: về trong 0.02..1 s, lệch cuối < 0.25 độ, không rung tại chỗ
// LƯU Ý: PD chỉ giữ đúng hướng GYRO BÁO. Xe lệch đều mà gyro báo thẳng (vd lệch dần sau mỗi lần quay
//   180/360 độ) là sai ĐỘ NHẠY gyro -> chỉnh YAW_SCALE (Gyro_Spin_Calibrate), tăng KP/KD không sửa được
#define HEADING_KP            20.0f           // (độ/s) / độ lệch
#define HEADING_KD            0.5f            // (độ/s) / (độ/s)
#define HEADING_D_TAU_S       0.010f          // Lọc thông thấp tốc độ quay cho khâu D (s). 14/12/2026: 0.02 -> 0.01 (MPU6500 đã có DLPF 41 Hz, giảm 10 ms trễ pha khâu D)
#define HEADING_MAX_DPS       90.0f           // Giới hạn tốc độ sửa hướng khi đi thẳng
// KHÂU TÍCH PHÂN GIỮ HƯỚNG KHI ĐI THẲNG (12/12/2026, yêu cầu lệch hướng thật trên đường thẳng < 1 độ). Sim 13 mê cung:
//   lệch > 1 độ gần như chỉ lúc tăng tốc (lệch về phải) / phanh (lệch về trái): 2 bánh bám tốc độ trễ khác nhau tạo
//   một vận tốc quay kéo dài ~20-25 độ/s, PD chỉ có P (Kp 20) nên lệch tĩnh = nhiễu / Kp ~ 1-1.3 độ. Khâu I học phần
//   nhiễu đó. Tích sai số hướng GỒM góc cân giữa (không chống lại Wall_CenterOffset); đứng yên khi đang né tường hoặc
//   |sai số| > HEADING_I_ERR_MAX_DEG (ra cung còn lệch lớn: để PD lo, tránh vọt lố); về 0 khi rời chế độ đi thẳng
#ifndef HEADING_KI
#define HEADING_KI            150.0f          // (độ/s) / (độ.s)
#endif
#define HEADING_I_MAX_DPS     40.0f           // Kẹp phần tích phân (độ/s)
#define HEADING_I_ERR_MAX_DEG 3.0f            // Chỉ tích khi |sai số hướng| dưới mức này (độ)
// FEEDFORWARD PHẦN QUAY (vi sai 2 bánh, 30/11/2026, Curve_Test trên xe thật: cuối mỗi cung xe ngừng quay sớm, hụt 10-15
// độ, mất ~0.5 s mới bù xong; quay tại chỗ cần PWM ~1000-1400 mỗi bánh trong khi mô hình đi thẳng chỉ ra 350-520).
// Ks/Kf/Ka của từng bánh đo khi ĐI THẲNG (cả 2 bánh cùng chiều). Khi thân xe QUAY khác ở 2 điểm:
//   - quán tính quay nhỏ hơn: Ka áp cho phần vi sai (gia tốc lái) chỉ còn ROT_KA_FACTOR lần. Ka đủ thì cuối cung (phần
//     lái giảm tốc) đẩy quá tay -> thân ngừng quay sớm
//   - ma sát chống quay (lốp miết / vật trượt dưới thân bị kéo ngang): thêm +-ROT_FRICTION_PWM x g mỗi bánh, g = q /
//     sqrt(v^2 + q^2 + ROT_FRICTION_V0_MMS^2), q = tốc độ quay x ROT_FRICTION_LEVER_MM (vận tốc ngang của điểm trượt),
//     v = vận tốc tâm xe -> quay tại chỗ: ~đủ ROT_FRICTION_PWM; đi thẳng sửa hướng nhỏ: gần 0
// Mô phỏng (scratchpad charsim, mô hình xe có quán tính quay x0.3 + ma sát chống quay 650 PWM/bánh): tái hiện đúng xe
// thật (lệch max 12.6 độ, hình dạng như log). Số đo từ 1 log, CHƯA kiểm trên xe. ROT_KA_FACTOR 1 + ROT_FRICTION_PWM 0
// = như cũ
// 11/12/2026: bọc #ifndef để build bản thử bằng -D (vd -DROT_FRICTION_PWM=0.0f) mà không sửa file, khi tìm nguyên nhân
// xe rung sau cua / quay đầu (nghi bù ma sát quay 650 đo trên động cơ + khung cũ quá tay khi xe gần đứng yên)
#ifndef ROT_KA_FACTOR
#define ROT_KA_FACTOR         0.3f            // Ka phần quay / Ka đi thẳng
#endif
#ifndef ROT_FRICTION_PWM
#define ROT_FRICTION_PWM      300.0f          // PWM thêm mỗi bánh chống ma sát quay (quay tại chỗ: đo 580-750 thừa so với Ks)
// 11/12/2026: 650 -> 300 (người dùng). Khung mới (thêm súng nhỏ): bù 650 làm xe rung liên tục sau cua / quay đầu, bản 0
// hết rung; bản 300 + cung L140 chạy ổn trên xe thật. Mô phỏng hsmsim (maze 50, lệch ngang lúc ra cua, ma sát quay thật
// 650 / 300 / 150): 2.0 / 0.5 / 1.0 mm, 13/13 mê cung xong (bù 650: 0.5 / 1.8 / 2.7 mm)
#endif
#ifndef ROT_FRICTION_LEVER_MM
#define ROT_FRICTION_LEVER_MM 50.0f           // Cánh tay đòn điểm trượt (chưa đo, mô phỏng 30-80 kết quả giống nhau)
#endif
#ifndef ROT_FRICTION_V0_MMS
#define ROT_FRICTION_V0_MMS   80.0f           // Vận tốc ngang dưới mức này: bù tăng dần (không giật dấu khi gần 0).
                                              // 30 -> 80 ngày 11/12/2026 (xe rung sau cua / quay đầu, hết rung khi tắt bù
                                              // ma sát): ở 30, sửa lệch 1.5 độ lúc đứng (bánh +-44 mm/s) đã nhận 577 PWM bù,
                                              // dốc ~28 PWM / (mm/s) -> vọt qua đích rồi kéo ngược mãi. Ở 80: 381 PWM, dốc
                                              // ~11; quay tại chỗ 300 độ/s vẫn nhận ~622 / 650 (gần đủ như cũ)
#endif
// ĐỨNG GIỮ HƯỚNG (Move_Straight tốc độ 0 hoặc quãng đường 0): bị xoay (tay, va chạm) thì tự quay về hướng cũ.
// Bánh đứng yên cần nhiều PWM mới quay (động cơ mới trên sàn: Ks 384/292 + ~650 chống quay) -> sửa từng chút sẽ
// rung tại chỗ. Nên: lệch > HOLD_START_DEG mới
// sửa, quay ít nhất HOLD_MIN_DPS, vào trong HOLD_TOL_DEG thì phanh đứng yên
#define HOLD_START_DEG        2.0f            // Lệch quá mức này mới bắt đầu quay về
#define HOLD_TOL_DEG          0.7f            // Về trong mức này thì phanh, ngừng sửa
#define HOLD_MIN_DPS          40.0f           // Tốc độ quay tối thiểu khi đang sửa
#define HOLD_MAX_DPS          180.0f          // Tốc độ quay tối đa khi quay về
#define TURN_SPEED_DPS        300.0f          // Tốc độ quay tối đa khi quay tại chỗ (độ/s)
#define TURN_DECEL_DPS2       1500.0f         // Gia tốc góc hãm dùng để tính điểm giảm tốc khi quay
#define TURN_TOL_DEG          1.0f            // Sai số góc quay chấp nhận
#ifndef TURN_RETRY_DEG
#define TURN_RETRY_DEG        2.5f            // 11/12/2026: quay tại chỗ đã vào TURN_TOL_DEG 1 lần thì chốt "tới đích", chỉ quay
                                              // sửa lại khi trôi quá mức này. Trước đây ra khỏi +-1 độ là ra lệnh quay ngược
                                              // ngay (~67 độ/s ở 1.5 độ: Ks + bù ma sát ~930 PWM mỗi bánh) -> lắc qua lại
                                              // quanh đích không dừng. Lệch còn lại <= 2.5 độ do PD hướng của đoạn sau sửa
#endif
#define MOTION_STOP_MMS       10.0f           // 2 bánh chậm hơn mức này ...
#define MOTION_SETTLE_MS      60              // ... liên tục chừng này ms (và đã tới đích) thì coi là xong 1 đoạn
// ST_STRAIGHT_BRAKE (bản mê cung HSM; người dùng 01/12/2026: "xe đứng im rung, không báo lỗi"). Feedforward Ks.sign(vận
// tốc đặt) nhảy bậc: vận tốc đặt chỉ cần khác 0 một chút (vd giữ hướng lệch 0.1 độ -> +-1.3 mm/s) là bánh nhận ngay
// +-Ks (384 / 292, bánh trái lùi 600) -> bánh giật, lệch đổi dấu, giật lại: đứng tại chỗ mà rung mãi, không bao giờ đủ
// MOTION_SETTLE_MS dưới MOTION_STOP_MMS
//   - Hãm NGAY (tường trước, straight_brake): chậm hơn STRAIGHT_BRAKE_HOLD_MMS thì thôi giữ hướng (vận tốc đặt đúng 0
//     -> Wheel_PID phanh hẳn). Trước đây giữ hướng không vùng chết tới khi đứng yên
//   - Hãm tới ĐÍCH: đã vào MOVE_TOL_MM 1 lần thì chỉ sửa lại khi trôi quá MOVE_RETRY_MM. Trước đây ra khỏi +-2 mm (3 xung)
//     là đường hãm sqrt ra lệnh ~65 mm/s ngược lại (ramp 3750: Ka.a ~1300 PWM) -> giật qua lại quanh đích
//   - Cả trạng thái có giới hạn HSM_BRAKE_TIMEOUT_TICKS (robot_hsm.h): quá thì lỗi quá giờ (có ghi vết cờ), không treo
#define STRAIGHT_BRAKE_HOLD_MMS 50.0f
#define MOVE_RETRY_MM         10.0f
#define MOTION_ABORT_DEG      30.0f           // Quay tại chỗ (quá góc đích + mức này) / cua lệch quá mức này -> dừng.
                                              // Không áp dụng cho đi thẳng (25/10/2026); va chạm: collision.h
#define MOTION_TIMEOUT_MS     5000            // Mỗi đoạn tối đa: chừng này ms + 2 lần thời gian chạy hết đoạn ở tốc độ tối đa

// ===== TƯỜNG (IR, adc.h): DỪNG TRƯỚC TƯỜNG + TRÁNH TƯỜNG BÊN + TỰ CĂN VUÔNG GÓC =====
// 12/12/2026: MỌI MỐC MẮT TRƯỚC TÍNH BẰNG mm MŨI XE - TƯỜNG (IR_FL_MM / IR_FR_MM, bảng adc.c ir_front_*), so trực tiếp
// mỗi chu kỳ (trước: so IR thang IRFR). "Mắt trước gần hơn" = min(dFL, dFR). Mắt bên: mm mép thân - vách (IR_L/R_MM).
// Cân bằng 2 mắt khi căn vuông góc (r = (FL - FR) / (FL + FR)) vẫn tính trên IR
// ĐỨNG GIỮ HƯỚNG (Move_Straight tốc độ 0 / quãng đường 0) khi wall_guard = 1, chạy nền trong ngắt:
//   - mắt trước gần hơn WALL_STOP_MM: lùi chậm WALL_CREEP_MMS (vẫn giữ hướng) tới xa hơn WALL_TARGET_MM
//   - CÓ TƯỜNG = cả 2 mắt trước <= WALL_PRESENT_MM (85 mm). Đứng yên WALL_SETTLE_MS: còn xa thì tiến chậm tới
//     ~WALL_TARGET_MM rồi dừng, tự căn vuông góc, đo lại offset gyro Z, ĐẶT LẠI HƯỚNG MPU (hướng vuông góc với tường
//     = hướng đang giữ). Bị xoay tay -> quay về rồi căn lại; tường bị xoay đi > WALL_REALIGN_DEG -> căn lại;
//     đưa tường mới tới trước mặt -> căn theo tường đó
// Move_Straight đi tới (dist > 0, tốc độ > 0) khi wall_guard = 1 (đi xong mà trước mặt có tường cũng tiến tới
// WALL_TARGET_MM rồi căn như dưới):
//   - mắt trước gần hơn (min dFL, dFR) dưới WALL_SLOW_MM: giảm tốc dần, tới WALL_TARGET_MM còn WALL_APPROACH_MMS
//     (v^2 tuyến tính theo khoảng cách -> gia tốc hãm đều)
//   - mắt trước <= WALL_TARGET_MM: dừng -> Wall_Align() -> Move_Straight trả về 2
//   - mép thân gần tường bên hơn WALL_SIDE_MM: lái lệch ra xa tường đó (tối đa WALL_SIDE_MAX_DEG), xa ra thì đi lại song song
//     (hướng đích không đổi -> hệ hướng tuyệt đối vẫn đúng)
// CẦN ĐỦ CHỖ HÃM: từ WALL_SLOW_MM tới WALL_TARGET_MM xe phải có ~v^2/(2*1500) mm (250 mm/s: ~20mm, 400: ~50mm).
// 14/10/2026 (người dùng chọn): căn ở 1700, lùi khi > 2000 (trước: 1100 / 1200).
// !!! 01/12/2026: ĐÃ ĐỔI LED CẢ 4 MẮT. NGƯỠNG TƯỜNG TRƯỚC TÍNH LẠI theo bảng người dùng IRFR - khoảng cách MŨI XE - tường
// (adc.c ir_front_*: 15 cm 400, 10 cm 700, 8 cm 970, 6 cm 1417, 5 cm 1580, 4 cm 1950, 3 cm 3090, 2.5 cm 3620; sai số khi
// chạy 5-10 %). Hình học: mũi = trục + 70 mm, mặt tường trước của ô = tâm ô + 84 mm (giữa ô: mũi cách tường 14 mm, IR bão
// hòa). Tính bằng mô phỏng 1 chiều (scratchpad curve2/front_thr.py: đường hãm 2 bậc, Wall_SpeedLimit, dừng khẩn có phanh
// sớm theo tốc độ tăng IR, IR x 0.9 / 1.0 / 1.1):
//   - Ngõ cụt đã biết (từ điểm đọc ở 480 mm/s): dừng khẩn IR luôn xảy ra trước điểm dừng kế hoạch (IR tăng rất dốc gần
//     tường) -> dừng ở mũi 29-32 mm (trục hụt tâm ô 13-16 mm; MAZE_STOP_SHORT_MM 10 kế hoạch mũi 24 mm). Ngưỡng cũ 1700:
//     37-45 mm. Lùi chạm tường sau quay đầu đưa xe về đúng tâm ô
//   - Tường BẤT NGỜ (đọc trượt / bản đồ sai) ở 800 mm/s: còn cách 17-25 mm (ngưỡng cũ SLOW 1000 / TARGET 1700: đâm);
//     480 mm/s: 28-32 mm. Ở 2000 mm/s (chạy nhanh) không mắt IR nào đủ tầm (cần ~570 mm để hãm): chạy nhanh dựa vào bản đồ
//   - Trần Wall_SpeedLimit ở điểm đọc trước cua có tường trước (IR ~670): >= 507 mm/s (> 480 vào cua dò map); khi đã
//     nối cua (MOTION_CURVE) không còn trần này
// 12/12/2026 (người dùng: "đổi các mốc ir trước thành khoảng cách mm"): 3 mốc dưới đổi từ IR (thang IRFR) sang mm
// mũi xe - tường, giữ đúng điểm cũ theo bảng IRFR adc.c: 3500 -> 22 mm, 3000 -> 25.5 mm, 450 -> 140 mm
#define WALL_STOP_MM          22.0f           // GIỚI HẠN (đứng giữ hướng / căn tường): gần hơn thì lùi ra (IR cũ 3500)
#define WALL_TARGET_MM        25.5f           // Dừng khẩn / đứng cách tường trước (IR cũ 3000; trước 1700 ~4.7 cm)
#define WALL_SLOW_MM          140.0f          // Bắt đầu giảm tốc (IR cũ 450). Không tường phía trước ô kế: tường gần
                                              // nhất là của ô sau nữa, ~285 mm
#define WALL_APPROACH_MMS     80.0f           // Vận tốc lúc tới WALL_TARGET_MM (phanh từ đây trôi ~2-3mm)
// Phanh SỚM theo tốc độ tiến lại gần tường: dừng khi d - (tốc độ giảm d, mm/s) x WALL_STOP_LEAD_S <= WALL_TARGET_MM
// (d = mm mũi - tường của mắt trước gần hơn). 12/12/2026: trước đây tính trên IR (IR + IR tăng / s x LEAD >= đích)
#define WALL_STOP_LEAD_S      0.04f           // ~ thời gian phanh hiệu dụng (~30ms) + trễ bộ lọc IR (~9ms)
#define WALL_RATE_TAU_S       0.01f           // Lọc thông thấp tốc độ tiến lại gần tường (s)
// NÉ TƯỜNG / VẬT TỨC THỜI (Wall_Avoid, ngắt TIM9 mỗi 2 ms, 30/11/2026, người dùng: "hàm tức thời không phải để dừng
// mà để tránh tường, vật thể tức thời"). KHÔNG dừng, KHÔNG giảm tốc: cộng tốc độ quay NÉ vào lệnh lái, vượt giới hạn
// HEADING_MAX_DPS của PD giữ hướng, và phần lái 2 bánh đổi nhanh AVOID_DIFF_ACCEL_MMS2 (thay MAX_ACCEL_MMS2) khi đang né.
//  - Mắt bên (gần ngang, ở mũi xe, SIDE_EYE_*): khe mép thân - vách ngay ở mũi c = IR_L_MM() / IR_R_MM() (bảng đo theo mm,
//    01/12/2026; xe giữa ô: 44 mm. Trước đó: luật 59 x sqrt(IR giữa ô / IR) - 15 - với LED mới ước sai: khe thật 15 mm
//    đọc ra 24 / 35 mm -> phản xạ không bao giờ chạy). Tốc độ khép = max(v sin(góc lệch về phía vách), -dc/dt theo
//    IR). Phần theo IR chỉ dùng khi vách đã thấy liên tục AVOID_SETTLE_MS (vách xuất hiện lại sau ô trống không bị coi
//    là lao vào), kẹp v sin 30 độ. Khe dự đoán sau AVOID_LOOK_S < AVOID_GAP_MM -> quay ra xa
//    AVOID_KP_DPS_PER_MM x (AVOID_GAP_MM - khe dự đoán). 2 bên cùng hẹp: cộng 2 lệnh (lệch về bên rộng hơn)
//  - KHÔNG dùng 2 mắt trước: nón hẹp, nhìn thẳng ở +-15 mm -> vật chồng vào mép thân (15-40 mm ngang) nằm ở điểm mù tới
//    lúc chạm; thấy được (IR >= 300, ~70 mm) thì ở 500 mm/s chỉ còn ~0.14 s = dời ngang ~15 mm. Mô phỏng: né theo mắt
//    trước không lần nào tránh được, còn cọ lâu hơn -> bỏ. Tường chắn thẳng trước mặt: dừng trước tường như cũ
//  - Tốc độ quay né kẹp theo bám ngang: <= CURVE_A_LAT_MAX_MMS2 / v (và AVOID_MAX_DPS)
// Có ở: đi thẳng có xét tường, cua ngoài đoạn cung (trong cung mắt quét ngang). Hướng đích gyro
// KHÔNG đổi: né xong PD giữ hướng đưa xe về hướng cũ
#define AVOID_ENABLE              1               // Mặc định của wall_avoid_enable (đổi lúc chạy được)
#define ROBOT_HALF_W_MM           40.0f           // Nửa bề rộng thân xe ở mũi
#define SIDE_EYE_WALL_MM          (0.5f * CURVE_CELL_MM - BACK_WALL_HALF_MM - SIDE_EYE_LAT_MM)   // Mắt -> vách khi giữa ô (59)
#define SIDE_WALL_EDGE_MM         (0.5f * CURVE_CELL_MM - BACK_WALL_HALF_MM - ROBOT_HALF_W_MM)    // Mép thân -> vách khi giữa ô (44)
#define AVOID_GAP_MM              15.0f           // Khe mép thân - vách dự đoán dưới mức này thì né (pha vào / ra cung)
// 12/12/2026 (kế hoạch an toàn bám tường): ĐI THẲNG không chéo né sớm hơn, khe AVOID_STRAIGHT_GAP_MM thay AVOID_GAP_MM.
// Nối với cân giữa ô (Wall_CenterOffset, vùng chết WALL_CENTER_DEADBAND_MM quanh mốc giữa ô wall_ctr_*_mm, 44 -> lái từ
// khe 34): khe né mỗi bên = min(AVOID_STRAIGHT_GAP_MM, mốc - vùng chết - AVOID_STRAIGHT_CTR_MARGIN_MM), không dưới
// AVOID_GAP_MM. Mốc 44: đúng 30 mm. Mắt lệch / mốc MODE 3 nhỏ (vd 38): né lùi về 24, luôn chừa 4 mm chỉ có cân giữa ô
// lái -> 2 cơ chế không cãi nhau quanh giữa ô. 2 vách cùng < 30 cần lối đi < 140 mm (thật 168): không thể né qua lại
// 2 bên. Lệnh né liên tục từ 0 tại khe ngưỡng (không bậc). Không áp dụng: đi chéo (Diag_PillarAvoid), lùi, v < AVOID_MIN_MMS
#define AVOID_STRAIGHT_GAP_MM     32.0f           // 14/12/2026: 30 -> 32 mm, mở rộng kích hoạt sớm ngay khi vừa thoát cua
// 13/12/2026 (người dùng: "né tường trong cua thành 23 mm và tăng độ phản ứng lên 1.2 trong lúc cua"): pha vào / ra cung
// (MOTION_CURVE ngoài đoạn cung) né khi khe dự đoán < AVOID_CURVE_GAP_MM (trước: AVOID_GAP_MM 15); KP, MAX, DIFF_ACCEL
// x AVOID_CURVE_GAIN, AVOID_RATE_TAU_S / AVOID_CURVE_GAIN (19.5 -> 23.4 độ/s/mm, 390 -> 468 độ/s, 7800 -> 9360 mm/s^2,
// 0.015 -> 0.0125 s; vẫn kẹp a_lat / v). 14/12/2026: 23 -> 28 mm để thoát cua lệch ngang kích hoạt tức thì.
#define AVOID_CURVE_GAP_MM        28.0f
#define AVOID_CURVE_GAIN          1.2f
#define AVOID_STRAIGHT_CTR_MARGIN_MM 4.0f
#define AVOID_LOOK_S              0.12f           // Nhìn trước (s)
// 12/12/2026: KP / MAX / DIFF_ACCEL x1.3, AVOID_RATE_TAU_S / 1.3 (kế hoạch "tăng độ linh hoạt 1,3x" đi thẳng). Trước: 15 / 300
// / 6000 / 0.02
#define AVOID_KP_DPS_PER_MM       19.5f           // Độ/s quay né cho mỗi mm thiếu khe
#define AVOID_MAX_DPS             390.0f
#define AVOID_MIN_MMS             100.0f          // Tâm xe chậm hơn: không né (căn tường, bò tới tường)
#define AVOID_SETTLE_MS           18              // 14/12/2026: 40 -> 18 ms (9 mẫu 2 ms) để dùng -dc/dt sớm sau khi ra cua
// 01/12/2026: trong AVOID_RATE_HOLD_MS đầu (vách vừa hiện) không lọc tốc độ đổi khe (giữ 0). 14/12/2026: 20 -> 10 ms
// (5 mẫu 2 ms, đã chuyển sang IR_*_MedMM không còn đuôi IIR nên hết bước nhảy sau ~4-6 ms)
#define AVOID_RATE_HOLD_MS        10
#define AVOID_RATE_TAU_S          0.015f          // Lọc tốc độ đổi khe theo IR. 0.02 -> 0.015 ngày 12/12/2026 (x1.3)
#define AVOID_DIFF_ACCEL_MMS2     7800.0f         // Phần lái 2 bánh đổi nhanh tới mức này khi đang né. 6000 -> 7800 (12/12/2026)
// Tránh tường bên kiểu cũ (lệch hướng tỉ lệ, cộng trong giới hạn PD): mép thân gần tường hơn WALL_SIDE_MM thì lái ra xa
// WALL_SIDE_DEG_PER_MM độ cho mỗi mm thiếu. 01/12/2026 đổi từ IR (WALL_SIDE_IR 1200, 0.1 độ / đơn vị IR với LED cũ ~ khe
// vài mm: mô phỏng cũ xiên 3 độ vào vách lên IR ~1235, khe 2.5 mm) sang mm theo bảng mắt bên
#define WALL_SIDE_MM          5.0f            // Mép thân gần tường hơn mức này thì lái ra xa
#define WALL_SIDE_DEG_PER_MM  2.0f            // Lệch hướng ra xa tường (độ) cho mỗi mm gần hơn WALL_SIDE_MM
#define WALL_SIDE_MAX_DEG     10.0f           // Lệch hướng tối đa khi tránh tường bên
// CÂN GIỮA Ô khi đi thẳng tới (wall_center = 1), đồng thời vẫn giữ hướng gyro. Từ 01/12/2026 (LED mới, bảng mắt bên theo
// mm) lệch ngang tính THẲNG từ khoảng cách mép thân - vách dL / dR (IR_L_MM / IR_R_MM), giữa ô = SIDE_WALL_EDGE_MM (44):
//   tường trái: eL = (44 - dL) / 59, tường phải: eR = (dR - 44) / 59  (= lệch / khoảng cách mắt - vách, dương = lệch TRÁI)
//   -> cùng thứ nguyên với luật cũ eL = 1 - sqrt(L0 / L) (IR ~ 1/d^2) nên WALL_CENTER_KP giữ nguyên. Luật cũ với LED mới
//   chỉ ra 55-70% lệch thật (IR giảm chậm hơn 1/d^2) -> đã bỏ
//   2 bên có tường: e = (eL + eR) / 2; 1 bên: theo bên đó; không có tường: chỉ giữ hướng gyro
// Góc lái thêm -WALL_CENTER_KP x e (độ, kẹp WALL_CENTER_MAX_DEG) cộng vào lệnh lái của PD giữ hướng; hướng đích
// gyro KHÔNG đổi (hệ hướng tuyệt đối giữ nguyên). Lệch ngang hội tụ theo quãng đường đi, gần như không phụ thuộc tốc độ
// HÌNH HỌC MẮT BÊN (LED chéo, người dùng 30/11/2026): chếch 20 độ VỀ TRƯỚC so với phương ngang (gần như nhìn sang
// ngang), đặt cách trục bánh 70 mm về trước, cách đường tâm xe 25 mm. Tia chạm vách bên (xe giữa ô, vách cách tâm
// 90 - 6 = 84 mm) ở 70 + (84 - 25) x tan 20 = 91.5 mm trước trục, đường tia 59 / cos 20 = 62.8 mm.
// -> MAZE_SENSE_BEFORE_MM / CURVE_SENSE_BEFORE_MM = SIDE_EYE_LOOK_MM: lúc đọc, mắt nhìn đúng giữa vách bên của ô đó.
// Mắt gần ngang: lệch ngang 10 mm chỉ dời điểm nhìn ~3.6 mm (mắt 45 độ: 10 mm). Đổi góc: đổi cả SIDE_EYE_TAN
#define SIDE_EYE_FWD_MM       70.0f
#define SIDE_EYE_LAT_MM       25.0f
#define SIDE_EYE_ANGLE_DEG    20.0f           // Từ phương ngang, chếch về trước
#define SIDE_EYE_TAN          0.36397f        // tan(SIDE_EYE_ANGLE_DEG)
#define SIDE_EYE_LOOK_MM      (SIDE_EYE_FWD_MM + (0.5f * CURVE_CELL_MM - BACK_WALL_HALF_MM - SIDE_EYE_LAT_MM) * SIDE_EYE_TAN)
// Số đọc khi xe ở giữa ô (mép thân cách vách 44 mm) theo bảng 01/12/2026 - CHỈ để đối chiếu print_LED, điều khiển dùng mm
#define WALL_CENTER_L_IR      1510.0f         // IRL thô
#define WALL_CENTER_R_IR      994.0f          // IRR (bảng mắt phải đo lại 01/12/2026 lần 2; trước 2774)
// CÓ / KHÔNG CÓ TƯỜNG BÊN: mép thân - vách (mm, IR_L_MM / IR_R_MM) TỪ mức này trở xuống = có tường, xa hơn = không.
// Dùng chung cho cân giữa ô, né tường, kiểm phía rẽ của cua và giải mê cung (MAZE_SIDE_WALL_MM). 01/12/2026: thay
// WALL_SIDE_PRESENT_IR 130 (1 số chung cho IRL thô và IRR - với LED mới IRR ~ 2 x IRL nên 2 bên sẽ lệch nhau).
// Giữa ô 44 mm, lệch 36 mm về phía bên kia vẫn còn thấy (80 mm, IRL ~747 / IRR ~650 theo bảng phải đo lại lần 2).
// Không tường: vách ô bên cạnh ~224 mm; log 01/12 (LED phải CŨ) IRL ~138 -> ngoài bảng. Mắt phải mới: KHÔNG có tường
// phải đọc < 650 (bảng: 360 ở 140 mm) - chưa đo, kiểm dR trong print_LED
#define WALL_SIDE_PRESENT_MM  80.0f
// 12/12/2026 (người dùng: "mốc có tường vào ko có tường của ir là 100mm"): NHẬN BIẾT TƯỜNG bên (bộ giải MAZE_SIDE_WALL_MM,
// bộ theo dõi vách ô k WALL_HOLD_*, xác nhận "không tường" sau cạnh mất tường của PostEdge) dùng ngưỡng 100 mm. Log
// Wall_Scan 12/12: trong ô có vách, mắt trái đọc tới 69-77 mm (hành lang rộng / xe lệch) -> 80 sát quá; ô trống >= 150 mm.
// Né tường / cân giữa / kiểm phía rẽ của cua vẫn theo WALL_SIDE_PRESENT_MM 80 như cũ
// 12/12/2026 (người dùng: "sửa ngưỡng tường bên về 80 mm"): 100 -> 80. 100 mm sát mức "không tường" của mắt bên: mô phỏng
// cộng nền IR +250 vào mắt trái là đọc ra tường ảo (dừng cua, sai map); 80 mm chịu được tới +350. Đổi lại lề phía có
// tường hẹp hơn (log Wall_Scan 12/12: ô có vách mắt trái đọc tới 69-77 mm)
#define SIDE_WALL_DETECT_MM   80.0f
// MỐC LED GIỮA Ô (01/12/2026, người dùng: "khi xe khởi động ở mode 3, lưu giá trị LED ban đầu làm mốc trung tâm để giữ xe ở
// giữa; lưu vào bộ nhớ để dùng lâu dài cho mode 1 và 2; chỉ thay đổi khi chọn mode 3"). Cân giữa ô so dL / dR với
// wall_ctr_l_mm / wall_ctr_r_mm (mặc định SIDE_WALL_EDGE_MM 44, hình học) thay vì 44 cố định: mắt lệch / bảng mm sai vài mm
// ở 1 bên thì mốc đo bù luôn. Đo: lúc bắt đầu MODE 3, xe đặt GIỮA ô xuất phát (2 bên có vách), trung bình 0.5 s lúc đo lại
// gyro (robot_hsm.c, ST_PREP_ZERO_GYRO). Lưu cùng mọi bản ghi Flash (flash_storage.h FLASH_MAP_LEDCAL), MODE 1 / 2 nạp lại
// (mode_manager.c MM_LedCal_*). Đo không hợp lệ (thiếu vách, xe đặt lệch quá xa, đọc nhầm) -> giữ mốc cũ
#define LEDCAL_MIN_MM         15.0f           // Mỗi bên phải trong [MIN, MAX] (giữa ô 44; lệch tâm tới ~25 mm vẫn nhận)
#define LEDCAL_MAX_MM         75.0f
#define LEDCAL_SUM_TOL_MM     30.0f           // |dL + dR - 2 x SIDE_WALL_EDGE_MM| <= mức này (bề rộng lối đi 168 - thân 80 = 88)
#define LEDCAL_MIN_SAMPLES    100U            // Ít nhất chừng này mẫu 2 ms (0.2 s) xe đứng yên
// 12/12/2026: BỎ chuỗi quay đo đầu MODE 3 (FCAL_*: quay trái 90 / phải 180 / trái 90 đo mốc không tường mắt bên cho
// ngưỡng trung điểm + mốc 2 mắt trước ở tâm ô cho ngưỡng dừng), người dùng: "bỏ lấy ngưỡng trung bình ở mode 3. chỉ giữ
// lấy mốc trái và phải". MODE 3 chỉ còn đo mốc giữa ô trái / phải (LEDCAL_* ở trên), không quay. Ngưỡng có tường mắt
// bên = SIDE_WALL_DETECT_MM cả 2 mắt, dừng trước tường = WALL_TARGET_MM (như trước 12/12)
// 11/12/2026 (người dùng: "tăng độ phản hồi kéo về giữa trung tâm khi có đủ 2 tường và khi chỉ có một tường một cách nhanh
// nhất"): BỎ vùng chết 10 mm (03/12/2026) và chế độ "1 vách chỉ đẩy ra".
// 12/12/2026 (người dùng: "tạo lại vùng khóa chết 10mm nhưng vẫn giữ lại kéo hai chiều"): vùng chết LIÊN TỤC
// WALL_CENTER_DEADBAND_MM: |lệch| <= 10 mm không lái, xa hơn chỉ kéo phần vượt (lệch 14 -> kéo như 4, góc lái tăng dần từ 0).
// Phía kéo LẠI GẦN 1 vách nâng 10 -> 20 mm để sau vùng chết vẫn còn kéo tối đa 10 mm (2 chiều như 11/12)
//   Mới (11/12/2026):
//   - Mỗi bên chỉ dùng khi vách CHẮC: đọc <= WALL_CENTER_SOLID_MM liên tục ít nhất WALL_CENTER_STABLE_MM quãng đi
//     (vách vừa hiện / mép vách / khe cột không được dùng)
//   - 2 vách chắc: lệch = trung bình 2 bên. 1 vách chắc: lệch theo bên đó, CẢ 2 CHIỀU (đẩy ra khi gần, kéo vào khi xa),
//     phía kéo vào kẹp WALL_CENTER_PULL_MAX_MM (mắt đang ra khỏi mép vách thì chỉ kéo nhẹ)
//   - Luật hội tụ theo THỜI GIAN: vận tốc ngang đặt = -WALL_CENTER_RATE_INV_S x lệch -> góc lái thêm asin(RATE x lệch / v)
//     (cùng hằng số thời gian 1 / RATE ở mọi tốc độ), kẹp MP->wall_ctr_max_deg
#ifndef WALL_CENTER_RATE_INV_S
#define WALL_CENTER_RATE_INV_S  15.6f         // Tốc độ hội tụ lệch ngang (1/s -> tau 64 ms; vòng hướng + lọc IR trễ ~70 ms).
                                              // 8 -> 12 ngày 12/12/2026 (người dùng: về giữa nhanh gấp 1.5 lần), cùng góc kẹp
                                              // WALL_CENTER_MAX_DEG / MP_RUN_WALL_CTR_MAX_DEG 1 -> 1.5 độ. Cùng ngày 12 -> 15.6,
                                              // kẹp 1.5 -> 1.95, WALL_CENTER_TAU_S 0.02 -> 0.015 (kế hoạch x1.3)
#endif
#define WALL_CENTER_SOLID_MM      68.0f       // Vách đọc <= mức này mới coi là vách chắc để cân (giữa ô 44, lệch 24 mm vẫn nhận)
#define WALL_CENTER_STABLE_MM     30.0f       // Ngưỡng dự phòng (trong cửa sổ cột hoặc vách không phẳng): liên tục 30 mm (lọc xung cột)
// 13/12/2026: khóa vách nhanh sau cua (12 mm thay vì 30 mm) nhờ 2 lớp lọc chống xung đột với cột / PostCenter_Update:
//   (1) Ngoài cửa sổ cột (|s_grid - s_ref_L/R| > 25 mm): cho phép khóa nhanh sau WALL_CENTER_STABLE_FAST_MM (12 mm)
//   (2) Kiểm tra độ phẳng vách: d_max - d_min <= WALL_CENTER_FLAT_MM (5 mm) trên đoạn 12 mm (xung cột chữ V biến thiên 15-30 mm)
#define WALL_CENTER_STABLE_FAST_MM 12.0f      // Khóa vách phẳng nhanh ngoài vùng cột (mm) -> chỉnh tâm nhanh gấp 2.5 lần sau cua
#define WALL_CENTER_FLAT_MM       5.0f        // Biên độ d_max - d_min tối đa trên đoạn 12 mm để xác nhận vách phẳng (loại cột chữ V)
#define WALL_CENTER_STEP_MAX_MM   2.5f        // Bước nhảy |d - d_prev| lớn hơn mức này (đang lên sườn vách) -> dời mốc đo phẳng
#define WALL_CENTER_POST_WIN_MM   25.0f       // Nửa bề rộng vùng loại trừ cột quanh mốc POST_EDGE_OFFSET_L/R khi chưa khóa vách (mm)
// 16/12/2026 (Wall_Scan Lần 9 & 11): mở khóa vách SỚM theo quãng đường khi đang thoát tường (WALL -> OPEN).
// Khi đã khóa vách, nếu d vượt (wall_ctr + 6 mm) VÀ tăng >= 5.5 mm trong <= 10 mm hành trình (đang tăng tiếp) ->
// mở khóa ngay thay vì chờ tới 68 mm (triệt cú vẫy +-1.6 độ ở 300-800 mm/s và xung sai số ngang ảo ở 2000 mm/s; 0 báo nhầm)
#ifndef WALL_CENTER_UNLOCK_ENABLE
#define WALL_CENTER_UNLOCK_ENABLE     1
#endif
#define WALL_CENTER_UNLOCK_SPAN_MM    10.0f   // Cửa sổ quãng đường kiểm tra độ dốc thoát tường (mm)
#define WALL_CENTER_UNLOCK_RISE_MM    5.5f    // Ngưỡng tăng khoảng cách d trong 10 mm hành trình (>= ~29 độ, không thể là tường thật)
#define WALL_CENTER_UNLOCK_CTR_OFF_MM 6.0f    // Chỉ mở khóa sớm khi d > wall_ctr + mức này (~50 mm)
#define WALL_CENTER_PULL_MAX_MM 15.0f         // 1 vách: phần kéo LẠI GẦN vách tối đa (mm lệch, TRƯỚC vùng chết). 14/12/2026: 20 -> 15
                                              // cùng vùng chết 6.0 / 3.5 mm để phần kéo thực tế sau vùng chết giữ êm ~9-11.5 mm
#define WALL_CENTER_DEADBAND_MM 6.0f          // 14/12/2026: 10 -> 6 mm cho MPROF_BASE/SEARCH (MODE 2 MPROF_RUN dùng MP_RUN_WALL_CTR_DEADBAND_MM = 3.5 mm)
#define WALL_CENTER_V_MIN_MMS   200.0f        // Chậm hơn: tính góc như ở mức này (rồi giảm dần theo WALL_CENTER_FULL_MMS)
#define WALL_CENTER_RETURN_MM   WALL_CENTER_DEADBAND_MM   // Báo trạng thái: |lệch| <= mức này -> WALL_CENTER_STATE_IN_CENTER
// 12/12/2026 (người dùng: "tăng độ giữ hướng của mpu ... trên đường thẳng xe ko được lệch trên 1 độ"): góc lái thêm của
// cân giữa ô 5 -> 1 độ (MPROF_BASE / MPROF_SEARCH; MODE 2 MP_RUN_WALL_CTR_MAX_DEG 4 -> 1). Đổi lại kéo về giữa chậm:
// 1 độ = vận tốc ngang 0.0175 v (5 mm/s ở 300 mm/s, 14 mm/s ở 800 mm/s). Né tường khẩn cấp (Wall_Avoid) vẫn vượt mức này
// Cùng ngày (người dùng: "tăng hệ số pid của tường để xe về giữa nhanh gấp 1.5 lần"): 1 -> 1.5 độ cùng
// WALL_CENTER_RATE_INV_S 8 -> 12 (chỉ tăng hệ số thì lệch lớn vẫn bị kẹp 1 độ). Xe có thể lệch hướng tới 1.5 độ lúc kéo về
#define WALL_CENTER_MAX_DEG   1.95f           // Góc lái thêm tối đa cho BASE/SEARCH (độ). MODE 2 xem MP_RUN_WALL_CTR_MAX_DEG
#define WALL_CENTER_TAU_S     0.007f          // Lọc thông thấp lệch ngang (s). 14/12/2026: 0.015 -> 0.007 (adc.c OVS 10 mẫu đã sạch, giảm 8 ms trễ)
#define WALL_CENTER_FULL_MMS  150.0f          // Dưới tốc độ này góc lái thêm giảm dần theo tốc độ (đứng: 0)
#define WALL_CENTER_FRONT_MM  71.0f           // Mắt trước gần hơn (mm mũi - tường) dưới mức này thì thôi cân: mắt bên
                                              // thấy cả tường trước. 12/12/2026: IR 1000 -> 71 mm (bảng IRFR)
                                              // (IR 1000 người dùng đặt 01/12/2026, LED mới; trước: 600)
// CĂN TÂM THEO ĐỈNH CỘT / CỘT TƯỜNG NGANG (PostCenter_Update, 13/12/2026):
// Chỉ chạy trên đoạn thẳng vuông góc khi KHÔNG có tường dọc chắc (Wall_CenterOffset không hoạt động).
// Khắc phục 3 bẫy vật lý đo được từ Wall_Scan Lần 4:
//   (1) Cột đơn 12 mm phản xạ yếu hơn tường phẳng -> giữa ô đọc d_min ~56-59 mm (không so với 44 mm, chỉ đẩy ra khi < 46 mm)
//   (2) Cột đơn vs cột tường ngang chênh ~5-10 mm -> cân 2 cột chỉ chạy khi |dR_min - dL_min| > POST_CENTER_PAIR_DB_MM (16 mm)
//   (3) Đỉnh trái/phải lệch 5-8 mm do khác góc chiếu (24.0 vs 7.4 độ) -> chụp riêng cực tiểu dL_min, dR_min theo cửa sổ cột
//       quanh tâm đỉnh cột thực POST_CENTER_PEAK_L/R_MM rồi mới chốt và xả mềm góc lái trong POST_CENTER_SPAN_MM (110 mm).
#ifndef POST_CENTER_ENABLE
#define POST_CENTER_ENABLE        1           // 1: bật chỉnh tâm nhẹ theo đỉnh cột trên hành lang mở; 0: tắt (so A/B)
#endif
#define POST_CENTER_PEAK_L_MM     3.5f        // 15/12/2026: tâm đỉnh cột đơn mắt TRÁI sau tâm ô k (+3.2 mm đo Wall_Scan, trước dùng sườn 18.7 mm)
#define POST_CENTER_PEAK_R_MM     8.5f        // 15/12/2026: tâm đỉnh cột đơn mắt PHẢI sau tâm ô k (+8.5 mm đo Wall_Scan, trước dùng sườn 26.4 mm)
#define POST_CENTER_PEAK_MM       (0.5f * (POST_CENTER_PEAK_L_MM + POST_CENTER_PEAK_R_MM))
#define POST_CENTER_WIN_HALF_MM   30.0f       // Cửa sổ quét quanh đỉnh cột mỗi bên +-30 mm (bao trọn cột đơn & cột tường ngang)
#define POST_CENTER_DETECT_MM     85.0f       // 15/12/2026: 78 -> 85 mm (Cột 3 Lượt 2 đọc 75 mm khi lệch trái; nền trống > 122 mm)
#define POST_CENTER_PUSH_MM       46.0f       // Ngưỡng đẩy 1 phía: d_min < 46 mm -> xe đang dạt sát hàng cột, đẩy nhẹ ra
#define POST_CENTER_PAIR_DB_MM    16.0f       // Vùng chết khi cân 2 đỉnh cột đối xứng (lọc sai lệch cột đơn vs tường ngang)
#define POST_CENTER_MAX_ERR_MM    15.0f       // Kẹp lượng lệch ngang ước lượng từ cột tối đa +-15 mm
#define POST_CENTER_SPAN_MM       110.0f      // Quãng đường xả mềm lệnh chỉnh tâm sau mỗi cột (mm)
#define POST_CENTER_RATE_INV_S    8.0f        // Độ mạnh hội tụ nhẹ cho cột (1/s, êm hơn tường dọc 15.6)
#define POST_CENTER_MAX_DEG       1.5f        // Góc lái thêm tối đa theo cột (độ, vẫn kẹp <= MP->wall_ctr_max_deg)
// SỬA HỆ HƯỚNG THEO VÁCH BÊN (Wall_FrameUpdate, 01/12/2026; chỉ bản mê cung HSM, wall_frame_enable). Tắt căn tường
// trước thì không còn gì giữ hệ hướng gyro đúng với lưới mê cung ngoài lùi chạm tường ở ngõ cụt. Mô phỏng 13 mê cung: hệ
// hướng lệch >= ~1 độ (sai thang gyro 0.16 %, cú ép tường lệch ~1 độ) là chuỗi cua zíc-zắc trôi ngang tới chạm tường.
// Khi đi thẳng dọc 1 vách liên tục (mép thân - vách <= WALL_FRAME_PRESENT_MM): so độ dời ngang xe TIN theo gyro
// y_b = tích phân ds sin(hướng gyro - hướng đích lưới) với độ dời THẬT theo khoảng cách tới vách (mắt bên, mm). Hồi quy
// tuyến tính (y_b +- d) theo quãng đường trên WALL_FRAME_WIN_MM: hệ số góc = sin(lệch hệ hướng) (lái cân giữa ô / né có
// trong cả 2 vế nên tự triệt). Khớp tốt (RMS dư <= WALL_FRAME_RES_MM) -> trừ WALL_FRAME_GAIN x lệch vào yaw_angle (như
// căn tường trước đặt lại hướng; hướng đích giữ nguyên). 2 vách: mỗi bên 1 phép hồi quy riêng
#define WALL_FRAME_PRESENT_MM 70.0f           // Chỉ dùng vách đọc gần hơn mức này (trong bảng đo, xa nhiễu hơn)
#define WALL_FRAME_WIN_MM     150.0f          // Cửa sổ hồi quy (mm đi được)
#define WALL_FRAME_MIN_N      30              // Ít nhất chừng này mẫu (2 ms) trong cửa sổ
#define WALL_FRAME_RES_MM     2.0f            // RMS dư lớn hơn (vách gồ ghề, cột, đọc nhầm) -> bỏ cửa sổ đó
#define WALL_FRAME_MAX_DEG    4.0f            // Lệch tính ra lớn hơn -> không tin (vách không song song / đọc nhầm)
#define WALL_FRAME_GAIN       0.5f            // Sửa 1 nửa mỗi cửa sổ (2 vách / nhiều cửa sổ hội tụ dần, ít giật lái)
#define WALL_FRAME_MIN_MMS    100.0f          // Chậm hơn: không đo (quãng ngắn, IR lệch theo thời gian)
#define WALL_FRAME_SLEW_DEG   0.12f           // Xả từ từ góc sửa vào yaw_angle (độ / chu kỳ 2 ms -> tránh nhảy bậc 40 dps)
// HIỆU CHỈNH VỊ TRÍ DỌC ENCODER THEO CẠNH MẤT TƯỜNG (Post-Edge Calibration, 03/12/2026):
// Không gán đè dist_left_mm / dist_right_mm về 0; chỉ dịch gốc đoạn thẳng move_start_mm (hoặc mốc cua cv_s_*).
// Chỉ bắt cạnh MẤT TƯỜNG (Có tường >= 40 mm -> Không tường, IR tụt qua 0.5 * IR_base):
//   Mép cột ở k*180 + 96 mm, mắt bên chiếu trước trục 91.5 mm -> tâm tia rời cột lúc s_thật = k*180 + 4.5 - 0.364*(d_base - 44).
//   Cửa sổ bảo vệ |corr| <= 20 mm; mỗi cột k sửa tối đa 1 lần.
// 12/12/2026 (người dùng, từ log Wall_Scan 12/12: tia rời vách khi trục qua tâm ô 7-13 mm): mốc = lúc xe phát hiện ô tiếp
//   theo KHÔNG có tường, trục bánh cách tâm ô tiếp theo 165 mm -> s_thật = k*180 + 15 - 0.364*(d_base - mốc giữa ô).
//   CHỈ dùng khi đi từ đoạn CÓ tường sang KHÔNG tường: sau khi IR tụt qua 50% nền, mắt phải đọc xa hơn
//   SIDE_WALL_DETECT_MM (80 mm) trong vòng POST_EDGE_OPEN_SPAN_MM mới sửa; vẫn còn thấy vách (chỗ nối 2 tấm vách, cột giữa
//   2 vách, nhiễu) -> bỏ
// 13/12/2026 (từ Lần 3 & Lần 4 Wall_Scan với bảng adc.c mới): 2 mắt bên có góc chiếu thực tế lệch nhau ~16.6 độ:
//   - Mắt trái (IRL): tan(24.0 độ) = 0.445 (đo trên 8 cột Lần 4, RMSE 3.36 mm), mốc sườn 50% tại d = 44 mm là +18.7 mm
//   - Mắt phải (IRR): tan(7.4 độ)  = 0.130 (đo trên 8 cột Lần 4, RMSE 1.64 mm), mốc sườn 50% tại d = 44 mm là +26.4 mm (+-1.16 mm)
// 14/12/2026: bỏ bộ lọc trung vị 3 mẫu dư thừa trong PostEdge_Update (adc_value[] đã là trung bình bỏ đỉnh/đáy 10 mẫu
// DMA trong 2 ms, trễ ~1.0 ms) -> tổng trễ LED/ADC + OVS giảm từ 4.0 ms xuống 2.0 ms; đổi lọc nền ir_base/d_base sang
// theo quãng đường (12 mm); giữ d_ref theo LED CAL (wall_ctr_l/r_mm) để bù sai lệch quang học LED 2 bên; bù góc lệch
// hướng thân xe (cổng +-4 độ); tách done_cell riêng 2 bên + trộn Kalman 1D (R_L = 30, R_R = 8 mm^2).
// 16/12/2026 (Wall_Scan Lần 6 & Lần 8 với D=29.15 mm + OVS 2 ms, yaw ~0 độ, giữa ô dL=40/dR=44 mm): sườn xuống 50%
// của tường dọc thật nằm ở +11.1 mm (Lần 6: +11.09, Lần 8: +11.11) bên trái và +14.7..+18.0 mm bên phải (cũ 18.7/26.4
// bị dư +7..+11 mm do đo ở Lần 4 còn D=28.30 + IIR 0.3 trễ 8.7 ms + tường ngang Lượt 2).
#define POST_EDGE_OFFSET_L_MM     11.5f       // Trục bánh sau tâm ô k lúc tia TRÁI rời mép cột (d = 44 mm, đã trừ trễ LED)
#define POST_EDGE_OFFSET_R_MM     16.5f       // Trục bánh sau tâm ô k lúc tia PHẢI rời mép cột (d = 44 mm, đã trừ trễ LED)
#define POST_EDGE_TAN_L           0.445f      // tan(góc chếch thực mắt TRÁI ~24.0 độ, đo từ Lần 4)
#define POST_EDGE_TAN_R           0.130f      // tan(góc chếch thực mắt PHẢI ~7.4 độ, đo từ Lần 4)
#define POST_EDGE_IR_DELAY_S      0.0020f     // Tổng trễ LED/ADC + khối trung bình 10 mẫu DMA 2 ms (2.0 ms, không còn trung vị 3)
#define POST_EDGE_BASE_LAG_MM     12.0f       // Khoảng lùi đóng băng nền ir_base / d_base trước mép cột (mm, độc lập tốc độ)
#define POST_EDGE_BASE_TAU_MM     12.0f       // Hằng khoảng cách lọc IIR nền ir_base / d_base (mm)
#define POST_EDGE_MAX_HEAD_DEG    4.0f        // Cổng góc lệch hướng thân xe (độ): > MP_RUN_WALL_CTR_MAX_DEG (3.0) để vẫn nhận cột lúc cân tâm, chặn lúc né gắt
#define POST_EDGE_EYE_W_MM        40.0f       // Cánh tay đòn ngang mắt bên (mm) để bù góc lệch hướng dpsi
#define POST_EDGE_P_INIT_MM2      16.0f       // Phương sai dọc khởi tạo mỗi đoạn mới (sigma = 4 mm)
#define POST_EDGE_P_FRONT_MM2     4.0f        // Phương sai dọc sau khi FrontFix khóa vị trí (sigma = 2 mm)
#define POST_EDGE_Q_MM2_PER_MM    0.04f       // Tốc độ tăng phương sai dọc theo quãng đường (mm^2 / mm)
#define POST_EDGE_R_L_MM2         30.0f       // Phương sai đo mắt TRÁI (sigma ~ 5.5 mm, nhạy góc chiếu & tường ngang)
#define POST_EDGE_R_R_MM2         8.0f        // Phương sai đo mắt PHẢI (sigma ~ 2.8 mm, góc chiếu 7.4 độ rất ổn định)
#define POST_EDGE_OFFSET_MM       (0.5f * (POST_EDGE_OFFSET_L_MM + POST_EDGE_OFFSET_R_MM))  // Trung bình 2 bên (22.55 mm)
#define POST_EDGE_OPEN_SPAN_MM    40.0f       // 12/12/2026: sau điểm tụt 50%, phải thấy > SIDE_WALL_DETECT_MM trong chừng này mm
// 12/12/2026 (cập nhật theo dữ liệu 3 lượt Wall_Scan): dùng lại mốc SƯỜN XUỐNG tương đối 50% IR_base (khử lệch
// 22-26 mm của ngưỡng cứng 80 mm giữa bên gần/xa tường), xác nhận mở thật (> SIDE_WALL_DETECT_MM) trong vòng
// POST_EDGE_OPEN_SPAN_MM mới áp dụng hiệu chỉnh, và bù góc chiếu SIDE_EYE_TAN * (d_base - d_ref).
#define POST_EDGE_DROP_FRAC       0.50f       // Điểm bắt sườn xuống = 50 % mức IR nền của vách (ir_base)
#define POST_EDGE_PLATEAU_FRAC    0.75f       // Trên 75 % ir_base mới coi là còn nằm trên mặt bằng vách (chưa tụt sườn)
#define POST_EDGE_MIN_WALL_MM     30.0f       // Phải thấy vách ổn định liên tục >= 30 mm trước cột mới cho phép bắt cạnh
#define POST_EDGE_PLATEAU_MAX_MM  68.0f       // d <= mức này coi là đang trong lòng vách (trên mức này khóa nền IR_base)
#define POST_EDGE_DROP_SPAN_MM    25.0f       // Sườn tụt tối đa từ lúc rời mặt bằng tới 50 % ir_base (mm)
#define POST_EDGE_MAX_LAT_MM      30.0f       // Cho phép bắt cạnh khi |d_base - mốc giữa ô| <= 30 mm (đã có bù SIDE_EYE_TAN).
                                              // 20 -> 30 ngày 13/12/2026 (người dùng)
#define POST_EDGE_MAX_CORR_MM     20.0f       // Cửa sổ bảo vệ +-20 mm (tránh nhảy nhầm ô nếu có vật lạ / nhiễu)
#define POST_EDGE_MIN_SPEED_MMS   80.0f       // Tốc độ tối thiểu để cập nhật và hiệu chỉnh theo cạnh cột
// CỜ BẬT / TẮT PostEdge lúc dịch (12/12/2026, người dùng: "tạo cờ để bật tắt chức năng PostEdge"; ghi đè bằng -D).
//   1: như cũ (bản mê cung bật; bài test tự bật / tắt qua post_edge_enable)
//   0: TẮT HẲN bắt cạnh mất tường (PostEdge_Update) ở mọi bản, kể cả bài test có gán post_edge_enable = 1. Đoạn thẳng
//      không còn hiệu chỉnh dọc theo cạnh; cua đơn quay về cách cũ (1 lần sửa theo cạnh mắt phía rẽ, CURVE_EDGE_POS_MM).
//      KHÔNG ảnh hưởng đỉnh trụ khi chạy chéo MODE 2 (DiagPost_Update, chỉ theo post_edge_enable)
#ifndef POST_EDGE_ENABLE
#define POST_EDGE_ENABLE          1
#endif
extern uint8_t post_edge_enable;              // 1: bật đồng bộ cạnh mất tường trên lưới ô (mặc định bật ở mê cung HSM)
extern volatile uint16_t post_edge_fixes;     // Số lần đã hiệu chỉnh vị trí dọc theo cạnh mất tường
extern volatile float post_edge_last_mm;      // Sai số dọc vừa bù ở lần gần nhất (mm, dương = encoder đếm dư)
// BỘ THEO DÕI VÁCH BÊN THEO QUÃNG ĐƯỜNG (pid.c SideWallHold_*, ngắt TIM9, chỉ đoạn thẳng vuông góc). 12/12/2026 (người dùng:
// "chỉ xác nhận có tường ở hai bên khi trục bánh xe cách tâm ô tới bé hơn 140 mm. bỏ các tính năng nhận biết cột đơn"):
// BỎ phân biệt cột đơn lẻ theo độ bền xung và BỎ đồng bộ vị trí theo cột đơn lẻ (Post Peak Sync, 11/12/2026).
// 2 cửa sổ theo vị trí trục so với tâm ô k (người dùng cùng ngày: "khoảng nhận diện ko có tường là từ 180 dến 130", có
// tường giữ 140 -> 105; mâu thuẫn ghi CÓ tường; "chỉ cần lấy 5 mẫu liên tiếp chia trung bình trong các khoảng"):
//   CÓ vách   [k*180 - 140, k*180 - 130] (12/12/2026: 105 -> 130 cùng MAZE_SENSE_BEFORE_MM): tia (91.5 mm trước trục) quét
//             48.5 -> 38.5 mm trước tâm ô k, đã qua mép cột giữa ô k-1 / k ít nhất 35 mm. Chốt CÓ ngay khi trung bình 5 mẫu liên tiếp trong cửa sổ <= SIDE_WALL_DETECT_MM
//   KHÔNG vách [k*180 - 180, k*180 - 130]: tia quét từ cột giữa ô k-1 / k tới 38.5 mm trước tâm ô k (ô trước có vách thì
//             ~15 mm đầu vẫn thấy vách cũ, chùm tia). Chốt KHÔNG ngay khi trung bình 5 mẫu liên tiếp > SIDE_WALL_DETECT_MM
// 13/12/2026 (lỗi nhận cột thành tường ở ô 2 sau cua, xem solving_maze.h MAZE_SENSE_BEFORE_MM): 2 cửa sổ đóng ở 115
// (cùng điểm đọc), CÓ vách [k*180 - 125, k*180 - 115]: tia quét 33.5 -> 23.5 mm trước tâm ô k, cách mặt cột phía sau
// 50-60 mm. Cửa sổ có tường KHÔNG còn chốt ngay nhóm 5 mẫu đầu: kết quả = trung bình 5 mẫu MỚI NHẤT (lúc đóng = 5 mẫu
// cuối, xa cột nhất). Trước đây nhóm đầu (gần cột) chỉ cần 1 lần <= 80 là chốt CÓ và thắng mọi mâu thuẫn
// Mẫu = trung vị 3 mẫu ADC đổi ra mm, mỗi 2 ms khi xe đang tiến (5 mẫu = 8 mm ở 0.8 m/s). Kết hợp mỗi bên
// (Motion_GetSideWallConfirmed): cửa sổ có tường chốt CÓ -> có vách (thắng khi mâu thuẫn); không thì cửa sổ không tường
// chốt KHÔNG -> không vách; không thì cửa sổ có tường đủ 5 mẫu (chưa chốt) -> không vách; chỉ cửa sổ không tường đủ 5 mẫu
// (chưa chốt) -> có vách
#define WALL_HOLD_WIN_START_MM    125.0f      // Mở cửa sổ có tường của ô k khi trục còn cách tâm ô k chừng này.
                                              // 140 -> 125 ngày 13/12/2026 (cùng điểm đọc 130 -> 115)
#define WALL_HOLD_WIN_END_MM      115.0f      // Đóng cửa sổ = MAZE_SENSE_BEFORE_MM (điểm đọc tường của bộ giải).
                                              // 130 -> 115 ngày 13/12/2026 (lỗi nhận cột thành tường sau cua)
                                              // 12/12/2026 (người dùng: "chỉnh lại mốc nhận biết tường thành 140-130"):
                                              // 105 -> 130 cùng điểm đọc. Cửa sổ có tường còn 10 mm: 5 mẫu 2 ms cần
                                              // <= 1000 mm/s (dò map tối đa 800); tia quét 48.5 -> 38.5 mm trước tâm ô k
#define OPEN_HOLD_WIN_START_MM    180.0f      // Mở cửa sổ không tường của ô k khi trục còn cách tâm ô k chừng này
#define OPEN_HOLD_WIN_END_MM      115.0f      // Đóng cửa sổ không tường (130 -> 115 ngày 13/12/2026, = điểm đọc)
#define SIDE_WIN_AVG_N            5U          // Số mẫu liên tiếp lấy trung bình (12/12/2026, thay đếm tỉ lệ cả quãng quét)
// Kết quả bộ theo dõi vách của ô cell_k (tính từ gốc đoạn thẳng đang chạy, ô 1 = ô kế tiếp). true: có ít nhất 1 cửa sổ
// đủ 5 mẫu, *has_left / *has_right = có vách. false: không đủ (vd ô đầu ngay sau cua nối: ra cung ở 98.2 mm trước tâm
// ô, đã qua cả 2 cửa sổ) -> người gọi tự đọc trực tiếp. Gọi từ luồng chính (tắt ngắt bên trong)
bool Motion_GetSideWallConfirmed(uint8_t cell_k, bool *has_left, bool *has_right);
// 12/12/2026: lệch ngang của xe so với giữa hành lang (mm, + = lệch TRÁI) ước lượng trong đoạn thẳng vuông góc vừa chạy
// (bộ cân giữa theo vách bên + trôi theo sai số hướng), giữ qua lúc dừng tới lệnh quay / cua / lùi kế tiếp. false: đoạn
// này chưa thấy vách bên ổn định. Dùng chọn chiều quay đầu: đứng ở ngõ cụt chùm tia mắt bên trúng cả tường trước nên số
// đọc 2 bên lúc đứng không còn cho biết bên nào rộng. Gọi từ luồng chính (tắt ngắt bên trong)
bool Motion_GetLateralMM(float *lat_mm);
// TỰ CĂN VUÔNG GÓC (trong ngắt, chế độ đứng giữ hướng; Wall_Align chờ nó xong): 2 mắt trước đã quy đổi cùng
// thang -> vuông góc khi FL = FR.
//   Lệch r = (FL - FR) / (FL + FR). Độ nhạy g = r thay đổi / độ quay và CHIỀU của nó phụ thuộc cách gắn mắt
//   (song song / chụm vào / xòe ra) -> KHÔNG đoán: lần căn đầu quay thử WALL_PROBE_DEG (gyro đo góc thật) để đo g,
//   rồi quay -r/g độ, đo lại, lặp tới khi còn lệch < WALL_ALIGN_TOL_DEG (g được cập nhật theo cát tuyến, nhớ cho lần sau)
// Độ chính xác bị giới hạn bởi bảng quy đổi FL -> FR: xe này g ~ 0.0032 / độ ở IR ~1100 (log 19:20: lệch phải ~5 độ
// <-> r +0.016) -> 2 mắt lệch 1% ~ căn sai ~1.5 độ. Đặt xe VUÔNG GÓC THẬT (áp ê-ke) ở IR ~1100, đọc cột r của
// print_LED rồi ghi vào WALL_R_OFFSET để bù (căn tường luôn diễn ra ở ~WALL_TARGET_MM nên chỉ cần đúng ở đó)
#define WALL_PRESENT_MM       85.0f           // CHỈ coi là có tường trước khi CẢ 2 mắt trước <= mức này (mm mũi - tường)
                                              // 12/12/2026: IR 800 -> 85 mm (bảng IRFR; IR 800 người dùng đặt 01/12)
#define WALL_R_OFFSET         0.0f            // r lúc xe vuông góc thật (bù sai số bảng quy đổi)
#define WALL_DIST_TOL_MM      1.0f            // Trước khi căn: mắt trước gần hơn WALL_TARGET_MM quá mức này thì lùi về đích
                                              // (12/12/2026: IR 120 ở ~3 cm ~ 1 mm; quay căn đưa 1 mắt lại gần thêm
                                              // chút, vẫn xa hơn WALL_STOP_MM)
#define WALL_DIST_START_MM    3.0f            // Trước khi căn: mắt trước gần hơn còn xa hơn WALL_TARGET_MM quá mức này
                                              // thì tiến tới đích (dừng sớm theo tốc độ tiến lại gần, WALL_STOP_LEAD_S).
                                              // 12/12/2026: IR 350 ~ 3 mm
#define WALL_CREEP_MMS        30.0f           // Vận tốc tiến / lùi khi chỉnh khoảng cách tới tường
#define WALL_APPROACH_MAX_MM  200.0f          // Tiến quá chừng này mà chưa tới đích (tường lùi theo?) -> thôi căn
#define WALL_SETTLE_MS        100             // Đứng yên liên tục chừng này ms mới đo IR để căn
#define WALL_REALIGN_DEG      2.0f            // Đã căn xong mà tường lệch đi quá mức này (ước lượng) -> căn lại
#define WALL_TURN_TIMEOUT_MS  1500            // 1 lần quay chỉnh quá lâu (kẹt bánh) -> thôi căn
// GIỚI HẠN THỜI GIAN 1 lần căn (người dùng yêu cầu 14/10/2026: căn bị "treo"): thấy tường mà sau chừng này ms vẫn chưa
// xong (tiến / lùi về đích, chờ đứng yên, quay thử, quay chỉnh, đo lại gyro) -> thôi căn (WS_FAIL): giữ hướng đang giữ,
// MPU không đổi. Đứng giữ hướng thì chỉ thử lại khi mất tường rồi có lại; Wall_Align trả về 0. Sim: căn bình thường
// 1-1.5s, phải bò tới tường ~30mm rồi căn ~2.5-3s (2500 đã cắt mất trường hợp này)
#define WALL_ALIGN_MAX_MS     2500
#define WALL_ALIGN_TIMEOUT_MS (WALL_ALIGN_MAX_MS + 500)   // Wall_Align chờ tối đa (dự phòng, ngắt tự thôi trước)
#define WALL_PROBE_DEG        4.0f            // Góc quay thử để đo độ nhạy g (chỉ lần đầu, hoặc sau 1 lần căn hỏng)
#define WALL_MIN_GAIN         0.002f          // |g| nhỏ hơn (r đổi < 0.2% / độ) -> không phải tường phẳng, không căn
#define WALL_ALIGN_TOL_DEG    0.5f            // Còn lệch (ước lượng) dưới mức này thì coi là vuông góc
#define WALL_ALIGN_ACCEPT_DEG 1.0f            // ... hoặc dưới mức này mà lần quay vừa rồi đã vượt qua (quay nhỏ hơn không được)
#define WALL_TURN_TOL_DEG     0.3f            // Sai số mỗi lần quay chỉnh (gyro)
#define WALL_TURN_COAST_S     0.03f           // Quay chỉnh: phanh sớm (tốc độ quay x thời gian này) bù đoạn trôi khi phanh
#define WALL_ALIGN_MAX_DEG    20.0f           // Không quay quá chừng này so với lúc bắt đầu căn
#define WALL_ALIGN_ITERS      5               // Số lần quay chỉnh tối đa
#define WALL_MEAS_N           25              // Đo IR: trung bình 25 mẫu cách nhau 2ms
#define WALL_REZERO_GYRO      1               // 1: vuông góc rồi thì đo lại offset gyro Z (0.5s, xe đứng yên) trước khi đặt hướng

// Bộ PID (dùng cho vòng vận tốc động cơ)
typedef struct {
    float Ks;            // Feedforward bù ma sát: PWM tối thiểu để bánh bắt đầu quay (cộng theo chiều)
    float Ks_rev;        // Như Ks nhưng cho chiều LÙI (vận tốc đặt < 0). 0 = dùng Ks (bánh trái lùi kẹt hơn, 01/12/2026)
    float Kf;            // Feedforward: PWM ước lượng cho 1 mm/s vận tốc đặt
    float Ka;            // Feedforward gia tốc: PWM cho 1 mm/s^2 (bù quán tính, = Kf * hằng số thời gian động cơ)
    float Kp;
    float Ki;
    float Kd;
    float integral;      // Tổng tích phân đã nhân Ki (đơn vị PWM)
    float prev_measure;  // Giá trị đo lần trước, dùng cho khâu D
    float prev_setpoint; // Vận tốc đặt lần trước, dùng tính gia tốc cho Ka
    float out_min;
    float out_max;
    float ff_extra;      // Feedforward thêm do Motor_Speed_Control đặt mỗi chu kỳ (phần quay của thân xe, xem ROT_*)
} PID_TypeDef;
// 1 mẫu ghi đáp ứng bước (mm/s và PWM, làm tròn thành số nguyên)
typedef struct {
    int16_t ref_l, meas_l, pwm_l;
    int16_t ref_r, meas_r, pwm_r;
} PIDLog_TypeDef;

extern PID_TypeDef pid_speed_left, pid_speed_right;
extern uint8_t motor_hw_ok;
extern volatile float target_speed_left, target_speed_right;
extern float ref_speed_left, ref_speed_right;
extern volatile uint8_t motor_pid_enable;
extern float speed_left_mms, speed_right_mms;
extern int32_t pwm_left, pwm_right;

// ===== KHỞI ĐỘNG (luồng chính) =====
void Motor_Init(void);                    // Bật PWM 4 kênh + encoder, kiểm tra chân, phanh 2 động cơ

// ===== ĐIỀU KHIỂN (luồng chính) =====
void Motor_SetSpeed(float left_mms, float right_mms);
void Motor_Stop(void);
void Motor_SetPWM(int32_t left, int32_t right);   // Duty trực tiếp (test tay khi PID tắt)

// ===== GỌI TRONG NGẮT =====
void Motor_Speed_Tick(void);              // Ngắt TIM9 mỗi 2ms: đọc encoder + chạy PID vận tốc
void Motor_EncoderCounts(uint16_t *left, uint16_t *right);   // Số đếm Motor_Speed_Tick vừa đọc (thô)

// ===== PID =====
#define PID_KS_BLEND_MMS      20.0f           // Vùng dốc tuyến tính làm mượt bước nhảy Ks / Ks_rev quanh setpoint = 0 (mm/s)
float PID_Compute(PID_TypeDef *pid, float setpoint, float measure, float dt);
void PID_Reset(PID_TypeDef *pid, float measure);
float Ramp(float current, float target, float max_step);

// ===== VÒNG NGOÀI: ĐI ĐÚNG QUÃNG ĐƯỜNG + GIỮ HƯỚNG / QUAY BẰNG GYRO =====
// Các hàm dưới CHỜ tới khi xe tới đích và dừng hẳn (gọi ở luồng chính, không gọi trong ngắt).
// Trả về 1: xong, 0: bị hủy (quay / cua lệch hướng quá MOTION_ABORT_DEG / quá MOTION_TIMEOUT_MS / IMU, động cơ chưa
// sẵn sàng / bị nhấc hoặc va chạm). Đi thẳng không hủy theo lệch hướng (25/10/2026)
extern float dist_left_mm, dist_right_mm; // Quãng đường cộng dồn từ vận tốc encoder (mm)
extern float odo_x_mm, odo_y_mm;          // Vị trí ước lượng (encoder + gyro), gốc = lúc gọi Motion_Begin()
void    Motion_Begin(void);               // Lấy vị trí + hướng hiện tại làm gốc (xe đứng yên), đo lại gyro (chặn ~0.5s)
void    Motion_SetOrigin(void);           // Như Motion_Begin nhưng không đo lại gyro (không chặn)
// Đi thẳng dist_mm (âm = lùi) với tốc độ tối đa speed_mms (KHÔNG giới hạn, chỉ bị chặn bởi sức động cơ, xem
// STRAIGHT_PWM_HEADROOM), giữ hướng bằng gyro.
// speed_mms = 0 hoặc dist_mm = 0: ĐỨNG GIỮ HƯỚNG - không đi, KHÔNG CHỜ (trả về ngay), ngắt TIM9 giữ mãi tới lệnh
// chuyển động khác (Move_Straight đi / Turn_Angle / Motor_SetSpeed / Motor_Stop). Xoay tay lệch đi thì xe tự
// quay về hướng cũ (theo đường ngắn nhất). Hướng giữ = hướng đích hiện tại (Motion_Begin() trước = hướng lúc đó).
// Kèm tường trước: lùi khi gần hơn WALL_STOP_MM, thấy tường thì tự căn vuông góc + đặt lại hướng MPU (xem khối WALL_).
// Đang giữ rồi thì gọi lại không làm gì -> gọi lặp trong while(1) được.
// Đi tới mà gặp tường trước giữa đường, hoặc đi đủ quãng đường mà trước mặt có tường (cả 2 mắt <= WALL_PRESENT_MM)
// (wall_guard = 1): tiến / lùi tới WALL_TARGET_MM, tự căn vuông góc, đặt lại hướng MPU rồi trả về 2
// (căn không được: 0, kết quả "dung truoc tuong nhung khong can duoc"). Đi đủ quãng đường, không có tường: 1
uint8_t Move_Straight(float dist_mm, float speed_mms);
// TỰ CĂN THEO TƯỜNG TRƯỚC VÀ CHỜ XONG (xe đứng yên, mũi hướng vào tường, 2 mắt trước cùng thấy tường): chạy đúng chế
// độ đứng giữ hướng ở trên cho tới khi căn xong: lùi về WALL_TARGET_MM nếu quá gần, quay tới khi FL = FR, đo lại
// offset gyro Z, ĐẶT LẠI HƯỚNG: hướng vuông góc với tường = hướng đích lúc gọi (hướng xe được lệnh đi) -> hệ hướng
// tuyệt đối được sửa theo tường, lệnh quay sau đó tính từ hướng đúng. Xong thì phanh đứng yên.
// Trả về 1: xong, 0: không có tường / căn không được (hướng đích giữ nguyên, MPU không đổi)
uint8_t Wall_Align(void);
// Bản KHÔNG CHẶN (giải mê cung): Wall_Align_Begin() (0: không bắt đầu được) rồi gọi Wall_Align_Poll() mỗi vòng lặp
// tới khi khác WALL_ALIGN_BUSY. Kết quả như Wall_Align (lỗi thì hướng đích giữ nguyên, MPU không đổi)
#define WALL_ALIGN_BUSY       0U
#define WALL_ALIGN_OK         1U
#define WALL_ALIGN_FAILED     2U
uint8_t Wall_Align_Begin(void);
uint8_t Wall_Align_Poll(void);
// ===== LÙI CHẠM TƯỜNG SAU: VUÔNG GÓC CƠ HỌC (Back_Align, 30/11/2026, người dùng) =====
// Xe đứng ở tâm ô, tường SAU lưng (vd ngõ cụt sau khi quay đầu, ô xuất phát). Các bước:
//   1. Lùi chậm BACK_APPROACH_MMS giữ hướng gyro, tới khi 1 bánh không có xung encoder BACK_STALL_MS (đuôi chạm tường).
//      Lùi quá BACK_MAX_MM chưa chạm: không có tường -> chạy về chỗ cũ, báo hỏng
//   2. Ép cả 2 bánh lùi hở vòng liên tục (30/11/2026, người dùng: ép lâu hơn), PWM tăng dần BACK_PUSH_PWM0 ->
//      BACK_PUSH_DUTY, bánh bên CHƯA chạm thêm BACK_PUSH_EXTRA (tới BACK_PUSH_PWM_MAX): thân xoay tới khi cả 2 góc đuôi áp
//      phẳng = VUÔNG GÓC CƠ HỌC. Ép ít nhất BACK_PUSH_MIN_MS, xong khi gyro đứng BACK_STILL_MS (tối đa BACK_PUSH_MAX_MS).
//      Không dừng sớm vì 1 bánh khựng (bản trước dừng ngay khi bánh tự do khựng do ma sát sàn -> xe còn chéo)
//   3. Phanh, đứng yên BACK_SETTLE_MS. Đo lại offset gyro Z (BACK_REZERO_GYRO: đang áp tường, đứng yên tuyệt đối)
//   4. Sửa gyro: hướng gyro = hướng đích đang giữ (pháp tuyến tường) + BACK_HEADING_OFFSET_DEG. Thân xoay khi ép hoặc
//      gyro lệch quá BACK_MAX_ROT_DEG (đuôi chạm cột / tường không phẳng) thì không đặt
//   5. Sửa vị trí (sai số encoder dồn lại): trục xe lúc áp tường cách mặt tường đúng BACK_AXLE_TO_TAIL_MM -> chạy tới
//      BACK_FWD_MM là về đúng tâm ô
// Va chạm: lùi 80 mm/s thì vận tốc mất < 0.12 m/s (COLLISION_DV_THRESHOLD_MS) -> collision.c không báo; lúc ép PID tắt.
// CẦN ĐO trên xe (Back_Align_Test in giá trị): BACK_AXLE_TO_TAIL_MM (tài liệu chỉ ghi "trục cách 1 đầu xe 30 mm",
// không rõ đầu nào), đuôi xe phẳng + vuông góc trục (lệch thì BACK_HEADING_OFFSET_DEG), BACK_PUSH_DUTY (đủ xoay thân,
// bánh không trượt)
#define BACK_ALIGN_BUSY       0U
#define BACK_ALIGN_OK         1U
#define BACK_ALIGN_FAILED     2U
uint8_t Back_Align_Begin(void);           // Không chặn. 0: không bắt đầu được (động cơ khóa / IMU chưa sẵn sàng / bị nhấc)
uint8_t Back_Align_Poll(void);            // Gọi mỗi vòng lặp tới khi khác BACK_ALIGN_BUSY
void    Back_Align_Abort(void);           // Hủy giữa chừng (Maze_Pause): phanh, thôi
uint8_t Back_Align(void);                 // Bản chặn: 1 xong (đã sửa hướng + vị trí), 0 hỏng
typedef struct {
    uint8_t result;                       // BACK_ALIGN_OK / BACK_ALIGN_FAILED (0: chưa chạy)
    uint8_t contact;                      // 1: đã chạm tường
    uint8_t first_side;                   // Bánh mất xung trước: 1 trái, 2 phải, 3 cùng lúc
    uint8_t snapped;                      // 1: đã đặt lại hướng gyro
    uint8_t zero_ok;                      // 1: đo lại offset gyro được
    float   contact_mm;                   // Quãng đã lùi tới lúc chạm (mm)
    float   pos_err_mm;                   // contact_mm - BACK_FWD_MM: trục lệch tâm ô trước khi căn (dương = lệch về phía trước)
    float   gyro_err_deg;                 // Hướng gyro lúc áp tường - pháp tuyến tường: sai số gyro đã sửa (độ)
    float   push_rot_deg;                 // Thân xe xoay khi ép (độ) = xe lệch tường bao nhiêu lúc chạm
    float   push_ms;                      // Thời gian ép
    float   pivot_ms, pivot_enc_deg;      // Xoay quanh bánh đã chạm: thời gian, góc theo encoder (độ)
    float   pivot_pwm;                    // PWM hở vòng bánh tự do đã lên tới lúc xoay
    float   bias_old_dps, bias_new_dps;   // Offset gyro Z trước / sau khi đo lại (độ/s)
    uint8_t false_contacts;               // Số lần "chạm" giả (ép mà 2 bánh vẫn lùi tiếp) trước khi chạm thật
} BackAlignInfo;
const BackAlignInfo *Back_Align_Info(void);   // Kết quả lần gần nhất
// Thử trên xe: xe ở TÂM 1 ô, tường sau lưng. `runs` lần, mỗi lần che mắt IR trái để chạy (có thể xoay / dời xe bằng
// tay trước). Lần 3k+1 cộng BACK_TEST_YAW_DEG (+/- xen kẽ) vào gyro, lần 3k+2 chạy tới BACK_TEST_POS_MM trước (sai số
// giả, xem lần căn có sửa đúng không). In USB như Straight_Test (bài 9 của tools/motor_char_report.py)
void Back_Align_Test(uint8_t runs);
// ĐO SAI SỐ MPU6500 CHỈ VỚI 1 TƯỜNG (Gyro_Wall_Test, 30/11/2026, người dùng: "chỉ có 1 bức tường, dùng căn chỉnh vật lý
// để MPU6500 lấy mẫu phân tích sai số"). Đuôi xe áp tường, 2 tiếng bíp, che mắt IR trái. Tiến 30 mm + Back_Align làm
// mốc (hướng thật = pháp tuyến tường), đứng yên GW_STATIC_MS (offset còn dư, nhiễu, trôi), rồi `reps` lần x mỗi tốc độ
// GW_RATES x trái / phải: tiến GW_SPIN_FWD_MM -> quay tại chỗ đúng GW_TURNS x 360 độ theo gyro (Turn_Angle) -> lùi về ->
// Back_Align: hướng thật lúc áp lại = mốc + 360 x n -> gyro sai bao nhiêu độ. Trái / phải ngược dấu = sai độ nhạy ->
// YAW_SCALE; cùng dấu = offset trôi. Theo tốc độ: độ nhạy có tuyến tính không. In USB (bài 10 của motor_char_report.py)
void Gyro_Wall_Test(uint8_t reps);
#define GW_RATES                  { 180.0f, 360.0f, 540.0f }   // Tốc độ quay tại chỗ (độ/s)
#define GW_N_RATES                3
#define GW_TURNS                  1       // Số vòng mỗi lần (1 vòng: gyro sai 1 % = 3.6 độ, đủ để Back_Align áp phẳng)
#define GW_SPIN_FWD_MM            70.0f   // Từ tâm ô ra thêm chừng này mới quay (thân quét ~81 mm quanh trục)
#define GW_STATIC_MS              10000U  // Đứng yên đo offset / nhiễu
#define GW_DECIM                  15      // Ghi 1 mẫu / 30 ms
extern float turn_speed_dps;              // Tốc độ quay tại chỗ tối đa của Turn_Angle (mặc định TURN_SPEED_DPS)
#define BACK_AXLE_TO_TAIL_MM      30.0f   /* TODO: cap nhat so do thuoc thuc te */ // Trục bánh -> mép đuôi xe (mm). CHƯA ĐO
                                          // (Back_Align_Test in số đo). Từ 11/12/2026 bộ giải còn đi thẳng luôn từ tường sau
                                          // (quãng đoạn bắt đầu ở -BACK_FWD_MM): sai số này dời mọi điểm đọc tường / nối cua
#define BACK_WALL_HALF_MM         6.0f    // Nửa bề dày tường (tường 12 mm)
#define BACK_FWD_MM               (0.5f * CURVE_CELL_MM - BACK_WALL_HALF_MM - BACK_AXLE_TO_TAIL_MM)  // Áp tường -> tâm ô
#define BACK_APPROACH_MMS         80.0f   // Lùi tới tường (mm/s)
#define BACK_MAX_MM               (BACK_FWD_MM + 55.0f)   // Lùi quá chừng này chưa chạm: không có tường (109 mm << 234 mm ô trống; đủ chạm khi phanh khẩn sớm tới -45 mm)
#define BACK_STALL_MS             40      // 1 bánh không có xung chừng này = chạm (80 mm/s: 1 xung / 16 ms)
#define BACK_MIN_MOVE_MM          2.0f    // Chỉ xét chạm khi CẢ 2 bánh đã lùi chừng này (bánh khựng lúc khởi động != chạm)
// Chạm GIẢ (30/11/2026, Curve_Test trên xe: 4/10 lần "chạm" khi mới lùi 10-34 mm, xe còn cách tường 20-44 mm: lúc khởi
// động trên sàn bánh mới 33-66 mm/s = ~40 ms/xung = đúng BACK_STALL_MS; ép hở vòng không có tường -> xe lao lùi, quay
// -165 độ/s rồi đập tường, thân vặn 5-14 độ). Nên: chỉ xét chạm khi CẢ 2 bánh đã đạt BACK_ARM_FRAC x vận tốc lùi (hoặc
// đã lùi BACK_ARM_MS), và lúc ép nếu CẢ 2 bánh vẫn lùi thêm > BACK_FALSE_MM = không có tường -> quay lại lùi tìm tường
#define BACK_ARM_FRAC             0.75f
#define BACK_ARM_MS               400
#define BACK_FALSE_MM             4.0f    // Tường thật: bánh bên chạm gần như không lăn (xe xoay quanh góc đuôi)
#define BACK_FALSE_MAX            3       // Quá chừng này lần chạm giả: hỏng
#define BACK_PUSH_PWM0            700     // Ép: PWM lúc đầu (> ma sát tĩnh trên sàn ~480-680)
#define BACK_PUSH_DUTY            1400    // ... tăng tới chừng này cả 2 bánh (PWM_MAX 2168)
#define BACK_PUSH_EXTRA           400     // ... bánh bên CHƯA chạm thêm chừng này để kéo thân xoay áp phẳng
#define BACK_PUSH_EXTRA_MS        400     // ... chỉ trong chừng này ms đầu, sau đó 2 bánh đều (không vặn xe lệch)
#define BACK_PUSH_PWM_MAX         1800    // ... không quá chừng này (~5 V lên động cơ đang bị chặn)
#define BACK_PUSH_RATE            3000.0f // ... tăng PWM / s
#define BACK_PUSH_MIN_MS          1200    // Ép ít nhất chừng này (không dừng sớm dù 1 bánh khựng)
#define BACK_PUSH_MAX_MS          2500    // Ép nhiều nhất
#define BACK_STILL_MS             150     // Sau BACK_PUSH_MIN_MS: gyro < BACK_SQUARE_DPS liên tục chừng này = đã áp phẳng, thôi ép
#define BACK_SQUARE_DPS           3.0f
#define BACK_PIVOT_MAX_DEG        25.0f   // Thân xoay quá chừng này khi ép: chạm cột / tường không phẳng -> hỏng
#define BACK_SETTLE_MS            80      // Phanh đứng yên chừng này rồi mới đo / đặt hướng
#define BACK_MAX_ROT_DEG          15.0f   // Xoay khi ép / lệch gyro quá mức này: không đặt lại hướng
// MÊ CUNG (HSM, Motion_AlignBackSnap; các bài test Back_Align vẫn đặt mọi lần): chỉ đặt lại hướng khi gyro lệch hướng ép
// >= mức này. Lệch nhỏ hơn độ chính xác của cú ép -> tin gyro (01/12/2026: tắt căn tường trước thì lùi chạm tường là mốc
// hướng duy nhất; mô phỏng 13 mê cung: đặt mọi lần, ép để thân lệch ~1 độ -> hệ hướng lệch ~1-1.4 độ, chuỗi cua zíc-zắc
// trôi ngang tới chạm tường ở 10/13 mê cung; không đặt: 13/13). Gyro trôi / sai thang lớn hơn thì cú ép vẫn sửa
#ifndef BACK_SNAP_MIN_DEG
#define BACK_SNAP_MIN_DEG         1.5f
#endif
#define BACK_HEADING_OFFSET_DEG   0.0f    // Hướng thân khi áp tường - pháp tuyến tường (đuôi không vuông góc trục)
#define BACK_REZERO_GYRO          1       // 1: đo lại offset gyro Z lúc áp tường (0.5 s)
#define BACK_FWD_MMS              200.0f  // Chạy tới tâm ô sau khi căn
#define BACK_ALIGN_TIMEOUT_MS     8000    // Cả lần căn quá chừng này (kẹt): phanh, báo hỏng
#define BACK_TEST_YAW_DEG         4.0f    // Back_Align_Test: sai số gyro giả
#define BACK_TEST_POS_MM          15.0f   // Back_Align_Test: sai số vị trí giả
extern uint8_t wall_guard;               // 1 (mặc định): dừng trước tường + tránh tường bên + căn tường khi đứng, 0: tắt
extern uint8_t wall_avoid_enable;        // 1 (mặc định AVOID_ENABLE): bật né tường / vật tức thời (Wall_Avoid)
extern volatile uint32_t wall_avoid_ticks;  // Số chu kỳ 2 ms đã né (từ lúc bật nguồn)
extern volatile float wall_avoid_min_gap;   // Khe dự đoán nhỏ nhất (mm) lúc né theo mắt bên (99 = chưa né)
// Cung hàng đợi MODE 2 (11/12/2026, CQ_*): số lần kết thúc sớm theo gyro / kéo dài rồi đủ góc / kéo dài hết mức chưa đủ góc,
// quãng kết thúc - chiều dài cung của cung gần nhất (mm, âm = sớm), số chu kỳ 2 ms đã né trong cung
extern volatile uint16_t cq_early_n;
extern volatile uint16_t cq_extend_n;
extern volatile uint16_t cq_extend_max_n;
extern volatile float    cq_end_s_mm;
extern volatile uint32_t cq_avoid_ticks;
// Cua khẩn cấp MODE 1 (12/12/2026, CURVE_EMG_*): số lần đã nhận / bị từ chối (lệnh tới quá trễ hoặc xe quá nhanh)
extern volatile uint16_t curve_emg_n;
extern volatile uint16_t curve_emg_refused_n;
// 12/12/2026 (solving_maze.h MAZE_EXPLORE_FORCE_CURVE): số lần nối cua bắt buộc mà xe nhanh hơn đường hãm về tốc độ vào cua
extern volatile uint16_t curve_force_fast_n;
extern uint8_t curve_side_check;         // 1 (mặc định): cua cong kiểm mắt phía rẽ ở CURVE_SENSE_BEFORE_MM, có tường thì hủy cua
extern uint8_t wall_center;               // 1 (mặc định): đi thẳng tới thì cân giữa ô theo tường bên (WALL_CENTER_), 0: tắt
#if USE_SLIP_GUARD
extern volatile uint32_t slip_guard_ticks;    // Số chu kỳ 2 ms đang coi là trượt (USE_SLIP_GUARD)
extern volatile uint16_t slip_guard_events;   // Số lần vào trạng thái trượt
#endif
extern volatile float wall_ctr_l_mm;      // Mốc giữa ô (mép thân - vách khi giữa ô) bên trái / phải (mm), xem LEDCAL_*
extern volatile float wall_ctr_r_mm;
// Cờ trạng thái đi giữa ô (chỉ để báo / log; từ 11/12/2026 không còn vùng chết, IR luôn kéo khi có vách chắc):
//   WALL_CENTER_STATE_IN_CENTER (1): lệch đã lọc <= WALL_CENTER_RETURN_MM, hoặc không có vách chắc để cân
//   WALL_CENTER_STATE_CORRECT   (0): lệch > WALL_CENTER_RETURN_MM so với mốc trái/phải MODE 3 -> IR đang kéo về giữa ô
#define WALL_CENTER_STATE_CORRECT   0U
#define WALL_CENTER_STATE_IN_CENTER 1U
extern volatile uint8_t wall_center_in_cell;
void Wall_CenterRef_Set(float l_mm, float r_mm);   // Luồng chính, xe đứng yên (2 float ghi lúc tắt ngắt)
void Wall_CenterRef_Default(void);                 // Về SIDE_WALL_EDGE_MM cả 2 bên
extern uint8_t wall_frame_enable;         // 1 (bản mê cung HSM): sửa hệ hướng gyro theo vách bên khi đi thẳng (WALL_FRAME_*)
extern volatile uint16_t wall_frame_fixes;   // Số lần đã sửa hệ hướng theo vách bên
extern volatile float wall_frame_last_deg;   // Lần sửa gần nhất (độ, đã nhân WALL_FRAME_GAIN)
// Gỡ lỗi MODE 1 (solving_maze.h MAZE_RECOVER_*): luồng chính, xe đứng (ST_RUN_DECIDE). Hướng lưới gần hướng đích nhất
// (bội 90 độ từ hướng lúc đặt gốc, Motion_SetOrigin / Motion_SetOriginISR). Lệch hướng gyro < min_deg: đặt hướng đích = hướng
// lưới, trả 0. Lớn hơn: đặt hướng đích = hướng hiện tại, trả góc cần quay (dương = trái) để gửi lệnh quay tại chỗ
float Motion_RecoverHeading(float min_deg);
// ĐI THẲNG KHÔNG CHỜ (giải mê cung chạy liên tục, solving_maze.c): như Move_Straight nhưng trả về ngay; đổi đích
// khi đang chạy (kéo dài: chạy tiếp không giảm tốc, rút ngắn: hãm vừa kịp dừng ở đích mới). Không tự căn tường
#define MOTION_STATUS_RUNNING 0U              // Đoạn đang chạy
#define MOTION_STATUS_DONE    1U              // Tới đích, đã đứng yên
#define MOTION_STATUS_WALL    2U              // Dừng sớm vì tường trước (<= WALL_TARGET_MM)
#define MOTION_STATUS_FAIL    3U              // Hủy: lệch hướng / nhấc xe / chưa sẵn sàng / bị lệnh khác cắt
#define MOTION_STATUS_CURVE_BLOCKED  4U       // Cua cong hủy vì phía rẽ có tường: xe đứng ở tâm ô góc, hướng cũ
uint8_t Move_Straight_Begin(float dist_mm, float speed_mms);   // 0: không chạy được
void    Move_Straight_SetTarget(float dist_mm);                // Quãng đường đích mới (từ lúc Begin)
float   Move_Straight_Traveled(void);                          // Quãng đường đã đi từ lúc Begin (mm)
uint8_t Motion_Status(void);                                   // MOTION_STATUS_*
// ĐIỂM HÃM của đoạn đang chạy: từ quãng đường dist_mm (cùng gốc Move_Straight_Traveled) trở đi v <= v_mms, trước đó
// hãm theo sqrt (MOVE_DECEL_MMS2) để tới đó đúng v_mms. v_mms <= 0: bỏ điểm hãm. Move_Straight_Begin xóa điểm hãm
void    Move_Straight_SetSlowPoint(float dist_mm, float v_mms);
// CUA CONG NỐI TIẾP, XE KHÔNG DỪNG (giải mê cung): đang đi thẳng tới (Move_Straight_Begin) thì đổi sang cua cong 90 độ
// (dir +1 trái, -1 phải) qua tâm ô góc cách gốc đoạn corner_mm. Ra khỏi cung, ngắt tự chuyển sang ĐI THẲNG theo hướng
// mới (như Move_Straight_Begin) và tăng Motion_CurveExits(): gốc đoạn mới = tâm ô góc (Move_Straight_Traveled tính từ
// đó), đích exit_mm, giữ vận tốc cuối cung tới khi có điểm hãm mới. Chưa ra cung: Move_Straight_Traveled vẫn tính theo
// đoạn cũ; phía rẽ có tường -> hủy cua, dừng ở tâm ô góc (MOTION_STATUS_CURVE_BLOCKED).
// Trả 0 (đoạn thẳng chạy tiếp như cũ): không phải đang đi thẳng tới, đã quá gần / qua đầu cung, hoặc đang quá nhanh để
// hãm kịp về vận tốc đầu cung -> người gọi tự xử lý (vd dừng ở tâm ô góc rồi quay tại chỗ)
uint8_t Move_Straight_ChainTurn(int8_t dir, float corner_mm, float exit_mm);
uint8_t Motion_CurveExits(void);          // Đếm số lần cua nối đã ra cung (quấn 255 -> 0): khác số lúc nối = đã sang đoạn mới
float   Smooth_Turn_Speed(void);          // Tốc độ VÀO cua tự tính (đầu cung, mm/s, xem VẬN TỐC DỌC CUNG bên dưới)
uint8_t Turn_Angle(float deg);            // Quay tại chỗ: dương = trái, âm = phải
uint8_t Turn_Angle_Begin(float deg);      // Như trên nhưng không chờ: theo dõi bằng Motion_Status(), 0 = không quay được
uint8_t Turn_Left(float deg);
uint8_t Turn_Right(float deg);
float   Robot_Heading(void);              // Hướng xe (độ), dương = trái, không quấn về +-180

// ===== CUA CONG 90 ĐỘ (Smooth turn, 22/10/2026). Giải mê cung dùng bản nối tiếp Move_Straight_ChainTurn (ở trên):
//       cùng quỹ đạo nhưng vào cua từ đoạn thẳng đang chạy và ra cua đi thẳng tiếp, không dừng. Smooth_Turn_Begin dưới
//       đây là bản đứng riêng (bắt đầu + kết thúc đứng yên ở tâm ô) cho Smooth_Turn_Test / Turn_Left / Turn_Right =====
// Chạy trong ngắt TIM9 (MOTION_CURVE), không chặn. Quỹ đạo tính theo QUÃNG ĐƯỜNG encoder s (không theo thời gian) ->
// hình dạng cua không đổi khi tốc độ thật lệch tốc độ đặt. Gốc: trục bánh ở tâm 1 ô, nhìn thẳng hành lang.
//   Pha A (tiếp cận): đi thẳng (giữ hướng gyro + cân giữa ô), hãm theo sqrt để tới ĐẦU CUNG đúng vận tốc đầu cung.
//     Đầu cung = tâm ô góc - D, D tính từ hình học quỹ đạo (không lấy biên ô). Trục còn cách tâm ô góc
//     CURVE_SENSE_BEFORE_MM: mắt bên phía rẽ phải thấy TRỐNG (> WALL_SIDE_PRESENT_MM), không thì hủy cua, dừng ở tâm
//     ô góc (MOTION_CURVE_BLOCKED). Tường trước gần bất thường (<= WALL_TARGET_MM) -> dừng (MOTION_WALL).
//   Pha B (cung): độ cong theo quãng đường k(s) = (pi/L) sin^2(pi s/L), tổng góc đúng 90 độ. Độ cong VÀ tốc độ đổi độ
//     cong đều liên tục -> gia tốc bánh không nhảy bậc (hình thang độ cong thì có). Vận tốc tâm v theo bảng VẬN TỐC
//     DỌC CUNG (bên dưới: chậm nhất giữa cung). Vận tốc góc mẫu w = k(s) v,
//     bánh: v_trai = v - w b/2, v_phai = v + w b/2 (PID vận tốc + ramp MAX_ACCEL như mọi chế độ khác, không đặt PWM).
//     Phản hồi: hướng đích = góc mẫu theta(s) (liên tục) + sửa lệch ngang; PD hướng (HEADING_KP / KD, khâu D so với
//     vận tốc góc mẫu). Lệch ngang = vị trí odometry (s encoder x hướng gyro) so với quỹ đạo mẫu tích phân cùng s.
//     Góc = gyro (Robot_Heading); encoder dùng cho quãng đường / vị trí và đối chiếu: chênh góc encoder - gyro trong
//     cung báo trượt bánh / TRACK_WIDTH sai (in trong báo cáo).
//   Pha C (ra): độ cong về 0 trơn (sin^2) nên vận tốc góc mẫu cua -> thẳng không nhảy. Giữ hướng đích = h0 +- 90
//     (tuyệt đối, KHÔNG reset góc). Giữ vận tốc cuối cung tới khi lệch hướng < CURVE_SETTLE_DEG và lệch ngang < CURVE_SETTLE_MM
//     mới tăng tốc lại, kèm giảm tốc / dừng trước tường như đi thẳng. Xong khi đủ quãng đường + đứng yên.
// HÌNH HỌC (scratchpad/curve/geom.py, thân 100x80, trục cách đuôi 30, ô 180, tường 12, ô góc kín trừ lối vào/ra):
//   L (cung)  D     R_min  v_banh_trong/v  hở nhỏ nhất (mũi ngoài)
//   120      70.1   38.2   +0.01          19.4 mm
//   140      81.8   44.6   +0.15          21.3 mm   <- chọn: bánh trong vẫn tiến, đầu cung trước điểm đọc mắt bên (90)
//   160      93.5   50.9   +0.25          23.1 mm      (D > 90: cung bắt đầu trước khi kịp đọc phía rẽ)
//   < 130: bánh trong phải quay lùi (ma sát tĩnh ~470 PWM khi đổi chiều). Quay tại chỗ quét 80.6 mm từ trục.
// VẬN TỐC DỌC CUNG tự tính 1 lần (bảng 71 điểm, Motor_Init): tại mỗi điểm lớn nhất có thể mà vẫn giữ bánh ngoài <=
//   CURVE_WHEEL_MAX_MMS, gia tốc ngang <= CURVE_A_LAT_MAX_MMS2 (bám đường), gia tốc từng bánh (đổi tốc + đổi độ cong)
//   <= CURVE_A_WHEEL_MAX_MMS2 (< MAX_ACCEL_MMS2 để ramp không méo quỹ đạo), gia tốc tâm <= MOVE_DECEL_MMS2 khi hãm /
//   CURVE_EXIT_ACCEL_MMS2 khi tăng. Độ cong lớn nhất ở giữa cung nên chỉ ở đó bị bánh ngoài chặn; đầu / cuối cung
//   (độ cong 0) nhanh hơn: xe vào cua nhanh, tự hãm dần tới giữa cung rồi tăng lại (24/10/2026; trước đó cả cung 1 tốc
//   độ = tốc độ giữa cung nên xe phải hãm sâu trước cua). L = 140: giữa cung ~243 mm/s (bánh ngoài 1.85 v = 450, ngang
//   0.13g), đầu / cuối cung ~334 mm/s (bị chặn bởi gia tốc bánh do đổi độ cong ở 1/4 cung)
#define CURVE_ARC_LEN_MM          140.0f      // 130 -> 140 ngày 11/12/2026 (người dùng: lấy quỹ đạo cua theo bản testflastspeed
                                              // 993ac19, cua dò map lệch / ra cua sát tường): D = 81.8 mm, R_min = 44.6 mm,
                                              // bánh trong +0.15 v. Cửa sổ nối cua MODE 1: 105 - 81.8 + 6 = 29.2 mm (cung 130:
                                              // 35.0). Cung 130 cũ: D = 76.0, R_min = 41.4, bánh trong +0.082 v
#define CURVE_CELL_MM             180.0f      // Kích thước ô (Smooth_Turn_Left_90 / Right_90: từ tâm ô tới tâm ô)
#define CURVE_V_MAX_MMS           300.0f      // Tốc độ tối đa đoạn tiếp cận / ra mặc định
#define CURVE_WHEEL_MAX_MMS       450.0f      // Bánh ngoài tối đa -> v giữa cung. Curve_Test 30/11/2026 trên xe ở mức này:
                                              // vào cung 335, giữa 243 mm/s, lệch hướng max 3.7-5.5 độ (động cơ còn dư
                                              // sức; tăng chỉ sau khi đo lại độ bám, Curve_Test phần A)
#define CURVE_A_LAT_MAX_MMS2      3000.0f     // Gia tốc hướng tâm tối đa (~0.3g, CHƯA ĐO độ bám bánh)
#define CURVE_A_WHEEL_MAX_MMS2    1500.0f     // Gia tốc tối đa mỗi bánh trong cung (đổi độ cong + đổi tốc) -> v đầu cung
#define CURVE_LAT_KP_DEG_PER_MM   0.5f        // Sửa lệch ngang: độ / mm (tắt dần sau ~115mm đi)
#define CURVE_LAT_MAX_DEG         5.0f
// 13/12/2026 (lỗi nhận cột thành tường ở ô 2 sau cua): cua dò map (MODE 1 / 3) không có vách lưng ô góc <= 60 mm thì lệch
// ngang đầu cung y0 lấy từ lệch ngang ước lượng trên đoạn tiếp cận (lat_est_mm: cân giữa ô theo vách bên chắc + trôi theo
// sai số hướng, + = lệch trái), kẹp CURVE_Y0_LAT_MAX_MM. Trước đây y0 = 0: xe lệch ngang y trước cua (vùng chết cân giữa
// ô cho phép tới 10 mm) thì sau khi quay 90 độ thành lệch DỌC y trên hướng mới mà odometry không thấy -> cửa sổ vách ô kế
// tiếp đặt sai chỗ. Có y0, khâu bám ngang trong cung kéo xe về quỹ đạo mẫu, ds_exit chiếu phần còn lại sang gốc đoạn sau.
// 0: như cũ
#ifndef CURVE_Y0_FROM_LAT
#define CURVE_Y0_FROM_LAT         0           // 13/12/2026: TẮT. Mô phỏng 13 mê cung: điểm đọc 115 + 5 mẫu cuối một mình đã
                                              // hết vách ảo (chùm tia 18.5 độ: 62 -> 0); bật thêm cờ này không bớt gì mà
                                              // chùm tia 24 độ làm Portugal kẹt (chạm, 4 lỗi). Giữ để thử A/B trên xe
#endif
#define CURVE_Y0_LAT_MAX_MM       10.0f
#define CURVE_SENSE_BEFORE_MM     SIDE_EYE_LOOK_MM   // Đọc mắt bên phía rẽ khi trục còn cách tâm ô góc chừng này
                                              // (91.5 mm > D 76.0 của cung: dư 15.5 mm để kịp hủy cua nếu phía rẽ bít)
#define CURVE_SETTLE_DEG          2.0f        // Pha C: lệch hướng / lệch ngang dưới mức này mới tăng tốc lại
#define CURVE_SETTLE_MM           3.0f
#define CURVE_EXIT_BLEND_MM       30.0f       // Pha C: đi được chừng này sau cung thì cân giữa ô theo tường bên (60 -> 30 ngày 13/12/2026)
#define CURVE_EXIT_ACCEL_MMS2     1000.0f     // Pha C: trần tốc độ tăng dần từ v cuối cung (không nhảy lên MAX_ACCEL ngay khi ra
                                              // cung); cũng là gia tốc tâm tối đa khi tăng tốc ở nửa sau cung
// Sửa vị trí dọc bằng MÉP TƯỜNG BÊN phía rẽ (tường hành lang vào hết ở cột góc -> mắt bên tụt): trục cách tâm ô góc bao
// nhiêu mm lúc mắt bên tụt (180 - 4.5 = 175.5 mm, đo thực nghiệm 3 log 03/12/2026: trung bình 175.2 mm).
#define CURVE_EDGE_POS_MM         156.0f      // 175.2 -> 165 -> 156 ngày 12/12/2026 (cùng mốc POST_EDGE_OFFSET_MM 24: 180 - 24)
#define CURVE_EDGE_MAX_CORR_MM    20.0f       // Sửa quá +-20 mm thì bỏ (cửa sổ bảo vệ thống nhất với POST_EDGE_MAX_CORR_MM)
#define CURVE_CHAIN_MIN_MM        (-6.0f)     // Bắt mềm đầu cung: ở 6 mm đầu cung sin^2 góc mẫu mới < 0.04 độ, lệch < 0.01 mm
#define CURVE_CHAIN_V_TOL_MMS     20.0f       // Nối cua: được nhanh hơn đường hãm về v đầu cung chừng này (ramp hãm 2000 >
                                              // MOVE_DECEL 1000 nên vẫn kịp)
// CUA KHẨN CẤP MODE 1 (12/12/2026, người dùng: "tạo hai hàm cua 90 độ riêng biệt: 1 hàm khi cua từ đoạn thẳng vào, một cái
// có quỹ đạo bắt đầu từ điểm kết thúc của hàm cua kia ... vừa thoát hàm cua xong, xe ko có khoảng cách để chuẩn bị cua thì
// dùng hàm này để cua khẩn cấp"). Cua thường (sin^2 L 140) ra cung ở tâm ô góc + 81.8 = 98.2 mm TRƯỚC tâm ô kế tiếp, đã qua
// điểm đọc (105, từ 12/12/2026 130 mm) của ô đó. Nếu phải rẽ ngay ở ô kế tiếp: cua khẩn cấp BẮT ĐẦU NGAY điểm ra cung (98.2 mm trước tâm ô góc
// mới) và RA CUNG như cua thường (81.8 mm sau tâm ô góc) -> nối tiếp được mãi (bậc thang trái-phải liên tục).
// Hình học C^2 lệch: độ cong sin^2 tăng dần trên L1, cos^2 giảm trên L2 (L1 > L2), tổng 90 độ, tính 1 lần khi khởi động
// (Curve_Params) để chân vào = 180 - D(L 140) và chân ra = D(L 140). Với L 140: L1 96.7, L2 57.2 mm, R nhỏ nhất 49.0 mm
// (cua thường 44.6), khe hở mũi - tường trước 21.3 mm (như cua thường) - scratchpad emg_geom.py.
// Luồng chính chỉ đọc được tường ô góc mới lúc ra cung nên lệnh luôn tới trễ vài ms: nhận trễ tới CURVE_EMG_LATE_MM sau đầu
// cung (đầu cung độ cong ~0: trễ 15 mm góc mẫu mới ~0.25 độ). Quá trễ / quá nhanh -> từ chối như cũ (dừng ở tâm ô góc)
#ifndef CURVE_EMG_ENABLE
#define CURVE_EMG_ENABLE          1
#endif
#define CURVE_EMG_LATE_MM         15.0f
#define CURVE_LOG_N               600         // Ghi 1 mẫu / 4ms cho báo cáo (600 x 18 byte)

// ===== HỒ SƠ TỐC ĐỘ THEO GIAI ĐOẠN MÊ CUNG (01/12/2026, người dùng: "dò map 0.8 m/s, đi đến đích 2 m/s, tính cua cong cho
//       từng tốc độ, giữ tốc độ cao khi di chuyển trong map") =====
// Mỗi hồ sơ có: gia tốc hãm (điểm hãm sqrt khi đi thẳng, tiếp cận / ra cua, nối cua), giới hạn ramp vận tốc đặt (phần chung
// + phần lái, CHỈ khi đi thẳng / cua), và giới hạn cua -> bảng vận tốc dọc cung riêng (cùng quỹ đạo sin^2 L 140: khi dò
// map phải quyết định rẽ ở điểm đọc 91.5 mm trước tâm ô góc nên D 81.8 không đổi được).
//   BASE   = hằng số cũ (MOVE_DECEL_MMS2, MAX_ACCEL_MMS2, CURVE_*): bản test, Curve_Test, Smooth_Turn_*. Vào cua 335 / giữa 243
//   SEARCH = dò map + quay về. 01/12/2026 (người dùng: "giảm tốc độ khi cua dò map phù hợp với tốc độ hiện tại", dò map
//            0.4 m/s): giới hạn cua = đúng mức BASE đã chạy trên xe (Curve_Test 30/11) -> vào cua 339, giữa cung 243 mm/s,
//            cung 505 ms, gia tốc ngang lớn nhất 1324 mm/s^2, PWM ~1080. Trước (tính cho 0.8 m/s): vào 480 / giữa 396, ở
//            0.4 m/s bị kẹp 400 suốt cung (~3500 mm/s^2 giữa cung). Hãm / ramp đi thẳng giữ 3000 / 3750
//   RUN    = chạy nhanh tới đích: vào cua 518, giữa cung 428 mm/s, cung 315 ms, PWM ~1820 (< PWM_MAX - STRAIGHT_PWM_HEADROOM)
// Tính bằng bản sao Curve_Profile (scratchpad curve2/prof.py). Hãm 2000 -> 518: 533 mm (~3 ô); BASE (1000): 1940 mm.
// Dò map: ô CÓ THỂ phải rẽ (tường trước chưa biết) tới điểm đọc ở tốc độ vào cua; dừng được từ điểm đọc (91.5 mm) tới
// sqrt(2 x 3000 x 91.5) = 741 mm/s. Chọn: RUN / SEARCH cách PWM tối đa còn ~150 / 340; R gia tốc ngang 4500 (0.46 g) /
// 4000 (0.41 g) và hãm 3500 (0.36 g) / 3000 (0.31 g) CHƯA ĐO độ bám trên xe (Curve_Test phần A) -> chạy thử Curve_Test
// / Straight_Test ở các mức này trước. Trượt khi hãm / cua: giảm MP_*_DECEL / A_LAT / A_WHEEL (bảng tự tính lại).
// Ramp = 1.25 x hãm: vận tốc đặt theo kịp đường hãm sqrt (như BASE 2000 / 1000) và >= gia tốc lệch trong cung
#define MPROF_BASE                0U
#define MPROF_SEARCH              1U
#define MPROF_RUN                 2U          // MODE 2 Tầng 1: Phương án Ổn định (mặc định, trượt < +-7 mm)
#define MPROF_RUN_MAX             3U          // MODE 2 Tầng 2: Phương án Tối đa tốc độ + Bù trượt + Reset Offset mạnh
#define MPROF_N                   4U
#define MPROF_IS_RUN(p)           (((p) == MPROF_RUN) || ((p) == MPROF_RUN_MAX))
#ifndef MP_SEARCH_DECEL_MMS2
#define MP_SEARCH_DECEL_MMS2      3400.0f     // Hãm 800 -> 0 trong 94.1 mm (< 130 mm MAZE_SENSE_BEFORE_MM), < 4000 ngưỡng trượt
#endif
#ifndef MP_SEARCH_RAMP_MMS2
#define MP_SEARCH_RAMP_MMS2       3800.0f     // Tối đa dưới ngưỡng trượt bánh < 4000 mm/s^2 (07/12/2026)
#endif
#ifndef MP_SEARCH_WHEEL_MAX_MMS
#define MP_SEARCH_WHEEL_MAX_MMS   450.0f      // 11/12/2026: về bộ số cua bản testflastspeed (= CURVE_WHEEL_MAX_MMS, Curve_Test
                                              // 30/11 trên xe). Cung 140: vào 339 / giữa 243 / ra 335 mm/s, bám ngang max 1324
                                              // (cũ: 900, cung 130 vào / ra 400, giữa 342, bám ngang max 3400)
#endif
#ifndef MP_SEARCH_A_LAT_MMS2
#define MP_SEARCH_A_LAT_MMS2      3000.0f     // 3400 -> 3000 (11/12/2026, = CURVE_A_LAT_MAX_MMS2, như bản testflastspeed)
#endif
#ifndef MP_SEARCH_A_WHEEL_MMS2
#define MP_SEARCH_A_WHEEL_MMS2    1500.0f     // 2600 -> 1500 (11/12/2026, = CURVE_A_WHEEL_MAX_MMS2, như bản testflastspeed)
#endif
#ifndef MP_SEARCH_EXIT_ACCEL_MMS2
#define MP_SEARCH_EXIT_ACCEL_MMS2 1000.0f     // 3400 -> 1000 (11/12/2026, = CURVE_EXIT_ACCEL_MMS2, như bản testflastspeed):
                                              // ra cua tăng tốc lại từ từ, chờ hết lệch hướng / lệch ngang
#endif
#ifndef MP_SEARCH_CURVE_VMAX_MMS
#define MP_SEARCH_CURVE_VMAX_MMS  400.0f      // Khóa cứng tốc độ vào cua & thoát cua MODE 1/3 đúng 0.4 m/s (07/12/2026)
#endif
#ifndef MP_RUN_DECEL_MMS2
#define MP_RUN_DECEL_MMS2         3600.0f     // 16/12/2026 (Tầng 1 Ổn định, Wall_Scan Lần 7/11): 4500 -> 3600 mm/s^2 dưới ngưỡng khóa phanh (~4400)
#endif
#ifndef MP_RUN_RAMP_MMS2
#define MP_RUN_RAMP_MMS2          4500.0f     // 16/12/2026 (Tầng 1): ramp hãm 1.25x decel (3600); tăng tốc thẳng do Ramp_LimitAtSpeed (3800->2800->1600) giữ riêng
#endif
// Đề-pa theo đường cong mô-men 3 vùng (Tầng 1 Ổn định): v < V1 dùng A1; V1..V2 giảm tuyến tính A1->A2; V2..V3 giảm A2->A3
#define MP_RUN_RAMP_V1_MMS        900.0f
#define MP_RUN_RAMP_V2_MMS        1500.0f
#define MP_RUN_RAMP_V3_MMS        2000.0f
#define MP_RUN_RAMP_A1_MMS2       3800.0f
#define MP_RUN_RAMP_A2_MMS2       2800.0f
#define MP_RUN_RAMP_A3_MMS2       1600.0f
#ifndef MP_RUN_DIFF_RAMP_MMS2
#define MP_RUN_DIFF_RAMP_MMS2     8000.0f     // MODE 2: ramp phần LÁI (phải - trái) / 2, giữ 8000 để không méo quỹ đạo cua & PD hướng nhanh
#endif
#ifndef MP_RUN_WHEEL_MAX_MMS
#define MP_RUN_WHEEL_MAX_MMS      2200.0f     // Trần bánh ngoài cho cua MODE 2 Tầng 1
#endif
#ifndef MP_RUN_A_LAT_MMS2
#define MP_RUN_A_LAT_MMS2         3800.0f     // 16/12/2026 (Tầng 1 Ổn định): 4000 -> 3800 mm/s^2 (chừa biên an toàn cho sàn gỗ)
#endif
#ifndef MP_RUN_A_WHEEL_MMS2
#define MP_RUN_A_WHEEL_MMS2       4200.0f     // 16/12/2026 (Tầng 1 Ổn định): 4500 -> 4200 mm/s^2
#endif
#ifndef MP_RUN_CURVE_VMAX_MMS
#define MP_RUN_CURVE_VMAX_MMS     1000.0f     // Trần chung mọi cua MODE 2 Tầng 1
#endif
// KHÓA TỐC ĐỘ RIÊNG TỪNG LOẠI CUA MODE 2 — TẦNG 1 ỔN ĐỊNH (MPROF_RUN)
#ifndef MP_RUN_VMAX_SS90
#define MP_RUN_VMAX_SS90          630.0f
#endif
#ifndef MP_RUN_VMAX_SS180
#define MP_RUN_VMAX_SS180         590.0f      // Đỉnh ở đoạn cung tròn giữa; vào / ra tự chặn ở ~450 bởi đoạn chuyển tiếp ngắn 23.9 mm
#endif
#ifndef MP_RUN_VMAX_SD45
#define MP_RUN_VMAX_SD45          900.0f
#endif
#ifndef MP_RUN_VMAX_DS45
#define MP_RUN_VMAX_DS45          MP_RUN_VMAX_SD45
#endif
#ifndef MP_RUN_VMAX_SD135
#define MP_RUN_VMAX_SD135         610.0f
#endif
#ifndef MP_RUN_VMAX_DS135
#define MP_RUN_VMAX_DS135         MP_RUN_VMAX_SD135
#endif
#ifndef MP_RUN_VMAX_DD90
#define MP_RUN_VMAX_DD90          520.0f      // 16/12/2026 (Tầng 1 Ổn định): 560 -> 520 mm/s (cung khe hẹp nhất R=43 mm)
#endif
#ifndef MP_RUN_VMAX_WIDE
#define MP_RUN_VMAX_WIDE          820.0f
#endif
#define CURVE_WIDE_LEN_MM         220.0f
#ifndef MP_WIDE_A_WHEEL_MMS2
#define MP_WIDE_A_WHEEL_MMS2      4200.0f     // Khớp MP_RUN_A_WHEEL_MMS2 Tầng 1
#endif
#ifndef MP_RUN_EXIT_ACCEL_MMS2
#define MP_RUN_EXIT_ACCEL_MMS2    3600.0f     // Bằng MP_RUN_DECEL_MMS2 để bảng cung đối xứng: v_entry == v_exit
#endif

// ===== MODE 2 TẦNG 2: PHƯƠNG ÁN TỐI ĐA TỐC ĐỘ + BÙ TRƯỢT TIỀN ĐỊNH + RESET OFFSET MẠNH (MPROF_RUN_MAX, 16/12/2026) =====
#ifndef MP_RUN2_DECEL_MMS2
#define MP_RUN2_DECEL_MMS2        4200.0f     // Sát dưới ngưỡng khóa phanh (~4400-4500), tránh gai -5500 mm/s^2
#endif
#ifndef MP_RUN2_RAMP_MMS2
#define MP_RUN2_RAMP_MMS2         5200.0f     // 16/12/2026 (Tầng 2): ramp hãm ~1.24x decel (4200); tăng tốc thẳng do Ramp_LimitAtSpeed (4300->3300->1900) giữ riêng
#endif
#define MP_RUN2_RAMP_V1_MMS       900.0f
#define MP_RUN2_RAMP_V2_MMS       1500.0f
#define MP_RUN2_RAMP_V3_MMS       2200.0f
#define MP_RUN2_RAMP_A1_MMS2      4300.0f
#define MP_RUN2_RAMP_A2_MMS2      3300.0f
#define MP_RUN2_RAMP_A3_MMS2      1900.0f
#ifndef MP_RUN2_DIFF_RAMP_MMS2
#define MP_RUN2_DIFF_RAMP_MMS2    8000.0f
#endif
#ifndef MP_RUN2_WHEEL_MAX_MMS
#define MP_RUN2_WHEEL_MAX_MMS     2400.0f
#endif
#ifndef MP_RUN2_A_LAT_MMS2
#define MP_RUN2_A_LAT_MMS2        4400.0f
#endif
#ifndef MP_RUN2_A_WHEEL_MMS2
#define MP_RUN2_A_WHEEL_MMS2      5000.0f
#endif
#ifndef MP_RUN2_WIDE_A_WHEEL_MMS2
#define MP_RUN2_WIDE_A_WHEEL_MMS2 5000.0f
#endif
#ifndef MP_RUN2_EXIT_ACCEL_MMS2
#define MP_RUN2_EXIT_ACCEL_MMS2   4200.0f     // Bằng MP_RUN2_DECEL_MMS2 để bảng cung đối xứng
#endif
#ifndef MP_RUN2_CURVE_VMAX_MMS
#define MP_RUN2_CURVE_VMAX_MMS    1100.0f
#endif
// Khóa cua chọn lọc theo khe hở (Tầng 2): nâng +12..15% ở cung khe rộng, giữ thận trọng ở cung khe hẹp (SD45 / SD135 / DD90)
#ifndef MP_RUN2_VMAX_SS90
#define MP_RUN2_VMAX_SS90         710.0f
#endif
#ifndef MP_RUN2_VMAX_SS180
#define MP_RUN2_VMAX_SS180        650.0f
#endif
#ifndef MP_RUN2_VMAX_SD45
#define MP_RUN2_VMAX_SD45         900.0f
#endif
#ifndef MP_RUN2_VMAX_DS45
#define MP_RUN2_VMAX_DS45         1000.0f
#endif
#ifndef MP_RUN2_VMAX_SD135
#define MP_RUN2_VMAX_SD135        610.0f
#endif
#ifndef MP_RUN2_VMAX_DS135
#define MP_RUN2_VMAX_DS135        630.0f
#endif
#ifndef MP_RUN2_VMAX_DD90
#define MP_RUN2_VMAX_DD90         570.0f
#endif
#ifndef MP_RUN2_VMAX_WIDE
#define MP_RUN2_VMAX_WIDE         930.0f
#endif
// Bù trượt tiền định (chỉ MPROF_RUN_MAX): dịch nhẹ move_start_mm theo gia tốc đặt thực tế vượt ngưỡng bám 3500 mm/s^2
// để giữ sai số dọc nằm gọn trong cửa sổ reset của PostEdge / DiagPost / FrontFix
#ifndef MP_RUN2_FF_SLIP_ENABLE
#define MP_RUN2_FF_SLIP_ENABLE    1
#endif
#define MP_RUN2_SLIP_ACC_THR      3500.0f     // Trên mức này lúc tăng tốc bắt đầu có wheelspin (+)
#define MP_RUN2_SLIP_ACC_K        0.000031f   // ~2.5% tại 4300 mm/s^2 (theo đo Wall_Scan Lần 7/11)
#define MP_RUN2_SLIP_BRK_THR      3500.0f     // Trên mức này lúc phanh bắt đầu có trượt lê (-)
#define MP_RUN2_SLIP_BRK_K        0.000035f   // ~2.5% tại -4200 mm/s^2 (kẹp quá mức <= 1000 mm/s^2 -> tối đa 3.5%, tránh bù lố trên sàn bám cao)
#define MP_RUN2_SLIP_BRK_VMIN     300.0f      // Chỉ bù trượt phanh khi v > mức này
#define MP_RUN2_SLIP_SEG_MAX_MM   20.0f       // Kẹp tổng lượng bù tiền định mỗi đoạn thẳng (+-20 mm)
// Ngưỡng reset định kỳ cường độ mạnh (chỉ MPROF_RUN_MAX)
#define MP_RUN2_PE_V_MIN_MMS      1200.0f     // PostEdge: trên tốc độ này mở cửa sổ 28 mm + tăng sàn Kalman gain >= 0.75
#define MP_RUN2_PE_MAX_CORR_MM    28.0f
#define MP_RUN2_PE_MIN_KG         0.75f
#define MP_RUN2_DP_MAX_CORR_MM    20.0f       // DiagPost: mở cửa sổ 20 mm (yêu cầu 2 đỉnh liên tiếp cùng dấu nếu |err| > 14), gain 0.65
#define MP_RUN2_DP_GAIN           0.65f
#define MP_RUN2_FF_WIN_MM         45.0f       // FrontFix: lấy mẫu sớm từ 45 mm trước đầu cung, cửa sổ sửa 28 mm
#define MP_RUN2_FF_GATE_MM        32.0f
#define MP_RUN2_FF_MAX_CORR_MM    28.0f
// BỘ PID & VÒNG NGOÀI RIÊNG CHO MODE 2 (MPROF_RUN, 07/12/2026):
//   - Kf nâng lên khớp sàn có tải Lần 10 (0.548 / 0.545 thay vì 0.509 / 0.505 -> triệt thiếu ~80 PWM ở 2 m/s)
//   - Ka giảm nhẹ (~11%) + Ki giảm nhẹ để chuyển tăng tốc <-> phanh gắt không vọt lố PWM / đọng tích phân
//   - Cửa sổ vận tốc 5 chu kỳ (10 ms) khi > 600 mm/s giảm trễ 5 ms; PD hướng cứng hơn (28 / 0.8), cân giữa ô <= 2.5 độ
#define MP_RUN_PID_KF_L           0.548f
#define MP_RUN_PID_KA_L           0.260f
#define MP_RUN_PID_KP_L           5.80f
#define MP_RUN_PID_KI_L           5.00f
#define MP_RUN_PID_KF_R           0.545f
#define MP_RUN_PID_KA_R           0.200f
#define MP_RUN_PID_KP_R           5.80f
#define MP_RUN_PID_KI_R           6.50f
#define MP_RUN_HEADING_KP         28.0f
#define MP_RUN_HEADING_KD         0.80f
#ifndef MP_RUN_WALL_CTR_MAX_DEG
#define MP_RUN_WALL_CTR_MAX_DEG   3.0f        // 14/12/2026: 1.95 -> 3.0 độ (kéo được ~9.4 mm/ô thay vì 6.1 mm/ô sau cua MODE 2;
                                              // đi kèm giảm WALL_CENTER_TAU_S 15 -> 7 ms và HEADING_D_TAU_S 20 -> 10 ms)
#endif
#ifndef MP_RUN_WALL_CTR_DEADBAND_MM
#define MP_RUN_WALL_CTR_DEADBAND_MM 3.5f      // 14/12/2026: vùng chết riêng cho MODE 2 (nhỏ hơn 6 mm của SEARCH để vào cua SD45/SD135 đúng khe)
#endif
#define MP_RUN_SPEED_WIN_TICKS    5U          // Cửa sổ 10 ms khi v > 600 mm/s ở MPROF_RUN (giảm trễ pha từ 13.7 -> 8.7 ms)
#define MP_RUN_CURVE_LEAD_S       0.005f      // Bù trễ pha 5 ms cho heading_target trong cung cua nhanh (CV_ARC)
// KẾT THÚC CUNG HÀNG ĐỢI MODE 2 THEO GYRO (11/12/2026, người dùng: "nếu quay đủ góc nên kết thúc hàm sớm, không phụ thuộc
// nhiều vào encoder"; chọn "kéo dài cung tới đủ góc"). Mọi loại cua run_queue[] (SS90 ... DD90, cung rộng); cua MODE 1 giữ nguyên.
//   - Gyro đã quay >= góc cua - CQ_GYRO_TOL_DEG và đã đi >= CQ_GYRO_MIN_FRAC x chiều dài cung -> kết thúc NGAY (sớm hơn encoder)
//   - Hết chiều dài cung (encoder) mà gyro chưa đủ góc -> KÉO DÀI: giữ vận tốc cuối cung, hướng đích = hướng cuối, PD quay
//     nốt tới đủ góc; tối đa thêm CQ_GYRO_EXTEND_MM rồi vẫn kết thúc (đoạn sau sửa nốt)
//   Gốc quãng đoạn kế tiếp vẫn = đầu cung + chiều dài cung (cộng bù dọc ds_exit như cũ): kết thúc sớm thì đoạn sau tự đi
//   thêm phần còn thiếu, kéo dài thì đoạn sau đã đi được phần dư
#ifndef CQ_GYRO_TOL_DEG
#define CQ_GYRO_TOL_DEG           1.0f        // Mô phỏng 13 mê cung: 0.5 -> 75 lần kéo dài hết 20 mm vẫn chưa đủ góc (cuối cung
#endif                                        // trễ 1.5-3 độ); 1.0 -> 0 lần, khe hở cua / đoạn chéo tốt hơn
#ifndef CQ_GYRO_MIN_FRAC
#define CQ_GYRO_MIN_FRAC          0.75f       // Gyro đủ góc quá sớm (< 75 % cung: va / trượt xoay) -> không tin, chạy tiếp theo cung
#endif
#ifndef CQ_GYRO_EXTEND_MM
#define CQ_GYRO_EXTEND_MM         20.0f
#endif
#define CQ_REF_STEPS              8U          // Kết thúc sớm: số bước tích phân phần cung mẫu còn lại (1 lần / cung)
// Lúc kéo dài: bỏ khâu lệch ngang (giữ xe lệch hướng ngược chiều), thêm vận tốc góc quay nốt = góc còn thiếu / TAU (kẹp
// MAX) cộng NGOÀI PD hướng (PD Kp 28 một mình cần ~50 ms = 45 mm ở 900 mm/s cho 1 độ, quá CQ_GYRO_EXTEND_MM)
#define CQ_GYRO_EXTEND_TAU_S      0.03f
#define CQ_GYRO_EXTEND_MAX_DPS    90.0f
// NÉ VA CHẠM TRONG CUNG HÀNG ĐỢI MODE 2 (11/12/2026, người dùng: "tạo các hàm tránh va chạm trong quá trình quay đủ góc").
// Trong cung mắt bên quét chéo qua cột / vách nên không dùng được ngưỡng chung của Wall_Avoid: mỗi loại cua, mỗi 1/10 cung,
// mỗi mắt (phía rẽ / phía ngoài) có 1 ngưỡng riêng = số đọc NHỎ NHẤT khi chạy đúng quỹ đạo (mô phỏng 13 mê cung + mê cung
// nhỏ, bảng cq_avoid_thr[] ở pid.c) trừ CQ_AVOID_MARGIN_MM. Đọc gần hơn ngưỡng -> lái ra xa
// CQ_AVOID_DEG_PER_MM x (ngưỡng - đọc), kẹp CQ_AVOID_MAX_DEG, cộng vào hướng đích lái (như sửa lệch ngang). Đoạn cung nào
// số đọc chuẩn đã quá gần (mắt nhìn xiên vào cột, < CQ_AVOID_MARGIN_MM + CQ_AVOID_MIN_MM) thì tắt né ở đoạn đó
// TRUYỀN LỆCH NGANG SANG CUNG KẾ TIẾP (13/12/2026, người dùng: "thêm truyền lệch ngang cv_elat sang cung kế tiếp").
// MODE 2, cung nối THẲNG vào cung (không có đoạn thẳng giữa): lệch ngang odometry lúc kết thúc cung trước (q_next_lat_mm,
// đã kẹp +-10 mm, + = lệch trái theo hướng cuối cung) x CURVE_ELAT_CARRY_K làm lệch ban đầu y0 của cung sau. Trước đây:
//  - cung bắt đầu vuông góc: y0 chỉ từ vách lưng IR <= 60 mm, không có vách thì 0 (bỏ mất lệch). Vách IR vẫn ưu tiên
//    (đo tuyệt đối, odometry không thấy trượt ngang)
//  - cung bắt đầu chéo (DS45 / DS135 / DD90) ngay sau cung: y0 = straight_diag_lat_mm, đã bị cung trước xóa về 0
// Đoạn thẳng nạp vào giữa thì xóa q_next_lat_mm (đoạn chéo đã nhận lệch này như cũ), nên chỉ tác dụng khi 2 cung liền nhau
#ifndef CURVE_ELAT_CARRY_ENABLE
#define CURVE_ELAT_CARRY_ENABLE   0           // 13/12/2026: tắt. Mô phỏng 9 lần cung nối cung: lệch odometry mang sang
                                              // đúng dấu với lệch thật 4/9 (IR vách lưng 7/7): lệch ngang sau cua chủ yếu do
                                              // lệch DỌC lúc vào cung, odometry không thấy
#endif
#define CURVE_ELAT_CARRY_K        1.0f        // 1: giữ nguyên lệch (như đã truyền sang đoạn chéo); < 1: giảm bớt
#ifndef CQ_AVOID_ENABLE
#define CQ_AVOID_ENABLE           1
#endif
#define CQ_AVOID_MARGIN_MM        5.0f
#define CQ_AVOID_MIN_MM           12.0f       // Ngưỡng dưới mức này: tắt (mắt bão hòa ở 10 mm)
#define CQ_AVOID_CAP_MM           30.0f       // Ngưỡng tối đa (phía mở, số đọc chuẩn rất xa: chỉ né khi thật sát)
#define CQ_AVOID_DEG_PER_MM       0.6f
#define CQ_AVOID_MAX_DEG          5.0f
// HÃM 2 BẬC khi DỪNG (đích đoạn thẳng / cuối pha ra cua): hãm theo hồ sơ tới MP_STOP_TAIL_MMS, đoạn cuối hãm nhẹ
// MOVE_DECEL_MMS2 (~MP_STOP_TAIL_MMS^2 / 2000 = 20 mm). Mô phỏng mê cung: hãm 3000 thẳng tới 0 làm xe vượt tâm ô ~9 mm
// (vòng vận tốc trễ khi hãm gắt) -> quay đầu tại chỗ (quét 80.6 mm, vách cách 84) chạm tường. Tốn ~0.1 s mỗi lần dừng.
// Điểm hãm về tốc độ vào cua (không dừng) vẫn hãm 1 bậc theo hồ sơ
#ifndef MP_STOP_TAIL_MMS
#define MP_STOP_TAIL_MMS          200.0f
#endif
typedef struct {
    float decel_mms2;          // Hãm (đường sqrt)
    float ramp_mms2;           // Ramp vận tốc đặt khi đi thẳng / cua
    float wheel_max_mms;       // Cua: bánh ngoài tối đa
    float a_lat_mms2;          // Cua: gia tốc ngang tối đa (cũng là trần né tường tức thời)
    float a_wheel_mms2;        // Cua: gia tốc mỗi bánh (đổi tốc + đổi độ cong)
    float exit_accel_mms2;     // Cua: tăng tốc nửa sau cung + pha ra
    float heading_kp;          // PD giữ hướng: Kp (độ/s / độ)
    float heading_kd;          // PD giữ hướng: Kd (độ/s / độ/s)
    float wall_ctr_max_deg;    // Trần góc lái cân giữa ô (độ)
    float curve_vmax_mms;      // Trần khóa tốc độ vào/ra cua (0 = không kẹp thêm)
    float diff_ramp_mms2;      // Ramp phần lái (phải - trái) / 2 khi đi thẳng / cua (BASE / SEARCH = ramp_mms2 như cũ)
} MotionProfile;

// ===== BỘ 7 (+1 CUNG RỘNG) CUNG CUA TỔNG QUÁT C^2 & CHẠY THẲNG CHÉO 45 ĐỘ CHO MODE 2 (09/12/2026) =====
// Neo đầu & cuối tại TRUNG ĐIỂM CẠNH Ô (Edge Midpoint). Hồ sơ độ cong C^2 thống nhất:
//   0 <= s < L_t            : kappa(s) = kappa_max * sin^2(pi * s / (2 * L_t))
//   L_t <= s < L_t + L_c    : kappa(s) = kappa_max
//   L_t + L_c <= s <= L_arc : kappa(s) = kappa_max * cos^2(pi * (s - L_t - L_c) / (2 * L_t)),  L_arc = 2*L_t + L_c
// Ràng buộc góc xoay chính xác: delta_theta_rad = kappa_max * (L_t + L_c). Khi L_c = 0 trở về thuần sin^2.
// Số liệu hình học đã kiểm chứng bằng tools/curve_geom_design.py trên thân xe thật 100x80 mm (x_rear=-30, x_front=+70):
// mọi cung đạt khoảng hở danh định >= 14.5 mm (cung rộng 90: 27.5 mm) và không quẹt cột khi lệch +-5 mm / +-2 độ.
typedef enum {
    CURVE_SS90      = 0U,      // Thẳng (0)   -> Thẳng (+90), 1 ô góc, thuần sin^2 (L=154 mm, R_min=49.0 mm, pre=post=0)
    CURVE_SS180     = 1U,      // Thẳng (0)   -> Thẳng (+180), chữ U qua 2 ô, C^2 (L=306.2 mm, R_min=89.8 mm, pre=post=0)
    CURVE_SD45      = 2U,      // Thẳng (0)   -> Chéo (+45), vào đường chéo, thuần sin^2 (L=183 mm, R_min=116.5 mm)
    CURVE_DS45      = 3U,      // Chéo (+45)  -> Thẳng (+90), thoát đường chéo, đối xứng gương của SD45
    CURVE_SD135     = 4U,      // Thẳng (0)   -> Chéo (+135), rẽ gắt vào đường chéo qua 2 ô, C^2 (L=202.5 mm, R_min=59.8 mm)
    CURVE_DS135     = 5U,      // Chéo (+45)  -> Thẳng (+180), thoát đường chéo gắt, đối xứng gương của SD135
    CURVE_DD90      = 6U,      // Chéo (+45)  -> Chéo (+135), bẻ góc 90 giữa 2 chuỗi chéo, thuần sin^2 (L=135 mm, R_min=43.0 mm)
    CURVE_SS90_WIDE = 7U,      // Thẳng (0)   -> Thẳng (+90), cung rộng 2 ô (L=220 mm, R_min=70.0 mm, pre=post=141.43 mm)
    CURVE_COUNT     = 8U
} CurveType_t;

typedef struct {
    float angle_deg;           // Độ lớn góc rẽ (độ): 45, 90, 135, 180
    float l_t_mm;              // Chiều dài đoạn chuyển tiếp sin^2 ở đầu và cuối cung (mm)
    float l_c_mm;              // Chiều dài đoạn cung tròn độ cong hằng ở giữa (mm, >= 0)
    float kappa_max;           // Độ cong đỉnh 1 / R_min (1/mm)
    float pre_mm;              // Đoạn thẳng đệm từ trung điểm cạnh vào tới đầu cung (mm, >= 0)
    float post_mm;             // Đoạn thẳng đệm từ cuối cung tới trung điểm cạnh ra (mm, >= 0)
    float v_turn_safe_mms;     // Vận tốc tâm an toàn sàn gỗ (A_lat=3600, V_whl=2000, A_wdiff=3500)
} CurveSpec_t;

#ifndef DIAG_STEP_MM
#define DIAG_STEP_MM              127.2792206f  // 180 / sqrt(2): bước giữa 2 trung điểm cạnh kề nhau trên đường chéo
#endif
#ifndef CURVE7_USE_MPROF_LIMITS
#define CURVE7_USE_MPROF_LIMITS   1             // 1: tính v_turn theo MotionProfile đang chọn (BASE chậm, RUN khớp bám MODE 2); 0: khóa v_turn_safe_mms
#endif
#ifndef DIAG_PILLAR_TRIG_MM
#define DIAG_PILLAR_TRIG_MM       13.5f         // 14/12/2026: khe chuẩn đỉnh trụ chéo 15.2 mm -> bắt đầu đẩy êm từ < 13.5 mm (lệch > 1.7 mm)
#endif
#ifndef DIAG_PILLAR_SAFE_MM
#define DIAG_PILLAR_SAFE_MM       DIAG_PILLAR_TRIG_MM  // Giữ tương thích macro cũ (= ngưỡng kích hoạt để lệnh lái liên tục từ 0 độ)
#endif
#ifndef DIAG_PILLAR_KP_DEG_MM
#define DIAG_PILLAR_KP_DEG_MM     0.80f         // 14/12/2026: tỉ lệ mượt 0.8 độ/mm (thiếu 1 mm -> 0.8 độ, thiếu 5 mm -> kẹp max 4.0 độ)
#endif
#ifndef DIAG_PILLAR_MAX_DEG
#define DIAG_PILLAR_MAX_DEG       4.0f          // Kẹp góc bẻ tránh trụ tối đa +-4 độ để không dao động trong kênh chéo hẹp
#endif
#ifndef DIAG_LAT_RATE_INV_S
#define DIAG_LAT_RATE_INV_S       8.0f          // 14/12/2026: 4.5 -> 8.0 1/s (tau 125 ms), dịch ngang song song né trụ nhanh hơn mà vẫn êm
#endif
#ifndef DIAG_LAT_MAX_DEG
#define DIAG_LAT_MAX_DEG          4.0f          // Trần góc lái bù lệch ngang odometry khi chạy thẳng chéo (độ)
#endif
// ĐẨY NGANG TRỤ CHÉO BẰNG 2 MẮT TRƯỚC + 2 MẮT BÊN (14/12/2026):
// Chạy chéo (straight_diag_mode): dùng cả mắt bên (< DIAG_PILLAR_TRIG_MM = 13.5 mm) và đúng 1 mắt trước gần trụ
// (< DIAG_FRONT_TRIG_MM = 80 mm) ĐỒNG THỜI mắt trước còn lại thoáng (> DIAG_FRONT_OTHER_MIN_MM = 140 mm, tự loại tường chắn).
// KHÔNG thay đổi heading_target và KHÔNG bơm xung góc trực tiếp vào w_pd: chỉ tạo lượng dịch ngang ra ngoài (mm) đưa
// vào straight_diag_lat_mm để khâu hồi vị ngang (DIAG_LAT_RATE_INV_S) dịch xe theo quỹ đạo chữ S rồi tự duỗi thẳng lại 45 độ.
#ifndef DIAG_FRONT_AVOID_ENABLE
#define DIAG_FRONT_AVOID_ENABLE   1
#endif
#define DIAG_FRONT_TRIG_MM        80.0f         // 1 mắt trước gần hơn mức này: tạo lệnh dịch ngang ra ngoài (60 -> 80 mm)
#define DIAG_FRONT_OTHER_MIN_MM   140.0f        // Mắt trước còn lại phải lớn hơn mức này mới kích hoạt đẩy ngang (thoáng)
#define DIAG_FRONT_WALL_MM        100.0f        // Giữ tương thích macro cũ (đã được DIAG_FRONT_OTHER_MIN_MM = 140 mm bao hàm chặt hơn)
#define DIAG_FRONT_LAT_K          0.15f         // mm dịch ngang cho mỗi mm thiếu dưới DIAG_FRONT_TRIG_MM
#define DIAG_FRONT_LAT_MAX_MM     8.0f          // Trần dịch ngang theo mắt trước (mm)
#define DIAG_SIDE_NEAR_PUSH_MM    5.0f          // Mức dịch ngang tối thiểu khi mắt bên bão hòa <= IR_SIDE_NEAR_MM (mm)
#define DIAG_FRONT_KP_DEG_MM      0.08f         // Giữ tương thích macro cũ
#define DIAG_FRONT_MAX_DEG        4.0f          // Giữ tương thích macro cũ
#ifndef DIAG_POST_DETECT_MM
#define DIAG_POST_DETECT_MM       44.0f         // 16/12/2026: 28 -> 44 mm (Wall_Scan Lần 7 chéo 2 m/s: đỉnh trái đọc 19-37 mm,
                                                // phải 13-31 mm; 28 mm bỏ sót 50 % cột trái, nền trống 110-192 mm)
#endif
#ifndef DIAG_POST_RELEASE_MM
#define DIAG_POST_RELEASE_MM      60.0f         // 16/12/2026: 38 -> 60 mm (ra khỏi vùng đỉnh trụ chéo -> chốt cực tiểu, nền > 110 mm)
#endif
#ifndef DIAG_POST_LOOK_L_MM
// 16/12/2026: sửa lỗi đảo dấu & thiếu ~30 mm của bản 13/12 (53.6 / 65.1 bị nhiễm bẩn bởi tường ngang Lần 4 Lượt 2).
// Khớp đồng thời hình học LED (SIDE_EYE_FWD 70 + (40 - 25 + 15.2)*tan) với Lần 4 Lượt 1, Lần 5, Lần 7 chéo 2 m/s (+12.4 mm)
// và Lần 8: trái 70 + 30.2*0.445 = 83.4 mm, phải 70 + 30.2*0.130 = 73.9 mm (tại khe chuẩn d = 15.2 mm).
#define DIAG_POST_LOOK_L_MM       83.4f       // Tầm nhìn trước trục của mắt TRÁI tại đỉnh trụ chéo (d = 15.2 mm)
#endif
#ifndef DIAG_POST_LOOK_R_MM
#define DIAG_POST_LOOK_R_MM       73.9f       // Tầm nhìn trước trục của mắt PHẢI tại đỉnh trụ chéo (d = 15.2 mm)
#endif
#ifndef DIAG_POST_REF_MM
#define DIAG_POST_REF_MM          15.2f       // Khe mép thân - đỉnh trụ chuẩn ở giữa kênh chéo 45 độ (mm)
#endif
#ifndef DIAG_POST_IR_DELAY_S
// 14/12/2026: DiagPost_Update chuyển sang đọc IR_L_MedMM()/IR_R_MedMM() (trung bình bỏ đỉnh/đáy 10 mẫu DMA 2 ms trong
// adc.c, không qua IIR -> đỉnh trụ sắc nét, trễ chỉ ~2.0 ms thay vì 8.7 ms của bộ lọc cũ vốn gây lệch hệ thống ~+11 mm).
#define DIAG_POST_IR_DELAY_S      0.0020f
#endif
#ifndef DIAG_POST_LOOK_MM
#define DIAG_POST_LOOK_MM         (0.5f * (DIAG_POST_LOOK_L_MM + DIAG_POST_LOOK_R_MM))
#endif
#ifndef DIAG_POST_MAX_CORR_MM
#define DIAG_POST_MAX_CORR_MM     14.0f         // Cửa sổ chấp nhận hiệu chỉnh dọc theo đỉnh trụ chéo (+-14 mm << 63.6 mm nửa bước)
#endif
#ifndef DIAG_POST_GAIN
#define DIAG_POST_GAIN            0.50f         // Hệ số giảm chấn khi dịch move_start_mm theo đỉnh trụ chéo
#endif

// SỬA ĐIỂM BẮT ĐẦU CUNG THEO TƯỜNG TRƯỚC (FrontFix, 13/12/2026, MODE 2 run_queue[]). Đoạn thẳng vuông góc ngay trước cung
// SS90 / SS180 / SD135 mà ô bắt đầu cung có tường trước (theo bản đồ, solving_maze.c RunQueue_FrontRef): trong
// FRONT_FIX_WIN_MM cuối đoạn, so quãng còn lại theo encoder với số đọc 2 mắt trước (mm mũi - tường, TB 2 mắt, bù trễ lọc
// IR) trừ mốc (FRONT_FIX_EDGE_MM - pre của cung); còn FRONT_FIX_APPLY_MM tới đầu cung thì dời gốc đoạn (như PostEdge) theo
// sai số trung bình. Lý do: sai số dọc (PostEdge / cung trước) đổi dấu qua mỗi cung chữ U và không có cạnh cột nào sửa
// giữa 2 chữ U; SS180 vào trễ 1 mm là mất ~1 mm khe tới tường trước ô góc (sim apec2011, mô hình tia cũ: trễ 10.6 mm -> 0.4 mm)
#ifndef FRONT_FIX_ENABLE
#define FRONT_FIX_ENABLE          1
#endif
#define FRONT_FIX_EDGE_MM         104.0f      // Mũi - tường trước khi trục ở trung điểm cạnh vào ô: 180 - 6 (nửa vách) - 70 (trục ->
                                              // mũi, x_front thân xe). CHƯA đo trên xe: đặt trục đúng mép ô, print_LED dF phải ~104
#define FRONT_FIX_WIN_MM          30.0f       // Lấy mẫu khi còn <= 30 mm tới đầu cung (số đọc <= ~134 mm, còn trong bảng 140 mm)
#define FRONT_FIX_APPLY_MM        4.0f        // Còn <= 4 mm (2 ms ở 2 m/s): chốt và sửa 1 lần
#define FRONT_FIX_MIN_N           4U          // Ít nhất 4 mẫu hợp lệ (8 ms) mới sửa
#define FRONT_FIX_EYE_DIFF_MM     12.0f       // 2 mắt lệch nhau quá mức này (xe xiên / mắt chạm mép cột): bỏ mẫu
#define FRONT_FIX_HEAD_DEG        3.0f        // Lệch hướng đích quá mức này: bỏ mẫu
#define FRONT_FIX_GATE_MM         25.0f       // Sai số 1 mẫu quá mức này (đọc nhầm): bỏ mẫu
#define FRONT_FIX_MAX_CORR_MM     20.0f       // Sai số trung bình quá mức này: không tin, không sửa (= POST_EDGE_MAX_CORR_MM). 13/12/2026: 15 -> 20, sim alljapan-029 SD45 lệch -13.5 mm làm sai số trước SD135 ~17 mm bị bỏ, cung lệch -17.7 mm; 20: sửa +16.9, còn -1.0 mm
#define FRONT_FIX_GAIN            1.0f
#define FRONT_FIX_LAG_S           0.003f      // Trễ đọc IR (adc.c 13/12/2026: khối trung bình 2 ms ~1 ms + IIR IR_FILT_K 0.6 ~1.3 ms
                                              // + mắt thu ~0.5 ms): số đọc chậm -> xa hơn thật. Chưa đo trên xe
#define FRONT_FIX_MIN_MMS         150.0f      // Chậm hơn: không lấy mẫu
#define FRONT_FIX_MIN_STRAIGHT_MM 40.0f       // Đoạn thẳng ngắn hơn: không đủ cửa sổ, không gắn mốc
extern volatile uint16_t ff_fix_n, ff_skip_n;   // Số lần đã sửa / có mốc mà không sửa (thiếu mẫu, sai số quá cửa sổ)
extern volatile float    ff_last_mm;            // Lượng sửa gần nhất (mm, âm = xe trễ hơn encoder tưởng)

const CurveSpec_t *Curve_GetSpec(CurveType_t type);
float   Curve_SpecSpeed(CurveType_t type, uint8_t profile_idx);
void    Curve7_Single_Test(CurveType_t type, int8_t dir, float speed_scale);
void    Diag_Zigzag_Test(uint8_t diag_steps, float v_straight_mms, uint8_t with_dd90);
void    Motion_SetProfile(uint8_t p);       // Chỉ gọi khi xe ĐỨNG YÊN (luồng chính): đổi hồ sơ cho đoạn thẳng / cua sau
uint8_t Motion_GetProfile(void);
const MotionProfile *Motion_ProfileOf(uint8_t p);
float   Smooth_Turn_SpeedOf(uint8_t p);     // Tốc độ vào cua của hồ sơ p (Smooth_Turn_Speed = của hồ sơ đang chọn)
float   Smooth_Turn_MidSpeedOf(uint8_t p);  // Tốc độ giữa cung (chậm nhất) của hồ sơ p
float   Smooth_Turn_WideSpeed(void);        // Cung rộng (chạy nhanh): tốc độ vào cung (mm/s)
float   Curve_WideD(void);                  // Cung rộng: đầu cung cách tâm ô góc (mm)
float   Curve_NormalD(void);                // Cung thường (CURVE_ARC_LEN_MM): đầu cung cách tâm ô góc (mm, ~81.8)
// dir: +1 trái, -1 phải. approach_mm: trục -> tâm ô góc; exit_mm: tâm ô góc -> điểm dừng trên hướng mới (đều >= D).
// v_turn_mms <= 0: tự tính. Theo dõi bằng Motion_Status(): RUNNING -> DONE / WALL / FAIL (phía rẽ có tường, lệch hướng
// > MOTION_ABORT_DEG, bị nhấc...). 0: không bắt đầu được
uint8_t Smooth_Turn_Begin(int8_t dir, float approach_mm, float exit_mm, float v_turn_mms, float v_max_mms);
uint8_t Smooth_Turn_Left_90(void);        // Từ tâm ô hiện tại: tới ô kế, cua trái, dừng ở tâm ô sau cua. Không chặn
uint8_t Smooth_Turn_Right_90(void);
// THỬ (chặn, ngoài floodfill): xe đứng TÂM 1 Ô, nhìn thẳng hành lang, ô góc cách cells ô phía trước (1 hoặc 2; muốn
// đo / dùng mép tường bên thì 2: mắt chéo thấy hết tường ngay ~2mm sau tâm ô trước ô góc), mở phía rẽ. Đo lại gyro,
// cua, in báo cáo qua UART (HC-05); print_log = 1 in thêm CSV từng 4ms (s, góc mẫu / thật, lệch ngang, vận tốc bánh)
#if APP_OLD_TESTS
void    Smooth_Turn_Test(int8_t dir, uint8_t cells, float v_max_mms, uint8_t print_log);
#endif
// NHẤC / ĐẶT XE (tự động, xem mpu6500.h): nhấc lên thì mọi lệnh chạy bị hủy / từ chối (trả 0), động cơ phanh;
// đặt xuống nằm yên ~1s thì hướng lúc đặt = góc 0, LED PB15 sáng. Lệnh chạy dở KHÔNG tự chạy tiếp.
void    Motion_OnLifted(void);            // Bản test: ngắt TIM9 gọi khi robot_lifted bật (hủy chuyển động, phanh)
void    Motion_OnPlaced(void);            // Bản test: ngắt TIM9 gọi khi robot_lifted về 0 (hướng + vị trí làm gốc)
#if APP_MAZE
// ===== HSM (robot_hsm.c): CHỈ gọi trong ngắt TIM9. Cơ chế chuyển động suy ra từ trạng thái xe =====
#include "robot_hsm.h"
extern volatile uint8_t motor_output_enable;     // 0: mọi CCR = 0 (FEAT_MOTOR_OUTPUT tắt)
void     Motor_Sensors_Tick(void);              // Bước 1: encoder, vận tốc, quãng đường, odometry, IR_Tick
void     Motion_PID_Step_2ms(RobotState_t st, uint8_t wall_pid);   // Bước 3: vòng ngoài + ramp + PID theo trạng thái
void     Motion_BrakeHold(void);                // Bước 3 ở trạng thái tĩnh: phanh, xả PID
void     Motion_SetOriginISR(void);             // Hướng + vị trí hiện tại làm gốc
// start_off_mm (11/12/2026): trục đang ở trước tâm ô bắt đầu chừng này (áp tường sau: BACK_FWD_MM), quãng đoạn bắt đầu
// ở -start_off_mm. Trả giới hạn ms (tính cả start_off_mm)
uint32_t Motion_LoadStraight(float dist_mm, float speed_mms, float slow_mm, float slow_v, float start_off_mm);
void     Motion_UpdateStraight(float dist_mm, float slow_mm, float slow_v);
void     Motion_LoadBrake(uint8_t now);
void     Motion_LoadBrakeFromCurve(uint8_t now);
uint8_t  Motion_ChainCurve(int8_t dir, float corner_mm, float exit_mm, uint8_t wide, uint8_t emg, uint8_t force);
                                                                     // dir +1 trái, -1 phải; wide: cung rộng; emg: cua khẩn
                                                                     // cấp ngay sau cua; force: không từ chối vì quá nhanh
void     Motion_GetCurveDiag(uint8_t *ref_why, uint8_t *ref_emg, float *ref_room_mm,
                             uint8_t *blk_emg, float *blk_ir_mm);    // Chẩn đoán lý do từ chối / chặn cua nối (13/12/2026)
uint8_t  Motion_LoadCurve(int8_t dir, float approach_mm, float exit_mm, float v_turn_mms, float v_max_mms);
void     Motion_LoadChainExit(void);
void     Motion_LoadPivot(float deg);           // Dương = trái
void     Motion_LoadAlignFront(void);
void     Motion_LoadAlignBack(void);
void     Motion_AlignBackSnap(void);
void     Motion_AlignBackZeroDone(uint8_t ok);
void     Motion_LoadAlignBackFwd(float dist_mm);
float    Motion_BackReturnDist(void);
void     Motion_QueueResetISR(void);            // Xóa trạng thái nối chuỗi run_queue[] (gọi khi bắt đầu / thoát hàng đợi)
uint32_t Motion_LoadQueueStraight(float dist_mm, float v_max_mms, float v_end_mms, uint8_t is_diag, float diag_edge_off_mm, uint8_t stop_at_end,
                                  float front_ref_mm);
uint32_t Motion_LoadQueueArc(CurveType_t type, int8_t dir, float v_turn_mms);
#endif
extern float yaw_scale;                   // Độ nhạy gyro đang dùng (khởi đầu = YAW_SCALE, Gyro_Spin_Calibrate sửa)

// ===== TEST / DEBUG (luồng chính) =====
#if APP_OLD_TESTS                         // Bài test động cơ cũ (app_config.h)
void PID_Test(uint8_t print_raw);
void print_SpeedPID(void);
#endif
// Đi hình chữ nhật: thẳng length -> quay phải 90 -> thẳng width -> quay phải ... (4 cạnh) về chỗ cũ, rồi in báo cáo
#if APP_OLD_TESTS
void Rectangle_Test(float length_mm, float width_mm);
#endif
// ĐI THẲNG TỐC ĐỘ CAO (30/11/2026): chạy `runs` lần, lần k đi thẳng dist_mm với trần v_first + k x v_step (mm/s),
// ví dụ Straight_Test(2000, 800, 400, 3) = 800 / 1200 / 1600. Mỗi lần: chờ STRAIGHT_TEST_PREP_MS (đặt xe ở vạch) ->
// chờ hết khóa nhấc -> đặt lại gyro -> còi -> chạy, ngắt TIM9 ghi RAM (không in) -> còi -> tự lùi về vạch
// (STRAIGHT_TEST_RETURN). Xong hết: phanh, chờ máy tính mở cổng COM USB, in CSV + tóm tắt (tools/motor_char_report.py).
// Đo: tốc độ thật đạt được, thời gian tăng tốc, quãng hãm so với dự tính, trượt bánh (encoder so với gia tốc kế),
// PWM chạm trần, lệch hướng / lệch ngang. Cần sàn trống dài dist_mm + ~0.5 m: ở tốc độ cao mắt IR trước KHÔNG
// dừng kịp trước tường. Một lần chạy: Straight_Test(500, 250, 0, 1)
void Straight_Test(float dist_mm, float v_first_mms, float v_step_mms, uint8_t runs);
void Straight_Test_Poll(void);            // Gọi trong while(1): máy tính gửi ký tự bất kỳ -> in lại

// BÀI TEST QUÉT TƯỜNG 8 Ô TỪ VỊ TRÍ ĐUÔI ÁP SÁT TƯỜNG SAU (03/12/2026; 07/12/2026: dùng bộ PID MODE 2 / MPROF_RUN):
// Đặt đuôi xe áp sát vào tường sau, gọi Wall_Scan_4Cells_Test(speed_mms) (truyền <= 0 dùng mặc định 400 mm/s).
// Chờ nhận 1 ký tự qua USART (hoặc che mắt IR trái rồi bỏ tay) -> đứng yên 0.8 s -> nạp hồ sơ & PID MODE 2 (MPROF_RUN) ->
// zero gyro 0.5 s -> còi 1 tiếng -> đi thẳng đúng WALL_SCAN_TEST_CELLS ô, ghi RAM mỗi 2 ms -> dừng hẳn -> khôi phục hồ sơ
// cũ -> còi 2 tiếng -> gửi toàn bộ bảng số liệu CSV qua USART (UART_Print). Chạy được ở cả APP_MAZE = 1 và APP_MAZE = 0.
// 15/12/2026: 4 -> 8 ô (1440 mm) để có gấp đôi số cột / cạnh vách mỗi lượt. Tên hàm giữ nguyên (main.c đang gọi).
//   Vùng đệm 16 B / mẫu: 36000 B (2250 mẫu = 4.5 s) không đủ cho 8 ô (300 mm/s ~5.3 s, 200 mm/s ~7.6 s) -> mượn
//   WALL_SCAN_MAX_SAMPLES mẫu (72000 B, vùng đệm chung nhóm APP_TEST_MOTION ~81.9 KB): 9 s ở 2 ms/mẫu, 18 s ở 4 ms/mẫu.
//   In CSV qua HC-05 9600 baud ~1 ms/ký tự: 8 ô ở 300 mm/s ~2650 dòng x ~60 ký tự -> ~2.7 phút.
#define WALL_SCAN_TEST_CELLS       8U
#define WALL_SCAN_TEST_DIST_MM     ((float)WALL_SCAN_TEST_CELLS * CURVE_CELL_MM)   // 1440.0 mm
#define WALL_SCAN_MAX_SAMPLES      4500U
#define WALL_SCAN_DEFAULT_MMS      400.0f
void Wall_Scan_4Cells_Test(float speed_mms);

// BÀI TEST TĂNG TỐC TỐI ĐA 5 Ô (900 mm) LÊN 4 m/s + GIẢM TỐC 3 Ô (540 mm) VỀ 0 DÙNG PID MODE 2 (MPROF_RUN):
// Nạp bộ PID & vòng ngoài giữ hướng MPU6500 của MODE 2 (MPROF_RUN: Kf/Ka/Kp/Ki riêng, cửa sổ vận tốc 5 chu kỳ > 600 mm/s,
// heading_kp/kd = 28/0.8, ramp = 8000 mm/s^2 có Ramp_AccelLimit chừa 200 PWM cho lái):
//   - 5 ô đầu (900 mm): tăng tốc kín vòng theo PID MODE 2 tới đích MAX_PERF_TARGET_MMS (4000 mm/s = 4 m/s, giữ hướng MPU6500).
//   - 3 ô tiếp theo (540 mm, tiếp tục phanh tới khi dừng hẳn): phanh kín vòng về 0 m/s theo PID MODE 2 (giữ hướng MPU6500).
// Ghi toàn bộ dữ liệu mỗi 2 ms (500 Hz) vào RAM (vùng đệm chung hw_tests.c) rồi gửi toàn bộ CSV + tóm tắt qua USART.
// Lưu ý: cần sàn trống tối thiểu ~2.0–2.2 m (900 mm tăng tốc + 540 mm giảm tốc + dự phòng).
#define MAX_PERF_ACCEL_CELLS       5U
#define MAX_PERF_BRAKE_CELLS       3U
#define MAX_PERF_ACCEL_DIST_MM     ((float)MAX_PERF_ACCEL_CELLS * CURVE_CELL_MM)   // 900.0 mm
#define MAX_PERF_BRAKE_DIST_MM     ((float)MAX_PERF_BRAKE_CELLS * CURVE_CELL_MM)   // 540.0 mm
#define MAX_PERF_TARGET_MMS        4000.0f                                         // Đích tốc độ pha tăng tốc: 4.0 m/s
#define MAX_PERF_SAFETY_DIST_MM    2200.0f                                         // Ngắt an toàn nếu vượt quá 2.2 m
void Max_Accel_Brake_Test(void);

// BÀI TEST DÒ TOÀN BỘ TẤT CẢ CÁC Ô TRONG MAP LẶP LIÊN TỤC (03/12/2026; 07/12/2026: đồng bộ MODE 1 mới):
// Đặt xe ở tâm ô bất kỳ trong map, gọi Maze_FullExplore_Loop_Test(speed_mms) (<= 0 dùng mặc định 800 mm/s như MODE 1).
// Đồng bộ thông số MODE 1: MPROF_SEARCH (thẳng đã biết 800 mm/s, khóa vào/thoát cua 400 mm/s, áp tường sau mỗi 15 lần rẽ 90 độ
// liên tiếp chưa áp tường, Post-Edge, Wall-Frame, Wall-Avoid, gỡ lỗi quên 5 ô gần nhất).
// 11/12/2026 (người dùng): tắt áp tường định kỳ (FE_ALIGN_EVERY_TURNS = MAZE_ALIGN_EVERY_TURNS = 0), chỉ áp tường ở ngõ cụt.
// Khi đã đi hết 100% các ô liên thông trong map: dừng ở tâm ô cuối, kêu 2 bíp, quay đầu 180 độ (+ Back_Align nếu có tường),
// đặt lại vị trí + hướng hiện tại làm gốc mới và tiếp tục dò vòng mới liên tục. Gửi 'q' qua USART để dừng an toàn.
#define MAZE_EXPLORE_DEFAULT_MMS   800.0f
void Maze_FullExplore_Loop_Test(float speed_mms);
#define STRAIGHT_TEST_PREP_MS      5000   // Chuẩn bị trước mỗi lần chạy (ms)
#define STRAIGHT_TEST_READY_MAX_MS 20000  // Chờ hết khóa nhấc tối đa (ms), quá thì bỏ lần đó (3 tiếng bíp ngắn)
#define STRAIGHT_TEST_BEEP_MS      300    // Còi lúc bắt đầu / hết mỗi lần chạy
#define ST_DONE_BEEP_MS            1500   // Xong CẢ bài (mọi bài test ghi RAM): 1 tiếng dài, rồi chờ USB
#define ST_BAD_ROT_DEG             2.5f   // Bảng Curve_Test / Gyro_Wall_Test: thân xoay quá chừng này khi ép = căn nghi lỗi, loại
#define STRAIGHT_TEST_RETURN       1      // 1: chạy xong tự lùi về vạch xuất phát, 0: người đặt lại
#define STRAIGHT_TEST_RETURN_MMS   400.0f // Tốc độ lùi về
#define STRAIGHT_TEST_WALL_CENTER  0      // 0: tắt cân giữa ô theo IR bên trong lúc test (sàn trống), 1: giữ như mê cung
#define STRAIGHT_TEST_MAX_RUNS     8
#define STRAIGHT_LOG_DECIM         3      // Ghi 1 mẫu / 3 chu kỳ 2 ms = 6 ms; 18 byte/mẫu trong bộ đệm 36KB (2000 mẫu)
#define STRAIGHT_IMU_DIV           32     // Gia tốc kế ghi (thô - mốc) / 32 = 7.8 mg (+-8g: 4096 LSB/g), kẹp +-1 g
#define STRAIGHT_PRE_MS            100    // Ghi đứng yên trước khi chạy (mốc gia tốc kế cho script)
#define STRAIGHT_POST_MS           300    // Ghi tiếp sau khi dừng
#define STRAIGHT_SPEED_WIN         5      // Vận tốc trong tóm tắt: hiệu quãng đường +-5 mẫu (60 ms)
#define ST_MAX_RUNS                24     // Số lần chạy tối đa của 1 lần test (Straight_Test + Curve_Test dùng chung)
// ĐO ĐỘ BÁM + ĐỘ CHÍNH XÁC CUA CONG (Curve_Test, 30/11/2026). Ghi RAM, in USB như Straight_Test (bài 7, 8 của
// tools/motor_char_report.py). Trên SÀN TRỐNG (~1 x 1 m với cells = 2).
//   Phần A, độ bám (grip_runs mức): quay tại chỗ trái + phải CURVE_TEST_SPIN_DPS (đo vị trí gia tốc kế so với tâm trục),
//   rồi vòng tròn đều bán kính CURVE_TEST_GRIP_R_MM, gia tốc ngang CURVE_TEST_GRIP_A0 + k x CURVE_TEST_GRIP_DA: so gia tốc
//   kế (đã trừ phần do vị trí chip) với v x gyro. Tụt dưới 0.85 = trượt ngang -> giới hạn bám, gợi ý CURVE_A_LAT_MAX_MMS2.
//   Phần B, cua cong - độ chính xác (30/11/2026, người dùng): ĐUÔI XE ÁP TƯỜNG làm mốc. 2 tiếng bíp, che mắt IR trái.
//   Mỗi chiều (dir 0: trái rồi phải, 1: chỉ trái, -1: chỉ phải): tiến CURVE_TEST_SQ_PRE_MM rồi lùi chạm tường
//   (Back_Align: vuông góc, gyro chuẩn, đúng tâm ô A), rồi curve_runs LẦN, mỗi lần: chạy liên tục CURVE_TEST_SQ_LAPS vòng
//   hình vuông cạnh cells x 180 mm (góc ở tâm ô, A là 1 góc, tường sau = tường ngoài của ô góc A như trong mê cung) bằng
//   cua nối Move_Straight_ChainTurn (4 cua / vòng, không dừng) -> dừng ở P trên cạnh đầu, lùi về A -> đọc "xe tưởng"
//   (odometry, gyro, IR) -> lùi chạm tường đo sai số THẬT (gyro sai bao nhiêu độ, vị trí dọc sai bao nhiêu mm) rồi sửa
//   = mốc của lần sau -> đọc lại. Một lần hỏng (xe không còn ở tường): 3 tiếng bíp, thôi chiều đó. Trái và phải lệch gyro
//   ngược dấu nếu sai do độ nhạy -> bảng gợi ý YAW_SCALE. Cần ~3 x 3 ô trống (cells = 2) mỗi bên trước một tường phẳng.
//   Ví dụ: Curve_Test(0, 2, 0, 5) = chỉ phần cua, mỗi chiều 5 lần x 1 vòng
void Curve_Test(int8_t dir, uint8_t cells, uint8_t grip_runs, uint8_t curve_runs);
void Curve_Test_Poll(void);               // = Straight_Test_Poll
// Hệ số tốc độ cua: bánh ngoài x k, mọi giới hạn gia tốc của bảng vận tốc cua x k^2 -> cùng đường đi, nhanh gấp k.
// 1 = theo CURVE_*. Chỉ gọi lúc không cua (luồng chính). Ảnh hưởng cả cua nối của mê cung tới khi đặt lại 1
void Curve_SetSpeedScale(float k);
#define CURVE_TEST_GRIP_R_MM       90.0f    // Bán kính vòng tròn (tâm xe, mm): bánh trong 0.58 v, ngoài 1.42 v
#define CURVE_TEST_GRIP_A0_MMS2    1500.0f  // Gia tốc ngang mức đầu (mm/s^2): v = sqrt(a R)
#define CURVE_TEST_GRIP_DA_MMS2    1000.0f  // Tăng mỗi mức (6 mức: 1500 .. 6500 = 0.15 .. 0.66 g, v 367 .. 765 mm/s)
#define CURVE_TEST_GRIP_MAX_MS     3000     // Phần đều tối đa (ms): dừng khi gyro quay đủ 360 độ
#define CURVE_TEST_RAMP_MMS2       1000.0f  // Tăng / giảm tốc dọc vòng tròn (luồng chính, giữ đúng bán kính)
#define CURVE_TEST_SPIN_DPS        400.0f   // Quay tại chỗ hiệu chỉnh vị trí gia tốc kế (độ/s)
#define CURVE_TEST_SQ_K            1.0f     // Hệ số tốc độ cua của phần B (Curve_SetSpeedScale)
#define CURVE_TEST_SQ_PRE_MM       30.0f    // Phần B: đuôi áp tường -> tiến chừng này rồi lùi chạm tường làm mốc
#define CURVE_TEST_SQ_DECIM        20       // Phần B ghi thưa (40 ms)
#define CURVE_TEST_SQ_LAPS         1        // Phần B: số vòng mỗi lần (rồi về A, lùi chạm tường đo + căn lại). Sai số dồn
                                            // nhiều vòng (YAW_SCALE chưa hiệu chỉnh: 1% = 18 độ sau 20 cua) làm xe không
                                            // về được trước tường. Hiệu chỉnh YAW_SCALE xong mới tăng
#define CURVE_TEST_SIDE_CHECK      0        // Phần B: 0 = không kiểm tường phía rẽ (sàn trống, mắt bên đọc vật xa / phản xạ
                                            // gần hơn WALL_SIDE_PRESENT_MM là hủy cua, xe chỉ chạy 1 cạnh rồi dừng)
#define CURVE_TEST_VMAX_PER_K      400.0f   // Trần tiếp cận / ra = hệ số x số này (mm/s)
#define CURVE_TEST_WAIT_MS         60000    // Chờ che mắt IR trái trước mỗi chiều tối đa (ms), hết thì tự chạy
#define CURVE_TEST_MAX_LEVELS      6
#define CURVE_TEST_GRIP_DECIM      6        // Quay tròn ghi thưa hơn (12 ms): cả bài vừa 4650 mẫu (2 bộ đệm)
// TỰ HIỆU CHỈNH ĐỘ NHẠY GYRO: đặt xe cách tường 3-10cm, mũi hướng vào tường (hoặc trong 1 ô mê cung).
// Gửi 1 ký tự qua UART -> xe quay trái `turns` vòng (2..10), tìm đỉnh IR mỗi vòng, tính YAW_SCALE + TRACK_WIDTH
// hiệu dụng, ÁP DỤNG NGAY rồi tự quay về hướng ban đầu. In báo cáo qua UART (HC-05)
void Gyro_Spin_Calibrate(uint8_t turns);

#endif /* PID_H */
