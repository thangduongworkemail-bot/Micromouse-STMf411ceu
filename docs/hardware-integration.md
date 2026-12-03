# Phần cứng và tham số hiệu chỉnh

Tài liệu tổng hợp thông số phần cứng mà code đang giả định, các bảng quy đổi cảm biến và toàn bộ hằng số hiệu chỉnh
quan trọng (giá trị theo `#define` hiện tại). Cấu hình ngoại vi / chân / DMA / NVIC xem
[architecture.md](architecture.md) mục 5.

## 1. Hình học xe

Theo comment trong [pid.h](../Core/Inc/pid.h) (số đo của người dùng ngày 10/10/2026):

- Hai bánh chủ động; mép trong cách nhau 72 mm, mép ngoài 80 mm → `TRACK_WIDTH_MM` = 76 mm (khoảng cách tâm 2 bánh).
- Xe dài 100 mm; trục bánh cách **một đầu** xe 30 mm (hằng số `BACK_AXLE_TO_TAIL_MM` = `30,0f` trong `pid.h` giả định đó là khoảng cách từ trục bánh tới đuôi xe dùng cho `Back_Align`, **vẫn chưa đo lại trực tiếp bằng thước**). Điểm xa trục nhất cách 70 mm theo chiều dọc.
- Nếu thân rộng 80 mm tới tận đầu xe (`ROBOT_HALF_W_MM` = 40 mm trong `pid.h`), quay tại chỗ quét bán kính √(70² + 40²) ≈ 80,6 mm. Ô mê cung 180 mm, tường 12 mm → nửa lối đi 84 mm → chỉ còn dư khoảng 3,4 mm khi xe ở đúng tâm ô. Xe lệch tâm vài mm là góc thân có thể quệt tường khi quay tại chỗ.
- `TRACK_WIDTH_MM` chỉ ảnh hưởng tốc độ quay / độ mạnh sửa hướng (tách vận tốc 2 bánh); góc cuối cùng do gyro quyết định.

## 2. Truyền động

### 2.1 Cầu H và PWM

Cả hai chân IN của mỗi động cơ là PWM trên cùng một timer (20 kHz, ARR 2999 = `PWM_ARR`, `PWM_PERIOD` = 3000).
Duty bị kẹp ở `PWM_MAX` = `PWM_PERIOD` × `MOTOR_RATED_V` / `MOTOR_SUPPLY_V` = 3000 × 6 / 8,3 = 2168 (từ 29/11/2026,
động cơ mới 6 V; trước đó 2999), để điện áp trung bình trên động cơ không vượt 6 V. `MOTOR_SUPPLY_V` = 8,3 V là điện
áp pin 2S lúc đầy (người dùng cung cấp); không có ADC đo pin nên pin vơi thì động cơ nhận dưới 6 V.
`Motor_Write` dùng kiểu chạy / phanh (slow decay):

| Duty | Chân giữ 100 % | Chân băm | Trạng thái (IN1, IN2) trong chu kỳ |
| :--- | :--- | :--- | :--- |
| > 0 | IN2 (CCR = 3000) | IN1 (CCR = 3000 − duty) | (0,1) chạy tới trong duty / 3000 chu kỳ, còn lại (1,1) phanh |
| < 0 | IN1 | IN2 (CCR = 3000 + duty) | (1,0) chạy lùi / (1,1) phanh |
| 0 | cả hai | — | (1,1) phanh |

| Động cơ | IN1 | IN2 |
| :--- | :--- | :--- |
| Trái | PB0 = TIM1 CH2N (`TIM1->CCR2`) | PB1 = TIM1 CH3N (`TIM1->CCR3`) |
| Phải | PA3 = TIM5 CH4 (`TIM5->CCR4`) | PA2 = TIM5 CH3 (`TIM5->CCR3`) |

- `MOTOR_L_SIGN` / `MOTOR_R_SIGN` = 1: duty dương là chạy tới. `ENC_L_SIGN` / `ENC_R_SIGN` = 1. Duty dương phải cho
  vận tốc đo dương, nếu không vòng PID sẽ chạy loạn.
- Bảo vệ: `Motor_PinsConfigured()` kiểm tra PB0 / PA3 đã ở chế độ PWM; nếu chưa (`motor_hw_ok` = 0) thì luôn ghi 0 cả 2
  kênh (thả trôi) và từ chối chạy (`FAULT_HW_MOTOR`), vì khi IN1 còn là GPIO mức 0 mà IN2 lên 100 % thì xe sẽ chạy tới hết tốc.
  Ngoài ra trong HSM (`APP_MAZE = 1`), biến `motor_output_enable` (gắn với cờ `FEAT_MOTOR_OUTPUT`) cho phép ép `Motor_SetPWM`
  ghi 0 thả trôi mọi CCR mà vẫn chạy đủ vòng HSM để đẩy tay thử map / cảm biến.

### 2.2 Encoder và quãng đường

| Thông số | Giá trị | Nguồn |
| :--- | :--- | :--- |
| `ENCODER_CPR` | **140** số đếm / vòng bánh (đổi sang `TIM_ENCODERMODE_TI12` ngày 01/12/2026; trước là 70 ở `TI1`; cũ 700). Lần chạy `09:59` ngày 01/12/2026 (`char_20261201_095921.txt`) xác nhận số đếm tăng gấp đôi | `pid.h` |
| Chế độ đếm | **`TIM_ENCODERMODE_TI12`**, ARR 65535 (TIM2 32 bit nhưng đếm như 16 bit) | `MX_TIM2_Init`, `MX_TIM3_Init` |
| Bộ lọc ngõ vào | TIM2: `IC1Filter` = **5**, `IC2Filter` = **5**; TIM3: `IC1Filter` = **5**, `IC2Filter` = **0** (trước 01/12 là `IC1Filter` 15, `IC2Filter` 0) | `MX_TIM2_Init`, `MX_TIM3_Init` |
| `WHEEL_DIAMETER_L` / `_R` | 29,24 / 29,03 mm (đường kính hiệu dụng, bánh 30 mm bị nén) | `pid.h`, đo 09/10/2026 |
| `MM_PER_COUNT_L` / `_R` | π × D / 140 ≈ **0,656 / 0,651 mm** (trước là 1,312 / 1,303 mm với 70 đếm/vòng) | tính từ trên |
| 1 xung trong 2 ms | ≈ **326–328 mm/s** (cửa sổ 20 ms: **1 đếm ≈ 32,8 mm/s**; 700 xung / vòng: ≈ 66 mm/s ở 2 ms) | tính từ trên |
| Vận tốc đo (`speed_*_mms`) | Quãng đường `SPEED_WIN_TICKS` = 10 chu kỳ (20 ms, 1 đếm ≈ **32,8 mm/s**) / thời gian, lọc `SPEED_LPF_ALPHA` 0,3 (giảm nhiễu lượng tử còn 1/2 so với `TI1`; xem [motor-characterization.md](motor-characterization.md)) | `pid.h`, `Motor_Sensors_Update` |

Cách chỉnh (comment `pid.h`): đi thiếu / thừa → nhân cả 2 đường kính với (quãng thật / quãng xe báo); gyro giữ thẳng mà
một bánh đi nhiều hơn x % → trái × (1 + x/200), phải × (1 − x/200). `Straight_Test` in sẵn công thức.

### 2.3 PID vận tốc

| Bánh | Ks | `Ks_rev` | Kf | Ka | Kp | Ki | Kd |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Trái (`pid_speed_left`) | 384 | **600** | 0,607 | **0,349** | **6,07** | **7,40** | 0 |
| Phải (`pid_speed_right`) | 292 | **0** (= `Ks`) | 0,554 | **0,244** | **5,54** | **8,79** | 0 |

- FF = `(sp > 0 ? Ks : -Ks_rev_eff)` + `Kf × ref` + `Ka × d(ref)/dt` + `ff_extra` (`Ks_rev_eff = (Ks_rev > 0) ? Ks_rev : Ks`); giới hạn ra ±`PWM_MAX` (2168); tích phân chống bão hòa có điều kiện.
- **Bộ PID sàn 01/12/2026 (`ENCODER_CPR = 140` ở `TI12`):**
  - Thêm trường `Ks_rev` trong `PID_TypeDef`: bánh trái hay kẹt nhẹ chiều lùi (lần đo 01/12: ~530–660 PWM) nên đặt `Ks_rev = 600`; bánh phải `0` (dùng chung `Ks = 292`).
  - Độ phân giải 140 đếm/vòng cho phép tăng độ lợi vòng kín lên **`Kp = 10 × Kf`**, `Ki = Kp / tau_sàn` (~820 / 630 ms từ lần đo 4), `Ka = 0,7 × Kf × tau_sàn` (phương án dự phòng ghi chú trong `pid.c`: `Kp = 6 × Kf` = `3,64 / 3,32`, `Ki = 4,44 / 5,27`, `Ka = 0,423 / 0,297`).
  - **Cảnh báo kiểm tra mô phỏng (`charsim`):** bộ `10·Kf` được dự đoán ổn định trên sàn (dự trữ pha PM **69–80°**, dự trữ biên GM **15–24 dB**), nhưng **trên giá kê sát ngưỡng mất ổn định (PM 0–8°, GM 0,1–1,3 dB, vọt lố 53–82 %)**. **Không chạy bài 5 (`CHAR_TEST_PID`) trên giá kê** khi đang dùng bộ số này; hiện cũng chưa chạy kiểm thực tế trên sàn.
- **Bộ sàn ngày 30/11/2026 (đã kiểm trên sàn ở `Curve_Test` / `Gyro_Wall_Test`, `TI1` 70 đếm/vòng):** trái `384 / 0,607 / 0,423 / 3,64 / 4,44`, phải `292 / 0,554 / 0,297 / 3,32 / 5,27`, bổ sung **FF phần quay thân xe (`ROT_*`)**:
  - Trên sàn tau ~820 / 630 ms (giá kê 57 / 66 ms) và Ks ~384 / 292 (giá kê 178 / 88), khớp từ 1 bước PWM chưa ổn định
    nên có thể sai ±30 %.
  - Kf như giá kê; Ka = 0,85 × Kf × tau sàn, Kp = 6 × Kf, Ki = Kp / tau sàn.
  - **Kết quả chạy thử trên sàn (30/11/2026):** đã dùng bộ này chạy `Gyro_Wall_Test` (`tools/logs/char_20261130_142451.txt`)
    và `Curve_Test`: lượt đầu chưa có `ROT_*` (`143915`) bị hụt quay cuối cung với sai số hướng cực đại `10,37–15,34°` (1 lượt
    bên phải bị hủy); sau khi thêm `ROT_KA_FACTOR = 0,3` và `ROT_FRICTION_PWM = 650` (`150103`), xe hoàn thành **10/10** vòng vuông
    và sai số hướng cực đại trong cung giảm xuống **`3,66–5,54°`**. Vẫn **không dùng** bộ này cho bài 5 trên giá kê.
  - Số liệu và lịch sử mô phỏng: [motor-data/README.md](motor-data/README.md).
- Bộ **giá kê** trước đó (29–30/11/2026, lần 2 + 3): trái 220 / 0,597 / 0,0340 / 1,79 / 10,5, phải 91 / 0,554 / 0,0366 / 1,66 / 8,4
  (Ka = Kf × tau, Kp = 3 × Kf, Ki = Kf / tau). Trên sàn bộ này cho RMS 100 mm/s.
- Bộ của **động cơ cũ** (700 xung / vòng, tới 10/2026): Ks 80 / 85, Kf 4,98 / 5,12, Ka 0,174 / 0,176, Kp 5, Ki 150.
  Theo comment `pid.c`, bộ cũ lấy như sau: Ks, Kf lấy từ PWM xác lập đo bằng `PID_Test` (trái ~832 @ 155, ~1058 @ 200, ~1523 @ 297 mm/s;
  phải ~852 / ~1070 / ~1555), rồi Kf, Ka nhân 30 / D theo đường kính hiệu dụng; hằng số thời gian động cơ ~35 ms → Ka ≈
  Kf × 0,035; bánh đứng yên cần ~450–500 PWM mới quay (ma sát tĩnh).
- `Ramp_Limit()` & tách ramp: ở `MOTION_STRAIGHT` / `MOTION_CURVE` ramp vận tốc đặt lấy theo hồ sơ `MP->ramp_mms2` (**2000 / 3750 / 4375 mm/s²**, tức 4 / 7,5 / 8,75 mm/s mỗi 2 ms cho `BASE / SEARCH / RUN`), các chế độ khác giữ `MAX_ACCEL_MMS2` = 2000 (4 mm/s mỗi 2 ms). Tách 2 thành phần: chung (tâm xe) khi tăng tốc còn bị giới hạn bởi `Ramp_AccelLimit()` để PWM thật + Ka × a ≤ `PWM_MAX` − 200; lệch (lái) tối đa `Ramp_Limit() × 0,002` bình thường hoặc 12 mm/s (`AVOID_DIFF_ACCEL_MMS2 = 6000 mm/s²`) khi `Wall_Avoid` đang né.

## 3. Cảm biến IR

| Kênh | Chân | `adc_value[]` | Vai trò |
| :--- | :--- | :---: | :--- |
| Trước-trái (FL) | PA4, ADC1 IN4 | 0 | Tường trước, căn vuông góc; quy về thang IRFR bằng bảng |
| Trái (L) | PA5, IN5 | 1 | Vách trái, cân giữa ô, `Wall_Avoid`; **nút ảo** (số thô); quy về thang IRR bằng bảng |
| Phải (R) | PA6, IN6 | 2 | Vách phải (thang chuẩn bên), cân giữa ô, `Wall_Avoid` |
| Trước-phải (FR) | PA7, IN7 | 3 | Tường trước (thang chuẩn trước) |

- LED phát: PA8, PA9, PA10 bật liên tục sau khởi động (`ADC_IR_EmittersOn`); không có băm xung LED. LED phát thứ 4:
  chưa xác minh được (code không điều khiển).
- **Hình học 2 mắt bên (cập nhật 30/11/2026, `SIDE_EYE_*` trong `pid.h`)**: đặt cách trục bánh **`SIDE_EYE_FWD_MM = 70 mm`**
  về trước, cách đường tâm xe **`SIDE_EYE_LAT_MM = 25 mm`**, hướng **`SIDE_EYE_ANGLE_DEG = 20°`** về trước so với phương
  ngang (`SIDE_EYE_TAN = 0,36397`). Khi xe ở giữa ô (vách cách tâm 84 mm), tia nhìn chạm vách bên ở **`SIDE_EYE_LOOK_MM` =
  70 + (84 − 25) × 0,36397 ≈ `91,5 mm`** trước trục (`MAZE_SENSE_BEFORE_MM` = `CURVE_SENSE_BEFORE_MM` = `91,5 mm`; đường tia
  59 / cos 20° ≈ `62,8 mm`). Nhờ gần ngang nên lệch ngang 10 mm chỉ làm điểm nhìn trôi ~3,6 mm.
- **Lưu ý phản xạ nền & đổi sang mm (01/12/2026):** trước đây (30/11) trên sàn trống mắt trái đọc `107–139`, mắt phải đọc `217–232` (> `WALL_SIDE_PRESENT_IR` 130 cũ). Sau khi đổi cả 4 mắt LED ngày 01/12/2026, không có vách bên đọc IRL ~`138` / IRR ~`340–800` (ứng với ~120–200 mm theo bảng, ngoài khoảng tường 80 mm); điều khiển bên đã chuyển sang **mm** (`WALL_SIDE_PRESENT_MM` = 80 mm), còn `Curve_Test` vẫn đặt `CURVE_TEST_SIDE_CHECK = 0` trên sàn trống.

### 3.1 Bảng quy đổi mắt trước-trái → thang IRFR (`IR_FL_ToRef`, 17 điểm, cập nhật 01/12/2026)

| Thô IRFL | 669 | 738 | 796 | 875 | 998 | 1149 | 1291 | 1492 | 1677 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| IRFR tương đương | 524 | 572 | 618 | 677 | 759 | 866 | 944 | 1081 | 1214 |

| Thô IRFL | 1934 | 2126 | 2363 | 2714 | 3100 | 3543 | 3836 | 3867 | — |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| IRFR tương đương | 1389 | 1540 | 1711 | 1946 | 2214 | 2500 | 3098 | 3621 | — |

- Dưới 669: tỉ lệ thẳng (`raw × 524 / 669`). Thô ≥ `IR_FL_SAT` (**3840**) bị kẹp → kết quả tối đa ~3130.
- Theo comment `adc.h` / `adc.c` (19 lần đặt yên vuông góc với LED mới 01/12/2026): tỷ số FR/FL ~0,72 (trước ~0,4); IRFL tuyến tính tới IRFR ~2500 (thô ~3543), chỉ vào "gối" ở thô ~3836 (3098) — vùng căn tường `WALL_TARGET_IR` (3000) không còn bị IRFL bão hòa sớm như LED cũ.

### 3.2 Bảng 2 mắt bên: quy đổi mm (`IR_L_MM` / `IR_R_MM`) và IRL → IRR (`IR_L_ToRef`, 19 điểm, cập nhật 01/12/2026)

Đo với tường song song cách **mép thân xe** 10–100 mm (bước 5 mm). Cùng một bảng `ir_side_l` / `ir_side_r` / `ir_side_mm` dùng cho cả `IR_L_MM()` / `IR_R_MM()` lẫn `IR_L_ToRef()` (`Lq` trong `print_LED`):

| Mép thân – tường (mm) | 100 | 95 | 90 | 85 | 80 | 75 | 70 | 65 | 60 | 55 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Thô IRL (`ir_side_l`) | 530 | 576 | 625 | 675 | 747 | 810 | 880 | 989 | 1100 | 1180 |
| Thô IRR (`ir_side_r`) | 1147 | 1240 | 1390 | 1430 | 1500 | 1614 | 1763 | 1892 | 2066 | 2215 |

| Mép thân – tường (mm) | 50 | 45 | 40 | 35 | 30 | 25 | 20 | 15 | 10 | — |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Thô IRL (`ir_side_l`) | 1300 | 1470 | 1670 | 1890 | 2170 | 2520 | 2950 | 3500 | 3850 | — |
| Thô IRR (`ir_side_r`) | 2454 | 2700 | 3071 | 3298 | 3705 | 3821 | 3861 | 3879 | 3895 | — |

- Quy đổi mm (`IR_L_MM` / `IR_R_MM`): trong đoạn 10–100 mm nội suy tuyến tính ngược; gần hơn `10 mm` trả `IR_SIDE_NEAR_MM` (`10,0f`); xa hơn `100 mm` (`raw <= ir[0]`) ngoại suy `100 × √(ir[0] / raw)` kẹp tối đa `IR_SIDE_FAR_MM` (`250,0f`). Mắt phải sáng hơn ~1,5–2,2 lần và bão hòa ~3700–3900 khi mép thân < ~30 mm; ở tâm ô (`44 mm`): IRL ~`1510`, IRR ~`2774`.
- Quy đổi thang IRR (`IR_L_ToRef`): dưới 530 tỉ lệ `raw × 1147 / 530`, trên 3850 kéo dài tối đa 4095.

### 3.2b Bảng mắt trước → khoảng cách mũi xe – tường (`IR_F_MM` / `IR_F_RawToMM`, 24 điểm, mới 01/12/2026)

Đo theo thang IRFR đối với khoảng cách từ **mũi xe** tới tường trước (25–150 mm; sai số dự kiến khi chạy 5–10 %):

| Mũi xe – tường (mm) | 150 | 140 | 135 | 130 | 125 | 120 | 115 | 110 | 105 | 100 | 95 | 90 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Thang IRFR (`ir_front_ir`) | 400 | 440 | 470 | 500 | 530 | 570 | 620 | 650 | 670 | 700 | 760 | 840 |

| Mũi xe – tường (mm) | 85 | 80 | 75 | 70 | 65 | 60 | 50 | 45 | 40 | 35 | 30 | 25 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Thang IRFR (`ir_front_ir`) | 900 | 970 | 1026 | 1160 | 1250 | 1417 | 1580 | 1759 | 1950 | 2420 | 3090 | 3620 |

- Gần hơn `25 mm` (`v >= 3620`) trả `IR_FRONT_NEAR_MM` (`25,0f`); xa hơn `150 mm` (`v <= 400`) ngoại suy `150 × (400 / v)^(1 / 1,38)` kẹp ở `IR_FRONT_FAR_MM` (`400,0f`). `IR_F_MM()` dùng `max(IR_FL_Filt(), IR_FR_Filt())` chủ yếu cho in cột `dF` trong `print_LED` và tính sẵn các ngưỡng tường trước; vòng điều khiển tường trước vẫn so trực tiếp ngưỡng IR.

### 3.3 Các ngưỡng IR đang dùng

| Hằng số | Giá trị | So với | Dùng ở |
| :--- | :---: | :--- | :--- |
| `WALL_SIDE_PRESENT_MM` (= `MAZE_SIDE_WALL_MM`) | 80 mm | `IR_L_MM` / `IR_R_MM` (mép thân → vách) | Có vách bên: cân giữa ô, né tường, bản đồ, kiểm tra phía rẽ của cua |
| `WALL_CENTER_L_IR` / `WALL_CENTER_R_IR` | 1510 / 2774 | IRL thô / IRR | Chỉ để đối chiếu `print_LED` ở tâm ô (điều khiển dùng mm, tâm ô = 44 mm) |
| `WALL_CENTER_FRONT_IR` | 1000 | max(FL, FR) | Thôi cân giữa ô (và ngắt `Wall_FrameUpdate`) khi tường trước gần (trước 600) |
| `WALL_SIDE_MM` | 5,0 mm | `IR_L_MM` / `IR_R_MM` | Tránh vách bên khi đi thẳng (`WALL_SIDE_DEG_PER_MM` 2,0 °/mm) |
| `WALL_SLOW_IR` / `WALL_TARGET_IR` / `WALL_STOP_IR` | **450 / 3000 / 3500** | max(FL, FR) | Bắt đầu giảm tốc (~13,8 cm mũi xe – tường, trước 1000) / dừng khẩn (~3,1 cm, trước 1700) / lùi khi giữ hướng (~2,6 cm, trước 2500). Tính từ bảng `ir_front_*` + mô phỏng 1 chiều `front_thr.py` (01/12/2026) |
| `WALL_PRESENT_IR` | 800 | min(FL, FR) | Có tường trước để căn (trước 600) |
| `MAZE_FRONT_FAR_IR` | 400 | (FL + FR) / 2 | Tường trước của ô k khi đọc lúc đang chạy (mũi cách ~105,5 mm, IR ~670; ô kế tiếp trống cách 285,5 mm, IR ~165; trước 120 rồi 500) |
| `MAZE_FRONT_NEAR_IR` | 700 | (FL + FR) / 2 | Tường trước khi đứng ở tâm ô (mũi cách 14–54 mm, IR ≥ ~1500; trước 400 rồi 600) |
| `UI_IR_PRESS_RAW` / `UI_IR_RELEASE_RAW` | 3300 / 2700 | `adc_value[1]` thô | Nút ảo (~1,4 cm nhấn / > ~2,2 cm nhả; trước 2000 / 1500 vì vách trái ô xuất phát đọc ~1510 / 2600) |
| `PICKUP_IR_*` | 300 / 170 / 130 / 110 | — | Nhánh IR phát hiện nhấc xe, đang tắt (`PICKUP_IR_ENABLE` = 0) |

Các khoảng cách mm của `IR_L_MM`, `IR_R_MM` và `IR_F_MM` được nội suy trực tiếp từ 2 bảng đo tĩnh ngày 01/12/2026 (chưa đo kiểm sai số khi xe chạy thật trong mê cung). Lý do chọn ngưỡng tường trước từ `pid.h` / `solving_maze.h`: với mũi = trục + 70 mm và tường = tâm ô + 84 mm (tâm ô cách tường 14 mm), bộ 450 / 3000 giúp phát hiện tường bất ngờ ở 800 mm/s còn cách 17–25 mm trong mô phỏng 1 chiều (bộ cũ 1000 / 1700 đâm tường) và giữ `Wall_SpeedLimit` ở điểm đọc trước cua ≥ 507 mm/s (> 480 mm/s vào cua `MPROF_SEARCH`).

## 4. IMU MPU6500

| Thông số | Giá trị | Ghi chú |
| :--- | :--- | :--- |
| Bus | I2C1 300 kHz, địa chỉ 0x68 (`MPU6500_ADDR` = 0xD0) | Đọc DMA 14 byte từ 0x3B mỗi 2 ms |
| `WHO_AM_I` chấp nhận | 0x70 (MPU6500), 0x71 (lõi MPU9250) | Lưu ở `mpu_whoami`, in trong `MPU6500_Test` |
| Gyro | ±2000 °/s (16,4 LSB / °/s), DLPF 41 Hz (`GYRO_DLPF_CFG` 3) | |
| Accel | ±8 g (`ACCEL_FS_CFG` 0x10, 4096 LSB / g), DLPF ~20 Hz (`ACCEL_DLPF_CFG` 4) | ±8 g để cú xóc không bị cắt trong chip (chip lắp úp, Z nằm yên ≈ −1,17 g) |
| Tốc độ mẫu | 500 Hz (`SMPLRT_DIV` 1) | Khớp chu kỳ TIM9 |
| `YAW_SIGN` | −1 | Gyro Z ngược quy ước trên xe này; `yaw_angle` tăng khi quay trái |
| `YAW_SCALE` | 1,0016 | Độ nhạy gyro (cập nhật 30/11/2026 từ `Gyro_Wall_Test` `tools/logs/char_20261130_142451.txt`: 15 lần sạch sau lọc nghiêng > 2,5°, trước đó là 1,0; `Curve_Test` `150103` gợi ý 1,00436 từ 2 lượt sạch bên phải, vẫn giữ 1,0016 để kiểm lại) |
| Hiệu chỉnh khởi động | 500 mẫu, bỏ 50 mẫu đầu, ≤ 5 lần, ≤ 3000 ms | std < 0,3 °/s, trôi nửa đầu / nửa sau < 0,1 °/s |

## 5. Các ngõ vào / ra khác

| Chức năng | Chân / ngoại vi | Ghi chú |
| :--- | :--- | :--- |
| Còi | PB8 | `BUZZER_ON` = mức 1 (giả định còi tích cực, kêu khi có điện) |
| LED IMU | PB14 | 1 khi `MPU6500_Setup()` trả `HAL_OK` |
| LED chạy | PB15 | `LED_RUN_ON` = mức 1: xe trên sàn, cho phép chạy; 0 khi bị khóa an toàn |
| Bluetooth HC-05 | USART1, PA15 TX / PB3 RX, 9600 8N1 | Polling, không DMA; 1 dòng ~100 ký tự mất ~104 ms |
| USB | OTG FS CDC, PA11 / PA12 | `CDC_Print` cho báo cáo test |
| PB12 | Input pull-up | Chưa xác minh được mục đích (không có code đọc) |

## 6. Bảng tham số hiệu chỉnh

### 6.1 Đi thẳng, giữ hướng, quay, FF quay & thông số test (`pid.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `MAX_SPEED_MMS` | 2000 mm/s | Giới hạn `Motor_SetSpeed`, quay, đứng giữ hướng; đi thẳng / cua không bị giới hạn bởi số này. 600 → 2000 ngày 30/11/2026: động cơ mới trên sàn tới ~2600 mm/s khi pin như lúc đo, ~2000 khi pin tụt 20 % (mô hình) |
| `STRAIGHT_VLIM_MIN_MMS` | 600 mm/s | Sàn của trần sức động cơ khi đi thẳng, ngưỡng của `Wall_SpeedLimit`, tốc độ tính giới hạn thời gian đoạn thẳng (trước đây dùng chung `MAX_SPEED_MMS`) |
| `MOVE_SPEED_MMS` | 250 mm/s | Tốc độ mặc định của `Rectangle_Test` / ví dụ |
| `MOVE_DECEL_MMS2` | 1000 mm/s² | Gia tốc hãm dùng tính đường hãm √ (hồ sơ `MPROF_BASE`: bản test, `Curve_Test`). Mê cung: `MP_SEARCH_DECEL_MMS2` 3000 / `MP_RUN_DECEL_MMS2` 3500, đoạn cuối khi dừng vẫn 1000 (`MP_STOP_TAIL_MMS` 200) |
| `MOVE_TOL_MM` / `MOVE_RETRY_MM` / `STRAIGHT_BRAKE_HOLD_MMS` | 2 mm / **10 mm** / **50 mm/s** | Sai số quãng đường chấp nhận; từ 01/12/2026 sửa rung `ST_STRAIGHT_BRAKE`: chốt tới đích chỉ sửa lại nếu trôi ≥ 10 mm, và dừng ngay ngừng giữ hướng khi ≤ 50 mm/s |
| `MP_STOP_TAIL_MMS` | **200 mm/s** | Mới 01/12/2026 (`Stop_Profile`): ngưỡng chuyển sang hãm nhẹ `MOVE_DECEL_MMS2` (~20 mm cuối trước khi dừng) |
| `MP_SEARCH_DECEL_MMS2` / `MP_SEARCH_RAMP_MMS2` / `MP_SEARCH_WHEEL_MAX_MMS` / `MP_SEARCH_A_LAT_MMS2` / `MP_SEARCH_A_WHEEL_MMS2` / `MP_SEARCH_EXIT_ACCEL_MMS2` | **3000 / 3750 / 1400 / 4000 / 3000 / 3000** | Mới 01/12/2026 (`MPROF_SEARCH` — dò map & quay về): cua vào 480 / giữa 396 mm/s, cung 340 ms |
| `MP_RUN_DECEL_MMS2` / `MP_RUN_RAMP_MMS2` / `MP_RUN_WHEEL_MAX_MMS` / `MP_RUN_A_LAT_MMS2` / `MP_RUN_A_WHEEL_MMS2` / `MP_RUN_EXIT_ACCEL_MMS2` | **3500 / 4375 / 1600 / 4500 / 3500 / 3500** | Mới 01/12/2026 (`MPROF_RUN` — chạy nhanh tới đích): cua vào 518 / giữa 428 mm/s, cung 315 ms |
| `STRAIGHT_PWM_HEADROOM` / `STRAIGHT_VLIM_RISE_MMS2` | 200 PWM / 300 mm/s² | Trần tốc độ theo sức động cơ (chừa PWM để lái) |
| `HEADING_KP` / `HEADING_KD` / `HEADING_D_TAU_S` | 20 / 0,5 / 0,02 s | PD giữ hướng (khâu D dùng tốc độ quay đã lọc) |
| `HEADING_MAX_DPS` | 90 °/s | Giới hạn tốc độ sửa hướng khi đi thẳng / cua |
| `ROT_KA_FACTOR` / `ROT_FRICTION_PWM` | 0,3 / 650 | Mới 30/11/2026: Ka phần quay = 0,3 × Ka thẳng; bù ma sát xoay thân 650 PWM/bánh |
| `ROT_FRICTION_LEVER_MM` / `ROT_FRICTION_V0_MMS` | 50 mm / 30 mm/s | Cánh tay đòn trượt và tốc độ mượt quanh 0 cho FF quay (`ff_extra`) |
| `HOLD_START_DEG` / `HOLD_TOL_DEG` / `HOLD_MIN_DPS` / `HOLD_MAX_DPS` | 2° / 0,7° / 40 / 180 °/s | Đứng giữ hướng (cần PWM thắng ma sát đứng `Ks + ~650`) |
| `TURN_SPEED_DPS` / `TURN_DECEL_DPS2` / `TURN_TOL_DEG` | 300 °/s / 1500 °/s² / 1° | Quay tại chỗ |
| `MOTION_STOP_MMS` / `MOTION_SETTLE_MS` | 10 mm/s / 60 ms | Điều kiện "đã đứng yên" để kết thúc lệnh |
| `MOTION_ABORT_DEG` | 30° | Quay tại chỗ vượt góc đích / cua lệch quá mức này → hủy (`MRES_ABORT`). Không áp dụng cho đi thẳng (25/10/2026) |
| `MOTION_TIMEOUT_MS` | 5000 ms | Cộng 2 × thời gian chạy hết đoạn |
| `ST_DONE_BEEP_MS` / `ST_BAD_ROT_DEG` / `ST_MAX_RUNS` | 1500 ms / 2,5° / 24 | Mới 30/11/2026: còi báo xong test USB, ngưỡng loại lượt ép tường bị vặn, số lần chạy tối đa của test RAM |

### 6.2 Tường, mắt bên 20°, né tường, căn trước & căn sau (`pid.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `WALL_APPROACH_MMS` | 80 mm/s | Vận tốc khi tới `WALL_TARGET_IR` |
| `WALL_STOP_LEAD_S` / `WALL_RATE_TAU_S` | 0,04 s / 0,01 s | Dừng sớm theo tốc độ tăng IR |
| `WALL_SIDE_MM` / `WALL_SIDE_DEG_PER_MM` / `WALL_SIDE_MAX_DEG` | **5,0 mm / 2,0 °/mm / 10°** | Đổi sang mm 01/12/2026: tránh vách bên khi gần hơn 5 mm (thay `WALL_SIDE_IR` 1200 / 0,1 °/IR) |
| `WALL_CENTER_KP` / `WALL_CENTER_MAX_DEG` / `WALL_CENTER_TAU_S` / `WALL_CENTER_FULL_MMS` | 60 / 5° / 0,02 s / 150 mm/s | Cân giữa ô (`Wall_CenterOffset`, tính theo `(44 - d) / 59` từ 01/12/2026) |
| `WALL_FRAME_PRESENT_MM` / `WIN_MM` / `MIN_N` / `RES_MM` / `MAX_DEG` / `GAIN` / `MIN_MMS` | **70 / 150 mm / 30 / 2,0 mm / 4,0° / 0,5 / 100 mm/s** | Mới 01/12/2026 (`Wall_FrameUpdate`): sửa hệ hướng `yaw_angle` theo hồi quy vách bên khi đi thẳng |
| `SIDE_EYE_FWD_MM` / `SIDE_EYE_LAT_MM` / `SIDE_EYE_ANGLE_DEG` / `SIDE_EYE_LOOK_MM` | 70 mm / 25 mm / 20° / 91,5 mm | Mới 30/11/2026: vị trí và góc nghiêng 2 mắt bên (`SIDE_EYE_TAN = 0,36397`) → tầm nhìn trước trục `91,5 mm` |
| `AVOID_ENABLE` / `ROBOT_HALF_W_MM` / `SIDE_EYE_WALL_MM` / `SIDE_WALL_EDGE_MM` / `AVOID_GAP_MM` / `AVOID_LOOK_S` | 1 / 40 mm / 59 mm / 44 mm / 15 mm / 0,12 s | `Wall_Avoid`: tâm ô mép thân → vách 44 mm, ngưỡng khe dự đoán ở mũi xe 15 mm |
| `AVOID_KP_DPS_PER_MM` / `AVOID_MAX_DPS` / `AVOID_MIN_MMS` / `AVOID_SETTLE_MS` / `AVOID_RATE_HOLD_MS` / `AVOID_RATE_TAU_S` / `AVOID_DIFF_ACCEL_MMS2` | 15 / 300 °/s / 100 mm/s / 40 ms / **20 ms** / 0,02 s / 6000 mm/s² | Lái né tức thời ngoài `HEADING_MAX_DPS`; thêm `AVOID_RATE_HOLD_MS` (01/12) không lọc tốc độ đổi khe khi vách mới hiện |
| `WALL_R_OFFSET` | 0 | r khi xe vuông góc thật (bù sai số bảng FL) |
| `WALL_DIST_TOL_IR` / `WALL_DIST_START_IR` | **120 / 350** | Cập nhật 01/12/2026 (~1 mm / ~3 mm với LED mới, trước 25 / 60): lùi / tiến về `WALL_TARGET_IR` trước khi căn |
| `WALL_CREEP_MMS` / `WALL_APPROACH_MAX_MM` | 30 mm/s / 200 mm | Tiến / lùi chậm khi chỉnh khoảng cách |
| `WALL_SETTLE_MS` / `WALL_MEAS_N` | 100 ms / 25 mẫu | Đứng yên rồi đo |
| `WALL_PROBE_DEG` / `WALL_MIN_GAIN` | 4° / 0,002 | Quay thử đo độ nhạy g; g nhỏ hơn → không căn |
| `WALL_ALIGN_TOL_DEG` / `WALL_ALIGN_ACCEPT_DEG` | 0,5° / 1° | Điều kiện xong |
| `WALL_TURN_TOL_DEG` / `WALL_TURN_COAST_S` / `WALL_TURN_TIMEOUT_MS` | 0,3° / 0,03 s / 1500 ms | Quay chỉnh |
| `WALL_ALIGN_MAX_DEG` / `WALL_ALIGN_ITERS` | 20° / 5 | Giới hạn quay |
| `WALL_REALIGN_DEG` | 2° | Đã căn mà lệch hơn → căn lại |
| `WALL_ALIGN_MAX_MS` / `WALL_ALIGN_TIMEOUT_MS` | 2500 ms / 3000 ms | Giới hạn 1 lần căn (trong ngắt) / chờ ở luồng chính (`APP_MAZE=0`) |
| `WALL_REZERO_GYRO` | 1 | Căn xong thì đo lại offset Gz trước khi đặt hướng |
| `BACK_AXLE_TO_TAIL_MM` / `BACK_WALL_HALF_MM` / `BACK_FWD_MM` | 30 (chưa đo) / 6 / 54 mm | Mới 30/11/2026 (`Back_Align`): hình học lùi áp tường sau (84 − 30 = 54 mm về tâm ô) |
| `BACK_APPROACH_MMS` / `BACK_MAX_MM` / `BACK_STALL_MS` / `BACK_MIN_MOVE_MM` | 80 mm/s / 94 mm / 40 ms / 2 mm | Tốc độ lùi tìm tường sau, quãng tối đa, ngưỡng mất xung |
| `BACK_ARM_FRAC` / `BACK_ARM_MS` / `BACK_FALSE_MM` / `BACK_FALSE_MAX` | 0,75 / 400 ms / 4 mm / 3 | Sửa lỗi 30/11: điều kiện armed và lọc chạm giả |
| `BACK_PUSH_PWM0` / `BACK_PUSH_DUTY` / `BACK_PUSH_EXTRA` / `BACK_PUSH_EXTRA_MS` / `BACK_PUSH_PWM_MAX` / `BACK_PUSH_RATE` | 700 / 1400 / 400 / 400 ms / 1800 / 3000/s | Ép hở vòng tường sau (`EXTRA` chỉ cộng trong 400 ms đầu từ 30/11) |
| `BACK_PUSH_MIN_MS` / `BACK_PUSH_MAX_MS` / `BACK_STILL_MS` / `BACK_SQUARE_DPS` / `BACK_PIVOT_MAX_DEG` / `BACK_SETTLE_MS` / `BACK_MAX_ROT_DEG` / `BACK_SNAP_MIN_DEG` / `BACK_REZERO_GYRO` / `BACK_FWD_MMS` / `BACK_ALIGN_TIMEOUT_MS` | 1200 / 2500 / 150 ms / 3 °/s / 25° / 80 ms / 15° / **1,5°** / 1 / 200 mm/s / 8000 ms | Thêm `BACK_SNAP_MIN_DEG` 1,5° (01/12): lệch nhỏ hơn tin gyro thay vì ép lại hướng |

### 6.3 Cua cong (`pid.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `CURVE_ARC_LEN_MM` | 140 mm | Chiều dài cung → D = 81,8 mm, bán kính nhỏ nhất 44,6 mm |
| `CURVE_CELL_MM` | 180 mm | Kích thước ô cho `Smooth_Turn_Left_90` / `Right_90` |
| `CURVE_V_MAX_MMS` | 300 mm/s | Tốc độ tối đa tiếp cận / ra của cua đứng riêng |
| `CURVE_WHEEL_MAX_MMS` / `CURVE_A_LAT_MAX_MMS2` / `CURVE_A_WHEEL_MAX_MMS2` | 450 mm/s / 3000 mm/s² / 1500 mm/s² | Giới hạn cho hồ sơ `MPROF_BASE` (giữa cung 242,9, đầu/cuối 334,6 mm/s; `Curve_Test` 30/11 đã chạy ở đây). Mê cung dùng `MP_SEARCH_*` / `MP_RUN_*`. Chưa đo độ bám bánh (`grip_runs`) |
| `CURVE_LAT_KP_DEG_PER_MM` / `CURVE_LAT_MAX_DEG` | 0,5 °/mm / 5° | Sửa lệch ngang theo odometry trong cung |
| `CURVE_SENSE_BEFORE_MM` | `SIDE_EYE_LOOK_MM` (91,5 mm) | Mới 30/11/2026: điểm kiểm tra phía rẽ (> D 81,8 mm, còn ~9,7 mm tới đầu cung) |
| `CURVE_SETTLE_DEG` / `CURVE_SETTLE_MM` / `CURVE_EXIT_BLEND_MM` / `CURVE_EXIT_ACCEL_MMS2` | 2° / 3 mm / 60 mm / 1000 mm/s² | Pha ra của cua đứng riêng (mê cung dùng `MP_*_EXIT_ACCEL_MMS2` 3000 / 3500) |
| `CURVE_EDGE_POS_MM` / `CURVE_EDGE_MAX_CORR_MM` | 0 (tắt) / 30 mm | Sửa vị trí dọc theo mép vách bên (chưa hiệu chỉnh) |
| `CURVE_CHAIN_MIN_MM` / `CURVE_CHAIN_V_TOL_MMS` | 2 mm / 20 mm/s | Điều kiện nhận cua nối tiếp |
| `CURVE_TEST_SQ_DECIM` / `CURVE_TEST_SIDE_CHECK` | 20 (40 ms) / 0 | Mới 30/11/2026: log thưa ở `Curve_Test` phần B và tắt kiểm tường bên trên sàn trống |

### 6.4 Giải mê cung (`solving_maze.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `MAZE_SIZE` / `MAZE_CELL_MM` | 16 / 180 mm | Mê cung 16 × 16 |
| `MAZE_GOAL_LO` / `MAZE_GOAL_HI` | 7 / 8 | Đích = 4 ô (7..8, 7..8) |
| `MAZE_START_EAST_WALL` | 1 | Ô (0,0) có tường Đông |
| `MAZE_SEARCH_SPEED_MMS` / `MAZE_RUN_SPEED_MMS` / `MAZE_RETURN_SPEED_MMS` | 800 / 2000 / 800 mm/s | Tốc độ tối đa theo giai đoạn (đoạn thẳng đã biết), từ 01/12/2026 (trước 500 / 1000 / 400). Dò map + quay về dùng hồ sơ `MPROF_SEARCH`, chạy nhanh `MPROF_RUN` (`pid.h`) |
| `MAZE_MAX_ROUNDS` | 3 | Số vòng khám phá tối đa |
| `MAZE_TURN_TIMEOUT_MS` / `MAZE_STRAIGHT_TIMEOUT_MS` | 4000 ms / 3000 ms | Giới hạn thời gian (đoạn thẳng cộng 2 × thời gian chạy) |
| `MAZE_FAST_MIN_CELLS` | 2 | Chỉ tăng tốc quá tốc độ vào cua khi ô có thể rẽ kế tiếp cách ≥ 2 ô |
| `MAZE_SENSE_BEFORE_MM` | `SIDE_EYE_LOOK_MM` (91,5 mm) | Điểm đọc tường ô k (cập nhật 30/11/2026 từ 90 → 91,5 mm theo mắt hông 20°) |
| `MAZE_SIDE_WALL_MM` | `WALL_SIDE_PRESENT_MM` (**80 mm**) | Đổi sang mm 01/12/2026: mép thân – vách từ mức này trở xuống = có tường bên |
| `MAZE_STOP_SHORT_MM` | **10,0 mm** | Mới 01/12/2026: dừng sớm trước tâm ô khi ô đích có tường trước đã biết để quay tại chỗ không quệt tường |
| `MAZE_UTURN_PICK_SIDE` | **1** | Mới 01/12/2026: quay đầu về phía mép thân – vách rộng hơn (`HW_LeftMM` vs `HW_RightMM`) |
| `MAZE_ALIGN_ON_FRONT_WALL` / `MAZE_ALIGN_MIN_INTERVAL_MS` | **0** / 0 | Căn tường trước khi quay đầu: TẮT từ 01/12/2026 |
| `MAZE_BACK_ALIGN_ON_UTURN` | 1 | Bật 30/11/2026 (trước 0): lùi áp tường sau sau khi quay đầu ở ngõ cụt có tường sau |

### 6.5 IMU, nhấc xe, va chạm (`mpu6500.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `ANGLE_COMP_TAU_S` | 0,5 s | Lọc bù pitch / roll |
| `STILL_SPEED_MMS` / `STILL_DEV_DPS` / `STILL_GZ_DPS` / `STILL_HOLD_S` | 1 mm/s / 0,2 °/s / 1 °/s / 0,25 s | Nhận biết đứng yên |
| `STILL_GZ_MAX_DPS` / `STILL_HOLD_LONG_S` | 5 °/s / 2 s | Đứng yên với offset sai lớn |
| `GYRO_BIAS_TAU_S` / `GYRO_REZERO_SAMPLES` | 2 s / 250 | Bám bias khi đứng yên; đo lại offset Z |
| `GYRO_CAL_SAMPLES` / `GYRO_CAL_DISCARD` / `GYRO_CAL_RETRY` / `GYRO_CAL_MAX_MS` | 500 / 50 / 5 / 3000 ms | Hiệu chỉnh khởi động |
| `GYRO_CAL_MAX_STD_DPS` / `GYRO_CAL_MAX_DRIFT_DPS` / `GYRO_CAL_I2C_TIMEOUT_MS` | 0,3 / 0,1 °/s / 5 ms | Điều kiện đạt khi hiệu chỉnh / đo lại |
| `LIFT_TILT_DEG` / `LIFT_TILT_TAU_S` | 20° / 0,2 s | Nghiêng |
| `LIFT_VZ_MS` / `LIFT_VZ_TAU_S` / `LIFT_VZ_SHOCK_G` / `LIFT_VZ_SHOCK_S` | 0,12 m/s / 0,3 s / 0,5 g / 0,1 s | Vận tốc đứng |
| `LIFT_TILT_RATE_DPS` / `LIFT_TILT_RATE_YAW_DPS` | 30 / 80 °/s | Tốc độ lật |
| `LIFT_GATE_ACCEL_MMS2` / `LIFT_GATE_HOLD_S` | **1500 mm/s² / 0,6 s** | Mới 01/12/2026: khi gia tốc lệnh dọc / ngang vượt 1500 mm/s², tạm bỏ xét `tilt` và `vz` trong 0,6 s |
| `LIFT_CONFIRM_S` | 0,2 s | Điều kiện nhấc phải đúng liên tục |
| `LIFT_PLACE_S` / `LIFT_PLACE_GYRO_DPS` / `LIFT_PLACE_TILT_DEG` / `LIFT_PLACE_ACC_DEV_G` | 1 s / 2 °/s / 10° / 0,004 g | Đặt xuống. `LIFT_PLACE_GYRO_DPS` bỏ qua khi offset gyro chưa tin được (hiệu chỉnh lúc bật nguồn hỏng) |
| `COLLISION_THRESHOLD_G` / `COLLISION_JERK_THRESHOLD_G` / `COLLISION_DV_THRESHOLD_MS` (collision.h) | 0,6 g / 0,3 g trong 10 ms / 0,12 m/s | Va chạm: gia tốc động ngang, biến thiên, vận tốc mất trong cửa sổ (chưa hiệu chỉnh trên xe) |
| `COLLISION_WINDOW_SAMPLES` / `COLLISION_CONFIRM_SAMPLES` / `COLLISION_JERK_LAG_SAMPLES` | 20 (40 ms) / 3 / 5 (10 ms) | Cửa sổ xác nhận, số mẫu vượt ngưỡng cần có, độ trễ để tính biến thiên |
| `COLLISION_COOLDOWN_MS` / `COLLISION_QUIET_G` / `COLLISION_BASE_TAU_S` / `COLLISION_ENABLE` | 500 ms / 0,3 g / 0,5 s / 1 | Khóa sau 1 lần báo, mức "bình thường" để mở lại (và kích log), hằng số nền, 0 = chỉ ghi log |

### 6.6 Mode Manager, HSM & Cấu hình biên dịch (`mode_manager.h`, `robot_hsm.h`, `app_config.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `APP_MAZE` / `APP_OLD_TESTS` (`app_config.h`) | 1 / 0 | Bật firmware HSM đầy đủ, tắt biên dịch các bài test cũ (chuyển sang bài đo / test đặt `APP_MAZE = 0`) |
| `BUZZ_ON_MS` | 250 ms | 1 tiếng còi (che tay, đích, lỗi) |
| `UI_DEBOUNCE_MS` / `UI_BEEP_GAP_MS` / `UI_WINDOW_MS` | 30 / 300 / 3000 ms | Nút ảo, khoảng cách tiếng, cửa sổ chốt |
| `MODE_START_DELAY_MS` / `CONFIRM_LONG_BEEP_MS` | 500 / 1000 ms | Chờ trước khi chạy; tiếng dài xác nhận MODE 3 |
| `START_WAIT_REPORT_MS` / `START_WAIT_MAX_MS` | 3000 / 20000 ms | Chọn xong mà chưa chạy được: in lý do mỗi 3 s; quá 20 s thì bỏ |
| `GOAL_BEEP_GAP_MS` / `ERROR_BEEP_GAP_MS` | 500 / 150 ms | Khoảng nghỉ còi đích / lỗi |
| `MODE1_START_AT_SAVED_POS` | 0 | MODE 1 xuất phát từ (0,0) hướng Bắc |
| `PAUSE_STILL_MS` / `PAUSE_IR_TOL` / `PAUSE_IR_TOL_FRAC` / `PAUSE_ENC_TOL_MM` / `PAUSE_GYRO_DPS` | 3000 ms / 25 / 8 % / 1 mm / 2 °/s | Đứng im để chạy tiếp |
| `PICKUP_ENC_ENABLE` / `PICKUP_ENC_OVERSPEED_MMS` / `PICKUP_ENC_MIN_REF_MMS` / `PICKUP_ENC_MS` | 1 / 120 / 50 mm/s / 30 ms | Phát hiện mất tải bánh (`MM_EncSlip_ISR`) |
| `PICKUP_IR_ENABLE` | 0 | Đã bỏ nhánh IR khỏi `mode_manager.c` (chỉ còn `#define` tham khảo trong `.h`) |
| `HSM_UI_WINDOW_TICKS` / `HSM_PREP_SAFE_TICKS` / `HSM_PREP_TIMEOUT_TICKS` (`robot_hsm.h`) | 3000 / 500 / 20000 ms | Giới hạn thời gian chọn mode và chờ an toàn xuất phát trong HSM |
| `HSM_CURVE_TIMEOUT_TICKS` / `HSM_BRAKE_TIMEOUT_TICKS` / `HSM_PIVOT_TIMEOUT_TICKS` / `HSM_ALIGN_TIMEOUT_TICKS` / `HSM_STILL_TICKS` | 4000 / **2500** / 4000 / 6000 / 3000 ms | Giới hạn nhóm / lá chuyển động HSM (`BRAKE` 2500 ms thêm 01/12/2026 để tránh đứng rung mãi; `ALIGN` 6 s) |
| `HSM_TRACE_N` / `HSM_TRACE_DUMP_N` (`robot_hsm.h`) | **128 / 64** | Mới 01/12/2026: kích thước vòng đệm vết cờ RAM (16 B/bản ghi) và số bản ghi in qua UART khi lỗi |
| `FEAT_DEFAULT` (`robot_hsm.h`) | **`0x1FBB`** (tắt `FEAT_COLLISION_DETECT` và `FEAT_FRONT_WALL_ALIGN`) | Cập nhật 01/12/2026: bật hầu hết tính năng HSM (gồm `FEAT_WALL_AVOID`), tắt va chạm (chưa hiệu chỉnh) và căn tường trước (`MAZE_ALIGN_ON_FRONT_WALL = 0`) |

## 7. Điểm cần chú ý khi bảo trì phần cứng

1. **Ưu tiên ngắt**: giữ mọi ngắt ngoại vi ở mức 0 và SysTick ở mức 15 như CubeMX hiện tại; không gọi `HAL_Delay` hay hàm
   chờ theo `HAL_GetTick()` trong ngắt.
2. **Thứ tự khởi động ADC**: DMA trước, TIM4 sau. `ADC_IR_CHANNELS` (4) phải bằng `NbrOfConversion` trong CubeMX.
3. **Đổi LED phát / mắt thu IR** → phải đo lại cả hai bảng quy đổi; đổi góc hoặc vị trí gắn mắt bên → phải cập nhật
   `SIDE_EYE_*` (kéo theo `MAZE_SENSE_BEFORE_MM`, `CURVE_SENSE_BEFORE_MM`, `SIDE_EYE_WALL_MM` của `Wall_Avoid`) và các mốc tâm ô `WALL_CENTER_*`.
4. **Đổi bánh xe** → chỉnh `WHEEL_DIAMETER_*`; theo comment trong `pid.c`, Kf, Ka, Kp, Ki tỉ lệ nghịch với đường kính bánh
   (cùng PWM, bánh nhỏ hơn cho ít mm/s hơn).
5. **Quay tại chỗ chỉ còn ~3 mm dư** so với tường; khoảng hở mũi xe – tường ở `WALL_TARGET_IR` chưa đo.
6. **Nạp chương trình** bằng `.elf` không xóa bản đồ; tránh "Full chip erase" nếu muốn giữ bản đồ (xem
   [storage-flash.md](storage-flash.md)).
7. **UART 9600 baud** làm mọi lần in chậm (~1 ms / ký tự): không in trong lúc xe đang chạy, vì vòng lặp chính phải quay
   nhanh để kịp quyết định cua cong.
8. **Đo lại hình học đuôi xe**: `BACK_AXLE_TO_TAIL_MM` hiện đặt `30 mm` (chưa đo thước trực tiếp) và ảnh hưởng trực tiếp tới
   vị trí tâm ô sau khi `Back_Align` chạy xong.
