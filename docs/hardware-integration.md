# Phần cứng và tham số hiệu chỉnh

Tài liệu tổng hợp thông số phần cứng mà code đang giả định, các bảng quy đổi cảm biến và toàn bộ hằng số hiệu chỉnh
quan trọng (giá trị theo `#define` hiện tại). Cấu hình ngoại vi / chân / DMA / NVIC xem
[architecture.md](architecture.md) mục 5.

## 1. Hình học xe

Theo comment trong [pid.h](../Core/Inc/pid.h) (số đo của người dùng ngày 10/10/2026):

- Hai bánh chủ động; mép trong cách nhau 72 mm, mép ngoài 80 mm → `TRACK_WIDTH_MM` = 76 mm (khoảng cách tâm 2 bánh).
- Xe dài 100 mm; trục bánh cách **một đầu** xe 30 mm (chưa xác minh được là đầu nào). Điểm xa trục nhất cách 70 mm theo
  chiều dọc.
- Nếu thân rộng 80 mm tới tận đầu xe, quay tại chỗ quét bán kính √(70² + 40²) ≈ 80,6 mm. Ô mê cung 180 mm, tường 12 mm →
  nửa lối đi 84 mm → chỉ còn dư khoảng 3,4 mm khi xe ở đúng tâm ô. Xe lệch tâm vài mm là góc thân có thể quệt tường khi quay
  tại chỗ.
- `TRACK_WIDTH_MM` chỉ ảnh hưởng tốc độ quay / độ mạnh sửa hướng (tách vận tốc 2 bánh); góc cuối cùng do gyro quyết định.

## 2. Truyền động

### 2.1 Cầu H và PWM

Cả hai chân IN của mỗi động cơ là PWM trên cùng một timer (20 kHz, ARR 2999, `PWM_MAX` = 2999, `PWM_PERIOD` = 3000).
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
  kênh (thả trôi) và `Motion_Start` từ chối, vì khi IN1 còn là GPIO mức 0 mà IN2 lên 100 % thì xe sẽ chạy tới hết tốc.

### 2.2 Encoder và quãng đường

| Thông số | Giá trị | Nguồn |
| :--- | :--- | :--- |
| `ENCODER_CPR` | 700 xung / vòng bánh | `pid.h` |
| Chế độ đếm | `TIM_ENCODERMODE_TI1`, ARR 65535 (TIM2 32 bit nhưng đếm như 16 bit) | `MX_TIM2_Init`, `MX_TIM3_Init` |
| Bộ lọc ngõ vào | `IC1Filter` = 15, `IC2Filter` = 0 | `MX_TIM2_Init`, `MX_TIM3_Init` |
| `WHEEL_DIAMETER_L` / `_R` | 29,24 / 29,03 mm (đường kính hiệu dụng, bánh 30 mm bị nén) | `pid.h`, đo 09/10/2026 |
| `MM_PER_COUNT_L` / `_R` | π × D / 700 ≈ 0,1312 / 0,1303 mm | tính từ trên |
| 1 xung trong 2 ms | ≈ 65–66 mm/s (vì vậy tốc độ đo có nhiễu lượng tử, phải lọc) | tính từ trên |

Cách chỉnh (comment `pid.h`): đi thiếu / thừa → nhân cả 2 đường kính với (quãng thật / quãng xe báo); gyro giữ thẳng mà
một bánh đi nhiều hơn x % → trái × (1 + x/200), phải × (1 − x/200). `Straight_Test` in sẵn công thức.

### 2.3 PID vận tốc

| Bánh | Ks | Kf | Ka | Kp | Ki | Kd |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Trái (`pid_speed_left`) | 80 | 4,98 | 0,174 | 5 | 150 | 0 |
| Phải (`pid_speed_right`) | 85 | 5,12 | 0,176 | 5 | 150 | 0 |

- FF = Ks × dấu(ref) + Kf × ref + Ka × d(ref)/dt; giới hạn ra ±2999; tích phân chống bão hòa có điều kiện.
- Theo comment `pid.c`: Ks, Kf lấy từ PWM xác lập đo bằng `PID_Test` (trái ~832 @ 155, ~1058 @ 200, ~1523 @ 297 mm/s;
  phải ~852 / ~1070 / ~1555), rồi Kf, Ka nhân 30 / D theo đường kính hiệu dụng; hằng số thời gian động cơ ~35 ms → Ka ≈
  Kf × 0,035; bánh đứng yên cần ~450–500 PWM mới quay (ma sát tĩnh).
- `MAX_ACCEL_MMS2` = 2000: vận tốc đặt đổi tối đa 4 mm/s mỗi 2 ms.

## 3. Cảm biến IR

| Kênh | Chân | `adc_value[]` | Vai trò |
| :--- | :--- | :---: | :--- |
| Trước-trái (FL) | PA4, ADC1 IN4 | 0 | Tường trước, căn vuông góc; quy về thang IRFR bằng bảng |
| Trái (L) | PA5, IN5 | 1 | Vách trái, cân giữa ô; **nút ảo** (số thô); quy về thang IRR bằng bảng |
| Phải (R) | PA6, IN6 | 2 | Vách phải (thang chuẩn bên) |
| Trước-phải (FR) | PA7, IN7 | 3 | Tường trước (thang chuẩn trước) |

- LED phát: PA8, PA9, PA10 bật liên tục sau khởi động (`ADC_IR_EmittersOn`); không có băm xung LED. LED phát thứ 4:
  chưa xác minh được (code không điều khiển).
- Chiều nhìn của 2 mắt bên: code giả định nhìn chéo khoảng 45°, thấy vách bên của ô kế tiếp khi trục bánh ở biên ô
  (`MAZE_SENSE_BEFORE_MM` = 90, comment "mắt bên nhìn chéo ~94 mm trước trục"). Chưa có số đo xác nhận trong repo. Nếu mắt
  nhìn ngang thì phải giảm điểm đọc (comment gợi ý ~40 mm), và khi đó cua cong nối tiếp không còn đủ chỗ (đầu cung cách
  tâm ô góc 81,8 mm).

### 3.1 Bảng quy đổi mắt trước-trái → thang IRFR (`IR_FL_ToRef`, 21 điểm)

| Thô IRFL | 426 | 524 | 672 | 861 | 1080 | 1281 | 1497 | 1724 | 1834 | 1945 | 2054 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| IRFR tương đương | 130 | 175 | 250 | 350 | 450 | 550 | 650 | 800 | 850 | 900 | 950 |

| Thô IRFL | 2175 | 2311 | 2417 | 2511 | 2636 | 2857 | 3357 | 3574 | 3775 | 3795 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| IRFR tương đương | 1000 | 1050 | 1100 | 1150 | 1200 | 1300 | 1500 | 1595 | 1720 | 1840 |

- Dưới 426: tỉ lệ thẳng (raw × 130 / 426). Thô ≥ `IR_FL_SAT` (3800) bị kẹp → kết quả tối đa 1870.
- Theo comment `adc.h` / `adc.c`: mắt trái nhạy hơn mắt phải ~2,4–2,8 lần; IRFL nén mạnh từ IRFR ~1720 và bão hòa hẳn
  (~3830) từ IRFR ~1850, nên căn tường chỉ tin cậy ở IRFR ≤ ~1650; bảng phải đo khi xe vuông góc thật với tường (lệch 1 %
  giữa 2 mắt ≈ căn sai ~1,5°). `WALL_TARGET_IR` hiện đặt 1700, nằm ở vùng "gối" của IRFL.

### 3.2 Bảng quy đổi mắt trái → thang IRR (`IR_L_ToRef`, 13 điểm)

| Thô IRL | 231 | 273 | 312 | 376 | 394 | 443 | 509 | 621 | 735 | 864 | 1009 | 1166 | 1268 |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| IRR tương đương | 300 | 360 | 408 | 432 | 506 | 582 | 556 | 642 | 722 | 820 | 929 | 1060 | 1179 |

- Dưới 231: tỉ lệ thẳng (raw × 300 / 231); trên 1268: kéo dài đoạn cuối, tối đa 4095.
- Bảng hiện **không đơn điệu** ở đoạn thô 443 → 509 (582 → 556). Người dùng xác nhận giữ nguyên bảng này. Đoạn đó tương ứng
  mức IR rất cao so với mức ở tâm ô (thô 240 → 312), tức chỉ gặp khi xe rất sát vách trái.

### 3.3 Các ngưỡng IR đang dùng

| Hằng số | Giá trị | So với | Dùng ở |
| :--- | :---: | :--- | :--- |
| `WALL_SIDE_PRESENT_IR` (= `MAZE_SIDE_WALL_IR`) | 130 | IRL thô (so qua `IR_L_ToRef` → 168) và IRR | Có vách bên: cân giữa ô, bản đồ, kiểm tra phía rẽ của cua |
| `WALL_CENTER_L_IR` / `WALL_CENTER_R_IR` | 240 / 280 | IRL thô (→ 312) / IRR | Mốc tâm ô cho cân giữa ô |
| `WALL_CENTER_FRONT_IR` | 600 | max(FL, FR) | Thôi cân giữa ô khi tường trước gần |
| `WALL_SIDE_IR` | 1200 | L, R đã quy đổi | Tránh vách bên khi đi thẳng |
| `WALL_SLOW_IR` / `WALL_TARGET_IR` / `WALL_STOP_IR` | 500 / 1700 / 2000 | max(FL, FR) | Bắt đầu giảm tốc / dừng và căn / giới hạn gần nhất (lùi) |
| `WALL_PRESENT_IR` | 600 | min(FL, FR) | Có tường trước để căn |
| `MAZE_FRONT_FAR_IR` | 120 | (FL + FR) / 2 | Tường trước của ô k khi đọc lúc đang chạy (cách ~114 mm) |
| `MAZE_FRONT_NEAR_IR` | 400 | (FL + FR) / 2 | Tường trước khi đứng ở tâm ô (cách ~24 mm); điều kiện căn tường trước khi quay đầu |
| `UI_IR_PRESS_RAW` / `UI_IR_RELEASE_RAW` | 2000 / 1500 | `adc_value[1]` thô | Nút ảo |
| `PICKUP_IR_*` | 300 / 170 / 130 / 110 | — | Nhánh IR phát hiện nhấc xe, đang tắt (`PICKUP_IR_ENABLE` = 0) |

Không có quy đổi IR ra khoảng cách (mm); các khoảng cách "~114 mm", "~24 mm" ở trên là theo comment trong code.

## 4. IMU MPU6500

| Thông số | Giá trị | Ghi chú |
| :--- | :--- | :--- |
| Bus | I2C1 300 kHz, địa chỉ 0x68 (`MPU6500_ADDR` = 0xD0) | Đọc DMA 14 byte từ 0x3B mỗi 2 ms |
| `WHO_AM_I` chấp nhận | 0x70 (MPU6500), 0x71 (lõi MPU9250) | Lưu ở `mpu_whoami`, in trong `MPU6500_Test` |
| Gyro | ±2000 °/s (16,4 LSB / °/s), DLPF 41 Hz (`GYRO_DLPF_CFG` 3) | |
| Accel | ±8 g (`ACCEL_FS_CFG` 0x10, 4096 LSB / g), DLPF ~20 Hz (`ACCEL_DLPF_CFG` 4) | ±8 g để cú xóc không bị cắt trong chip (chip lắp úp, Z nằm yên ≈ −1,17 g) |
| Tốc độ mẫu | 500 Hz (`SMPLRT_DIV` 1) | Khớp chu kỳ TIM9 |
| `YAW_SIGN` | −1 | Gyro Z ngược quy ước trên xe này; `yaw_angle` tăng khi quay trái |
| `YAW_SCALE` | 1,0 | Hệ số độ nhạy gyro; chỉnh bằng `Gyro_Spin_Calibrate` hoặc `Rectangle_Test` (comment `pid.h`) |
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

### 6.1 Đi thẳng, giữ hướng, quay (`pid.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `MAX_SPEED_MMS` | 600 mm/s | Giới hạn `Motor_SetSpeed`, quay, đứng giữ hướng; đi thẳng / cua không bị giới hạn bởi số này |
| `MOVE_SPEED_MMS` | 250 mm/s | Tốc độ mặc định của `Rectangle_Test` / ví dụ |
| `MOVE_DECEL_MMS2` | 1000 mm/s² | Gia tốc hãm dùng tính đường hãm √ |
| `MOVE_TOL_MM` | 2 mm | Sai số quãng đường chấp nhận |
| `STRAIGHT_PWM_HEADROOM` / `STRAIGHT_VLIM_RISE_MMS2` | 200 PWM / 300 mm/s² | Trần tốc độ theo sức động cơ (chừa PWM để lái) |
| `HEADING_KP` / `HEADING_KD` / `HEADING_D_TAU_S` | 20 / 0,5 / 0,02 s | PD giữ hướng (khâu D dùng tốc độ quay đã lọc) |
| `HEADING_MAX_DPS` | 90 °/s | Giới hạn tốc độ sửa hướng khi đi thẳng / cua |
| `HOLD_START_DEG` / `HOLD_TOL_DEG` / `HOLD_MIN_DPS` / `HOLD_MAX_DPS` | 2° / 0,7° / 40 / 180 °/s | Đứng giữ hướng |
| `TURN_SPEED_DPS` / `TURN_DECEL_DPS2` / `TURN_TOL_DEG` | 300 °/s / 1500 °/s² / 1° | Quay tại chỗ |
| `MOTION_STOP_MMS` / `MOTION_SETTLE_MS` | 10 mm/s / 60 ms | Điều kiện "đã đứng yên" để kết thúc lệnh |
| `MOTION_ABORT_DEG` | 30° | Quay tại chỗ vượt góc đích / cua lệch quá mức này → hủy (`MOTION_ABORT`). Không áp dụng cho đi thẳng (25/10/2026) |
| `MOTION_TIMEOUT_MS` | 5000 ms | Cộng 2 × thời gian chạy hết đoạn, cho API chặn |

### 6.2 Tường, cân giữa ô, căn vuông góc (`pid.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `WALL_APPROACH_MMS` | 80 mm/s | Vận tốc khi tới `WALL_TARGET_IR` |
| `WALL_STOP_LEAD_S` / `WALL_RATE_TAU_S` | 0,04 s / 0,01 s | Dừng sớm theo tốc độ tăng IR |
| `WALL_SIDE_DEG_PER_IR` / `WALL_SIDE_MAX_DEG` | 0,1 °/IR / 10° | Tránh vách bên |
| `WALL_CENTER_KP` / `WALL_CENTER_MAX_DEG` / `WALL_CENTER_TAU_S` / `WALL_CENTER_FULL_MMS` | 60 / 5° / 0,02 s / 150 mm/s | Cân giữa ô |
| `WALL_R_OFFSET` | 0 | r khi xe vuông góc thật (bù sai số bảng FL) |
| `WALL_DIST_TOL_IR` / `WALL_DIST_START_IR` | 25 / 60 | Lùi / tiến về khoảng cách đích trước khi căn |
| `WALL_CREEP_MMS` / `WALL_APPROACH_MAX_MM` | 30 mm/s / 200 mm | Tiến / lùi chậm khi chỉnh khoảng cách |
| `WALL_SETTLE_MS` / `WALL_MEAS_N` | 100 ms / 25 mẫu | Đứng yên rồi đo |
| `WALL_PROBE_DEG` / `WALL_MIN_GAIN` | 4° / 0,002 | Quay thử đo độ nhạy g; g nhỏ hơn → không căn |
| `WALL_ALIGN_TOL_DEG` / `WALL_ALIGN_ACCEPT_DEG` | 0,5° / 1° | Điều kiện xong |
| `WALL_TURN_TOL_DEG` / `WALL_TURN_COAST_S` / `WALL_TURN_TIMEOUT_MS` | 0,3° / 0,03 s / 1500 ms | Quay chỉnh |
| `WALL_ALIGN_MAX_DEG` / `WALL_ALIGN_ITERS` | 20° / 5 | Giới hạn quay |
| `WALL_REALIGN_DEG` | 2° | Đã căn mà lệch hơn → căn lại |
| `WALL_ALIGN_MAX_MS` / `WALL_ALIGN_TIMEOUT_MS` | 2500 ms / 3000 ms | Giới hạn 1 lần căn (trong ngắt) / chờ ở luồng chính |
| `WALL_REZERO_GYRO` | 1 | Căn xong thì đo lại offset Gz trước khi đặt hướng |

### 6.3 Cua cong (`pid.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `CURVE_ARC_LEN_MM` | 140 mm | Chiều dài cung → D = 81,8 mm, bán kính nhỏ nhất 44,6 mm |
| `CURVE_CELL_MM` | 180 mm | Kích thước ô cho `Smooth_Turn_Left_90` / `Right_90` |
| `CURVE_V_MAX_MMS` | 300 mm/s | Tốc độ tối đa tiếp cận / ra của cua đứng riêng |
| `CURVE_WHEEL_MAX_MMS` / `CURVE_A_LAT_MAX_MMS2` / `CURVE_A_WHEEL_MAX_MMS2` | 450 mm/s / 3000 mm/s² / 1500 mm/s² | Giới hạn tính bảng vận tốc dọc cung: giữa cung 242,9 mm/s (bánh ngoài chặn), đầu / cuối cung 334,6 mm/s (gia tốc bánh do đổi độ cong chặn). `CURVE_A_LAT_MAX_MMS2` chưa đo độ bám bánh |
| `CURVE_LAT_KP_DEG_PER_MM` / `CURVE_LAT_MAX_DEG` | 0,5 °/mm / 5° | Sửa lệch ngang theo odometry trong cung |
| `CURVE_SENSE_BEFORE_MM` | 90 mm | Điểm kiểm tra phía rẽ (cần hiệu chỉnh theo cách gắn mắt) |
| `CURVE_SETTLE_DEG` / `CURVE_SETTLE_MM` / `CURVE_EXIT_BLEND_MM` / `CURVE_EXIT_ACCEL_MMS2` | 2° / 3 mm / 60 mm / 1000 mm/s² | Pha ra của cua đứng riêng |
| `CURVE_EDGE_POS_MM` / `CURVE_EDGE_MAX_CORR_MM` | 0 (tắt) / 30 mm | Sửa vị trí dọc theo mép vách bên (chưa hiệu chỉnh) |
| `CURVE_CHAIN_MIN_MM` / `CURVE_CHAIN_V_TOL_MMS` | 2 mm / 20 mm/s | Điều kiện nhận cua nối tiếp |

### 6.4 Giải mê cung (`solving_maze.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `MAZE_SIZE` / `MAZE_CELL_MM` | 16 / 180 mm | Mê cung 16 × 16 |
| `MAZE_GOAL_LO` / `MAZE_GOAL_HI` | 7 / 8 | Đích = 4 ô (7..8, 7..8) |
| `MAZE_START_EAST_WALL` | 1 | Ô (0,0) có tường Đông |
| `MAZE_SEARCH_SPEED_MMS` / `MAZE_RUN_SPEED_MMS` / `MAZE_RETURN_SPEED_MMS` | 500 / 500 / 400 mm/s | Tốc độ tối đa theo giai đoạn (đoạn thẳng đã biết). Dò map 400 → 500 ngày 24/10/2026 |
| `MAZE_MAX_ROUNDS` | 3 | Số vòng khám phá tối đa |
| `MAZE_TURN_TIMEOUT_MS` / `MAZE_STRAIGHT_TIMEOUT_MS` | 4000 ms / 3000 ms | Giới hạn thời gian (đoạn thẳng cộng 2 × thời gian chạy) |
| `MAZE_FAST_MIN_CELLS` | 2 | Chỉ tăng tốc quá tốc độ vào cua khi ô có thể rẽ kế tiếp cách ≥ 2 ô |
| `MAZE_SENSE_BEFORE_MM` | 90 mm | Điểm đọc tường ô k (trục cách tâm ô k) |
| `MAZE_ALIGN_ON_FRONT_WALL` / `MAZE_ALIGN_MIN_INTERVAL_MS` | 1 / 0 | Căn tường trước khi quay đầu (mọi lần) |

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
| `LIFT_CONFIRM_S` | 0,2 s | Điều kiện nhấc phải đúng liên tục |
| `LIFT_PLACE_S` / `LIFT_PLACE_GYRO_DPS` / `LIFT_PLACE_TILT_DEG` / `LIFT_PLACE_ACC_DEV_G` | 1 s / 2 °/s / 10° / 0,004 g | Đặt xuống. `LIFT_PLACE_GYRO_DPS` bỏ qua khi offset gyro chưa tin được (hiệu chỉnh lúc bật nguồn hỏng) |
| `COLLISION_THRESHOLD_G` / `COLLISION_JERK_THRESHOLD_G` / `COLLISION_DV_THRESHOLD_MS` (collision.h) | 0,6 g / 0,3 g trong 10 ms / 0,12 m/s | Va chạm: gia tốc động ngang, biến thiên, vận tốc mất trong cửa sổ (chưa hiệu chỉnh trên xe) |
| `COLLISION_WINDOW_SAMPLES` / `COLLISION_CONFIRM_SAMPLES` / `COLLISION_JERK_LAG_SAMPLES` | 20 (40 ms) / 3 / 5 (10 ms) | Cửa sổ xác nhận, số mẫu vượt ngưỡng cần có, độ trễ để tính biến thiên |
| `COLLISION_COOLDOWN_MS` / `COLLISION_QUIET_G` / `COLLISION_BASE_TAU_S` / `COLLISION_ENABLE` | 500 ms / 0,3 g / 0,5 s / 1 | Khóa sau 1 lần báo, mức "bình thường" để mở lại (và kích log), hằng số nền, 0 = chỉ ghi log |

### 6.6 Mode Manager (`mode_manager.h`)

| Hằng số | Giá trị | Ý nghĩa |
| :--- | :---: | :--- |
| `BUZZ_ON_MS` | 250 ms | 1 tiếng còi (che tay, đích, lỗi) |
| `UI_DEBOUNCE_MS` / `UI_BEEP_GAP_MS` / `UI_WINDOW_MS` | 30 / 300 / 3000 ms | Nút ảo, khoảng cách tiếng, cửa sổ chốt |
| `MODE_START_DELAY_MS` / `CONFIRM_LONG_BEEP_MS` | 500 / 1000 ms | Chờ trước khi chạy; tiếng dài xác nhận MODE 3 |
| `START_WAIT_REPORT_MS` / `START_WAIT_MAX_MS` | 3000 / 20000 ms | Chọn xong mà chưa chạy được: in lý do mỗi 3 s; quá 20 s thì bỏ (3 bíp lỗi, về IDLE) |
| `GOAL_BEEP_GAP_MS` / `ERROR_BEEP_GAP_MS` | 500 / 150 ms | Khoảng nghỉ còi đích / lỗi |
| `MODE1_START_AT_SAVED_POS` | 0 | MODE 1 xuất phát từ (0,0) hướng Bắc |
| `PAUSE_STILL_MS` / `PAUSE_IR_TOL` / `PAUSE_IR_TOL_FRAC` / `PAUSE_ENC_TOL_MM` / `PAUSE_GYRO_DPS` | 3000 ms / 25 / 8 % / 1 mm / 2 °/s | Đứng im để chạy tiếp |
| `PICKUP_ENC_ENABLE` / `PICKUP_ENC_OVERSPEED_MMS` / `PICKUP_ENC_MIN_REF_MMS` / `PICKUP_ENC_MS` | 1 / 120 / 50 mm/s / 30 ms | Phát hiện mất tải bánh |
| `PICKUP_IR_ENABLE` | 0 | Nhánh IR tắt |

## 7. Điểm cần chú ý khi bảo trì phần cứng

1. **Ưu tiên ngắt**: giữ mọi ngắt ngoại vi ở mức 0 và SysTick ở mức 15 như CubeMX hiện tại; không gọi `HAL_Delay` hay hàm
   chờ theo `HAL_GetTick()` trong ngắt.
2. **Thứ tự khởi động ADC**: DMA trước, TIM4 sau. `ADC_IR_CHANNELS` (4) phải bằng `NbrOfConversion` trong CubeMX.
3. **Đổi LED phát / mắt thu IR** → phải đo lại cả hai bảng quy đổi; đổi cách gắn mắt bên → phải chỉnh lại
   `MAZE_SENSE_BEFORE_MM`, `CURVE_SENSE_BEFORE_MM` và các mốc tâm ô `WALL_CENTER_*`.
4. **Đổi bánh xe** → chỉnh `WHEEL_DIAMETER_*`; theo comment trong `pid.c`, Kf, Ka, Kp, Ki tỉ lệ nghịch với đường kính bánh
   (cùng PWM, bánh nhỏ hơn cho ít mm/s hơn).
5. **Quay tại chỗ chỉ còn ~3 mm dư** so với tường; khoảng hở mũi xe – tường ở `WALL_TARGET_IR` chưa đo.
6. **Nạp chương trình** bằng `.elf` không xóa bản đồ; tránh "Full chip erase" nếu muốn giữ bản đồ (xem
   [storage-flash.md](storage-flash.md)).
7. **UART 9600 baud** làm mọi lần in chậm (~1 ms / ký tự): không in trong lúc xe đang chạy, vì vòng lặp chính phải quay
   nhanh để kịp quyết định cua cong.
