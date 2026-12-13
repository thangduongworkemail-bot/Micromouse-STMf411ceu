# Hướng dẫn dùng các bài test phần cứng

Cập nhật 11/12/2026, theo code sau khi tách test ra `hw_tests.*` (chưa commit). Chi tiết thông số từng bài nằm ở comment trong `pid.h`, `motor_char.h`, `hw_tests.h`; quy trình đo động cơ ở `motor-characterization.md`.

## 1. Ba bước để chạy một bài test

1. **Chọn bản build** trong `Core/Inc/app_config.h`:

   | Công tắc | Giá trị để test | Ghi chú |
   |---|---|---|
   | `APP_MAZE` | `0` | Bản test: TIM9 chạy `Motor_Speed_Tick` + `Motor_Char_Tick` + `MPU6500_Tick`, API chặn (`Move_Straight`, `Turn_Angle`...) dùng được. Nên dùng cho mọi bài test. |
   | `APP_TESTS` | mặc định `!APP_MAZE` (= 1) | 0 thì không có bài test nào được dịch (0 byte RAM). |
   | `APP_TEST_MOTION` | mặc định = `APP_TESTS` | Bài test chuyển động (bảng §3). |
   | `APP_TEST_GYRO_CAL` | mặc định = `APP_TESTS` | `Gyro_Spin_Calibrate`, `MPU6500_Test`. |
   | `APP_TEST_MOTOR_CHAR` | mặc định = `APP_TESTS` | `Motor_Char_Sequence`. |
   | `APP_OLD_TESTS` | `0` (bật 1 nếu cần) | Bài cũ của động cơ cũ: `PID_Test`, `print_SpeedPID`, `Rectangle_Test`, `Smooth_Turn_Test`. Cần `APP_TEST_MOTION` = 1. |

   Gọi một hàm của nhóm đang tắt thì build báo `implicit declaration` / `undefined reference`: bật lại nhóm đó.
   Tổ hợp sai (vd `APP_TESTS` 0 mà bật một nhóm con) bị `#error` chặn lúc dịch.

2. **Gọi hàm trong `main.c`**, khối `/* USER CODE BEGIN WHILE */` (`main.c` đã `#include "hw_tests.h"`, không cần include thêm):
   - **Trước `while (1)`**: bài chạy **đúng 1 lần** sau khi bật nguồn. Đây là chỗ nên đặt các bài ghi RAM rồi in (Straight_Test, Curve_Test, Motor_Char_Sequence...).
   - **Trong `while (1)`**: bài chạy **lặp lại** ngay khi xong lần trước. Hợp với các bài tự chờ tín hiệu bắt đầu (Wall_Scan, Max_Accel, Curve7, Diag_Zigzag) và các hàm in liên tục (`print_LED`, `print_mpu6500`).
   - Nếu bài có hàm `*_Poll()` (bảng §2) thì đặt `*_Poll()` **trong `while (1)`** để máy tính xin in lại được.
   - Mỗi lần chỉ bật **một** bài (xem §4: các bài dùng chung một vùng RAM).
   - Bản test (`APP_MAZE` 0) đã có sẵn trước `while`: `ADC_IR_EmittersOn()` + `MPU6500_Setup()` (đèn PB14 sáng = IMU OK). Đừng xóa: gần như mọi bài cần IMU sẵn sàng.

3. **Nạp, đặt xe, lấy dữ liệu** theo đúng bài (§3). Đầu ra đi một trong hai đường:
   - **USB CDC** (cáp USB vào cổng OTG): `python tools/motor_char_report.py --port COMx` → lưu `tools/logs/char_<thời gian>.txt` + báo cáo HTML. Xe **chạy không cần cắm dây**: xong bài nó phanh và chờ máy tính mở cổng rồi mới in.
   - **UART HC-05** (9600 baud): mở terminal nối tiếp Bluetooth, tự lưu log. 9600 baud ≈ 1 ms/ký tự, bảng CSV dài có thể mất 1–3 phút.

Ví dụ khối WHILE cho một lần đo đi thẳng:

```c
  /* USER CODE BEGIN WHILE */
  ADC_IR_EmittersOn();
  HAL_Delay(300);
#if !APP_MAZE
  if (MPU6500_Setup() == HAL_OK) { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 1); } else { HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, 0); }
#endif
  Straight_Test(2000.0f, 800.0f, 400.0f, 3);   // chạy 1 lần, xong chờ USB rồi in
  while (1)
  {
#if APP_MAZE && !APP_TESTS
	  Robot_MainExecute();
#else
	  Straight_Test_Poll();                    // máy tính gửi 1 ký tự -> in lại
#endif
    /* USER CODE END WHILE */
```

## 2. Bảng tra nhanh

| Hàm | Nhóm | Bản build chạy được | Đặt ở | Hàm `_Poll` trong while | Kênh in | Bắt đầu chạy khi |
|---|---|---|---|---|---|---|
| `Straight_Test(dist, v0, dv, runs)` | MOTION | `APP_MAZE` 0 | trước while | `Straight_Test_Poll()` | USB (bài 6) | tự chạy sau 5 s chuẩn bị mỗi lần |
| `Curve_Test(dir, cells, grip, curve)` | MOTION | `APP_MAZE` 0 | trước while | `Curve_Test_Poll()` | USB (bài 7, 8) | phần A tự chạy sau 5 s; phần B che mắt IR trái |
| `Back_Align_Test(runs)` | MOTION | `APP_MAZE` 0 | trước while | `Straight_Test_Poll()` | USB (bài 9) | che mắt IR trái mỗi lần |
| `Gyro_Wall_Test(reps)` | MOTION | cả hai (*) | trước while | `Straight_Test_Poll()` | USB (bài 10) | che mắt IR trái |
| `Curve7_Single_Test(type, dir, k)` | MOTION | cả hai (*) | trong/trước while | — | HC-05 | che mắt IR trái (hết 30 s thì tự chạy) |
| `Diag_Zigzag_Test(steps, v, dd90)` | MOTION | cả hai (*) | trong/trước while | — | HC-05 | che mắt IR trái (hết 30 s thì tự chạy) |
| `Wall_Scan_4Cells_Test(v)` | MOTION | cả hai | trong while | — | HC-05 | 1 ký tự UART hoặc che mắt IR trái |
| `Max_Accel_Brake_Test()` | MOTION | cả hai | trong while | — | HC-05 | 1 ký tự UART hoặc che mắt IR trái |
| `Maze_FullExplore_Loop_Test(v)` | MOTION | cả hai | trong while | — | HC-05 | 1 ký tự UART hoặc che mắt IR trái; `q` để dừng |
| `Gyro_Spin_Calibrate(turns)` | GYRO_CAL | `APP_MAZE` 0 | trước while | — | HC-05 | 1 ký tự UART |
| `MPU6500_Test(temp_s)` | GYRO_CAL | `APP_MAZE` 0 | trước while | — | USB (văn bản) | chạy ngay |
| `IR_Settle_Test(d_max_us, step_us, reps)` | `APP_TESTS` | `APP_MAZE` 0 (nên) | trong while | — | HC-05 | 1 ký tự UART |
| `Motor_Char_Sequence(CHAR_RUN_*)` | MOTOR_CHAR | `APP_MAZE` 0 | trước while | `Motor_Char_Poll()` | USB (bài 1–5) | tự chạy sau 5 s mỗi bài |
| `PID_Test(raw)`, `Rectangle_Test(l, w)` | OLD | `APP_MAZE` 0 | trước while | — | USB | chạy ngay |
| `Smooth_Turn_Test(dir, cells, v, log)` | OLD | `APP_MAZE` 0 | trước while | — | HC-05 | chạy ngay |
| `print_LED()` | luôn có | cả hai | trong while | — | HC-05 | in liên tục (~20 ms/dòng) |
| `print_mpu6500()` | luôn có | cả hai (cần IMU) | trong while | — | HC-05 | in liên tục |
| `print_SpeedPID()` | OLD | `APP_MAZE` 0 | trong while | — | USB | in liên tục (~20 ms/dòng) |

(*) Bài tự mượn ngắt TIM9 (`test_override_isr`) nên chạy được cả khi `APP_MAZE` 1 + `APP_TESTS` 1, **nhưng** cần IMU đã sẵn sàng (`imu_ready`). Ở bản mê cung IMU chỉ được hiệu chỉnh khi HSM chạy `Robot_MainExecute()`, nên không có thì bài in `LOI: ... IMU chua san sang` qua USB rồi thoát. `Wall_Scan`, `Max_Accel`, `FullExplore` tự gọi `MPU6500_Setup()` nên không bị vướng. Đơn giản nhất: test ở `APP_MAZE` 0.

## 3. Từng bài

Tín hiệu còi chung của các bài ghi RAM:
- 2 tiếng ngắn: đang chờ bạn che mắt IR trái.
- 1 tiếng 0.1 s khi che được; bỏ tay ra, xe chờ 1.5 s rồi mới chạy.
- 0.3 s: bắt đầu / hết **một lần** chạy.
- 3 tiếng ngắn: lần đó bị bỏ (xe vẫn bị coi là "đang nhấc", hoặc lỗi).
- 1 tiếng dài 1.5 s: xong **cả bài**, cắm USB và chạy script để lấy dữ liệu.

Xe bị nhấc lên / bê đi thì IMU khoá động cơ; mỗi lần chạy chỉ bắt đầu khi xe nằm yên trở lại (~1 s, chờ tối đa 20 s).

### 3.1 `Straight_Test(dist_mm, v_first_mms, v_step_mms, runs)` — đi thẳng tốc độ cao
- Lần k đi `dist_mm` với trần `v_first + k·v_step`. Ví dụ `Straight_Test(2000, 800, 400, 3)` = 800 / 1200 / 1600 mm/s; một lần ngắn: `Straight_Test(500, 250, 0, 1)`. `dist_mm` âm = lùi. `runs` 1..8.
- Sàn trống dài `dist_mm` + ~0.5 m (ở tốc độ cao mắt trước không dừng kịp trước tường). Đặt xe ở vạch; sau mỗi lần xe tự lùi về vạch.
- Cân giữa ô theo IR tắt trong lúc test (`STRAIGHT_TEST_WALL_CENTER` 0).
- Lấy dữ liệu: `motor_char_report.py` (bài 6). Gửi ký tự bất kỳ qua USB để in lại (cần `Straight_Test_Poll()` trong while).

### 3.2 `Curve_Test(dir, cells, grip_runs, curve_runs)` — độ bám + độ chính xác cua
- `dir`: 0 trái rồi phải, 1 chỉ trái, −1 chỉ phải. `cells` 1..3 (cạnh hình vuông). `grip_runs`, `curve_runs` 0..6.
- **Phần A** (`grip_runs` > 0): sàn trống ~1×1 m, **không** sát tường. Quay tại chỗ trái/phải rồi `grip_runs` vòng tròn R 90 mm với gia tốc ngang tăng dần. Chỉ đo độ bám: `Curve_Test(0, 2, 6, 0)`.
- **Phần B** (`curve_runs` > 0): 2 tiếng bíp → đặt **đuôi xe áp tường phẳng**, phía trước trống ~3×3 ô mỗi bên → che mắt IR trái. Xe tiến 30 mm, lùi chạm tường làm mốc, rồi `curve_runs` lần chạy hình vuông cua nối, mỗi lần về lùi chạm tường đo sai số. Che mắt lần nữa cho chiều phải. Chỉ đo cua: `Curve_Test(0, 2, 0, 5)`.
- Lấy dữ liệu: `motor_char_report.py` (bài 7, 8); in lại bằng `Curve_Test_Poll()`.

### 3.3 `Back_Align_Test(runs)` — lùi chạm tường sau
- Xe ở **tâm 1 ô**, tường sau lưng, mũi ra lối mở. 2 tiếng bíp; mỗi lần che mắt IR trái để chạy (được xoay / dời xe bằng tay trước).
- Lần 3k+1 giả lệch gyro ±`BACK_TEST_YAW_DEG`, lần 3k+2 tiến `BACK_TEST_POS_MM` trước (giả lệch vị trí). Ví dụ `Back_Align_Test(6)`.
- Dùng để đo `BACK_AXLE_TO_TAIL_MM`, `BACK_PUSH_DUTY`... Lấy dữ liệu: bài 9; in lại bằng `Straight_Test_Poll()`.

### 3.4 `Gyro_Wall_Test(reps)` — sai số MPU6500 với 1 tường
- Đuôi xe áp tường, trước mặt trống ~0.4 m. 2 tiếng bíp → che mắt IR trái. Xe lùi chạm tường làm mốc, đứng yên 10 s, rồi `reps` (1..3) lần × 180/360/540 °/s × trái/phải: ra 70 mm, quay đúng 1 vòng, về, lùi chạm tường đo gyro sai bao nhiêu. ~2 phút với `reps` = 3.
- Kết quả gợi ý `YAW_SCALE_LEFT/RIGHT`. Lấy dữ liệu: bài 10; in lại bằng `Straight_Test_Poll()`.

### 3.5 `Curve7_Single_Test(type, dir, speed_scale)` — thử một cung C²
- `type`: `CURVE_SS90`, `CURVE_SS180`, `CURVE_SD45`, `CURVE_DS45`, `CURVE_SD135`, `CURVE_DS135`, `CURVE_DD90`, `CURVE_SS90_WIDE`. `dir` +1 trái, −1 phải. `speed_scale` nhân tốc độ cung của `MPROF_BASE` (≤ 0.2 thì lấy 1.0).
- Đặt xe ở tâm ô (vào chéo: đúng vị trí đầu đoạn chéo). Che mắt IR trái; **không che thì sau 30 s xe vẫn tự chạy**.
- Chạy: đoạn thẳng vào → cung → đoạn thẳng ra, dừng. 2 bíp = xong, 3 bíp = hỏng.
- In 1 dòng `#CURVE7,...` qua HC-05: `ok`, `res`, `step` (1 vào, 2 cung, 3 ra), `err_exit`, `err_final`, `elat_max`, `slip`, `v_whl_max`.
- Đặt trong while để thử nhiều lần liên tiếp. Ví dụ `Curve7_Single_Test(CURVE_SD45, 1, 0.5f);`.

### 3.6 `Diag_Zigzag_Test(diag_steps, v_straight_mms, with_dd90)` — chuỗi chéo MODE 2
- Dùng `MPROF_RUN`. `with_dd90` 0: SD45 → chéo `diag_steps` bước → DS45. `with_dd90` 1: SD45 → chéo → DD90 → chéo → DS45. `v_straight_mms` ≤ 200 thì lấy 800.
- Bắt đầu như Curve7 (che mắt IR trái, hết 30 s tự chạy). In 1 dòng `#ZIGZAG,...` qua HC-05 (`ok`, `res`, `step`, `herr_final`, `pe_fixes`).
- Trình tự gợi ý (đã ghi trong `main.c`): `(4, 500, 0)` → `(4, 800, 0)` → `(4, 1200, 0)`; sạch 5/5 lượt rồi mới `(2, 600, 1)` → `(2, 900, 1)`.

### 3.7 `Wall_Scan_4Cells_Test(speed_mms)` — quét tường 4 ô
- Đuôi xe áp sát tường sau. Gửi 1 ký tự qua HC-05 hoặc che rồi bỏ tay khỏi mắt IR trái. Xe đi thẳng 720 mm bằng `MPROF_RUN`, ghi mỗi 2 ms (~2250 mẫu), dừng, 2 bíp.
- In qua HC-05: `#WALL_SCAN_BEGIN`, `#INFO,...`, CSV (thời gian, quãng, vận tốc, yaw, 4 ADC IR, cờ giữa ô), `#WALL_SCAN_END`. Mất vài phút ở 9600 baud. Không in lại được.
- `speed_mms` ≤ 0 → 400 mm/s.

### 3.8 `Max_Accel_Brake_Test()` — tăng tốc 4 m/s + phanh
- Sàn trống ≥ 2.2 m. Kích hoạt như Wall_Scan. 5 ô tăng tốc lên `MAX_PERF_TARGET_MMS` (4 m/s), 3 ô phanh về 0, PID MODE 2 + giữ hướng MPU6500. Có ngắt an toàn ở 2.2 m.
- Từ 11/12/2026 pha phanh hạ vận tốc tâm theo `MP->decel_mms2` của `MPROF_RUN` (4500 mm/s²) và phần lái theo `MP->diff_ramp_mms2` (8000), dòng `#INFO` in cả `ramp_mms2` và `decel_mms2`.
- In qua HC-05: `#MAX_PERF_BEGIN`, `#INFO,...` (v đỉnh, quãng phanh, `within_3cells`, gia tốc TB, `result`), CSV mỗi 2 ms, `#MAX_PERF_END`. Không in lại được.

### 3.9 `Maze_FullExplore_Loop_Test(speed_mms)` — dò toàn map, lặp vô hạn
- Đặt xe ở tâm ô bất kỳ trong mê cung. Kích hoạt như Wall_Scan. Dùng thông số MODE 1 (`MPROF_SEARCH`, điểm đọc `FE_SENSE_BEFORE_MM` 115 mm, tường trước theo mm `FE_FRONT_FAR_MM` / `FE_FRONT_NEAR_MM` 200 / 51 mm; lùi ép định kỳ `FE_ALIGN_EVERY_TURNS` = 0 tắt từ 11/12/2026; quên `FE_RECOVER_CELLS` 2 ô khi lỗi; 13/12/2026 đồng bộ với `MAZE_FRONT_NEAR_MM` / `MAZE_RECOVER_CELLS` của bộ giải). Dò xong 100 % ô liên thông: 2 bíp, quay đầu (+ Back_Align nếu có tường), lấy vị trí hiện tại làm gốc mới rồi dò tiếp.
- Gửi `q` qua HC-05 để dừng an toàn (`#FULL_EXPLORE_STOPPED`). `speed_mms` ≤ 0 → 800 mm/s.
- Bản đồ của bài này nằm trong vùng đệm test, **không** ghi Flash.

### 3.10 `Gyro_Spin_Calibrate(turns)` — hiệu chỉnh độ nhạy gyro bằng cách tự quay
- Xe cách tường 3–10 cm, mũi hướng vào tường (hoặc trong 1 ô mê cung). Gửi 1 ký tự qua HC-05. Xe quay trái `turns` vòng (2..10), tìm đỉnh IR mỗi vòng, tính `YAW_SCALE` + `TRACK_WIDTH` hiệu dụng, **áp dụng ngay vào RAM** rồi quay về hướng ban đầu.
- In báo cáo qua HC-05, có dòng `Chep vao pid.h: #define YAW_SCALE ...`. Muốn giữ thì chép tay vào `pid.h`.

### 3.11 `MPU6500_Test(temp_seconds)` — nhiễu IMU + trôi bias theo nhiệt
- **Kê bánh lên** (bước 3 bánh quay ~2.5 s). Xe đứng yên tuyệt đối, kể cả lúc khởi động (hiệu chỉnh gyro).
- Đo nhiễu khi tắt PWM / PWM băm xung / bánh quay, rồi theo dõi bias gyro `temp_seconds` giây (0 = bỏ qua, tối đa `MPU_TEMP_LOG_MAX` = 600). Ví dụ `MPU6500_Test(60)`.
- Xong phanh, chờ USB rồi in báo cáo văn bản (đọc bằng terminal cổng COM USB).

### 3.12 `Motor_Char_Sequence(tests)` — đặc tính động cơ
- Xem đầy đủ ở `motor-characterization.md`. Chọn bài: `CHAR_RUN_STAND` (1–3, xe trên giá kê), `CHAR_RUN_FLOOR` (4–5, trên sàn, chừa ≥ 1 m), `CHAR_RUN_ALL` (bê xe xuống sàn trong lúc chờ trước bài 4), hoặc ghép `CHAR_RUN_SWEEP | CHAR_RUN_PID`...
- Mỗi bài chờ 5 s, còi 0.3 s đầu/cuối. Xong chờ USB, in CSV. Cần `Motor_Char_Poll()` trong while để in lại.
- Hệ số đề xuất chỉ nạp vào RAM; chép tay vào `pid.c` sau khi xem báo cáo.

### 3.13 Bài cũ (`APP_OLD_TESTS` 1)
Viết cho động cơ cũ, giữ lại để tham khảo: `PID_Test(print_raw)` (+ `print_SpeedPID()` trong while), `Rectangle_Test(length, width)` (đi hình chữ nhật quay phải, in USB), `Smooth_Turn_Test(dir, cells, v_max, print_log)` (1 cua 90° từ tâm ô, in HC-05).

### 3.13b `IR_Settle_Test(d_max_us, step_us, reps)` — thời gian ổn định mắt IR (12/12/2026, `hw_tests.c`)
- Đo thời gian ổn định mắt thu sau khi bật / tắt LED phát: quét độ trễ đổi LED → ADC lấy mẫu từ 0 tới `d_max_us` (bước `step_us`, mỗi điểm `reps` lần; 0 = mặc định 1000 / 10 / 32, `d_max` tối đa 1000).
- Xe đứng yên, đặt vật cản trước các mắt **không bão hòa** (mắt trước < ~3800: tường trước ~8–10 cm). Chờ 1 ký tự UART rồi đo ~40 s, in CSV + tóm tắt qua HC-05. Gọi trong `while(1)` để đo lại ở vị trí khác; nên dùng bản test (`APP_MAZE` 0).
- Kết quả đã dùng để quyết định: phép trừ nền 2 nhịp (tắt LED đo nền) **bị bỏ theo yêu cầu người dùng**, LED phát luôn bật. Mắt thu ổn định sau 0,35–0,6 ms: là cơ sở cho bộ lọc IR lấy nhiều mẫu 13/12/2026 (trễ ~2,5–3 ms).
- 13/12/2026: bài đọc lượt quét vừa xong bằng `ADC_IR_LatestSet()` (theo bộ đếm DMA), vì `adc_value[]` nay là trung bình khối 2 ms do `IR_Tick` ghi trong ngắt (ngắt đang tắt khi đo nên không cập nhật).

### 3.14 In liên tục
- `print_LED()`: 4 giá trị ADC IR + mm của mắt bên, qua HC-05, có `HAL_Delay(20)` mỗi lần. Dùng khi đo lại bảng IR.
- `print_mpu6500()`: góc, gyro, gia tốc, nhiệt, cờ nhấc... qua HC-05, có dòng tiêu đề mỗi 50 dòng. Cần IMU sẵn sàng.

## 4. Vùng RAM dùng chung — điều cần biết khi đổi bài

- Mọi bài ghi log dùng **một** mảng tĩnh trong `hw_tests.c` (`HWT_BUF_BYTES`, ~80 KB khi bật cả `APP_TEST_MOTION`; nhỏ hơn nếu tắt bớt nhóm). Bài nào chạy sau thì xóa dữ liệu của bài trước.
- Hàm in lại (`Straight_Test_Poll`, `Curve_Test_Poll`, `Motor_Char_Poll`) chỉ in khi vùng đệm **vẫn là của bài đó**. Nếu sau `Straight_Test` bạn gọi `Curve7_Single_Test` hay bài khác thì `Straight_Test_Poll` không in gì nữa, vì số cũ đã bị ghi đè.
- `Straight_Test`, `Curve_Test`, `Back_Align_Test`, `Gyro_Wall_Test` cùng một "chủ" (`HWT_OWNER_ST`), nên `Straight_Test_Poll()` và `Curve_Test_Poll()` là một: in lại kết quả của bài nào trong 4 bài này chạy gần nhất.
- Bài in qua HC-05 (Curve7, Diag_Zigzag, Wall_Scan, Max_Accel, Gyro_Spin) không có hàm in lại: giữ terminal mở và lưu log trước khi chạy.
- Thêm bài mới cần ghi RAM: mượn bằng `HwTest_BufAcquire(owner, bytes)`, gắn con trỏ + cờ ghi cho ngắt trong `__disable_irq()/__enable_irq()`, in xong gỡ con trỏ, rồi `HwTest_BufRelease(owner)` nếu không có `_Poll`. Đặt `HWT_ASSERT_FITS(type, count)` ở chỗ mượn để lúc dịch kiểm vùng đệm đủ lớn.

## 5. Lỗi thường gặp

| Hiện tượng | Nguyên nhân / cách xử lý |
|---|---|
| `LOI: dong co bi khoa (CubeMX) hoac IMU chua san sang` | IMU không khởi động (đèn PB14 tắt), hoặc đang build `APP_MAZE` 1 mà HSM chưa hiệu chỉnh IMU; hoặc chân PB0/PA3 không ở chế độ AF timer (`motor_hw_ok` = 0). Test ở `APP_MAZE` 0, kiểm tra dây IMU. |
| Xe kêu 3 tiếng ngắn rồi bỏ lần chạy | Xe còn bị coi là "đang nhấc". Đặt xe phẳng, bỏ tay ra, chờ ~1 s. |
| Bài chạy lại liên tục ngay sau khi in | Bài đặt **trong** `while (1)`. Chuyển lên trước `while`. |
| Script không nhận được gì | Cáp USB chưa cắm hoặc sai cổng (`--port COMx`). Xe chờ máy tính mở cổng mới in, nên có thể cắm sau khi chạy xong. Nếu đã gọi bài khác sau đó thì dữ liệu đã mất (§4). |
| Gọi hàm trong `while` của bản `APP_MAZE` 1 mà xe không chạy | Các bài dùng API chặn (`Straight_Test`, `Curve_Test`, `Back_Align_Test`, `Motor_Char_Sequence`, `Gyro_Spin_Calibrate`, `MPU6500_Test`) không mượn ngắt TIM9, nên HSM ghi đè lệnh. Build `APP_MAZE` 0. |
| Build lỗi `undefined reference` sau khi thêm file `.c` | Cần tạo lại makefile (build 1 lần trong CubeIDE, hoặc headless build), xem `CLAUDE.md`. |
