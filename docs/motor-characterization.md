# Đo đặc tính động cơ mới và PID vận tốc

Áp dụng cho động cơ thay ngày 29/11/2026: động cơ 6 V, pin 2S đầy 8,3 V; từ 01/12/2026 đổi encoder sang chế độ **`TIM_ENCODERMODE_TI12`** (**140** đếm / vòng bánh; trước 01/12 là 70 ở `TI1`). Công cụ gồm:

- **Firmware:** [motor_char.c](../Core/Src/motor_char.c) / [motor_char.h](../Core/Inc/motor_char.h).
  - Bật nguồn là xe tự chạy nối tiếp bài 1 → 5. Lúc chạy chỉ ghi mẫu vào RAM, không in gì.
  - Xong thì dừng động cơ, chờ máy tính mở cổng COM ảo của USB (USB OTG FS, lớp CDC, chân PA11 / PA12), rồi in toàn bộ dạng CSV.
  - Không dùng UART / HC-05.
- **Máy tính:** [tools/motor_char_report.py](../tools/motor_char_report.py).
  - Nhận CSV qua cổng COM USB và tính lại từ số đếm encoder thô.
  - Tái tạo vòng PID của firmware để kiểm, rồi xuất trang HTML có đồ thị.
  - Chỉ cần Python 3 + pyserial; không cần numpy / matplotlib.

Mọi số liệu ban đầu của bài 1–5 được đo thật ngày 29–30/11/2026 ([motor-data/README.md](motor-data/README.md)); các bài kiểm tra mở rộng (bài 6–10)
cập nhật tiếp ngày 30/11/2026. Số liệu ở mục 8 là của mô hình mô phỏng lúc dựng công cụ, không phải của xe.

## 1. Thay đổi firmware đi kèm

| Thay đổi | Giá trị | Lý do |
| :--- | :--- | :--- |
| `ENCODER_CPR` & chế độ encoder | **140** ở **`TI12`** (`MX_TIM2/3_Init`, `IC1/2Filter`: TIM2 = 5/5, TIM3 = 5/0; trước 01/12 là 70 ở `TI1`; cũ 700) | Đổi từ 01/12/2026 để tăng gấp đôi độ phân giải (`0,656 / 0,651 mm/đếm`), xác nhận ở lần đo `09:59` |
| `PWM_MAX` | **3000** = `PWM_PERIOD` (full áp pin 8,3 V từ 04/12/2026; trước đó 2168 = 3000 × 6 / 8,3) | Bỏ giới hạn 6 V (`MOTOR_RATED_V = MOTOR_SUPPLY_V`) để khai thác tối đa công suất động cơ; bài đo Lần 5–10 và `Max_Accel_Brake_Test` chạy ở mức này |
| `PWM_PERIOD` | `PWM_ARR` + 1 = 3000 | Giữ tách riêng khỏi `PWM_MAX` để kiểu chạy / phanh luôn đúng |
| Đo vận tốc (`Motor_Speed_Control` / `Motor_Sensors_Update`) | Quãng đường `SPEED_WIN_TICKS` = 10 chu kỳ (20 ms) / thời gian, rồi lọc `SPEED_LPF_ALPHA` 0,3 | Với 140 đếm / vòng, 1 đếm trong 2 ms ≈ **328 mm/s** và trên cửa sổ 20 ms là **~33 mm/s** (giảm 1/2 nhiễu lượng tử so với `70` đếm = 66 mm/s ở cửa sổ 20 ms) |
| `PID_TypeDef.Ks_rev` & `Ff_Duty` (cập nhật 11/12/2026) | `Ks_rev` dùng khi `setpoint < 0` (`0` = dùng `Ks`; `pid_speed_left.Ks_rev` đã hạ `425,0 → 0,0` sau Lần 11 kê bánh; Lần 12 trên sàn xác nhận giữ 0) | Bù ma sát chiều lùi bánh trái khi cần; `motor_char.c` hỗ trợ `Ff_Duty` chiều lùi, thêm `Char_ApplySweepFF()` nạp `Ks/Kf` không tải từ bài 2 trước khi chạy bài 4, và xuất `#CH_PARAM,KSR_L/R` |
| `app_config.h`, `test_override_isr` & `main.c` (cập nhật 13/12/2026) | Cấu hình hiện hành: **`APP_MAZE = 1`**, **`APP_TESTS = 0`** (bản thi đấu, `main.c` chạy `Robot_MainExecute()`; bài đo động cơ không được biên dịch). Để đo: build bản test `APP_MAZE = 0` (mặc định `APP_TESTS = 1`, `APP_TEST_MOTOR_CHAR = 1`) và gọi `Motor_Char_Sequence(CHAR_RUN_STAND)` + `Motor_Char_Poll()`. `Motor_Char_Sequence` tự bật `test_override_isr = 1` (kiểm qua `TEST_OVR_ACTIVE()`) và gọi `MPU6500_Setup()` nếu `imu_ready == 0` | Muốn chạy bài đo `motor_char` chỉ cần đảm bảo `APP_TEST_MOTOR_CHAR = 1` và gọi `Motor_Char_Sequence(...)` + `Motor_Char_Poll()` trong [main.c](../Core/Src/main.c) (xem thêm [hw-tests-guide.md](hw-tests-guide.md)) |
| `main.c`: `CDC_WriteWait()` | In khối lớn qua USB không mất dòng | `CDC_Print` bỏ dòng khi máy tính đọc chậm 20 ms, và `CDC_Transmit_FS` gửi trễ từ bộ đệm của người gọi: hàm mới chờ gói trước xong rồi mới chép vào bộ đệm riêng |
| `usbd_cdc_if.c` (khối USER CODE) | `cdc_rx_count` | Đếm byte máy tính gửi xuống: gửi 1 ký tự = xin in lại |
| `pid.c` & `hw_tests.c` | `Motor_EncoderCounts()`, `HwTest_BufAcquire(HWT_OWNER_MOTOR_CHAR, ...)` | Log dùng đúng số đếm `Motor_Speed_Tick` vừa đọc; từ `63c237b` (11/12/2026) dùng vùng đệm RAM chung `hwt_buf` trong `hw_tests.c` (thay `Spin_BorrowBuffer` cũ), vẫn giữ đủ 4650 mẫu cho cả 5 bài |

So sánh cách đo vận tốc (tính lượng tử, bánh quay đều; chưa đo trên xe):

| Cách đo | Nhiễu (độ lệch chuẩn) | Trễ trung bình |
| :--- | :--- | :--- |
| Hiệu 1 chu kỳ + lọc 0,3 (như động cơ cũ) | 51–65 mm/s | 4,7 ms |
| Cửa sổ 5 + lọc 0,3 | 18–36 mm/s | 8,7 ms |
| **Cửa sổ 10 + lọc 0,3 (đang dùng)** | 8–23 mm/s | 13,7 ms |
| Cửa sổ 20, không lọc | 6–16 mm/s | 19 ms |

Trên mô hình kín vòng (mục 8), so theo cửa sổ:
- cửa sổ 20: PID vọt lố 45–55 %;
- cửa sổ 1: bám tốt nhất, nhưng PWM rung 77–82 mỗi chu kỳ;
- cửa sổ 5 / 10: sai số RMS 10–11 / 15 mm/s, PWM rung 15–16 / 8–9.

Nếu đo thật thấy PID chậm, thử 5.

## 2. Chuẩn bị

- Nạp firmware hiện tại. Pin sạc đầy (Kf tỉ lệ nghịch với điện áp pin: đo ở pin khác thì hệ số khác).
- Cần một **giá kê** để 2 bánh quay tự do, và một khoảng **sàn phẳng ≥ 1,5 m** đường thẳng phía trước, không có tường gần
  (bài 4 chạy hở vòng nên xe có thể lệch hướng).
- **Đặt xe lên giá kê rồi mới bật nguồn**, xe nằm yên: hiệu chỉnh gyro lúc khởi động cần xe đứng yên. Bài 1–3 làm trên
  giá kê.
- Không cần cắm USB lúc chạy. Cắm sau khi nghe tiếng còi cuối cùng cũng được: dữ liệu nằm trong RAM tới lúc tắt nguồn.

## 3. Trình tự tự động

Tham số của `Motor_Char_Sequence(tests)` chọn bài nào chạy (bit k − 1 = bài k). Bài tắt thì bỏ hẳn: không chờ, không
còi, không có trong CSV. Các bài được bật vẫn chạy theo thứ tự 1 → 5.

| Tham số | Bài | Đặt xe |
| :--- | :--- | :--- |
| `CHAR_RUN_STAND` | 1, 2, 3 | Trên giá kê cả lượt (dùng trong lượt 1–3) |
| `CHAR_RUN_FLOOR` | 4, 5 | Trên sàn cả lượt (dùng trong lượt 4) |
| `CHAR_RUN_ALL` | 1 → 5 | Bật nguồn trên giá kê, bê xuống sàn trong 5 s chờ trước bài 4 |
| Ghép từng bài, ví dụ `CHAR_RUN_SWEEP \| CHAR_RUN_PID` | Tùy chọn | Theo bài |

Hệ số đề xuất chỉ sống trong RAM của lượt đang chạy. Chạy riêng `CHAR_RUN_FLOOR` thì bài 5 không có số của bài 2, nên
dùng trực tiếp hệ số đang biên dịch trong `pid.c` (từ 05/12/2026 là bộ chạy sàn **Lần 8** ở full 8,3 V `PWM_MAX = 3000`:
`Ks 350/270, Ks_rev 425/0, Kf 0,509/0,505, Ka 0,292/0,223, Kp 5,09/5,05, Ki 6,21/8,02`). Cách làm khi tách 2 lượt từ đầu:
1. Chạy `CHAR_RUN_STAND`.
2. Chép Ks, Kf (bài 2) và Ka = Kf × tau, Kp, Ki (bài 3) trong phần đề xuất in sau bài 3 vào `pid.c`, rồi nạp lại.
3. Chạy `CHAR_RUN_FLOOR`. Bài 5 lúc đó dùng hệ số vừa chép, và in đề xuất mới với Ks, Kf có tải.

Sơ đồ dưới đây là lượt đầy đủ (`CHAR_RUN_ALL`).

```mermaid
flowchart TD
    A["Bật nguồn, xe trên giá kê: hiệu chỉnh gyro"] --> P1["Chờ 5 s"]
    P1 --> T1["Còi 0,3 s. Bài 1: quay tay mỗi bánh 10 vòng trong 15 s. Còi 0,3 s"]
    T1 --> P2["Chờ 5 s"]
    P2 --> T2["Còi. Bài 2: quét PWM, kê bánh, khoảng 14,4 s. Còi"]
    T2 --> P3["Chờ 5 s"]
    P3 --> T3["Còi. Bài 3: bước PWM, kê bánh, khoảng 1,6 s. Còi"]
    T3 --> P4["Chờ 5 s: BÊ XE XUỐNG SÀN, bỏ tay ra"]
    P4 --> W4{"IMU còn báo xe bị nhấc?"}
    W4 -->|"có, chờ tối đa 15 s"| W4
    W4 -->|"không"| T4["Còi. Bài 4: bước PWM trên sàn, 2 bánh nhắm 400 rồi 900 mm/s, khoảng 1 m. Còi"]
    W4 -->|"quá 15 s"| SK["3 tiếng bíp ngắn: bỏ bài"]
    T4 --> P5["Chờ 5 s, nạp hệ số đề xuất từ bài 2 và 4"]
    SK --> P5
    P5 --> T5["Còi. Bài 5: PID vận tốc trên sàn, khoảng 2,85 s. Còi"]
    T5 --> D["Dừng động cơ, chờ máy tính mở cổng COM USB, in CSV"]
    D --> Q["Máy tính gửi 1 ký tự: in lại"]
```

| Tín hiệu còi | Nghĩa |
| :--- | :--- |
| 1 tiếng 0,3 s | Bắt đầu một bài (tay phải rời xe; bài 1: bắt đầu quay tay) |
| 1 tiếng 0,3 s sau khi chạy xong | Hết bài, bắt đầu 5 s chuẩn bị cho bài sau |
| 3 tiếng 0,1 s | Bỏ bài: hết 5 s chuẩn bị + 15 s chờ mà IMU vẫn báo xe bị nhấc / không nằm yên |

- Bê xe làm IMU khoá động cơ ("bị nhấc"). Sau khi đặt xuống, xe phải nằm yên khoảng 1 s mới mở khoá. Nếu bê lâu hơn
  5 s, bài 4 tự chờ thêm (tối đa 15 s) chứ không chạy ngay khi xe còn trên tay.
- Toàn bộ trình tự khoảng 70 s (mô phỏng: 66,5 s nếu bê xe mất 7 s). Chỉ bài 1–3: khoảng 48 s; chỉ bài 4–5: khoảng 16 s.
- Bài 5 dùng hệ số **đề xuất** tính từ bài 2 (Ks, Kf không tải) và bài 4 (tau trên sàn; bài 4 bị bỏ thì tau từ bài 3), đặt `Ks_rev = 0`.
  Khi chạy `CHAR_RUN_FLOOR` (không có bài 2), bài 5 dùng trực tiếp hệ số đang đặt trong `pid.c`. **Cảnh báo (01/12/2026):** với bộ `Kp = 10·Kf` và `Ka` sàn hiện tại trong `pid.c`, mô phỏng cho thấy **trên giá kê sát ngưỡng mất ổn định (PM 0–8°, vọt lố 53–82 %)** → tuyệt đối không chạy bài 5 trên giá kê với `CHAR_AUTO_GAINS = 0` (chỉ chạy bài 1–3 bằng `CHAR_RUN_STAND`).

## 4. Các bài đo

### Bài 1 – Encoder (quay tay, kê bánh)

Động cơ thả trôi (cả 2 chân mức 0) trong `CHAR_ENC_TIME_MS` (15 s), ghi 1 mẫu / 100 ms. Đánh dấu 1 điểm trên mỗi bánh,
quay đúng 10 vòng theo chiều chạy tới giữa 2 tiếng còi.

| Kết quả in ra | Kết luận |
| :--- | :--- |
| ~1400 đếm | Đúng với `TIM_ENCODERMODE_TI12` và `ENCODER_CPR` = **140** (từ 01/12/2026) |
| ~700 đếm | Tương ứng `TI1` (`ENCODER_CPR` = 70 trước 01/12/2026) hoặc 1 kênh chưa nối |
| ~−1400 (hoặc ~−700) đếm | Ngược dấu: đổi `ENC_*_SIGN` |

### Bài 2 – Quét PWM (kê bánh)

Chương trình (log 20 ms, ~14,4 s):
1. Phanh 0,2 s.
2. Dốc duty 0 → 50 % `PWM_MAX` trong 1,5 s, rồi dốc về 0.
3. 10 mức `PWM_MAX` × k / 10 chiều tới, mỗi mức 0,5 s.
4. Phanh, rồi 10 mức chiều lùi, rồi phanh.

In ra:
- **Ma sát:** duty lúc bánh bắt đầu quay (đếm đầu tiên, kèm điều kiện 100 ms sau đã đi ≥ 3 đếm) và duty cuối cùng bánh còn quay khi dốc xuống.
- **Bảng xác lập:** duty – điện áp – vận tốc xác lập (số đếm của nửa sau mỗi mức) – tỉ lệ phải / trái.
- **Khớp:** duty = Ks + Kf × |v| cho mỗi chiều, và vận tốc ở `PWM_MAX`.

Kê bánh là **không tải**: Ks, Kf, vận tốc tối đa trên sàn sẽ khác (Ks lớn hơn).

### Bài 3 / 4 – Bước PWM (kê bánh / trên sàn)

Chương trình (log 2 ms):
- **Bài 3:** phanh 0,3 s (mốc gia tốc kế lúc đứng yên) → duty 50 % `PWM_MAX` 0,4 s → phanh 0,2 s → duty 100 % 0,4 s → phanh 0,3 s.
- **Bài 4 (cập nhật cho sàn 1 m ngày 04/12/2026):** bước 1, 2 là `CHAR_STEP_FLOOR_MMS1` / `_MMS2` = **350 / 750 mm/s** (trước 400 / 900 mm/s).
  - **Duty riêng mỗi bánh:** duty = feedforward `Ks + Kf·v` (nếu đã chạy bài 2 trước đó, `Char_ApplySweepFF()` nạp sẵn `Ks/Kf` không tải vào `pid.c` trước khi chạy bài 4). Vẫn là bước hở vòng, không có phản hồi, nên tau đo được là của động cơ + xe.
  - **Thời gian và quãng:** mỗi bước tối đa `CHAR_STEP_HOLD_MS` = **900 ms**, dừng sớm khi đi được `CHAR_STEP_DIST_MM` (**350 mm**, trước 500 mm); phanh 0,4 / 0,5 s.
- **An toàn (bài 4):** đi tổng quá `CHAR_FLOOR_MAX_MM` (**850 mm**, trước 1200 mm), hoặc mắt trước gần hơn `CHAR_WALL_STOP_MM` (**70 mm** mũi xe – tường theo `IR_F_MM`, 12/12/2026; trước là ngưỡng IR), thì phanh và hủy.

In ra cho mỗi bước, mỗi bánh:
- thời điểm có đếm đầu tiên;
- vận tốc cuối, và đã ổn định chưa (100 ms cuối so với 100 ms trước đó, sai < max(3 %, 2 đếm));
- t10 / t50 / t63 / t90;
- **tau**: khớp đường thẳng x(t) = v_ss × (t − tau) trên 1/3 cuối đoạn. Đây là hằng số thời gian hiệu dụng, gồm cả trễ và
  đoạn bị giới hạn bám đường. Không lấy theo mốc 63 %, vì nhiễu 1 đếm làm vận tốc vượt mốc sớm;
- gia tốc trung bình 0–50 % và 10–90 %, gia tốc lớn nhất (khớp parabol trên cửa sổ 80 ms trượt), v / tau;
- phanh: vận tốc lúc phanh, thời gian và quãng đường tới lúc dừng, gia tốc hãm trung bình v² / 2d;
- đỉnh gia tốc kế (trục chip X/Y so với lúc đứng yên) lúc tăng tốc và lúc phanh;
- bài 4: quãng đường từng bước, hướng xe thay đổi bao nhiêu (hở vòng nên lệch nhiều = 2 bánh khác nhau).

### Bài 5 – PID vận tốc (trên sàn)

Chương trình (log 2 ms, ~2,85 s): `Motor_SetSpeed` cả 2 bánh qua các mức `CHAR_PID_SPEEDS` = 200, 400, 600, 300, 0,
−300, 0 mm/s, mỗi mức 350 ms, đổi mức theo ramp `MAX_ACCEL_MMS2`. Vận tốc bị kẹp ở `MAX_SPEED_MMS`.

In ra mỗi mức, mỗi bánh (đo bằng vận tốc encoder cửa sổ 40 ms giữa, **1 đếm ≈ 16 mm/s** với `ENCODER_CPR = 140`; trước 01/12 là 33 mm/s với 70 đếm/vòng):

| Cột | Nghĩa |
| :--- | :--- |
| `t_len` | Thời gian tới 90 % bước |
| `Vot_lo` | % vượt quá đích theo chiều đang đổi |
| `t_od` | Thời gian vào hẳn ±`CHAR_SETTLE_BAND_MMS` (40 mm/s) |
| `Sai_so` | Sai số trung bình nửa sau (từ số đếm, chính xác) |
| `Dao_dong` | Độ lệch chuẩn nửa sau, gồm cả nhiễu lượng tử ~7–16 mm/s |
| `Bam_max` | \|đặt (sau ramp) − đo\| lớn nhất |
| `PWM_TB`, `PWM_max` | PWM trung bình nửa sau, lớn nhất (`BAO HOA` nếu chạm `PWM_MAX`) |

Cuối bảng: khớp PWM xác lập = Ks + Kf × v (có tải) trên các mức chạy tới không bão hòa.

### Hệ số đề xuất (in cuối mỗi bài)

- **Ks, Kf:** từ bài 5 (có tải) nếu đã chạy; chưa có thì từ bài 2 (không tải).
- **tau:** từ bài 4, hoặc bài 3 nếu chưa có bài 4.
- **Công thức đề xuất trong `motor_char.c`:** `Ks_rev = 0` (`Char_ApplySuggested`), Ka = Kf × tau, Kp = `CHAR_KP_PER_KF` × Kf (3 từ 30/11/2026; bộ cũ đã kiểm trên xe là 1), Ki = `CHAR_KI_PER_KF` (1) × Kf / tau.
  Riêng bộ chạy sàn thực tế trong `pid.c` (Lần 8 ngày 05/12/2026, `ENCODER_CPR = 140`, full 8,3 V `PWM_MAX = 3000`) đặt `Ks 350/270`, `Ks_rev 425/0`, `Kf 0,509/0,505`, `Ka 0,292/0,223`, `Kp 5,09/5,05`, `Ki 6,21/8,02`. Chi tiết: [motor-data/README.md](motor-data/README.md).
- **Cách dùng:** đề xuất in sau bài 5 dùng Ks, Kf có tải: chép vào `pid_speed_left` / `pid_speed_right` trong `pid.c`, rồi chạy lại trình tự để kiểm (lưu ý chỉ chạy bài 5 trên sàn, không chạy trên giá kê khi dùng bộ `10·Kf`).

## 5. CSV và báo cáo máy tính

```
python tools/motor_char_report.py --port COM5      # COM5 = cổng COM ảo USB của xe (xem Device Manager)
python tools/motor_char_report.py tools/logs/char_20261129_*.txt          # tạo lại báo cáo từ file đã lưu
python tools/motor_char_report.py a.txt b.txt --compare                    # so sánh nhiều lần đo
```

Khi nhận qua `--port`:
- Nếu xe đang chạy bài, script chờ. Xe chạy xong thì tự in khi thấy cổng mở.
- Nếu xe đã in xong từ trước (đang ở `Motor_Char_Poll`), sau 5 s không nhận gì script gửi `d` để xin in lại.
- Script lưu `tools/logs/char_<giờ>.txt` (thư mục này bị git bỏ qua) và tạo file `.html` cùng tên.
- Cùng script đọc được các bài test mở rộng trong `pid.c` (cập nhật 30/11/2026):
  - Bài 6 (`#CH_BEGIN,6`): `Straight_Test` đi thẳng tốc độ cao (bảng `ST_SUM`, đồ thị lệch hướng và PWM so với ngưỡng `PWM_MAX − 200` = `2800`, trước 04/12 là `1968`).
  - Bài 7–8 (`#CH_BEGIN,7`, `#CH_BEGIN,8`): `Curve_Test` đo độ bám + độ chính xác cua cong (đồ thị gia tốc kế hiệu chỉnh so với `v × gyro`, lệch hướng, PWM, quỹ đạo odometry).
  - Bài 9 (`#CH_BEGIN,9`): `Back_Align_Test` lùi áp tường sau (bảng lặp lại chạm giả, thời gian ép, góc xoay và ước lượng `BACK_AXLE_TO_TAIL_MM`).
  - Bài 10 (`#CH_BEGIN,10`): `Gyro_Wall_Test` đo sai số `YAW_SCALE` và trôi gyro chỉ với 1 tường phẳng.

Cấu trúc bản in:
- **Đầu bản in:** `#CH_ALL,<số bài>,<mẫu đã dùng>,<sức chứa>,<tests>` (`tests` ví dụ `0x07` cho `CHAR_RUN_STAND`).
- **Mỗi bài một khối:**
  - `#CH_BEGIN,<bài>,<tên>`;
  - các dòng `#CH_PARAM,<tên>,<giá trị>`: hằng số firmware và hệ số PID **lúc đo bài đó** (từ 01/12/2026 gồm thêm **`KSR_L` và `KSR_R`** cho `Ks_rev`, cả `St_DumpAll` trong `hw_tests_motion.inc` cũng xuất 2 dòng này; từ 12/12/2026 thêm `USE_VEL_OBSERVER` (cả `motor_char.c`), `USE_SLIP_GUARD` và `DIAG_FRONT_AVOID` để so A/B); `GAINS_SUGGESTED` 0 / 1 / 2 = hệ số `pid.c` / đề xuất với tau bài 4 / tau bài 3;
  - các dòng `#CH_SEG,<đoạn>,<loại>,<cờ>,<a>,<b>,<chu kỳ>`;
  - tóm tắt;
  - `CH_COLS`, rồi các mẫu `CH,...`;
  - `#CH_END,<số mẫu>,<tổng kiểm tra>`.
- **Cuối bản in:** `#CH_ALL_END`.

| Cột | Ý nghĩa |
| :--- | :--- |
| `t_ms`, `seg` | Thời gian từ lúc bắt đầu bài, đoạn chương trình |
| `cnt_l`, `cnt_r` | Số đếm encoder từ đầu bài (đã nhân `ENC_*_SIGN`), đúng số `Motor_Speed_Tick` dùng |
| `pwm_l`, `pwm_r` | Duty xuất cho chu kỳ 2 ms **tiếp theo** |
| `ref` | Vận tốc đặt sau ramp (2 bánh như nhau; 0 khi hở vòng) |
| `ax`, `ay` | (Gia tốc kế thô − mốc đầu bài) / `CHAR_IMU_DIV` (32): 7,8 mg / đơn vị, kẹp ±1 g, trục chip |
| `gz` | Vận tốc góc gyro × 10 (°/s) |
| `flags` | 1 = xe bị khóa, 2 = đã hủy |

Vận tốc PID thấy và khâu I **không ghi** (để cả 5 bài vừa RAM: 16 byte / mẫu, ~4500 mẫu). Script tính lại chúng bằng
cách chạy đúng vòng vận tốc của `pid.c` từng chu kỳ 2 ms:
- **Các bước:** cửa sổ vận tốc, ramp, `PID_Compute` với Ks / Kf / Ka / Kp / Ki / **KSR** (dùng `KSR` khi `ref < 0` nếu `KSR > 0`, mới 01/12/2026) lúc đo, chống bão hòa, `Wheel_PID`.
- **Tự kiểm:** so PWM tái tạo với PWM xe ghi và in độ lệch. Lệch lớn nghĩa là bản tái tạo (và các đường P / I / FF vẽ ra) không tin được.

Trang HTML có 1 mục cho mỗi bài.
- **Bài 1:** chỉ có đồ thị số vòng.
- **Bài 2–5 (9 đồ thị):**
  1. vận tốc đặt / encoder / PID thấy;
  2. gia tốc (encoder, kèm dải ±2σ nhiễu lượng tử; tâm xe: encoder so với gia tốc kế theo trục chạy);
  3. jerk (kèm dải nhiễu);
  4. PWM theo vận tốc, kèm đường khớp;
  5. vận tốc bánh trái theo bánh phải;
  6. sai số vận tốc;
  7. quãng đường;
  8. PWM = FF + P + I;
  9. vận tốc góc encoder so với gyro.

Cách tính trong script:
- **Từ encoder:** vận tốc / gia tốc / jerk là đạo hàm Savitzky-Golay của quãng đường trên cửa sổ 40 / 80 / 160 ms (log 20 ms của bài 2: 100 / 100 / 180 ms). Cửa sổ dài thì đỉnh ngắn bị thấp đi.
- **Từ gia tốc kế:** trục chạy tìm bằng phương có phương sai lớn nhất của (ax, ay) lúc tăng tốc / phanh mạnh, dấu theo encoder. Tỉ số gia tốc encoder / gia tốc kế ≈ 1 khi bánh không trượt; lệch ±10 % là do nhiễu. Chỉ có ở bài 4, 5.

## 6. Từ số đo tới thông số firmware

Số liệu đã đo (lần 1–4 ngày 29–30/11/2026, 3 lần `CHAR_RUN_STAND` ngày 01/12/2026 và lần 5 full áp `8,3 V / PWM_MAX = 3000` ngày 04/12/2026) và quá trình cập nhật hệ số: [motor-data/README.md](motor-data/README.md).
Ngày 30/11/2026, hệ số PID trong `pid.c` đã chuyển sang **bộ chạy sàn** từ lần đo 4 (bổ sung thêm FF quay `ROT_*` và
`YAW_SCALE = 1,0016f` sau các lượt chạy thử `Gyro_Wall_Test` và `Curve_Test` ngày 30/11/2026). Tới **01/12/2026**, chuyển encoder sang `TI12` (`140` đếm/vòng), nâng `Kp = 10·Kf`, `Ka = 0,7·Kf·tau_sàn` và thêm `Ks_rev = 600` cho bánh trái (mới kiểm trong mô phỏng `charsim`). Tới **04–05/12/2026**, bỏ giới hạn điện áp 6 V (`PWM_MAX = PWM_PERIOD = 3000`), cập nhật `Motor_Char_Sequence` tự nạp `Ks/Kf` từ bài 2 cho bài 4, đo kê bánh lần 5–7 (`~5,5 m/s`, `tau = 63 / 63 ms`) và đo trên sàn 1 m lần 8 (`tau` sàn **`274 / 277 ms`**, khớp sàn **`300 + 0,5877·v`** / **`259 + 0,5455·v`**, RMS **`18,6 / 18,0 mm/s`**).

| Thông số | Lấy từ | Ghi chú |
| :--- | :--- | :--- |
| `ENCODER_CPR` | Bài 1 | |
| `WHEEL_DIAMETER_L` / `_R` | `Wall_Scan_4Cells_Test` (khoảng cách 2 cạnh tường đã biết) hoặc `Straight_Test` + thước | Đã đo 12/12/2026: **28,30 mm** cả 2 bánh (quãng encoder 381,6 mm ứng với 360 mm thật); trước giữ số bánh cũ 29,24 / 29,03 |
| Ks, Kf, Ka, Kp, Ki (`pid.c`) | Đề xuất in sau bài 5 (Ks, Kf có tải), kiểm lại bằng một lượt nữa | |
| `MAX_SPEED_MMS`, `CURVE_WHEEL_MAX_MMS` | Vận tốc ở `PWM_MAX` trên sàn (bài 4 bước 100 % nếu đủ dài, hoặc bài 5 với mức cao) | Chừa phần PWM cho PID và sửa hướng (`STRAIGHT_PWM_HEADROOM`) |
| `MAX_ACCEL_MMS2`, `CURVE_A_WHEEL_MAX_MMS2` | Gia tốc lớn nhất trên sàn (bài 4) | Chừa dư; gia tốc kế ≪ encoder là bánh trượt |
| `MOVE_DECEL_MMS2` | Gia tốc hãm trên sàn (bài 4) | Hãm bằng PID nên dùng nhỏ hơn hãm hẳn (phanh 2 chân cao) |
| `CURVE_A_LAT_MAX_MMS2` | Không đo được bằng các bài này | Cần bài cua tăng dần vận tốc tới khi trượt |
| Tốc độ mê cung (`MAZE_*_SPEED_MMS`) | Sau khi có các số trên | Kiểm lại quãng hãm trước tường (`WALL_SLOW_MM` 140 mm) |

## 7. Độ chính xác và giới hạn

- **Encoder `TI12` 140 đếm / vòng (từ 01/12/2026; trước là `TI1` 70 đếm / vòng):** 1 đếm = **0,635 mm** (đường kính bánh 28,30 mm hiệu chuẩn 12/12/2026 theo `Wall_Scan_4Cells_Test`; trước 0,656 / 0,651 mm). Vận tốc trên cửa sổ 20 ms có độ phân giải **~32 mm/s**, 40 ms: **~16 mm/s** (tốt gấp đôi so với 70 đếm/vòng).
  Gia tốc từ hiệu 2 vận tốc cửa sổ 20 ms giảm một nửa nhiễu lượng tử (~1640 mm/s²; cửa sổ 40 ms: ~410 mm/s²). Jerk từ encoder phần lớn vẫn là nhiễu: chỉ đáng tin khi vượt hẳn dải nhiễu in trên đồ thị.
- **Bộ lọc ngõ vào (`TI12`, 01/12/2026):** `MX_TIM2_Init` đặt `IC1Filter = 5, IC2Filter = 5`; `MX_TIM3_Init` đặt `IC1Filter = 5, IC2Filter = 0`. Lần chạy `09:59` (`char_20261201_095921.txt`) xác nhận số đếm tăng gấp đôi và tốc độ cực đại trùng khớp với lần đo `TI1`.
- **Encoder không thấy trượt bánh.** Gia tốc kế thấy gia tốc thân xe nhưng có rung động cơ, có lệch offset và trục chip
  chưa biết trước. Script tự tìm trục chạy. Gia tốc kế được ghi với độ phân giải 7,8 mg và kẹp ±1 g (va đập mạnh hơn bị
  cắt).
- **Kê bánh không có quán tính xe và ma sát lăn:** tau, Ks nhỏ hơn trên sàn.
- **Pin:** Kf ∝ 1 / điện áp pin; pin vơi thì FF thiếu, khâu I phải bù. `PWM_MAX` tính theo pin đầy nên lúc pin vơi
  vận tốc tối đa thấp hơn.
- **Bài 4 hở vòng:** xe có thể lệch hướng nhiều (trên mô hình với 2 bánh lệch 6 %: 54° sau ~0,8 m).
- **An toàn trên sàn chỉ là chặn cuối:** ở > 1 m/s xe không kịp dừng khi mắt trước thấy tường. Phải chừa đường trống.
- **RAM:** dữ liệu nằm trong RAM tới lúc tắt nguồn / reset. Chạy `Gyro_Spin_Calibrate` sau đó sẽ ghi đè phần mượn.

## 8. Kiểm tra công cụ bằng mô phỏng (không phải số liệu xe)

Đã biên dịch `pid.c` + `motor_char.c` thật trên máy tính, với `main.h` giả và một mô hình 2 bánh **biết trước thông số**:
- bánh: ma sát tĩnh 1,25 Ks, phanh / thả trôi;
- kê bánh: tau 25 / 28 ms; trên sàn: tau 70 / 75 ms, Ks lớn hơn, bám đường tối đa 9000 mm/s²;
- encoder floor(x / (π D / 70));
- gia tốc kế: trục X chip lệch 30° so với hướng chạy, có offset và rung.

Kịch bản theo trình tự: quay tay 10 vòng ở bài 1, kê bánh ở bài 2–3, IMU báo "bị nhấc" 7 s lúc bê xe sau bài 3, sàn ở
bài 4–5.

| Kiểm tra | Mô hình / yêu cầu | Kết quả |
| :--- | :--- | :--- |
| Còi | 0,3 s lúc bắt đầu và kết thúc mỗi bài | 10 tiếng, mỗi tiếng 300 ms |
| Chuẩn bị giữa các bài | 5 s | 5,05 s (thêm 50 ms đo mốc gia tốc kế); bài 4 chờ tới lúc hết "bị nhấc" |
| Bê xe quá lâu (25 s) | Bỏ bài 4 | 3 tiếng 0,1 s, bài 4 không có mẫu, bài 5 vẫn chạy (tau từ bài 3) |
| In trong lúc chạy | Không in | UART 0 byte, `CDC_Print` 0 byte; cuối cùng 174 KB qua USB |
| In lại khi máy tính gửi 1 ký tự | | Giống hệt lần đầu |
| Nhận qua cổng COM (xe giả qua TCP) | | Script gửi `d`, file lưu giống hệt bản xe in |
| Bài 1, 10 vòng quay tay | 700 đếm | 700 / 700 |
| Kê bánh Ks / Kf | 150 / 1,20 và 170 / 1,26 | 148–151 / 1,200 và 173 / 1,258 |
| Kê bánh tau | 25 / 28 ms | 24–25 / 28 ms |
| Sàn tau | 70 / 75 ms | 70 / 74 ms |
| Sàn Ks / Kf (PWM xác lập bài 5) | 220 / 1,25 và 245 / 1,31 | 230 / 1,233 và 256 / 1,294 |
| Trục chạy của gia tốc kế | 30° | 30° (tỉ số encoder / gia tốc kế 0,98) |
| PID tái tạo trên máy tính | Khớp PWM xe ghi | Lệch lớn nhất 1 duty, vận tốc đặt khớp 2448 / 2448 mẫu |

Hệ số cũ trong `pid.c` trên mô hình này: sai số RMS 53 mm/s, PWM rung 30 mỗi chu kỳ; hệ số đề xuất: 11–15 mm/s và
8–9.

Hai số in ra còn lệch so với mô hình:
- **Ma sát tĩnh:** in ra 231 / 260, trong khi mô hình bắt đầu quay ở > 188 / 213, vì dốc duty vẫn tăng trong lúc chờ đủ đếm.
- **"a max (khớp 80 ms)":** thấp hơn gia tốc ban đầu thật khi tau ngắn (kê bánh: 7900 so với ~31 000 mm/s²); số đúng hơn là v / tau.

Báo cáo HTML đã chạy hết phần vẽ đồ thị (không lỗi), nhưng chưa được xem bằng mắt.

**Cập nhật kiểm chứng trên xe thật (29/11–01/12/2026):**
- Các bài 1–5 (`CHAR_RUN_STAND` lần 1–3, `CHAR_RUN_FLOOR` lần 4) đã chạy trên xe thật và lưu tại `docs/motor-data/`.
- Ngày 30/11/2026 đã chạy tiếp trên sàn các bài `Gyro_Wall_Test` (`tools/logs/char_20261130_142451.txt`) và `Curve_Test`
  (`143915` trước khi thêm `ROT_*`, `150103` sau khi thêm `ROT_*`).
- Ngày 01/12/2026 đã chạy thêm 3 lượt `CHAR_RUN_STAND` (`tools/logs/char_20261201_093054`, `094105`, `095921`): lượt `09:59` đã **xác nhận `ENCODER_CPR = 140` ở chế độ `TI12`**, nhưng ghi nhận bánh phải bị khựng tạm thời ở mức quét 1517–1951 PWM và ma sát chiều lùi bánh trái biến thiên (~145–350 PWM cao hơn chiều tới → đặt `Ks_rev = 600`).
- **Vẫn chưa xác minh được trên xe thật:** bộ PID sàn `Kp = 10·Kf` / `Ks_rev = 600` (chỉ mới chạy mô phỏng `charsim`; **không chạy bài 5 trên giá kê**), nguyên nhân bánh phải khựng lúc quét ở lần `09:59`, `Straight_Test` tốc độ cao, `Curve_Test` phần A độ bám (`CURVE_A_LAT_MAX_MMS2` và hồ sơ `SEARCH`/`RUN`), `Back_Align_Test` độc lập, và vòng lặp HSM giải mê cung đầy đủ (`APP_MAZE = 1`).
