# Báo Cáo Đánh Giá Giới Hạn Tăng Tốc 4 Ô & Phanh Hãm 2 Ô (`Max_Accel_Brake_Test`)

- **Ngày đo:** 05/12/2026
- **Bài test:** `Max_Accel_Brake_Test()` — 4 ô tăng tốc tối đa (`720 mm`, `PWM_MAX = 3000`, full 8.30 V) + phanh ngược tối đa (`-PWM_MAX = -3000`) mục tiêu dừng trong 2 ô (`360 mm`).
- **Dữ liệu gốc:** [2026-12-05_max_perf_4x2.log](2026-12-05_max_perf_4x2.log) (2 lần chạy liên tiếp, chu kỳ ghi `dt = 2 ms` / `500 Hz`, mỗi lần `376` mẫu).

---

## 1. Tóm Tắt Kết Quả Chính (2 Lần Chạy)

Hai lần chạy cho kết quả **lặp lại cực kỳ đồng nhất** (sai khác thời gian đạt 4 ô = `0 ms` — cùng đúng `556 ms`!):

| Thông số | Lần 1 | Lần 2 | Nhận xét |
|---|---:|---:|---|
| Vận tốc đỉnh theo Encoder (`v_peak_enc`) | `2220.3 mm/s` | `2270.9 mm/s` | ~**`2.25 m/s`** tại cuối ô 4 |
| Vận tốc đỉnh thực theo IMU (`v_peak_imu`, tích phân `ax`) | `2211.3 mm/s` | `2192.5 mm/s` | **Khớp sát `~2.20 m/s`** |
| Thời gian hết 4 ô (`0 → 720 mm` encoder) | `556 ms` | `556 ms` | Lặp lại tuyệt đối |
| Quãng đường thực IMU khi encoder báo `720 mm` | `669.9 mm` | `664.3 mm` | **Trượt bánh khi đề-pa ~`6.9–8.0%`** |
| Gia tốc tăng TB theo IMU (`0 → 554 ms`) | **`3962 mm/s²`** (`0.40 g`) | **`3927 mm/s²`** (`0.40 g`) | Đỉnh `0–150 ms`: **`5000–5800 mm/s²` (`0.55 g`)** |
| Độ lệch hướng `yaw` trong pha tăng tốc 4 ô | Max `+4.44°`, cuối `+3.28°` | Max `+5.62°`, cuối `+3.69°` | Giữ thẳng khá tốt ở full PWM |
| Gia tốc hãm thực theo IMU (`ax < -1000`) | **`-4557 mm/s²`** (`0.46 g`) | **`-4427 mm/s²`** (`0.45 g`) | Đỉnh ngắn `-8145` đến `-9756 mm/s²` |
| Độ lệch hướng `yaw` khi phanh trượt | Max `+22.25°` | Max `+10.49°` | Bị văng đuôi do bó cứng bánh |
| Vận tốc thực IMU cuối log (`t = 750 ms`) | `1383 mm/s` | `1395 mm/s` | Xe **chưa dừng** lúc hết log (xem mục 3) |

---

## 2. Phân Tích Pha 1 — Tăng Tốc Tối Đa Trong 4 Ô (`0 → 720 mm`)

1. **Giới hạn tốc độ thực tế trong 4 ô:**
   - Với pin 8.3 V (`PWM_MAX = 3000`), xe đạt vận tốc thực thân xe **`~2.20 m/s` (`2200 mm/s`)** sau `556 ms`.
   - Biểu đồ gia tốc giảm tự nhiên theo sức phản điện động (back-EMF) của động cơ:
     - `0 → 150 ms` (`0 → 750 mm/s`): `ax ≈ +4800 đến +5800 mm/s²` (`0.50–0.59 g`).
     - `150 → 400 ms` (`750 → 1750 mm/s`): `ax ≈ +3500 đến +4200 mm/s²` (`0.36–0.43 g`).
     - `400 → 556 ms` (`1750 → 2200 mm/s`): `ax ≈ +2500 đến +3600 mm/s²` (`0.25–0.37 g`).
2. **Đánh giá trượt bánh khi tăng tốc hết ga:**
   - Khi encoder đếm tới `716–718 mm`, quãng đường tích phân từ gia tốc kế IMU là `664–670 mm` → **độ trượt tổng khi tăng tốc full PWM là `~7–8%`** (tập trung chủ yếu trong `150 ms` đầu khi lực kéo vượt `0.5 g`).
   - Kết luận: để **không trượt bánh** khi chạy mê cung (giữ chính xác odometry encoder), gia tốc tăng nên giới hạn ở **`<= 3500–4000 mm/s²`** (dưới ngưỡng bám lốp `~0.45 g`).
3. **Cân bằng 2 động cơ ở full PWM:**
   - Suốt pha tăng tốc, bộ giữ hướng luôn giữ `pwmL = +3000` và hạ `pwmR` xuống `~2600–2900` → **động cơ phải khỏe/nhanh hơn động cơ trái một chút ở 8.3 V**, khớp với hệ số `Kf` đã đo trước đó (`Kf_R = 0.505 < Kf_L = 0.509`).

---

## 3. Phát Hiện Quan Trọng Ở Pha 2 — Bó Cứng Bánh (Wheel Lock-up) Khi Phanh `-3000`

Đây là phát hiện giá trị nhất của bài đo:

* Ngay tại `t = 556 ms` (`v = 2.21 m/s`), lệnh **`PWM = -3000`** lập tức tạo mô-men ngược vượt xa độ bám lốp:
  1. Chỉ sau **`44 ms`** (`t = 556 → 600 ms`), **2 bánh xe bị bó cứng hoàn toàn và quay ngược nhẹ**: `v_enc` tụt từ `2211` → `47` → `-136 mm/s` (Lần 1) và `-243 mm/s` (Lần 2), encoder chỉ đi thêm `~24–26 mm`!
  2. Trong khi đó, **thân xe thực tế vẫn đang trượt thẳng về phía trước ở `v_imu ≈ 2080 mm/s` (`2.08 m/s`)**!
  3. Vì điều kiện dừng của bài test chỉ nhìn vào encoder (`v_enc <= 25 mm/s`), firmware **tưởng xe đã dừng tại `t = 602 ms`** và cắt `PWM = 0` (`phase = 3`) quá sớm.
  4. Ngay khi cắt `PWM = 0` (`t = 610 → 690 ms`), ma sát mặt sàn kéo 2 bánh quay thuận trở lại cho khớp tốc độ thân xe: `v_enc` tăng vọt từ **`-136` → `+1505 mm/s`** (`v_imu = 1581 mm/s`), và tới cuối log (`t = 750 ms`) xe vẫn đang trượt/trôi ở **`~1380–1395 mm/s`** (đã đi tới `s_imu ≈ 1015 mm`).
  5. Khi bánh bó cứng trượt ngang, xe mất khả năng giữ hướng và bị văng đuôi (`yaw` vọt từ `+3.3°` lên **`+21.8°`** ở Lần 1 và **`+10.3°`** ở Lần 2).

> **Lưu ý về chỉ số `#INFO` trong file log:** Các số `brake_dist_mm = 25.5 mm`, `within_2cells = 1`, `a_dec_avg_mms2 = 96545` là **sai số ảo do bánh bị bó cứng** khiến encoder dừng trước thân xe. Toàn bộ phân tích vật lý thực tế bên dưới sử dụng **gia tốc kế IMU (`ax_mms2`)**.

---

## 4. Giới Hạn Độ Bám Lốp & Tốc Độ Hãm Tối Đa Trong 2 Ô (`360 mm`)

Từ tín hiệu `ax_mms2` của MPU6500 trong suốt `185 ms` phanh/trượt (`t = 566 → 750 ms`) ở cả 2 lần đo:

* **Độ bám hãm cực đại của lốp trên mặt sàn này:**
  $$a_{\text{dec, max}} \approx \mathbf{4430 - 4560\text{ mm/s}^2} \quad (\mu \approx \mathbf{0.45 - 0.46\text{ g}})$$
* **Quãng đường phanh vật lý tối thiểu từ `2.20 m/s` (vận tốc đạt được sau 4 ô):**
  $$s_{\text{brake, min}} = \frac{v^2}{2 \cdot a_{\text{dec, max}}} = \frac{2200^2}{2 \times 4500} \approx \mathbf{538\text{ mm}} \quad (\approx \mathbf{3.0\text{ ô}})$$
  → **Không thể dừng hẳn trong 2 ô (`360 mm`) nếu đang chạy `2.20 m/s`** — vượt giới hạn ma sát của lốp!
* **Vận tốc tối đa có thể hãm về `0` trong đúng 2 ô (`360 mm`):**
  * **Giới hạn tuyệt đối (sát ngưỡng trượt `4500 mm/s²`):**
    $$v_{\text{max, 2 ô}} = \sqrt{2 \times 4500 \times 360} = \mathbf{1800\text{ mm/s}} \quad (\mathbf{1.80\text{ m/s}})$$
  * **Mức an toàn cho giải mê cung (không bó cứng bánh, không văng đuôi, `a_dec = 3500–3800 mm/s²`):**
    $$v_{\text{an toàn, 2 ô}} = \sqrt{2 \times 3500 \times 360} = \mathbf{1587\text{ mm/s}} \quad \text{đến} \quad \mathbf{1654\text{ mm/s}} \quad (\mathbf{1.59 - 1.65\text{ m/s}})$$

---

## 5. Khuyến Nghị Tinh Chỉnh Firmware & Thông Số `MPROF_RUN`

| Thông số trong `pid.h` | Giá trị hiện tại (`MPROF_RUN`) | Khuyến nghị dựa trên thực đo | Lý do |
|---|---:|---:|---|
| `MP_RUN_DECEL_MMS2` | `3500 mm/s²` | **Giữ `3500 mm/s²`** (tối đa `3800 mm/s²`) | Nằm dưới ngưỡng bó cứng lốp `4500 mm/s²` (~22% biên an toàn), đảm bảo encoder không trượt khi phanh |
| `MP_RUN_RAMP_MMS2` | `4375 mm/s²` | **`3800–4000 mm/s²`** | Giảm trượt bánh lúc đề-pa (`< 2%` thay vì `7–8%`) |
| Vận tốc chạy thẳng tốc độ cao (`SPEED_RUN`) | — | Tối đa **`1.60–1.80 m/s`** nếu chỉ có 2 ô hãm; tới **`2.0–2.2 m/s`** nếu có `>= 3 ô` hãm | Khớp chính xác năng lực phanh thực tế của lốp |

> **Cải tiến nếu muốn chạy lại bài test đo phanh không bó cứng (ABS):** Thay vì đóng cứng `-PWM_MAX` (làm bó bánh trong `44 ms`), dùng **PID vận tốc bám đường giảm tốc đều `a_dec = 3500 / 4000 / 4500 mm/s²`** (hoặc giữ điều kiện dừng kết hợp cả `v_enc` và `|ax|`) — khi đó bánh không bó cứng, xe đi thẳng tắp và đo chính xác 100% quãng đường phanh trên sàn.
