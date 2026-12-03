# Số liệu đo động cơ mới (6 V, 70 → 140 đếm / vòng ở TI12)

Mỗi lần đo có 2 file:
- **`.txt`:** bản CSV gốc xe gửi qua USB CDC, gồm `#CH_ALL` … `#CH_ALL_END` và tóm tắt firmware in kèm (từ 01/12/2026 có thêm `#CH_PARAM,KSR_L/R`).
- **`.html`:** báo cáo do `tools/motor_char_report.py` tạo (mở bằng trình duyệt, không cần mạng).

Tạo lại báo cáo từ file gốc: `python tools/motor_char_report.py docs/motor-data/<file>.txt`. Quy trình đo:
[../motor-characterization.md](../motor-characterization.md). Các log ngày 30/11–01/12/2026 bổ sung lưu trong `tools/logs/` (bị git bỏ qua).

| File | Ngày | Bài | Điều kiện | Ghi chú |
| :--- | :--- | :--- | :--- | :--- |
| `2026-11-29_lan1_ke-banh_banh-trai-khong-dem` | 29/11/2026 23:15 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, hệ số `pid.c` cũ (không dùng ở bài 1–3) | **Bánh trái 0 đếm ở cả 3 bài** dù PWM trái −2168…+2168: không dùng được cho bánh trái. Bánh phải: đứng yên thì chiều tới kẹt tới duty 650, chiều lùi quay từ 216; quay tay 617 đếm |
| `2026-11-29_lan2_ke-banh` | 29/11/2026 23:28 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S | Cả 2 bánh có đếm ở bài 2–3. Dùng để đặt hệ số PID ngày 29/11 (dưới đây). Bài 1: trái 0 đếm, phải 781 đếm |
| `2026-11-30_lan4_san` | 30/11/2026 00:24 | 4–5 (`CHAR_RUN_FLOOR`) | Trên sàn, pin 2S, bài 5 chạy với bộ kê bánh (220 / 91 …) | Bước 1 (duty 458 / 312) bánh không quay; bước 2 chưa ổn định sau 800 ms. Bài 5 RMS 100 / 100 mm/s. Dùng để đặt hệ số sàn (dưới đây) |
| `2026-11-29_lan3_ke-banh` | 29/11/2026 23:50 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, firmware đã có hệ số PID mới (bài 1–3 hở vòng nên không dùng tới) | Lặp lại lần 2: trái tới 173 + 0,598·v, lùi 281 + 0,588·v; phải 93 + 0,550·v / 87 + 0,555·v; tau trái 59 / 56 ms, phải 66 / 66 ms (cả 2 bước đã ổn định). Từ đứng yên trái lùi kẹt tới −433. Bài 1: trái 0 đếm, phải 560 đếm |
| `tools/logs/char_20261201_093054` & `_094105` | 01/12/2026 09:30 / 09:41 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, firmware còn `TI1` (`ENCODER_CPR` 70) | Phục vụ chỉnh bộ PID 01/12 (quy về CPR 140: bánh trái chiều lùi cần thêm ~350 PWM so với chiều tới; bài 2 khớp `152 + 0,602·v` / `504 + 0,485·v`) |
| `tools/logs/char_20261201_095921` | 01/12/2026 09:59 | 1–3 (`CHAR_RUN_STAND`) | Kê bánh, pin 2S, đã đổi `TI12` (`ENCODER_CPR` 140, lúc đo đặt `KSR_L = 660`) | **Xác nhận CPR 140**: bài 1 trái `1307` đếm (9,34 vòng), phải `1193` đếm (8,52 vòng); tốc độ đỉnh không tải trùng khớp lần cũ. Bài 2 bánh phải chiều tới khựng tạm thời ở bước 1517–1951 PWM; trái lùi chỉ cao hơn tới ~145 PWM |

## Lần 2: số liệu chính (không tải, theo `ENCODER_CPR` 70)

| Thông số | Bánh trái | Bánh phải |
| :--- | :--- | :--- |
| Vận tốc ở `PWM_MAX` 2168 (6 V), tới / lùi | 3314 / −3297 mm/s | 3740 / −3833 mm/s |
| Khớp tới duty = Ks + Kf·v (lệch tối đa) | 191 + 0,610·v (35) | 81 + 0,560·v (28) |
| Khớp lùi (bỏ mức −650 còn kẹt ở 38 mm/s) | 339 + 0,568·v (23) | 97 + 0,554·v (23) |
| Bắt đầu quay khi tăng dần duty | 216 | 216 |
| Từ đứng yên, mức cố định | Lùi kẹt tới −650, quay ở −867 | Quay từ 216 |
| tau (bước 50 %, khớp quãng đường) | 57 ms | 67 ms |
| Phanh từ ~3400 / ~3900 mm/s | 128,6 mm trong 110 ms | 183,7 mm trong 142 ms |

Cùng duty, bánh phải nhanh hơn bánh trái 13–25 %.

## Lần 4: trên sàn (30/11/2026)

**Bài 4 (bước PWM hở vòng, duty feedforward của bộ kê bánh):**
- **Bước 1:** duty 458 / 312 (nhắm 400 mm/s) trong 800 ms, **cả 2 bánh không quay**. Trên giá kê, bánh quay từ ~216.
- **Bước 2:** duty 757 / 589 (nhắm 900 mm/s). Sau 800 ms mới tới 367 / 365 mm/s và vẫn đang tăng, nên firmware không tính
  được tau (cần bước đã ổn định).
- **Khớp bậc 1 + trễ lên quãng đường của bước 2** (khớp tay, script trong scratchpad, chưa có trong `motor_char_report.py`):

  | Bánh | duty | v_ss | tau | Trễ | Lệch quãng đường RMS |
  | :--- | :--- | :--- | :--- | :--- | :--- |
  | Trái | 757 | ~621 mm/s | ~820 ms | 24 ms | 1,0 mm |
  | Phải | 589 | ~537 mm/s | ~630 ms | 44 ms | 0,8 mm |

  - tau trên sàn gấp 10–14 lần trên giá kê (57 / 66 ms): quán tính xe quy về động cơ lớn, có thể vì hộp số tỉ số thấp
    (không tải tới 3,3–3,7 m/s ở 6 V).
  - Ks sàn = duty − Kf·v_ss ≈ 384 / 292 (giá kê 178 / 88), khớp việc bước 1 không quay.
  - Chỉ có 1 bước chưa ổn định, nên tau và Ks có thể sai khoảng ±30 %.
- **Phanh:** trung bình 1332 / 1197 mm/s². Gia tốc kế: đỉnh 628 lúc tăng tốc, 2505 lúc phanh. Xe lệch hướng 3,8°.

**Bài 5 (PID, bộ kê bánh):**
- Sai số RMS 100 / 100 mm/s, vọt lố 44–46 % ở 400 → 600, nhiều mức không ổn định, bánh trái không tới −300.
- Cuối mỗi mức 350 ms xe vẫn đang tăng / giảm tốc (ví dụ mức 300 sau 600: PWM 256 / 140 mà vẫn 328–407 mm/s), tức là
  quán tính chiếm phần lớn PWM.
- Khớp duty theo v trên sàn: 430 + 0,747·v / 311 + 0,580·v, lệch tối đa 524 / 443, không tin được vì chưa xác lập.
- PID tái tạo trong script khớp PWM firmware (lệch max 0).

## Hệ số PID hiện tại trong `pid.c` (01/12/2026, `TI12` 140 đếm / vòng, cho xe trên sàn)

Dựa trên kết quả 2 lần đo giá kê sáng 01/12/2026 (`tools/logs/char_20261201_093054` và `094105`), kết hợp thông số sàn từ lần 4 ngày 30/11 (`tau` 820 / 630 ms, `Ks` 384 / 292) và việc chuyển encoder sang `TI12` (`ENCODER_CPR` = 140), `pid.c` nạp bộ mới với trường **`Ks_rev`** cho chiều lùi:

| Bánh | `Ks` | `Ks_rev` | `Kf` | `Ka` = 0,7·`Kf`·`tau` | `Kp` = 10·`Kf` | `Ki` = `Kp` / `tau` |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 384 | **600** | 0,607 | 0,349 | 6,07 | 7,40 |
| Phải | 292 | **0** (= `Ks`) | 0,554 | 0,244 | 5,54 | 8,79 |

- **Vì sao đặt `Ks_rev = 600`:** ở 2 lần đo sáng `09:30` / `09:41`, bánh trái chiều lùi cần thêm ~350 PWM so với chiều tới (quy sang 140 đếm/vòng: `504 + 0,485·v` so với `152 + 0,602·v`, đứng yên kẹt tới −650), còn ở lần `09:59` chỉ cao hơn ~145 PWM (`302 + 0,587·v` so với `158 + 0,610·v`, giống 29/11). Mô phỏng `charsim` với hai mức ma sát cho `Ks_rev = 530 / 600 / 660` ra RMS trái `11,1–12,5 / 12,6–10,6 / 14,5–9,9 mm/s` → chọn **600** làm giá trị giữa (bù phần kẹt cơ khí chiều lùi; bánh phải đặt `0` để dùng `Ks`).
- **Vì sao tăng lên `Kp = 10·Kf` (nhờ 140 đếm/vòng):** ở 70 đếm/vòng bộ `10·Kf` bị rung PWM 32–41/chu kỳ nên bị loại; ở 140 đếm/vòng nhiễu lượng tử giảm một nửa nên `|ΔPWM|` giảm về 21–25/chu kỳ (tương đương bộ `6·Kf` ở 70 đếm/vòng). Phương án dự phòng ghi chú trong `pid.c` nếu xe rít/rung trên sàn là hạ về `Kp = 6·Kf` (`3,64 / 3,32`, `Ki 4,44 / 5,27`, `Ka 0,423 / 0,297`, vẫn giữ `Ks_rev`).
- **Kết quả kiểm tra trên giá kê với firmware `TI12` (01/12/2026 09:59, `tools/logs/char_20261201_095921`):**
  - Chạy `CHAR_RUN_STAND` (hở vòng, chưa chạy bài 5 trên xe thật): bài 1 quay tay đếm `1307 / 1193` (`9,34 / 8,52` vòng ở 140 đếm/vòng), vận tốc đỉnh không tải bài 2–3 đạt `3301 / 3676 mm/s` khớp với lần đo cũ → xác nhận `ENCODER_CPR = 140`. `Kf` (`0,610 / 0,587`) và `tau` giá kê (`60 / 71 ms`) không đổi đáng kể; `Ks` bánh phải chiều tới dao động 80 vs 158 giữa 2 lần đo cách 10 phút.
  - **Sự cố ghi nhận ở lần `09:59`:** bánh phải chiều tới trong bài 2 bị khựng gần như đứng yên ở mức `1517–1951 PWM` trong `0,1–0,5 s` (tốc độ tụt còn `270–900 mm/s` thay vì ~2500 mm/s), sau đó vọt lại; chiều lùi và bước `2168 PWM` ở bài 3 vẫn chạy bình thường → nghi cọ/kẹt cơ khí (giá kê, dây, lốp), chưa xử lý dứt điểm.
- **Dự đoán vòng kín bằng mô phỏng (CHƯA chạy trên xe thật — `charsim/tune3.py`, `margins.py`, `sim_yawf`):**
  - **Trên sàn** (`tau 820/630 ms`, `Ks 384/292`, lùi trái `736`): bài 5 mô phỏng cho RMS danh định `9,9 / 8,2 mm/s`, xấu nhất (`tau ×1,4`) `30 / 26 mm/s` (cải thiện rõ so với bộ 30/11 từng có lỗi bước 0 → −300 ở bánh trái sai 51 mm/s), vọt lố danh định **8–10 %** (xấu nhất `tau ×0,6`: **15–19 %**), thời gian lên 90 % là `86–96 ms` (bị ramp 2000 giới hạn), ổn định trong `78–88 ms` (tăng) / `132–140 ms` (giảm). Dự trữ ổn định tuyến tính trên sàn: **PM 69–80°, GM 15–24 dB** (tần số cắt 1,4–4 Hz). Hồi quy trong `sim_yawf` cho `Straight_Test` 3×2 m và `Curve_Test` tương đương bộ cũ.
  - **Trên giá kê (`tau 60/71 ms`):** dự trữ pha chỉ còn **PM 0–8°, GM 0,1–1,3 dB** (bài 5 mô phỏng vọt lố **53–82 %** và không ổn định, sát dao động) → **chống chỉ định chạy bài 5 trên giá kê** với bộ `10·Kf` này (phương án dự phòng `6·Kf` cho PM 30–37° trên giá kê).
- Công cụ báo cáo [tools/motor_char_report.py](../../tools/motor_char_report.py) đã đọc thêm `#CH_PARAM,KSR_L/R` (khớp 0 PWM lệch khi tái tạo trên log mô phỏng).

## Hệ số PID đặt trong `pid.c` (30/11/2026, cho xe trên sàn, từ lần 4 — đã thay ngày 01/12/2026)

Mô phỏng (`scratchpad/charsim`, `pid.c` + `motor_char.c` thật):
- **Mô hình sàn:** tau 820 / 630 ms, Ks 384 / 292, Kf như giá kê, ma sát tĩnh 1,25·Ks. Chiều lùi bánh trái = Ks lùi giá kê
  + phần tăng trên sàn.
- **Kiểm mô hình:** bài 5 chạy bộ kê bánh trên mô hình này cho RMS 115 / 98 mm/s; xe thật cho 100 / 100.
- **Độ bền:** thử thêm tau ×0,6 / ×1,4 và Ks −20 / +20 %.

| Bánh | Ks | Kf | Ka = 0,85·Kf·tau | Kp = 6·Kf | Ki = Kp / tau |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 384 | 0,607 | 0,423 | 3,64 | 4,44 |
| Phải | 292 | 0,554 | 0,297 | 3,32 | 5,27 |

| Bộ (bài 5, mô phỏng sàn) | RMS trái / phải danh định | Xấu nhất trong 5 mô hình | PWM rung TB / chu kỳ |
| :--- | :--- | :--- | :--- |
| Bộ kê bánh (220 / 91, Kp 3·Kf, Ki Kf / tau kê bánh) | 115 / 98 | 143 (tau ×1,4) | 9–12 |
| Ks, Ka sàn, Kp 3·Kf, Ki Kf / tau | 20 / 9 | 67 (tau ×0,6) | 15–21 |
| Ks, Ka sàn, Kp 3·Kf, Ki Kp / tau | 18 / 11 | 69 (tau ×0,6) | 15–21 |
| Ks, Ka sàn, Kp 6·Kf, Ki Kp / tau | 15 / 14 | 56 (tau ×0,6) | 22–32 |
| **Như trên, Ka × 0,85 (đang dùng)** | **13 / 8** | **40 (tau ×0,6)** | **21–30** |
| Như trên, Ka × 0,7 | 23 / 16 | 52 (tau ×1,4) | 21–26 |
| Kp 10·Kf, Ki Kp / tau, Ka × 0,7 | 13 / 9 | 35 (tau ×1,4) | 32–41 |

- **Vì sao Ka × 0,85:** Ka = Kf·tau đủ 100 % thì vọt lố mạnh khi tau thật nhỏ hơn số đo; 0,7 thì chậm khi tau thật lớn hơn.
  0,85 cho trường hợp xấu nhất nhỏ nhất ở Kp 6·Kf.
- **Vì sao không Kp 10·Kf:** xấu nhất tốt hơn một chút nhưng PWM rung 32–41 / chu kỳ.
- **Không dùng trên giá kê:** Ka gấp ~12 lần không tải, nên bài 5 trên giá kê sẽ vọt lố nhiều.
- **`motor_char` vẫn đề xuất kiểu cũ** (`CHAR_KP_PER_KF` 3, `CHAR_KI_PER_KF` 1, Ka = Kf·tau). Chạy `CHAR_RUN_FLOOR`
  thì bài 5 dùng thẳng bộ trong `pid.c` (không có bài 2 nên không nạp đề xuất).

### Bộ cho giá kê (30/11/2026, từ lần 2 + 3, đã thay)

Khớp lại 2 lần theo cùng một cách (bỏ mức |v| < 100 mm/s còn kẹt), lấy trung bình:
- **Trái:** chiều tới 178 + 0,607·v, chiều lùi 334 + 0,570·v. Chiều lùi cần thêm ~150 PWM, lặp lại ở cả 2 lần.
- **Phải:** 88 + 0,554·v / 93 + 0,554·v.
- **tau:** trái 57 ms, phải 66 ms.

Mô hình bánh dựng từ các số này (kể cả chiều lùi bánh trái). Đã thử 14 bộ hệ số trên mô phỏng với bài 5, ở 3 mức tải trên
sàn giả định: như kê bánh, tau ×2 / Ks ×1,25, tau ×3 / Ks ×1,5.

Bộ này dùng cho bài 5 của lần 4 trên sàn.

| Bánh | Ks | Kf | Ka = Kf·tau | Kp = 3·Kf | Ki = Kf / tau |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 220 | 0,597 | 0,0340 | 1,79 | 10,5 |
| Phải | 91 | 0,554 | 0,0366 | 1,66 | 8,4 |

| Bộ (bài 5, mô phỏng) | Sai số RMS trái / phải theo 3 mức tải (mm/s) | Mức không vào ±40 mm/s | PWM rung TB / chu kỳ |
| :--- | :--- | :--- | :--- |
| Kp = Kf, Ki = Kp / tau (bộ đặt 29/11) | 24 / 16 · 36 / 28 · 61 / 52 | 0 · 2 · 5 | 4,5 |
| Kp = 2·Kf, Ki = Kf / tau | 20 / 17 · 26 / 18 · 46 / 37 | 1 · 0 · 2 | 7,5 |
| **Kp = 3·Kf, Ki = Kf / tau (bộ giá kê)** | 20 / 17 · 21 / 13 · 35 / 27 | 0 · 0 · 0 | 10–11 |
| Kp = 6·Kf, Ki = Kf / tau | 21 / 19 · 16 / 9 · 21 / 12 | 0 · 1 · 0 | 18–19 |
| Kp = Kf, Ki = 0,5 · Kp / tau | 26 / 13 · 41 / 28 · 68 / 53 | 0 · 1 · 5 | 4,7 |

- **Vì sao chọn Kp = 3·Kf:** Kp tới 6·Kf vẫn ổn định trên mô phỏng, nên Kp = 3·Kf còn dư khoảng 2 lần. Mô phỏng không có rơ
  bánh răng và xung encoder không đều. Nếu trên xe bánh rít hoặc rung, hạ về Kp = 2·Kf (trái 1,19, phải 1,11).
- **Ks trái 220** (giữa 2 chiều): lấy theo chiều tới (178) thì vọt lố ít nhất khi nhẹ tải; lấy trung bình 2 chiều (256) thì
  tốt hơn khi nặng tải.
- **`motor_char` đề xuất cùng kiểu:** `CHAR_KP_PER_KF` 3, `CHAR_KI_PER_KF` 1 (Ki = Kf / tau).

#### Bộ đặt ngày 29/11/2026 (từ lần 2, đã thay)

| Bánh | Ks | Kf | Ka = Kf·tau | Kp = Kf | Ki = Kp / tau |
| :--- | :--- | :--- | :--- | :--- | :--- |
| Trái | 265 (TB 2 chiều) | 0,589 | 0,0336 | 0,589 | 10,3 |
| Phải | 89 | 0,557 | 0,0373 | 0,557 | 8,3 |

- Bộ cũ (động cơ 700 đếm / vòng): Ks 80 / 85, Kf 4,98 / 5,12, Ka 0,174 / 0,176, Kp 5, Ki 150.
- Kiểm bằng mô phỏng (không phải xe), bài 5 chạy với bộ mới. Mô hình bánh lấy đúng số đo trên (gồm cả chiều lùi bánh trái kẹt hơn):

  | Tải giả định | Sai số RMS trái / phải | Vọt lố | Ổn định |
  | :--- | :--- | :--- | :--- |
  | Như kê bánh | 22 / 16 mm/s | 9–26 % (bước đầu bánh trái 46 %) | Sau 70–190 ms |
  | tau ×2, Ks ×1,25 | 37 / 29 mm/s | Không đổi nhiều | Hết mức 350 ms vẫn còn sai 22–38 mm/s |
  | tau ×3, Ks ×1,5 | 62 / 53 mm/s | | Nhiều mức không vào ±40 mm/s |

  Nghĩa là bộ này chỉ đúng khi không tải. Trên sàn cần chạy bài 4–5 (`CHAR_RUN_FLOOR`): bài 5 chạy với bộ này rồi in đề xuất mới (Ks, Kf có tải; tau từ bài 4).

Lần 3 cho đề xuất trái Ks 227, Kf 0,593, tau 59 ms; phải Ks 90, Kf 0,553, tau 66 ms. Bánh phải khớp lần 2 trong vòng 1 %.
Bánh trái lệch Ks khoảng 40, do chỗ kẹt lúc đứng yên ở chiều lùi khác nhau giữa 2 lần. Hệ số trong `pid.c` giữ theo lần 2.

**Chưa xác minh được (tính tới 01/12/2026):**
- **Bộ PID sàn `Kp = 10·Kf`, `Ks_rev = 600` trên xe thật:** mới kiểm trong mô phỏng (`charsim` / `sim_yawf`), chưa chạy thử bài 4–5 trên sàn hay chạy mê cung thật với `TI12` 140 đếm/vòng (đã **xác minh** `ENCODER_CPR = 140` ở lần đo `09:59`, dù chưa rõ quay tay có đúng tròn 10 vòng hay không khi đếm ra `1307 / 1193`).
- **Nguyên nhân bánh phải khựng ở mức `1517–1951 PWM` lần `09:59`** và nguyên nhân bánh trái mất đếm ở lần 1.
- **Chỗ kẹt khi khởi động từ đứng yên (nhất là chiều lùi bánh trái 145–350 PWM):** cơ khí hay do động cơ.
- **tau và Ks trên sàn:** chỉ mới khớp từ 1 bước chưa ổn định của lần 4 (`±30 %`).

## Chạy thử `Gyro_Wall_Test` và `Curve_Test` trên xe (30/11/2026)

Sau khi nạp bộ hệ số sàn ở trên, các log lưu trong `tools/logs/` ghi nhận thêm các đợt đo trên sàn ngày 30/11/2026:
- `tools/logs/char_20261130_142451.txt` (`Gyro_Wall_Test`): đứng yên 10 s cho sai số offset dư `+0,0039 °/s`, nhiễu `0,063 °/s`; lọc bỏ 3 lần lùi chạm nghi bị vặn quá `ST_BAD_ROT_DEG` (2,5°), 15 lần sạch cho `YAW_SCALE ≈ 1,0016` (gợi ý thô trước khi lọc là `1,00330`).
- `tools/logs/char_20261130_143915.txt` (`Curve_Test` trước khi thêm FF quay `ROT_*`): sai số hướng cực đại trong cung `10,37–15,34°`, 1 lượt bên phải bị hủy; khi đặt `CURVE_TEST_SIDE_CHECK` kiểm ở sàn trống ghi nhận IR phản xạ R `217–232` (tới `266` lúc kiểm tra rẽ), L `110–128`.
- `tools/logs/char_20261130_150103.txt` (`Curve_Test` sau khi thêm `ROT_*`): đi hết 10/10 vòng vuông, sai số hướng cực đại trong cung giảm còn `3,66–5,54°`; gợi ý `YAW_SCALE` từ 2 lượt sạch bên phải là `1,00436` (giữ `1,0016` từ `Gyro_Wall_Test`). Trước khi thêm lọc chạm giả trong `Back_Update`, 4/10 lượt ghi nhận chạm giả với `pos_err = −20..−44 mm`. Ghi nhận IR sàn trống: L `107–139`, R `218–231`. Chi tiết tham số xem [../hardware-integration.md](../hardware-integration.md).
