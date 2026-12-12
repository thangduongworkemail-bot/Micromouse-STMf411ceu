# Lần 11: kê bánh, bài 1–3 (`CHAR_RUN_STAND`), full áp 8,3 V — 11/12/2026

File gốc: [`2026-12-11_lan11_ke-banh_full-8v3.txt`](2026-12-11_lan11_ke-banh_full-8v3.txt). Báo cáo HTML (đồ thị, do `tools/motor_char_report.py` tạo): [`2026-12-11_lan11_ke-banh_full-8v3.html`](2026-12-11_lan11_ke-banh_full-8v3.html).

Điều kiện: `Motor_Char_Sequence(CHAR_RUN_STAND)`, xe trên giá kê (không tải), `PWM_MAX = 3000` (8,30 V danh định), `ENCODER_CPR = 140`, firmware sau khi tách test (`hw_tests`, commit `63c237b`). Hệ số `pid.c` đang là bộ Lần 8/10 (`Ks 350/270`, `Ks_rev 425/0`, `Kf 0,509/0,505`...). Bài 1–3 chạy hở vòng nên các hệ số này không ảnh hưởng tới kết quả.

## Tóm tắt

| | Kết luận |
|---|---|
| Bài 1 Encoder | **Không có số liệu**: 0 đếm cả 2 bánh suốt 15 s (bánh không được quay tay). `ENCODER_CPR` không được kiểm lần này (đã xác nhận 140 ngày 01/12). |
| Bài 2 Quét PWM | Tốt. Ma sát **bánh trái giảm mạnh** so với lần 7, chiều lùi trái hết lệch so với chiều tới. Đỉnh không tải **5780 / 5980 mm/s** (tới), cao hơn lần 7. |
| Bài 3 Bước PWM | `tau` không tải **65 / 66 ms**, như các lần trước. Phanh và gia tốc không đổi. |
| Mới cần để ý | Gyro Z dao động **±17 °/s ở ~62 Hz** khi bánh quay 5,7 m/s (lần 7: ±6,4 °/s), trùng đúng tần số quay của bánh. Có cú rung ngang chạm trần ±1 g khi bánh lên ~5 m/s. |
| Hệ số đề xuất | **Không dùng** (Kp 1,5, Ks ~92 là số không tải). Giữ bộ Lần 8/10 trong `pid.c`. |

## Bài 1: Encoder (quay tay)

- `cnt_l = cnt_r = 0` từ 0 tới 15 000 ms, gyro chỉ nhiễu ±0,1 °/s: xe nằm yên, bánh không được quay. Bài 2–3 ngay sau đó encoder đếm bình thường, nên đây không phải lỗi encoder.
- Lần 5 và lần 7 cũng ra 0–15 đếm. Nếu không định quay tay thì chạy `Motor_Char_Sequence(CHAR_RUN_SWEEP | CHAR_RUN_STEP_STAND)` để bỏ bài 1 (đỡ 15 s + 5 s chờ). Muốn kiểm lại CPR: quay **đúng 10 vòng** mỗi bánh theo chiều chạy tới giữa 2 tiếng còi → kỳ vọng ~1400 đếm.

## Bài 2: Quét PWM (không tải)

### Ma sát tĩnh / động

| | Bắt đầu quay (dốc lên) | Còn quay tới (dốc xuống) |
|---|---|---|
| Trái lần 11 | duty 200 (0,55 V) | **duty 40** (0,11 V) |
| Trái lần 7 | duty 200 | duty 180 |
| Phải lần 11 | duty 300 (0,83 V) | duty 60 |
| Phải lần 7 | duty 260 | duty 60 |

Bánh trái lúc quay trơn hơn hẳn lần 7 (còn quay tới duty 40 thay vì 180). Có vẻ việc xử lý cọ bánh trái (ghi ở lần 7) vẫn giữ được, thậm chí tốt hơn. Bánh phải khởi động khó hơn một chút (300 thay vì 260), nhưng đã quay thì trơn như cũ.

### Đường khớp duty = Ks + Kf·v (firmware tính; script HTML ra gần như trùng)

| | Lần 11 tới | Lần 11 lùi | Lần 7 tới | Lần 7 lùi |
|---|---|---|---|---|
| Trái | **89 + 0,5007·v** (lệch max 17) | **94 + 0,4962·v** (28) | 131 + 0,5114·v (49) | 223 + 0,5126·v (52) |
| Phải | 92 + 0,4857·v (14) | 96 + 0,4875·v (5) | 78 + 0,5304·v (26) | 100 + 0,5130·v (22) |

- **Chiều lùi bánh trái không còn cần thêm PWM**: chênh lệch Ks lùi − tới là +5 (lần 7: +92, lần 6: +73). Đây là lý do `Ks_rev` trái = 425 (> `Ks` 350) trong `pid.c`. Nếu trên sàn cũng hết chênh thì `Ks_rev` trái đang bù thừa ~75 PWM khi lùi. Cần bài 4–5 trên sàn để quyết định (xem đề xuất).
- Khớp rất thẳng (lệch max 5–28 PWM trên 10 mức), cả 4 chiều.
- `Kf` không tải 0,486–0,501, khớp với `Kf` đang dùng (0,509 / 0,505). `Kf` sàn lần 10 là 0,548 / 0,545, cao hơn do có tải; không cần đổi.

### Vận tốc theo duty, cân bằng 2 bánh

| Duty | 300 | 600 | 1200 | 1800 | 2400 | 3000 |
|---|---|---|---|---|---|---|
| Phải / trái (tới) | 110 % | 104 % | 101 % | 102,5 % | 103 % | 103,5 % |
| Phải / trái (lùi) | 109 % | 103 % | 101 % | 100,5 % | 101 % | 102,7 % |

- Đỉnh không tải: tới **5780 / 5980**, lùi **−5801 / −5961 mm/s**. Lần 7: 5558 / 5483 và −5380 / −5697. Tăng 4–9 %. `MOTOR_SUPPLY_V` là hằng số (8,30), không phải áp pin đo được, nên phần tăng này nhiều khả năng do pin đầy hơn và bánh trái bớt ma sát. Không kết luận được motor mạnh lên.
- Bánh phải nhanh hơn trái ~3 % ở cùng duty (lần 7: 2 bánh gần bằng nhau ở 3000). Mức này PID vận tốc từng bánh tự bù; chỉ đáng để ý nếu xe chạy hở vòng.

## Bài 3: Bước PWM (không tải)

| | Bước 1500 (4,15 V) | Bước 3000 (8,30 V) |
|---|---|---|
| Trái: v cuối / tau | 2859 mm/s / **65 ms** | 5745 mm/s / **64 ms** |
| Phải: v cuối / tau | 2885 mm/s / **66 ms** | 5896 mm/s / — (chưa ổn định sau 400 ms) |
| Gia tốc TB 0–50 % (trái / phải) | 29 780 / 30 051 mm/s² | 59 840 / 58 961 mm/s² |
| Phanh trái | 2880 → 0 trong 130 ms, 128,6 mm (32 242 mm/s²) | 5687 → 0 trong 172 ms, 296,6 mm (54 517 mm/s²) |
| Phanh phải | 2895 → 0 trong 134 ms, 135,5 mm (30 932 mm/s²) | 5899 → 0 trong 186 ms, 320,5 mm (54 288 mm/s²) |

- `tau` không tải 64–66 ms, khớp lần 5–7 (56–68 ms). Motor và hộp số không đổi đặc tính.
- "Chưa ổn định" ở bánh phải bước 3000 chỉ là do 400 ms ≈ 6·tau chưa đủ để vận tốc hết nhích lên ở 5,9 m/s; không phải lỗi.
- Gia tốc / phanh không tải (30–60 m/s²) lớn hơn nhiều giới hạn bám lốp trên sàn (~4,5 m/s², lần max_perf 05/12). Trên sàn, độ bám mới là giới hạn, không phải motor.

## Rung: gyro và gia tốc kế (điểm mới)

- **Gyro Z dao động theo vòng quay bánh.** Ở bước 3000 (t = 1100–1300 ms), `gz` đổi dấu đều đặn mỗi ~16 ms, biên độ tới **±17 °/s** (`gz` ghi = °/s × 10, đỉnh 171). Tần số ~62 Hz trùng đúng tần số quay của bánh: 5745 mm/s ÷ (π × 29,24 mm) = 62,5 vòng/s. Cùng điều kiện, lần 7 chỉ ±6,4 °/s. Mỗi vòng bánh có một lực lệch tâm, nhiều khả năng do bánh / lốp / bánh răng lệch tâm, hoặc bánh / motor bị lỏng sau lần tháo xử lý cọ. Cũng có thể giá kê lần này mềm hơn: trên giá, xe tự do rung nên biên độ dễ bị phóng đại.
- **Rung ngang chạm trần ±1 g** (cột `ay` = −127, trần của thang ghi) trong ~12 ms ở t ≈ 1044–1056 ms của bài 3, lúc bánh khoảng 5,2 m/s (~57 vòng/s). Ở bài 2 cũng có đỉnh −112 ngay khi lên duty 2700 (~4,8 m/s, ~52 vòng/s). Có dấu hiệu một cộng hưởng của thân xe hoặc giá kê quanh 50–60 Hz, gần tần số quay bánh ở tốc độ cao.
- Ảnh hưởng khi chạy thật: ở 2 m/s bánh quay ~22 Hz. Dao động gyro đối xứng nên tích phân yaw gần như triệt tiêu. Nhưng `Lift_Update` và `collision.c` dùng gia tốc kế / gyro tức thời, rung lớn có thể làm báo nhấc / va chạm giả. Chưa kiểm trên sàn.

## Hệ số đề xuất của firmware — không áp dụng

```
trai: Ks 92 Kf 0.4984 Ka 0.03233 Kp 1.4953 Ki 7.68 (tau 65 ms)
phai: Ks 94 Kf 0.4866 Ka 0.03226 Kp 1.4598 Ki 7.34 (tau 66 ms)
```

Đây là số **không tải** (`tau` 65 ms trên giá so với ~274 ms+ trên sàn, Ks ~90 so với 350 / 270 trên sàn). Lần 9 đã cho thấy hạ `Ka` / đổi `Ki` theo số không đúng tải làm RMS tăng gấp ~2,5 lần. Giữ nguyên bộ Lần 8/10 trong `pid.c`.

## Đề xuất (chưa làm gì với code)

1. **Đo lại trên sàn** `Motor_Char_Sequence(CHAR_RUN_FLOOR)` (bài 4–5, sàn trống ≥ 1 m) để xem chiều lùi bánh trái trên sàn còn cần thêm PWM không. Nếu đường khớp sàn trái lùi ≈ tới (Ks lùi − Ks tới < ~30 PWM), cân nhắc hạ `Ks_rev` trái từ 425 về 0 (= `Ks`), rồi chạy bài 5 lần nữa so RMS lùi với lần 10.
2. **Kiểm tra cơ khí bánh** trước khi chạy tốc độ cao: độ đảo của bánh / lốp, vít motor, bánh răng. Cách nhanh: chạy lại bài 3 (`CHAR_RUN_STEP_STAND`) trên giá kê cứng hơn, hoặc cầm chắc thân xe. Nếu `gz` vẫn ±15 °/s ở bước 3000 thì nguồn rung là ở bánh / motor, không phải giá.
3. Lần sau không định quay tay thì bỏ bài 1 (`CHAR_RUN_SWEEP | CHAR_RUN_STEP_STAND`).

Số liệu trên chỉ từ giá kê, chưa kiểm trên sàn.
