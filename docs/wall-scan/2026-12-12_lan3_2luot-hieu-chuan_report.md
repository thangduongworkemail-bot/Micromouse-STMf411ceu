# Báo Cáo Phân Tích Đầy Đủ `Wall_Scan_4Cells_Test` — 2 Lượt Liên Tiếp (`[2026-12-12_lan3_2luot-hieu-chuan.log](2026-12-12_lan3_2luot-hieu-chuan.log)`)

- **Bài đo:** 2 lượt liên tiếp `Wall_Scan_4Cells_Test` (`MPROF_RUN`, `dist_cmd = 720,0 mm`, `v_cmd = 300 mm/s`, `ramp = 5000 mm/s²`, `decel = 4500 mm/s²`, `dt = 2 ms`).
  - **Lượt 1:** `dist_meas = 718,6 mm`, `run_ms = 2538 ms`, `1320` mẫu, `result = OK`.
  - **Lượt 2:** `dist_meas = 719,0 mm`, `run_ms = 2556 ms`, `1329` mẫu, `result = OK`.
- **Mốc phần cứng hiện hành ([Core/Inc/pid.h](../../Core/Inc/pid.h)):** `WHEEL_DIAMETER_L = WHEEL_DIAMETER_R = 30,0 mm`, `ENCODER_CPR = 140`, `tail_to_axle_mm = 30,0 mm`, `wall_ctr = 44,0 mm`.

---

## 1. Đồ Thị So Sánh 2 Lượt (`s_mm` ↔ IR, `dL/dR/dF`, Lệch Tâm, `yaw`, Vận Tốc)

![Đồ thị 4 tầng so sánh 2 lượt Wall_Scan liên tiếp theo quãng đường s_mm](2026-12-12_lan3_2luot-hieu-chuan.png)

---

## 2. Đánh Giá Độ Lặp Lại Giữa 2 Lượt (Repeatability)

Hai lượt chạy liên tiếp **trùng khớp nhau gần như tuyệt đối** trên toàn bộ hành trình `720 mm`:

| Đại lượng | Lượt 1 | Lượt 2 | Chênh lệch (L2 − L1) | Đánh giá |
| :--- | :---: | :---: | :---: | :--- |
| Quãng đường đo `dist_meas` | `718,6 mm` | `719,0 mm` | `+0,4 mm` | Rất ổn định |
| Vận tốc hành trình (`100..650 mm`) | `309,8 ± 11,3 mm/s` | `310,1 ± 9,6 mm/s` | `+0,3 mm/s` | Khớp tuyệt đối *(dư +10 mm/s so với 300)* |
| Cạnh mất tường phải (`dR > 80`) | `92,6` / `474,9 mm` | `92,9` / `475,0 mm` | **`+0,3` / `+0,1 mm`** | Lặp lại dưới `0,5 mm` |
| Cạnh có tường phải (`dR <= 80`) | `258,2` / `639,9 mm` | `258,5` / `639,2 mm` | **`+0,3` / `-0,7 mm`** | Lặp lại dưới `1 mm` |
| Cạnh mất/có tường trái (`dL`) | `67,0 / 258,2 / 450,7 / 639,5` | `70,7 / 261,5 / 453,1 / 639,9` | `+0,4 … +3,7 mm` | Rất ổn định |
| Sai khác trung bình `dR_mm` / `dL_mm` | — | — | **`+0,27 ± 1,89 mm`** / `-0,50 ± 8,52 mm` | Cảm biến IR ổn định, không nhiễu ngẫu nhiên |
| Góc hướng `yaw_deg` (min..max / cuối) | `-0,58° .. +1,93°` / `+1,27°` | `-0,41° .. +1,73°` / `+1,69°` | `-0,15 ± 0,45°` | Gyro Z rất ổn định |
| `in_center = 1` | `70,7 %` | `69,8 %` | `-0,9 %` | Hành vi cân tâm giống hệt nhau |

> [!TIP]
> **Kênh mắt trái `IRL` đã hoạt động bình thường trở lại** (`860–1183 ADC`, `dL = 55–71 mm` khi có tường, không còn bị tụt xuống `400–540 ADC` như ở log lần trước).

---

## 3. Ba Phát Hiện Kỹ Thuật Quan Trọng Nhất

### Phát hiện 1 — Sai số hệ thống **`+6,0 %`** trên quãng đường Encoder (`WHEEL_DIAMETER = 30,0 mm` đang quá lớn!)

Trong `WallScan_Log_ISR`, cột `s_mm` là quãng đường **encoder thuần** (`Robot_Distance() - ws_s0`, không bị `PostEdge` dịch). Khoảng cách đo được giữa 2 ô liên tiếp (chu kỳ đúng bằng `2 × 180 = 360,0 mm`) trên **cả 8 cặp cạnh của cả 2 lượt** đều ra **`~381,6 mm`**:

| Cặp cạnh (chu kỳ 2 ô = `360,0 mm`) | Lượt 1 | Lượt 2 | Sai số so với `360,0 mm` |
| :--- | :---: | :---: | :---: |
| `dL` mất tường (`FALL 2 − FALL 1`) | `450,7 − 67,0 =` **`383,7 mm`** | `453,1 − 70,7 =` **`382,4 mm`** | `+23,7` / `+22,4 mm` |
| `dL` có tường (`RISE 2 − RISE 1`) | `639,5 − 258,2 =` **`381,3 mm`** | `639,9 − 261,5 =` **`378,4 mm`** | `+21,3` / `+18,4 mm` |
| `dR` mất tường (`FALL 2 − FALL 1`) | `474,9 − 92,6 =` **`382,3 mm`** | `475,0 − 92,9 =` **`382,1 mm`** | `+22,3` / `+22,1 mm` |
| `dR` có tường (`RISE 2 − RISE 1`) | `639,9 − 258,2 =` **`381,7 mm`** | `639,2 − 258,5 =` **`380,7 mm`** | `+21,7` / `+20,7 mm` |
| **Trung bình cả 8 cặp** | — | — | **`381,6 mm` (`+21,6 mm` = `+6,0 %`)** |

- **Nguyên nhân:** `WHEEL_DIAMETER_L / R` trong [Core/Inc/pid.h](../../Core/Inc/pid.h#L30-L31) đang đặt là **`30,0 mm`**, lớn hơn đường kính lăn hiệu dụng thực tế của lốp trên sàn!
- **Đường kính lăn hiệu dụng thực tế suy ra từ 8 cặp cạnh (nếu ô mê cung đúng `180,0 mm`):**
  $$D_{\text{eff}} = 30{,}0 \times \frac{360{,}0}{381{,}6} \approx \mathbf{28{,}30\text{ mm}}$$
- **Hệ quả cực lớn nếu không sửa:** Sau mỗi `4` ô (`720 mm`), xe sẽ **chạy thiếu tới `~41 mm`** (chỉ đi được `679 mm` thực tế khi encoder tưởng đã đi đủ `720 mm`), vượt xa cửa sổ kẹp `±20 mm` của `PostEdge_Update()` và làm lệch hoàn toàn điểm vào cua ở `MODE 1/2`!

---

### Phát hiện 2 — Cạnh lên (`RISE`) trùng nhau `0 mm`, nhưng cạnh xuống (`FALL`) lệch `22–25 mm` do ngưỡng cứng `80 mm`

- **Sườn lên (`>80 → <=80 mm`, từ khoảng mở gặp trụ/tường mới):**
  - Trái & phải bắt **trùng nhau gần như tuyệt đối**: `258,2` vs `258,2 mm` (L1), `639,5` vs `639,9 mm` (L1), `639,9` vs `639,2 mm` (L2).
- **Sườn xuống (`<=80 → >80 mm`, đi từ có tường sang khoảng mở — chính là cạnh `PostEdge` dùng!):**
  - Bên trái (`dL ≈ 68–71 mm`, sát ngưỡng `80 mm`) cắt `80 mm` sớm hơn bên phải (`dR ≈ 26–36 mm`, rất xa ngưỡng `80 mm`) tới **`22,2 – 25,6 mm`** (`67,0` vs `92,6 mm`; `450,7` vs `474,9 mm`)!
  - Kết quả là bề rộng khoảng mở đo bằng ngưỡng `80 mm` ở bên trái là **`188–191 mm`**, còn bên phải chỉ là **`164–165 mm`**.
- **Ý nghĩa cho `PostEdge_Update()`:** Đây là bằng chứng trực tiếp cho thấy cần **bù theo khoảng cách ngang `p->d_base`** (hoặc bắt theo tỉ lệ sụt tương đối so với `p->ir_base`, ví dụ tụt còn `50 %` giá trị nền thay vì chỉ cắt ngưỡng tuyệt đối `80 mm`).

---

### Phát hiện 3 — Cân tâm hành lang (`dL + dR`) & Cảm biến trước (`dF_mm`)

1. **Độ lệch tâm & lòng hành lang:**
   - Tổng `dL + dR` trung bình khi có 2 tường là **`97,7 ± 8,3 mm`** (L1) và **`97,0 ± 8,0 mm`** (L2) — lớn hơn `88 mm` chuẩn khoảng `~9 mm`, chủ yếu do `IRL` ở dải `60–70 mm` hơi đọc xa hơn thực tế vài mm.
   - Xe xuất phát đã lệch phải `+16,5..+20 mm` (`dL ≈ 70`, `dR ≈ 31–36 mm`) và kết thúc ở mức lệch phải `+19..+23,5 mm` (`dR = 21–26 mm`). Góc lái `yaw` chỉ mới lên `+1,7°..+1,9°` nên chưa đủ mạnh để kéo xe về giữa lòng ô trong các đoạn tường ngắn xen kẽ khoảng hở.
2. **Cảm biến trước (`IRFL`, `IRFR`, `dF_mm`) khi tiến gần tường cuối:**
   - Cả 2 lượt đều nhìn thấy tường trước rất rõ từ `s ≈ 560 mm` tới điểm dừng (`IRFL: 150 → 932`, `IRFR: 130 → 763`, `dF: 250 → 88–91 mm`).
   - Tuy nhiên ngay trong **vùng bảng hiệu chỉnh (`dF <= 150 mm`, `s = 639..718 mm`)**, độ dốc `dF` theo `s_enc` là **`-0,752`** (quy về quãng đường thật sau khi chia `1,06` là **`-0,797`** thay vì `-1,000`), `RMSE = 2,05 mm` (rất mịn). Tức bảng `ir_front_ir/mm` đang **nén khoảng cách trước khoảng ~20 %** ở vùng `88–150 mm` (hoặc tường trước có độ phản xạ khác vật mẫu lúc đo bảng ngày `01/12/2026`).

---

## 4. Kết Luận & Hành Động Ưu Tiên

| Mức độ | Kết luận | Việc cần làm ngay |
| :---: | :--- | :--- |
| **1 (Quan trọng nhất)** | **`WHEEL_DIAMETER = 30,0 mm` đang lớn hơn thực tế ~`6,0 %`** (chu kỳ 2 ô đo ra `381,6 mm` thay vì `360,0 mm` trên cả 8 cặp cạnh) | Đo lại thực tế bằng thước quãng đường xe đi khi chạy lệnh `720 mm` (nếu đúng đi thiếu ~`41 mm` thì đổi `WHEEL_DIAMETER_L/R` trong [Core/Inc/pid.h](../../Core/Inc/pid.h#L30-L31) về **`~28,30 mm`** rồi chạy lại `Wall_Scan` xác nhận chu kỳ 2 ô = `360 ± 2 mm`) |
| **2** | **Độ lặp lại cơ khí & cảm biến rất tốt** (2 lượt lệch `< 0,7 mm` trên sườn phải, `< 0,4 mm` tổng quãng đường; `IRL` đã hết lỗi suy giảm) | Phần cứng encoder, gyro và 4 kênh IR hoạt động ổn định — không phải lỗi ngẫu nhiên |
| **3** | **Sườn mất tường (`FALL`) lệch `22–25 mm` giữa bên gần tường và xa tường** khi cắt ngưỡng cứng `80 mm` | Thêm bù `p->d_base` (hoặc ngưỡng sụt tương đối theo `ir_base`) vào `PostEdge_Update()` để triệt tiêu sai số dọc khi xe lệch tâm |
| **4** | **Tín hiệu `dF_mm` rất mịn (`RMSE = 2 mm`) nhưng độ dốc chỉ `-0,80`** ở dải `88–150 mm` | Nếu cần dừng chính xác bằng `dF_mm` trước tường, kiểm tra lại 3–4 điểm gần (`50, 80, 110, 140 mm`) của bảng `ir_front_ir/mm` trên đúng tường mê cung này |
