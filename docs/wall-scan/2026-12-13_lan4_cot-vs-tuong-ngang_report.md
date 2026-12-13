# Báo Cáo Phân Tích `Wall_Scan_4Cells_Test`: Lượt 1 (Chỉ Cột) vs Lượt 2 (Cột + Tường Ngang)

- **Bản firmware đo:** Đã áp dụng `WHEEL_DIAMETER = 28,30 mm`, bảng `ir_side_l / ir_side_r` mới, cấu hình `MPROF_RUN` (`dist_cmd = 720,0 mm`, `v_cmd = 300 mm/s`, `dt = 2 ms`).
  - **Lượt 1 (chỉ có cột):** `dist_meas = 718,9 mm`, `run_ms = 2625 ms`, `1363` mẫu, `yaw` trong `-0,31° … +0,29°`, `in_center = 1` đạt `100 %`.
  - **Lượt 2 (cột + tường ngang):** `dist_meas = 719,2 mm`, `run_ms = 2589 ms`, `1345` mẫu, `yaw` vọt tới **`-4,59°`**, `in_center = 1` đạt `100 %`.

---

## 1. Đồ Thị So Sánh 2 Lượt (`s_mm` ↔ `IRL/IRR`, `dL/dR`, `IRFL/IRFR/dF`, Vận Tốc & `yaw`)

![Đồ thị so sánh Wall Scan Lượt 1 (chỉ có cột) và Lượt 2 (thêm tường ngang)](2026-12-13_lan4_cot-vs-tuong-ngang.png)

---

## 2. Kiểm Chứng Chu Kỳ Cột & `WHEEL_DIAMETER = 28,30 mm`

Khoảng cách đo được giữa 4 đỉnh cột liên tiếp (chu kỳ lý thuyết `180,0 mm / ô`):

| Lượt & Mắt | Đỉnh Cột 1 → 2 → 3 → 4 (`s_mm`) | Khoảng cách từng ô (`Δs`) | Trung bình / ô |
| :--- | :--- | :--- | :---: |
| **L1 — `IRL`** | `61,6 → 240,0 → 413,7 → 590,0` | `178,4 / 173,7 / 176,3 mm` | `176,1 mm` |
| **L1 — `IRR`** | `73,3 → 248,0 → 428,3 → 606,5` | `174,7 / 180,3 / 178,2 mm` | `177,7 mm` |
| **L2 — `IRL`** | `77,5 → 260,4 → 440,7 → 618,2` | **`182,9 / 180,3 / 177,5 mm`** | **`180,2 mm`** |
| **L2 — `IRR`** | `74,9 → 246,4 → 419,8 → 598,5` | `171,5 / 173,4 / 178,7 mm` | `174,5 mm` |
| **Tổng trung bình 12 bước** | — | — | **`177,1 mm` (`-1,6 %`)** |

- **Kết luận đường kính bánh:** Đổi từ `30,0 mm` → `28,30 mm` đã đưa sai số quãng đường từ `+6,0 %` về **`-1,6 %`** (chỉ hụt ~`2,9 mm / ô`). Nếu muốn khớp sát `180,0 mm` tuyệt đối, giá trị tối ưu nằm quanh **`28,75 mm`** (`28,30 × 180,0 / 177,1`).

---

## 3. Phân Tích Xung Cột Đơn (Lượt 1) — Mức Độ An Toàn Với Bộ Nhận Tường

| Mắt bên (Lượt 1 — chỉ cột) | Đỉnh ADC | `d_min` tại đỉnh cột | Bề rộng xung `<= 80 mm` | Tác động lên thuật toán hiện tại |
| :--- | :---: | :---: | :---: | :--- |
| **`IRL` (trái)** | `416 – 498` | `74 – 83 mm` | `0 – 12,7 mm` | **An toàn tuyệt đối:** không chạm `68 mm`, không kích `PostEdge` / `Wall_Center` |
| **`IRR` (phải)** | `1070 – 1461` | **`44 – 53 mm`** | **`21,6 – 25,0 mm`** | Chạm dưới `68 mm` nhưng bề rộng `< 30 mm` → **không kích** `Wall_CenterOffset` (`STABLE = 30 mm`) và **không kích** `PostEdge` (`MIN_WALL = 30 mm`) |

- **Cửa sổ nhận tường `SideWallHold` (`[k·180 − 140, k·180 − 130]`):** Các đỉnh cột xuất hiện tại `s ≈ 62..73`, `240..248`, `414..428`, `590..607 mm` (tức `161..174 mm` trước tâm ô kế tiếp), **nằm hoàn toàn ngoài cửa sổ nhận tường `140 → 130 mm`** → không gây nhận nhầm cột thành tường dọc.

---

## 4. Phân Tích Ảnh Hưởng Của Tường Ngang (Lượt 2) & Hiện Tượng Kích `Wall_Avoid`

So với Lượt 1, Lượt 2 có **2 thay đổi rất rõ ràng trên đồ thị**:

1. **Xung bên trái (`IRL`) mạnh và rộng hơn, dịch trễ `~16–28 mm` theo hướng tiến:**
   - Do xe ở Lượt 2 dạt dần sang trái kết hợp phản xạ từ **mặt tường ngang gắn vào hàng cột bên trái**, đỉnh `IRL` tăng dần từ `711 → 1022 → 1550 → 2064 ADC` (`dL_min` giảm **`56 → 39 → 22 → 11 mm`**), bề rộng xung dưới `80 mm` tăng từ `7–12 mm` lên **`18–22 mm`** (trong khi `IRR` giảm dần xuống `90–108 mm`).
2. **Kích hoạt `Wall_Avoid` ngay trên xung cột có tường ngang (Panel 4 — gai `yaw` tím):**
   - Tại **Cột 3 (`s ≈ 445 mm`, `dL = 22 mm`)**, `Wall_Avoid` lập tức bẻ lái mạnh sang phải làm `yaw` tụt **`-1,9°`**.
   - Tại **Cột 4 (`s ≈ 618–630 mm`, `dL = 11 mm`)**, `Wall_Avoid` bẻ lái gắt sang phải làm `yaw` tụt tới **`-4,59°`** rồi PD giữ hướng mới kéo lại về `+0,56°`.
   - **Ý nghĩa trực tiếp cho việc chỉnh `Wall_Avoid` (`30 mm`, `×1,3`):**
     - Ở Cột 3 (`dL = 22 mm`) và Cột 4 (`dL = 11 mm`), phản xạ né của `Wall_Avoid` **đã thực sự cứu xe khỏi va vào cột** khi xe dạt sát sang trái!
     - Tuy nhiên, ở Cột 2 (`dL = 39 mm`) khi xe vẫn còn cách cột khá an toàn, nếu mở ngưỡng `AVOID_STRAIGHT_GAP_MM` lên tới `30 mm` + tăng `1,3×` thì **phải giữ nguyên `AVOID_SETTLE_MS` (chống dùng `-dc/dt` trên xung cột mới hiện)** để tránh né giật khi xe chỉ đi ngang qua cột có tường ngang ở khoảng cách `30–35 mm`.
3. **Ảnh hưởng lên cảm biến trước (`IRFL`, `IRFR`, `dF_mm`):**
   - Trong đoạn `s = 0..450 mm`, tường ngang làm nền phản xạ trước tăng nhẹ (`dF_mm` thấp hơn Lượt 1 khoảng `40–90 mm`, ở mức `280–340 mm`), nhưng vẫn **xa trên ngưỡng `WALL_SLOW_MM = 140 mm`** nên không làm xe giảm tốc nhầm.
   - Ở cuối hành lang (`dF <= 150 mm`, gần tường chắn trước), độ dốc `dF/ds` đã rất đẹp ở cả 2 lượt: **`-0,862`** (`RMSE = 1,38 mm`, L1) và **`-0,885`** (`RMSE = 1,95 mm`, L2).

---

## 5. Kết Luận Ngắn Gọn

1. **`WHEEL_DIAMETER = 28,30 mm` đã giải quyết gần triệt để sai số `+6 %`** (12 bước cột đạt trung bình `177,1 mm`, có thể tinh chỉnh cuối cùng lên **`28,75 mm`** để khớp đúng `180,0 mm`).
2. **Xung cột đơn (Lượt 1) an toàn với bộ nhận tường hiện tại:** bề rộng xung `<= 80 mm` chỉ `0–25 mm` (`< 30 mm`), nằm ngoài cửa sổ `140 → 130 mm` của `SideWallHold`, không gây kích nhầm `Wall_CenterOffset` hay `PostEdge`.
3. **Tường ngang (Lượt 2) làm tăng phản xạ `IRL` tại cột và dịch đỉnh cột trễ `~16–28 mm`:** `Wall_Avoid` đã phản xạ đúng khi xe dạt sát cột (`dL = 22 mm` → `yaw = -1,9°`, `dL = 11 mm` → `yaw = -4,59°`), nhưng cũng nhắc ta **cần giữ cơ chế chống đạo hàm `-dc/dt` ở mép cột (`AVOID_SETTLE_MS`)** nếu nâng ngưỡng tránh tường thẳng lên `30 mm`.
