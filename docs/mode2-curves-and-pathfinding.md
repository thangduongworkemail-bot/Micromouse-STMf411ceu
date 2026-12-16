# Tổng hợp Hệ số các Khúc cua & Thuật toán Chọn đường MODE 2

Tài liệu trích xuất và kiểm chứng trực tiếp từ mã nguồn [pid.h](../Core/Inc/pid.h), [pid.c](../Core/Src/pid.c), [solving_maze.h](../Core/Inc/solving_maze.h) và [solving_maze.c](../Core/Src/solving_maze.c) (cập nhật 15/12/2026).

---

## 1. Tổng quan Kiến trúc Quỹ đạo & Quy hoạch MODE 2

```mermaid
flowchart TD
    A["Maze_StartSpeedRun()"] --> B["Flood_Fill(SPEED_RUN, false) - Du phong 4 huong"]
    B --> C{"MAZE_DIAG_SPEEDRUN == 1?"}
    C -- "Co (Mac dinh)" --> D["Edge_Dijkstra_Plan() - 3072 trang thai, 15 dong tac"]
    D -- "Thanh cong" --> F["RunQueue_EmitFromActs() -> run_queue[128]"]
    D -- "That bai" --> E["Path_CompileDiagonal() - Truot cua so tren duong 4 huong"]
    E --> F
    F --> G["RunQueue_FinalizeSpeeds() - Backward Speed Pass"]
    G --> H["ST_RUN_DECIDE -> CMD_REQ_RUN_QUEUE"]
    H --> I["TIM9 ISR 2 ms noi truc tiep RSEG_STRAIGHT <-> RSEG_ARC"]
    I --> J["Dung tai tam o dich -> ST_RUN_GOAL_BEEP"]
    J --> K["Maze_StartReturn() - Quay ve (0,0)"]
    C -- "Khong" --> L["Chay 4 huong co trong so (SS90 + SS90_WIDE)"]
```

---

## 2. Hệ số Toàn bộ các Khúc cua

### 2.1. Mô hình đường cong $C^2$ thống nhất (`Sin² – Const Arc – Cos²`)

Mọi cung cua trong `curve_specs[]` ([pid.c](../Core/Src/pid.c)) đều neo đầu và cuối tại **trung điểm cạnh ô (Edge Midpoint)**, sử dụng chung hàm độ cong `Curve_EvalC2`:

$$
\kappa(s) = \begin{cases}
\kappa_{\max} \sin^2\!\left(\dfrac{\pi s}{2 L_t}\right), & 0 \le s < L_t \\
\kappa_{\max}, & L_t \le s < L_t + L_c \\
\kappa_{\max} \cos^2\!\left(\dfrac{\pi (s - L_t - L_c)}{2 L_t}\right), & L_t + L_c \le s \le 2L_t + L_c
\end{cases}
$$

- Chiều dài cung: $L_{\text{arc}} = 2 L_t + L_c$; góc xoay $\Delta\theta_{\text{rad}} = \kappa_{\max}(L_t + L_c)$; bán kính nhỏ nhất $R_{\min} = 1 / \kappa_{\max}$.

### 2.2. Bảng 1A — Thông số hình học 8 cung MODE 2 (`curve_specs[0..7]`)

Thân xe chuẩn: dài `100 mm` (đuôi `-30 mm`, mũi `+70 mm`), rộng `80 mm`, `TRACK_WIDTH_MM = 76,0 mm`, ô mê cung `180 mm`, tường & trụ góc `12 mm`.

| Loại cung (`CurveType_t`) | Góc (°) | $L_t$ (mm) | $L_c$ (mm) | $L_{\text{arc}}$ (mm) | $R_{\min}$ (mm) | $\kappa_{\max}$ ($\text{mm}^{-1}$) | `pre_mm` | `post_mm` | Khe hở (Chuẩn / Lệch ±5 mm, ±2°) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `CURVE_SS90` | 90 | 77,00 | 0,00 | 154,00 | 49,0 | 0,02040 | 0,00 | 0,00 | 22,6 / 20,8 mm |
| `CURVE_SS180` | 180 | 23,92 | 258,35 | 306,19 | 89,8 | 0,01113 | 0,00 | 0,00 | 14,5 / 11,4 mm |
| `CURVE_SD45` | 45 | 91,50 | 0,00 | 183,00 | 116,5 | 0,00858 | 85,39 | 32,67 | 15,0 / 2,5 mm |
| `CURVE_DS45` | 45 | 91,50 | 0,00 | 183,00 | 116,5 | 0,00858 | 32,67 | 85,39 | 15,0 / 7,7 mm |
| `CURVE_SD135` | 135 | 61,50 | 79,50 | 202,50 | 59,8 | 0,01671 | 1,31 | 75,86 | 15,2 / 5,0 mm |
| `CURVE_DS135` | 135 | 61,50 | 79,50 | 202,50 | 59,8 | 0,01671 | 75,86 | 1,31 | 15,2 / 7,9 mm |
| `CURVE_DD90` | 90 | 67,50 | 0,00 | 135,00 | 43,0 | 0,02327 | 48,38 | 48,38 | 15,1 / 7,8 mm |
| `CURVE_SS90_WIDE` | 90 | 110,00 | 0,00 | 220,00 | 70,0 | 0,01428 | 141,43 | 141,43 | 27,5 / 25,0 mm |

### 2.3. Bảng 1B — Bảng vận tốc động lực học `MPROF_RUN` (`Curve_ProfileC2`, 70 điểm)

Giới hạn `MPROF_RUN`: `wheel_max = 2200 mm/s`, `a_lat = 4000 mm/s²`, `a_wheel = 4500 mm/s²`, `decel = exit_accel = 4500 mm/s²`, khóa riêng `MP_RUN_VMAX_*`.

| Loại cung | Khóa `MP_RUN_VMAX_*` (mm/s) | $v_{\text{vào}} = v_{\text{ra}}$ (mm/s) | $v_{\min}$ chậm nhất (mm/s) | $v_{\text{giữa max}}$ (mm/s) | Thời gian cung $t_{\text{arc}}$ (ms) | Bánh trong min (mm/s) | Bánh ngoài max (mm/s) | $v_{\text{safe}}$ hằng (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `CURVE_SS90` | 630 | 630,0 | 442,8 | 630,0 | 297,7 | 99,5 | 806,3 | 420,1 |
| `CURVE_SS180` | 590 | **450,4** | 402,6 | 590,0 | 565,9 | 247,6 | 839,5 | 355,0 |
| `CURVE_SD45` | 900 | 900,0 | 682,6 | 900,0 | 233,7 | 460,0 | 952,4 | 647,6 |
| `CURVE_DS45` | 900 | 900,0 | 682,6 | 900,0 | 233,7 | 460,0 | 952,4 | 647,6 |
| `CURVE_SD135` | 610 | 610,0 | 489,3 | 610,0 | 393,8 | 178,6 | 816,2 | 464,1 |
| `CURVE_DS135` | 610 | 610,0 | 489,3 | 610,0 | 393,8 | 178,6 | 816,2 | 464,1 |
| `CURVE_DD90` | 560 | 560,0 | 414,6 | 560,0 | 288,3 | 48,0 | 793,1 | 393,3 |
| `CURVE_SS90_WIDE` | 820 | 820,0 | 529,3 | 820,0 | 339,4 | 242,1 | 871,7 | 502,1 |

### 2.4. So sánh 3 hồ sơ tốc độ & cung `MODE 1 / 3`

| Tham số | `MPROF_BASE` | `MPROF_SEARCH` (MODE 1 / 3) | `MPROF_RUN` (MODE 2) |
|---|---:|---:|---:|
| Vận tốc thẳng tối đa | 300 mm/s | 800 mm/s | **2000 mm/s** |
| Ramp tâm / Ramp lái | 2000 / 2000 mm/s² | 3800 / 3800 mm/s² | **5000 / 8000 mm/s²** |
| Phanh / Tăng nửa sau cung | 1000 / 1000 mm/s² | 3400 / 1000 mm/s² | **4500 / 4500 mm/s²** |
| `a_lat` / `a_wheel` / `wheel_max` | 3000 / 1500 / 450 | 3000 / 1500 / 450 | **4000 / 4500 / 2200** |
| Khóa cua (`curve_vmax_mms`) | không khóa | **400 mm/s** | 1000 mm/s + `MP_RUN_VMAX_*` |

- **Cua `MODE 1 / 3`:** Cua thường 90° (`L = 140 mm`, $R_{\min} = 44,6\text{ mm}$, $D = 81,8\text{ mm}$, vào `339` / giữa `243` / ra `335 mm/s`) và cua khẩn cấp bất đối xứng (`L1 = 96,7 mm`, `L2 = 57,2 mm`, $R_{\min} = 49,0\text{ mm}$).
- **Ổn định trong cung MODE 2:** dẫn pha `MP_RUN_CURVE_LEAD_S = 5 ms`, kết thúc/kéo dài theo gyro (`CQ_GYRO_TOL = 1,0°`, `MIN_FRAC = 0,75`, `EXTEND = 20 mm`), né va chạm theo 10 lát cắt (`CQ_AVOID_ENABLE = 1`, `±5°`), hiệu chỉnh tường trước đầu cung (`FRONT_FIX_ENABLE = 1`, `EDGE = 104 mm`, `MAX_CORR = ±20 mm`).

---

## 3. Thuật toán Chọn Đường đi Ngắn nhất ở MODE 2

### 3.1. Không gian trạng thái Đồ thị Cạnh (`Edge_Dijkstra_Plan`, 3.072 trạng thái)

$$
\text{state}(x, y, d, m) = \big((16x + y)\cdot 4 + d\big)\cdot 3 + m \in [0,\; 3071]
$$

- `(x, y)` $\in [0..15]$: ô bước vào; `d` $\in \{0:\text{N}, 1:\text{E}, 2:\text{S}, 3:\text{W}\}$: hướng qua cạnh; `m` $\in \{\text{ORTHO}, \text{DIAG\_L}, \text{DIAG\_R}\}$.
- Xuất phát: `(0, 1, DIR_N, EMODE_ORTHO)`. Đích: bất kỳ ô đích nào vào theo `EMODE_ORTHO`.

### 3.2. Trọng số thời gian vật lý (`Ed_BuildCostTable`, đơn vị `0,5 ms`, $v_0 = 1750\text{ mm/s}$, $a_d = 4500\text{ mm/s}^2$)

$$
t_{\text{curve}} = \frac{L_{\text{arc}}}{v_{\text{arc}}} + \frac{\text{pre} + \text{post}}{v_0} + \frac{(v_0 - v_t)^2}{a_d \cdot v_0}
$$

| ID | Động tác | Chuyển chế độ | Số ô | Cung dùng | Trọng số (`0,5 ms`) | Thời gian quy đổi |
|---:|---|---|---:|---|---:|---:|
| 0 | `EACT_ORTHO` | ORTHO → ORTHO | 1 | Thẳng `180 mm` | **206** | 102,9 ms |
| 1, 2 | `EACT_SS90_L / R` | ORTHO → ORTHO | 1 | `CURVE_SS90` | **874** | 437,0 ms |
| 3, 4 | `EACT_SS90W_L / R` | ORTHO → ORTHO | 3 | `CURVE_SS90_WIDE` | **1182** | 591,0 ms |
| 5, 6 | `EACT_SS180_L / R` | ORTHO → ORTHO | 2 | `CURVE_SS180` | **1789** | 894,5 ms |
| 7, 8 | `EACT_SD45_L / R` | ORTHO → DIAG | 2 | `CURVE_SD45` | **725** | 362,5 ms |
| 9, 10 | `EACT_SD135_L / R` | ORTHO → DIAG | 2 | `CURVE_SD135` | **1082** | 541,0 ms |
| 11 | `EACT_DIAG` | DIAG → DIAG | 1 | Chéo `127,28 mm` | **146** | 72,7 ms |
| 12 | `EACT_DS45` | DIAG → ORTHO | 2 | `CURVE_DS45` | **725** | 362,5 ms |
| 13 | `EACT_DS135` | DIAG → ORTHO | 2 | `CURVE_DS135` | **1082** | 541,0 ms |
| 14 | `EACT_DD90` | DIAG → DIAG | 2 | `CURVE_DD90` | **952** | 476,0 ms |

- **Cua rộng vs cua thường:** `SS90_WIDE` (`591 ms`) thắng `ORTHO + SS90 + ORTHO` (`642,8 ms`) khoảng `52 ms`.
- **Cầu thang chéo 6 ô:** `SD45 + 2×DIAG + DS45` (`870,4 ms`) nhanh hơn `5 × SS90` (`2185 ms`) tới **2,5 lần**.
- **Lưu ý `SS180` vs `SS90 + SS90`:** Do `SS180` có `v_in = 450,4 mm/s` chịu phạt phanh lớn hơn `SS90` (`630 mm/s`), trong `Ed_BuildCostTable` hiện tại `SS180` (`894,5 ms`) nhỉnh hơn ghép `SS90 + SS90` (`874,0 ms`) `20,5 ms`.

### 3.3. Biên dịch `run_queue[128]` & Duyệt ngược vận tốc (`RunQueue_FinalizeSpeeds`)

- `RunQueue_EmitFromActs()` gộp các bước thẳng liên tiếp cùng `post_mm` cung trước và `pre_mm` cung sau thành `RSEG_STRAIGHT`, gắn `front_ref_mm = 104 - pre_mm` cho `SS90 / SS180 / SD135` có tường trước (`dist >= 40 mm`).
- `RunQueue_FinalizeSpeeds()` duyệt ngược từ `rq_len - 1 → 0` với $a_{\text{dec}} = 4500\text{ mm/s}^2$:
  - Đoạn thẳng: $v_{\text{allow}} = \sqrt{v_{\text{end}}^2 + 2 a_{\text{dec}} L_{\text{seg}}}$, $v_{\text{req}} = \min(v_{\max}, v_{\text{allow}})$.
  - Cung cua: $v_{\max} \leftarrow \min(v_{\max}, v_{\text{req}})$ (đảm bảo cung trước tự hạ tốc độ nếu đoạn đệm phía sau quá ngắn, kể cả đệm `1,31 mm` của `SD135 / DS135`).
- Ngắt TIM9 (2 ms) nạp nối tiếp `run_queue[++rq_idx]` trực tiếp trong `Arbiter_DispatchQueueSeg()`, triệt tiêu hoàn toàn lỗi trễ `CHAIN_REFUSED`.
