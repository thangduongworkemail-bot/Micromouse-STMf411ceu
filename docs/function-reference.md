# Tham chiếu hàm

Tra cứu các hàm quan trọng theo module. Ký hiệu ngữ cảnh: **[ngắt]** = chạy trong ngắt TIM9 hoặc callback I2C;
**[chính]** = luồng chính; **[chính, chặn]** = luồng chính và có vòng chờ / `HAL_Delay`. Hàm `static` (nội bộ file) được
ghi kèm chữ "nội bộ". Số liệu là `#define` hiện tại; quy trình tổng thể xem [business-flows.md](business-flows.md).

Hàm nào được gọi ở bước nào khi giải mê cung: xem [maze-run.md](maze-run.md).

Mục lục: [1. main.c](#1-mainc) · [2. pid.c](#2-pidc) · [3. mpu6500.c](#3-mpu6500c) · [3b. collision.c](#3b-collisionc) · [4. adc.c](#4-adcc) ·
[5. solving_maze.c](#5-solving_mazec) · [6. mode_manager.c](#6-mode_managerc) · [7. flash_storage.c](#7-flash_storagec) ·
[8. maze/maze_viewer.py](#8-mazemaze_viewerpy)

---

## 1. main.c

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `HAL_TIM_PeriodElapsedCallback(htim)` | [ngắt] TIM9, 2 ms | Chỉ xử lý khi `htim->Instance == TIM9`: gọi lần lượt `Motor_Speed_Tick()`, `MPU6500_Tick()`, `(void)Check_Robot_Picked_Up()`. Không có vòng chờ, không in |
| `CDC_Print(str)` | [chính] | Gửi qua USB CDC. Thoát ngay nếu `hUsbDeviceFS.dev_state` ≠ `USBD_STATE_CONFIGURED`. Gọi `CDC_Transmit_FS` lặp khi `USBD_BUSY`; nếu đã bị đánh dấu `host_stalled` hoặc chờ > 20 ms thì bỏ dòng và đặt `host_stalled` = 1 (các dòng sau bỏ ngay cho tới khi gửi được 1 lần) |
| `CDC_WaitHost()` | [chính, chặn] | Lặp: gửi `"\r\n"`, nếu máy tính đọc xong (`TxState` = 0) trong 100 ms thì trả về; không thì chờ 200 ms rồi thử lại. Chặn vô hạn tới khi mở cổng COM (dùng trong các bài test) |
| `UART_Print(str)` | [chính, chặn] | `HAL_UART_Transmit` với timeout = `len × 10000 / BaudRate + 20` ms (9600 baud: 100 ký tự ≈ 104 ms + 20 ms). Không kiểm tra kết quả |
| `UART_WaitStart(prompt)` | [chính, chặn] | Xóa cờ tràn, rồi lặp: in `prompt`, chờ nhận 1 ký tự tối đa 2 s. Dùng trong `Gyro_Spin_Calibrate` |
| `UART_TryRead()` | [chính] | Nếu cờ `RXNE` hoặc `ORE` bật: đọc `DR` (xóa cả 2 cờ), trả ký tự 0..255; không thì −1 |

---

## 2. pid.c

### 2.1 Động cơ và PID vận tốc

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `Motor_PinsConfigured()` | [chính] | 1 nếu PB0 ở AF1 (TIM1) và PA3 ở AF2 (TIM5) theo thanh ghi `MODER` / `AFR` |
| `Motor_Write(ccr_in1, ccr_in2, duty)` | cả hai | `motor_hw_ok` = 0 → ghi 0 cả 2 CCR (thả trôi). Kẹp duty ±2999. duty ≥ 0: IN2 = 3000 (100 %), IN1 = 3000 − duty; duty < 0: IN1 = 3000, IN2 = 3000 + duty. Ghi chân 100 % trước để trạng thái trung gian luôn là phanh |
| `Motor_SetPWM(left, right)` | cả hai | `robot_lifted` → ép cả hai = 0. Lưu `pwm_left/right`, gọi `Motor_Write` với `MOTOR_*_SIGN` |
| `Motor_Init()` | [chính] | Bật base + PWM TIM1 (CH2N, CH3N) và TIM5 (CH4, CH3), `motor_hw_ok = Motor_PinsConfigured()`, bật encoder TIM2 / TIM3, chụp số đếm ban đầu, `Motor_SetPWM(0,0)` |
| `PID_Compute(pid, setpoint, measure, dt)` | [ngắt] | e = setpoint − measure; D theo giá trị đo; gia tốc đặt = Δsetpoint / dt; FF = Kf·sp + Ka·gia tốc ± Ks (theo dấu sp); out = FF + Kp·e + I_mới + Kd·D. Kẹp [out_min, out_max]; I chỉ cập nhật khi chưa bão hòa hoặc sai số kéo ra khỏi bão hòa |
| `PID_Reset(pid, measure)` | [ngắt] | I = 0, prev_measure = measure, prev_setpoint = 0 |
| `Wheel_PID(pid, target, measure)` | [ngắt] | target = 0 → `PID_Reset`, trả 0 (phanh). Ngược lại `PID_Compute(…, CONTROL_DT)` |
| `Ramp(current, target, max_step)` | [ngắt] | Đưa current về target, đổi tối đa max_step |
| `Motor_Speed_Tick()` | [ngắt] | delta = `(int16_t)(CNT − prev)` cho TIM3 (trái) và TIM2 (phải), gọi `Motor_Speed_Control` |
| `Motor_SetSpeed(l, r)` | [chính] | Kẹp ±`MAX_SPEED_MMS` (600), **`motion_mode` = IDLE trước**, đang bị nhấc → `Motor_Stop()`; không thì ghi `target_speed_*`, `motor_pid_enable` = 1. Hủy mọi chuyển động đang chạy |
| `Motor_Stop()` | cả hai | `motion_mode` = IDLE, `motor_pid_enable` = 0, target = 0, `Motor_SetPWM(0,0)` (phanh ngay) |

**`Motor_Speed_Control(int16_t delta_left, int16_t delta_right)`** — [ngắt], gọi từ `Motor_Speed_Tick`
- Đọc: delta encoder, `robot_lifted`, `motor_pid_enable`, `target_speed_*`. Ghi: `speed_*_mms`, `dist_*_mm`, `odo_*_mm`,
  `ref_speed_*`, PWM, `pid_log` / `spin_rec` khi bài test đang ghi.
- Các bước:
  1. raw = `ENC_SIGN × delta × MM_PER_COUNT / CONTROL_DT`; `speed += 0,3 × (raw − speed)`.
  2. `dist += raw × CONTROL_DT` (không lọc); quãng tâm ≠ 0 → `odo_x/y += d × cos/sin(Robot_Heading())`.
  3. `IR_Tick()`.
  4. Bị nhấc mà còn PID / chuyển động → `Motion_OnLifted()` (lưới an toàn khi luồng chính vừa bật lại lệnh).
  5. `Motion_Update()`.
  6. `Gyro_Spin_Calibrate` đang ghi → mỗi 5 chu kỳ lưu (hướng, chênh quãng 2 bánh, IRFL + IRFR thô).
  7. `motor_pid_enable` = 0: nếu PID vừa chạy ở chu kỳ trước thì `Motor_SetPWM(0,0)` đúng 1 lần; ref = 0, reset 2 PID,
     thoát (PWM do luồng chính đặt tay được giữ nguyên).
  8. Ngược lại: `ref = Ramp(ref, target, 2000 × 0,002)`; `Motor_SetPWM(Wheel_PID(trái), Wheel_PID(phải))`; ghi
     `pid_log` nếu `PID_Test` đang ghi.

### 2.2 Vòng ngoài chuyển động

**`Motion_Update()`** — nội bộ, [ngắt], gọi trong `Motor_Speed_Control`
- Luôn làm (kể cả khi IDLE): lọc `heading_rate_f` (τ 20 ms) từ `yaw_scale × yaw_rate_dps`; `front = max(IR_FL_Filt,
  IR_FR_Filt)`, `front_rate` (đạo hàm lọc τ 10 ms).
- IDLE → xóa bộ đếm settle và `wall_center_e`, thoát.
- `head_err = heading_target − Robot_Heading()`. HOLD: quấn head_err về ±180 bằng cách dời `heading_target` từng 360°.
- Ghi thống kê `motion_max_err` (TURN: độ vượt đích; khác: |lệch|).
- Không phải HOLD, không phải STRAIGHT, và |head_err| > `motion_abort_deg` (quay: |góc| + 30; cua: 30) → `MOTION_ABORT`,
  target = 0, thoát. Đi thẳng không hủy theo lệch hướng từ 25/10/2026 (người dùng báo lỗi lệch 30° sau khi quay liên tục).
- CURVE → `Curve_Update()`: trả 2 (dừng vì tường) → thoát; 3 (cua nối vừa ra cung, đã chuyển sang STRAIGHT) → tính lại
  head_err và xử lý tiếp như STRAIGHT ngay trong chu kỳ này.
- `w_pd = 20 × head_err − 0,5 × heading_rate_f`.
- STRAIGHT: traveled, remaining; tới đích khi |remaining| < 2 mm (khi đó v = 0, w = 0). Chưa tới:
  `v = Motion_Profile(remaining, move_speed_mms, 1000)` → điểm hãm (nếu `move_slow_v` > 0 và v > 0):
  `v ≤ √(v_slow² + 2·1000·max(s_slow − traveled, 0))` → `Clamp(v, Straight_SpeedCeiling())` → nếu `move_wall` và v > 0:
  dừng khi `front + max(front_rate,0)·0,04 ≥ 1700` (`MOTION_WALL`, thoát), `v ≤ Wall_SpeedLimit(front)`, tránh tường bên
  (+20 × kẹp(0,1 × (R − 1200)⁺ − 0,1 × (L − 1200)⁺, ±10°)) → cân giữa ô (+20 × `Wall_CenterOffset`) → `w = Clamp(w_pd, 90)`.
- HOLD → `Hold_Update()`. TURN → tới đích khi |head_err| < 1°; `w = Motion_Profile(head_err, 300, 1500)`.
- Tách bánh: dv = w × π/180 × 38; STRAIGHT / CURVE không kẹp, TURN / HOLD kẹp ±600 mm/s.
- Hoàn thành: tới đích và cả 2 bánh < 10 mm/s liên tục 60 ms → `motion_result` = `MOTION_OK` (hoặc
  `MOTION_CURVE_BLOCKED` nếu là cua đã bị hủy), `motion_mode` = IDLE.

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `Robot_Heading()` | cả hai | `yaw_scale × yaw_angle` (độ, dương = trái, không quấn) |
| `Robot_Distance()` (nội bộ) | cả hai | Quãng tâm xe = (dist trái + dist phải) / 2 |
| `Motion_Profile(rem, vmax, a)` (nội bộ) | [ngắt] | `min(√(2·a·\|rem\|), vmax)` mang dấu của rem |
| `Wall_SpeedLimit(front)` (nội bộ) | [ngắt] | `front` ≤ 500 → không giới hạn. Ngược lại nội suy v² theo 1/√IR từ v_max (ở 500) tới 80 mm/s (ở 1700). Nếu `move_speed_mms` > 600 thì v_max = max(600, `straight_vpeak`) |
| `Straight_SpeedCeiling()` (nội bộ) | [ngắt] | Bánh nào \|PWM\| ≥ 2999 − 200: trần = max(tốc độ đo, 600); không thì trần tăng 300 mm/s² tới `move_speed_mms`. Ghi nhận `straight_vpeak` |
| `Wall_CenterOffset(v, front)` (nội bộ) | [ngắt] | Có tường trái khi L ≥ `IR_L_ToRef(130)`, phải khi R ≥ 130; không tường hoặc `front` > 600 → 0. eL = 1 − √(L0/L), eR = √(R0/R) − 1 (L0 = `IR_L_ToRef(240)`, R0 = 280); 2 bên → trung bình; lọc τ 20 ms; ra `kẹp(−60·e, ±5°) × min(v/150, 1)` (độ, dương = sang trái) |
| `Motion_Begin()` | [chính, chặn] | `Motor_SetSpeed(0,0)`, `MPU6500_ZeroGyroZ()` (~0,5 s), `Motion_SetOrigin()` |
| `Motion_SetOrigin()` | [chính] | `Motor_SetSpeed(0,0)`, `heading_target = Robot_Heading()`, odometry = 0, `heading_set` = 1 |
| `Motion_OnLifted()` | [ngắt] | Đang có chuyển động → `motion_result` = `MOTION_LIFTED`; `Motor_Stop()` |
| `Motion_OnPlaced()` | [ngắt] | `heading_target = Robot_Heading()` (yaw vừa = 0), `heading_set` = 1, odometry = 0 |
| `Motion_Start(mode)` (nội bộ) | [chính] | `motor_hw_ok` = 0 hoặc `imu_ready` = 0 → `MOTION_NOT_READY`, trả 0; `robot_lifted` → `MOTION_LIFTED`, trả 0. Không thì xóa thống kê, HOLD thì `Wall_Reset()`, `motion_result` = RUNNING, **ghi `motion_mode` sau cùng**, trả 1 |
| `Motion_Wait(timeout)` (nội bộ) | [chính, chặn] | Chờ `motion_mode` = IDLE; quá giờ → `Motor_SetSpeed(0,0)`, `MOTION_TIMEOUT`. ABORT → `Motor_Stop()`. Trả 1 nếu `MOTION_OK` |
| `Straight_Prepare(dist, speed)` (nội bộ) | [chính] | `Motion_Begin` nếu chưa có gốc; `Motor_SetSpeed(0,0)`; đặt `move_start_mm`, đích, tốc độ, trần, xóa điểm hãm, `move_wall = wall_guard && dist > 0`. Trả timeout = 5000 + 2000 × \|dist\| / min(speed, 600) ms |

### 2.3 API chặn (bài test, ví dụ trong `main`)

| Hàm | Trả về | Mô tả |
| :--- | :--- | :--- |
| `Move_Straight(dist, speed)` | 1 xong, 0 hỏng, 2 dừng trước tường + căn được | speed < 1 hoặc \|dist\| < 2 → bật `MOTION_HOLD` và trả ngay (đã HOLD thì không làm gì). Ngược lại `Straight_Prepare` + `MOTION_STRAIGHT` + `Motion_Wait`. Bị tường chặn (`MOTION_WALL`) hoặc đi xong mà cả 2 mắt trước ≥ 600 → `Wall_Align()`, trả 2 / 0 |
| `Turn_Angle(deg)` | 1 / 0 | `Turn_Angle_Begin` + `Motion_Wait(5000 + 2000·\|deg\|/300)` |
| `Turn_Left(deg)`, `Turn_Right(deg)` | 1 / 0 | \|deg − 90\| < 1 → `Smooth_Turn_Left_90()` / `Smooth_Turn_Right_90()` + `Motion_Wait(5000 + 2000·360/300)` (cua cong, xe đi thêm 1 ô vào và 1 ô ra). Góc khác → `Turn_Angle(±deg)` |
| `Wall_Align()` | 1 / 0 | `Wall_Align_Begin` rồi lặp `Wall_Align_Poll` tới khác BUSY |

### 2.4 API không chặn (giải mê cung, Mode Manager)

| Hàm | Mô tả |
| :--- | :--- |
| `Move_Straight_Begin(dist, speed)` | speed < 1 → 0. `Straight_Prepare` + `Motion_Start(MOTION_STRAIGHT)`. Không tự căn tường, không tự giới hạn thời gian |
| `Move_Straight_SetTarget(dist)` | Ghi `move_target_mm` (1 float, nguyên tử). Kéo dài: chạy tiếp không giảm tốc; rút ngắn: hãm theo √ tới đích mới |
| `Move_Straight_SetSlowPoint(dist, v)` | Tắt ngắt, ghi cặp `move_slow_mm` / `move_slow_v` (v ≤ 0 → bỏ điểm hãm). Gốc quãng đường như `Move_Straight_Traveled` |
| `Move_Straight_Traveled()` | Tắt ngắt, trả `Robot_Distance() − move_start_mm` |
| `Motion_Status()` | Chế độ ≠ IDLE → `RUNNING` (0). IDLE: `MOTION_OK` → `DONE` (1), `MOTION_WALL` → `WALL` (2), `MOTION_CURVE_BLOCKED` → `CURVE_BLOCKED` (4), còn lại → `FAIL` (3) |
| `Turn_Angle_Begin(deg)` | Chưa có gốc → `Motion_SetOrigin`. `Motor_SetSpeed(0,0)`, `heading_target += deg`, `motion_abort_deg = \|deg\| + 30`, `Motion_Start(MOTION_TURN)`; bị từ chối thì trả lại `heading_target` và trả 0 |
| `Wall_Align_Begin()` | Lưu `wa_href = heading_target`, `Motor_SetSpeed(0,0)`, `ws_force = 1`, `Motion_Start(MOTION_HOLD)`; bị từ chối → 0 |
| `Wall_Align_Poll()` | Không có lệnh căn → `FAILED`. Còn HOLD, `ws` chưa DONE / FAIL và chưa quá 3000 ms → `BUSY`. Ngược lại kết thúc: `Motor_SetSpeed(0,0)`; DONE → `motion_result` = `MOTION_WALL`, trả `OK`; không thì `MOTION_WALL_FAIL` (trừ khi LIFTED / NOT_READY), `heading_target = wa_href`, trả `FAILED` |
| `Smooth_Turn_Begin(dir, approach, exit, v_turn, v_max)` | Cua đứng riêng (bắt đầu và kết thúc đứng yên). Kiểm tra `approach ≥ D + 1`, `exit ≥ D`; vận tốc giữa cung = tự tính (giới hạn thêm bởi `v_turn` nếu > 0); `Motor_SetSpeed(0,0)`; `Curve_Setup` từ quãng hiện tại; `move_start_mm = cv_start`; `Motion_Start(MOTION_CURVE)`. `v_turn` là vận tốc giữa cung: nhỏ hơn tự tính thì cả bảng vận tốc dọc cung thu nhỏ theo tỉ lệ |
| `Smooth_Turn_Left_90()`, `Smooth_Turn_Right_90()` | `Smooth_Turn_Begin(±1, 180, 180, 0, 300)` |
| `Smooth_Turn_Speed()` | Tốc độ **vào** cua tự tính = vận tốc đầu cung `cv_vprof[0]` (≈ 334,6 mm/s với hằng hiện tại; giữa cung ≈ 242,9) |
| `Motion_CurveExits()` | Bộ đếm (8 bit, quấn) số lần cua nối tiếp đã ra khỏi cung |

**`Move_Straight_ChainTurn(int8_t dir, float corner_mm, float exit_mm)`** — [chính], gọi từ `HW_ChainTurn`
(`solving_maze.c`)
- Mục đích: đổi đoạn thẳng đang chạy thành cua cong 90° mà không dừng, rồi tự đi thẳng tiếp theo hướng mới.
- Tham số: `dir` +1 trái / −1 phải; `corner_mm` tâm ô góc tính từ gốc đoạn thẳng hiện tại; `exit_mm` đích đoạn thẳng
  sau cua tính từ tâm ô góc.
- Các bước: `Curve_Params()`; `dir` = 0 hoặc `exit_mm` < D → 0. Tắt ngắt. Chỉ khi `motion_mode` = STRAIGHT và đích > 0:
  s = quãng đã đi; v = vận tốc đặt hiện tại (trung bình 2 bánh sau ramp); vt = min(vận tốc giữa cung, `move_speed_mms`);
  ve = vận tốc đầu cung tương ứng (`Curve_EntrySpeed`); room = corner − D − s. Nhận khi room ≥ 2 mm và
  v ≤ √(ve² + 2·1000·room) + 20: `Curve_Setup(dir, move_start_mm, …)` (cùng gốc quãng đường), `cv_s_prev = s`, trần
  tiếp cận = trần dừng = min(max(v, ve), v_max), lưu `exit_mm`, `cv_chain` = 1, `motion_mode` = CURVE. Bật ngắt.
- Trả về: 1 nhận, 0 không nhận (đoạn thẳng chạy tiếp như cũ).
- Không đổi PID / ramp, không gọi `Motor_SetSpeed`, nên vận tốc không bị cắt.

### 2.5 Cua cong (nội bộ)

| Hàm | Mô tả |
| :--- | :--- |
| `Curve_Theta(u)`, `Curve_Kappa(u)` | Góc mẫu θ(u) = π/2·u − sin(2πu)/4 (rad) và độ cong κ = (π/L)·sin²(πu), u = (s − đầu cung) / L |
| `Curve_D(L)` | D = L × trung bình cos θ (100 điểm) ≈ 81,8 mm với L = 140 |
| `Curve_Params()` | Tính 1 lần (gọi trong `Motor_Init`): bảng vận tốc dọc cung `cv_vprof` (`Curve_Profile`), vận tốc giữa cung `cv_vt_auto` = giá trị nhỏ nhất của bảng (242,9) và D |
| `Curve_Profile()`, `Curve_VPoint(u)`, `Curve_AccelLimit(u, v, brake)`, `Curve_KDK(u)` | Bảng 71 điểm (2 mm/điểm, bước con 0,25 mm). Điểm u: v ≤ 450 / (1 + κ·38), √(3000/κ), √(1500 / (38·\|κ'\|)); quét ngược với độ hãm tâm cho phép (≤ 1000 và giữ gia tốc 2 bánh a(1 ± κ·38) ± v²κ'·38 trong ±1500), rồi quét xuôi với độ tăng tốc cho phép. Kết quả: 334,6 ở đầu / cuối cung, 280 ở 1/4 cung, 242,9 ở giữa |
| `Curve_ArcSpeed(u)`, `Curve_EntrySpeed(vt, vmax)` | [ngắt] Vận tốc tâm của lần cua này tại u = nội suy bảng × hệ số thu nhỏ (`vt` / 242,9, ≤ 1), không quá trần; vận tốc đầu cung ứng với `vt`, `vmax` (dùng khi xét nhận nối cua) |
| `Curve_Setup(dir, start, corner, exit, vt, vmax)` | Đặt các mốc: đầu cung = corner − D, cuối cung = đầu cung + L, điểm dừng = cuối cung + exit − D, điểm kiểm tra phía rẽ = min(corner − 90, đầu cung − 2). Hướng gốc `cv_h0 = heading_target`. Hệ số thu nhỏ bảng, trần = max(vmax, vt), vận tốc đầu / cuối cung `cv_v_entry` / `cv_v_exit`. Trần tiếp cận = vận tốc đầu cung nếu corner ≤ 180 (tiếp cận 1 ô) else trần. Xóa thống kê, `cv_chain` = 0 |
| `Curve_TurnSideWall()` | Mắt bên phía rẽ thấy tường (ngưỡng như `Wall_CenterOffset`) |
| `Curve_ChainExit()` | Trong ngắt, lúc ra cung của cua nối: `heading_target = cv_h0 ± 90`, `move_start_mm = cv_start + cuối cung − D` (gốc mới = tâm ô góc), đích = `cv_exit_mm`, tốc độ / trần = v_max, `move_wall = wall_guard`, điểm hãm (0, vận tốc cuối cung), `cv_exits++`, `motion_mode` = STRAIGHT |

**`Curve_Update(front, front_rate, *v, *w)`** — nội bộ, [ngắt], gọi từ `Motion_Update` khi `MOTION_CURVE`
1. s = quãng từ `cv_start`, ds = s − s trước.
2. Pha A (tiếp cận): theo dõi mép tường bên phía rẽ (chỉ sửa vị trí nếu `CURVE_EDGE_POS_MM` > 0 — hiện = 0, tắt). Tới
   điểm kiểm tra lần đầu: `wall_guard` và phía rẽ có tường → `cv_blocked`, pha `CV_STOP`, điểm dừng = tâm ô góc. Tới đầu
   cung → pha `CV_ARC`, lưu góc encoder / gyro, **xóa lệch ngang** (tính lại từ đầu cung).
3. Hết cung → pha `CV_EXIT`, trần = vận tốc cuối cung, tính `cv_slip` (góc encoder − góc gyro trong cung). Cua nối →
   `Curve_ChainExit()`, trả 3.
4. Hướng mẫu `heading_target = cv_h0 ± θ(u)` (u kẹp 0..1; `CV_STOP` giữ u = 0).
5. Vận tốc: A: min(trần tiếp cận, √(v_đầu_cung² + 2·1000·(đầu cung − s))); B: `Curve_ArcSpeed(u)` (bảng, chậm nhất giữa
   cung); C / STOP: min(trần, √(2·1000·(điểm dừng − s))),
   pha C chỉ tăng trần (1000 mm/s²) sau khi lệch hướng < 2° và lệch ngang < 3 mm; tới điểm dừng (< 2 mm) → v = 0, "đã tới".
6. Tường trước (trừ pha B): `front + rate·0,04 ≥ 1700` → IDLE với `MOTION_CURVE_BLOCKED` (nếu đã hủy cua) hoặc
   `MOTION_WALL`, trả 2. Pha C: `v ≤ Wall_SpeedLimit`.
7. Lệch ngang = odometry thật (ds × hướng gyro) so với quỹ đạo mẫu (ds × hướng mẫu).
8. Góc lái thêm: A / STOP → `Wall_CenterOffset`; B và đầu C → −0,5 × lệch ngang (±5°); C sau 60 mm → cân giữa ô nếu có
   tường.
9. w = w_mẫu (κ × v_ref × hướng) + kẹp(20 × (hướng mẫu + lái − hướng gyro) − 0,5 × (rate − w_mẫu lọc), ±90). Ghi
   thống kê, log `cv_log` (khi `Smooth_Turn_Test` bật).

### 2.6 Căn tường trước (nội bộ, [ngắt])

| Hàm | Mô tả |
| :--- | :--- |
| `Hold_Update(head_err, w_pd, fl, fr, front_rate, *v, *w)` | Mỗi 2 ms khi `MOTION_HOLD`. Thứ tự: giới hạn 2500 ms → lùi khi > 2000 → tiến tới tường → quay chỉnh `WS_TURN` → giữ hướng (2° / 0,7°, 40–180 °/s) → máy trạng thái `ws` (chỉ khi `wall_guard`). Chi tiết: [business-flows.md](business-flows.md) mục 6 |
| `Wall_Evaluate()` | Đủ 25 mẫu đo: trung bình FL, FR (< 600 → hỏng); r = (FL − FR)/(FL + FR) − `WALL_R_OFFSET`. Chưa có g → quay thử 4°, lần sau g = Δr/Δh (\|g\| < 0,002 → hỏng). Có g → cập nhật cát tuyến khi bước > 1°. step = −r/g; \|step\| < 0,5° (hoặc < 1° sau lần quay vượt qua) → `WS_ZERO`; quá 5 lần / ngoài ±20° → hỏng; không thì `Wall_TurnTo(h + step)` |
| `Wall_ZeroTick()` | Mỗi mẫu IMU mới: cộng Gz thô; đủ 250 mẫu → nếu nhiễu ≤ 0,3 °/s và nửa đầu/nửa sau lệch ≤ 0,1 °/s thì `gyro_z_offset` = trung bình; luôn gọi `Wall_SetHeading()` |
| `Wall_SetHeading()` | `yaw_angle = (ws_href + Robot_Heading() − ws_hperp) / yaw_scale`, `heading_target = ws_href`, `ws` = DONE |
| `Wall_Fail()` | `wall_gain` = 0, `heading_target = ws_href`, `ws` = FAIL |
| `Wall_Reset()`, `Wall_TurnTo(h)`, `Wall_StartMeas()` | Khởi tạo khi bắt đầu HOLD; đặt hướng đích quay chỉnh; bắt đầu đo |

### 2.7 Bài test và debug ([chính, chặn])

| Hàm | Mô tả |
| :--- | :--- |
| `PID_Test(print_raw)` | Chạy 0 → 200 → 300 → 150 → −150 → 0 mm/s (mỗi bước 0,4 s), ngắt ghi 1 mẫu / 2 ms, `CDC_WaitHost` rồi in báo cáo từng bước / bánh (`PID_Test_Report`); `print_raw` = 1 in thêm dữ liệu thô |
| `Rectangle_Test(len, width)` | 4 cạnh `Move_Straight` + `Turn_Right(90)`; với code hiện tại `Turn_Right(90)` là cua cong nên đây không còn là bài quay tại chỗ |
| `Straight_Test(dist, speed)` | Đi thẳng 1 đoạn rồi in quãng 2 bánh, lệch hướng, lệch ngang odometry, công thức chỉnh đường kính bánh |
| `Smooth_Turn_Test(dir, cells, v_max, print_log)` | Cua đứng riêng từ tâm ô, in báo cáo qua UART (vận tốc đầu / giữa cung, lệch hướng, chênh encoder – gyro, vị trí, mép tường bên), tùy chọn log CSV 4 ms |
| `Gyro_Spin_Calibrate(turns)` | Chờ 1 ký tự UART, quay trái đều 150 °/s (turns + 1) vòng + 180°, tìm đỉnh IR trước mỗi vòng, tính hệ số độ nhạy gyro và bề rộng vệt bánh hiệu dụng, áp dụng `yaw_scale` ngay nếu sai số ≤ 8 %, quay về hướng ban đầu |
| `print_SpeedPID()` | In 1 dòng `PID,…` qua USB rồi `HAL_Delay(20)` |

---

## 3. mpu6500.c

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `MPU6500_Init()` | [chính, chặn] | Ghi `PWR_MGMT_1` = 0x01, đọc `WHO_AM_I` vào `mpu_whoami`, `CONFIG` = 3 (DLPF gyro 41 Hz), `SMPLRT_DIV` = 1 (500 Hz), `ACCEL_CONFIG` = 0x10 (±8 g), `ACCEL_CONFIG2` = 4 (~20 Hz), `GYRO_CONFIG` = 0x18 (±2000 °/s). Lỗi I2C ở bước nào trả lỗi ngay |
| `MPU6500_Calibrate()` | [chính, chặn] | Chờ 50 ms; tối đa 5 lần: bỏ 50 mẫu, cộng 500 mẫu gyro (đọc kiểu chờ, timeout 5 ms / lần, `HAL_Delay(2)` mỗi mẫu). Đặt offset 3 trục = trung bình. Đạt khi độ lệch chuẩn lớn nhất < 0,3 °/s và Gz nửa đầu – nửa sau < 0,1 °/s → `HAL_OK`. Giới hạn tổng 3000 ms → `HAL_TIMEOUT`; hết 5 lần → `HAL_BUSY` (giữ kết quả lần cuối) |
| `MPU6500_Setup()` | [chính, chặn] | `Init` (lỗi → trả ngay, `imu_ready` = 0) → `Calibrate` → reset yaw / trạng thái đứng yên / phát hiện nhấc → `gyro_offsets_ok = (status == HAL_OK)`, `robot_lifted = (status != HAL_OK)`, `imu_state`, LED PB15 → `imu_ready` = 1. Trả status của `Calibrate` |
| `MPU6500_Tick()` | [ngắt] | `imu_ticks++`; `imu_ready` → `HAL_I2C_Mem_Read_DMA(0x3B, 14)`, bị từ chối → `imu_read_fail++` |
| `HAL_I2C_MemRxCpltCallback(hi2c)` | [ngắt] | I2C1: `dt = imu_ticks × 0,002`, `imu_ticks` = 0, `MPU6500_Process_Data(dt)`, `imu_sample_count++`, cộng thống kê nếu `MPU6500_Test` đang đo |
| `HAL_I2C_ErrorCallback(hi2c)` | [ngắt] | Đếm `imu_i2c_errors` |
| `MPU6500_ForceLifted()` | [ngắt] | Chưa bị khóa → `Lift_Lock(IMU_STATE_PICKED_UP)` |
| `MPU6500_ZeroGyroZ_Start()` / `MPU6500_ZeroGyroZ_Poll()` | [chính] | Đo lại offset Z không chặn từ mẫu DMA: mỗi mẫu mới cộng Gz thô; bánh quay (≥ 1 mm/s) → `HAL_BUSY`; quá 1000 ms → `HAL_TIMEOUT`; đủ 250 mẫu → nhiễu > 0,3 hoặc trôi > 0,1 °/s → `HAL_BUSY`, không thì đặt `gyro_z_offset`, `HAL_OK`. Đang đo → `GYRO_ZERO_RUNNING` |
| `MPU6500_ZeroGyroZ()` | [chính, chặn] | `Start` + lặp `Poll` |
| `MPU6500_Wrap360(deg)` | cả hai | Quấn về [0, 360) chỉ để hiển thị |
| `print_mpu6500()` | [chính, chặn] | Chụp số trong vùng tắt ngắt, in 1 dòng CSV `MPU,t_ms,pitch,roll,yaw,gx,gy,gz,ax,ay,az,nhiet,dy,nghieng,vz,rung,nhac,lat,tt` qua UART (tiêu đề mỗi 50 dòng). Số liệu va chạm: `print_collision` |
| `MPU6500_Test(temp_seconds)` | [chính, chặn] | Đo nhiễu 3 điều kiện (tắt PWM, PWM 150, bánh quay 200 mm/s) và theo dõi bias theo nhiệt độ; in qua USB |

**`MPU6500_Process_Data(float dt)`** — [ngắt]
1. Ghép 14 byte big-endian vào `imu_raw[7]` (ax, ay, az, nhiệt, gx, gy, gz).
2. Tốc độ quay = (raw − offset) / 16,4.
3. Góc theo accel: `pitch_acc = atan2(−ax, √(ay² + az²))`, `roll_acc = atan2(ay, az)`; lọc bù với α = 0,5 / (0,5 + dt).
4. `gz_avg` (τ 0,1 s), `gz_dev` (τ 0,25 s); `still_time` tăng khi 2 bánh < 1 mm/s, `gz_dev` < 0,2, |Gz| < 5; `imu_still`
   khi `still_time` ≥ 0,25 s (|Gz| < 1) hoặc ≥ 2 s.
5. `yaw_rate_dps = −rate_gz`; đứng yên → `gyro_z_offset` bám raw (τ 2 s); không → `yaw_angle += −rate_gz × dt`.
6. `Lift_Update(imu_raw, rate_gx, rate_gy, rate_gz, dt)`.

**`Lift_Update(raw, gx, gy, gz, dt)`** — nội bộ, [ngắt]
- a = raw / 4096 (g); |a| < 0,2 → bỏ mẫu.
- Mẫu đầu sau `Setup`: khởi tạo bộ lọc; nếu không bị khóa → `lift_ref` = hướng a, `lift_ref_g` = |a|, dựng trục ngang
  `Lift_SetBasis()`.
- `Collision_Update(a, lift_e1, lift_e2, dt, armed)` với armed = chưa bị khóa, đã có `lift_ref`, `motor_pid_enable`;
  trả 1 → `Lift_Lock(IMU_STATE_CRASHED)` (mục 3b).
- Nghiêng: góc giữa a lọc (τ 0,2 s) và `lift_ref`. Độ rung `lift_acc_dev`: trung bình ||a| − trung bình 0,1 s|.
- vz: tích phân có rò (τ 0,3 s) của (a · `lift_ref` − `lift_ref_g`) × 9,81; |a_đứng| > 0,5 g → vz = 0 trong 0,1 s.
- Tốc độ lật = |ω·e1| + |ω·e2|; ω_đứng = ω·`lift_ref`.
- Chưa bị khóa: (nghiêng > 20° hoặc |vz| > 0,12 m/s hoặc (lật > 30 °/s và |ω_đứng| < 80 °/s)) liên tục 0,2 s →
  `Lift_Lock(PICKED_UP)`.
- Đang bị khóa: cửa sổ "đặt xuống" (điều kiện yên ở [business-flows.md](business-flows.md) mục 7) đủ 1 s và qua kiểm tra
  nhiễu / trôi → offset mới, `gyro_offsets_ok` = 1, `lift_ref` mới, vz = 0, `yaw_angle` = 0, `robot_lifted` = 0,
  `imu_state` = NORMAL, LED PB15 bật, `Motion_OnPlaced()`. Khi `gyro_offsets_ok` = 0 (hiệu chỉnh lúc bật nguồn hỏng),
  mỗi mẫu không xét |gyro| < 2 °/s (phụ thuộc offset lệch) nhưng cuối cửa sổ phải thêm nhiễu X, Y < 0,3 °/s
  (`place_gxy2`).

**`Lift_Lock(state)`** — nội bộ: `robot_lifted` = 1, `imu_state` = state, xóa bộ đếm, LED PB15 tắt, `Motion_OnLifted()`.

---

## 3b. collision.c

Phát hiện va chạm chỉ bằng gia tốc kế (từ 25/10/2026, thay `Crash_Update` cũ trong mpu6500.c).

| Hàm | Ngữ cảnh | Việc làm |
| :--- | :--- | :--- |
| `Collision_Init()` | [chính] | Xóa trạng thái; `MPU6500_Setup` gọi trước khi bật đọc DMA |
| `Collision_Update(a_g, e1, e2, dt, armed)` | [ngắt] | Xử lý 1 mẫu (dưới đây). Trả 1 đúng 1 lần cho mỗi va chạm xác nhận |
| `Collision_Detected()` | cả hai | Đọc cờ `collision_detected` |
| `Collision_GetEvent(&ev)` | [chính] | Chép số liệu lần gần nhất (`t_ms`, `count`, `d_max_g`, `j_max_g`, `dv_ms`) trong vùng tắt ngắt; trả cờ |
| `Collision_Clear()` | [chính] | Tầng trên xử lý xong: xóa cờ (`Enter_Paused` gọi) |
| `print_collision()` | [chính, chặn] | 1 dòng CSV `VC,t_ms,d_g,j_g,dv_ms,d_max,j_max,dv_max,so_lan,co`; giá trị max tính từ dòng trước |
| `Collision_LogReady()`, `Collision_LogPrint()` | [chính, chặn] | Đã ghi xong 1 đoạn dạng sóng (kích lần đầu D ≥ 0,3 g lúc armed); in 150 mẫu (2 ms/mẫu, mẫu 0 = lúc kích) rồi cho ghi đoạn mới |

**`Collision_Update(a_g, e1, e2, dt, armed)`** — [ngắt], O(1)
1. Trung vị 3 mẫu từng trục (mẫu đầu: điền đầy, nền = mẫu đầu).
2. Gia tốc động d = mẫu − nền; nền lọc thông thấp τ `COLLISION_BASE_TAU_S` (0,5 s) gồm trọng lực, offset, phần đổi chậm.
   Chiếu lên 2 trục ngang e1, e2 (từ hướng trọng lực lúc nằm trên sàn).
3. D = |d ngang|; J = |d ngang − d ngang 5 mẫu trước|; DV = 9,81 × |Σ d ngang × dt trong 20 mẫu gần nhất|.
4. Báo khi `COLLISION_ENABLE`, armed, đã mở lại, đủ 20 mẫu từ lúc khởi tạo, và cùng lúc: ≥ 3 mẫu D ≥ 0,6 g trong cửa sổ,
   có mẫu J ≥ 0,3 g trong cửa sổ, DV ≥ 0,12 m/s. Khi báo: cờ = 1, đếm, lưu số liệu, khóa 500 ms.
5. Mở lại khi hết khóa **và** 20 mẫu liên tiếp D < `COLLISION_QUIET_G` (0,3 g).
6. Ghi đỉnh cho `print_collision`, ghi vòng log dạng sóng.

---

## 4. adc.c

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `ADC_IR_Start()` | [chính] | `HAL_ADC_Start_DMA(adc_value, 4)` **trước**, rồi `HAL_TIM_Base_Start(&htim4)` + `HAL_TIM_PWM_Start(CH4)` |
| `ADC_IR_EmittersOn()` | [chính] | PA8, PA9, PA10 = 1 |
| `IR_Interp(x, y, n, raw)` (nội bộ) | cả hai | raw ≤ x[0] → raw·y[0]/x[0]; trong bảng → nội suy đoạn chứa raw; trên bảng → kéo dài đoạn cuối; kẹp ≤ 4095 |
| `IR_FL_ToRef(raw)` | cả hai | Kẹp raw ≤ 3800 rồi nội suy bảng 21 điểm (IRFL → thang IRFR) |
| `IR_L_ToRef(raw)` | cả hai | Nội suy bảng 13 điểm (IRL → thang IRR) |
| `IR_Tick()` | [ngắt] | Mỗi kênh: lịch sử 3 mẫu → trung vị → `ir_filt += 0,3 × (m − ir_filt)`; lần đầu điền đầy lịch sử |
| `IR_FL_Filt()`, `IR_L_Filt()` | cả hai | `IR_FL_ToRef` / `IR_L_ToRef` của giá trị đã lọc (tính lại mỗi lần gọi) |
| `IR_FR_Filt()`, `IR_R_Filt()` | cả hai | Giá trị đã lọc |
| `print_LED()` | [chính, chặn] | In `IRFL:… \| IRL:… \| IRR:… \| IRFR:… \| FLq:…[ BH] \| Lq:… \| r:…` qua UART (FLq, Lq quy đổi từ số thô; r từ giá trị đã lọc), rồi `HAL_Delay(20)` |

---

## 5. solving_maze.c

### 5.1 Lớp thuật toán (nội bộ, không gọi phần cứng)

| Hàm | Mô tả |
| :--- | :--- |
| `Map_SetEdge(x, y, d, wall, force)` | `force` hoặc cạnh chưa biết → bật bit đã biết, bật / tắt bit tường; làm giống hệt cho ô kề (hướng ngược) nếu còn trong mê cung |
| `Map_CanPass(x, y, d, optimistic)` | Ô kề trong mê cung và (cạnh đã biết mở, hoặc chưa biết mà `optimistic`) |
| `Map_Init()` | Xóa bản đồ và khoảng cách; biên ngoài là tường đã biết; ô (0,0) tường Đông |
| `Flood_Fill(ph, optimistic)` | BFS nhiều nguồn: mọi ô đích của giai đoạn (`Cell_IsTarget`) = 0, lan qua `Map_CanPass`; hàng đợi tĩnh 256, mỗi ô vào 1 lần; ô không tới được = `DIST_INF` (0xFFFF) |
| `Plan_BestDir(x, y, h, optimistic)` | Trong các hướng đi được, chọn ô kề có khoảng cách **nhỏ hơn** ô hiện tại và nhỏ nhất; bằng nhau ưu tiên thẳng → phải → trái → quay đầu. Không có → `DIR_NONE` |
| `Plan_StraightCells(x, y, h, ph, opt)` | Đếm số ô đi thẳng liên tiếp chừng nào ô hiện tại không phải đích và `Plan_BestDir` vẫn = h (tối đa 15) |
| `Plan_PathLength(optimistic)` | Flood fill tới tâm, trả khoảng cách ô (0,0) |
| `Plan_CornerTurnDir(x, y, h, ph, opt)` | Ô không phải đích và hướng tốt nhất (nhìn hướng h) là trái / phải → trả hướng đó; không thì `DIR_NONE` |
| `Cell_Undecided(x, y, h)` | Tường phía trước (hướng h) của ô chưa biết |
| `Phase_Advance()` | `SEARCH_GOAL` → `SEARCH_START`; `SEARCH_START` → `rounds++`, `DONE` nếu có đường đã biết và (đã biết = lạc quan hoặc đủ 3 vòng), không thì `SEARCH_GOAL`; `SPEED_RUN` / `RETURN` → `DONE` |
| `Phase_Optimistic(ph)`, `Phase_Speed(ph)` | Khám phá → lạc quan; tốc độ 400 (khám phá) / 500 (chạy nhanh) / 400 (quay về) |

### 5.2 Lớp phần cứng `HW_*` (nội bộ)

| Hàm | Gọi tới |
| :--- | :--- |
| `HW_FrontIR()` | (`IR_FL_Filt` + `IR_FR_Filt`) / 2 |
| `HW_LeftWall()`, `HW_RightWall()` | `IR_L_Filt() ≥ IR_L_ToRef(MAZE_SIDE_WALL_IR)`, `IR_R_Filt() ≥ MAZE_SIDE_WALL_IR` (= `WALL_SIDE_PRESENT_IR` = 130) |
| `HW_StraightBegin`, `HW_StraightSetTarget`, `HW_StraightTraveled`, `HW_StraightSlow` | `Move_Straight_Begin`, `Move_Straight_SetTarget`, `Move_Straight_Traveled`, `Move_Straight_SetSlowPoint` |
| `HW_ChainTurn`, `HW_CurveExits`, `HW_TurnSpeed(vmax)` | `Move_Straight_ChainTurn`, `Motion_CurveExits`, min(`Smooth_Turn_Speed()`, vmax) = tốc độ vào cua dùng cho điểm hãm |
| `HW_Speed()` | (`ref_speed_left` + `ref_speed_right`) / 2 |
| `HW_TurnBegin`, `HW_MotionStatus` | `Turn_Angle_Begin`, `Motion_Status` |
| `HW_AlignBegin`, `HW_AlignPoll` | `Wall_Align_Begin`, `Wall_Align_Poll` |
| `HW_Lifted`, `HW_Stop`, `HW_Brake`, `HW_Millis`, `HW_SetOrigin`, `HW_Print` | `robot_lifted`, `Motor_SetSpeed(0,0)`, `Motor_Stop`, `HAL_GetTick`, `Motion_SetOrigin`, `UART_Print` |

### 5.3 Máy trạng thái (nội bộ, [chính])

**`State_DecidePath()`** — xe đứng ở tâm ô `(rob_x, rob_y)` nhìn `rob_h`
1. `HW_Lifted()` → `Motion_Failed()` (→ PAUSED), thoát.
2. Ghi tường trước theo `HW_FrontIR() > 400` (**đè**); ghi tường trái / phải theo `HW_LeftWall` / `HW_RightWall` (chỉ khi
   chưa biết).
3. Ô hiện tại là đích của giai đoạn → `Phase_Advance()`; vừa xong `SEARCH_GOAL` → `HW_Brake()`, `MAZE_STATE_CHECKPOINT`,
   thoát.
4. Giai đoạn `DONE` → ở (0,0) mà chưa nhìn Bắc thì `Turn_Toward(Bắc)`; không thì `HW_Stop()`, `FINISHED`.
5. Ngược lại `Flood_Fill`, `d = Plan_BestDir`: `DIR_NONE` → `HW_Stop()`, `ERROR`; d = `rob_h` →
   `Straight_Start(Plan_StraightCells(…))`; khác → `Turn_Toward(d)`.

**`State_MoveStraight()`**
1. Đang cua nối (`st_curving`): bộ đếm `HW_CurveExits()` đã khác giá trị lúc nối → `Straight_FromCorner()` rồi làm tiếp
   bước 2; xe đã dừng → `Curve_Finish(status)`, thoát; còn đang cua → quá 4000 ms thì `HW_Brake()` + `ERROR`; thoát.
2. Đọc `traveled`, `status`; giới hạn thời gian = 3000 + 2000 × `st_cells` × 180 / min(`st_speed`, 600) ms.
3. Vòng đọc tường: chưa bị nhấc, chưa cua, `st_sensed < st_cells`, `traveled ≥ (st_sensed + 1) × 180 − 90` →
   `st_sensed++`, `Straight_SenseCell`, `Straight_Replan` (có thể nhiều ô 1 lúc nếu vòng lặp chậm).
4. Vừa nối cua → thoát. `status` ≠ RUNNING → `Straight_Finish`. Quá giờ → `HW_Stop()`, `ERROR`.

| Hàm | Mô tả |
| :--- | :--- |
| `Straight_Start(n)` | Gốc đoạn = ô hiện tại, `st_cells` = n, tốc độ theo giai đoạn, `HW_StraightBegin(n × 180)`; thành công → `MOVE_STRAIGHT`, `Straight_SetSlow(0, n)`; thất bại → `Motion_Failed()` |
| `Straight_SenseCell(k)` | Ô thứ k của đoạn: ghi trái, phải (`HW_LeftWall` / `HW_RightWall`) và trước (`HW_FrontIR() > 120`), đều không đè |
| `Straight_Replan(k)` | `Flood_Fill`; ô k là đích → đích = k; hướng tốt nhất thẳng → đích = k + `Plan_StraightCells`; trái / phải → `Straight_ChainTurn(k, d)` (nhận thì thoát, không thì đích = k); quay đầu / không đường → đích = k. Đích đổi → `HW_StraightSetTarget`, thống kê `extends` / `shortens`. Cuối cùng `Straight_SetSlow(k, want)` |
| `Straight_SetSlow(k, want)` | Đặt điểm hãm (quy tắc ở [business-flows.md](business-flows.md) mục 5.3) |
| `Straight_ChainTurn(k, d)` | m = `Plan_StraightCells` từ ô góc theo hướng d; đọc `HW_CurveExits()` **trước**; m ≥ 1 và `HW_ChainTurn(dir, k × 180, m × 180)` nhận → `st_curving` = true, lưu `ch_k`, `ch_h`, `ch_cells`, `ch_exits`, `ch_t0`, `turns90++` |
| `Straight_FromCorner()` | Cộng `ch_k` ô vào thống kê, mở cạnh phía rẽ của ô góc, gốc đoạn mới = ô góc với hướng `ch_h`, `rob_*` = ô góc, `st_cells` = `ch_cells`, `st_sensed` = 0, `st_t0`, `straights++`, `Flood_Fill`, `Straight_SetSlow(0, st_cells)` |
| `Straight_SetPosition(traveled)` | k = ⌊traveled / 180 + 0,5⌋ kẹp [0, `st_cells`] → `rob_*` = ô thứ k, hướng `st_h`; cộng thống kê ô |
| `Straight_Finish(traveled, status)` | `Straight_SetPosition`; FAIL → `Motion_Failed()`; WALL → `wall_stops++`, ghi tường trước (đè); → DECIDE |
| `Curve_SetPosition(traveled)` | `st_cells` = `ch_k`; traveled < `ch_k` × 180 → làm tròn như đi thẳng (hướng cũ); không thì ô góc với hướng `ch_h` |
| `Curve_Finish(status)` | BLOCKED → xe ở tâm ô góc hướng cũ, ghi tường phía rẽ (không đè), DECIDE. Khác → `Curve_SetPosition`; FAIL → `Motion_Failed()`; WALL → ghi tường trước (đè), DECIDE |
| `Turn_Toward(d)` | Chọn `TURN_LEFT` / `TURN_RIGHT` / `U_TURN`; quay đầu và (tường trước đã biết hoặc `HW_FrontIR() > 400`) và đủ khoảng cách thời gian (hiện 0) → `ALIGN` trước |
| `State_Turn(deg, new_h)` | Lần đầu `HW_TurnBegin(deg)` (thất bại → `Motion_Failed`), đếm `turns90` / `uturns`. Sau đó: RUNNING quá 4000 ms → `HW_Brake`, `ERROR`; DONE → `rob_h` = new_h, DECIDE; khác → `Motion_Failed` |
| `State_Align()` | Lần đầu `HW_AlignBegin()` (thất bại: bị nhấc → `Motion_Failed`, không thì sang lệnh quay). Sau đó chờ `HW_AlignPoll()` khác BUSY → bị nhấc → `Motion_Failed`, không thì sang lệnh quay đã chọn |
| `Motion_Failed()` | `HW_Brake()`, xóa cờ lệnh, `st_curving` = false; bị nhấc → `PAUSED`, không → `ERROR` |

### 5.4 API (công khai, [chính])

| Hàm | Mô tả |
| :--- | :--- |
| `Maze_Init()` | `Map_Init`, xe (0,0) Bắc, `SEARCH_GOAL`, xóa thống kê và cờ, `HW_SetOrigin`, `DECIDE_PATH` |
| `Maze_StartContinue(x, y, h)` | Giữ bản đồ; đặt ô / hướng (ngoài phạm vi → 0); ô đích → `SEARCH_START`, không → `SEARCH_GOAL`; xóa thống kê; `HW_SetOrigin`; `DECIDE_PATH` |
| `Maze_StartSpeedRun()` | `Maze_HasPath()` sai → false. Đúng → xe (0,0) Bắc, `SPEED_RUN`, `run_cells` = 0, `HW_SetOrigin`, `DECIDE_PATH`, true |
| `Maze_StartReturn()` | `RETURN`, `MAZE_STATE_U_TURN` (quay 180° trước) |
| `Maze_Pause()` | Chốt vị trí theo trạng thái (xem [business-flows.md](business-flows.md) mục 8); đang có lượt → `HW_Brake`, `PAUSED` |
| `Maze_Resume()` | `PAUSED` → `DECIDE_PATH` |
| `Maze_CheckpointDone()` | `CHECKPOINT` → `DECIDE_PATH` |
| `Maze_Step()` | Gọi hàm của trạng thái hiện tại, trả `maze_state` |
| `Maze_ExportMap(out)` | Chép `maze_map[x][y]` vào `out[x × 16 + y]` |
| `Maze_ImportMap(in)` | `Map_Consistent`: mọi cạnh biên là tường đã biết; mỗi cạnh trong có bit đã biết và bit tường giống nhau ở 2 ô kề. Đạt → chép vào RAM, true; không → giữ bản đồ cũ, false |
| `Maze_HasPath()` | Có đường tới tâm chỉ qua cạnh đã biết |
| `Maze_IsExplored()` | Có đường đã biết và độ dài = độ dài đường lạc quan |
| `Maze_GetPose`, `Maze_GetState`, `Maze_GetPhase`, `Maze_GetStats` | Đọc ô / hướng, trạng thái, giai đoạn, thống kê `MazeStats` (`straights`, `cells`, `turns90`, `uturns`, `extends`, `shortens`, `wall_stops`, `run_cells`, `rounds`) |
| `Maze_SendMap()` | [chặn] In khối `#MAZE_BEGIN … #MAZE_END` (định dạng ở [data-flow.md](data-flow.md) mục 8) bằng hàm ghép chuỗi riêng (`Str_Put`, `Str_PutU16`, `Str_PutHex2`, `Str_SendLine`), không dùng stdio |
| `Maze_PrintMap()` | [chặn] In bản đồ ASCII (Bắc ở trên; `---` / `\|` tường đã biết, `.` / `:` chưa biết; `^ > v <` là xe) |

---

## 6. mode_manager.c

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `ModeManager_Init()` | [chính] | Tắt còi, `ui_armed` = false (phải bỏ tay trước lần che đầu), xóa bộ đếm nhấc xe, `mm_mode` = `MODE_NONE`, in lỗi phần cứng nếu có (`motor_hw_ok` = 0 → "LOI DONG CO: …"; `imu_ready` = 0 → "LOI IMU: …"; `robot_lifted` = 1 → "IMU: chua hieu chinh duoc gyro …"), đọc Flash chỉ để in trạng thái, `Enter_Idle()` |
| `ModeManager_Update()` | [chính] | Máy trạng thái chính ([business-flows.md](business-flows.md) mục 2) |
| `ModeManager_GetState()`, `ModeManager_GetMode()` | [chính] | Trạng thái hiện tại; chế độ hợp lệ gần nhất |
| `Buzzer_PlayAfter(pat, len, now, lead)` (nội bộ) | [chính] | Mẫu = mảng thời lượng xen kẽ kêu / nghỉ; `lead` > 0 → im lặng chừng đó rồi mới kêu tiếng đầu |
| `Buzzer_Update(now)` (nội bộ) | [chính] | Hết bước → mốc bước sau = mốc cũ + thời lượng (không lấy = now, nhịp không trôi), đảo còi; hết mẫu → tắt |
| `UI_Pressed(now)` (nội bộ) | [chính] | `adc_value[1]` < 1500 → đã bỏ tay; > 2000 và đã bỏ tay → bắt đầu đếm; đủ 30 ms → sự kiện nhấn (1 lần) |
| `Beep_Press(now)`, `Beep_PressDue(now)` (nội bộ) | [chính] | Còi đang kêu → dồn 1 tiếng; còi im → kêu ngay, chèn khoảng lặng cho đủ 300 ms từ tiếng trước. `PressDue` kêu tiếng đang dồn khi còi im |
| `Check_Mode(m)` (nội bộ) | [chính] | Kiểm tra an toàn: trước hết `imu_ready` và `motor_hw_ok` (mọi mode), rồi bản đồ (bảng ở [business-flows.md](business-flows.md) mục 3). Trả NULL = hợp lệ, hoặc chuỗi lý do |
| `Select_Mode(count, now)` (nội bộ) | [chính] | count 1..3 → `Check_Mode`; lỗi → in, còi lỗi, `STATE_ERROR`; hợp lệ → `mm_mode`, in, MODE 3 thì còi dài, `mm_wait_t` = now, `STATE_START` |
| `Start_WaitReason()` (nội bộ) | [chính] | Lý do chưa chạy được: `robot_lifted` ≠ 0 → "xe chua nam yen tren san (den PB15 tat): dat xe nam yen ~1s"; `adc_value[1]` ≥ 1500 → "tay con che mat IR trai"; NULL = sẵn sàng |
| `State_Start(now)` (nội bộ) | [chính] | Đủ điều kiện (≥ 500 ms, `Start_WaitReason` = NULL, còi im) → `MPU6500_ZeroGyroZ_Start`; `Poll` xong (bất kể kết quả) → `Start_SelectedMode`. Có lý do chờ: từ 3 s in "CHO CHAY (Ns): …" mỗi 3 s (`mm_wait_t`); quá 20 s in "KHONG CHAY: cho qua 20s - …", còi lỗi, `STATE_ERROR` |
| `Start_Mode1/2/3(now)` (nội bộ) | [chính] | Xem [business-flows.md](business-flows.md) mục 4 |
| `Save_Map(reason)` (nội bộ) | [chính, chặn] | `Motor_Stop()`; `Maze_ExportMap`; ô / hướng, giai đoạn, số vòng, lý do; cờ `HAS_PATH` (`Maze_HasPath`), `EXPLORED` (`Maze_IsExplored`); `Flash_SaveMap`; in "LUU FLASH (lý do) lan #seq: o (x,y) huong …, … -> kết quả" |
| `Enter_Idle()` (nội bộ) | [chính, chặn] | `Motor_Stop()`, xóa đếm che, in "SAN SANG …", `STATE_IDLE` |
| `Enter_Error(why, save)` (nội bộ) | [chính, chặn] | `Motor_Stop()`, in "LOI: …", `save` → `Save_Map(ERROR)`, `Maze_SendMap()`, còi lỗi, `STATE_ERROR` |
| `Enter_Paused()` (nội bộ) | [chính, chặn] | Lý do nhấc, `Maze_Pause()`, `Motor_Stop()`, lưu trạng thái để quay lại, in "TAM DUNG …"; nếu do va chạm: `Collision_GetEvent` → in "VA CHAM #n: D … J … DV …", `Collision_Clear()`; `Save_Map(LIFTED)`, `Still_Restart`, `STATE_PAUSED` |
| `Still_Restart(now)`, `Still_Holding()` (nội bộ) | [chính] | Chụp mốc 4 IR + quãng 2 bánh; kiểm tra bánh ≤ 1 mm, rung ≤ 4 mg, \|quay\| ≤ 2 °/s, IR không đổi quá max(25, 8 %) |
| `Serve_MapRequest()` (nội bộ) | [chính, chặn] | `UART_TryRead()` có ký tự → `Maze_SendMap()` |

**`Check_Robot_Picked_Up()`** — [ngắt], gọi từ `HAL_TIM_PeriodElapsedCallback` sau `MPU6500_Tick`
- Trả về: `PICKUP_BY_*` (bit) đang bị khóa, 0 = trên sàn.
- Đang bị khóa (`robot_lifted`) → xóa bộ đếm; chưa có lý do thì đặt `PICKUP_BY_CRASH` (nếu `imu_state` = CRASHED) hoặc
  `PICKUP_BY_IMU`; trả lý do.
- Không ở trạng thái đang chạy (`EXPLORE`, `MODE2_RUN`, `RETURN_HOME`) → xóa bộ đếm, trả 0.
- Encoder (`PICKUP_ENC_ENABLE` = 1): `motor_pid_enable` và `Wheel_Overspeed` một bánh (ref > 50 mà đo − ref > 120, hoặc
  ngược chiều tương tự) liên tục 15 chu kỳ (30 ms) → `PICKUP_BY_ENCODER`.
- IR (`PICKUP_IR_ENABLE` = 0): không biên dịch.
- Có lý do → `pickup_reason`, `MPU6500_ForceLifted()`.

---

## 7. flash_storage.c

| Hàm | Mô tả |
| :--- | :--- |
| `Slot_Addr(i)`, `Word_At(addr)`, `Slot_Blank(i)` (nội bộ) | Địa chỉ ô = 0x08060000 + i × 280; đọc 1 word; ô trống khi cả 70 word = 0xFFFFFFFF |
| `Crc32(p, n)` (nội bộ) | CRC-32 đa thức đảo 0xEDB88320, khởi tạo 0xFFFFFFFF, đảo bit kết quả, tính từng bit (không bảng) |
| `Rec_Valid(r)` (nội bộ) | Đúng magic, version 1, `record_size` 280 và CRC của 276 byte đầu |
| `Scan(*latest, *seq, *next_free)` (nội bộ) | Đi tới ô đầu tiên có word đầu = 0xFFFFFFFF (`next_free`, = 468 nếu đầy); dò ngược tìm ô hợp lệ gần nhất (`latest`, `seq`) |
| `Flash_LoadMap(out)` | `Scan`; không có ô hợp lệ → `FLASH_EMPTY`; có → chép 280 byte, `FLASH_OK` |
| `Flash_SaveMap(rec)` | `Scan`; điền magic, version, size, `sequence = seq + 1`, CRC; bỏ qua ô còn rác; Unlock; đầy (hoặc `FLASH_ERASE_EVERY_SAVE`) → xóa sector, ô 0; ghi 70 word; Lock; xả cache dữ liệu; so sánh lại → `FLASH_OK` / `FLASH_ERR_ERASE` / `FLASH_ERR_PROGRAM` / `FLASH_ERR_VERIFY` |
| `Flash_EraseMap()` | Unlock, xóa sector 7, Lock, xả cache |
| `Flash_ResultName(r)` | "OK", "TRONG", "LOI XOA", "LOI GHI", "LOI DOC LAI" |

Chi tiết: [storage-flash.md](storage-flash.md).

---

## 8. maze/maze_viewer.py

| Thành phần | Mô tả |
| :--- | :--- |
| `parse_dump(lines)` | Lấy khối `#MAZE_BEGIN … #MAZE_END` hoàn chỉnh cuối cùng; đọc `#STATE`, `#ROBOT`, `#STATS`, 16 dòng `#ROW` (mỗi dòng phải đúng 32 ký tự hex); `checksum_ok` = đủ 16 dòng và tổng byte mod 65536 bằng số ở `#MAZE_END`. Lỗi định dạng → None |
| `parse_ascii(lines)`, `parse_any(lines, source)` | Đọc bản đồ ASCII của `Maze_PrintMap` / file mê cung mẫu; chọn bộ đọc phù hợp |
| `SerialWorker` | Luồng riêng giữ cổng COM. `run()` nhận lệnh từ `cmd_q` (`connect`, `disconnect`, `request`, `auto`, `quit`), tự mở lại sau 3 s nếu bật tự nối. `_io()` gửi `M` mỗi 3 s khi chưa có bản đồ, đọc dòng, gom khối, kiểm tra, đẩy sự kiện `state` / `log` / `map` vào `evt_q` |
| `save_log(lines)` | Lưu khối vào `maze/logs/maze_YYYYMMDD_HHMMSS.txt`, bỏ qua nếu trùng khối vừa lưu |
| `Viewer`, `App` | Vẽ bản đồ Tkinter (tường đã biết, cạnh chưa biết, ô chưa tới, xuất phát, đích, xe, đường BFS), các nút điều khiển, đọc `evt_q` mỗi 50 ms |
| `main()` | Tham số: `--port`, `--baud` (mặc định 9600), `--no-connect`, `--file`, `--mazefile`, `--list`, `--ps`, `--close-after`. Không tham số → tự kết nối `COM8` |
