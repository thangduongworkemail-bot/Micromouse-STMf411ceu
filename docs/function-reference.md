# Tham chiếu hàm

Tra cứu các hàm quan trọng theo module. Ký hiệu ngữ cảnh: **[ngắt]** = chạy trong ngắt TIM9 hoặc callback I2C;
**[chính]** = luồng chính; **[chính, chặn]** = luồng chính và có vòng chờ / `HAL_Delay`. Hàm `static` (nội bộ file) được
ghi kèm chữ "nội bộ". Số liệu là `#define` hiện tại; quy trình tổng thể xem [business-flows.md](business-flows.md).

Hàm nào được gọi ở bước nào khi giải mê cung: xem [maze-run.md](maze-run.md).

Mục lục: [1. main.c](#1-mainc) · [1b. robot_hsm.c](#1b-robot_hsmc) · [2. pid.c](#2-pidc) · [2b. hw_tests.c / hw_tests_motion.inc](#2b-hw_testsc--hw_tests_motioninc) · [3. mpu6500.c](#3-mpu6500c) · [3b. collision.c](#3b-collisionc) · [4. adc.c](#4-adcc) ·
[5. solving_maze.c](#5-solving_mazec) · [6. mode_manager.c](#6-mode_managerc) · [7. flash_storage.c](#7-flash_storagec) ·
[8. maze/maze_viewer.py](#8-mazemaze_viewerpy)

---

## 1. main.c

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `main()` | [chính] | Khởi tạo ngoại vi CubeMX, `ADC_IR_Start()`, `Motor_Init()`, và với `APP_MAZE == 1` ([app_config.h](../Core/Inc/app_config.h)): `Robot_FSM_Init()` → `HAL_TIM_Base_Start_IT(&htim9)` → `ADC_IR_EmittersOn()` → `HAL_Delay(300)` → `while(1) { Robot_MainExecute(); }`. Khi `APP_MAZE == 0` (build test hiện hành trên nhánh `refactor/ram-and-hw-tests`): gọi `MPU6500_Setup()` → `Motor_Char_Sequence(CHAR_RUN_STAND)` rồi `while(1) { Motor_Char_Poll(); }` (các bài test khác được comment sẵn, bọc `#if APP_TEST_*`) |
| `HAL_TIM_PeriodElapsedCallback(htim)` | [ngắt] TIM9, 2 ms | Chỉ xử lý khi `htim->Instance == TIM9`: với `APP_MAZE == 1` và `!TEST_OVR_ACTIVE()` gọi `Robot_ISR_2ms_Update()`; khi `APP_MAZE == 0` **hoặc** `TEST_OVR_ACTIVE()` (`test_override_isr != 0` khi `APP_TESTS = 1`) gọi `Motor_Speed_Tick()`, `Motor_Char_Tick()` (nếu `APP_TEST_MOTOR_CHAR = 1`), `MPU6500_Tick()`. Không có vòng chờ, không in |
| `CDC_Print(str)` | [chính] | Gửi qua USB CDC. Thoát ngay nếu `hUsbDeviceFS.dev_state` ≠ `USBD_STATE_CONFIGURED`. Gọi `CDC_Transmit_FS` lặp khi `USBD_BUSY`; nếu đã bị đánh dấu `host_stalled` hoặc chờ > 20 ms thì bỏ dòng và đặt `host_stalled` = 1 (các dòng sau bỏ ngay cho tới khi gửi được 1 lần) |
| `CDC_WriteWait(data, len, timeout_ms)` | [chính, chặn] | In khối lớn không mất dòng: chờ gói trước xong (`TxState` = 0), chép vào bộ đệm riêng 512 byte (vì `CDC_Transmit_FS` gửi trễ từ bộ đệm người gọi), gửi; trả 0 nếu quá `timeout_ms` (máy tính ngừng đọc). Dùng cho CSV của `motor_char.c` và `Straight_Test` / `Curve_Test` / `Back_Align_Test` / `Gyro_Wall_Test` |
| `CDC_WaitHost()` | [chính, chặn] | Lặp: gửi `"\r\n"`, nếu máy tính đọc xong (`TxState` = 0) trong 100 ms thì trả về; không thì chờ 200 ms rồi thử lại. Chặn vô hạn tới khi mở cổng COM (dùng trong các bài test) |
| `UART_Print(str)` | [chính, chặn] | `HAL_UART_Transmit` với timeout = `len × 10000 / BaudRate + 20` ms (9600 baud: 100 ký tự ≈ 104 ms + 20 ms). Không kiểm tra kết quả |
| `UART_WaitStart(prompt)` | [chính, chặn] | Xóa cờ tràn, rồi lặp: in `prompt`, chờ nhận 1 ký tự tối đa 2 s. Dùng trong `Gyro_Spin_Calibrate` |
| `UART_TryRead()` | [chính] | Nếu cờ `RXNE` hoặc `ORE` bật: đọc `DR` (xóa cả 2 cờ), trả ký tự 0..255; không thì −1 |

---

## 1b. robot_hsm.c

Single-Arbiter HSM 3 tầng (`#if APP_MAZE`, từ 30/11/2026):

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `Robot_FSM_Init()` | [chính] | Khởi tạo `g_robot` về `ST_BOOT_HW_CHECK`, `feature_flags = FEAT_DEFAULT` (`0x1FBB`: tắt `FEAT_COLLISION_DETECT`, `FEAT_FRONT_WALL_ALIGN` và từ 11/12/2026 thêm bit 13 `FEAT_MAZE_LOG` tắt mặc định), xóa cờ và bộ đếm. Gọi trước `HAL_TIM_Base_Start_IT(&htim9)` |
| `Robot_ISR_2ms_Update()` | [ngắt] TIM9, 2 ms | 4 bước tuần tự: (1) `Sensors_And_Faults_Update_ISR()` (`tick_2ms++`, `Motor_Sensors_Tick()`, đồng bộ `lift_detect_enable`/`collision_detect_enable`/`wall_avoid_enable` với `FEAT_*`, tính `fault_flags`, `MM_UI_Debounce_ISR`, `MM_Still_Holding_ISR`, `Gyro_Zero_ISR_Step`); (2) chụp `st0/evt0/cmd0/mres0`, chạy `Robot_DecideNextState()` (chỉ `HSM_Transition()` ghi `g_robot.state`; chuyển `Motion_Load*` / `Motion_ChainCurve` / `Motion_LoadChainExit` / `Arbiter_DispatchQueueSeg`), rồi gọi `Trace_Log(st0, evt0, cmd0, mres0)` (khi `APP_MAZE_LOG = 1` & `FEAT_MAZE_LOG` bật); (3) `Motor_Reflex_ISR()` (`Motion_PID_Step_2ms` hoặc `Motion_BrakeHold`, tắt `FEAT_MOTOR_OUTPUT` thì `motor_output_enable = 0`); (4) `MPU6500_Tick()` |
| `Robot_MainExecute()` | [chính] | Chạy mỗi vòng `while(1)`: gọi `MM_Buzzer_Update()`, đọc `g_robot.state` / `leaf_entered`, chạy `Main_State()` (boot hw check, `MPU6500_Setup`, boot info, ở `ST_IDLE_READY` nhận `'L'` bật/tắt `FEAT_MAZE_LOG` hoặc `'M'` gửi map, UI beep & `MM_Mode_Validate`, `MM_Mode_Start`, `Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`, `Maze_OnPauseRecordPose`, `Trace_Dump` khi `APP_MAZE_LOG && FEAT_MAZE_LOG`, `MM_Save_Map` — bỏ qua khi `run_mode == MODE_2`, `Maze_OnResume`, tự động `Maze_SendMap` ở `FINISH`/`ERR_LOG_SAVE` chỉ khi `FEAT_MAZE_LOG` bật, báo lỗi) |
| `Robot_SubmitMotionCmd(cmd, goal)` | [chính] | Chép `*goal` vào `g_robot.goal` rồi bật bit `cmd` vào `cmd_flags` (ghi sau cùng) trong vùng tắt ngắt |
| `Robot_SetCmd(cmd)` | [chính] | Bật cờ lệnh không kèm `goal` (`CMD_BOOT_DONE`, `CMD_MAIN_STEP_DONE`, `CMD_REQ_ALIGN_*`, `CMD_REQ_IDLE`, ...) |
| `Robot_RequestError(err)` | [chính] | Ghi `g_robot.err_code = err` rồi bật `CMD_REQ_ERROR` |
| `Robot_SetFeature(mask, on)` | [chính / cả hai] | Bật hoặc tắt bit tính năng 32-bit `FEAT_*` trong `g_robot.feature_flags` |
| `Robot_GetStateHex()` | cả hai | Trả mã `g_robot.state` 16-bit (`HSM_STATE(sup, grp, leaf)`) |
| `Robot_RaiseEvent(evt)` / `Robot_MotionReport(evt, mres)` | [ngắt] | Được `pid.c` gọi trong ngắt TIM9 để báo pha xong (`EVT_PHASE_DONE`), dừng/chạm tường/hủy cua (`EVT_MOTION_DONE` / `EVT_FRONT_WALL_STOP` / `EVT_CURVE_BLOCKED` kèm `MRES_*`), hoặc lệch hướng (`MRES_ABORT` → bật `FAULT_MOTION_ABORT`) |
| `HSM_Transition(next)` / `Robot_DecideNextState()` (nội bộ) | [ngắt] | Bộ phân xử 3 tầng: tầng 1 vỏ cha (`FAULT_HARD_MASK`, lưới `FAULT_SAFETY_ALL`, `CMD_REQ_IDLE`/`ERROR`), tầng 2 timeout nhóm / lá (`HSM_PREP_TIMEOUT_TICKS` 20 s, `CURVE`/`PIVOT` 4 s, `ST_STRAIGHT_BRAKE` `HSM_BRAKE_TIMEOUT_TICKS` 2,5 s, `ALIGN` 6 s → `MRES_FAILED`), tầng 3 lá `ST_*`. Khi rời cặp `ST_STRAIGHT_CRUISE` / `ST_CURVE_ARC`, `HSM_Transition()` tự xả `g_robot.rq_active = 0` và gọi `Motion_QueueResetISR()` |
| `Arbiter_DispatchQueueSeg(idx)` (nội bộ) | [ngắt] TIM9 | Mới 09/12/2026: đọc `Maze_GetRunSeg(idx)` trong ngắt TIM9 khi chạy `CMD_REQ_RUN_QUEUE` (MODE 2); nạp trực tiếp `Motion_LoadQueueStraight()` (`ST_STRAIGHT_CRUISE`, 13/12/2026 truyền thêm `seg->front_ref_mm` cho FrontFix) hoặc `Motion_LoadQueueArc()` (`ST_CURVE_ARC`) với độ trễ 0 ms luồng chính, đặt lại `group_enter_tick` và `leaf_timeout_ticks` |
| `Trace_Log(st0, evt, cmd, mres)` (nội bộ, `#if APP_MAZE_LOG`) | [ngắt] TIM9 | Chỉ biên dịch khi `APP_MAZE_LOG = 1` (khi `= 0` là macro rỗng, tiết kiệm 2 KB RAM). Gọi cuối Bước 2 ngay sau `Robot_DecideNextState()`. Bỏ qua nếu `trace_frozen != 0` hoặc `FEAT_MAZE_LOG` tắt; ghi vào vòng đệm `trace_buf[128]` (`HSM_TRACE_N` = 128, 16 B/bản ghi `HsmTraceRec`) khi `(evt \| cmd) != 0`, `fault_flags != trace_last_flt` hoặc `g_robot.state != st0` |
| `Trace_Dump()` / `St_Short(s)` / `Trace_Bits(...)` (nội bộ, `#if APP_MAZE_LOG`) | [chính, chặn] | Chỉ biên dịch khi `APP_MAZE_LOG = 1`; gọi ở `ST_ERR_LOG_SAVE` trước `MM_Save_Map` cho mọi lỗi trừ `ERR_UI_INVALID` khi bật cả `FEAT_UART_TELEMETRY` và `FEAT_MAZE_LOG`. In tối đa `HSM_TRACE_DUMP_N` (64) bản ghi gần nhất giữa `#TRACE_BEGIN` / `#TRACE_END` qua UART (thêm nhãn `"RUNQ"` cho `CMD_REQ_RUN_QUEUE`) |

---

## 2. pid.c

### 2.1 Động cơ và PID vận tốc

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `Motor_PinsConfigured()` | [chính] | 1 nếu PB0 ở AF1 (TIM1) và PA3 ở AF2 (TIM5) theo thanh ghi `MODER` / `AFR` |
| `Motor_Write(ccr_in1, ccr_in2, duty)` | cả hai | `motor_hw_ok` = 0 → ghi 0 cả 2 CCR (thả trôi). Kẹp duty ±`PWM_MAX` (**3000**, full 8,3 V từ 04/12/2026; trước 2168). duty ≥ 0: IN2 = 3000 (100 %), IN1 = 3000 − duty; duty < 0: IN1 = 3000, IN2 = 3000 + duty. Ghi chân 100 % trước để trạng thái trung gian luôn là phanh |
| `Motor_SetPWM(left, right)` | cả hai | Khi `motor_output_enable == 0` hoặc `(!MOTION_HSM && robot_lifted)` → ép cả hai = 0. Lưu `pwm_left/right`, gọi `Motor_Write` với `MOTOR_*_SIGN` |
| `Motor_Init()` | [chính] | Bật base + PWM TIM1 (CH2N, CH3N) và TIM5 (CH4, CH3), `motor_hw_ok = Motor_PinsConfigured()`, bật encoder TIM2 / TIM3 (`TI12` từ 01/12/2026), chụp số đếm ban đầu, `Curve_Params()` (dựng cả 3 bảng cung `cv_vprof_tab[3][71]`), `Motor_SetPWM(0,0)` |
| `PID_Compute(pid, setpoint, measure, dt)` | [ngắt] | e = setpoint − measure; D theo giá trị đo; gia tốc đặt = Δsetpoint / dt; FF = Kf·sp + Ka·gia tốc + `pid->ff_extra` + `Ks` (nếu sp > 0) hoặc `-(Ks_rev > 0 ? Ks_rev : Ks)` (nếu sp < 0, mới 01/12/2026); out = FF + Kp·e + I_mới + Kd·D. Kẹp [out_min, out_max]; I chỉ cập nhật khi chưa bão hòa hoặc sai số kéo ra khỏi bão hòa |
| `PID_Reset(pid, measure)` | [ngắt] | I = 0, prev_measure = measure, prev_setpoint = 0, `ff_extra = 0` |
| `Wheel_PID(pid, target, measure)` | [ngắt] | target = 0 → `PID_Reset`, trả 0 (phanh). Ngược lại `PID_Compute(…, CONTROL_DT)` |
| `Ramp(current, target, max_step)` | [ngắt] | Đưa current về target, đổi tối đa max_step |
| `Motor_Sensors_Tick()` / `Motor_Speed_Tick()` | [ngắt] | `delta = (int16_t)(CNT − prev)` cho TIM3 (trái) và TIM2 (phải); `Motor_Sensors_Tick` (`MOTION_HSM`) chỉ gọi `Motor_Sensors_Update` (cập nhật vận tốc, quãng đường, odometry, `IR_Tick`), còn `Motor_Speed_Tick` (`APP_MAZE == 0`) gọi `Motor_Speed_Control` (chạy luôn vòng ngoài + PID) |
| `Motor_EncoderCounts(&l, &r)` | cả hai | Số đếm TIM3 / TIM2 mà `Motor_Speed_Tick` vừa đọc ở chu kỳ này (thô) |
| *(Quản lý vùng đệm bài test)* | [chính] | Từ 11/12/2026 (`63c237b`), `Spin_BorrowBuffer` và `Motor_Char_BorrowBuffer` đã bị gỡ; mọi bài test dùng chung `HwTest_BufAcquire` / `HwTest_BufRelease` trong `hw_tests.c` (mục [2b](#2b-hw_testsc--hw_tests_motioninc)) |
| `Curve_SetSpeedScale(k)` | [chính] | Hệ số tốc độ cua 0,5–3: bánh ngoài × k, mọi giới hạn gia tốc của bảng vận tốc cua × k² → cùng đường đi, nhanh gấp k; dựng lại `cv_vprof` (`Curve_Params`). Không đổi khi đang cua (`Curve_Test` tự đặt lại 1 khi xong) |
| `Motor_SetSpeed(l, r)` | [chính] | Chỉ dùng khi `!MOTION_HSM` (hoặc ở test); kẹp ±`MAX_SPEED_MMS` (2000), `motion_mode` = IDLE trước, ghi `target_speed_*`, `motor_pid_enable` = 1 |
| `Motor_Stop()` | cả hai | `motion_mode` = IDLE, `motor_pid_enable` = 0, target = 0, `Motor_SetPWM(0,0)` (phanh ngay) |

**`Motor_Sensors_Update(dl, dr)` & `Motor_Control_Step()`** — [ngắt], tách từ `Motor_Speed_Control` (30/11/2026) để HSM đặt bước phân xử ở giữa:
- `Motor_Sensors_Update` (chạy ở Bước 1 `Robot_ISR_2ms_Update`):
  1. raw = `ENC_SIGN × delta × MM_PER_COUNT / CONTROL_DT` (chỉ để cộng quãng đường); vận tốc cửa sổ = (vị trí bây giờ − vị trí `SPEED_WIN_TICKS` 10 chu kỳ trước) × `MM_PER_COUNT` / 20 ms; `speed += 0,3 × (cửa sổ − speed)`.
  2. `dist += raw × CONTROL_DT` (không lọc); quãng tâm ≠ 0 → `odo_x/y += d × cos/sin(Robot_Heading())`.
  3. `IR_Tick()`.
- `Motor_Control_Step()` (chạy ở Bước 3 `Motion_PID_Step_2ms` hoặc sau phần trên trong `Motor_Speed_Control`):
  1. `Motion_Update()` tính `target_speed_left/right`.
  2. `motor_pid_enable == 0` → `Motion_BrakeHold()` (ở HSM) hoặc giữ PWM tay (ở bài test / `BA_PUSH` tự gọi `Motor_SetPWM`).
  3. Ngược lại (từ 30/11/2026, cập nhật hồ sơ 01/12/2026): **ramp tách 2 thành phần** — thành phần chung `c_ref = (l+r)/2` giới hạn bởi `Ramp_Limit()` (theo hồ sơ `MP->ramp_mms2`: 2000 / 3750 / 4375 mm/s² khi đi thẳng / cua, 2000 ở chế độ khác) và `Ramp_AccelLimit()` (chừa 200 PWM headroom); thành phần lệch `d_ref = (r−l)/2` dùng `Ramp_Limit()` bình thường hoặc `AVOID_DIFF_ACCEL_MMS2` 6000 mm/s² khi `avoid_active = 1`.
  4. **FF quay (`ROT_*`)**: tính `ff_extra` cho 2 bánh gồm trả bớt phần gia tốc lái `Ka × (1 − ROT_KA_FACTOR) × a_d` (`ROT_KA_FACTOR = 0,3`) và bù ma sát xoay thân `ROT_FRICTION_PWM × q / √(v² + q² + V0²)` (`300 PWM`, `ROT_FRICTION_LEVER_MM = 50`, `V0 = 80`; từ 11/12/2026, trước 650 / 30).
  5. Xuất `Motor_SetPWM(Wheel_PID(trái), Wheel_PID(phải))`.

### 2.2 Vòng ngoài chuyển động

**`Motion_Update()`** — nội bộ, [ngắt], gọi trong `Motor_Control_Step`
- Luôn làm (kể cả khi IDLE): lọc `heading_rate_f` (τ 20 ms) từ `yaw_scale × yaw_rate_dps`; gọi **`Wall_FrameSlew()`** xả dần góc `wf_pending_deg` vào `yaw_angle` (03/12/2026); `front = max(IR_FL_Filt, IR_FR_Filt)`, `front_rate` (đạo hàm lọc τ 10 ms); đặt `avoid_active = 0`.
- IDLE → xóa bộ đếm settle và `wall_center_e`, thoát.
- `head_err = heading_target − Robot_Heading()`. HOLD: quấn `head_err` về ±180° bằng cách dời `heading_target` từng 360°.
- `MOTION_BACK` → gọi `Back_Update(head_err)` rồi thoát (tự đặt vận tốc / PWM ép tường sau).
- Không phải HOLD, không phải STRAIGHT, và `|head_err| > motion_abort_deg` (quay: |góc| + 30; cua: 30) → `MFIN(MOTION_ABORT, 0, MRES_ABORT)`, target = 0, thoát (HSM bật `FAULT_MOTION_ABORT`). Đi thẳng không hủy theo lệch hướng từ 25/10/2026.
- CURVE → `Curve_Update()`: trả 2 (dừng vì tường) → thoát; 3 (cua nối vừa ra cung) → tiếp tục STRAIGHT trong chu kỳ này.
- `w_pd = 20 × head_err − 0,5 × heading_rate_f`.
- STRAIGHT: nếu `straight_brake = 1` (`ST_STRAIGHT_BRAKE` dừng khẩn vì tường trước) → `arrived = 1`, `v = 0`, chỉ giữ hướng (`w_pd`) khi tốc độ đo > `STRAIGHT_BRAKE_HOLD_MMS` (50 mm/s), chậm hơn đặt `w_dps = 0`; nếu `straight_in_brake = 1`, vào `|remaining| < 2 mm` chốt `straight_hit = 1` và chỉ sửa lại nếu trôi ≥ `MOVE_RETRY_MM` (10 mm); còn ở `CRUISE` tới đích (`|remaining| < 2 mm`) bật `EVT_PHASE_DONE`. Khi chưa tới (`!arrived`): gọi **`PostEdge_Update()`** dịch `move_start_mm` nếu bắt cạnh mất tường, và `SideWallHold_Update()` (12/12/2026) chốt vách bên từng ô; `v = Stop_Profile(remaining, move_speed_mms)` → điểm hãm (`MP->decel_mms2`) → `Clamp(v, Straight_SpeedCeiling())` → tường trước (`MFIN(MOTION_WALL, EVT_FRONT_WALL_STOP, MRES_FRONT_WALL)` khi `front_mm − front_appr × 0,04 ≤ WALL_TARGET_MM` 25,5 mm, hoặc `Wall_SpeedLimit(front_mm)`) → `Wall_FrameUpdate(v_đo, front_mm)` tích lũy `wf_pending_deg` → cân giữa ô (`Wall_CenterOffset`, vùng chết liên tục 10 mm) + `Straight_HeadI` (khâu I hướng, 12/12/2026), kẹp `w = Clamp(w_pd, 90)`. Sau đó cộng thêm `Wall_Avoid(v, head_err, 1)` (ngoài giới hạn ±90 °/s; đi chéo dùng `Diag_PillarAvoid`) nếu `move_wall` và `v > 0`, rồi khi `v >= 200 mm/s` kẹp **tổng `w`** theo giới hạn bám ngang `MP->a_lat_mms2 / v × RAD2DEG` (03/12/2026).
- CURVE ngoài đoạn cung (`cv_phase != CV_ARC`) khi `v > 0` cũng cộng thêm `Wall_Avoid(v, head_err, 0)` (khe 23 mm, hệ số × 1,2) và kẹp tổng `w` theo bám ngang khi `v >= 200 mm/s`.
- HOLD → `Hold_Update()` (trong HSM khi `ws_force && (ws == WS_DONE || ws == WS_FAIL)` phát `EVT_MOTION_DONE`). TURN → tới đích khi `|head_err| < 1°`; `w = Motion_Profile(head_err, 300, 1500)`.
- Tách bánh: `dv = w × π/180 × 38`; STRAIGHT / CURVE không kẹp theo `MAX_SPEED_MMS`, TURN / HOLD kẹp ±`MAX_SPEED_MMS` (2000 mm/s).
- Hoàn thành: tới đích và cả 2 bánh < 10 mm/s liên tục 60 ms → `MFIN(...)` báo `EVT_MOTION_DONE` + `MRES_*`.

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `Wall_Avoid(v, head_err, straight)` (nội bộ) | [ngắt] | Né tường bên tức thời khi `wall_avoid_enable = 1`, `wall_guard = 1`, `v ≥ AVOID_MIN_MMS` (100 mm/s). Dùng `c = IR_L_MM() / IR_R_MM()` (`<= WALL_SIDE_PRESENT_MM` 80 mm; nếu `<= IR_SIDE_NEAR_MM` 10 mm coi `c = 0`), giữ `av_rate = 0` trong `AVOID_RATE_HOLD_MS` (20 ms) đầu, dự đoán `cp = c − max(close,0)·0,12`. `straight = 1` (đi thẳng không chéo, 12/12/2026): né khi khe **đo** `c < Avoid_StraightGap(s)` (30 mm) hoặc `cp < 15 mm`; `straight = 0` (pha vào / ra cua, 13/12/2026): né khi `cp < AVOID_CURVE_GAP_MM` (23 mm), hệ số × `AVOID_CURVE_GAIN` 1,2. Trả `19,5·(ngưỡng − khe)` °/s kẹp `min(390, MP->a_lat_mms2 / v × RAD2DEG)`, đặt `avoid_active = 1`, tăng `wall_avoid_ticks` |
| `Avoid_StraightGap(s)` (nội bộ) | [ngắt] | Mới 12/12/2026: khe né đi thẳng bên `s` = `min(AVOID_STRAIGHT_GAP_MM 30, wall_ctr_x − WALL_CENTER_DEADBAND_MM − AVOID_STRAIGHT_CTR_MARGIN_MM 4)`, không dưới `AVOID_GAP_MM` 15 |
| `Diag_FrontAvoid()` (nội bộ) | [ngắt] | Mới 12/12/2026: đẩy trụ khi đi chéo theo 2 mắt trước (`DIAG_FRONT_*`), 0 khi cả 2 mắt cùng thấy. Chỉ chạy khi `DIAG_FRONT_AVOID_ENABLE` = 1 (**mặc định 0**) |
| `Traj_Observer_Step_2ms()` (nội bộ) | [ngắt] | Mới 12/12/2026: chống trượt bánh (`USE_SLIP_GUARD`, **mặc định 0**): so tốc độ quay encoder với gyro (`SLIP_*`), chỉ đặt `slip_scale` (thu nhỏ ramp) và `pid_i_freeze`; không ghi PWM, không đổi trạng thái HSM |
| `Wall_FrameUpdate(v, front_mm)` & `Wall_FrameSlew()` (nội bộ) | [ngắt] | Khi `wall_frame_enable = 1`, `v ≥ 100 mm/s`, mắt trước `front_mm ≥ WALL_CENTER_FRONT_MM` (71 mm), `\|beta\| ≤ 10°`, bám liên tục 1 vách `<= 70 mm` trên đoạn `150 mm` (`≥ 30` mẫu): hồi quy `y_b ± d` theo quãng đường (11/12/2026: cộng cánh tay đòn mắt `SIDE_EYE_LOOK_MM × sin(beta)`); nếu `RMS ≤ 2,0 mm` và `\|e_deg\| ≤ 4,0°`, cộng `corr = -0,5 × e_deg / yaw_scale` vào `wf_pending_deg` để `Wall_FrameSlew()` xả dần tối đa `WALL_FRAME_SLEW_DEG` (**0,12° / 2 ms**) vào `yaw_angle`, tăng `wall_frame_fixes` |
| `PostEdge_Reset()` & `PostEdge_Update(s, v_mms, shift_s_origin)` (nội bộ) | [ngắt] | Đồng bộ quãng đường dọc theo cạnh **có tường → không tường** trên lưới 180 mm (bật mặc định ở HSM: `post_edge_enable = MOTION_HSM`, `POST_EDGE_ENABLE` = 1). Luật 12/12/2026: mặt bằng `>= 30 mm` trong `<= 68 mm`, tụt qua 50 % nền trong 25 mm, lệch ngang `<= POST_EDGE_MAX_LAT_MM` 30 mm, xác nhận mở thật trong 40 mm; đọc `adc_value[1]` / `[2]` + trung vị 3 riêng. 13/12/2026 (log `Wall_Scan` Lần 3–4): điểm cắt lùi `v × POST_EDGE_IR_DELAY_S` (4 ms) và mốc / góc chiếu riêng 2 mắt: trái `POST_EDGE_OFFSET_L_MM` 18,7 mm / `POST_EDGE_TAN_L` 0,445, phải `POST_EDGE_OFFSET_R_MM` 26,4 mm / `POST_EDGE_TAN_R` 0,130 (`POST_EDGE_OFFSET_MM` = trung bình 22,55 mm). Dịch cùng cửa sổ vách (`SideWallHold_Shift`). Khi chạy đoạn thẳng vuông góc từ `run_queue[]`, truyền `traveled + straight_pe_off_mm` để căn đúng pha tâm ô sau mọi loại cung cua; dịch `move_start_mm` và `q_next_origin_mm` khi `\|err\| <= 20 mm` |
| `DiagPost_Reset()` & `DiagPost_Update(s, v_mms)` (nội bộ) | [ngắt] | Mới 09/12/2026: khi `straight_diag_mode == 1`, bắt cực tiểu khoảng cách đỉnh trụ góc đi ngang qua mắt bên mỗi `DIAG_STEP_MM` (`127,28 mm`, `<= 28 mm` rồi thả `>= 38 mm`), đối chiếu với `(m + 0,5) × 127,28 − look`, trả lượng hiệu chỉnh dọc (`DIAG_POST_GAIN = 0,5`, cửa sổ `±14 mm`) để dịch `move_start_mm` & `q_next_origin_mm`. 13/12/2026: `look` riêng 2 mắt `DIAG_POST_LOOK_L/R_MM` 53,6 / 65,1 mm + `POST_EDGE_TAN_L/R × (d_min − 15,2)`, vị trí đỉnh lùi `v × DIAG_POST_IR_DELAY_S` (8,7 ms, tính theo bộ lọc IR cũ) |
| `Diag_PillarAvoid()` (nội bộ) | [ngắt] | Mới 09/12/2026: trong chế độ chạy thẳng chéo $45^\circ$, chỉ bẻ nhẹ góc lái tối đa `±4°` khi 1 mắt bên đọc quá sát trụ góc (`< 12,5 mm`), phối hợp với phản hồi lệch ngang odometry `straight_diag_lat_mm` (`DIAG_LAT_RATE_INV_S = 4,5 1/s`) |
| `Curve_GetSpec(type)` / `Curve_SpecSpeed(type, profile_idx)` / `Curve_EvalC2(...)` | cả hai / [ngắt] | Mới 09/12/2026: tra bảng 7+1 cung cua `CurveSpec_t`, tính tốc độ an toàn theo hồ sơ (`CURVE_SS90_WIDE` và `CURVE_SS90` tái sử dụng bảng `cv_vprof_wide` / `cv_vprof`), và tính góc mẫu `th_rad(s)` + độ cong `kappa(s)` theo biên dạng $C^2$ (`Sin² – Const Arc – Cos²`) |
| `Motion_QueueResetISR()` / `Motion_LoadQueueStraight(dist, v_max, v_end, is_diag, edge_off, stop_at_end, front_ref_mm)` / `Motion_LoadQueueArc(...)` | [ngắt] (`MOTION_HSM`) | Mới 09/12/2026: nạp đoạn thẳng (vuông góc hoặc chéo `is_diag=1`) và cung cua $C^2$ nối tiếp từ `run_queue[]` với gốc liên tục `q_next_origin_mm - q_next_ds_corr`, truyền lệch ngang `q_next_lat_mm` / `y0` vách lưng và căn pha `straight_pe_off_mm`. 13/12/2026: `front_ref_mm` > 0 (chỉ đoạn vuông góc không dừng) bật FrontFix cho đoạn đó; `Motion_QueueResetISR` xóa mốc |
| `FrontFix_Update(traveled, v_mms, d_fl, d_fr)` (nội bộ) | [ngắt] | Mới 13/12/2026 (`FRONT_FIX_*`, `pid.h`): trên đoạn thẳng vuông góc nối vào cung có `ff_ref_mm` > 0, trong `FRONT_FIX_WIN_MM` (30 mm) cuối đoạn so quãng còn lại theo encoder với khoảng cách 2 mắt trước (TB, bù trễ `FRONT_FIX_LAG_S` 3 ms) trừ mốc; bỏ mẫu khi `v <= 150 mm/s`, 2 mắt lệch `> 12 mm`, lệch hướng `> 3°` hoặc `|e| > 25 mm`. Còn `FRONT_FIX_APPLY_MM` (4 mm): đủ `FRONT_FIX_MIN_N` (4) mẫu và `|TB| <= FRONT_FIX_MAX_CORR_MM` (20 mm) thì trả lượng sửa `−GAIN × TB` (`Motion_Update` cộng vào `move_start_mm`, `q_next_origin_mm`, `SideWallHold_Shift`), không thì tăng `ff_skip_n`. Chỉ chốt 1 lần mỗi đoạn |
| `PostCenter_Reset()` / `PostCenter_Update(v, front_mm, s_grid)` (nội bộ, `POST_CENTER_ENABLE`) | [ngắt] | Mới 13/12/2026: đi thẳng vuông góc mà `Wall_CenterOffset` không có vách chắc: chụp cực tiểu mỗi mắt bên trong ±`POST_CENTER_WIN_HALF_MM` (30 mm) quanh mốc cột `POST_EDGE_OFFSET_L/R_MM`, đỉnh hợp lệ `<= 78 mm`. Qua cửa sổ: 1 bên `< POST_CENTER_PUSH_MM` (46 mm) → lệch = 46 − d; 2 bên chênh `> POST_CENTER_PAIR_DB_MM` (16 mm) → nửa phần vượt; kẹp ±15 mm, xả dần trong `POST_CENTER_SPAN_MM` (110 mm), góc `asin(8 × lệch / v)` kẹp 1,5°. Tắt khi tường trước `< 71 mm`; đặt về 0 khi `Wall_CenterOffset` có vách chắc |
| `Curve7_Single_Test(type, dir, speed_scale)` / `Diag_Zigzag_Test(steps, v_mms, with_dd90)` | [chính, chặn] | Mới 09–10/12/2026: bài test sàn gỗ cho từng cung $C^2$ và hành lang zíc-zắc có/không `DD90` (chạy được ở cả `APP_MAZE = 0` và `1`, kích bằng che IR trái, nối mượt không phanh `q_chain_done`, in dòng `#CURVE7,...` / `#ZIGZAG,...` kèm mã `res`/`step` qua `UART_Print`) |
| `SideWallHold_Reset()` / `SideWallHold_Update(s)` / `SideWallHold_Shift(corr)` / `SideWin_Get(w, k, *hit)` (nội bộ) | [ngắt] | Mới 12/12/2026, sửa 13/12/2026: 2 cửa sổ cho mỗi ô k của đoạn thẳng, dùng `IR_*_MedRaw` → mm: **có tường** `WALL_HOLD_WIN` 125 → 115 mm trước tâm ô (lấy 5 mẫu **mới nhất**, trung bình `<= SIDE_WALL_DETECT_MM` 80 mm), **không tường** `OPEN_HOLD_WIN` 180 → 115 mm (5 mẫu liên tiếp đều `> 80 mm`); đổi ô thì chốt kết quả ô cũ |
| `Motion_GetSideWallConfirmed(k, *l, *r)` | [chính] | Mới 12/12/2026: kết quả vách trái / phải của ô k (tắt ngắt khi đọc). Có tường nếu cửa sổ có tường nói có, hoặc cửa sổ không tường không xác nhận trống (mâu thuẫn → có tường); trả `false` khi chưa đủ dữ liệu (bộ giải dùng trung vị `HW_Left/RightWallMed`) |
| `Motion_GetLateralMM(*lat)` | [chính] | Mới 12/12/2026: lệch ngang ước lượng `lat_est_mm` (+ = lệch trái) từ cân giữa ô + trôi theo hướng, giữ qua lúc dừng; `Uturn_Deg` dùng chọn chiều quay đầu |
| `Back_Update(head_err)` (nội bộ) | [ngắt] | Mới 30/11/2026: máy 3 pha `BA_APPROACH` → `BA_PUSH` → `BA_SETTLE` lùi áp tường sau (có điều kiện `BACK_ARM_FRAC` 0,75 / `BACK_ARM_MS` 400 ms, chạm giả `BACK_FALSE_MM` 4 mm tối đa 3 lần, lệch lực `BACK_PUSH_EXTRA` 400 chỉ trong `BACK_PUSH_EXTRA_MS` 400 ms đầu) |
| `Robot_Heading()` | cả hai | `yaw_scale × yaw_angle` (độ, dương = trái, không quấn) |
| `Robot_Distance()` (nội bộ) | cả hai | Quãng tâm xe = (dist trái + dist phải) / 2 |
| `Motion_Profile(rem, vmax, a)` (nội bộ) | [ngắt] | `min(√(2·a·\|rem\|), vmax)` mang dấu của rem |
| `Stop_Profile(rem, vmax)` (nội bộ) | [ngắt] | Mới 01/12/2026: đường hãm 2 bậc tới điểm dừng (`MP_STOP_TAIL_MMS` = 200 mm/s): xa hãm theo `MP->decel_mms2` (1000 / 3400 / 4500), còn `≤ 200² / (2·1000)` = 20 mm cuối hãm theo `MOVE_DECEL_MMS2` (1000 mm/s²) |
| `Ramp_Limit()` / `Ramp_DiffLimit()` (nội bộ) | [ngắt] | Trả `MP->ramp_mms2` (tâm xe: 3500 / 3800 / 5000) hoặc `MP->diff_ramp_mms2` (phần lái: 3500 / 3800 / 8000, tách riêng 11/12/2026) khi `MOTION_STRAIGHT` / `MOTION_CURVE`, ngược lại trả `MAX_ACCEL_MMS2` (3500) |
| `Wall_SpeedLimit(front_mm)` (nội bộ) | [ngắt] | `front_mm` ≥ `WALL_SLOW_MM` (140 mm) → không giới hạn. Ngược lại v² tuyến tính theo mm từ v_max (ở 140 mm) tới `WALL_APPROACH_MMS` (ở `WALL_TARGET_MM` 25,5 mm; 12/12/2026, trước nội suy theo IR). Nếu `move_speed_mms` > `STRAIGHT_VLIM_MIN_MMS` (600) thì v_max = max(600, `straight_vpeak`) |
| `Straight_SpeedCeiling()` (nội bộ) | [ngắt] | Chỉ khi ramp đã tới vận tốc đặt (`2 × Ramp_Limit() × CONTROL_DT`): bánh nào \|PWM\| ≥ `PWM_MAX` − 200 (**2800** với `PWM_MAX = 3000`) thì trần = max(tốc độ đo, `STRAIGHT_VLIM_MIN_MMS` 600); không thì trần tăng 300 mm/s² tới `move_speed_mms`. Ghi nhận `straight_vpeak` |
| `Ramp_AccelLimit(pid, v, pwm, a_prev, a_lim)` (nội bộ) | [ngắt] | Gia tốc tối đa khi tăng \|vận tốc đặt\| của 1 bánh: (`PWM_MAX` − 200 − (\|pwm\| − Ka × a_prev theo chiều chạy)) / Ka, kẹp `±a_lim` (`Ramp_Limit()`); âm chỉ khi \|v\| > 600 |
| `Wall_CenterOffset(v, front_mm)` (nội bộ) | [ngắt] | Viết lại 11–12/2026: mỗi bên chỉ dùng khi vách chắc (`Wall_CenterSideStable`: `<= WALL_CENTER_SOLID_MM` 68 mm liên tục `WALL_CENTER_STABLE_MM` 30 mm); 2 vách: trung bình, 1 vách: đẩy ra và kéo vào (kéo vào kẹp `WALL_CENTER_PULL_MAX_MM` 20 mm); vùng chết liên tục `WALL_CENTER_DEADBAND_MM` 10 mm; tắt khi `front_mm < WALL_CENTER_FRONT_MM` (71 mm) ; dưới `WALL_CENTER_V_MIN_MMS` (200 mm/s) tính góc như ở 200 rồi giảm dần. Ra `asin(WALL_CENTER_RATE_INV_S 15,6 × lệch / v)` kẹp `MP->wall_ctr_max_deg` (1,95°), lọc τ 15 ms; cập nhật `lat_est_mm`. `wall_center_in_cell` chỉ còn là cờ báo |
| `Wall_CenterSideStable(side, d)` / `Wall_CenterReset()` (nội bộ) | [ngắt] | Mới 11–12/2026: đếm quãng đi liên tục vách bên `side` chắc; xóa bộ đếm và bộ lọc khi đổi đoạn |
| `Straight_HeadI(e_deg, v)` (nội bộ) | [ngắt] | Mới 12/12/2026: khâu I giữ hướng khi đi thẳng (`HEADING_KI` 150, kẹp `HEADING_I_MAX_DPS` 40 °/s); đứng yên khi đang né, khi \|e\| > `HEADING_I_ERR_MAX_DEG` 3° hoặc khi dừng; về 0 khi rời đi thẳng |
| `Motion_Begin()` / `Motion_SetOrigin()` | [chính] | Chỉ dùng ở bài test (`APP_MAZE == 0`): đặt gốc vị trí / hướng (có hoặc không zero gyro) |
| `Motion_OnLifted()` / `Motion_OnPlaced()` | [ngắt] | Chỉ chạy khi `!MOTION_HSM` (`APP_MAZE == 0`); trong build HSM, an toàn nhấc/đặt do `robot_hsm.c` xử lý |

### 2.3 API chặn (bài test khi `APP_MAZE == 0`)

Khi `APP_MAZE == 1` (`MOTION_HSM`), `Motion_BlockActive()` chặn các hàm này để đảm bảo HSM nắm quyền duy nhất (`APP_MAZE == 0` chạy bình thường trong các bài test):

| Hàm | Trả về | Mô tả |
| :--- | :--- | :--- |
| `Move_Straight(dist, speed)` | 1 xong, 0 hỏng, 2 dừng trước tường + căn được | speed < 1 hoặc \|dist\| < 2 → bật `MOTION_HOLD`. Ngược lại chạy thẳng có `Wall_Align()` nếu gặp tường |
| `Turn_Angle(deg)` | 1 / 0 | `Turn_Angle_Begin` + `Motion_Wait(5000 + 2000·\|deg\|/300)` |
| `Turn_Left(deg)`, `Turn_Right(deg)` | 1 / 0 | \|deg − 90\| < 1 → `Smooth_Turn_Left_90()` / `Right_90()`; góc khác → `Turn_Angle(±deg)` |
| `Wall_Align()` | 1 / 0 | `Wall_Align_Begin` rồi lặp `Wall_Align_Poll` tới khác BUSY |
| `Back_Align()` | 1 / 0 | `Back_Align_Begin` rồi lặp `Back_Align_Poll` tới xong / hỏng (dùng bởi `Curve_Test` / `Back_Align_Test`) |

### 2.4 API không chặn (HSM trong ngắt TIM9 + hàm hỗ trợ)

Khi `APP_MAZE == 1` (`#if APP_MAZE`), `robot_hsm.c` điều khiển `pid.c` qua bộ hàm chạy trong ngắt TIM9 dưới đây (các hàm `*_Begin`/`*_Poll` cũ chỉ dùng khi `APP_MAZE == 0`):

| Hàm | Mô tả |
| :--- | :--- |
| `Motion_PID_Step_2ms(st, wall_pid)` | [ngắt] Bước 3 của HSM: ánh xạ `RobotState_t` → `MotionMode`, đặt `straight_in_brake = (st == ST_STRAIGHT_BRAKE)` (`0` thì xóa `straight_hit`), bật/tắt `wall_center`, chạy `Motor_Control_Step()` |
| `Motion_BrakeHold()` | [ngắt] Bước 3 ở trạng thái tĩnh của HSM: `motion_mode = IDLE`, tắt PID, reset PID & `rot_d_prev`, `Motor_SetPWM(0,0)` |
| `Motion_SetOriginISR()` | [ngắt] Đặt `heading_target = Robot_Heading()`, xóa odometry về (0, 0) |
| `Motion_SetProfile(p)` / `Motion_GetProfile()` / `Motion_ProfileOf(p)` | [chính / cả hai] Mới 01/12/2026: đổi hoặc đọc hồ sơ `MPROF_BASE / SEARCH / RUN` (`mp_sel`, chỉ đổi khi đứng yên ở `Maze_OnEnterDecide`) và trả `const MotionProfile*` |
| `Smooth_Turn_SpeedOf(p)` / `Smooth_Turn_MidSpeedOf(p)` | cả hai Mới 01/12/2026: gọi `Curve_Params()`, trả tốc độ đầu cung và giữa cung của cung thường (L 140) theo hồ sơ `p` (BASE 335 / 243, SEARCH 339 / 243 mm/s) |
| `Motion_LoadStraight(dist, speed, slow_mm, slow_v, start_off_mm)` | [ngắt] Nạp đoạn thẳng cho `ST_STRAIGHT_CRUISE` từ `ST_RUN_DECIDE`; trả timeout (ms). `start_off_mm` (11/12/2026): trục đang ở trước tâm ô bắt đầu chừng này (áp đuôi tường sau: `BACK_FWD_MM` 54) → gốc dời lên, mọi mốc lưới ô giữ nguyên pha |
| `Motion_UpdateStraight(dist, slow_mm, slow_v)` | [ngắt] Đổi đích và điểm hãm ngay trên đoạn đang `ST_STRAIGHT_CRUISE` |
| `Motion_LoadBrake(now)` / `Motion_LoadBrakeFromCurve(now)` | [ngắt] Chuyển sang `ST_STRAIGHT_BRAKE` (`now=1`: dừng ngay vì tường trước với `straight_brake = 1`; `0`: hãm tới đích / tâm ô góc) |
| `Motion_ChainCurve(dir, corner_mm, exit_mm, wide, emg, force)` | [ngắt] Nối cua từ `ST_STRAIGHT_CRUISE` (`dir`: +1 trái, −1 phải; `wide` cung rộng MODE 2; `emg` cua khẩn cấp ngay sau cua nối, 12/12/2026; `force` dò map không từ chối vì quá nhanh). Kiểm tra `room >= CURVE_CHAIN_MIN_MM` (**−6,0 mm**; cua khẩn cấp tới `CURVE_EMG_LATE_MM` 15 mm trễ) và (khi `!force`) `v <= √(ve² + 2·MP->decel_mms2·max(room,0)) + 20`; 1 = nhận (`ST_CURVE_ENTRY`), 0 = từ chối (`CHAIN_REFUSED`) |
| `Motion_LoadCurve(dir, app, exit, v_turn, vmax)` | [ngắt] Bắt đầu cua đứng yên từ `ST_RUN_DECIDE` |
| `Motion_LoadChainExit()` | [ngắt] Khi `ST_CURVE_ARC` xong ở cua nối: gọi `Curve_ChainExitParams()` sang `ST_STRAIGHT_CRUISE` hướng mới |
| `Motion_LoadPivot(deg)` | [ngắt] Nạp quay tại chỗ `ST_PIVOT_*` (`heading_target += deg`, dương = trái) |
| `Motion_LoadAlignFront()` | [ngắt] Bật `MOTION_HOLD` + `ws_force = 1` cho `ST_ALIGN_FRONT_WALL` |
| `Motion_LoadAlignBack()` | [ngắt] Nạp `MOTION_BACK` (`BA_APPROACH`) cho `ST_ALIGN_BACK_PUSH` |
| `Motion_AlignBackSnap()` / `Motion_AlignBackZeroDone(ok)` | [ngắt] Khi ép xong: lưu `BackAlignInfo`, sửa `yaw_angle` & `heading_target` theo `ba_href` nếu xoay ≤ 15° **và** từ 01/12/2026 `\|gyro_err_deg\| ≥ BACK_SNAP_MIN_DEG` (1,5°); cập nhật `zero_ok` sau `ST_ALIGN_BACK_ZERO` |
| `Motion_LoadAlignBackFwd(dist_mm)` / `Motion_BackReturnDist()` | [ngắt] Nạp đoạn tiến về tâm ô ở `ST_ALIGN_BACK_FWD` — từ 11/12/2026 chỉ ở nhánh hỏng: `BACK_FWD_MM` (54 mm) khi không áp phẳng, hoặc quãng chạy trả về chỗ cũ khi `MRES_NO_WALL` (áp thành công thì về thẳng `ST_RUN_DECIDE`) |
| `Curve_NormalD()` / `Curve_WideD()` | cả hai: khoảng đầu cung – tâm ô góc của cung thường (**81,8 mm** ở L 140) / cung rộng; bộ giải dùng làm điểm hãm (`HW_CurveD`) |
| `Move_Straight_Traveled()` / `Motion_CurveExits()` / `Smooth_Turn_Speed()` / `Back_Align_Info()` | Đọc quãng đã đi từ đầu đoạn, bộ đếm 8-bit số lần ra cung, vận tốc đầu cung của hồ sơ đang chọn (`cv_vprof[0]`), và kết quả căn lưng gần nhất |
| `Move_Straight_Begin` / `SetTarget` / `SetSlowPoint` / `ChainTurn` / `Turn_Angle_Begin` / `Wall_Align_Begin` / `Back_Align_Begin` / `Smooth_Turn_Begin` | Bộ API luồng chính cho `APP_MAZE == 0` (`Back_Align` còn gọi bởi `Curve_Test` / `Back_Align_Test`) |

### 2.5 Cua cong (nội bộ)

| Hàm | Mô tả |
| :--- | :--- |
| `Curve_Theta(u)`, `Curve_Kappa(u)` | Góc mẫu θ(u) = π/2·u − sin(2πu)/4 (rad) và độ cong κ = (π/L)·sin²(πu), u = (s − đầu cung) / L |
| `Curve_D(L)` | D = L × trung bình cos θ (100 điểm) ≈ **81,8 mm** với `CURVE_ARC_LEN_MM = 140 mm` (11/12/2026 người dùng đưa lại 140; ở 130 mm là 76,0) |
| `Curve_EmgGeom()` / `Curve_EmgLegs(l1, l2, *X, *Y)` | Mới 12/12/2026: tính 1 lần (trong `Curve_Params`) hình học cua khẩn cấp — cung C² lệch 2 chân `L1` 96,7 / `L2` 57,2 mm (`R_min` 49,0), bắt đầu ngay điểm ra cung trước, ra như cua thường; dựng bảng `cv_vprof_emg[3]` |
| `Curve_RunTab(type)` / `Curve_QueueSelectTab(type, vt)` | Mới 11/12/2026: bảng vận tốc dọc cung hồ sơ RUN riêng cho từng loại cua hàng đợi MODE 2 (khóa `MP_RUN_VMAX_*`); chọn bảng cho `Motion_LoadQueueArc` (RUN: bảng của loại cua thu nhỏ theo vt; hồ sơ khác: SS90 theo bảng cung thường, loại khác giữ vt hằng) |
| `CurveQ_Avoid(s)` / `CurveQ_AvoidThr(nom)` | Mới 11/12/2026: né trong đoạn cung hàng đợi MODE 2 (`CQ_AVOID_*`): ngưỡng = số đọc nhỏ nhất khi chạy đúng quỹ đạo `cq_avoid_nom[]` − 5 mm (kẹp 30, tắt dưới 12), lái ra 0,6 °/mm tối đa 5° |
| `Curve_Params()` | Tính 1 lần (gọi trong `Motor_Init`, hoặc khi đổi `cv_speed_k`): dựng cả 3 bảng `cv_vprof_tab[3][71]` (`Curve_Profile`), vận tốc giữa cung `cv_vt_tab[3]` và D |
| `Curve_Profile(P, vp)`, `Curve_VPoint(P, u)`, `Curve_AccelLimit(P, u, v, brake)`, `Curve_KDK(u)` | Bảng 71 điểm cho từng `MotionProfile *P`. Điểm u: v ≤ `P->wheel_max`/(1 + κ·38), √(`P->a_lat`/κ), √(`P->a_wheel`/(38·\|κ'\|)); quét ngược với `P->decel` và xuôi với `P->exit_accel` |
| `Curve_ArcSpeed(u)`, `Curve_EntrySpeed(vt, vmax, kind)` | [ngắt] Vận tốc tâm của lần cua này tại u = nội suy bảng `cv_vprof_tab[mp_sel]` × hệ số thu nhỏ (`vt / cv_vt_auto`, ≤ 1), không quá trần; vận tốc đầu cung ứng với `vt`, `vmax` theo bảng của `kind` (`CV_KIND_NORMAL` / `WIDE` / `EMG`; dùng khi xét nhận nối cua) |
| `Curve_Setup(dir, start, corner, exit, vt, vmax, kind)` | Chọn L / D / bảng theo `kind` (thường, rộng, khẩn cấp — cua khẩn cấp có `D` vào / ra khác nhau). Đặt các mốc: đầu cung = corner − D, cuối cung = đầu cung + L, điểm dừng = cuối cung + exit − D, điểm kiểm tra phía rẽ = min(corner − `CURVE_SENSE_BEFORE_MM`, đầu cung − 2) (với `CURVE_SENSE_BEFORE_MM = SIDE_EYE_LOOK_MM`). Hướng gốc `cv_h0 = heading_target`. Hệ số thu nhỏ bảng, trần = max(vmax, vt), vận tốc đầu / cuối cung `cv_v_entry` / `cv_v_exit`. Trần tiếp cận = vận tốc đầu cung nếu corner ≤ 180 else trần. Xóa thống kê, `cv_chain` = 0 |
| `Curve_TurnSideWall()` / `Curve_TurnSideMM()` | Mắt bên phía rẽ (`IR_L_MM()` hoặc `IR_R_MM()`) ≤ `WALL_SIDE_PRESENT_MM` (80 mm, từ 01/12/2026) |
| `Curve_ChainExit()` / `Curve_ChainExitParams()` | Trong ngắt, lúc ra cung của cua nối: `heading_target = cv_h0 ± 90`, `move_start_mm = cv_start + cuối cung − (D + ds_exit)` (chiếu lệch dọc `ds_exit = Clamp(cv_dir·(cv_y − cv_yr), ±15 mm)` từ 03/12/2026), đích = `cv_exit_mm`, tốc độ / trần = v_max, `move_wall = wall_guard`, điểm hãm (0, vận tốc cuối cung), `cv_exits++`, gọi `PostEdge_Reset()` (`Curve_ChainExit` còn đặt `motion_mode = STRAIGHT`) |

**`Curve_Update(front_mm, front_appr, *v, *w)`** — nội bộ, [ngắt], gọi từ `Motion_Update` khi `MOTION_CURVE`
1. s = quãng từ `cv_start`, ds = s − s trước.
2. Pha A (tiếp cận): chạy `PostEdge_Update()` khi `post_edge_enable != 0 && s < cv_s_arc0 − 8 mm` (dịch `cv_start`); nếu `post_edge_enable == 0` dùng dự phòng `CURVE_EDGE_POS_MM` (`156 mm`, kẹp `±20 mm`). Tới điểm kiểm tra lần đầu: `wall_guard` và phía rẽ có tường (`<= 80 mm`) → `cv_blocked`, pha `CV_STOP` (hoặc trong HSM phát `EVT_CURVE_BLOCKED`). Tới đầu cung → pha `CV_ARC` (trong HSM phát `EVT_PHASE_DONE`), lưu góc encoder / gyro, khởi tạo lệch ngang `y0` từ vách lưng (`d_out <= 60 mm`, kẹp `±12 mm`); không có vách lưng thì `y0 = 0` (`CURVE_Y0_FROM_LAT` = 0, 13/12/2026; bật thì lấy `lat_est_mm` kẹp 10 mm).
3. Hết cung → trong HSM với cua nối phát `EVT_PHASE_DONE` để `Robot_DecideNextState` gọi `Motion_LoadChainExit()` (nếu `test_override_isr != 0` tự gọi `Curve_ChainExitParams()` ngay và trả 3); cua đơn sang pha `CV_EXIT`, trần = vận tốc cuối cung.
4. Hướng mẫu `heading_target = cv_h0 ± θ(u)` (u kẹp 0..1; `CV_STOP` giữ u = 0).
5. Vận tốc: A: min(trần tiếp cận, √(v_đầu_cung² + 2·`MP->decel_mms2`·(đầu cung − s))); B: `Curve_ArcSpeed(u)`; C / STOP: `min(cv_v_cap, Stop_Profile(điểm dừng − s, cv_v_cap))`, pha C chỉ tăng trần (`MP->exit_accel_mms2`) sau khi lệch hướng < 2° và lệch ngang < 3 mm; tới điểm dừng (< 2 mm) → v = 0, "đã tới".
6. Tường trước (trừ pha B): `front_mm − front_appr·0,04 ≤ WALL_TARGET_MM` (**25,5 mm**) → dừng với `MRES_CURVE_BLOCKED` / `MRES_FRONT_WALL`, trả 2.
7. Lệch ngang = odometry thật (ds × hướng gyro) so với quỹ đạo mẫu (ds × hướng mẫu).
8. Góc lái thêm: A / STOP → `Wall_CenterOffset`; B và đầu C → −0,5 × lệch ngang (±5°); C sau 60 mm → cân giữa ô nếu có tường.
9. w = w_mẫu (κ × v_ref × hướng) + kẹp(20 × (hướng mẫu + lái − hướng gyro) − 0,5 × (rate − w_mẫu lọc), ±90). (Chú ý: pha A và C khi `v > 0` được `Motion_Update` cộng thêm `Wall_Avoid(v, head_err, 0)`. Cung MODE 2 kết thúc / kéo dài theo gyro `CQ_GYRO_*` và né trong cung `CurveQ_Avoid`.)

### 2.6 Căn tường trước (nội bộ, [ngắt]; đã tắt trong mê cung từ 01/12/2026)

| Hàm | Mô tả |
| :--- | :--- |
| `Hold_Update(head_err, w_pd, fl, fr, d_fl, d_fr, front_appr, *v, *w)` | Mỗi 2 ms khi `MOTION_HOLD`. Từ 12/12/2026 khoảng cách theo mm (`front_mm = min(d_fl, d_fr)`; `fl`, `fr` thang IRFR chỉ cho cân 2 mắt). Thứ tự: giới hạn 2500 ms → lùi khi `front_mm < WALL_STOP_MM` (**22 mm**) tới `> WALL_TARGET_MM` (**25,5 mm**) → tiến tới khi `front_mm − front_appr × 0,04 ≤ 25,5 mm` → quay chỉnh `WS_TURN` → giữ hướng (2° / 0,7°, 40–180 °/s) → máy trạng thái `ws` (chỉ khi `wall_guard`). Chi tiết: [business-flows.md](business-flows.md) mục 6 |
| `Wall_Evaluate()` | Đủ 25 mẫu đo: trung bình FL, FR (một mắt xa hơn `WALL_PRESENT_MM` **85 mm** → hỏng); r = (FL − FR)/(FL + FR) − `WALL_R_OFFSET`. Chưa có g → quay thử 4°, lần sau g = Δr/Δh (\|g\| < 0,002 → hỏng). Có g → cập nhật cát tuyến khi bước > 1°. step = −r/g; \|step\| < 0,5° (hoặc < 1° sau lần quay vượt qua) → `WS_ZERO`; quá 5 lần / ngoài ±20° → hỏng; không thì `Wall_TurnTo(h + step)` |
| `Wall_ZeroTick()` | Mỗi mẫu IMU mới: cộng Gz thô; đủ 250 mẫu → nếu nhiễu ≤ 0,3 °/s và nửa đầu/nửa sau lệch ≤ 0,1 °/s thì `gyro_z_offset` = trung bình; luôn gọi `Wall_SetHeading()` |
| `Wall_SetHeading()` | `yaw_angle = (ws_href + Robot_Heading() − ws_hperp) / yaw_scale`, `heading_target = ws_href`, `ws` = DONE |
| `Wall_Fail()` | `wall_gain` = 0, `heading_target = ws_href`, `ws` = FAIL |
| `Wall_Reset()`, `Wall_TurnTo(h)`, `Wall_StartMeas()` | Khởi tạo khi bắt đầu HOLD; đặt hướng đích quay chỉnh; bắt đầu đo |

### 2.7 Bài test và debug ([chính, chặn] — đã tách sang `hw_tests_motion.inc` từ 11/12/2026)

Từ commit `63c237b` (11/12/2026), phần triển khai các bài test chuyển động bên dưới đã tách từ `pid.c` sang [`Core/Src/hw_tests_motion.inc`](../Core/Src/hw_tests_motion.inc) (được `pid.c` `#include` ở cuối file trong `#if APP_TEST_MOTION`), các bài cũ (`PID_Test`, `Rectangle_Test`, `Smooth_Turn_Test`, `print_SpeedPID`) bọc `#if APP_OLD_TESTS` (`0`), và `motor_char.c` bọc `#if APP_TEST_MOTOR_CHAR`. Mọi bài test đều mượn vùng đệm dùng chung `hwt_buf` qua `HwTest_BufAcquire` (chi tiết quy trình chạy xem [hw-tests-guide.md](hw-tests-guide.md)):

| Hàm | Mô tả |
| :--- | :--- |
| `PID_Test(print_raw)` (`#if APP_OLD_TESTS`) | Chạy 0 → 200 → 300 → 150 → −150 → 0 mm/s (mỗi bước 0,4 s), ngắt ghi 1 mẫu / 2 ms, `CDC_WaitHost` rồi in báo cáo |
| `Rectangle_Test(len, width)` (`#if APP_OLD_TESTS`) | 4 cạnh `Move_Straight` + `Turn_Right(90)` |
| `Straight_Test(dist, v_first, v_step, runs)` | Đi thẳng tốc độ cao (30/11/2026): `runs` lần, trần `v_first + k × v_step` (tối đa `ST_MAX_RUNS` = 24). Ghi 16 byte / 6 ms vào bộ đệm 36 KB, tự lùi về vạch ở 400 mm/s (`STRAIGHT_TEST_RETURN`). Xong: còi `ST_DONE_BEEP_MS` (1500 ms), `CDC_WaitHost`, in khung `#CH_ALL` / `#CH_BEGIN,6` qua USB cho `tools/motor_char_report.py`, kèm bảng `ST_SUM`. `Straight_Test_Poll()` in lại khi máy tính gửi 1 ký tự |
| `Curve_Test(dir, cells, grip_runs, curve_runs)` | Đo độ bám + độ chính xác cua cong (30/11/2026), khung `#CH_BEGIN,7` và `#CH_BEGIN,8` cho `tools/motor_char_report.py`. Phần A (`grip_runs` mức): quay tại chỗ ±400 °/s rồi vòng tròn R 90 mm, so gia tốc kế với `v × gyro` (< 0,85 = trượt ngang). Phần B (`curve_runs` lần mỗi chiều): `CURVE_TEST_SIDE_CHECK = 0` trên sàn trống, `CURVE_TEST_SQ_DECIM = 20`, dùng `Back_Align` làm mốc trước/sau mỗi lần chạy `CURVE_TEST_SQ_LAPS` (1) vòng vuông `cells × 180 mm` bằng `Move_Straight_ChainTurn`; lọc các lần `|push_rot_deg| > ST_BAD_ROT_DEG` (2,5°) khi gợi ý `YAW_SCALE`. `Curve_Test_Poll()` in lại |
| `Back_Align_Test(runs)` | Thử lùi chạm tường (bài 9 của `tools/motor_char_report.py`): xen kẽ lần bình thường, lần giả lệch ±4° gyro, lần giả lệch +15 mm vị trí; báo chạm giả (`St_FalseContact`), thời gian ép, góc xoay theo encoder/gyro và `BACK_AXLE_TO_TAIL_MM` |
| `Gyro_Wall_Test(reps)` | Đo sai số MPU6500 chỉ với 1 tường (bài 10): đuôi áp tường, lùi chạm làm mốc, đứng yên 10 s (offset còn dư, nhiễu, trôi), rồi `reps` lần × tốc độ 180 / 360 / 540 °/s × trái / phải: ra 70 mm, quay tại chỗ đúng 360° theo gyro, về, lùi chạm tường → gyro sai bao nhiêu độ trên đúng 360° thật. Trái / phải ngược dấu → độ nhạy (`YAW_SCALE` = cũ / (1 − ε)), cùng dấu → trôi; so các tốc độ → độ tuyến tính |
| `Smooth_Turn_Test(dir, cells, v_max, print_log)` | Cua đứng riêng từ tâm ô, in báo cáo qua UART (vận tốc đầu / giữa cung, lệch hướng, chênh encoder – gyro, vị trí, mép tường bên), tùy chọn log CSV 4 ms |
| `Gyro_Spin_Calibrate(turns)` | Chờ 1 ký tự UART, quay trái đều 150 °/s (turns + 1) vòng + 180°, tìm đỉnh IR trước mỗi vòng, tính hệ số độ nhạy gyro và bề rộng vệt bánh hiệu dụng, áp dụng `yaw_scale` ngay nếu sai số ≤ 8 %, quay về hướng ban đầu |
| `Wall_Scan_4Cells_Test(speed_mms)` | Mới 03/12/2026: đặt đuôi áp tường sau, chạy thẳng 4 ô (`720 mm`, mặc định `WALL_SCAN_DEFAULT_MMS = 400 mm/s`), ghi log IR/quãng đường mỗi 2 ms (`WallScan_Log_ISR`) rồi in CSV qua USB để kiểm định cạnh cột & `PostEdge` |
| `Maze_FullExplore_Loop_Test(speed_mms)` | Mới 03/12/2026: bài test độc lập (tự bật `test_override_isr = 1`) dò 100 % ô tới được bằng gộp thẳng + `Curve90` nối tiếp + `PostEdge` (mặc định `400 mm/s`), xong kêu 2 bíp, quay đầu và lặp liên tục; nhận `'q'` qua USART thì dừng |
| `Max_Accel_Brake_Test()` | Mới 05/12/2026; từ 11/12/2026 pha 2 phanh theo `MP->decel_mms2` của hồ sơ và ramp lái theo `MP->diff_ramp_mms2`: tự bật `test_override_isr = 1`, chạy `4` ô (`720 mm`) ở `+PWM_MAX` (`+3000`) rồi phanh `2` ô (`360 mm`) ở `-PWM_MAX` (`-3000`), ngắt an toàn ở `1600 mm` (`MaxPerf_Step_ISR`), lưu RAM và xuất CSV qua USB để đo tốc độ tối đa và giới hạn độ bám phanh của lốp |
| `print_SpeedPID()` | In 1 dòng `PID,…` qua USB rồi `HAL_Delay(20)` |

Bài đo động cơ mới (đo đặc tính + PID, có CSV cho máy tính) nằm ở `motor_char.c`: xem
[motor-characterization.md](motor-characterization.md).

| Hàm (`motor_char.c`) | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `Motor_Char_Tick()` | [ngắt] | Gọi ngay sau `Motor_Speed_Tick`. Không đo thì thoát ngay. Đang đo: lấy số đếm `Motor_Speed_Tick` vừa đọc (`Motor_EncoderCounts`), kiểm an toàn (bị khóa, quá `CHAR_FLOOR_MAX_MM` **850 mm**, mắt trước gần hơn `CHAR_WALL_STOP_MM` (**70 mm**, `IR_F_MM`, 12/12/2026); bỏ qua khi thả trôi quay tay), chuyển đoạn chương trình, đặt duty (`Motor_SetPWM`), thả trôi, hoặc vận tốc (`Motor_SetSpeed`), ghi 1 mẫu 16 byte vào RAM |
| `Motor_Char_Sequence(tests)` | [chính, chặn] | Gọi 1 lần trước `while(1)` (`#if APP_TEST_MOTOR_CHAR`). Tự bật `test_override_isr = 1` và gọi `MPU6500_Setup()` nếu `imu_ready == 0`. `tests` = mặt nạ bài (`CHAR_RUN_*`). Mượn vùng đệm dùng chung qua `HwTest_BufAcquire(HWT_OWNER_MOTOR_CHAR, ...)`. Mỗi bài theo thứ tự 1 → 5: chờ `CHAR_PREP_MS` (5 s), trước bài 4 gọi **`Char_ApplySweepFF()`** nạp `Ks/Kf` không tải từ bài 2, trước bài 5 nạp hệ số đề xuất (`CHAR_AUTO_GAINS`), chờ xe hết bị khóa, đo mốc gia tốc kế, còi 0,3 s, chạy (`CHAR_STEP_FLOOR_MMS1/2` = **350/750 mm/s**, `CHAR_STEP_DIST_MM = 350 mm`), còi 0,3 s, phân tích ngầm. Xong: dừng động cơ, `CDC_WaitHost`, in toàn bộ CSV (`#CH_ALL` … `#CH_ALL_END`, gồm `#CH_PARAM,KSR_L/R`) qua `CDC_WriteWait` |
| `Motor_Char_Poll()` | [chính] | Gọi trong `while(1)`: `cdc_rx_count` đổi (máy tính gửi ký tự bất kỳ qua USB) thì in lại toàn bộ CSV |
| `Motor_Char_Running()` | cả hai | Bài đang chạy (1–5), 0 = không |

---

## 2b. hw_tests.c / hw_tests_motion.inc

Tách riêng từ 11/12/2026 (`63c237b`) để toàn bộ bài test dùng chung 1 vùng đệm tĩnh `hwt_buf[HWT_BUF_BYTES]` (0 byte khi `APP_TESTS = 0`), giữ `pid.c` gọn và giải phóng ~81 KB SRAM cho build `Maze_Run`:

| Hàm / Macro | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `HwTest_BufAcquire(owner, bytes)` | [chính] | Xóa 0 `bytes` byte đầu vùng đệm `hwt_buf` và ghi `owner` (`HwTestOwner`: `HWT_OWNER_ST`, `HWT_OWNER_WALLSCAN`, `HWT_OWNER_MAXPERF`, `HWT_OWNER_FULLEXPLORE`, `HWT_OWNER_OLD_PID`, `HWT_OWNER_OLD_CURVE`, `HWT_OWNER_MOTOR_CHAR`, `HWT_OWNER_GYRO_SPIN`, `HWT_OWNER_MPU_TEST`) làm chủ; trả `NULL` nếu `bytes > HWT_BUF_BYTES` |
| `HwTest_BufRelease(owner)` | [chính] | Thôi giữ quyền sở hữu vùng đệm về `HWT_OWNER_NONE` (chỉ khi đúng `owner`; không xóa dữ liệu) |
| `HwTest_BufOwner()` | cả hai | Trả `HwTestOwner` hiện đang giữ vùng đệm |
| `HwTest_BufPeek(owner)` | [chính] | Trả đầu vùng đệm `hwt_buf` nếu `owner` vẫn là chủ hiện tại, `NULL` nếu đã bị bài khác ghi đè (dùng cho `Motor_Char_Poll`, `Straight_Test_Poll`, `Curve_Test_Poll`) |
| `HWT_ASSERT_FITS(type, count)` | biên dịch | `_Static_assert` kiểm tra tại lúc biên dịch rằng `sizeof(type) * count <= HWT_BUF_BYTES` và `_Alignof(type) <= 4` |
| `IR_Settle_Test(d_max_us, step_us, reps)` | [chính, chặn] | Mới 12/12/2026 (`hw_tests.c`): đo thời gian ổn định mắt thu IR sau khi bật / tắt LED phát (`ADC_IR_EmittersOFF` / `On`): quét độ trễ đổi LED → lấy mẫu `0 … d_max_us` bước `step_us`, mỗi điểm `reps` lần (0 = mặc định 1000 / 10 / 32; từ 13/12/2026 đọc lượt quét vừa xong bằng `ADC_IR_LatestSet()` vì `adc_value[]` nay do `IR_Tick` ghi); chờ 1 ký tự UART, in CSV + tóm tắt qua USART1. Xe đứng yên, vật cản trước mắt không bão hòa. Kết quả dùng để quyết định bỏ phép trừ nền 2 nhịp (LED vẫn luôn bật) |
| `MPU6500_Test(temp_seconds)` | [chính, chặn] | Chuyển từ `mpu6500.c` sang `hw_tests.c` (`#if APP_TEST_GYRO_CAL`): mượn `hwt_buf` (`HWT_OWNER_MPU_TEST`), dùng `MPU6500_StatBegin/Count/End` đo nhiễu 3 điều kiện (tắt PWM, PWM 150, bánh quay 200 mm/s) và theo dõi bias theo nhiệt độ; in qua USB |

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
| `Gyro_Zero_ISR_Begin(tick)` / `Gyro_Zero_ISR_Step(tick)` | [ngắt] | Mới 30/11/2026: đo lại offset gyro Z không chặn thuần trong ngắt TIM9 (dùng `tick = g_robot.tick_2ms`, tích lũy `GYRO_REZERO_SAMPLES` = 250 mẫu khi 2 bánh < `STILL_SPEED_MMS`, kiểm tra std ≤ 0,3 và drift ≤ 0,1 °/s; trả `GYRO_ZERO_RUNNING` / `HAL_OK` / `HAL_BUSY` / `HAL_TIMEOUT` / `HAL_ERROR`). Dùng ở `ST_PREP_ZERO_GYRO` và `ST_ALIGN_BACK_ZERO` |
| `MPU6500_OffsetsTrusted()` | cả hai | Mới 30/11/2026: trả `gyro_offsets_ok` (1 nếu hiệu chỉnh bật nguồn đạt hoặc đã đặt xuống sàn thành công) |
| `MPU6500_ZeroGyroZ_Start()` / `MPU6500_ZeroGyroZ_Poll()` | [chính] | Bản luồng chính cho `APP_MAZE == 0` / `Back_Align_Poll` |
| `MPU6500_ZeroGyroZ()` | [chính, chặn] | `Start` + lặp `Poll` |
| `MPU6500_Wrap360(deg)` | cả hai | Quấn về [0, 360) chỉ để hiển thị |
| `print_mpu6500()` | [chính, chặn] | Chụp số trong vùng tắt ngắt, in 1 dòng CSV `MPU,t_ms,pitch,roll,yaw,gx,gy,gz,ax,ay,az,nhiet,dy,nghieng,vz,rung,nhac,lat,tt` qua UART (tiêu đề mỗi 50 dòng). Số liệu va chạm: `print_collision` |
| `MPU6500_StatBegin/Count/End`, `MPU6500_ErrorCount`, `MPU6500_GyroZCal` | [chính] (`#if APP_TEST_GYRO_CAL`) | Mới 11/12/2026 (`63c237b`): API thu thập thống kê nhiễu gyro/accel và đếm lỗi I2C cho `MPU6500_Test` (đã chuyển sang `hw_tests.c`) |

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
- `Collision_Update(a, lift_e1, lift_e2, dt, armed)` với `armed` = chưa bị khóa, đã có `lift_ref`, `motor_pid_enable`, **và `collision_detect_enable != 0`**; trả 1 → `Lift_Lock(IMU_STATE_CRASHED)` (mục 3b).
- Nghiêng: góc giữa a lọc (τ 0,2 s) và `lift_ref`. Độ rung `lift_acc_dev`: trung bình ||a| − trung bình 0,1 s|.
- vz: tích phân có rò (τ 0,3 s) của (a · `lift_ref` − `lift_ref_g`) × 9,81; |a_đứng| > 0,5 g → vz = 0 trong 0,1 s.
- Tốc độ lật = |ω·e1| + |ω·e2|; ω_đứng = ω·`lift_ref`.
- Cổng chặn tăng/hãm/cua mạnh (`LIFT_GATE_*`, mới 01/12/2026): tính gia tốc dọc `a_lng` và ngang `a_lat` từ `ref_speed_*`; khi `motor_pid_enable != 0` và `|a_lng|` hoặc `|a_lat| > LIFT_GATE_ACCEL_MMS2` (1500 mm/s²) thì đặt `lift_gate_t = LIFT_GATE_HOLD_S` (0,6 s). Khi `lift_gate_t > 0`, bỏ qua điều kiện nghiêng `lift_tilt_deg` và `lift_vz_ms`, chỉ xét tốc độ lật `tilting`.
- Chưa bị khóa: (`(lift_gate_t <= 0) && (nghiêng > 20° || |vz| > 0,12 m/s)` hoặc `(lật > 30 °/s && |ω_đứng| < 80 °/s)`) liên tục 0,2 s và **`lift_detect_enable != 0`** → `Lift_Lock(PICKED_UP)`.
- Đang bị khóa: cửa sổ "đặt xuống" (điều kiện yên ở [business-flows.md](business-flows.md) mục 7) đủ 1 s và qua kiểm tra
  nhiễu / trôi → offset mới, `gyro_offsets_ok` = 1, `lift_ref` mới, vz = 0, `yaw_angle` = 0, `robot_lifted` = 0,
  `imu_state` = NORMAL, LED PB15 bật (`if (!MOTION_HSM) Motion_OnPlaced()`). Khi `gyro_offsets_ok` = 0, mỗi mẫu bỏ điều kiện |gyro| < 2 °/s nhưng cuối cửa sổ xét thêm nhiễu X, Y < 0,3 °/s.

**`Lift_Lock(state)`** — nội bộ: `robot_lifted` = 1, `imu_state` = state, xóa bộ đếm, LED PB15 tắt (`LED_RUN_OFF`, từ 30/11/2026 **không** gọi `Motion_OnLifted()`).

---

## 3b. collision.c

Phát hiện va chạm chỉ bằng gia tốc kế (từ 25/10/2026, thay `Crash_Update` cũ trong mpu6500.c).

| Hàm | Ngữ cảnh | Việc làm |
| :--- | :--- | :--- |
| `Collision_Init()` | [chính] | Xóa trạng thái; `MPU6500_Setup` gọi trước khi bật đọc DMA |
| `Collision_Update(a_g, e1, e2, dt, armed)` | [ngắt] | Xử lý 1 mẫu (dưới đây). Trả 1 đúng 1 lần cho mỗi va chạm xác nhận |
| `Collision_Detected()` | cả hai | Đọc cờ `collision_detected` |
| `Collision_GetEvent(&ev)` | [chính] | Chép số liệu lần gần nhất (`t_ms`, `count`, `d_max_g`, `j_max_g`, `dv_ms`) trong vùng tắt ngắt; trả cờ |
| `Collision_Clear()` | [chính] | Tầng trên xử lý xong: xóa cờ (`ST_PAUSE_SAVE` trong `robot_hsm.c` gọi) |
| `print_collision()` | [chính, chặn] | 1 dòng CSV `VC,t_ms,d_g,j_g,dv_ms,d_max,j_max,dv_max,so_lan,co`; giá trị max tính từ dòng trước |
| `Collision_LogReady()`, `Collision_LogPrint()` | [chính, chặn] | Chỉ biên dịch đầy đủ (bộ đệm `cl_log` 1,2 KB) khi `APP_MAZE_LOG = 1` (khi `= 0` thành stub trả `0` / rỗng). Khi bật: ghi xong 1 đoạn dạng sóng (kích lần đầu D ≥ 0,3 g lúc armed) thì in 150 mẫu (2 ms/mẫu, mẫu 0 = lúc kích) rồi cho ghi đoạn mới |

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
| `ADC_IR_Start()` | [chính] | `HAL_ADC_Start_DMA(adc_dma, ADC_IR_OVS_N × 4)` (40 nửa từ = 10 lượt quét, 13/12/2026) **trước**, rồi `HAL_TIM_Base_Start(&htim4)` + `HAL_TIM_PWM_Start(CH4)` |
| `ADC_IR_LatestSet(out[4])` | cả hai | Mới 13/12/2026: chép lượt quét 4 kênh **hoàn tất gần nhất** trong `adc_dma[]` (theo `__HAL_DMA_GET_COUNTER`), không trung bình. Cho `IR_Settle_Test` (đọc ngay sau 1 lần kích, ngắt đang tắt) |
| `ADC_IR_EmittersOn()` / `ADC_IR_EmittersOFF()` | [chính] | PA8, PA9, PA10 = 1 / = 0 (`OFF` mới 12/12/2026, chỉ cho `IR_Settle_Test`; khi chạy LED luôn bật) |
| `IR_SideMM(ir, mm, n, raw)` / `IR_SideIRAt(...)` / `IR_FrontMM(...)` / `IR_FrontIRAt(...)` (nội bộ) | cả hai | Nội suy ngược bảng đo IR ↔ mm. Bên: xa hơn bảng `mm[0]·√(ir[0]/raw)` kẹp `IR_SIDE_FAR_MM` 250, gần hơn 10 mm trả `IR_SIDE_NEAR_MM` 10. Trước: xa hơn bảng `mm[0]·(ir[0]/v)^(1/1,38)` kẹp `IR_FRONT_FAR_MM` 400, gần hơn trả `IR_FRONT_NEAR_MM` 10 |
| `IR_FL_ToRef(raw)` | cả hai | Kẹp raw ≤ `IR_FL_SAT` (**3850**), đổi ra mm theo bảng `ir_front_fl` rồi ra IR theo bảng `ir_front_fr` (03/12/2026, IRFL → thang IRFR) |
| `IR_L_ToRef(raw)` | cả hai | IRL → mm theo bảng trái → IRR theo bảng phải (thang IRR, chỉ để in `Lq`) |
| `IR_L_RawToMM(raw)` / `IR_R_RawToMM(raw)` | cả hai | Đổi số ADC IRL / IRR sang mm mép thân – tường theo bảng riêng mỗi mắt (nhập lại 12/12/2026: trái 19 điểm 10–100 mm, phải 23 điểm 10–120 mm) |
| `IR_L_MM()` / `IR_R_MM()` | cả hai | `IR_L_RawToMM((uint16_t)ir_filt[1])` / `IR_R_RawToMM((uint16_t)ir_filt[2])` (đã qua IIR) |
| `IR_L_MedRaw()` / `IR_R_MedRaw()` / `IR_L_MedMM()` / `IR_R_MedMM()` | cả hai | Mới 12/12/2026: số đọc chưa qua IIR và mm tương ứng — cho `SideWallHold`, `HW_*WallMed`. 13/12/2026: trả `adc_value[1]` / `[2]` (trung bình khối 2 ms) thay cho trung vị 3 mẫu; tên giữ nguyên |
| `IR_FL_RawToMM(raw)` / `IR_FR_RawToMM(raw)` / `IR_FL_MM()` / `IR_FR_MM()` | cả hai | Mắt trước → mm mũi xe – tường theo bảng riêng mỗi mắt 27 điểm 10–140 mm (03/12/2026); từ 12/12/2026 là đầu vào của mọi mốc mắt trước (`front_mm = min`) |
| `IR_F_RawToMM(v)` / `IR_F_MM()` | cả hai | `IR_F_RawToMM`: giá trị thang IRFR → mm theo bảng FR (`HW_FrontMM` dùng với trung bình 2 mắt); `IR_F_MM()` = min(`IR_FL_MM`, `IR_FR_MM`) |
| `IR_Tick()` | [ngắt] | 13/12/2026: mỗi kênh lấy 10 mẫu của `adc_dma[]`, bỏ lớn nhất + nhỏ nhất, trung bình → `adc_value[c]`; rồi `ir_filt += 0,6 × (adc_value − ir_filt)` (lần đầu gán thẳng). Trước: trung vị 3 mẫu + hệ số 0,3 |
| `IR_FL_Filt()`, `IR_L_Filt()` | cả hai | `IR_FL_ToRef` / `IR_L_ToRef` của giá trị đã lọc (tính lại mỗi lần gọi) |
| `IR_FR_Filt()`, `IR_R_Filt()` | cả hai | Giá trị đã lọc |
| `print_LED()` | [chính, chặn] | In `IRFL:… \| IRL:… \| IRR:… \| IRFR:… \| FLq:…[ BH] \| Lq:… \| r:… \| dL:… dR:… \| dF:…` qua UART (`FLq`, `Lq`, `dL`, `dR`, `dF` cập nhật từ số đo 01/12/2026; `r` từ giá trị đã lọc), rồi `HAL_Delay(20)` |

---

## 5. solving_maze.c

### 5.1 Lớp thuật toán (nội bộ, không gọi phần cứng)

| Hàm | Mô tả |
| :--- | :--- |
| `Map_SetEdge(x, y, d, wall, force)` | `force` hoặc cạnh chưa biết → bật bit đã biết, bật / tắt bit tường; làm giống hệt cho ô kề (hướng ngược) nếu còn trong mê cung. 13/12/2026: cạnh biên ngoài mê cung và tường Đông ô xuất phát (`MAZE_START_EAST_WALL`) luôn ghi là tường, kể cả khi `force` (cảm biến không xóa được, tránh lưu Flash bản đồ bị `Map_Consistent` từ chối) |
| `Map_CanPass(x, y, d, optimistic)` | Ô kề trong mê cung và (cạnh đã biết mở, hoặc chưa biết mà `optimistic`) |
| `Map_Init()` | Xóa bản đồ và khoảng cách; biên ngoài là tường đã biết; ô (0,0) tường Đông |
| `Flood_Fill(ph, optimistic)` / `Plan_EnsureDist(ph, opt)` | Cập nhật 04/12/2026 (`MAZE_WEIGHTED_PATH = 1`): **Dijkstra 3D** trên `1024` trạng thái `(x, y, hướng)` với min-heap tĩnh (`Heap_PushOrDecrease`, `Heap_Pop`, `State_Id`), lưu `w_cost`, `w_best_dir`, `w_run_len`, `w_end_dir` dùng bảng chi phí đoạn thẳng lõm `straight_cost_tab[16]` + phạt cua (`MAZE_W_TURN_NORM = 26`, `MAZE_W_TURN_WIDE = 16`, `MAZE_W_UTURN = 80`), có cache theo `(plan_dirty, plan_ph, plan_opt)` (`Map_SetEdge`/`Maze_ImportMap` đặt `plan_dirty = true`). Khi `MAZE_WEIGHTED_PATH = 0`: giữ BFS 2D cũ |
| `Plan_BestDir(x, y, h, optimistic)` | Khi `MAZE_WEIGHTED_PATH = 1`: trả trực tiếp `w_best_dir[x][y][h]`; nhánh BFS cũ chọn hướng có `maze_dist` nhỏ nhất. Không có → `DIR_NONE` |
| `Plan_StraightCells(x, y, h, ph, opt)` | Khi `MAZE_WEIGHTED_PATH = 1`: trả `w_run_len[x][y][h]` nếu không phải đích và `w_best_dir == h` (ngược lại 0); nhánh BFS cũ đếm tối đa 15 ô |
| `Plan_PathLength(optimistic)` | `Flood_Fill(SEARCH_GOAL, optimistic)` rồi trả `w_cost[0][0][DIR_N]` (hoặc `maze_dist[0][0]` khi BFS) |
| `Plan_CornerTurnDir(x, y, h, ph, opt)` | Ô không phải đích và hướng tốt nhất (nhìn hướng h) là trái / phải → trả hướng đó; không thì `DIR_NONE` |
| `Cell_Undecided(x, y, h)` | Tường phía trước (hướng h) của ô chưa biết |
| `Phase_Advance()` | `SEARCH_GOAL` → `SEARCH_START`; `SEARCH_START` → `rounds++`, `DONE` nếu có đường đã biết và (đã biết = lạc quan hoặc đủ 3 vòng), không thì `SEARCH_GOAL`; `SPEED_RUN` / `RETURN` → `DONE` |
| `Phase_Optimistic(ph)`, `Phase_Speed(ph)`, `Phase_ReadOnlyMap(ph)` | Khám phá → lạc quan; tốc độ `800` / `2000` / `800 mm/s`; `Phase_ReadOnlyMap(ph)` (mới 04/12/2026) trả `true` cho `SPEED_RUN` và `RETURN` (khóa chỉ-đọc bản đồ ở MODE 2) |

### 5.2 Lớp phần cứng `HW_*` (nội bộ, gửi lệnh HSM từ 30/11/2026)

| Hàm | Gọi tới / Hành vi |
| :--- | :--- |
| `HW_FrontMM()` | `IR_F_RawToMM((IR_FL_Filt + IR_FR_Filt) / 2)` — mm mũi xe – tường (12/12/2026, thay `HW_FrontIR`) |
| `HW_LeftMM()`, `HW_RightMM()` | Mới 01/12/2026: `IR_L_MM()`, `IR_R_MM()` (mm mép thân – tường) |
| `HW_LeftWall()`, `HW_RightWall()` | `IR_L_MM() ≤ MAZE_SIDE_WALL_MM`, `IR_R_MM() ≤ MAZE_SIDE_WALL_MM` (`= SIDE_WALL_DETECT_MM` 80 mm) — dùng ở `Decide` |
| `HW_LeftWallMed()`, `HW_RightWallMed()` | Mới 12/12/2026: như trên nhưng theo số đọc chưa qua IIR `IR_*_MedMM()` (trung bình khối 2 ms từ 13/12/2026) — dự phòng của `Straight_SenseCell` khi cửa sổ chưa đủ dữ liệu |
| `HW_SideWallHold(k, *l, *r)` / `HW_LateralMM(*lat)` | Mới 12/12/2026: `Motion_GetSideWallConfirmed`, `Motion_GetLateralMM` |
| `HW_CurveD()` / `HW_WideD()` | `Curve_NormalD()` (81,8 mm, điểm hãm từ 12/12/2026) / `Curve_WideD()` |
| `HW_Straight(dist, speed, slow_mm, slow_v, start_off_mm)` | Điền `MotionGoal_t` (cả `start_off_mm`, 11/12/2026), gọi `Robot_SubmitMotionCmd(CMD_REQ_STRAIGHT, &g)` (bắt đầu ở `DECIDE` hoặc cập nhật lúc đang `CRUISE`) |
| `HW_ChainCurve(dir, corner_mm, exit_mm, wide, emg, force)` | Điền `MotionGoal_t` (đổi dấu `turn_dir = (dir > 0) ? -1 : 1`, cờ `emg_arc` / `force_arc` từ 12/12/2026), đặt `g_robot.chain_status = CHAIN_PENDING`, gửi `CMD_REQ_CURVE` |
| `HW_Pivot(deg)` | Điền `target_angle_deg = deg`, gửi `CMD_REQ_PIVOT_180` (`\|deg\| > 135`) hoặc `CMD_REQ_PIVOT_90` |
| `HW_Traveled()`, `HW_CurveExits()` | `Move_Straight_Traveled()`, `Motion_CurveExits()` |
| `HW_TurnSpeed(vmax)` | `min(Smooth_Turn_Speed(), vmax)` = tốc độ vào cua theo hồ sơ đang chọn (`339` ở `MPROF_SEARCH` với L 140) |
| `HW_Print(s)` | Chỉ in `UART_Print(s)` khi bật `FEAT_UART_TELEMETRY` |

### 5.3 Hook điều phối cho HSM (nội bộ + công khai, [chính])

Từ 30/11/2026 (`#if APP_MAZE`), `solving_maze.c` không còn giữ `Maze_Step()` riêng mà cung cấp hook cho `robot_hsm.c`:

**`Maze_OnEnterDecide(last_motion_result)`** — gọi mỗi lần HSM vào `ST_RUN_DECIDE`
0. Đầu hàm: gọi `Motion_SetProfile((maze_phase == MAZE_PHASE_SPEED_RUN) ? MPROF_RUN : MPROF_SEARCH)`. Nếu `last_motion_result == MRES_RECOVER` và `Phase_ReadOnlyMap(maze_phase)` (MODE 2, 04/12/2026): **chặn phục hồi**, dừng ngay với `ERR_MOTION_ABORT`.
1. Chốt hành động `act` vừa thực hiện (`ACT_STRAIGHT` → `Straight_Done(res)`; `ACT_PIVOT` → cập nhật `rob_h = pv_new_h` và nếu `pv_uturn && Map_HasWall(rob_x, rob_y, Dir_Back(rob_h))` khi `MAZE_BACK_ALIGN_ON_UTURN = 1` thì đặt `ACT_ALIGN_BACK`, `maze_report = MAZE_STATE_BACK_ALIGN`, gửi `CMD_REQ_ALIGN_BACK` rồi thoát; `ACT_ALIGN_FRONT` → gọi `Pivot_Start(al_deg, al_new_h)` rồi thoát).
2. Nếu `pending_uturn` (từ `Maze_StartReturn()`) → `Pivot_Start(Uturn_Deg(), Dir_Back(rob_h))`, thoát.
3. Gọi `Decide()`: (1a) `save_pending` (vừa đi xuyên ô đích khi dò map) → `CMD_REQ_CHECKPOINT`; nếu không phải `Phase_ReadOnlyMap` thì đọc tường trước (`HW_FrontMM() < MAZE_FRONT_NEAR_MM` 85 mm từ 13/12/2026, ghi đè) và trái/phải (`<= 80 mm`, chỉ khi `at_back_wall`, nếu chưa biết); (1b) `at_back_wall` mà bước kế không phải đi thẳng (`BackWall_CanGoStraight`) → `ACT_BACK_TO_CENTER` tiến 54 mm; `MRES_RECOVER` hoặc không còn đường ở MODE 1 / 3 → `Map_ForgetRecent` (xóa `MAZE_RECOVER_CELLS` = 2 ô); tới đích giai đoạn → `Phase_Advance()` (vừa xong `SEARCH_GOAL` → `CMD_REQ_CHECKPOINT`); giai đoạn `DONE` → về Bắc hoặc `CMD_REQ_GOAL_BEEP` (MODE 2) / `CMD_REQ_FINISH`; ngược lại `Plan_EnsureDist` + `Plan_BestDir` (`DIR_NONE` → `Robot_RequestError(ERR_NO_PATH)`, thẳng → `Straight_Start`, rẽ/quay đầu → `Turn_Toward`).

**`Maze_SenseWalls_OnStraight()`** — gọi mỗi vòng lặp khi HSM ở `ST_STRAIGHT_*` / `ST_CURVE_*`
1. Nếu `st_curving`: `HW_CurveExits()` đổi → `Straight_FromCorner(true)`; `g_robot.chain_status == CHAIN_REFUSED` → hủy cờ `st_curving`, `st_cells = ch_k`; `CHAIN_ACCEPTED` → cộng `turns90` và chờ ra cung.
2. Ngược lại đọc `traveled = HW_Traveled()`, lặp khi `st_sensed < st_cells` và `traveled >= (st_sensed + 1) × 180 − MAZE_SENSE_BEFORE_MM` (**115 mm** từ 13/12/2026): `st_sensed++`; nếu không phải `Phase_ReadOnlyMap` thì gọi `Straight_SenseCell`, sau đó luôn gọi `Straight_Replan`.

| Hàm | Mô tả |
| :--- | :--- |
| `Straight_Start(n)` / `Straight_Send()` | Gốc đoạn = ô hiện tại, `st_cells = n`, `st_speed = Phase_Speed(maze_phase)`, `Straight_SetSlow(0, n)`, `Straight_Send` trừ `MAZE_STOP_SHORT_MM` (**10 mm**, 01/12/2026) nếu `st_cells > 0` và ô đích có tường trước đã biết rồi gọi `HW_Straight(...)` |
| `Straight_SenseCell(k)` | Ô thứ k của đoạn (bỏ qua ở MODE 2): ghi trái, phải theo `HW_SideWallHold(k)` (cửa sổ đã chốt; chưa đủ dữ liệu thì `HW_Left/RightWallMed`) và trước (`HW_FrontMM() < MAZE_FRONT_FAR_MM` **200 mm**), đều không đè |
| `Explore_PassGoal(x, y)` | Mới 12/12/2026 (`MAZE_EXPLORE_NO_STOP_TURN` = 1): dò map tới ô đích không dừng — `Straight_Replan` đổi giai đoạn ngay (`Phase_Advance`), đặt `save_pending` để lưu Flash ở lần dừng kế tiếp |
| `Mode_CanRecover()` | Mới 12/12/2026: MODE 1 hoặc MODE 3 (dò map) được gỡ lỗi kiểu xóa ô + dò tiếp |
| `BackWall_CanGoStraight()` | Mới 11/12/2026: đang áp tường sau — bước kế của `Decide` có phải đi thẳng không (cùng điều kiện, cùng thứ tự) |
| `Straight_Replan(k)` | `Plan_EnsureDist` (Dijkstra 3D có cache); ô k là đích → `want = k`; thẳng → `k + Plan_StraightCells`; trái/phải → `Straight_ChainTurn(k, d)`; khác → `k`. Đặt `st_cells = want`, `Straight_SetSlow(k, want)`, `Straight_Send()` |
| `Straight_SetSlow(k, want)` | Đặt điểm hãm tại đầu cung ô góc `j × 180 − HW_CurveD()` (81,8 mm, từ 12/12/2026; quy tắc ở [business-flows.md](business-flows.md) mục 5.3) |
| `Straight_ChainTurn(k, d)` | `m = Plan_StraightCells` từ ô góc theo hướng d; đọc `HW_CurveExits()` **trước**; `m ≥ 1` → đặt `st_curving = true`, gửi `HW_ChainCurve(dir, k × 180, m × 180, wide, emg, force)` (`emg` khi k = 1 ngay sau cua nối, `force` khi dò map `MAZE_EXPLORE_FORCE_CURVE`) |
| `Straight_FromCorner(send)` | Cộng `ch_k` ô vào thống kê, mở cạnh phía rẽ của ô góc, gốc đoạn mới = ô góc hướng `ch_h`, `st_cells = ch_cells`; khi `send = true` gọi `Flood_Fill`, `Straight_SetSlow(0, st_cells)`, `Straight_Send()` |
| `Straight_SetPosition(traveled)` / `Curve_SetPosition(traveled)` | Làm tròn quãng đã đi tới tâm ô gần nhất (hoặc ô góc khi qua góc cua), cộng thống kê ô |
| `Straight_Done(res)` | Nếu `st_curving` (dừng giữa cua) gọi `Curve_SetPosition`, nếu `MRES_CURVE_BLOCKED` ghi tường phía rẽ không đè; ngược lại gọi `Straight_SetPosition`; nếu `MRES_FRONT_WALL` ghi tường trước (đè) và tăng `wall_stops` |
| `Turn_Toward(d)` / `Uturn_Deg()` / `Pivot_Start(deg, new_h)` | Chọn hướng quay: quay đầu dùng `Uturn_Deg()` (`MAZE_UTURN_PICK_SIDE = 1`: từ 12/12/2026 ưu tiên `HW_LateralMM` khi \|lệch\| ≥ `MAZE_UTURN_LAT_MIN_MM` 1 mm — lệch trái → −180°, lệch phải → +180°; không có thì `HW_LeftMM() >= HW_RightMM()` → +180°, ngược lại −180°); khi dò map mà phải quay 90° tại chỗ thì in `QUAY 90 DU PHONG` (`pivot90_fallback`); khối căn tường trước (`MAZE_ALIGN_ON_FRONT_WALL`) hiện = **0** (đã tắt từ 01/12/2026); gửi `HW_Pivot(deg)` |

### 5.4 API (công khai, [chính], `#if APP_MAZE`)

| Hàm | Mô tả |
| :--- | :--- |
| `Maze_Init()` | `Map_Init`, xe (0,0) Bắc, `SEARCH_GOAL`, xóa thống kê và cờ |
| `Maze_StartContinue(x, y, h)` | Giữ bản đồ; đặt ô / hướng (ngoài phạm vi → 0); ô đích → `SEARCH_START`, không → `SEARCH_GOAL`; xóa thống kê |
| `Maze_StartSpeedRun()` | `Maze_HasPath()` sai → false. Đúng → xe (0,0) Bắc, `SPEED_RUN`, `run_cells` = 0, gọi `Flood_Fill` (dự phòng 4 hướng) rồi `RunQueue_Build()` biên dịch hàng đợi chạy chéo `run_queue[128]` (`Edge_Dijkstra_Plan` khi `MAZE_EDGE_DIJKSTRA = 1`, dự phòng `Path_CompileDiagonal`), trả true |
| `Maze_GetRunQueueLen()` / `Maze_GetRunSeg(idx)` | Mới 09/12/2026: trả số phần tử `rq_len` và con trỏ `const RunSeg_t *` cho `Arbiter_DispatchQueueSeg()` trong `robot_hsm.c` |
| `Edge_Dijkstra_Plan()` / `Path_CompileDiagonal()` / `RunQueue_FinalizeSpeeds()` (nội bộ) | Mới 09/12/2026: tìm tuyến tối ưu thời gian vật lý trên `3072` trạng thái cạnh có hướng (`Ed_Step`, `Ed_BuildCostTable`) hoặc biên dịch trượt cửa sổ từ đường 4 hướng, gộp `pre_mm`/`post_mm` vào `run_queue[128]` (`RunQueue_EmitFromActs`) và duyệt ngược vận tốc thoát từng đoạn. 13/12/2026: mọi cung còn đoạn phía sau đều bị kẹp `v_max <= v_req` (tốc độ đoạn sau còn cho phép), không chỉ khi đoạn sau là cung: sửa cặp DS135 → đệm 1,31 mm → SS180 (ra 610, SS180 chỉ vào 450) và SS90 → SD135 (630 vào 610) |
| `RunQueue_FrontRef(ct, sp, x, y, d, straight_mm)` (nội bộ) | Mới 13/12/2026: mốc FrontFix cho đoạn thẳng vuông góc ngay trước cung: chỉ SS90 / SS180 / SD135, đoạn `>= FRONT_FIX_MIN_STRAIGHT_MM` (40 mm) và tường trước ô bắt đầu cung đã biết là CÓ → `FRONT_FIX_EDGE_MM − pre_mm` (ghi vào `RunSeg_t.front_ref_mm`, `uint8_t`); khác → 0. Đoạn chéo luôn 0 |
| `Maze_StartReturn()` | Đặt `RETURN`, `pending_uturn = true` (sẽ quay 180° ở lần `Maze_OnEnterDecide` kế tiếp) |
| `Maze_OnPauseRecordPose(interrupted)` | Chốt vị trí theo trạng thái HSM bị ngắt (`GRP_RUN_STRAIGHT`/`GRP_RUN_CURVE` → `Curve_SetPosition`/`Straight_FromCorner`/`Straight_SetPosition`; khác → giữ ô + hướng), đặt `maze_report = MAZE_STATE_PAUSED` |
| `Maze_OnResume()` | Xóa `act`, `st_curving`, đặt `maze_report = MAZE_STATE_DECIDE_PATH` |
| `Maze_ExportMap(out)` / `Maze_ImportMap(in)` | Xuất `maze_map[x][y]` (13/12/2026: luôn bật bit đã biết + tường cho cạnh biên ngoài trước khi ghi Flash) hoặc nạp + kiểm tra `Map_Consistent` |
| `Maze_HasPath()` / `Maze_IsExplored()` | Kiểm tra có đường qua cạnh đã biết / đường đã biết = đường lạc quan |
| `Maze_GetPose`, `Maze_GetState`, `Maze_GetPhase`, `Maze_GetStats` | Đọc ô / hướng, `maze_report` (`0..11`), `maze_phase`, thống kê `MazeStats` |
| `Maze_SendMap()` / `Maze_PrintMap()` | [chặn] In khối `#MAZE_BEGIN … #MAZE_END` (không stdio) hoặc bản đồ ASCII qua UART khi xe đứng yên |

---

## 6. mode_manager.c

Dịch vụ hỗ trợ HSM (`#if APP_MAZE`): từ 30/11/2026, máy trạng thái (`ModeManager_Update`) và `Check_Robot_Picked_Up` đã chuyển vào `robot_hsm.c`. `mode_manager.c` chỉ còn các hàm dịch vụ `MM_*`:

| Hàm | Ngữ cảnh | Mô tả |
| :--- | :--- | :--- |
| `MM_Print(s)` | [chính, chặn] | In UART nếu bật `FEAT_UART_TELEMETRY` |
| `MM_Buzzer_Update()` / `MM_Buzzer_Busy()` | [chính] | Cập nhật còi PB8 không chặn theo mẫu (`Buzzer_PlayAfter`); im ngay nếu tắt `FEAT_BUZZER` |
| `MM_Beep_Press()` / `_Confirm()` / `_Goal()` / `_Error()` | [chính] | Phát 1 bíp 250 ms (chèn khoảng lặng đủ `UI_BEEP_GAP_MS` 300 ms), bíp dài 1000 ms (MODE 3), 2 bíp đích, 3 bíp lỗi |
| `MM_Mode_Validate(n)` | [chính, chặn] | Kiểm tra `imu_ready`, `motor_hw_ok`, đọc `Flash_LoadMap` (MODE 1 / 2) và `Maze_ImportMap` / `Maze_HasPath`. Trả `NULL` = hợp lệ, hoặc chuỗi lý do lỗi |
| `MM_Mode_Start(mode)` | [chính, chặn] | Gọi `Maze_StartContinue` (MODE 1), `Maze_StartSpeedRun` (MODE 2), hoặc `Maze_Init` + `MM_Save_Map(FLASH_SAVE_NEW)` (MODE 3) |
| `MM_Save_Map(reason)` | [chính, chặn] | Nếu bật `FEAT_FLASH_AUTOSAVE`: gom `Maze_ExportMap`, vị trí, giai đoạn, cờ `HAS_PATH`/`EXPLORED`, gọi `Flash_SaveMap`, in `"LUU FLASH ..."` |
| `MM_PrintBootInfo()` | [chính, chặn] | In lỗi `motor_hw_ok == 0`, `imu_ready == 0`, `robot_lifted != 0`, và kết quả kiểm tra Flash khi khởi động |
| `MM_DirName(d)` / `MM_ModeName(mode)` | [chính] | Tên hướng (`Bac`/`Dong`/`Nam`/`Tay`) và mô tả mode |
| `MM_UI_Debounce_ISR(tick, *evt)` | [ngắt] TIM9 | Đọc `adc_value[1]` thô: `< 2700` (`UI_IR_RELEASE_RAW`) → `EVT_UI_IR_RELEASED` & arm lại; `> 3300` (`UI_IR_PRESS_RAW`) liên tục 30 ms (`UI_DEBOUNCE_MS`) → `EVT_UI_IR_PRESSED` |
| `MM_HandOnLeftEye()` | cả hai | Trả `1` nếu `adc_value[1] >= UI_IR_RELEASE_RAW` (**2700**) |
| `MM_EncSlip_ISR(active)` | [ngắt] TIM9 | Kiểm tra mất tải (`PICKUP_ENC_ENABLE = 1`): từ 08/12/2026 chỉ xét bánh vượt tốc (`meas − ref > 120 mm/s` liên tục 30 ms) khi vận tốc đặt **không giảm** (`ref >= prev_ref − 1` tiến / `<= prev_ref + 1` lùi) và PWM đang đẩy cùng chiều — triệt tiêu báo nhầm khi phanh `4500 mm/s²` ở MODE 2 |
| `MM_Still_Restart_ISR()` / `MM_Still_Holding_ISR()` | [ngắt] TIM9 | Chụp mốc 4 kênh IR lọc + quãng 2 bánh; trả `1` khi bánh ≤ 1 mm, rung ≤ 4 mg, `\|yaw_rate_dps\|` ≤ 2 °/s, 4 IR không đổi quá max(25, 8 %) |

---

## 7. flash_storage.c

| Hàm | Mô tả |
| :--- | :--- |
| `Slot_Addr(i)`, `Word_At(addr)`, `Slot_Blank(i)` (nội bộ) | Địa chỉ ô = 0x08060000 + i × 296 (v4); đọc 1 word; ô trống khi cả 74 word = 0xFFFFFFFF |
| `Crc32(p, n)` (nội bộ) | CRC-32 đa thức đảo 0xEDB88320, khởi tạo 0xFFFFFFFF, đảo bit kết quả, tính từng bit (không bảng) |
| `Rec_Valid(r)` (nội bộ) | Đúng magic, version 4 (`FLASH_MAP_VERSION`), `record_size` 296, CRC 292 byte đầu |
| `Rec_ValidOld(p, ver, bytes)` / `Load_Old(out, ver, bytes, clear_flags)` (nội bộ) | Mới 12/12/2026 (thay `Rec_ValidV1` / `Load_V1`): kiểm và nạp bản ghi cũ version `ver` dài `bytes` (v2 288 B, v1 280 B; v3 bỏ qua), xóa các cờ chưa có ở bản cũ |
| `Scan(*latest, *seq, *next_free)` (nội bộ) | Đi tới ô đầu tiên có word đầu = 0xFFFFFFFF (`next_free`, = 442 nếu đầy); dò ngược tìm ô hợp lệ gần nhất (`latest`, `seq`) |
| `Flash_LoadMap(out)` | `Scan`; có ô v4 hợp lệ → chép 296 byte, `FLASH_OK`; không có → thử `Load_Old` v2 rồi v1 (v1 thêm cờ `FLASH_MAP_LEDCAL`); không có gì → `FLASH_EMPTY`. Các trường v4 `led_open_*`, `front_ctr_*` luôn 0 (FCAL đã bỏ 12/12/2026) |
| `Flash_SaveMap(rec)` | `Scan`; điền magic, version 4, size 296, `sequence = seq + 1`, CRC; bỏ qua ô còn rác; Unlock; đầy / gặp bản cũ / `FLASH_ERASE_EVERY_SAVE` → xóa sector, ô 0; ghi 74 word; Lock; xả cache dữ liệu; so sánh lại → `FLASH_OK` / `FLASH_ERR_ERASE` / `FLASH_ERR_PROGRAM` / `FLASH_ERR_VERIFY` |
| `Flash_EraseMap()` | Unlock, xóa sector 7, Lock, xả cache |
| `Flash_ResultName(r)` | "OK", "TRONG", "LOI XOA", "LOI GHI", "LOI DOC LAI" |

Chi tiết: [storage-flash.md](storage-flash.md).

---

## 8. maze/maze_viewer.py

| Thành phần | Mô tả |
| :--- | :--- |
| `parse_dump(lines)` | Lấy khối `#MAZE_BEGIN … #MAZE_END` hoàn chỉnh cuối cùng; đọc `#STATE` (`STATE_NAMES` `0..11`, gồm `11 = BACK_ALIGN`), `#ROBOT`, `#STATS`, 16 dòng `#ROW` (mỗi dòng phải đúng 32 ký tự hex); `checksum_ok` = đủ 16 dòng và tổng byte mod 65536 bằng số ở `#MAZE_END`. Lỗi định dạng → None |
| `parse_ascii(lines)`, `parse_any(lines, source)` | Đọc bản đồ ASCII của `Maze_PrintMap` / file mê cung mẫu; chọn bộ đọc phù hợp |
| `SerialWorker` | Luồng riêng giữ cổng COM. `run()` nhận lệnh từ `cmd_q` (`connect`, `disconnect`, `request`, `auto`, `quit`), tự mở lại sau 3 s nếu bật tự nối. `_io()` gửi `M` mỗi 3 s khi chưa có bản đồ, đọc dòng, bắt khối `#TRACE_BEGIN … #TRACE_END` (gọi `save_trace()` + in `xe> ...`, mới 01/12/2026) và `#MAZE_BEGIN … #MAZE_END`, kiểm tra, đẩy sự kiện `state` / `log` / `map` vào `evt_q` |
| `save_log(lines)` | Lưu khối bản đồ vào `maze/logs/maze_YYYYMMDD_HHMMSS.txt`, bỏ qua nếu trùng khối vừa lưu |
| `save_trace(lines)` | Mới 01/12/2026: lưu khối ghi vết cờ `#TRACE_BEGIN … #TRACE_END` vào `maze/logs/trace_YYYYMMDD_HHMMSS.txt` |
| `Viewer`, `App` | Vẽ bản đồ Tkinter (tường đã biết, cạnh chưa biết, ô chưa tới, xuất phát, đích, xe, đường BFS), các nút điều khiển, đọc `evt_q` mỗi 50 ms |
| `main()` | Tham số: `--port`, `--baud` (mặc định 9600), `--no-connect`, `--file`, `--mazefile`, `--list`, `--ps`, `--close-after`. Không tham số → tự kết nối `COM8` |
