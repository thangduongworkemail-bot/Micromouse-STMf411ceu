# Kiến trúc hệ thống

Tài liệu mô tả cấu trúc tĩnh của firmware: các miền thực thi, module và trách nhiệm, quan hệ gọi hàm, tài nguyên phần
cứng và dữ liệu dùng chung. Luồng dữ liệu chi tiết ở [data-flow.md](data-flow.md), máy trạng thái ở
[business-flows.md](business-flows.md).

## 1. Hai miền thực thi

Firmware không dùng RTOS. Có hai miền chạy song song, trao đổi qua biến dùng chung trong RAM (khi biên dịch bản giải mê cung đầy đủ `APP_MAZE = 1` trong [app_config.h](../Core/Inc/app_config.h), toàn bộ luồng điều hành nằm dưới một máy trạng thái phân cấp duy nhất — Single-Arbiter HSM trong [robot_hsm.c](../Core/Src/robot_hsm.c); bản mã nguồn hiện tại đang đặt `APP_MAZE = 0` để chạy `Max_Accel_Brake_Test()` trong `main.c`):

| Miền | Điểm vào | Chu kỳ | Việc làm |
| :--- | :--- | :--- | :--- |
| Ngắt điều khiển | `HAL_TIM_PeriodElapsedCallback` (TIM9, [main.c](../Core/Src/main.c)) | 2 ms (TIM9: PSC 1, ARR 60000 → 2,00003 ms) | Khi `APP_MAZE == 1` và `test_override_isr == 0`: gọi `Robot_ISR_2ms_Update()` ([robot_hsm.c](../Core/Src/robot_hsm.c)) theo 4 bước tuần tự (đọc sensor, xử lý nối cua/hoàn thành pha `Motion_*` trong `Robot_DecideNextState()` và ghi vết cờ `Trace_Log()`, chạy `Motion_PID_Step_2ms()` / `Motion_BrakeHold()`, cập nhật `MPU6500_Tick()`, zero gyro ISR và kiểm tra `FAULT_*`). Khi `APP_MAZE == 0` **hoặc** `test_override_isr != 0` (mới 03/12/2026): gọi `Motor_Speed_Tick()`, `Motor_Char_Tick()`, `MPU6500_Tick()` |
| Callback I2C | `HAL_I2C_MemRxCpltCallback` ([mpu6500.c](../Core/Src/mpu6500.c)) | Sau mỗi lần DMA đọc xong 14 byte IMU (thường 1 lần / 2 ms) | Ghép số thô, lọc bù pitch/roll, nhận biết đứng yên, tích phân yaw, phát hiện va chạm / đặt xuống và set cờ nhấc xe (`Lift_Lock` chỉ set cờ/tắt LED, không trực tiếp cắt động cơ kể từ 30/11/2026) |
| Luồng chính | `while(1) { Robot_MainExecute(); }` ([main.c](../Core/Src/main.c)) | Liên tục, không chặn | Khi `APP_MAZE == 1`: điều phối HSM (`HSM_Transition` là single writer), còi `MM_Buzzer_Update()`, nút ảo IR trái `MM_HandOnLeftEye()`, hiệu chuẩn IMU lúc boot, hook giải mê cung (`Maze_OnEnterDecide` chọn hồ sơ `Motion_SetProfile`, `Maze_SenseWalls_OnStraight`, ...), lưu/đọc Flash (`MM_Save_Map` — bỏ qua khi `MODE_2` ở pause/lỗi từ 04/12/2026, `MM_Mode_Validate`), in vết cờ `Trace_Dump()`, in UART, gửi bản đồ |

Quy tắc chung (theo comment và cấu trúc code):

- Mọi ngắt ngoại vi (TIM9, DMA1 Stream0, DMA2 Stream0, I2C1 EV/ER, USB OTG FS) có mức ưu tiên 0; SysTick mức 15
  (`TICK_INT_PRIORITY` 15U). Vì vậy **không được gọi `HAL_Delay()` hoặc hàm chờ theo `HAL_GetTick()` trong ngắt**:
  SysTick không chạy được khi một ngắt mức 0 đang chạy, hàm chờ sẽ treo.
- Hai ngắt mức 0 không chen ngang nhau. Đây là lý do code ghi `yaw_angle` từ cả callback I2C (`MPU6500_Process_Data`)
  lẫn ngắt TIM9 (`Wall_SetHeading`, `Motion_AlignBackSnap()`, và từ 03/12/2026 là `Wall_FrameSlew()` xả dần phần tích lũy từ `Wall_FrameUpdate()`) mà không cần tắt ngắt.
- Luồng chính chỉ được chặn khi xe đứng yên: in UART (`UART_Print` chờ gửi xong), in vết cờ lỗi `Trace_Dump()` (~4 s cho 64 dòng ở 9600 baud), `Maze_SendMap` (~1 s ở 9600 baud),
  ghi Flash, hoặc `MPU6500_Setup()` ở `ST_BOOT_IMU_CALIB`. Các hàm chặn kiểu `Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`,
  `MPU6500_ZeroGyroZ` chỉ dùng trong các bài test khi `APP_MAZE == 0` (trong build `APP_MAZE == 1` không dùng cho giải mê cung và bị khóa bảo vệ).

## 2. Sơ đồ module

Mũi tên `A --> B` nghĩa là A gọi hàm hoặc đọc biến của B (đã kiểm tra theo `#include` và lời gọi trong code).

```mermaid
flowchart LR
    subgraph HW["Phần cứng"]
        HIR["4 mắt IR, LED phát PA8-PA10"]
        HENC["Encoder trái TIM3, phải TIM2"]
        HIMU["MPU6500 qua I2C1"]
        HMOT["Cầu H: TIM1, TIM5 PWM 20 kHz"]
        HIO["Còi PB8, LED PB14, PB15"]
        HCOM["HC-05 USART1, USB CDC"]
        HFLS["Flash sector 7"]
    end

    subgraph FW["Firmware Core/Src (APP_MAZE=1 mặc định trong app_config.h)"]
        MAIN["main.c: khởi động, ngắt TIM9, while 1, UART/CDC"]
        HSM["robot_hsm.c: HSM single-arbiter, 2ms ISR & main"]
        MM["mode_manager.c: dịch vụ MM_* (còi, nút IR, mode, Flash)"]
        MZ["solving_maze.c: bản đồ, flood fill, hook quyết định & tường"]
        PID["pid.c: động cơ, PID+FF, hồ sơ, Wall_Frame, Wall_Avoid, Back_Align, Motion_*"]
        IMU["mpu6500.c: IMU, yaw, zero ISR, cờ nhấc xe/va chạm"]
        COL["collision.c: phát hiện va chạm bằng gia tốc kế"]
        MC["motor_char.c: bài đo động cơ, log thô (APP_MAZE=0)"]
        ADC["adc.c: IR, lọc, quy đổi mm và thang chuẩn"]
        FS["flash_storage.c: lưu bản đồ (APP_MAZE)"]
    end

    PC["maze/maze_viewer.py trên máy tính (bản đồ & vết #TRACE_*)"]

    MAIN --> HSM
    MAIN --> PID
    MAIN --> IMU
    MAIN --> ADC
    MAIN --> MC
    HSM --> MM
    HSM --> MZ
    HSM --> PID
    HSM --> IMU
    HSM --> ADC
    HSM --> COL
    HSM --> MAIN
    MM --> MZ
    MM --> FS
    MM --> ADC
    MM --> MAIN
    MZ --> PID
    MZ --> ADC
    MZ --> IMU
    MZ --> HSM
    MZ --> MAIN
    PID --> IMU
    PID --> ADC
    IMU --> COL
    MC --> PID
    MC --> IMU
    MC --> ADC
    COL --> MAIN
    FS --> MZ

    HIR --> ADC
    HENC --> PID
    HIMU --> IMU
    PID --> HMOT
    MM --> HIO
    IMU --> HIO
    MAIN --> HCOM
    FS --> HFLS
    HCOM <--> PC
```

Ghi chú về các mũi tên hai chiều giữa module:

- `pid.c` ↔ `mpu6500.c`: `pid.c` đọc `yaw_angle`, `yaw_rate_dps`, `robot_lifted`, `imu_ready`, `imu_raw`,
  `imu_sample_count`, gọi `Gyro_Zero_ISR_Begin` và ghi `yaw_angle` khi căn tường / sửa hệ hướng (`Wall_SetHeading`,
  `Motion_AlignBackSnap`, `Wall_FrameUpdate`); `mpu6500.c` đọc `speed_left_mms` / `speed_right_mms` và trạng thái chạy từ `pid.c`, nhưng từ
  30/11/2026 **không còn** gọi `Motion_OnLifted()` / `Motion_OnPlaced()` trực tiếp trong callback I2C.
- `robot_hsm.c` ↔ `solving_maze.c`: `robot_hsm.c` gọi các hook (`Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`,
  `Maze_OnPauseRecordPose`, `Maze_OnResume`), còn `solving_maze.c` đẩy lệnh/mục tiêu (`HW_*`) vào `g_robot` (không
  còn giữ máy trạng thái `Maze_Step` riêng).
- `flash_storage.c` → `solving_maze.c`: chỉ dùng hằng `MAZE_CELLS` và trực tiếp lưu/khôi phục bản đồ (`#if APP_MAZE`).
- `mpu6500.c` → `collision.c`: `Lift_Update` gọi `Collision_Update` với mẫu gia tốc vừa đọc; `collision.c` không đọc
  MPU6500 và không gọi `pid.c`. `robot_hsm.c` đọc kết quả qua `Collision_Detected()` và xóa cờ qua `Collision_Clear()`.
- `robot_hsm.c` / `mode_manager.c` / `solving_maze.c` → `main.c`: dùng `UART_Print`, `UART_TryRead`, `CDC_Print` (khai báo
  trong `main.h`). Mũi tên `main.c` → `motor_char.c` chỉ dùng khi `APP_MAZE == 0` để chạy bài đo động cơ (29/11/2026).

## 3. Trách nhiệm từng module

### 3.1 `main.c` / `main.h` / `app_config.h`
- Code CubeMX: `SystemClock_Config`, `MX_*_Init` cho GPIO, DMA, ADC1, I2C1, TIM1–TIM5, TIM9, USART1, USB.
- `app_config.h` (từ 30/11/2026): chọn chế độ biên dịch `APP_MAZE` (code hiện đang đặt `0` để chạy `Max_Accel_Brake_Test()` trong `main.c`; đặt `1` cho firmware robot đầy đủ dưới HSM) và
  `APP_OLD_TESTS` (`0` = không biên dịch các bài test cũ `PID_Test`, `Rectangle_Test`, `Smooth_Turn_Test`, `print_SpeedPID`).
- Khối `USER CODE`:
  - Hàm in & giao tiếp: `CDC_Print` (USB, không treo khi chưa cắm cáp), `CDC_WaitHost`, `CDC_WriteWait` (mới 29/11/2026
    cho xuất CSV dài), `cdc_rx_count` (`usbd_cdc_if.c`), `UART_Print` (USART1, chờ gửi xong với timeout theo độ dài),
    `UART_WaitStart` (chờ 1 ký tự), `UART_TryRead` (đọc 1 ký tự không chờ).
  - Trình tự khởi động (`APP_MAZE == 1`): `ADC_IR_Start()` → `Motor_Init()` → `Robot_FSM_Init()` (trước khi bật TIM9) →
    `HAL_TIM_Base_Start_IT(&htim9)` → `ADC_IR_EmittersOn()` → `HAL_Delay(300)` → `while(1) { Robot_MainExecute(); }`.
    `MPU6500_Setup()` được gọi trong `ST_BOOT_IMU_CALIB` bởi HSM; `Motor_Init` gọi `Curve_Params` tính bảng vận tốc dọc cung cho cả 3 hồ sơ (`cv_vprof_tab[3][71]`, `01/12/2026`).
    Khi `APP_MAZE == 0` (chế độ test/đo động cơ hiện hành), `main()` gọi `MPU6500_Setup()` trước `while(1)` rồi chạy `Max_Accel_Brake_Test()` (đã có sẵn dòng gọi `Maze_FullExplore_Loop_Test(400.0f)` và `Wall_Scan_4Cells_Test(2000.0f)` đang comment).
  - Ngắt TIM9: khi `APP_MAZE == 1` kiểm tra `test_override_isr`: bằng `0` thì gọi `Robot_ISR_2ms_Update()`, khác `0` thì mượn nhánh test `Motor_Speed_Tick()` → `Motor_Char_Tick()` → `MPU6500_Tick()` (cùng nhánh khi `APP_MAZE == 0`).
- `main.h`: `CONTROL_DT` = 0,002 s và prototype các hàm in/đọc.

### 3.1b `robot_hsm.c` / `robot_hsm.h` – Single-Arbiter HSM (mới 30/11/2026, cập nhật 04/12/2026)
- Máy trạng thái phân cấp 3 lớp (`SuperState_t`, `StateGroup_t`, `ST_*` `0x0001..0x4002`), quy tắc **single writer**: chỉ
  `HSM_Transition()` được ghi `g_robot.state`.
- Ngữ cảnh dùng chung `RobotContext_t g_robot`: mục tiêu chuyển động `MotionGoal_t` (lưu ý `turn_dir` cho biết hướng rẽ,
  góc quay tuyệt đối đặt ở `target_deg`), cờ lệnh `CMD_*` (`0..13`), sự kiện `EVT_*` (`0..7`), cờ lỗi `FAULT_*` (`0..7`),
  trạng thái nối cua `CHAIN_*` (`0..3`), kết quả chuyển động `MRES_*` (`0..8`), mã lỗi `ERR_*` (`0..6`), bộ đếm thời gian
  `HSM_*_TICKS` (từ 01/12/2026 thêm `HSM_BRAKE_TIMEOUT_TICKS` = 2500 ms cho `ST_STRAIGHT_BRAKE`) và thanh ghi bật/tắt tính năng 32-bit `FEAT_*` (`FEAT_DEFAULT` = `0x1FBB` từ 01/12/2026: tắt `FEAT_COLLISION_DETECT` do tham số `COLLISION_*` chưa hiệu chỉnh và tắt `FEAT_FRONT_WALL_ALIGN` theo `MAZE_ALIGN_ON_FRONT_WALL = 0`; trước 01/12 là `0x1FFB`).
- `Robot_ISR_2ms_Update` (ngắt TIM9): thực hiện tuần tự 4 bước mỗi 2 ms (đọc sensor qua `Motor_Sensors_Tick()`, chạy `Robot_DecideNextState()` kiểm tra kết thúc pha hoặc kích nối cua `Motion_LoadChainExit()` trong `ST_RUN_CHAIN_CURVE` rồi gọi `Trace_Log()` ghi vết cờ nếu có biến đổi, chạy `Motion_PID_Step_2ms()` / `Motion_BrakeHold()`, gọi `MPU6500_Tick()`, bước zero gyro ISR `Gyro_Zero_ISR_Step()` và kiểm tra `FAULT_*`).
- **Ghi vết cờ HSM (`HSM_TRACE_*`, mới 01/12/2026)**: vòng đệm RAM `trace_buf[128]` (`HSM_TRACE_N` = 128 bản ghi `HsmTraceRec` × 16 byte); `Trace_Log()` ghi mỗi khi `(evt | cmd) != 0`, `fault_flags` đổi hoặc `g_robot.state` đổi; khi vào `ST_ERR_LOG_SAVE` (với mọi lỗi trừ `ERR_UI_INVALID`), luồng chính gọi `Trace_Dump()` in tối đa `HSM_TRACE_DUMP_N` = 64 bản ghi gần nhất qua UART giữa `#TRACE_BEGIN` / `#TRACE_END` trước khi lưu Flash và gửi bản đồ.
- `Robot_MainExecute` (luồng chính): xử lý boot/IMU calib, còi & nút IR chọn mode, gọi hook `Maze_*`, xử lý tạm dừng/hồi
  phục, in vết cờ và lưu Flash. Từ 04/12/2026, cả `ST_PAUSE_SAVE` và `ST_ERR_LOG_SAVE` đều bỏ qua `MM_Save_Map()` khi `g_robot.run_mode == MODE_2` để không bao giờ ghi đè bản đồ Flash đã dò sẵn.

### 3.2 `pid.c` / `pid.h` – động cơ và chuyển động (cập nhật 03–05/12/2026)
- Xuất PWM cầu H kiểu chạy/phanh (`Motor_Write`, `Motor_SetPWM`) ở full điện áp pin 8,3 V (`MOTOR_RATED_V = MOTOR_SUPPLY_V`, `PWM_MAX = PWM_PERIOD = 3000` từ 04/12/2026; trước đó giới hạn 6 V / `2168`), kiểm tra chân PWM (`Motor_PinsConfigured`), khóa ngõ ra mềm qua `motor_output_enable` (0 = phanh nghỉ).
- Đọc encoder `TIM2`/`TIM3` ở chế độ `TI12` (`ENCODER_CPR` = **140** từ 01/12/2026; trước là 70), tốc độ đã lọc, quãng đường, odometry (`Motor_Speed_Tick` / `Motor_Sensors_Tick`, `Motor_Speed_Control`).
- PID vận tốc từng bánh có feedforward (`PID_Compute` hỗ trợ `ff_extra` và `Ks_rev` cho chiều lùi khi `setpoint < 0`, `Wheel_PID`, bộ tách ramp `c_ref`/`d_ref` + `Ramp_AccelLimit` + `Ramp_Limit()` theo hồ sơ, bù FF quay `ROT_KA_FACTOR`, `ROT_FRICTION_PWM`, đặt lại `a_prev_l`/`a_prev_r` khi ngắt PID). Từ 05/12/2026 nạp bộ gain sàn **Lần 8** đã đo thực tế trên sàn 1 m (`PWM_MAX = 3000`): trái `Ks = 350,0`, `Ks_rev = 425,0`, `Kf = 0,509`, `Ka = 0,292`, `Kp = 5,09`, `Ki = 6,21`, `Kd = 0`; phải `Ks = 270,0`, `Ks_rev = 0`, `Kf = 0,505`, `Ka = 0,223`, `Kp = 5,05`, `Ki = 8,02`, `Kd = 0`; cùng `YAW_SCALE = 1,0016f`, `MAX_SPEED_MMS = 2000`.
- **Hồ sơ tốc độ (`MotionProfile`, `MPROF_BASE / SEARCH / RUN`, mới 01/12/2026)**: mỗi hồ sơ định nghĩa `decel_mms2`, `ramp_mms2`, `wheel_max_mms`, `a_lat_mms2`, `a_wheel_mms2`, `exit_accel_mms2` và có bảng vận tốc dọc cung riêng `cv_vprof_tab[3][71]` / thời gian cung `cv_vt_tab[3]`. API gồm `Motion_SetProfile`, `Motion_GetProfile`, `Motion_ProfileOf`, `Smooth_Turn_SpeedOf`, `Smooth_Turn_MidSpeedOf`. Thêm `Stop_Profile` hãm 2 bậc tới `MP_STOP_TAIL_MMS` (200 mm/s) ở cuối đoạn thẳng / pha ra cua.
- Vòng ngoài `Motion_Update` với 6 chế độ `MotionMode`: `MOTION_IDLE`, `MOTION_STRAIGHT` (đi thẳng giữ hướng, dừng trước tường, sửa hệ hướng gyro theo vách bên `Wall_FrameUpdate` tích lũy vào `wf_pending_deg` rồi `Wall_FrameSlew` xả tối đa `0,12° / 2 ms` từ 03/12/2026, đồng bộ vị trí dọc theo cạnh cột `PostEdge_Update` từ 03/12/2026, `Wall_CenterOffset` chỉ đẩy khi lệch gần vách đơn > `10 mm` và có trễ kéo về `3 mm` qua `wall_center_in_cell`, `Wall_Avoid` dùng mm, bỏ khâu `WALL_SIDE_MM` cũ và kẹp tổng `w_dps` theo bám ngang `MP->a_lat_mms2 / v` khi `v >= 200 mm/s`, điểm hãm), `MOTION_TURN` (quay tại chỗ), `MOTION_HOLD` (đứng giữ hướng + căn vuông góc tường trước — trong mê cung đã tắt từ 01/12/2026), `MOTION_CURVE` (cua cong 90° tối ưu `CURVE_ARC_LEN_MM = 130 mm` / `D = 76,0 mm`, `CURVE_CHAIN_MIN_MM = -6 mm`, `PostEdge_Update` trong `CV_APPROACH` với dự phòng `CURVE_EDGE_POS_MM = 175,2 mm`, khởi tạo `y0` từ vách lưng và chiếu `ds_exit` khi ra cung), `MOTION_BACK` (lùi áp lưng vào tường sau có lọc chạm giả, đẩy thêm 400 ms và chỉ đặt lại hướng khi lệch ≥ `BACK_SNAP_MIN_DEG` 1,5°).
- Sửa lỗi đứng im rung trong `ST_STRAIGHT_BRAKE` (01/12/2026): cờ `straight_in_brake` và `straight_hit` (`STRAIGHT_BRAKE_HOLD_MMS` = 50 mm/s, `MOVE_RETRY_MM` = 10 mm).
- API không chặn cho HSM (`MOTION_HSM`, khi `APP_MAZE == 1`): `Motor_Sensors_Tick`, `Motion_PID_Step_2ms`,
  `Motion_BrakeHold`, `Motion_SetOriginISR`, `Motion_SetProfile`, `Motion_GetProfile`, `Motion_ProfileOf`, `Motion_LoadStraight`, `Motion_UpdateStraight`, `Motion_LoadBrake`,
  `Motion_LoadBrakeFromCurve`, `Motion_ChainCurve`, `Motion_LoadCurve`, `Motion_LoadChainExit`, `Motion_LoadPivot`,
  `Motion_LoadAlignFront`, `Motion_LoadAlignBack`, `Motion_AlignBackSnap`, `Motion_AlignBackZeroDone`,
  `Motion_LoadAlignBackFwd`, `Motion_BackReturnDist`, `Curve_SetSpeedScale`.
- API chặn (`Move_Straight`, `Turn_Angle`, `Turn_Left`, `Turn_Right`, `Wall_Align`, `Back_Align`): chạy trong các bài test khi `APP_MAZE == 0` (hoặc khi bài test bật `test_override_isr = 1`).
- Bài test hiện hành: `Straight_Test` (6), `Curve_Test` (7, 8), `Back_Align_Test` (9), `Gyro_Wall_Test` (10), `Gyro_Spin_Calibrate`, cùng 3 bài test mới ngày 03–05/12/2026 là `Wall_Scan_4Cells_Test`, `Maze_FullExplore_Loop_Test` và `Max_Accel_Brake_Test`; các bài test cũ (`PID_Test`, `Rectangle_Test`, `Smooth_Turn_Test`, `print_SpeedPID`) đã bọc `#if APP_OLD_TESTS`.

### 3.2b `motor_char.c` / `motor_char.h` – bài đo động cơ (29/11/2026, cập nhật 04–05/12/2026)
- `Motor_Char_Tick` (ngắt TIM9 khi `APP_MAZE == 0` hoặc `test_override_isr != 0`, sau `Motor_Speed_Tick`) chạy bài 1 → 5 (thu gọn cho sàn 1 m từ 04/12/2026: `CHAR_FLOOR_MAX_MM = 850`, `CHAR_STEP_HOLD_MS = 900`, `CHAR_STEP_DIST_MM = 350`, `CHAR_STEP_FLOOR_MMS1/2` = 350 / 750 mm/s kèm `SEG_PWM2`; `Char_ApplySweepFF()` nạp sẵn `Ks/Kf` không tải từ bài 2 trước khi chạy bài 4; `Ff_Duty` dùng `Ks_rev` khi `v < 0`) và ghi log thô vào `ch_log` (hoặc vùng nhớ mượn qua `Motor_Char_BorrowBuffer`).
- `Motor_Char_Sequence` tự đặt `test_override_isr = 1` (và gọi `MPU6500_Setup()` nếu `imu_ready == 0`) rồi chạy toàn bộ bài có còi, xong thì in CSV qua USB CDC (`CDC_WriteWait`, xuất thêm `#CH_PARAM,KSR_L/R`); `Motor_Char_Poll` in lại khi nhận 1 ký tự (`cdc_rx_count` trong `usbd_cdc_if.c`). Không dùng UART / HC-05. Quy trình: [motor-characterization.md](motor-characterization.md).

### 3.3 `mpu6500.c` / `mpu6500.h` – IMU
- Khởi tạo (gyro ±2000 °/s, accel ±8 g, DLPF gyro 41 Hz, accel ~20 Hz, 500 mẫu/s), đọc `WHO_AM_I`.
- Hiệu chỉnh offset gyro lúc khởi động có giới hạn 3 s (`MPU6500_Calibrate`), đặt `imu_ready` và `MPU6500_OffsetsTrusted`.
- Đọc DMA mỗi 2 ms (`MPU6500_Tick`), xử lý mẫu (`MPU6500_Process_Data`): pitch/roll, đứng yên, tích phân yaw (`YAW_SCALE = 1,0016f`).
- An toàn: `Lift_Update` (nhấc xe, đặt xuống; gọi `Collision_Update` mỗi mẫu; điều khiển bởi cờ `lift_detect_enable` và
  `collision_detect_enable`; từ 01/12/2026 thêm cổng chặn báo nhầm nhấc xe khi tăng/hãm/cua mạnh với `LIFT_GATE_ACCEL_MMS2` = 1500 mm/s², `LIFT_GATE_HOLD_S` = 0,6 s), `Lift_Lock` (từ 30/11/2026 chỉ set `robot_lifted`, `imu_state`, tắt LED `LED_RUN_OFF` PB15),
  `MPU6500_ForceLifted`.
- Đo lại offset gyro Z không chặn: `MPU6500_ZeroGyroZ_Start` / `MPU6500_ZeroGyroZ_Poll`, và bản chạy thuần trong ngắt
  cho HSM `Gyro_Zero_ISR_Begin` / `Gyro_Zero_ISR_Step` (mới 30/11/2026).
- Debug: `print_mpu6500`, `MPU6500_Test`.

### 3.3b `collision.c` / `collision.h` – phát hiện va chạm (từ 25/10/2026, thay `Crash_Update`)
- `Collision_Update` (callback I2C, mỗi mẫu): gia tốc động ngang (bỏ trọng lực + offset bằng nền lọc chậm), biến thiên
  trong 10 ms, vận tốc bị mất trong cửa sổ 40 ms; xác nhận → trả 1, `Lift_Update` gọi `Lift_Lock(IMU_STATE_CRASHED)`.
- Cờ `collision_detected`, `Collision_Detected`, `Collision_GetEvent`, `Collision_Clear`; log hiệu chỉnh
  `print_collision`, `Collision_LogReady`, `Collision_LogPrint`. Tham số `COLLISION_*` chưa hiệu chỉnh trên xe nên
  `FEAT_COLLISION_DETECT` mặc định tắt trong `FEAT_DEFAULT` (30/11/2026).

### 3.4 `adc.c` / `adc.h` – cảm biến IR (cập nhật LED mới & bảng mm 01/12/2026)
- `ADC_IR_Start`: bật ADC1 + DMA2 Stream0 vòng tròn **trước**, rồi mới bật TIM4 kích chuyển đổi.
- `ADC_IR_EmittersOn`: bật LED phát PA8, PA9, PA10.
- Bảng quy đổi thang chuẩn & mm: `IR_FL_ToRef` (17 điểm từ 01/12/2026, `IR_FL_SAT` = 3840, IRFL → thang IRFR); `IR_L_ToRef` (19 điểm dùng chung dữ liệu `ir_side_l/r`, IRL → thang IRR); quy đổi khoảng cách mép thân – tường cho mắt bên `IR_L_RawToMM` / `IR_R_RawToMM` / `IR_L_MM` / `IR_R_MM` (19 điểm 10–100 mm, `IR_SIDE_NEAR_MM` 10 / `IR_SIDE_FAR_MM` 250); quy đổi khoảng cách mũi xe – tường cho mắt trước `IR_F_RawToMM` / `IR_F_MM` (24 điểm `ir_front_ir/mm` 25–150 mm, `IR_FRONT_NEAR_MM` 25 / `IR_FRONT_FAR_MM` 400).
- `IR_Tick` (gọi trong ngắt 2 ms): trung vị 3 mẫu + lọc thông thấp `IR_FILT_K` = 0,3. Các hàm đọc
  `IR_FL_Filt`, `IR_FR_Filt`, `IR_L_Filt`, `IR_R_Filt` và quy đổi mm `IR_L_MM`, `IR_R_MM`, `IR_F_MM`.
- Debug: `print_LED` (từ 01/12/2026 in thêm cột `dL`, `dR`, `dF` theo mm).

### 3.5 `solving_maze.c` / `solving_maze.h` – giải mê cung (`#if APP_MAZE`, cập nhật 03–04/12/2026)
- Lớp thuật toán (không gọi phần cứng): bản đồ `maze_map[16][16]`, `Map_SetEdge`, `Flood_Fill` (từ 04/12/2026 bật `MAZE_WEIGHTED_PATH = 1`: dùng **Dijkstra 3D** trên `1024` trạng thái `(x, y, hướng)` với min-heap tĩnh `heap_states[1024]` / `heap_pos[1024]`, bảng chi phí đoạn thẳng lõm `straight_cost_tab[16]`, phạt cua `MAZE_W_TURN_NORM = 26` / `MAZE_W_TURN_WIDE = 16` / `MAZE_W_UTURN = 80`, lưu cache theo `(plan_dirty, plan_ph, plan_opt)`; nhánh `MAZE_WEIGHTED_PATH = 0` giữ BFS 2D cũ), `Plan_BestDir`, `Plan_StraightCells`, `Plan_CornerTurnDir`, `Phase_Advance`, `Phase_ReadOnlyMap` (khóa chỉ-đọc bản đồ cho `SPEED_RUN` và `RETURN` ở MODE 2). Tham số cập nhật 01–04/12/2026:
  `MAZE_SEARCH_SPEED_MMS = 800`, `MAZE_RUN_SPEED_MMS = 2000`, `MAZE_RETURN_SPEED_MMS = 800` (`MAZE_SEARCH_SPEED_MMS`), `MAZE_SENSE_BEFORE_MM = 105,0 mm` (từ 03/12/2026; mở rộng cửa sổ nối cua lên `35 mm` với `D = 76 mm` và `CURVE_CHAIN_MIN_MM = -6 mm`), `MAZE_SIDE_WALL_MM = WALL_SIDE_PRESENT_MM` (`80 mm`), `MAZE_FRONT_FAR_IR = 400`, `MAZE_FRONT_NEAR_IR = 700`, `MAZE_ALIGN_ON_FRONT_WALL = 0` (tắt căn tường trước), `MAZE_BACK_ALIGN_ON_UTURN = 1`, `MAZE_STOP_SHORT_MM = 10`, `MAZE_UTURN_PICK_SIDE = 1`.
- Lớp phần cứng: các hàm `HW_*` gửi goal/lệnh vào `g_robot` (`robot_hsm.c`), không tự lái động cơ hay giữ FSM riêng.
- Hook cho HSM (thay thế `Maze_Step` từ 30/11/2026): `Maze_OnEnterDecide` (đặt `MPROF_RUN` khi `MAZE_PHASE_SPEED_RUN`, ngược lại `MPROF_SEARCH`; từ 04/12/2026 chặn `MRES_RECOVER` khi đang ở pha chỉ-đọc `MODE 2`), `Maze_SenseWalls_OnStraight` (bỏ qua `Straight_SenseCell` khi ở pha chỉ-đọc `MODE 2`, chỉ nối cua theo bản đồ đã tính sẵn),
  `Maze_OnPauseRecordPose`, `Maze_OnResume`, `Maze_StartReturn`. Báo cáo trạng thái `#STATE` qua `maze_report`
  (`MAZE_STATE_*` `0..11`, bổ sung `MAZE_STATE_BACK_ALIGN`).
- API hỗ trợ chế độ / bản đồ / viewer: `Maze_Init`, `Maze_StartContinue`, `Maze_StartSpeedRun`, `Maze_ExportMap`,
  `Maze_ImportMap`, `Maze_HasPath`, `Maze_IsExplored`, `Maze_GetPose`, `Maze_GetPhase`, `Maze_GetStats`, `Maze_SendMap`,
  `Maze_PrintMap`.

### 3.6 `mode_manager.c` / `mode_manager.h` – dịch vụ chế độ và còi (`#if APP_MAZE`)
- Từ 30/11/2026, toàn bộ máy trạng thái (`ModeManager_Update`) và hàm phát hiện nhấc xe (`Check_Robot_Picked_Up`, cấu
  hình `PICKUP_IR_*`) đã chuyển vào [robot_hsm.c](../Core/Src/robot_hsm.c) và gỡ khỏi `mode_manager.c`.
- `mode_manager.c` chỉ giữ các dịch vụ `MM_*` cho HSM:
  - Còi không chặn: `MM_Buzzer_Update`, `MM_Buzzer_Busy`, `MM_Beep_Press`, `MM_Beep_Confirm`, `MM_Beep_Goal`, `MM_Beep_Error`.
  - Nút ảo IR trái: `MM_HandOnLeftEye`, `MM_UI_Debounce_ISR`.
  - Kiểm tra / khởi động chế độ và Flash: `MM_Mode_Validate`, `MM_Mode_Start`, `MM_Save_Map`.
  - Hỗ trợ kiểm tra an toàn / đứng yên trong ISR: `MM_EncSlip_ISR`, `MM_Still_Restart_ISR`, `MM_Still_Holding_ISR`.
  - In thông tin UART: `MM_Print`, `MM_PrintBootInfo`, `MM_DirName`, `MM_ModeName`.

### 3.7 `flash_storage.c` / `flash_storage.h` – lưu bản đồ (`#if APP_MAZE`)
- Sector 7 (0x08060000, 128 KB) chứa 468 ô `FlashMapData` 280 byte, ghi nối tiếp; CRC-32 cho mỗi bản ghi.
- `Flash_LoadMap`, `Flash_SaveMap`, `Flash_EraseMap`, `Flash_ResultName`. Chi tiết: [storage-flash.md](storage-flash.md).

### 3.8 `maze/maze_viewer.py` – ứng dụng máy tính
- Python 3 + Tkinter (+ pyserial khi dùng cổng COM). Mở cổng HC-05 (mặc định `COM8`, 9600 baud), gửi `M` xin bản đồ,
  nhận khối `#MAZE_BEGIN … #MAZE_END`, kiểm tra tổng, vẽ, lưu vào `maze/logs/`. Cập nhật `STATE_NAMES` `0..11` (thêm
  `BACK_ALIGN`). Từ 01/12/2026 bắt thêm khối vết cờ `#TRACE_BEGIN … #TRACE_END`, in dòng `xe> ...` lên cửa sổ log và gọi `save_trace()` lưu vào `maze/logs/trace_YYYYMMDD_HHMMSS.txt`.
- Mọi thao tác cổng chạy trong luồng `SerialWorker`; luồng giao diện chỉ gửi lệnh vào `cmd_q` và đọc sự kiện từ
  `evt_q` mỗi 50 ms.

## 4. Đồ thị gọi hàm chính

### 4.1 Trong ngắt TIM9 (mỗi 2 ms, cấu hình `APP_MAZE == 1`)

```mermaid
flowchart TD
    T9["HAL_TIM_PeriodElapsedCallback, TIM9"] --> R2["Robot_ISR_2ms_Update trong robot_hsm.c"]
    R2 --> B1["Bước 1: Motor_Sensors_Tick (encoder TI12, tốc độ, odometry, IR_Tick)"]
    B1 --> B2["Bước 2: Robot_DecideNextState (hoàn tất Motion_*, CHAIN_ARMED) rồi Trace_Log"]
    B2 -->|"nối cua tới điểm"| LCE["Motion_LoadChainExit (theo MotionProfile)"]
    B2 --> B3["Bước 3: motor_output_enable?"]
    B3 -->|"1"| STEP["Motion_PID_Step_2ms: Motion_Update (Straight/Wall_Frame/Wall_Avoid/Curve/Hold/Back) -> Ramp + PID (Ks_rev) + FF + PWM"]
    B3 -->|"0"| BRK["Motion_BrakeHold: đặt lại PID, phanh giữ"]
    STEP --> B4["Bước 4: MPU6500_Tick, Gyro_Zero_ISR_Step, kiểm tra FAULT_* (lift/crash/slip)"]
    BRK --> B4
```

Ghi chú: khi `APP_MAZE == 0` (build test / đo động cơ), TIM9 gọi trực tiếp `Motor_Speed_Tick()`, `Motor_Char_Tick()`, `MPU6500_Tick()`.

### 4.2 Trong callback I2C (sau khi DMA đọc xong)

```mermaid
flowchart TD
    DMA["DMA1_Stream0 / I2C1_EV IRQ, HAL"] --> CB["HAL_I2C_MemRxCpltCallback"]
    CB --> PD["MPU6500_Process_Data: dt = imu_ticks x CONTROL_DT"]
    PD --> LU["Lift_Update"]
    LU --> CR["Collision_Update trong collision.c (khi collision_detect_enable=1)"]
    LU --> LL["Lift_Lock: chỉ set robot_lifted, imu_state, tắt LED PB15 (khi lift_detect_enable=1)"]
    CR -->|"trả 1: va chạm"| LL
    LL --> HFLT["HSM đọc cờ trong TIM9 Bước 4 -> phát FAULT_* và dừng xe"]
```

### 4.3 Trong luồng chính (`APP_MAZE == 1`)

```mermaid
flowchart TD
    W["while 1"] --> RME["Robot_MainExecute trong robot_hsm.c"]
    RME --> BZ["MM_Buzzer_Update, MM_HandOnLeftEye"]
    RME --> CAL["ST_BOOT_IMU_CALIB: MPU6500_Setup, MM_PrintBootInfo"]
    RME --> UI["ST_UI_WAIT_MODE / ST_IDLE_READY: MM_Mode_Validate, Flash_LoadMap, Maze_ImportMap"]
    UI --> ST["ST_RUN_START_HOLD: MM_Mode_Start, Gyro_Zero_ISR_Begin"]
    RME --> DEC["ST_RUN_DECIDE: Maze_OnEnterDecide (Motion_SetProfile) -> HW_* ghi MotionGoal_t / CMD_* vào g_robot"]
    RME --> SNS["ST_RUN_DECIDE / STRAIGHT / CHAIN_CURVE: Maze_SenseWalls_OnStraight -> CMD_*"]
    RME --> PAU["ST_PAUSE_*: Maze_OnPauseRecordPose, MM_Save_Map, Maze_OnResume"]
    RME --> ERR["ST_ERR_LOG_SAVE: Trace_Dump (#TRACE_BEGIN..END) -> MM_Save_Map -> Maze_SendMap"]
    RME --> IDLS["ST_IDLE_READY / PAUSE: Maze_SendMap (UART_Print), Serve_MapRequest (UART_TryRead)"]
```

## 5. Tài nguyên phần cứng

### 5.1 Xung nhịp (`SystemClock_Config`)
- HSE 25 MHz → PLL: PLLM 15, PLLN 144, PLLP 4, PLLQ 5 → VCO 240 MHz.
- SYSCLK = HCLK = 60 MHz; APB1 = 30 MHz (chia 2, clock timer APB1 = 60 MHz); APB2 = 60 MHz; USB 48 MHz (240 / 5).
- Flash latency 1.

### 5.2 Ngoại vi, chân, DMA (theo `MX_*_Init`, `stm32f4xx_hal_msp.c`, `version1.ioc`)

| Chức năng | Ngoại vi | Chân | Cấu hình đã xác minh |
| :--- | :--- | :--- | :--- |
| IR trước-trái / trái / phải / trước-phải | ADC1 IN4 / IN5 / IN6 / IN7 | PA4 / PA5 / PA6 / PA7 | 12 bit, scan 4 kênh, không liên tục, kích ngoài `T4_CC4` cạnh lên, lấy mẫu 112 chu kỳ, clock ADC PCLK2/2 |
| DMA cho ADC | DMA2 Stream0, kênh 0 | — | Ngoại vi → bộ nhớ, half-word, vòng tròn, ghi vào `adc_value[4]` |
| Kích ADC | TIM4 CH4 (không xuất chân) | — | PSC 0, ARR 12000 → ~5,0 kHz; Pulse 2000 |
| LED phát IR | GPIO output | PA8, PA9, PA10 | Push-pull; bật mức 1 bằng `ADC_IR_EmittersOn` |
| Động cơ trái IN1 / IN2 | TIM1 CH2N / CH3N | PB0 / PB1 | PWM PSC 0, ARR 2999 → 20 kHz |
| Động cơ phải IN1 / IN2 | TIM5 CH4 / CH3 | PA3 / PA2 | PWM PSC 0, ARR 2999 → 20 kHz |
| Encoder trái | TIM3 | PB4 / PB5 | `TIM_ENCODERMODE_TI12`, ARR 65535, `IC1Filter` 5, `IC2Filter` 0 (đến 01/12/2026 đổi sang `TI12`; trước đó `TI1`, `IC1Filter` 15) |
| Encoder phải | TIM2 | PA0 / PA1 | `TIM_ENCODERMODE_TI12`, ARR 65535 (đếm như 16 bit), `IC1Filter` 5, `IC2Filter` 5 (đến 01/12/2026 đổi sang `TI12`; trước đó `TI1`, `IC1Filter` 15, `IC2Filter` 0) |
| IMU MPU6500 | I2C1 | PB6 / PB7 | 300 kHz; địa chỉ 7 bit 0x68 (`MPU6500_ADDR` = 0xD0) |
| DMA nhận I2C | DMA1 Stream0, kênh 1 | — | Ngoại vi → bộ nhớ, byte, chế độ normal |
| Nhịp điều khiển | TIM9 | — | PSC 1, ARR 60000 → 2 ms, ngắt update |
| Bluetooth HC-05 | USART1 | PA15 (TX) / PB3 (RX) | 9600 baud; không DMA, không ngắt (polling) |
| USB | USB OTG FS, lớp CDC | PA11 / PA12 | Cổng COM ảo cho báo cáo test (`CDC_Print`) |
| Còi | GPIO output | PB8 | `BUZZER_ON` = mức 1 |
| LED IMU | GPIO output | PB14 | 1 khi `MPU6500_Setup()` trả `HAL_OK` |
| LED chạy | GPIO output | PB15 | 1 khi xe trên sàn, 0 khi bị khóa an toàn |
| (không rõ) | GPIO input, pull-up | PB12 | Chưa xác minh được mục đích: không có code ứng dụng nào đọc |

### 5.3 Ngắt

| IRQ | Mức ưu tiên | Hàm phục vụ |
| :--- | :--- | :--- |
| `TIM1_BRK_TIM9_IRQn` | 0 | `HAL_TIM_IRQHandler(&htim1)`, `HAL_TIM_IRQHandler(&htim9)` → `HAL_TIM_PeriodElapsedCallback` |
| `DMA1_Stream0_IRQn` | 0 | `HAL_DMA_IRQHandler(&hdma_i2c1_rx)` → `HAL_I2C_MemRxCpltCallback` |
| `I2C1_EV_IRQn`, `I2C1_ER_IRQn` | 0 | `HAL_I2C_EV_IRQHandler`, `HAL_I2C_ER_IRQHandler` → `HAL_I2C_ErrorCallback` khi lỗi |
| `DMA2_Stream0_IRQn` | 0 | `HAL_DMA_IRQHandler(&hdma_adc1)` (không có callback ứng dụng) |
| `OTG_FS_IRQn` | 0 | `HAL_PCD_IRQHandler` |
| SysTick | 15 | `HAL_IncTick` |

### 5.4 Bộ nhớ
- Linker `STM32F411CEUX_FLASH.ld`: `FLASH` 384 KB tại 0x08000000 (sector 0–6), `RAM` 128 KB tại 0x20000000. Sector 7
  nằm ngoài vùng nạp chương trình và dành cho bản đồ.
- Bộ đệm lớn tĩnh trong RAM (theo khai báo): `spin_rec` (3000 × 12 byte), `imu_temp_log` (600 × 24 byte), `ch_log`
  (2400 × 16 byte = 37,5 KB trong `motor_char.c` khi chạy bài đo), `maze_map`, bảng Dijkstra 3D `w_cost[16][16][4]` (2 KB) + `w_best_dir` / `w_run_len` / `w_end_dir` (3 KB) + min-heap `heap_states[1024]` / `heap_pos[1024]` (4 KB, mới 04/12/2026 khi `MAZE_WEIGHTED_PATH = 1`; khi `= 0` dùng `maze_dist` / `bfs_queue`). Từ
  30/11/2026 (`APP_OLD_TESTS = 0`), `pid_log` (12 KB) và `cv_log` (10,8 KB) không được biên dịch; với `--gc-sections`, bộ
  đệm của hàm không được gọi cũng được linker loại bỏ.

## 6. Biến dùng chung giữa ngắt và luồng chính

| Biến (file) | Bên ghi | Bên đọc | Cách bảo vệ trong code |
| :--- | :--- | :--- | :--- |
| `test_override_isr` (`pid.c`) | Luồng chính (các bài test đứng riêng bật `1` trước khi chạy, trả `0` khi xong) | Ngắt TIM9 (`main.c`), `Curve_Update` (`pid.c`) | Biến 8 bit `volatile`; chỉ đổi khi xe đứng yên |
| `g_robot` (`state`, `goal`, `cmd_flags`, `event_flags`, `fault_flags`, `feature_flags`, `leaf_entered`, `super_entered`, `chain_status`, `last_motion_result`) (`robot_hsm.c`) | `HSM_Transition` & luồng chính ghi lệnh/goal; `Robot_ISR_2ms_Update` ghi `event_flags`, `fault_flags`, `chain_status`, `last_motion_result` | Cả hai miền | Chỉ `HSM_Transition()` ghi `g_robot.state`; lệnh và cờ đọc/xóa có thứ tự trong 2 miền (`Robot_MainExecute` ↔ TIM9) |
| `trace_buf[128]`, `trace_head`, `trace_count`, `trace_frozen`, `trace_last_flt` (`robot_hsm.c`) | Ngắt TIM9 (`Trace_Log`) ghi bản ghi và cập nhật `trace_head` / `trace_count` / `trace_last_flt` | Luồng chính (`Trace_Dump`) | Luồng chính đặt `trace_frozen = 1` trước khi đọc và in 64 bản ghi qua UART, đặt lại `0` khi xong để tránh ngắt ghi đè trong lúc in |
| `motion` (`mode`, `result`, `heading_target`, `move_start_mm`, `move_target_mm`, `move_speed_mms`), `straight_brake`, `straight_arrived_evt`, `straight_in_brake`, `straight_hit`, `mech_done` (`pid.c`) | `Robot_ISR_2ms_Update` nạp lệnh qua `Motion_Load*` ở TIM9 hoặc hàm khởi tạo ở luồng chính khi xe đứng | Cả hai | Trong `APP_MAZE == 1`, phần lớn `Motion_Load*` chạy ngay trong TIM9 bước 2 theo `CMD_*` / `goal` của HSM |
| `mp_sel` (`MPROF_BASE / SEARCH / RUN`), `mprof[3]`, `cv_vprof_tab[3][71]`, `cv_vt_tab[3]` (`pid.c`) | `Motor_Init` tính bảng cung lúc boot; `Motion_SetProfile` ở luồng chính khi xe đứng ở `Maze_OnEnterDecide` | Cả hai | Chỉ đổi `mp_sel` khi xe đang đứng ở `ST_RUN_DECIDE` trước khi gửi lệnh chạy; ngắt TIM9 chỉ đọc hồ sơ hiện hành |
| `wall_frame_enable`, `wall_frame_fixes`, `wall_frame_last_deg`, `wf_pending_deg` (`pid.c`) | Khởi tạo từ `MOTION_HSM` (luồng chính có thể bật/tắt khi đứng); `Wall_FrameUpdate` tích lũy `wf_pending_deg`, `Wall_FrameSlew` xả dần vào `yaw_angle` trong ngắt TIM9 | Cả hai | Ngắt TIM9 ghi đếm 16 bit và `float` 32 bit |
| `post_edge_enable`, `post_edge_fixes`, `post_edge_last_mm`, `wall_center_in_cell` (`pid.c`) | Ngắt TIM9 (`PostEdge_Update`, `Wall_CenterOffset`); `post_edge_enable` đặt lúc khởi tạo | Cả hai | Biến `volatile` 8/16 bit và `float` 32 bit |
| `move_slow_mm`, `move_slow_v` (`pid.c`) | `Move_Straight_SetSlowPoint`, `Motion_UpdateStraight`, `Motion_LoadChainExit` | `Motion_Update` | Ghi cặp trong vùng `__disable_irq()` (hoặc ngay trong TIM9) |
| `motor_output_enable`, `target_speed_*`, `wall_avoid_enable` (`pid.c`) | `Robot_ISR_2ms_Update`, `Motion_Load*`, `Motion_BrakeHold`, `Motion_Update` | `Motor_Control_Step` / `Motion_PID_Step_2ms`, `Motion_Update` | Luồng kiểm soát tập trung qua TIM9 bước 2–3 |
| `dist_*_mm`, `speed_*_mms`, `ref_speed_*`, `pwm_*`, `odo_*_mm` (`pid.c`) | Ngắt TIM9 (`Motor_Sensors_Tick`) | Luồng chính (`Maze_SenseWalls_OnStraight`, `HW_*`), `mpu6500.c` | Tắt ngắt khi đọc cặp 2 bánh cùng chu kỳ; các chỗ khác đọc `float` 32 bit |
| `cv_exits` (`pid.c`) | `Motion_LoadChainExit` / `Curve_ChainExit` trong ngắt TIM9 | `robot_hsm.c`, `solving_maze.c` (`Motion_CurveExits`) | Biến 8 bit `volatile` |
| `yaw_angle`, `yaw_rate_dps`, `imu_raw[]`, `imu_sample_count` (`mpu6500.c`) | Callback I2C; `Wall_SetHeading`, `Motion_AlignBackSnap` và `Wall_FrameUpdate` (ngắt TIM9) ghi `yaw_angle` | `pid.c`, `robot_hsm.c`, luồng chính | Cùng mức ưu tiên ngắt 0; `print_mpu6500` tắt ngắt khi chụp số |
| `gyro_z_offset` (`mpu6500.c`) | Callback I2C (bám bias khi đứng yên), `Gyro_Zero_ISR_Step` (ngắt TIM9), `MPU6500_ZeroGyroZ_Poll` | Callback I2C | Ghi 1 `float` 32 bit |
| `robot_lifted`, `imu_state`, `lift_detect_enable`, `collision_detect_enable` (`mpu6500.c`) | `Lift_Lock` (I2C/TIM9), `Lift_Update`, `MPU6500_Setup`, `robot_hsm.c` (bật/tắt detection theo trạng thái) | Mọi module | Biến 8 bit `volatile` |
| `adc_value[4]` (`adc.c`) | DMA2 | `IR_Tick` (ngắt TIM9), `MM_HandOnLeftEye`, `print_LED`, `ST_BOOT_*` | `volatile`, DMA ghi liên tục |

## 7. Ràng buộc khi bảo trì

- `version1.ioc` là nguồn gốc cấu hình chân / clock / DMA / NVIC. Không sửa tay code ngoài khối `USER CODE` trong các
  file CubeMX sinh ra; không bật tùy chọn sinh cặp `.c/.h` cho từng ngoại vi (sẽ sinh `Core/Src/adc.c` đè lên module IR).
- Thứ tự khởi động `ADC_IR_Start()` (DMA trước TIM4), `Robot_FSM_Init()` trước `HAL_TIM_Base_Start_IT(&htim9)` là có chủ ý
  (xem [business-flows.md](business-flows.md)).
- Bảo toàn quy tắc **single writer** của Single-Arbiter HSM: không tự ý bật `motor_output_enable`, gọi `Motor_SetPWM` hay
  điều khiển `Motion_*` từ ngoài `robot_hsm.c` trong cấu hình `APP_MAZE == 1`.
- Luồng chính phải quay vòng nhanh khi xe đang chạy: quyết định cua cong được đưa ra ở điểm đọc tường, khoảng
  **35,0 mm** (`MAZE_SENSE_BEFORE_MM` 105,0 mm − `D` 76,0 mm + 6,0 mm bắt mềm đầu cung `CURVE_CHAIN_MIN_MM`, mở rộng từ 9,7 mm kể từ 03/12/2026) trước giới hạn vào cung (xem [business-flows.md](business-flows.md), mục 5).
  Không thêm `HAL_Delay` hoặc in UART vào vòng lặp khi đang chạy.
- Chỉ ghi Flash khi xe đứng yên và đã phanh (xem [storage-flash.md](storage-flash.md)).
