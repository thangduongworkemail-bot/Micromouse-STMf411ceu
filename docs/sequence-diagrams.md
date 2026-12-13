# Sơ đồ trình tự

Các sơ đồ thể hiện thứ tự tương tác giữa phần cứng, ngắt, các module và máy tính trong những kịch bản chính. Mỗi sơ đồ
khớp với code đã mô tả ở [business-flows.md](business-flows.md) và [function-reference.md](function-reference.md).

## 1. Một chu kỳ ngắt 2 ms (`Robot_ISR_2ms_Update`) và callback IMU

```mermaid
sequenceDiagram
    autonumber
    participant T9 as TIM9
    participant CB as HAL_TIM_PeriodElapsedCallback
    participant HSM as robot_hsm.c
    participant PID as pid.c
    participant ADC as adc.c
    participant IMU as mpu6500.c
    participant MM as mode_manager.c
    participant HW as TIM1 TIM5 I2C1 DMA1

    T9->>CB: ngắt update, mỗi 2 ms (APP_MAZE=1 và !TEST_OVR_ACTIVE())
    CB->>HSM: Robot_ISR_2ms_Update()
    Note over HSM,MM: Bước 1: cảm biến, lỗi, nút IR, zero gyro ISR
    HSM->>PID: Motor_Sensors_Tick() -> encoder TIM3/TIM2, tốc độ, odometry
    PID->>ADC: IR_Tick()
    HSM->>MM: MM_EncSlip_ISR(), MM_UI_Debounce_ISR(), MM_Still_Holding_ISR()
    HSM->>IMU: Gyro_Zero_ISR_Step() (nếu đang zero gyro)
    Note over HSM,PID: Bước 2: Robot_DecideNextState() (single writer -> HSM_Transition) rồi Trace_Log()
    opt nối cua xong cung (ST_CURVE_ARC + EVT_PHASE_DONE)
        HSM->>PID: Motion_LoadChainExit() -> ST_STRAIGHT_CRUISE
    end
    HSM->>HSM: Trace_Log(st0, evt0, cmd0, mres0) ghi vòng đệm 128 bản ghi (khi APP_MAZE_LOG=1 & FEAT_MAZE_LOG bật)
    Note over HSM,HW: Bước 3: Motor_Reflex_ISR()
    alt motor_output_enable = 0 (FEAT_MOTOR_OUTPUT tắt)
        HSM->>HW: Motor_SetPWM(0, 0) - thả trôi
    else trạng thái chạy PID hoặc ST_ALIGN_BACK_PUSH
        HSM->>PID: Motion_PID_Step_2ms() -> Motion_Update (+ Wall_FrameSlew, PostEdge_Update, Stop_Profile, Wall_CenterOffset, Wall_Avoid) + Ramp + Wheel_PID
        PID->>HW: Motor_SetPWM ghi CCR (kẹp +-3000)
    else trạng thái tĩnh / PAUSED / ERROR / BOOT
        HSM->>PID: Motion_BrakeHold() - reset PID, phanh giữ
    end
    Note over HSM,HW: Bước 4: đọc mẫu IMU kế tiếp
    HSM->>IMU: MPU6500_Tick()
    IMU->>HW: HAL_I2C_Mem_Read_DMA 14 byte từ thanh ghi 0x3B
    Note over HW,IMU: Khoảng 0.5 ms sau (I2C 300 kHz) DMA đọc xong
    HW->>IMU: HAL_I2C_MemRxCpltCallback
    IMU->>IMU: MPU6500_Process_Data với dt = imu_ticks x 2 ms
    IMU->>IMU: pitch roll, đứng yên, yaw, Lift_Update (LIFT_GATE_* khi tăng/hãm/cua mạnh) gọi Collision_Update
    opt bị nhấc hoặc va chạm
        IMU->>IMU: Lift_Lock - chỉ set robot_lifted = 1, imu_state, tắt PB15 (HSM xử lý ở chu kỳ TIM9 sau)
    end
```

## 2. Chọn MODE 2 bằng 2 lần che mắt IR trái

```mermaid
sequenceDiagram
    autonumber
    actor U as Người dùng
    participant ISR as Robot_ISR_2ms_Update
    participant MAIN as Robot_MainExecute
    participant MM as mode_manager.c
    participant FS as flash_storage.c
    participant MZ as solving_maze.c
    participant UART as USART1 HC-05

    U->>ISR: che mắt trái, adc_value 1 trên 3300 trong 30 ms
    ISR->>MM: MM_UI_Debounce_ISR -> EVT_UI_IR_PRESSED
    ISR->>ISR: ui_count = 1 -> ST_UI_BEEP_COUNT
    MAIN->>MM: MM_Beep_Press - 1 tiếng 250 ms
    U->>ISR: bỏ tay dưới 2700 rồi che lần 2
    ISR->>ISR: ui_count = 2 -> ST_UI_BEEP_COUNT
    MAIN->>MM: tiếng thứ 2, cách tiếng trước ít nhất 300 ms
    Note over ISR,MAIN: Còi im (CMD_MAIN_STEP_DONE) -> ST_UI_WAIT_WINDOW, đếm 3000 ms không che -> ST_UI_VALIDATE
    MAIN->>MM: MM_Mode_Validate(2) -> Flash_LoadMap
    MM->>FS: đọc bản ghi mới nhất
    FS-->>MM: FLASH_OK, cờ FLASH_MAP_HAS_PATH bật
    MM->>MZ: Maze_ImportMap, Maze_HasPath
    MZ-->>MM: hợp lệ
    MAIN->>UART: Che 2 lan - MODE 2 (chay nhanh + quay ve)
    MAIN->>ISR: CMD_UI_VALID -> ST_PREP_WAIT_SAFE
    Note over ISR: Bỏ tay + hết FAULT_LIFTED / IMU_UNCALIB + đứng yên liên tục 500 ms (tối đa 20 s)
    ISR->>ISR: Gyro_Zero_ISR_Begin -> ST_PREP_ZERO_GYRO
    Note over ISR: Gyro_Zero_ISR_Step xong (~0.5 s) -> EVT_GYRO_ZERO_DONE, Motion_SetOriginISR()
    ISR->>MAIN: ST_RUN_DECIDE
    MAIN->>MM: MM_Mode_Start(MODE_2) -> Maze_StartSpeedRun()
    MAIN->>UART: MODE 2 - chay nhanh toi dich
    MAIN->>MZ: Maze_OnEnterDecide -> Decide gửi lệnh chạy
```

## 3. Chạy thẳng, `Wall_Avoid`, đọc tường (115 mm) và cua cong nối tiếp

```mermaid
sequenceDiagram
    autonumber
    participant MZ as solving_maze.c luồng chính
    participant HSM as robot_hsm.c (Main & TIM9)
    participant PID as pid.c trong ngắt
    participant IR as adc.c

    MZ->>PID: Motion_SetProfile (MPROF_SEARCH dò / MPROF_RUN chạy nhanh)
    MZ->>HSM: Straight_Send (trừ 10 mm nếu tường trước đã biết) -> HW_Straight -> CMD_REQ_STRAIGHT
    HSM->>PID: Motion_LoadStraight(..., start_off_mm) -> ST_STRAIGHT_CRUISE
    loop mỗi 2 ms
        PID->>PID: Wall_FrameSlew xả dần wf_pending_deg (<= 0.12 độ/2 ms), PostEdge_Update đồng bộ cạnh mất tường, SideWallHold_Update chốt vách bên ô k (125-115 / 180-115 mm)
        PID->>PID: v = min(Stop_Profile, điểm hãm, trần động cơ, trần trước tường)
        PID->>PID: Wall_FrameUpdate (nếu dọc vách <= 70 mm) tích lũy wf_pending_deg
        PID->>PID: w = PD giữ hướng + Straight_HeadI + Wall_CenterOffset (vùng chết 10 mm) + Wall_Avoid (khe đo 30 mm), kẹp bám ngang khi v >= 200
    end
    MZ->>HSM: Maze_SenseWalls_OnStraight - HW_Traveled đạt k x 180 - 115 mm
    opt không phải MODE 2 (Phase_ReadOnlyMap = false)
        MZ->>PID: HW_SideWallHold(k) (dự phòng HW_Left/RightWallMed <= 80 mm), HW_FrontMM (< 200 mm)
        MZ->>MZ: Straight_SenseCell ghi cạnh chưa biết (bật plan_dirty)
    end
    MZ->>MZ: Straight_Replan: Dijkstra 3D (có cache), Plan_BestDir (ô đích khi dò map: Explore_PassGoal, không dừng)
    alt hướng tốt nhất vẫn đi thẳng
        MZ->>HSM: HW_Straight(want x 180 - 10*tường, slow mới) -> CMD_REQ_STRAIGHT
        HSM->>PID: Motion_UpdateStraight
    else rẽ trái hoặc phải tại ô k
        MZ->>HSM: HW_ChainCurve(dir, k x 180, m x 180, wide, emg, force) -> CMD_REQ_CURVE (chain_status = PENDING)
        HSM->>PID: Motion_ChainCurve (room >= -6.0 mm; force: không xét tốc độ) -> CHAIN_ACCEPTED, ST_CURVE_ENTRY
        PID->>PID: Curve_Update pha A: PostEdge_Update, kiểm tra mắt bên phía rẽ tại CURVE_SENSE_BEFORE_MM (<= 80 mm), Wall_Avoid khe 23 mm
        PID->>PID: Curve_Update pha B (ST_CURVE_ARC): khởi tạo y0 từ vách lưng (không có: 0), cung 140 mm (D = 81.8 mm) theo bảng hồ sơ
        PID->>HSM: hết cung -> EVT_PHASE_DONE
        HSM->>PID: Motion_LoadChainExit (chiếu ds_exit, PostEdge_Reset) -> ST_STRAIGHT_CRUISE hướng mới, cv_exits tăng
        MZ->>MZ: thấy HW_CurveExits đổi -> Straight_FromCorner, đoạn mới từ ô góc (ô 1 đọc bằng trung vị; phải rẽ ngay: cua khẩn cấp emg)
    else quay đầu hoặc tới ô đích (hoặc CHAIN_REFUSED)
        MZ->>HSM: HW_Straight(k x 180 - 10*tường, 0)
        PID->>PID: EVT_PHASE_DONE -> ST_STRAIGHT_BRAKE (<= 2.5 s) -> EVT_MOTION_DONE (sau 60 ms yên)
        HSM->>MZ: ST_RUN_DECIDE -> Maze_OnEnterDecide
    end
```

## 4. Ngõ cụt: dừng, (căn tường trước đã tắt), quay đầu và căn tường sau

```mermaid
sequenceDiagram
    autonumber
    participant MZ as solving_maze.c
    participant HSM as robot_hsm.c
    participant PID as pid.c trong ngắt
    participant IMU as mpu6500.c

    Note over MZ,HSM: Xe đã dừng ở tâm ô (ST_RUN_DECIDE, trừ 10 mm nếu tường trước đã biết), Decide chọn quay đầu
    opt chỉ khi MAZE_ALIGN_ON_FRONT_WALL != 0 (từ 01/12/2026 đã TẮT = 0) và tường trước đã biết / HW_FrontMM < 51 mm
        MZ->>HSM: Turn_Toward -> CMD_REQ_ALIGN_FRONT
        HSM->>PID: Motion_LoadAlignFront -> ST_ALIGN_FRONT_WALL (Hold_Update, tối đa 6 s)
        loop mỗi 2 ms tới khi xong hoặc hỏng
            PID->>PID: chỉnh khoảng cách về 25.5 mm (lùi nếu < 22 mm), đo r, quay thử 4 độ / quay chỉnh
            PID->>IMU: WS_ZERO đọc 250 mẫu Gz, Wall_SetHeading đặt lại yaw_angle
        end
        PID-->>HSM: EVT_MOTION_DONE -> ST_RUN_DECIDE
        HSM->>MZ: Maze_OnEnterDecide (ACT_ALIGN_FRONT)
    end
    MZ->>MZ: Uturn_Deg(): lệch ngang HW_LateralMM (>= 1 mm) hoặc so HW_LeftMM vs HW_RightMM, quay về phía rộng hơn (+180 / -180)
    MZ->>HSM: Pivot_Start(deg) -> CMD_REQ_PIVOT_180
    HSM->>PID: Motion_LoadPivot(deg) -> ST_PIVOT_UTURN_180 (tối đa 4 s)
    PID-->>HSM: EVT_MOTION_DONE -> ST_RUN_DECIDE
    HSM->>MZ: Maze_OnEnterDecide (ACT_PIVOT)
    opt MAZE_BACK_ALIGN_ON_UTURN = 1 và sau lưng có tường đã biết (FEAT_BACK_WALL_ALIGN=1)
        MZ->>HSM: CMD_REQ_ALIGN_BACK
        HSM->>PID: Motion_LoadAlignBack -> ST_ALIGN_BACK_PUSH (tối đa 6 s cho cả nhóm ALIGN)
        PID->>PID: BA_APPROACH lùi 80 mm/s (armed + >= 2 mm) -> chạm -> BA_PUSH ép hở vòng (EXTRA 400 trong 400 ms đầu) -> BA_SETTLE 80 ms
        PID->>HSM: EVT_PHASE_DONE (MRES_DONE)
        HSM->>PID: Motion_AlignBackSnap() đặt lại yaw_angle & heading_target nếu lệch >= 1.5 độ
        HSM->>IMU: Gyro_Zero_ISR_Begin -> ST_ALIGN_BACK_ZERO
        IMU-->>HSM: EVT_GYRO_ZERO_DONE -> Motion_AlignBackZeroDone
        HSM->>MZ: To_Decide(MRES_DONE) -> ST_RUN_DECIDE ngay tại -54 mm (11/12/2026, không qua ST_ALIGN_BACK_FWD)
        MZ->>MZ: Maze_OnEnterDecide (ACT_ALIGN_BACK): at_back_wall, đọc vách bên, Decide
        alt bước kế là đi thẳng (BackWall_CanGoStraight)
            MZ->>HSM: HW_Straight(..., start_off_mm = BACK_FWD_MM) -> đi luôn từ tường
        else quay / rẽ
            MZ->>HSM: ACT_BACK_TO_CENTER: HW_Straight 54 mm ra tâm ô -> ST_RUN_DECIDE -> Decide lại
        end
        Note over HSM,PID: Nhánh hỏng (MRES_NO_WALL / không áp phẳng) vẫn qua ST_ALIGN_BACK_FWD về tâm ô
    end
```

## 5. Bị nhấc giữa lượt chạy, tạm dừng và chạy tiếp

```mermaid
sequenceDiagram
    autonumber
    actor U as Người dùng
    participant IMU as Lift_Update trong callback I2C
    participant HSM as robot_hsm.c (TIM9 & Main)
    participant PID as pid.c
    participant MZ as solving_maze.c
    participant MM as mode_manager.c
    participant FS as flash_storage.c
    participant UART as USART1

    U->>IMU: nhấc xe - nghiêng, vz hoặc lật vượt ngưỡng liên tục 200 ms
    IMU->>IMU: Lift_Lock - chỉ set robot_lifted = 1, imu_state, LED PB15 tắt
    HSM->>HSM: TIM9 bước 1 bật FAULT_LIFTED -> bước 2 chuyển ST_PAUSE_SAVE
    HSM->>PID: TIM9 bước 3 Motor_Reflex_ISR gọi Motion_BrakeHold (ngắt PWM)
    HSM->>MZ: Main ST_PAUSE_SAVE: Maze_OnPauseRecordPose(prev_state)
    HSM->>UART: TAM DUNG - dat lai o x y mui huong ...
    opt run_mode != MODE_2
        HSM->>MM: MM_Save_Map(FLASH_SAVE_LIFTED) -> FS
    end
    HSM->>HSM: CMD_MAIN_STEP_DONE -> ST_PAUSE_WAIT_FLAT
    U->>U: đặt xe lại đúng ô và hướng đã in
    loop mỗi mẫu IMU
        IMU->>IMU: cửa sổ đặt xuống, cần yên liên tục 1 s
    end
    IMU->>IMU: offset gyro mới, yaw_angle = 0, robot_lifted = 0, LED PB15 bật
    HSM->>MM: hết FAULT_LIFTED (+ che IR nếu FEAT_AUTO_RESUME=0) -> MM_Still_Restart_ISR -> ST_PAUSE_HOLD_3S
    loop mỗi 2 ms trong TIM9
        HSM->>MM: MM_Still_Holding_ISR, động thì đếm lại
    end
    Note over HSM: Đứng im liên tục 3000 ms -> EVT_STILL_3S_DONE -> ST_PAUSE_RESUMING
    HSM->>UART: CHAY TIEP
    HSM->>PID: CMD_MAIN_STEP_DONE -> Motion_SetOriginISR() -> ST_RUN_DECIDE
    HSM->>MZ: Maze_OnResume -> Maze_OnEnterDecide (đọc lại tường, tính lại đường)
```

## 6. Lưu và đọc bản đồ Flash

```mermaid
sequenceDiagram
    autonumber
    participant HSM as robot_hsm.c
    participant MM as mode_manager.c
    participant FS as flash_storage.c
    participant HAL as HAL Flash
    participant MEM as Flash sector 7

    HSM->>MM: MM_Save_Map(reason) - kiểm tra FEAT_FLASH_AUTOSAVE
    MM->>MM: gom bản đồ (Maze_ExportMap), vị trí, giai đoạn, cờ
    MM->>FS: Flash_SaveMap
    FS->>MEM: Scan - ô trống đầu tiên, bản hợp lệ mới nhất
    FS->>FS: sequence = seq + 1, CRC-32 của 276 byte đầu
    FS->>HAL: HAL_FLASH_Unlock, xóa cờ lỗi
    alt hết ô trống hoặc FLASH_ERASE_EVERY_SAVE = 1
        FS->>HAL: HAL_FLASHEx_Erase sector 7, khoảng 1-2 s, CPU ngừng đọc lệnh
        FS->>FS: ô = 0
    end
    loop 70 word
        FS->>HAL: HAL_FLASH_Program kiểu WORD
    end
    FS->>HAL: HAL_FLASH_Lock
    FS->>FS: Flash_FlushDataCache
    FS->>MEM: memcmp 288 byte (FlashMapData v2)
    FS-->>MM: FLASH_OK hoặc mã lỗi
    MM->>MM: MM_Print LUU FLASH ... kết quả

    HSM->>MM: MM_Mode_Validate(1/2) tại ST_UI_VALIDATE
    MM->>FS: Flash_LoadMap
    FS->>MEM: Scan rồi dò ngược kiểm tra magic, version, size, CRC
    FS-->>MM: FLASH_OK kèm bản ghi, hoặc FLASH_EMPTY
```

## 7. Máy tính xin bản đồ

```mermaid
sequenceDiagram
    autonumber
    participant GUI as maze_viewer.py giao diện
    participant SW as SerialWorker
    participant BT as HC-05 COM8
    participant HSM as robot_hsm.c
    participant MZ as solving_maze.c

    GUI->>SW: cmd_q connect hoặc request
    loop mỗi 3 s khi chưa có bản đồ hợp lệ
        SW->>BT: ghi ký tự M, timeout ghi 1 s
    end
    BT->>HSM: ký tự vào USART1 DR
    Note over HSM: Chỉ khi ST_IDLE_READY và FEAT_UART_TELEMETRY bật
    HSM->>HSM: UART_TryRead trả ký tự >= 0
    HSM->>MZ: Maze_SendMap
    MZ->>BT: MAZE_BEGIN, STATE (0..11), ROBOT, STATS, 16 dòng ROW, MAZE_END kèm tổng
    BT->>SW: các dòng chữ, khoảng 800 byte trong khoảng 1 s
    SW->>SW: parse_dump, so tổng byte mod 65536
    alt tổng đúng
        SW->>GUI: evt_q map
        GUI->>GUI: vẽ bản đồ, save_log vào maze/logs
    else tổng sai hoặc thiếu dòng
        SW->>GUI: evt_q log - bản đồ lỗi, xin lại
        SW->>BT: ghi M ngay
    end
```

## 8. Lỗi khi chạy: ghi vết cờ HSM và gửi `#TRACE_BEGIN … #TRACE_END` (mới 01/12/2026)

```mermaid
sequenceDiagram
    autonumber
    participant ISR as Robot_ISR_2ms_Update
    participant HSM as robot_hsm.c Main
    participant MM as mode_manager.c
    participant FS as flash_storage.c
    participant MZ as solving_maze.c
    participant UART as USART1 HC-05
    participant SW as maze_viewer.py SerialWorker

    loop mỗi 2 ms trong lúc chạy (trace_frozen = 0)
        ISR->>ISR: Robot_DecideNextState()
        opt (evt0 | cmd0) != 0 hoặc fault_flags đổi hoặc trạng thái đổi
            ISR->>ISR: Trace_Log ghi HsmTraceRec vào trace_buf[128]
        end
    end
    Note over ISR: Phát hiện lỗi (vd ST_STRAIGHT_BRAKE quá 2500 ms -> FAULT_MOTION_TIMEOUT, hoặc ERR_NO_PATH)
    ISR->>ISR: HSM_Transition(ST_ERR_LOG_SAVE), bước 3 Motion_BrakeHold()
    HSM->>UART: UART_Print("LOI: ...")
    opt err_code != ERR_UI_INVALID và FEAT_UART_TELEMETRY bật
        HSM->>HSM: Trace_Dump() đặt trace_frozen = 1
        HSM->>UART: in tối đa 64 bản ghi (#TRACE_BEGIN ... #TRACE_END, ~4 s ở 9600 baud)
        UART->>SW: dòng vết cờ -> evt_q log ("xe> ...") -> save_trace() lưu maze/logs/trace_*.txt
        HSM->>HSM: đặt lại trace_frozen = 0
    end
    opt run_active = true
        opt run_mode != MODE_2
            HSM->>MM: MM_Save_Map(FLASH_SAVE_ERROR) -> Flash_SaveMap (FS)
        end
        HSM->>MZ: Maze_SendMap() -> UART (#MAZE_BEGIN ... #MAZE_END)
    end
    HSM->>ISR: CMD_MAIN_STEP_DONE -> ST_ERR_ALARM_BEEP (MM_Beep_Error 3 tiếng) -> ST_IDLE_READY
```

---

## 9. MODE 2 chạy nhanh chéo $45^\circ$ & 7+1 cung $C^2$ qua hàng đợi `run_queue[]` (mới 09/12/2026)

Khi `MAZE_DIAG_SPEEDRUN = 1` và `FEAT_SMOOTH_CURVE` bật, toàn bộ hành trình xuất phát → đích được biên dịch trước một lần lúc xe đứng yên rồi nạp nối tiếp **ngay trong ngắt TIM9 2 ms** (0 ms trễ luồng chính, không có `CHAIN_REFUSED`):

```mermaid
sequenceDiagram
    autonumber
    participant Main as Robot_MainExecute (ST_RUN_DECIDE)
    participant MZ as solving_maze.c
    participant ISR as Robot_DecideNextState (TIM9 2ms)
    participant PID as pid.c (Motion_Update)

    Main->>MZ: MM_Mode_Start(MODE_2) -> Maze_StartSpeedRun()
    MZ->>MZ: Edge_Dijkstra_Plan() (3072 trạng thái cạnh) -> run_queue[0..N-1]
    MZ->>MZ: RunQueue_FinalizeSpeeds() (Backward Speed Pass)
    Main->>MZ: Maze_OnEnterDecide() -> Motion_SetProfile(MPROF_RUN)
    MZ->>ISR: Robot_SetCmd(CMD_REQ_RUN_QUEUE) (act = ACT_RUN_QUEUE)

    ISR->>ISR: Arbiter_DispatchQueueSeg(0) -> HSM_Transition(ST_STRAIGHT_CRUISE)
    ISR->>PID: Motion_LoadQueueStraight(dist0, 2000, v_end0, is_diag=0, front_ref)

    loop từng đoạn trong run_queue[0..N-2] (trong ngắt TIM9, không chờ Main)
        PID->>ISR: remaining <= 0 (CRUISE) hoặc s >= cv_L (C_ARC) -> EVT_PHASE_DONE
        ISR->>ISR: Arbiter_DispatchQueueSeg(++rq_idx)
        alt phần tử kế là RSEG_ARC (SD45/DS45/SD135/DS135/DD90/SS90/SS180/WIDE)
            ISR->>PID: Motion_LoadQueueArc(type, dir, v_turn) + y0 -> ST_CURVE_ARC
        else phần tử kế là RSEG_STRAIGHT (is_diag=1 chéo 45° hoặc 0 vuông góc)
            ISR->>PID: Motion_LoadQueueStraight(dist, 2000, v_end, is_diag, front_ref) -> ST_STRAIGHT_CRUISE
            Note over PID: front_ref > 0 (trước cung SS90 / SS180 / SD135, có tường trước): FrontFix dời gốc đoạn ở 4 mm cuối
        end
    end

    Note over PID: Đoạn cuối run_queue[N-1] (stop_end=1): hãm về tâm ô đích
    PID->>ISR: EVT_PHASE_DONE -> ST_STRAIGHT_BRAKE -> EVT_MOTION_DONE -> ST_RUN_DECIDE
    Note over ISR: HSM_Transition() tự xóa rq_active = 0 và gọi Motion_QueueResetISR()
    Main->>MZ: Maze_OnEnterDecide(MRES_DONE) -> CMD_REQ_GOAL_BEEP -> Maze_StartReturn() (4 hướng MPROF_SEARCH)
```
