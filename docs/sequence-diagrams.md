# Sơ đồ trình tự

Các sơ đồ thể hiện thứ tự tương tác giữa phần cứng, ngắt, các module và máy tính trong những kịch bản chính. Mỗi sơ đồ
khớp với code đã mô tả ở [business-flows.md](business-flows.md) và [function-reference.md](function-reference.md).

## 1. Một chu kỳ ngắt 2 ms và callback IMU

```mermaid
sequenceDiagram
    autonumber
    participant T9 as TIM9
    participant CB as HAL_TIM_PeriodElapsedCallback
    participant PID as pid.c
    participant ADC as adc.c
    participant IMU as mpu6500.c
    participant MM as mode_manager.c
    participant HW as TIM1 TIM5 I2C1 DMA1

    T9->>CB: ngắt update, mỗi 2 ms
    CB->>PID: Motor_Speed_Tick()
    PID->>PID: delta encoder TIM3 và TIM2
    PID->>PID: Motor_Speed_Control - tốc độ lọc, quãng đường, odometry
    PID->>ADC: IR_Tick()
    PID->>PID: lưới an toàn - bị nhấc mà còn lệnh thì Motion_OnLifted
    PID->>PID: Motion_Update - v và w theo chế độ, ghi target_speed
    alt motor_pid_enable = 1
        PID->>PID: Ramp, Wheel_PID
        PID->>HW: Motor_SetPWM ghi CCR
    else motor_pid_enable = 0
        PID->>PID: reset PID, chỉ phanh 1 lần lúc vừa tắt
    end
    CB->>IMU: MPU6500_Tick()
    IMU->>HW: HAL_I2C_Mem_Read_DMA 14 byte từ thanh ghi 0x3B
    CB->>MM: Check_Robot_Picked_Up()
    MM-->>CB: PICKUP_BY_x hoặc 0
    Note over HW,IMU: Khoảng 0.5 ms sau (ước lượng theo I2C 300 kHz) DMA đọc xong
    HW->>IMU: HAL_I2C_MemRxCpltCallback
    IMU->>IMU: MPU6500_Process_Data với dt = imu_ticks x 2 ms
    IMU->>IMU: pitch roll, đứng yên, yaw, Lift_Update gọi Collision_Update
    opt bị nhấc hoặc va chạm
        IMU->>PID: Lift_Lock gọi Motion_OnLifted, Motor_Stop
    end
```

## 2. Chọn MODE 2 bằng 2 lần che mắt IR trái

```mermaid
sequenceDiagram
    autonumber
    actor U as Người dùng
    participant MM as ModeManager_Update
    participant BZ as Còi PB8
    participant FS as flash_storage.c
    participant MZ as solving_maze.c
    participant IMU as mpu6500.c
    participant UART as USART1 HC-05

    U->>MM: che mắt trái, adc_value 1 trên 2000 trong 30 ms
    MM->>BZ: Beep_Press - 1 tiếng 250 ms
    MM->>MM: ui_count = 1, STATE_UI_BEEP
    U->>MM: bỏ tay dưới 1500 rồi che lần 2
    MM->>BZ: tiếng thứ 2, cách tiếng trước ít nhất 300 ms
    MM->>MM: ui_count = 2
    Note over MM: Còi im, STATE_UI_WINDOW, đếm 3000 ms không che
    MM->>FS: Check_Mode MODE_2 gọi Flash_LoadMap
    FS-->>MM: FLASH_OK, cờ FLASH_MAP_HAS_PATH bật
    MM->>MZ: Maze_ImportMap, Maze_HasPath
    MZ-->>MM: hợp lệ
    MM->>UART: Che 2 lan - MODE 2 chay nhanh + quay ve
    MM->>MM: STATE_START
    Note over MM: Chờ đủ 500 ms, tay đã rời mắt trái, robot_lifted = 0, còi im
    MM->>IMU: MPU6500_ZeroGyroZ_Start rồi Poll khoảng 0.5 s
    IMU-->>MM: kết quả bất kỳ khác GYRO_ZERO_RUNNING
    MM->>MZ: Maze_StartSpeedRun
    MZ-->>MM: true
    MM->>UART: MODE 2 - chay nhanh toi dich
    MM->>MM: STATE_MODE2_RUN, mỗi vòng lặp gọi Maze_Step
```

## 3. Chạy thẳng, đọc tường và cua cong nối tiếp

```mermaid
sequenceDiagram
    autonumber
    participant MZ as solving_maze.c luồng chính
    participant API as pid.c API
    participant ISR as Motion_Update trong ngắt
    participant IR as adc.c

    MZ->>API: Move_Straight_Begin n x 180 mm, tốc độ giai đoạn
    MZ->>API: Move_Straight_SetSlowPoint - giữ tốc độ vào cua nếu ô kế chưa biết tường trước
    loop mỗi 2 ms
        ISR->>ISR: v = min của profile, điểm hãm, trần động cơ, trần trước tường
    end
    MZ->>API: Move_Straight_Traveled đạt k x 180 - 90 mm
    MZ->>IR: HW_LeftWall, HW_RightWall, HW_FrontIR
    MZ->>MZ: Straight_SenseCell ghi cạnh chưa biết, Flood_Fill, Plan_BestDir
    alt hướng tốt nhất vẫn đi thẳng
        MZ->>API: Move_Straight_SetTarget k + m ô, SetSlowPoint mới
    else rẽ trái hoặc phải tại ô k
        MZ->>API: Move_Straight_ChainTurn dir, k x 180, m x 180
        API->>ISR: tắt ngắt, motion_mode = MOTION_CURVE cùng gốc quãng đường
        ISR->>ISR: Curve_Update pha A, kiểm tra mắt bên phía rẽ
        ISR->>ISR: pha B, cung 140 mm, vận tốc theo bảng 335 - 243 - 335
        ISR->>ISR: Curve_ChainExit - MOTION_STRAIGHT hướng mới, cv_exits tăng
        MZ->>API: Motion_CurveExits khác giá trị lúc nối
        MZ->>MZ: Straight_FromCorner - đoạn mới gốc tại ô góc, Straight_SetSlow
    else quay đầu hoặc tới ô đích
        MZ->>API: Move_Straight_SetTarget k x 180 mm
        ISR->>ISR: hãm và dừng ở tâm ô k, MOTION_OK sau 60 ms đứng yên
        MZ->>API: Motion_Status = DONE
        MZ->>MZ: Straight_Finish, DECIDE_PATH
    end
```

## 4. Ngõ cụt: dừng, căn tường, quay đầu

```mermaid
sequenceDiagram
    autonumber
    participant MZ as solving_maze.c
    participant API as pid.c API
    participant HOLD as Hold_Update trong ngắt
    participant IMU as mpu6500.c

    Note over MZ: Xe đã dừng ở tâm ô, DECIDE_PATH chọn quay đầu
    MZ->>MZ: Turn_Toward - tường trước đã biết hoặc HW_FrontIR trên 400
    MZ->>API: Wall_Align_Begin
    API->>HOLD: MOTION_HOLD, ws = WS_IDLE, ws_force = 1
    loop mỗi 2 ms tới khi xong, hỏng hoặc quá 2500 ms
        HOLD->>HOLD: chỉnh khoảng cách về khoảng 1700
        HOLD->>HOLD: đo r trung bình 25 mẫu, quay thử 4 độ nếu chưa biết g
        HOLD->>HOLD: quay chỉnh -r chia g, đo lại
        HOLD->>IMU: WS_ZERO đọc 250 mẫu Gz mới
        HOLD->>IMU: Wall_SetHeading đặt lại yaw_angle
    end
    MZ->>API: Wall_Align_Poll
    API-->>MZ: WALL_ALIGN_OK hoặc WALL_ALIGN_FAILED
    MZ->>API: Turn_Angle_Begin 180
    loop tới khi Motion_Status khác RUNNING, tối đa 4000 ms
        MZ->>API: Motion_Status
    end
    MZ->>MZ: rob_h = hướng ngược lại, DECIDE_PATH
```

## 5. Bị nhấc giữa lượt chạy, tạm dừng và chạy tiếp

```mermaid
sequenceDiagram
    autonumber
    actor U as Người dùng
    participant IMU as Lift_Update trong callback I2C
    participant PID as pid.c
    participant MM as ModeManager_Update
    participant MZ as solving_maze.c
    participant FS as flash_storage.c
    participant UART as USART1

    U->>IMU: nhấc xe - nghiêng, vz hoặc lật vượt ngưỡng liên tục 200 ms
    IMU->>IMU: Lift_Lock - robot_lifted = 1, LED PB15 tắt
    IMU->>PID: Motion_OnLifted - MOTION_LIFTED, Motor_Stop
    MM->>MM: thấy robot_lifted khi đang chạy
    MM->>MZ: Maze_Pause - chốt ô và hướng
    MM->>UART: TAM DUNG - dat lai o x y mui huong ...
    MM->>FS: Save_Map FLASH_SAVE_LIFTED
    MM->>MM: Still_Restart, STATE_PAUSED
    U->>U: đặt xe lại đúng ô và hướng đã in
    loop mỗi mẫu IMU
        IMU->>IMU: cửa sổ đặt xuống, cần yên liên tục 1 s
    end
    IMU->>IMU: offset gyro mới, yaw_angle = 0, robot_lifted = 0, LED PB15 bật
    IMU->>PID: Motion_OnPlaced - hướng đích = hướng lúc đặt
    loop mỗi vòng lặp
        MM->>MM: Still_Holding, động thì đếm lại
    end
    Note over MM: Đứng im liên tục 3000 ms và robot_lifted = 0
    MM->>MZ: Maze_Resume - DECIDE_PATH
    MM->>UART: CHAY TIEP
    MM->>MM: quay lại trạng thái đang chạy dở
```

## 6. Lưu và đọc bản đồ Flash

```mermaid
sequenceDiagram
    autonumber
    participant MM as mode_manager.c
    participant FS as flash_storage.c
    participant HAL as HAL Flash
    participant MEM as Flash sector 7

    MM->>MM: Save_Map - Motor_Stop, gom bản đồ, vị trí, giai đoạn, cờ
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
    FS->>MEM: memcmp 280 byte
    FS-->>MM: FLASH_OK hoặc mã lỗi
    MM->>MM: in LUU FLASH ... kết quả

    MM->>FS: Flash_LoadMap - lúc Check_Mode của MODE 1 hoặc 2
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
    participant MM as mode_manager.c
    participant MZ as solving_maze.c

    GUI->>SW: cmd_q connect hoặc request
    loop mỗi 3 s khi chưa có bản đồ hợp lệ
        SW->>BT: ghi ký tự M, timeout ghi 1 s
    end
    BT->>MM: ký tự vào USART1 DR
    Note over MM: Chỉ khi STATE_IDLE - Serve_MapRequest
    MM->>MM: UART_TryRead trả ký tự
    MM->>MZ: Maze_SendMap
    MZ->>BT: MAZE_BEGIN, STATE, ROBOT, STATS, 16 dòng ROW, MAZE_END kèm tổng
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
