# Hoạt động của xe khi giải mê cung – hàm nào dùng khi nào

Tài liệu này trả lời hai câu hỏi: khi giải mê cung **xe làm gì theo thứ tự nào**, và **ở mỗi bước hàm nào được gọi**.
Chi tiết từng hàm (tham số, giá trị trả về) xem [function-reference.md](function-reference.md); các máy trạng thái đầy đủ
xem [business-flows.md](business-flows.md). Mọi tên hàm, trạng thái và số liệu lấy từ code hiện tại (xem phạm vi ở
[README.md](README.md)).

## 1. Ba tầng và nguyên tắc chia việc

```mermaid
flowchart TD
    subgraph MAINLOOP["Luồng chính: while 1 trong main.c, chỉ QUYẾT ĐỊNH, không chờ"]
        MMU["ModeManager_Update: chọn mode, lưu Flash, tạm dừng, còi"]
        MST["Maze_Step: bản đồ, flood fill, chọn đường, ra lệnh chuyển động"]
        MMU --> MST
    end
    subgraph TIM9ISR["Ngắt TIM9 mỗi 2 ms: THI HÀNH lệnh"]
        MSC["Motor_Speed_Control: encoder, IR_Tick"]
        MUP["Motion_Update: đi thẳng, cua, quay, giữ hướng"]
        PIDW["Ramp, Wheel_PID, Motor_SetPWM"]
        MSC --> MUP --> PIDW
    end
    subgraph I2CCB["Callback I2C sau mỗi mẫu IMU: AN TOÀN"]
        LUP["Lift_Update: nhấc xe, đặt xuống"]
        COLU["Collision_Update: va chạm"]
        LUP --> COLU
    end
    MST -->|"Move_Straight_Begin, SetTarget, SetSlowPoint, ChainTurn, Turn_Angle_Begin, Wall_Align_Begin"| MUP
    MUP -->|"Motion_Status, Move_Straight_Traveled, Motion_CurveExits"| MST
    COLU -->|"trả 1"| LLK["Lift_Lock: robot_lifted = 1, Motion_OnLifted hủy lệnh và gọi Motor_Stop"]
    LUP --> LLK
    LLK -->|"ModeManager_Update thấy robot_lifted"| MMU
    PIDW --> MOTOR["Động cơ"]
```

- **Luồng chính** chỉ ra lệnh rồi trả về ngay. Mỗi vòng `while(1)` gọi `ModeManager_Update()` một lần; khi đang chạy, hàm
  này gọi `Maze_Step()` một lần. Mọi hàm chuyển động dùng ở đây là loại "bắt đầu rồi theo dõi" (`*_Begin`, `*_Poll`,
  `Motion_Status`), không hàm nào chờ xe chạy xong.
- **Ngắt TIM9** (2 ms) mới là nơi tính vận tốc từng bánh theo lệnh đang chạy (`Motion_Update`) và xuất PWM. Lệnh đổi giữa
  chừng (kéo dài đoạn thẳng, đặt điểm hãm, nối cua) có hiệu lực ở chu kỳ 2 ms kế tiếp.
- **Callback I2C** (sau mỗi mẫu IMU, ~2 ms) giám sát nhấc xe và va chạm. Phát hiện → `Lift_Lock` khóa động cơ ngay trong
  ngắt; luồng chính chỉ biết qua cờ `robot_lifted` ở lần `ModeManager_Update` sau.
- **Vì sao luồng chính phải nhanh:** quyết định cua được đưa ra ở điểm đọc ô góc, chỉ 8,2 mm trước đầu cung. Ở 334 mm/s,
  quãng đó còn 24,5 ms. Nếu vòng lặp bị chặn lâu hơn (ví dụ in UART khi đang chạy), xe lỡ nối cua và phải dừng, quay tại chỗ.

## 2. Một lượt chạy từ bật nguồn tới xong

```mermaid
flowchart TD
    BOOT["Bật nguồn: ADC_IR_Start, Motor_Init, bật TIM9, ADC_IR_EmittersOn, MPU6500_Setup"] --> MINIT["ModeManager_Init: in lỗi IMU / động cơ nếu có, Flash_LoadMap để in, Enter_Idle"]
    MINIT --> IDLE["STATE_IDLE: Motor_Stop, Serve_MapRequest nếu PC gửi 1 ký tự"]
    IDLE -->|"che mắt IR trái: UI_Pressed"| UIB["STATE_UI_BEEP / UI_WINDOW: Beep_Press mỗi lần che"]
    UIB -->|"3 s không che"| SELM["Select_Mode, Check_Mode: IMU, động cơ, Flash, Maze_ImportMap, Maze_HasPath"]
    SELM -->|"không hợp lệ"| ERRS["In KHONG CHAY, 3 bíp, về IDLE"]
    SELM -->|"hợp lệ"| STARTS["STATE_START: chờ 0,5 s, Start_WaitReason rỗng, còi tắt, rồi MPU6500_ZeroGyroZ_Start, Poll"]
    STARTS -->|"chờ quá 20 s: KHONG CHAY"| ERRS
    STARTS -->|"MODE 1"| M1["Start_Mode1: Maze_StartContinue 0 0 Bắc"]
    STARTS -->|"MODE 3"| M3["Start_Mode3: Maze_Init, Save_Map NEW"]
    STARTS -->|"MODE 2"| M2["Start_Mode2: Maze_StartSpeedRun"]
    M1 --> EXPL["STATE_EXPLORE: Maze_Step mỗi vòng"]
    M3 --> EXPL
    EXPL -->|"MAZE_STATE_CHECKPOINT: chạm đích"| CKP["Save_Map GOAL, Maze_CheckpointDone"]
    CKP --> EXPL
    EXPL -->|"MAZE_STATE_FINISHED: về 0 0 nhìn Bắc"| FIN1["Save_Map EXPLORED, Maze_SendMap, Enter_Idle"]
    M2 --> RUN2["STATE_MODE2_RUN: Maze_Step"]
    RUN2 -->|"FINISHED tại đích"| GB["STATE_GOAL_BEEP: còi 2 nhịp"]
    GB --> RET["Maze_StartReturn, STATE_RETURN_HOME: Maze_Step"]
    RET -->|"FINISHED tại 0 0"| FIN2["Maze_SendMap, Enter_Idle"]
    EXPL -->|"MAZE_STATE_ERROR"| ERRR["Enter_Error: in LOI, Save_Map ERROR, Maze_SendMap, 3 bíp"]
    RUN2 -->|"ERROR"| ERRR
    RET -->|"ERROR"| ERRR
    FIN1 --> IDLE
    FIN2 --> IDLE
    ERRS --> IDLE
    ERRR --> IDLE
```

| Bước | Hàm Mode Manager | Hàm giải mê cung | Chuyển động / phần cứng |
| :--- | :--- | :--- | :--- |
| Bật nguồn | `ModeManager_Init` | — | `MPU6500_Setup` (hiệu chỉnh gyro, xe phải nằm yên) |
| Chọn mode | `UI_Pressed`, `Beep_Press`, `Select_Mode`, `Check_Mode` | `Maze_ImportMap`, `Maze_HasPath` (MODE 1 / 2) | `Flash_LoadMap` |
| Chuẩn bị chạy | `State_Start`, `Start_WaitReason` (xe chưa nằm yên / tay còn che mắt trái; từ 3 s in "CHO CHAY" mỗi 3 s) | — | `MPU6500_ZeroGyroZ_Start` / `Poll` (~0,5 s, xe đứng yên) |
| Bắt đầu | `Start_Mode1/2/3` | `Maze_StartContinue` / `Maze_StartSpeedRun` / `Maze_Init` | `Motion_SetOrigin` (hướng hiện tại = Bắc của bản đồ) |
| Đang chạy | `ModeManager_Update` (kiểm tra `robot_lifted` trước) | `Maze_Step` | xem mục 3–5 |
| Chạm đích lúc dò | `Save_Map(FLASH_SAVE_GOAL)` | `MAZE_STATE_CHECKPOINT` → `Maze_CheckpointDone` | xe đã phanh (`Motor_Stop`) |
| Xong | `Save_Map`, `Enter_Idle` | `Maze_SendMap` | `Motor_Stop` |
| MODE 2 tới đích | còi đích | `Maze_StartReturn` (quay 180° rồi về) | — |

## 3. Vòng giải mê cung: `Maze_Step` và các trạng thái

`Maze_Step()` chỉ gọi đúng một hàm theo trạng thái hiện tại rồi trả trạng thái mới:

```mermaid
flowchart TD
    STEP["Maze_Step"] --> SW{"maze_state"}
    SW -->|"DECIDE_PATH"| DEC["State_DecidePath: xe đứng ở tâm ô"]
    SW -->|"MOVE_STRAIGHT"| MOV["State_MoveStraight: đang chạy thẳng hoặc đang cua nối"]
    SW -->|"TURN_LEFT, TURN_RIGHT, U_TURN"| TRN["State_Turn: quay tại chỗ 90 hoặc 180"]
    SW -->|"ALIGN"| ALN["State_Align: căn tường trước trước khi quay đầu"]
    SW -->|"CHECKPOINT, PAUSED, FINISHED, ERROR"| WAITS["Không làm gì: chờ Mode Manager"]
    DEC -->|"đi thẳng"| STS["Straight_Start: Move_Straight_Begin n x 180, Straight_SetSlow"]
    STS --> MOV
    DEC -->|"rẽ hoặc quay đầu tại chỗ"| TTW["Turn_Toward"]
    TTW -->|"quay đầu, trước mặt có tường"| ALN
    TTW --> TRN
    ALN -->|"Wall_Align_Poll xong, kể cả thất bại"| TRN
    TRN -->|"Motion_Status DONE"| DEC
    MOV -->|"dừng ở tâm ô: Straight_Finish"| DEC
    MOV -->|"cua bị chặn / tường trước: Curve_Finish"| DEC
    DEC -->|"tới ô đích khi dò map"| CKPT["CHECKPOINT"]
    DEC -->|"xong giai đoạn cuối"| FINS["FINISHED"]
    MOV -->|"FAIL: Motion_Failed, hoặc quá giờ"| ERRP["ERROR, riêng Motion_Failed lúc xe đang bị nhấc thì PAUSED"]
    TRN -->|"FAIL, hoặc quá 4 s"| ERRP
```

| Trạng thái | Hàm xử lý | Gọi xuống `pid.c` (qua `HW_*`) | Xong thì sang |
| :--- | :--- | :--- | :--- |
| `DECIDE_PATH` | `State_DecidePath`: đọc tường ô hiện tại, `Phase_Advance` nếu tới đích giai đoạn, `Flood_Fill`, `Plan_BestDir` | `IR_*_Filt` (đọc tường), `Motor_Stop` (khi chạm đích), `Motor_SetSpeed(0,0)` (khi xong) | `MOVE_STRAIGHT` / `TURN_*` / `ALIGN` / `CHECKPOINT` / `FINISHED` / `ERROR` |
| `MOVE_STRAIGHT` | `State_MoveStraight` (mục 4) | `Move_Straight_Traveled`, `Motion_Status`, `Move_Straight_SetTarget`, `Move_Straight_SetSlowPoint`, `Move_Straight_ChainTurn`, `Motion_CurveExits` | `DECIDE_PATH` (đã dừng) hoặc ở lại (đang chạy, kể cả sau cua) |
| `TURN_LEFT` / `TURN_RIGHT` / `U_TURN` | `State_Turn(±90 / 180)` | `Turn_Angle_Begin` (lần đầu), `Motion_Status` (các lần sau) | `DECIDE_PATH` |
| `ALIGN` | `State_Align` | `Wall_Align_Begin`, `Wall_Align_Poll` | trạng thái quay đã chọn (`align_next`) |
| `CHECKPOINT` | — (chờ `Maze_CheckpointDone`) | — | `DECIDE_PATH` |
| `PAUSED` | — (chờ `Maze_Resume`) | — | `DECIDE_PATH` |

Quy tắc chọn hướng trong `State_DecidePath` (sau khi đọc tường, xe đứng yên ở tâm ô):
- `Plan_BestDir` = hướng đang nhìn → `Straight_Start(Plan_StraightCells(...))`: **một lệnh** đi hết mọi ô thẳng phía trước.
- `Plan_BestDir` = trái / phải / sau → `Turn_Toward(d)` → quay tại chỗ. Lúc chạy bình thường chỉ gặp **quay đầu** (ngõ cụt,
  hoặc flood fill thấy quay lại ngắn hơn); quay 90° tại chỗ chỉ còn khi xe đã đứng ở ô góc (sau khi chạm đích, cua bị
  chặn, lỡ nối cua, sau tạm dừng).
- Không có hướng nào → `ERROR` ("không còn đường").

## 4. Trong một đoạn thẳng: việc xảy ra ở từng ô

Ví dụ: xe đứng ở tâm ô 0, `Straight_Start(3)` ra lệnh đi 540 mm. s = quãng đã đi tính từ tâm ô 0.

```
s (mm):   0          90         180        270        360        450        540
          |----------|----------|----------|----------|----------|----------|
       tâm ô 0   ĐỌC ô 1     tâm ô 1   ĐỌC ô 2     tâm ô 2   ĐỌC ô 3     tâm ô 3
                 (biên 0|1)            (biên 1|2)            (biên 2|3)
```

Mỗi lần `State_MoveStraight` được gọi:

```mermaid
flowchart TD
    A0{"st_curving: đang cua nối?"} -->|"có"| A1{"Motion_CurveExits đổi?"}
    A1 -->|"có: vừa ra khỏi cung"| A2["Straight_FromCorner: đoạn thẳng mới từ ô góc, Flood_Fill, Straight_SetSlow"]
    A1 -->|"không, Motion_Status khác RUNNING"| A3["Curve_Finish: chặn / tường trước / hỏng"]
    A1 -->|"không, vẫn chạy"| A4["Chờ, cua quá 4 s thì ERROR"]
    A0 -->|"không"| B1{"Move_Straight_Traveled >= k x 180 - 90?"}
    A2 --> B1
    B1 -->|"có"| B2["Straight_SenseCell k: đọc vách trái, phải và tường trước của ô k, chỉ ghi cạnh chưa biết"]
    B2 --> B3["Straight_Replan k: Flood_Fill, Plan_BestDir tại ô k"]
    B3 -->|"vẫn đi thẳng"| B4["want = k + Plan_StraightCells: Move_Straight_SetTarget nếu khác"]
    B3 -->|"rẽ trái / phải"| B5["Straight_ChainTurn: Move_Straight_ChainTurn"]
    B5 -->|"nhận"| B6["st_curving = true: ngắt tự cua rồi đi thẳng tiếp"]
    B5 -->|"từ chối: không kịp hãm"| B7["want = k: Move_Straight_SetTarget k x 180, dừng ở tâm ô k"]
    B3 -->|"quay đầu / tới đích"| B7
    B4 --> B8["Straight_SetSlow: Move_Straight_SetSlowPoint tới tốc độ vào cua ở ô có thể phải rẽ"]
    B7 --> B8
    B8 --> B1
    B1 -->|"chưa"| C1{"Motion_Status"}
    C1 -->|"DONE / WALL / FAIL"| C2["Straight_Finish: làm tròn ô, WALL thì ghi tường trước, FAIL thì Motion_Failed, còn lại sang DECIDE_PATH"]
    C1 -->|"RUNNING"| C3["Chờ, quá giờ đoạn thẳng thì ERROR"]
```

Các mốc trên đường đi của một cua nối tiếp (ô góc = ô k, tính từ tâm ô k):

| Vị trí trục bánh | Sự kiện | Hàm |
| :--- | :--- | :--- |
| Trước điểm đọc | Xe hãm về tốc độ vào cua ~335 mm/s nếu ô k có thể phải rẽ | `Move_Straight_SetSlowPoint` (đặt từ lần tính lại trước) |
| −90 mm (biên ô) | Đọc tường ô k, tính lại, quyết định rẽ. Nối cua bị từ chối nếu còn < 2 mm tới đầu cung hoặc xe quá nhanh để hãm về tốc độ vào cua | `Straight_SenseCell`, `Straight_Replan`, `Move_Straight_ChainTurn` |
| Chu kỳ 2 ms kế tiếp (trước đầu cung ≤ 8,2 mm) | Ngắt kiểm tra mắt bên phía rẽ còn trống (khi `wall_guard` bật); có tường thì hủy cua, dừng ở tâm ô k | `Curve_Update` pha A (trong ngắt) |
| −81,8 → +81,8 mm (dọc đường cong 140 mm) | Cung 90°: vận tốc theo bảng, 335 → 243 ở giữa → 335 | `Curve_Update` pha B, `Curve_ArcSpeed` |
| +81,8 mm trên hướng mới | Hết cung: ngắt tự chuyển sang đi thẳng, gốc quãng đường = tâm ô góc, giữ tốc độ cuối cung tới khi luồng chính đặt điểm hãm mới | `Curve_ChainExit`, `Motion_CurveExits` tăng |
| Lần `Maze_Step` sau đó | Bộ giải nhận đoạn mới | `Straight_FromCorner` |
| +90 mm | Đọc ô đầu tiên sau cua | `Straight_SenseCell`, `Straight_Replan` |

## 5. Bảng tra: tình huống → hàm được gọi

| Tình huống | Hàm được gọi | Ghi chú |
| :--- | :--- | :--- |
| Xe đứng ở tâm ô, đường tốt nhất là đi thẳng | `Straight_Start` → `Move_Straight_Begin(n × 180, tốc độ giai đoạn)` | Gộp mọi ô thẳng thành một lệnh |
| Đang chạy, trục bánh tới biên ô k | `Straight_SenseCell(k)` → `Straight_Replan(k)` | Đọc tường lúc chạy chỉ điền cạnh chưa biết |
| Kế hoạch dài ra / ngắn lại | `Move_Straight_SetTarget(want × 180)` | Dài ra: chạy tiếp không giảm tốc; ngắn lại: hãm vừa kịp |
| Phía trước có ô có thể phải rẽ | `Straight_SetSlow` → `Move_Straight_SetSlowPoint(j × 180 − 90, v_vào)` | Ô còn dưới 2 ô: giữ đều tốc độ vào cua |
| Phải rẽ trái / phải ở ô k khi đang chạy | `Straight_ChainTurn` → `Move_Straight_ChainTurn` | Không dừng; ngắt tự cua rồi đi thẳng tiếp |
| Nối cua bị từ chối (còn < 2 mm tới đầu cung / quá nhanh để hãm kịp) | `Move_Straight_SetTarget(k × 180)`, rồi `State_DecidePath` → `Turn_Toward` → `Turn_Angle_Begin(±90)` | Dừng ở tâm ô k rồi quay tại chỗ |
| Vừa ra khỏi cung | `Straight_FromCorner` (khi `Motion_CurveExits` đổi) | Đoạn thẳng mới, xe vẫn chạy |
| Mắt bên thấy tường phía rẽ ngay trước cung | `Curve_Finish` (`MOTION_STATUS_CURVE_BLOCKED`) | Dừng ở tâm ô góc, ghi tường không đè |
| IR trước chặn xe giữa đường | `Straight_Finish` / `Curve_Finish` (`MOTION_STATUS_WALL`) | Ghi tường trước chắc chắn (đè) |
| Đứng ở tâm ô, phải quay | `Turn_Toward` → `State_Turn` → `Turn_Angle_Begin` | Theo dõi bằng `Motion_Status`, tối đa 4 s |
| Quay đầu, trước mặt có tường (trên bản đồ hoặc IR trước > 400) | `Turn_Toward` → `State_Align` (`Wall_Align_Begin` / `Poll`) → `State_Turn(180)` | `MAZE_ALIGN_MIN_INTERVAL_MS` = 0: lần nào cũng căn. Căn không được vẫn quay |
| Tới ô đích khi đang dò | `State_DecidePath`: `Phase_Advance`, `Motor_Stop` → `CHECKPOINT` | Mode Manager `Save_Map` rồi `Maze_CheckpointDone` |
| Xong giai đoạn cuối ở (0,0) nhưng chưa nhìn Bắc | `Turn_Toward(DIR_N)` | Sẵn sàng cho lượt sau |
| Bị nhấc / va chạm khi đang chạy | (ngắt) `Lift_Lock` → (luồng chính) `Enter_Paused` → `Maze_Pause` | Chạy tiếp: `Maze_Resume` sau 3 s đứng im |
| Lệnh trả FAIL hoặc không bắt đầu được (quay / cua lệch quá 30°, động cơ bị khóa) | `Motion_Failed` → `MAZE_STATE_ERROR` → `Enter_Error` | Đang bị nhấc thì `PAUSED` thay vì `ERROR` |
| Quá giờ: đoạn thẳng (3 s + 2 lần thời gian chạy), quay / cua (4 s) | `MAZE_STATE_ERROR` trực tiếp → `Enter_Error` | Không qua `Motion_Failed` |

## 6. Hàm KHÔNG dùng khi giải mê cung

Các hàm dưới đây **chặn luồng chính** (chờ xe chạy xong, hoặc có `HAL_Delay`, hoặc in nhiều qua UART). Gọi chúng trong lúc
xe đang chạy mê cung sẽ làm `Maze_Step` bị trễ, xe lỡ điểm đọc / lỡ nối cua. Chúng chỉ dành cho bài test và ví dụ trong
`main`:

| Hàm | Vì sao không dùng | Bộ giải dùng thay bằng |
| :--- | :--- | :--- |
| `Move_Straight` | Chờ tới khi xong, cuối đoạn còn tự `Wall_Align` | `Move_Straight_Begin` + `Motion_Status` |
| `Turn_Angle`, `Turn_Left`, `Turn_Right` | Chờ tới khi xong; `Turn_Left(90)` / `Turn_Right(90)` còn là cua cong đứng riêng (đi 1 ô tới ô góc, cua, dừng ở tâm ô sau cua) | `Turn_Angle_Begin` + `Motion_Status` |
| `Smooth_Turn_Begin`, `Smooth_Turn_Left_90`, `Smooth_Turn_Right_90`, `Smooth_Turn_Test` | Cua bắt đầu và kết thúc đứng yên | `Move_Straight_ChainTurn` (cua nối từ đoạn đang chạy) |
| `Wall_Align` | Chờ tới khi căn xong | `Wall_Align_Begin` + `Wall_Align_Poll` |
| `Motion_Begin`, `MPU6500_ZeroGyroZ` | Chờ đo lại gyro 0,5 s | `Motion_SetOrigin` + `MPU6500_ZeroGyroZ_Start` / `Poll` (ở `STATE_START`, xe đứng yên) |
| `PID_Test`, `Rectangle_Test`, `Straight_Test`, `Gyro_Spin_Calibrate`, `MPU6500_Test` | Bài test riêng, có `HAL_Delay`, chờ máy tính | — |
| `print_LED`, `print_mpu6500`, `print_collision`, `print_SpeedPID`, `Maze_PrintMap`, `Collision_LogPrint` | In qua UART 9600 baud: 60–100 ms mỗi dòng | Chỉ gọi khi xe đứng yên |

Ngược lại, vài hàm chặn **được** Mode Manager dùng nhưng chỉ khi xe đã dừng: `UART_Print` (thông báo), `Save_Map`
(`Flash_SaveMap`: vài ms, xóa sector khi đầy 1–2 s), `Maze_SendMap` (~1 s).

## 7. An toàn trong lúc chạy

```mermaid
flowchart TD
    S1["Callback I2C: Lift_Update hoặc Collision_Update phát hiện"] --> S2["Lift_Lock: robot_lifted = 1, LED PB15 tắt, Motion_OnLifted: hủy lệnh, Motor_Stop"]
    S2 --> S3["Bộ giải: lệnh đang chạy trả FAIL, Motion_Failed thấy bị nhấc thì PAUSED"]
    S2 --> S4["ModeManager_Update vòng sau: đang chạy mà robot_lifted, gọi Enter_Paused"]
    S4 --> S5["Maze_Pause chốt ô, in TAM DUNG và ô cần đặt lại, va chạm thì in VA CHAM, Collision_Clear, Save_Map LIFTED"]
    S5 --> S6{"Đứng im liên tục 3 s: IR, bánh, rung, gyro không đổi, và robot_lifted = 0?"}
    S6 -->|"chưa"| S6
    S6 -->|"rồi"| S7["STATE_RESUME: Maze_Resume, in CHAY TIEP, DECIDE_PATH đọc lại tường, tính lại đường"]
```

- Người dùng phải đặt xe lại đúng ô và hướng đã in; code không tự kiểm tra vị trí sau khi đặt lại.
- Đi thẳng **không** còn bị hủy vì lệch hướng > 30°. Đi thẳng chỉ dừng vì: tới đích đoạn, IR trước chặn,
  quá giờ đoạn thẳng, bị nhấc hoặc va chạm. Quay tại chỗ và cua vẫn hủy khi lệch quá `MOTION_ABORT_DEG` (30°).
- Ngưỡng va chạm (`COLLISION_*`) chưa hiệu chỉnh trên xe; xem [hardware-integration.md](hardware-integration.md).
