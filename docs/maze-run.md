# Hoạt động của xe khi giải mê cung – hàm nào dùng khi nào

Tài liệu này trả lời hai câu hỏi: khi giải mê cung **xe làm gì theo thứ tự nào**, và **ở mỗi bước hàm nào được gọi**.
Chi tiết từng hàm (tham số, giá trị trả về) xem [function-reference.md](function-reference.md); các máy trạng thái đầy đủ
xem [business-flows.md](business-flows.md). Mọi tên hàm, trạng thái và số liệu lấy từ code hiện tại (xem phạm vi ở
[README.md](README.md)).

## 1. Ba tầng và nguyên tắc chia việc

Từ 30/11/2026 (`APP_MAZE = 1`), firmware gom toàn bộ điều phối về một Single-Arbiter HSM trong [robot_hsm.c](../Core/Src/robot_hsm.c):

```mermaid
flowchart TD
    subgraph MAINLOOP["Luồng chính: Robot_MainExecute trong while 1, chỉ QUYẾT ĐỊNH, không chờ"]
        RME["Robot_MainExecute: UI còi, Flash, UART, gọi hook Maze_*"]
        MZ["solving_maze: bản đồ, flood fill, kế hoạch, gửi goal/CMD_REQ_*"]
        RME --> MZ
    end
    subgraph TIM9ISR["Ngắt TIM9 mỗi 2 ms: Robot_ISR_2ms_Update, PHÂN XỬ và THI HÀNH"]
        B1["Bước 1: Motor_Sensors_Tick, Faults, MM_UI_Debounce_ISR, Gyro_Zero_ISR_Step"]
        B2["Bước 2: Robot_DecideNextState (HSM single writer, Motion_Load*, Motion_LoadChainExit) + Trace_Log"]
        B3["Bước 3: Motion_PID_Step_2ms (Motion_Update + Wall_FrameUpdate + Wall_Avoid + Ramp + PID) hoặc Motion_BrakeHold"]
        B1 --> B2 --> B3
    end
    subgraph I2CCB["Callback I2C sau mỗi mẫu IMU: AN TOÀN"]
        LUP["Lift_Update (LIFT_GATE_* khi tăng/hãm/cua mạnh): nhấc xe, đặt xuống"]
        COLU["Collision_Update: va chạm (tắt mặc định trong FEAT_DEFAULT)"]
        LUP --> COLU
    end
    MZ -->|"Robot_SubmitMotionCmd / Robot_SetCmd (g_robot.goal + cmd_flags)"| B2
    B2 -->|"g_robot.state, last_motion_result, chain_status, HW_Traveled, HW_CurveExits"| MZ
    COLU -->|"trả 1"| LLK["Lift_Lock: chỉ set robot_lifted = 1, imu_state, tắt LED PB15"]
    LUP --> LLK
    LLK -->|"HSM TIM9 bước 1 -> FAULT_*"| B1
    B3 --> MOTOR["Động cơ"]
```

- **Luồng chính** (`Robot_MainExecute`) chỉ thực thi tác vụ "lúc vào lá" (`leaf_entered`), tính toán mê cung rồi điền
  `g_robot.goal` + bật `CMD_REQ_*` rồi trả về ngay. Không gọi hàm chuyển động kiểu chờ nào trong giải mê cung.
- **Ngắt TIM9** (`Robot_ISR_2ms_Update`, mỗi 2 ms) vừa làm **bộ phân xử** chuyển trạng thái HSM (chỉ `HSM_Transition()`
  ghi `g_robot.state`), vừa nạp lệnh `Motion_Load*` / `Motion_UpdateStraight` / `Motion_ChainCurve`, rồi tính vận tốc
  từng bánh (kèm `Wall_Avoid`) và xuất PWM ở chu kỳ 2 ms.
- **Callback I2C** (sau mỗi mẫu IMU, ~2 ms) giám sát nhấc xe và va chạm. Phát hiện → `Lift_Lock` **chỉ** đặt cờ
  `robot_lifted`, `imu_state` và tắt LED PB15 (từ 30/11/2026 không trực tiếp gọi `Motion_OnLifted` / `Motion_OnPlaced`);
  ngắt TIM9 của HSM đọc cờ để bật `FAULT_LIFTED`/`FAULT_CRASHED`, chuyển `ST_PAUSE_SAVE` và gọi `Motion_BrakeHold()`.
- **Vì sao luồng chính phải nhanh:** điểm đọc tường hiện là `MAZE_SENSE_BEFORE_MM = 115 mm` (13/12/2026), cung cua `L = 140 mm` (`D = 81,8 mm`, từ 11/12/2026) và bắt mềm đầu cung `CURVE_CHAIN_MIN_MM = −6,0 mm`, nên cửa sổ quyết định nối cua là **39,2 mm** (`115 − 81,8 + 6`), khoảng **67 ms** ở ~584 mm/s tại điểm đọc. Nếu vòng lặp bị chặn lâu hơn (ví dụ in UART khi đang chạy), lệnh tới trễ và cua bị từ chối: xe dừng ở tâm ô góc rồi quay tại chỗ (in `QUAY 90 DU PHONG`).

## 2. Một lượt chạy từ bật nguồn tới xong

```mermaid
flowchart TD
    BOOT["Bật nguồn: ADC_IR_Start, Motor_Init, Robot_FSM_Init, TIM9, LED IR"] --> HB["ST_BOOT_HW_CHECK -> IMU_CALIB: MPU6500_Setup"]
    HB --> FLD["ST_BOOT_FLASH_LOAD: MM_PrintBootInfo, CMD_BOOT_DONE"]
    FLD -->|"OK"| IDLE["ST_IDLE_READY: Motion_BrakeHold, UART_TryRead -> Maze_SendMap"]
    FLD -->|"FAULT_HARD_MASK"| ERRS["ST_ERR_LOG_SAVE -> ST_ERR_ALARM_BEEP -> IDLE"]
    IDLE -->|"EVT_UI_IR_PRESSED"| UIB["ST_UI_BEEP_COUNT / WAIT_WINDOW: MM_Beep_Press"]
    UIB -->|"3 s không che"| SELM["ST_UI_VALIDATE: MM_Mode_Validate (IMU, động cơ, Flash, Maze_ImportMap)"]
    SELM -->|"không hợp lệ"| ERRS
    SELM -->|"hợp lệ"| STARTS["ST_PREP_WAIT_SAFE: đợi 500 ms bỏ tay + an toàn + offset tin (quá 20 s -> lỗi)"]
    STARTS --> ZG["ST_PREP_ZERO_GYRO: Gyro_Zero_ISR_Begin/Step, Motion_SetOriginISR"]
    ZG -->|"ST_RUN_DECIDE: MM_Mode_Start(run_mode)"| DEC["Decide / Maze_OnEnterDecide"]
    DEC -->|"MODE 1 / 3, dừng lần đầu sau khi đi xuyên ô đích"| CKP["ST_RUN_CHECKPOINT: MM_Save_Map GOAL -> DECIDE"]
    DEC -->|"MODE 1 / 3, xong về 0 0 nhìn Bắc"| FIN1["ST_RUN_FINISH: MM_Save_Map EXPLORED, Maze_SendMap -> IDLE"]
    DEC -->|"MODE 2, tới đích"| GB["ST_RUN_GOAL_BEEP: MM_Beep_Goal, Maze_StartReturn -> DECIDE"]
    DEC -->|"MODE 2, về 0 0 nhìn Bắc"| FIN2["ST_RUN_FINISH: Maze_SendMap -> IDLE"]
    DEC -->|"lỗi / quá giờ / lệch hướng"| ERRR["ST_ERR_LOG_SAVE: in LOI, Trace_Dump #TRACE_*, MM_Save_Map ERROR, Maze_SendMap, 3 bíp -> IDLE"]
```

| Bước | Trạng thái / Dịch vụ HSM | Hàm giải mê cung | Chuyển động / phần cứng |
| :--- | :--- | :--- | :--- |
| Bật nguồn | `ST_BOOT_HW_CHECK` → `ST_BOOT_IMU_CALIB` → `ST_BOOT_FLASH_LOAD`, `MM_PrintBootInfo` | — | `MPU6500_Setup` (hiệu chỉnh gyro, xe phải nằm yên) |
| Chọn mode | `MM_UI_Debounce_ISR` (> 3300 / < 2700), `MM_Beep_Press`, `ST_UI_VALIDATE` (`MM_Mode_Validate`) | `Maze_ImportMap`, `Maze_HasPath` (MODE 1 / 2) | `Flash_LoadMap` |
| Chuẩn bị chạy | `ST_PREP_WAIT_SAFE` (in `"CHO CHAY"` mỗi 3 s nếu kẹt), `ST_PREP_ZERO_GYRO` | — | `Gyro_Zero_ISR_Begin/Step` (~0,5 s, xe đứng yên), `Motion_SetOriginISR` |
| Bắt đầu | `ST_RUN_DECIDE` gọi `MM_Mode_Start(run_mode)` | `Maze_StartContinue` / `Maze_StartSpeedRun` / `Maze_Init` | Gốc hướng = Bắc của bản đồ; `Motion_SetProfile` đặt hồ sơ |
| Đang chạy | `Robot_MainExecute` (`SUPER_ACTIVE_RUN`) + `Robot_ISR_2ms_Update` (kèm `Trace_Log`) | `Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight` | xem mục 3–5 |
| Chạm đích lúc dò | Từ 12/12/2026 (`MAZE_EXPLORE_NO_STOP_TURN` = 1) xe **không dừng** ở ô đích: `Straight_Replan` đổi giai đoạn ngay lúc đọc ô đích (`Explore_PassGoal` → `Phase_Advance`, `save_pending`). Ở lần dừng kế tiếp `Decide` mới gửi `CMD_REQ_CHECKPOINT` → `ST_RUN_CHECKPOINT` → `MM_Save_Map(FLASH_SAVE_GOAL)` | `ACT_CHECKPOINT` → `ST_RUN_DECIDE` | xe đã phanh (`Motion_BrakeHold`) |
| Xong | `ST_RUN_FINISH` → `MM_Save_Map(EXPLORED)`, `CMD_REQ_IDLE` | `Maze_SendMap` | `Motion_BrakeHold` |
| MODE 2 tới đích | `ST_RUN_GOAL_BEEP` (`MM_Beep_Goal`) | `Maze_StartReturn` (`Uturn_Deg` quay 180° rồi về) | — |
| Lỗi trong lượt | MODE 1 **và MODE 3** (từ 12/12/2026): lỗi chuyển động / không còn đường được gỡ (`Try_Recover`, `MRES_RECOVER`, in `MODE n LOI: ...`): xóa tường `MAZE_RECOVER_CELLS` (**2**) ô ghi gần nhất rồi dò tiếp, tối đa `MAZE_RECOVER_MAX` (3) lần. MODE 2 hoặc hết lượt gỡ: `ST_ERR_LOG_SAVE` → `Trace_Dump()`, `MM_Save_Map(ERROR)` (trừ MODE 2), `ST_ERR_ALARM_BEEP` | `Maze_SendMap` | `Motion_BrakeHold`, in 64 bản ghi `#TRACE_BEGIN..END` (khi bật `APP_MAZE_LOG` + `FEAT_MAZE_LOG`) |

## 3. Điều phối giải mê cung dưới HSM (`robot_hsm.c` + `solving_maze.c`)

Từ 30/11/2026, HSM điều khiển vòng chạy bằng các trạng thái `SUPER_ACTIVE_RUN`, còn `solving_maze.c` phản hồi qua hai hook
chính (`Maze_OnEnterDecide` ở `ST_RUN_DECIDE` và `Maze_SenseWalls_OnStraight` ở `ST_STRAIGHT_*` / `ST_CURVE_*`):

```mermaid
flowchart TD
    DEC["ST_RUN_DECIDE: Maze_OnEnterDecide (Motion_SetProfile) -> Decide"] -->|"đi thẳng"| STS["Straight_Start / Straight_Send (trừ 10 mm nếu tường trước đã biết) -> ST_STRAIGHT_CRUISE"]
    STS -->|"trong lúc chạy"| MOV["Maze_SenseWalls_OnStraight: đọc tường tại 115 mm (bỏ qua ở MODE 2), Dijkstra 3D, CMD_REQ_CURVE"]
    MOV -->|"nối cua (CHAIN_ACCEPTED)"| CRV["ST_CURVE_ENTRY -> ST_CURVE_ARC -> Motion_LoadChainExit -> ST_STRAIGHT_CRUISE"]
    MOV -->|"dừng ở tâm ô / tường trước / cua bị chặn"| BRK["ST_STRAIGHT_BRAKE (tối đa 2.5 s) -> EVT_MOTION_DONE -> ST_RUN_DECIDE"]
    DEC -->|"rẽ hoặc quay đầu tại chỗ"| TTW["Turn_Toward (Uturn_Deg chọn phía rộng hơn)"]
    TTW -->|"chỉ khi MAZE_ALIGN_ON_FRONT_WALL!=0 (đã tắt 01/12)"| ALN["ST_ALIGN_FRONT_WALL -> ST_RUN_DECIDE -> Pivot_Start"]
    TTW -->|"quay 90 / 180 độ"| TRN["ST_PIVOT_TURN_90 / ST_PIVOT_UTURN_180"]
    TRN -->|"U-turn xong + có tường sau + MAZE_BACK_ALIGN_ON_UTURN=1"| BALN["ST_ALIGN_BACK_PUSH -> ZERO (thành công: quyết định ngay ở -54 mm, không qua FWD)"]
    BALN -->|"at_back_wall: đi thẳng được thì đi luôn từ tường (start_off_mm 54), không thì ACT_BACK_TO_CENTER tiến 54 mm"| DEC
    TRN -->|"không back-align / rẽ 90"| DEC
    DEC -->|"dừng lần đầu sau khi đi xuyên ô đích (save_pending)"| CKPT["ST_RUN_CHECKPOINT"]
    DEC -->|"xong giai đoạn cuối"| FINS["ST_RUN_FINISH / ST_RUN_GOAL_BEEP"]
    STS -->|"lệch hướng / quá giờ / BRAKE quá 2.5 s"| ERRP["ST_ERR_LOG_SAVE (FAULT_MOTION_ABORT / TIMEOUT + Trace_Dump)"]
    STS -->|"bị nhấc / va chạm / trượt bánh"| PAUS["ST_PAUSE_SAVE"]
```

| Trạng thái / Pha (`HSM` / `maze_report`) | Hàm xử lý chính | Điều khiển ở `pid.c` (`MOTION_HSM`) | Xong thì sang |
| :--- | :--- | :--- | :--- |
| `ST_RUN_DECIDE` (`DECIDE_PATH`) | `Maze_OnEnterDecide`: gọi `Motion_SetProfile` (`RUN` / `SEARCH`), chốt lệnh vừa rồi, đọc tường trước (`HW_FrontMM() < MAZE_FRONT_NEAR_MM` 85 mm từ 13/12/2026, trước 51; ghi đè) và chỉ khi đang áp đuôi tường sau (`at_back_wall`) mới đọc 2 vách bên (`<= 80 mm`): đứng ở tâm ô mắt bên nhìn đúng cột góc nên tin số đọc lúc chạy (**bỏ qua đọc ở MODE 2**), `Phase_Advance`, `Flood_Fill` (**Dijkstra 3D** có cache), `Plan_BestDir` (chặn `MRES_RECOVER` ở MODE 2) | `Motion_BrakeHold` (xe đứng yên), đọc `IR_*_MM`, `IR_*_Filt` | `ST_STRAIGHT_CRUISE` / `ST_PIVOT_*` / `ST_ALIGN_*` / `CHECKPOINT` / `GOAL_BEEP` / `FINISH` / `ERR` |
| `ST_STRAIGHT_*` (`MOVE_STRAIGHT`) | `Maze_SenseWalls_OnStraight` (mục 4) | `Motion_LoadStraight`, `Motion_UpdateStraight`, `Motion_LoadBrake` (sửa rung + timeout 2,5 s), `Stop_Profile`, `Wall_FrameUpdate` + `Wall_FrameSlew`, `PostEdge_Update`, `SideWallHold_Update` (cửa sổ vách ô k), `Wall_CenterOffset` (vùng chết liên tục 10 mm, kéo 2 chiều), `Straight_HeadI` (khâu I hướng), `Motion_ChainCurve`, `Wall_Avoid` (mm, khe 30 mm đo được) + kẹp bám ngang tổng | `ST_CURVE_*` / `ST_STRAIGHT_BRAKE` → `ST_RUN_DECIDE` |
| `ST_CURVE_*` | `Curve_Update` (TIM9), `Maze_SenseWalls_OnStraight` (chờ ra cung) | `Motion_LoadCurve` hoặc `Motion_ChainCurve`, `Motion_LoadChainExit`, bảng cung theo hồ sơ | `ST_STRAIGHT_CRUISE` (nối cua) hoặc `ST_RUN_DECIDE` |
| `ST_PIVOT_TURN_90` / `UTURN_180` (`TURN_*`) | `Pivot_Start` (`Uturn_Deg` chọn phía rộng) → TIM9 quay tại chỗ | `Motion_LoadPivot`, theo dõi tối đa `HSM_PIVOT_TIMEOUT_TICKS` (4 s) | `ST_RUN_DECIDE` (hoặc tiếp `ST_ALIGN_BACK_*`) |
| `ST_ALIGN_FRONT_WALL` (`ALIGN`, **đã tắt từ 01/12/2026**) | `MAZE_ALIGN_ON_FRONT_WALL = 0` và bỏ `FEAT_FRONT_WALL_ALIGN`; nếu bật lại: `Turn_Toward` → `CMD_REQ_ALIGN_FRONT` | `Motion_LoadAlignFront`, timeout nhóm `ALIGN` = 6 s | `ST_RUN_DECIDE` → `Pivot_Start(180)` |
| `ST_ALIGN_BACK_*` (`BACK_ALIGN`, `MAZE_BACK_ALIGN_ON_UTURN = 1`) | `Maze_OnEnterDecide` (tự bật sau U-turn nếu có tường sau) | `Motion_LoadAlignBack`, `Motion_AlignBackSnap` (lệch `≥ 1,5°`), `Motion_AlignBackZeroDone`; `Motion_LoadAlignBackFwd` chỉ còn ở nhánh hỏng (không có tường / không áp phẳng) | Thành công: `ST_RUN_DECIDE` ngay tại −54 mm (11/12/2026). Quá giờ 6 s → `MRES_FAILED`, không phải lỗi cứng |
| `ST_RUN_CHECKPOINT` / `ST_PAUSE_*` | `MM_Save_Map` / `Maze_OnPauseRecordPose`, `Maze_OnResume` | `Motion_BrakeHold`, `Motion_SetOriginISR` lúc chạy tiếp | `ST_RUN_DECIDE` |

Quy tắc chọn hướng trong `Decide` (sau khi đọc tường, xe đứng yên ở tâm ô):
- `Plan_BestDir` = hướng đang nhìn → `Straight_Start(Plan_StraightCells(...))`: **một lệnh** đi hết mọi ô thẳng phía trước.
- `Plan_BestDir` = trái / phải / sau → `Turn_Toward(d)` → quay tại chỗ. Lúc chạy bình thường chỉ gặp **quay đầu** (ngõ cụt,
  hoặc flood fill thấy quay lại ngắn hơn). Chiều quay đầu (`Uturn_Deg`) chọn theo lệch ngang ước lượng lúc chạy
  (`Motion_GetLateralMM`, khi |lệch| ≥ `MAZE_UTURN_LAT_MIN_MM` 1 mm: lệch trái → quay phải); không có thì so số đọc mắt bên.
  Khi dò map, quay 90° tại chỗ chỉ còn là **dự phòng** khi xe dừng ngoài kế hoạch (tường trước bất ngờ, cua bị chặn, lệnh
  nối cua tới trễ, sau tạm dừng); mỗi lần in `QUAY 90 DU PHONG lan N` (`MAZE_EXPLORE_NO_STOP_TURN`).
- Đang áp đuôi tường sau (`at_back_wall`, sau lùi ép tường): nếu bước kế là đi thẳng (`BackWall_CanGoStraight`) thì đi
  luôn từ tường với `start_off_mm = BACK_FWD_MM` (54 mm, quãng đoạn bắt đầu ở −54 mm); mọi bước khác (quay, đích, xong
  lượt, hàng đợi MODE 2) → `ACT_BACK_TO_CENTER` tiến 54 mm ra tâm ô rồi quyết định lại (quay tại chỗ ở −54 mm thì góc đuôi quệt tường).
- Không có hướng nào → MODE 1 / 3: xóa tường các ô ghi gần nhất, đọc lại quanh xe, tính lại (gỡ lỗi); MODE 2 hoặc hết lượt
  gỡ → `Robot_RequestError(ERR_NO_PATH)` ("không còn đường").

## 4. Trong một đoạn thẳng: việc xảy ra ở từng ô

Ví dụ: xe đứng ở tâm ô 0, `Straight_Start(3)` ra lệnh đi 540 mm. s = quãng đã đi tính từ tâm ô 0. Từ 13/12/2026, điểm đọc ô k đặt tại
`k × 180 − 115 mm` (`MAZE_SENSE_BEFORE_MM = 115 mm`; lịch sử 91,5 → 105 → 130 → 115):

```
s (mm):   0         65         180        245        360        425        540
          |----------|----------|----------|----------|----------|----------|
       tâm ô 0    ĐỌC ô 1    tâm ô 1    ĐỌC ô 2    tâm ô 2    ĐỌC ô 3    tâm ô 3
```

**Vách bên của ô k được chốt dần trong ngắt, trước điểm đọc** (`SideWallHold_Update`, `pid.c`, từ 11–13/12/2026, chỉ đoạn
thẳng vuông góc). Mỗi 2 ms khi xe đang tiến, số đọc mắt bên chưa qua IIR (`IR_L_MedMM` / `IR_R_MedMM`, trung bình khối 2 ms) được đưa vào
2 cửa sổ theo vị trí trục so với tâm ô k:

| Cửa sổ | Vị trí trục (trước tâm ô k) | Chốt khi | Ghi chú |
| :--- | :--- | :--- | :--- |
| **Có tường** | 125 → 115 mm (`WALL_HOLD_WIN_*`) | Kết quả = trung bình **5 mẫu mới nhất** ≤ `SIDE_WALL_DETECT_MM` (80 mm); lúc đóng = 5 mẫu cuối (xa cột nhất) | Tia quét 33,5 → 23,5 mm trước tâm ô k, cách mặt cột phía sau (cột giữa ô k−1 / k) 50–60 mm |
| **Không tường** | 180 → 115 mm (`OPEN_HOLD_WIN_*`) | Ngay khi trung bình 5 mẫu liên tiếp > 80 mm | — |

Kết hợp mỗi bên (`Motion_GetSideWallConfirmed`): cửa sổ có tường nói CÓ → có vách (thắng khi mâu thuẫn); không thì cửa sổ
không tường chốt KHÔNG → không vách; chưa chốt thì theo cửa sổ nào đủ 5 mẫu. Không đủ dữ liệu (ô 1 ngay sau cua nối: xe
ra cung đã qua cả 2 cửa sổ) → bộ giải đọc trực tiếp số đọc chưa qua IIR lúc đó (`HW_LeftWallMed` / `HW_RightWallMed`; tia
đang ở giữa vách ô).

> **Vì sao 115 / 125–115 (13/12/2026):** ở mốc cũ 130 / 140–130, tia chỉ cách mặt cột phía sau 35–45 mm. Chùm tia thật còn
> thấy cột thêm ~20 mm và sau cua vị trí dọc có thể lệch 10–15 mm, nên ô thứ 2 sau cua hay bị ghi vách ảo (nhận cột thành
> tường). Mô phỏng `hsmsim` với chùm tia 18,5°: 62 vách ảo / 13 mê cung ở mốc cũ, **0** ở mốc mới; chùm 9,5° không đổi
> (0 → 0). Chưa chạy trên xe thật.

Mỗi lần `Maze_SenseWalls_OnStraight()` được gọi (ở `ST_STRAIGHT_*` / `ST_CURVE_*`):

```mermaid
flowchart TD
    A0{"st_curving: đang cua nối?"} -->|"có"| A1{"HW_CurveExits đổi?"}
    A1 -->|"có: vừa ra khỏi cung"| A2["Straight_FromCorner: đoạn thẳng mới từ ô góc, Plan_EnsureDist, Straight_SetSlow; st_after_curve = true"]
    A1 -->|"không, chain_status == CHAIN_REFUSED"| A3["HSM đã đặt đích = tâm ô góc; gỡ st_curving"]
    A1 -->|"không, đang cua"| A4["Thoát, chờ ra cung hoặc ST_RUN_DECIDE"]
    A0 -->|"không"| B1{"HW_Traveled >= (k + 1) x 180 - 115?"}
    A2 --> B1
    A3 --> B1
    B1 -->|"có"| B2["Straight_SenseCell k (bỏ qua ở MODE 2): vách bên theo HW_SideWallHold (dự phòng: số đọc chưa IIR), tường trước HW_FrontMM < 200 mm; chỉ ghi cạnh chưa biết"]
    B2 --> B3["Straight_Replan k: Dijkstra 3D có cache, Plan_BestDir tại ô k; ô đích khi dò: Explore_PassGoal -> Phase_Advance, save_pending"]
    B3 -->|"vẫn đi thẳng"| B4["want = k + Plan_StraightCells"]
    B3 -->|"rẽ trái / phải"| B5["Straight_ChainTurn -> HW_ChainCurve (CMD_REQ_CURVE; emg = ô 1 sau cua, force = dò map)"]
    B5 -->|"HSM: CHAIN_ACCEPTED"| B6["st_curving = true: ST_CURVE_ENTRY -> ST_CURVE_ARC -> Motion_LoadChainExit"]
    B5 -->|"HSM: CHAIN_REFUSED (lệnh trễ, hoặc quá nhanh khi không force)"| B7["want = k: dừng ở tâm ô k, rồi quay tại chỗ (QUAY 90 DU PHONG)"]
    B3 -->|"quay đầu"| B7
    B4 --> B8["Straight_SetSlow -> HW_Straight (cập nhật Motion_UpdateStraight)"]
    B7 --> B8
    B8 --> B1
    B1 -->|"chưa"| C1["Ngắt TIM9 tiếp tục Motion_Update + SideWallHold + PostEdge + Wall_Avoid tới khi có EVT_* -> ST_RUN_DECIDE"]
```

Ghi chú tốc độ và hồ sơ tốc độ (cập nhật 11–13/12/2026):
- Dò map & quay về (`MAZE_SEARCH_SPEED_MMS` = `MAZE_RETURN_SPEED_MMS` = **800 mm/s**) dùng hồ sơ `MPROF_SEARCH` (hãm **3400 mm/s²**, ramp 3800). Từ 11/12/2026 cung dò map trở về bộ số bản `testflastspeed`: `L = 140 mm`, vào **339** / giữa **243** / ra **335 mm/s** (`MP_SEARCH_WHEEL_MAX_MMS` 450, `A_LAT` 3000, `A_WHEEL` 1500, `EXIT_ACCEL` 1000); người dùng xác nhận chạy ổn trên xe.
- **Điểm hãm về tốc độ vào cua là đầu cung** (`Curve_NormalD()` = 81,8 mm trước tâm ô góc, 12/12/2026), không còn là điểm đọc: tới điểm đọc xe còn nhanh hơn tốc độ vào cua, sau khi quyết định rẽ mới hãm trong ~33 mm. Dò map (`MAZE_EXPLORE_FORCE_CURVE` = 1) không từ chối nối cua vì quá nhanh: đoạn tiếp cận hãm hết mức, không kịp thì vào cung nhanh hơn bảng (đếm `curve_force_fast_n`).
- Chạy nhanh MODE 2 (`MAZE_RUN_SPEED_MMS` = **2000 mm/s**) dùng hồ sơ `MPROF_RUN` riêng (`decel = 4500`, ramp tâm xe `5000`, ramp lái `8000 mm/s²`, `a_lat = 4000`, `a_wheel = 4500 mm/s²`, khóa riêng từng loại cua `MP_RUN_VMAX_*` với bảng vận tốc dọc cung riêng, bộ PID & PD hướng riêng `Kf = 0,548 / 0,545`, cửa sổ tốc độ 10 ms khi `> 600 mm/s`, bù trễ pha cung 5 ms):
  - **Chế độ chạy chéo $45^\circ$ & 7+1 cung $C^2$ (`MAZE_DIAG_SPEEDRUN = 1`, `MAZE_EDGE_DIJKSTRA = 1`, mới 09/12/2026):** Trong `Maze_StartSpeedRun()` (xe đang đứng yên), `Edge_Dijkstra_Plan()` tìm tuyến tối ưu thời gian vật lý trên `3072` trạng thái cạnh (hoặc dự phòng `Path_CompileDiagonal()`), biên dịch thành mảng `RunSeg_t run_queue[128]` và duyệt ngược vận tốc `RunQueue_FinalizeSpeeds()`. Ở `ST_RUN_DECIDE`, `Decide()` gửi 1 lệnh duy nhất `CMD_REQ_RUN_QUEUE`; sau đó `Arbiter_DispatchQueueSeg()` trong ngắt TIM9 2 ms tự nạp nối tiếp `run_queue[++idx]` (`Motion_LoadQueueStraight` ↔ `Motion_LoadQueueArc`) với **0 ms trễ luồng chính**, triệt tiêu hoàn toàn `CHAIN_REFUSED`. Trong đoạn chéo (`is_diag = 1`), xe tắt `Wall_CenterOffset`/`Wall_FrameUpdate`, giữ giữa kênh bằng phản hồi lệch ngang odometry (`straight_diag_lat_mm`) + `Diag_PillarAvoid()` và đồng bộ dọc theo đỉnh trụ góc mỗi `127,28 mm` (`DiagPost_Update`). Lượt về sau `ST_RUN_GOAL_BEEP` vẫn dùng bộ 4 hướng `MPROF_SEARCH` an toàn.
  - **Tốc độ & điểm bắt đầu cung hàng đợi MODE 2 (13/12/2026, mô phỏng):** `RunQueue_FinalizeSpeeds()` kẹp tốc độ mọi cung theo tốc độ đoạn phía sau còn cho phép (trước chỉ khi đoạn sau là cung; sót đoạn đệm 1,31 mm của SD135 / DS135). **FrontFix**: đoạn thẳng vuông góc ngay trước cung SS90 / SS180 / SD135 có tường trước đã biết mang mốc `front_ref_mm` (`RunQueue_FrontRef`); trong 30 mm cuối đoạn `FrontFix_Update` so quãng còn lại theo encoder với 2 mắt trước, còn 4 mm thì dời gốc đoạn 1 lần (kẹp 20 mm). Lý do: sai số dọc của PostEdge / cung trước đổi dấu qua mỗi chữ U và giữa 2 chữ U không có cạnh cột nào để sửa; SS180 vào trễ 1 mm là mất ~1 mm khe tới tường trước ô góc. Mô phỏng 13 mê cung: sai số dọc đầu cung đã sửa RMS 0,6 mm (trước 3–8 mm), khe SS180 nhỏ nhất 0,4 → 10,7 mm. `FRONT_FIX_EDGE_MM` 104 chưa đo trên xe.
  - **Trong cung hàng đợi MODE 2 (11/12/2026):** cung kết thúc theo gyro (`CQ_GYRO_*`: đủ góc − 1° sau ≥ 75 % cung thì xong sớm, thiếu góc thì kéo dài tối đa 20 mm) và có né va chạm riêng trong cung theo bảng số đọc chuẩn (`CQ_AVOID_*`, `CurveQ_Avoid`).
  - **Kết quả mô phỏng `hsmsim` (09/12/2026) trên 13 mê cung chuẩn (`MODE 3 → MODE 2`, chưa chạy trên xe thật):** **13/13 mê cung đạt, 0 va chạm, 0 lỗi**; tổng thời gian chạy nhanh MODE 2 giảm từ **`156,224 s`** (chỉ 90°) xuống **`139,540 s`** (`Path_CompileDiagonal`, −10,7 %) và **`131,684 s`** (`Edge_Dijkstra_Plan`, **−15,7 %**, giảm mạnh nhất **−33,2 %** trên `chochi` và **−28,4 %** trên `50`). Số này đo trước các thay đổi grip 11/12/2026.
- Khi dừng hẳn ở đích đoạn có tường trước đã biết, `Straight_Send()` trừ bớt `MAZE_STOP_SHORT_MM` (**10 mm**) và `Stop_Profile()` hãm 2 bậc tới `MP_STOP_TAIL_MMS` (**200 mm/s** ở ~20 mm cuối với `1000 mm/s²`).

Các mốc trên đường đi của một cua nối tiếp dò map (ô góc = ô k, tính từ tâm ô k, cập nhật 13/12/2026):

| Vị trí trục bánh | Sự kiện | Hàm |
| :--- | :--- | :--- |
| Trước điểm đọc | Ô k có thể phải rẽ: điểm hãm đặt ở **đầu cung** (−81,8 mm), xe tới điểm đọc còn nhanh hơn tốc độ vào cua. Trong ngắt, cửa sổ không tường (−180 → −115) và có tường (−125 → −115) chốt vách bên ô k | `Straight_SetSlow` (`HW_CurveD()`) → `Motion_LoadStraight` / `Motion_UpdateStraight`; `SideWallHold_Update` |
| −115 mm (`MAZE_SENSE_BEFORE_MM`) | Đọc tường ô k (vách bên từ bộ theo dõi, tường trước `HW_FrontMM() < 200 mm`; bỏ qua ở MODE 2), tính lại Dijkstra 3D, quyết định rẽ. Nối cua nhận tới `room ≥ −6,0 mm` (`CURVE_CHAIN_MIN_MM`), cửa sổ 39,2 mm | `Straight_SenseCell`, `Straight_Replan`, `HW_ChainCurve` → `Motion_ChainCurve` |
| −115 → −81,8 mm (`ST_CURVE_ENTRY`) | Hãm về tốc độ vào cua (dò map: tới 339 mm/s) trong ~33 mm; `PostEdge_Update` (khi `s < arc0 − 8 mm`); tại `−91,5 mm` (`CURVE_SENSE_BEFORE_MM`) kiểm tra mắt bên phía rẽ còn trống (`> 80 mm`), có tường thì `EVT_CURVE_BLOCKED` | `Curve_Update` pha A, `Motion_LoadBrakeFromCurve` |
| −81,8 → +81,8 mm (dọc đường cong **140 mm**) | Lệch ngang đầu cung `y0` từ vách lưng (`≤ 60 mm`, kẹp ±12 mm; không có vách thì 0 — `CURVE_Y0_FROM_LAT` = 0), chạy cung 90° (`R_min = 44,6 mm`) theo bảng vận tốc hồ sơ | `Curve_Update` pha B (`ST_CURVE_ARC`), `Curve_ArcSpeed` |
| +81,8 mm trên hướng mới (= 98,2 mm trước tâm ô k+1) | Hết cung: `EVT_PHASE_DONE` kích `Motion_LoadChainExit()` trong ngắt, chiếu `ds_exit` vào `move_start_mm`, `PostEdge_Reset()`, chuyển sang `ST_STRAIGHT_CRUISE`, giữ tốc độ cuối cung | `Motion_LoadChainExit`, `Curve_ChainExitParams`, `cv_exits` tăng |
| Lần `Robot_MainExecute` sau đó | Bộ giải nhận đoạn mới (`Straight_FromCorner`); vì 98,2 mm < 115 mm (đã qua điểm đọc ô 1) nên đọc ngay ô đầu tiên sau cua bằng số đọc chưa qua IIR (tia ở giữa vách ô). Nếu phải rẽ ngay ở ô 1: **cua khẩn cấp** (`emg_arc`, `CURVE_EMG_*`) bắt đầu ngay điểm ra cung trước (cung C² lệch, chân vào 98,2 / chân ra 81,8 mm), nhận lệnh trễ tới 15 mm | `Straight_FromCorner`, `Straight_SenseCell`, `Straight_Replan`, `Straight_ChainTurn` |

## 5. Bảng tra: tình huống → hàm được gọi

| Tình huống | Hàm được gọi | Ghi chú |
| :--- | :--- | :--- |
| Xe đứng ở tâm ô (`ST_RUN_DECIDE`), chuẩn bị bước kế | `Maze_OnEnterDecide` → `Motion_SetProfile` (`RUN` / `SEARCH`) | Đặt hồ sơ hãm / ramp / cung; ở MODE 2 chặn `MRES_RECOVER` và không ghi tường mới |
| Xe đứng ở tâm ô (`ST_RUN_DECIDE`), đi thẳng | `Straight_Start` → `Straight_Send` (trừ 10 mm nếu ô đích có tường trước đã biết) → `HW_Straight` → `Motion_LoadStraight` | Gộp mọi ô thẳng thành một lệnh (theo `w_run_len` của Dijkstra 3D) |
| Xe áp đuôi tường sau (vừa lùi ép), bước kế đi thẳng | `BackWall_CanGoStraight` → `Straight_Start` với `st_start_off = BACK_FWD_MM` → `HW_Straight(..., start_off_mm)` → `Motion_LoadStraight(..., start_off_mm)` | Đi luôn từ tường, quãng đoạn bắt đầu ở −54 mm (11/12/2026) |
| Xe áp đuôi tường sau, bước kế không phải đi thẳng | `ACT_BACK_TO_CENTER`: `HW_Straight(BACK_FWD_MM, BACK_FWD_MMS, ...)` | Tiến 54 mm ra tâm ô rồi quyết định lại |
| Đang chạy thẳng, mỗi chu kỳ 2 ms | `Motion_PID_Step_2ms` → `Motion_Update` (`Stop_Profile` + `Wall_FrameUpdate`/`Wall_FrameSlew` + `PostEdge_Update` + `SideWallHold_Update` + `Wall_CenterOffset` vùng chết liên tục 10 mm + `Straight_HeadI` + `Wall_Avoid` + kẹp bám ngang tổng) | Xả góc `Wall_Frame` tối đa `0,12° / 2 ms`; đồng bộ cạnh mất tường `±20 mm` (mốc 24 mm sau tâm ô); né khi khe đo được < 30 mm |
| Đang chạy, trục bánh tới điểm đọc ô k (`k × 180 − 115 mm`) | `Straight_SenseCell(k)` (bỏ qua ở MODE 2) → `Straight_Replan(k)` | Đọc tường lúc chạy chỉ điền cạnh chưa biết: vách bên theo `Motion_GetSideWallConfirmed` (`≤ 80 mm`), tường trước `< 200 mm` |
| Kế hoạch dài ra / ngắn lại | `Straight_Send` → `HW_Straight` → `Motion_UpdateStraight` | Dài ra: chạy tiếp không giảm tốc; ngắn lại: hãm vừa kịp |
| Phía trước có ô có thể phải rẽ | `Straight_SetSlow` → `slow_dist_mm = j × 180 − Curve_NormalD()` (đầu cung, 81,8 mm), `exit_speed_mms = v_vào` | Ô còn dưới 2 ô: giữ đều tốc độ vào cua theo hồ sơ |
| Phải rẽ trái / phải ở ô k khi đang chạy | `Straight_ChainTurn` → `HW_ChainCurve(dir, corner, exit, wide, emg, force)` → `Motion_ChainCurve` | Không dừng; ngắt tự cua rồi `Motion_LoadChainExit`. `emg` = ô 1 ngay sau cua nối (cua khẩn cấp), `force` = dò map không từ chối vì tốc độ |
| Nối cua bị từ chối (`CHAIN_REFUSED`) | `Robot_DecideNextState` đặt đích = tâm ô k, rồi `Turn_Toward` → `HW_Pivot` → `Motion_LoadPivot` | Dừng ở tâm ô k rồi quay tại chỗ; dò map in `QUAY 90 DU PHONG lan N` |
| Vừa ra khỏi cung | `Straight_FromCorner` (khi `HW_CurveExits()` đổi) | Đoạn thẳng mới, xe vẫn chạy |
| Đứng im rung / dừng ở `ST_STRAIGHT_BRAKE` | `Motion_Update` (`STRAIGHT_BRAKE_HOLD_MMS` 50 mm/s, `straight_hit` + `MOVE_RETRY_MM` 10 mm) | Hết rung quanh 0; quá `HSM_BRAKE_TIMEOUT_TICKS` (2,5 s) → lỗi quá giờ |
| Mắt bên thấy tường phía rẽ ngay trước cung | `EVT_CURVE_BLOCKED` → `Motion_LoadBrakeFromCurve` → `Straight_Done(MRES_CURVE_BLOCKED)` | Dừng ở tâm ô góc, ghi tường không đè |
| Mắt trước chặn xe giữa đường (`≤ WALL_TARGET_MM` 25,5 mm) | `EVT_FRONT_WALL_STOP` → `Motion_LoadBrake(1)` → `Straight_Done(MRES_FRONT_WALL)` | Ghi tường trước chắc chắn (đè) |
| Đứng ở tâm ô, phải quay / quay đầu | `Turn_Toward` → `Uturn_Deg` (`MAZE_UTURN_PICK_SIDE = 1`, `HW_LateralMM`) → `HW_Pivot` → `Motion_LoadPivot` | Quay đầu về phía rộng hơn theo lệch ngang ước lượng lúc chạy (đứng ở ngõ cụt chùm tia mắt bên trúng cả tường trước); HSM giới hạn 4 s (`HSM_PIVOT_TIMEOUT_TICKS`) |
| Căn tường trước khi quay đầu (**đã tắt 01/12/2026**) | `MAZE_ALIGN_ON_FRONT_WALL` = 0 và bỏ `FEAT_FRONT_WALL_ALIGN` (trước đây: `CMD_REQ_ALIGN_FRONT`) | Chỉ kích hoạt lại nếu đặt `MAZE_ALIGN_ON_FRONT_WALL` ≠ 0 |
| Quay đầu xong ở ngõ cụt có tường sau (`MAZE_BACK_ALIGN_ON_UTURN = 1`) | `Maze_OnEnterDecide` → `CMD_REQ_ALIGN_BACK` (`ST_ALIGN_BACK_PUSH` → `ZERO`) | Lùi ép tường sau, `Motion_AlignBackSnap` (khi lệch `≥ 1,5°`), zero gyro; thành công thì **không** tiến về tâm ô (`at_back_wall`, đọc vách bên tại đây); quá 6 s → `MRES_FAILED`. Lùi ép định kỳ (`MAZE_ALIGN_EVERY_TURNS`) tắt từ 11/12/2026 |
| Tới ô đích khi đang dò | `Straight_Replan`: `Explore_PassGoal` → `Phase_Advance`, `save_pending` (không dừng); lần dừng kế `Decide` bước 1a → `CMD_REQ_CHECKPOINT` | HSM `ST_RUN_CHECKPOINT` gọi `MM_Save_Map(GOAL)` |
| Lỗi chuyển động / hết đường ở MODE 1 / 3 | `Try_Recover` (HSM) → `MRES_RECOVER` → `Map_ForgetRecent` | Xóa tường 2 ô ghi gần nhất, dò tiếp (tối đa 3 lần / lượt) |
| Xong giai đoạn cuối ở (0,0) nhưng chưa nhìn Bắc | `Turn_Toward(DIR_N)` | Sẵn sàng cho lượt sau |
| Bị nhấc / va chạm / mất tải bánh khi đang chạy | `Lift_Lock` / `MM_EncSlip_ISR` → TIM9 `FAULT_*` → `ST_PAUSE_SAVE` → `Maze_OnPauseRecordPose` | Chạy tiếp: `Motion_SetOriginISR` + `Maze_OnResume` sau 3 s đứng im |
| Lệch hướng > 30° khi quay / cua hoặc quá giờ (gồm `ST_STRAIGHT_BRAKE` 2,5 s) | `FAULT_MOTION_ABORT` / `FAULT_MOTION_TIMEOUT` → `ST_ERR_LOG_SAVE` | In lỗi, `Trace_Dump()` (`#TRACE_BEGIN..END`), lưu Flash `ERROR`, gửi bản đồ, 3 bíp |

## 6. Hàm KHÔNG dùng khi giải mê cung

Các hàm dưới đây **chặn luồng chính** (chờ xe chạy xong, hoặc có `HAL_Delay`, hoặc in nhiều qua UART). Trong bản build mặc
định `APP_MAZE == 1` (`MOTION_HSM`), HSM dùng bộ API không chặn `Motion_Load*` / `Robot_SubmitMotionCmd` và các hàm blocking
(`Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`) đã bị khóa không cho chạy mê cung; còn các bài test cũ đã tắt bởi
`APP_OLD_TESTS = 0` trong `app_config.h`:

| Hàm | Vì sao không dùng | Bộ giải / HSM dùng thay bằng |
| :--- | :--- | :--- |
| `Move_Straight` | Chờ tới khi xong, cuối đoạn còn tự `Wall_Align` | `HW_Straight` → `Motion_LoadStraight` / `Motion_UpdateStraight` |
| `Turn_Angle`, `Turn_Left`, `Turn_Right` | Chờ tới khi xong; `Turn_Left(90)` / `Turn_Right(90)` còn là cua cong đứng riêng | `HW_Pivot` → `Motion_LoadPivot` |
| `Smooth_Turn_Begin`, `Smooth_Turn_Left_90`, `Smooth_Turn_Right_90`, `Smooth_Turn_Test` | Cua bắt đầu và kết thúc đứng yên (`Smooth_Turn_Test` đã bọc `#if APP_OLD_TESTS`) | `HW_ChainCurve` → `Motion_ChainCurve` (cua nối từ đoạn đang chạy) |
| `Wall_Align`, `Wall_Align_Begin`, `Back_Align`, `Back_Align_Begin` | Hàm test / API blocking (hoặc polling ngoài HSM khi `APP_MAZE == 0`) | `CMD_REQ_ALIGN_FRONT` / `CMD_REQ_ALIGN_BACK` (`Motion_LoadAlignFront` / `Motion_LoadAlignBack`) |
| `Motion_Begin`, `MPU6500_ZeroGyroZ` | Chờ đo lại gyro 0,5 s | `Motion_SetOriginISR` + `Gyro_Zero_ISR_Begin` / `Gyro_Zero_ISR_Step` (không chặn trong ngắt) |
| `PID_Test`, `Rectangle_Test`, `Straight_Test`, `Curve_Test`, `Back_Align_Test`, `Gyro_Wall_Test`, `Gyro_Spin_Calibrate`, `Motor_Char_Sequence`, `MPU6500_Test`, `Wall_Scan_4Cells_Test`, `Maze_FullExplore_Loop_Test`, `Max_Accel_Brake_Test`, `Curve7_Single_Test`, `Diag_Zigzag_Test` | Bài test riêng (`APP_MAZE == 0` hoặc `test_override_isr = 1`, một số bài cũ bọc `APP_OLD_TESTS`), có `HAL_Delay` / chờ nút IR | — |
| `print_LED`, `print_mpu6500`, `print_collision`, `print_SpeedPID`, `Maze_PrintMap`, `Collision_LogPrint` | In qua UART 9600 baud: 60–100 ms mỗi dòng | Chỉ gọi khi xe đứng yên |

Ngược lại, vài hàm chặn **được** HSM dùng nhưng chỉ ở trạng thái tĩnh khi xe đã phanh: `UART_Print` / `MM_Print` (thông báo),
`MM_Save_Map` (`Flash_SaveMap`: vài ms, xóa sector khi đầy 1–2 s), `Maze_SendMap` (~1 s), `MPU6500_Setup` (`ST_BOOT_IMU_CALIB`).

## 7. An toàn trong lúc chạy

```mermaid
flowchart TD
    S1["Callback I2C: Lift_Update (lệch nghiêng/vz khi lift_gate_t<=0, hoặc lật) hoặc Collision_Update (nếu FEAT_COLLISION_DETECT=1)"] --> S2["Lift_Lock: chỉ set robot_lifted = 1, imu_state, tắt LED PB15"]
    S2 --> S3["HSM TIM9 bước 1 (+ MM_EncSlip_ISR): bật FAULT_LIFTED / CRASHED / ENC_SLIP"]
    S3 --> S4["Robot_DecideNextState: từ SUPER_ACTIVE_RUN -> ST_PAUSE_SAVE (trừ ST_ALIGN_BACK_PUSH chỉ xét FAULT_LIFTED), bước 3 Motion_BrakeHold"]
    S4 --> S5["Main ST_PAUSE_SAVE: Maze_OnPauseRecordPose chốt ô, in TAM DUNG (+ VA CHAM), MM_Save_Map LIFTED (bỏ qua nếu MODE 2)"]
    S5 --> S6["ST_PAUSE_WAIT_FLAT -> ST_PAUSE_HOLD_3S: đứng im 3 s (MM_Still_Holding_ISR) và hết nhấc"]
    S6 -->|"EVT_STILL_3S_DONE"| S7["ST_PAUSE_RESUMING: Motion_SetOriginISR, Maze_OnResume, in CHAY TIEP -> ST_RUN_DECIDE"]
```

- Người dùng phải đặt xe lại đúng ô và hướng đã in; code không tự kiểm tra vị trí sau khi đặt lại.
- Đi thẳng **không** còn bị hủy vì lệch hướng > 30°. Đi thẳng chỉ dừng vì: tới đích đoạn, mắt trước chặn (≤ 25,5 mm),
  quá giờ đoạn thẳng, bị nhấc, mất tải bánh hoặc va chạm (khi bật). Quay tại chỗ và cua vẫn hủy khi lệch quá `MOTION_ABORT_DEG` (30°).
- Ngưỡng va chạm (`COLLISION_*`) chưa hiệu chỉnh trên xe nên `FEAT_COLLISION_DETECT` mặc định **TẮT** trong `FEAT_DEFAULT`
  (từ 30/11/2026); xem [hardware-integration.md](hardware-integration.md).
