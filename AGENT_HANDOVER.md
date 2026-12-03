# Chuyển giao dự án firmware Micromouse cho agent mới

Tài liệu này dành cho agent AI (Claude Code hoặc tương đương) tiếp quản repo. Hãy đọc hết trước khi sửa bất cứ thứ gì.
Trạng thái tại 02/12/2026: nhánh `testflastspeed`, commit `993ac19`, cộng các thay đổi **chưa commit** của người dùng.
Các thay đổi đó gồm mốc LED trước, Flash v3 và loạt cập nhật `docs/`.

---

## 0. Vai trò và cách làm việc với người dùng

- Bạn bảo trì firmware C nhúng của một robot micromouse 16×16, chạy trên STM32F411CEU6.
- Người dùng viết tiếng Việt, nên **trả lời bằng tiếng Việt**. Comment trong code cũng tiếng Việt. Mọi chuỗi gửi qua UART/USB là
  **tiếng Việt không dấu (ASCII)**.
- Người dùng thường gửi log UART/USB hoặc số đo, rồi yêu cầu một tính năng hay một thông số cụ thể. Làm **đúng phạm vi được yêu
  cầu**:
  - Được hỏi "phân tích lỗi" thì phân tích và đề xuất, **hỏi trước khi sửa code**. Đã có lần agent tự sửa thêm và người dùng
    yêu cầu hoàn tác: các bản sửa "tường giả do IR trước dừng nhầm" (xem mục 6).
  - Yêu cầu mơ hồ về hành vi (cách làm, đo ở đâu, dùng kết quả để làm gì) thì hỏi bằng câu hỏi có phương án. Ghi rõ phương án
    bạn đề xuất kèm số liệu. Người dùng trả lời câu hỏi kiểu này rất nhanh.
  - Khi người dùng viết "tiếp tục đến khi hoàn thành", hãy làm hết danh sách mà không dừng lại hỏi.
- **Không commit, không push, không tạo nhánh** khi chưa được yêu cầu.
  - Repo luôn có nhiều thay đổi chưa commit của người dùng.
  - **Không bao giờ** chạy `git checkout -- <file>`, `git reset --hard`, `git clean`, `git stash` lên các file đó.
- **Không tự sửa `Core/Inc/app_config.h` hay khối `WHILE` trong `main.c`** để build biến thể khác. Người dùng đổi hai file này
  liên tục trong IDE, có khi ngay giữa phiên làm việc. Đã có lần lệnh `sed` bật/tắt `APP_MAZE` ghi đè mất cài đặt của người dùng.
  Xem cách build an toàn ở mục 7.
- Kết thúc mỗi việc bằng báo cáo tiếng Việt gồm:
  - đã làm gì, ở file nào (link dạng `[file](path)`);
  - đã kiểm tra bằng gì (build bao nhiêu cảnh báo, mô phỏng);
  - **chưa chạy trên xe thật**;
  - **chưa commit**.

## 1. Đọc trước khi làm (theo thứ tự)

1. **`CLAUDE.md`** ở gốc repo, viết tiếng Anh, rất dài. Đây là nguồn sự thật về kiến trúc, mọi quyết định, mọi số liệu và lịch
   sử: cái gì đã đo trên xe, cái gì mới mô phỏng.
   - Đọc kỹ các mục: *Project*, *Build, flash, debug*, *CubeMX code generation rules*, *Runtime architecture* (nhất là
     **HSM**), *Gotchas*.
   - Các mục khác chỉ tìm theo từ khóa khi task cần.
   - Mục mới nhất nằm ở đầu phần Runtime architecture: các mục ngày 01/12, gồm *Speed profiles*, *LED centre calibration*,
     *Front LED reference*, *LED retune*, *Wide arc for the fast run* và *MODE 1 error recovery + periodic back-align*.
2. **`docs/README.md`** và các file trong `docs/`, viết tiếng Việt, mô tả theo code hiện tại. Bộ này do người dùng hoặc agent
   khác bảo trì theo prompt riêng. Chỉ sửa `docs/` khi được yêu cầu.
3. **`Core/Inc/app_config.h`** và khối `/* USER CODE BEGIN WHILE */` trong **`Core/Src/main.c`**, để biết người dùng *đang*
   build gì.
4. `git status`, `git log --oneline -5`.

## 2. Tổng quan

| Hạng mục | Nội dung |
|---|---|
| MCU / công cụ | STM32F411CEU6 (Cortex-M4F, 60 MHz). STM32CubeIDE 1.19, CubeMX 6.15, HAL F4 1.28.3, GCC 13.3 (`-O0 -g3`, `-std=gnu11 -Wall`, hard-float, newlib-nano có `%f`) |
| Ngoại vi | 4 mắt IR qua ADC1+DMA, thứ tự `adc_value[0..3]` = FL, L, R, FR. Động cơ DRV8833 dùng TIM1/TIM5 20 kHz. Encoder TIM3 (trái) và TIM2 (phải) chế độ **TI12**, `ENCODER_CPR` 140. IMU MPU6500 (chip là MPU9250, WHO_AM_I 0x71) qua I2C1 + DMA. Ngắt điều khiển TIM9 2 ms. HC-05 trên USART1 **9600** (PC: COM8). USB CDC. Còi PB8. LED PB14/PB15 |
| Hai biến thể build (`app_config.h`) | `APP_MAZE` 1: bản mê cung đầy đủ chạy bằng HSM, `while(1)` chỉ gọi `Robot_MainExecute()`. `APP_MAZE` 0: bản test với API chặn (`Straight_Test`, `Curve_Test`, `Motor_Char_Sequence`, `print_LED`...). `APP_OLD_TESTS` bật/tắt các bài test của động cơ cũ |
| Lúc giao (02/12) | `APP_MAZE` 1, `APP_OLD_TESTS` 0, `main.c` gọi `Robot_MainExecute()`. Build đầy đủ: text 149 804 / data 1 080 / bss 54 568 B, 0 cảnh báo |
| Chế độ chạy | Che mắt IR trái N lần: 1 = dò tiếp bản đồ trong Flash, 2 = chạy nhanh tới đích rồi về, 3 = dò mới (xóa bản đồ). Sau đó còi xác nhận, chờ an toàn, đo lại gyro rồi chạy |
| Công cụ PC | `maze/maze_viewer.py` (Tkinter, nhận bản đồ qua HC-05, lưu `#TRACE` khi lỗi). `tools/motor_char_report.py` (nhận CSV qua USB từ các bài đo, xuất HTML) |
| Phần không thuộc firmware | `Simulator/mms-c/` (thuật toán cho trình mô phỏng mms) và `Simulator/mazefiles/classic/` (523 mê cung thi, gitignored). IDE chỉ biên dịch `Core`, `Drivers`, `Middlewares`, `USB_DEVICE` |

Các module (header trong `Core/Inc/`):
- `robot_hsm.c` – máy trạng thái phân cấp (HSM).
- `pid.c` – động cơ, PID vận tốc, đi thẳng, cua, lùi ép tường, các bài test.
- `solving_maze.c` – flood fill, đi liền nhiều ô, nối cua.
- `mode_manager.c` – các dịch vụ `MM_*`: còi, chọn mode, lưu Flash, mốc LED.
- `flash_storage.c` – lưu bản đồ ở sector 7.
- `adc.c` – IR, quy đổi ra mm.
- `mpu6500.c` – IMU, phát hiện nhấc xe.
- `collision.c` – phát hiện va chạm.
- `motor_char.c` – đo đặc tính động cơ.

## 3. Quy tắc KHÔNG ĐƯỢC PHÁ

### 3.1 CubeMX / mã sinh tự động
- `version1.ioc` là nguồn sự thật cho chân, clock, ngoại vi, DMA và NVIC. Muốn đổi thì đổi trong CubeMX rồi sinh lại code.
  **Không sửa tay file `.ioc`.**
- Trong file sinh tự động (`main.c`, `stm32f4xx_it.c`, `stm32f4xx_hal_msp.c`, `USB_DEVICE/`), chỉ viết code **bên trong** cặp
  `/* USER CODE BEGIN x */ … /* USER CODE END x */`. Code ngoài đó sẽ mất khi sinh lại.
- Không sửa `Drivers/` và `Middlewares/` (mã của hãng).
- **Không bật** tùy chọn CubeMX "Generate peripheral initialization as a pair of .c/.h files per peripheral". Nó sinh ra
  `Core/Src/adc.c` riêng và ghi đè `adc.c` của dự án.
- Thứ tự khởi động trong `main.c` là `ADC_IR_Start()` → `Motor_Init()` → `Robot_FSM_Init()` → bật ngắt TIM9 **cuối cùng**.
- Thêm file `.c` mới thì IDE phải Refresh (F5), hoặc phải thêm file vào `Debug/Core/Src/subdir.mk` và `Debug/objects.list`
  cho build dòng lệnh. Nếu không sẽ gặp lỗi `undefined reference` lúc link.

### 3.2 HSM (`robot_hsm.c`, chỉ có ở `APP_MAZE` 1)
- **Chỉ có một chỗ ghi trạng thái:** `HSM_Transition()`, và chỉ `Robot_DecideNextState()` (chạy trong ngắt TIM9) gọi nó.
  Luồng chính **không bao giờ** gán `g_robot.state`.
  - Kiểm tra: `grep -n "\.state *=" Core/Src/*.c` chỉ được ra dòng khởi tạo và dòng trong `HSM_Transition`.
- Mã trạng thái 16 bit = Super[15:12] | Group[11:8] | Leaf[7:0]. Danh sách trạng thái nằm trong CLAUDE.md, mục HSM.
- **Ngắt TIM9 (`Robot_ISR_2ms_Update`) chạy đúng 4 bước theo thứ tự:**
  1. cảm biến và cờ lỗi;
  2. bộ phân xử (arbiter), rồi ghi vết cờ (`Trace_Log`);
  3. phản xạ động cơ: trạng thái chuyển động thì chạy `Motion_PID_Step_2ms`, còn lại thì `Motion_BrakeHold`;
  4. `MPU6500_Tick()`.
- Luồng chính chỉ gửi lệnh qua `Robot_SubmitMotionCmd` (điền `g_robot.goal` rồi bật bit `CMD_*`, có tắt ngắt), `Robot_SetCmd`
  hoặc `Robot_RequestError`.
  - Bộ phân xử "ăn" toàn bộ cờ sự kiện và cờ lệnh mỗi chu kỳ. Lệnh không hợp với trạng thái hiện tại thì bị bỏ.
  - Thêm trường vào `MotionGoal_t` thì mọi chỗ khởi tạo phải là `MotionGoal_t g = { 0 };`.
- **Một chuyển động không tự kết thúc.**
  - `pid.c` báo bằng `MFIN(result, evt, mres)`, tức gọi `Robot_MotionReport`, hoặc bằng `MEVT(EVT_PHASE_DONE)`.
  - Cờ `mech_done` giữ mục tiêu bằng 0 cho tới khi trạng thái đổi.
  - Bộ phân xử nạp tham số khi chuyển trạng thái qua các hàm `Motion_Load*`.
- **API chặn** (`Move_Straight`, `Turn_Angle`, `Wall_Align`, `Back_Align`, các bài `*_Test`) chỉ chạy đúng ở `APP_MAZE` 0. Ở bản
  HSM, bộ phân xử ghi đè `motion_mode` mỗi chu kỳ.
- `HSM_Transition` xóa `leaf_timeout_ticks`. Muốn đặt giới hạn thời gian cho trạng thái lá thì đặt **sau** khi chuyển.
- Thời gian trong ngắt chỉ tính bằng `g_robot.tick_2ms`. `HAL_GetTick` chỉ dùng ở luồng chính.

### 3.3 Ngắt và thời gian thực
- Mọi IRQ ngoại vi ở mức ưu tiên 0, SysTick ở 15. Vì vậy **cấm `HAL_Delay`, cấm timeout dựa trên tick, cấm in (`CDC_Print`,
  `UART_Print`, `print_*`), cấm thao tác Flash và cấm I2C chặn** trong ngắt hoặc callback HAL.
- Luồng chính phải **nhanh** lúc xe chạy. Chặn khoảng 20 ms là đủ để lỡ điểm nối cua.
  - Chỉ in hoặc ghi Flash khi xe đứng yên: ở `ST_RUN_DECIDE`, PAUSE hoặc ERROR.
  - Ở 9600 baud, mỗi ký tự mất khoảng 1 ms.
- `CDC_Print` không bao giờ được chặn khi không cắm USB. Không gọi thẳng `CDC_Transmit_FS`.

### 3.4 Bộ giải mê cung (`solving_maze.c`)
- Phân lớp:
  - **Lớp thuật toán** (bản đồ, flood fill, lập kế hoạch) không đụng phần cứng.
  - Chỉ các hàm `static HW_*` mới gọi cảm biến, API chuyển động và lệnh HSM.
- **Không dùng stdio.** In bằng `Str_Put` / `Str_PutU16` / `Str_SendLine`.
- Viết theo phong cách gần MISRA: mỗi `if/else` đều có ngoặc, `U` cho hằng không dấu, không đệ quy, không cấp phát động.
- Các `#define` cấu hình đều bọc `#ifndef` để mô phỏng trên máy tính ghi đè được.
- Bản đồ:
  - 1 byte cho mỗi ô, chỉ số `maze_map[x][y]` (Flash lưu `x*16+y`).
  - Bit tường N=1, E=2, S=4, W=8; bit "đã biết" = bit tường << 4.
  - Hướng N=0, E=1, S=2, W=3.
  - Mỗi cạnh được ghi ở cả hai ô (`Map_SetEdge`).
  - Ô (0,0) luôn có tường Đông (luật thi).
  - Khi gửi lên PC, dòng `#ROW y` in theo x = 0..15.
- Không còn máy trạng thái riêng. HSM gọi các hàm `Maze_OnEnterDecide`, `Maze_SenseWalls_OnStraight`,
  `Maze_OnPauseRecordPose` và `Maze_OnResume`.

### 3.5 Flash (`flash_storage.c`, sector 7)
- Sector 7 là nhật ký ghi nối tiếp (append log) gồm các bản ghi `FlashMapData`, có CRC32.
  - Phiên bản hiện tại là **v3, 296 B** (`FLASH_MAP_VERSION` 3).
  - Vẫn đọc được bản v2 (288 B) và v1 (280 B) qua `Load_Old`.
  - Lần ghi v3 đầu tiên lên một sector cũ sẽ xóa sector (`migrate`).
- **Đổi cấu trúc `FlashMapData` thì phải làm đủ 5 việc:**
  1. tăng phiên bản;
  2. thêm một bậc `Load_Old` cho phiên bản cũ;
  3. thêm `_Static_assert` về offset;
  4. cập nhật `MM_Save_Map` và hàm `*_FromRecord` tương ứng;
  5. chạy lại bài kiểm tra Flash trên máy tính (mục 7).
- Chỉ ghi Flash khi xe **đứng yên**. Lúc ghi/xóa, CPU dừng đọc lệnh nên mọi ngắt bị hoãn.
- Nạp chương trình bình thường giữ nguyên sector 7. Xóa toàn chip (full chip erase) sẽ mất bản đồ.

### 3.6 Quy ước dấu và đơn vị
- Trong `pid.c`, góc dương là quay **trái**. `MotionGoal_t.turn_dir` theo đặc tả HSM thì −1 là trái. `target_angle_deg` dương là
  trái.
- `yaw_angle` và `heading_target` **không bao giờ quấn về 0–360** (hướng tuyệt đối). Chỉ quấn khi in ra màn hình.
- `YAW_SIGN` −1 (chip gắn ngược), `YAW_SCALE` 1.0016.
- Vận tốc tính bằng mm/s, khoảng cách bằng mm. IR mắt bên đã quy đổi ra mm (mép thân → tường). IR mắt trước vẫn so ngưỡng theo
  thang IRFR, với FL quy đổi qua `IR_FL_ToRef`.
- Mọi thông số chỉnh tay và mọi cấu hình chân/dấu nằm trong `pid.h`. Cấu hình mê cung nằm trong `solving_maze.h`.

### 3.7 Thông số
- **Không đổi hệ số PID, ngưỡng IR, tốc độ hay giới hạn gia tốc** nếu không được yêu cầu.
  - Nhiều giá trị đến từ số đo của người dùng hoặc từ một lựa chọn có lý do đã ghi trong CLAUDE.md.
  - Muốn đổi thì đề xuất trước, kèm số liệu.
- Khi đổi, ghi giá trị cũ vào comment theo mẫu `(trước X)` và ghi ngày.

## 4. Trạng thái hiện tại (02/12/2026)

| Hạng mục | Giá trị / vị trí |
|---|---|
| Tốc độ | Dò map và quay về 400 mm/s (`MAZE_SEARCH_SPEED_MMS`; `MAZE_RETURN_SPEED_MMS` = search). Chạy nhanh 2000 mm/s (`MAZE_RUN_SPEED_MMS`) |
| Hồ sơ chuyển động (`pid.h` `MP_*`) | BASE dùng cho bản test và Curve_Test. SEARCH: hãm 3000, ramp 3750, cua giống BASE (vào 339 / giữa cung 243 mm/s). RUN: hãm 3500, ramp 4375, cung nhỏ vào 518 / giữa 428 |
| Cung rộng (chỉ khi chạy nhanh) | `CURVE_WIDE_LEN_MM` 220, `MP_WIDE_A_WHEEL_MMS2` 3000: vào 710 / giữa 561 mm/s. Chỉ dùng khi ô góc là ô thứ ≥ 2 của đoạn thẳng và sau góc còn ≥ 2 ô (`MAZE_WIDE_TURN` 1) |
| Căn tường | Căn tường trước **tắt** (`MAZE_ALIGN_ON_FRONT_WALL` 0, không có trong `FEAT_DEFAULT` = 0x1FBB). Lùi ép tường sau khi quay đầu ở ngõ cụt (`MAZE_BACK_ALIGN_ON_UTURN` 1). Lùi ép định kỳ sau mỗi 3 lần rẽ 90° (`MAZE_ALIGN_EVERY_TURNS` 3), không áp dụng lúc chạy nhanh |
| Gỡ lỗi MODE 1 | Gặp lỗi lệch hướng, quá giờ hoặc hết đường thì xóa tường của 5 ô ghi gần nhất rồi dò tiếp, tối đa 3 lần/lượt (`MAZE_RECOVER_*`, `MRES_RECOVER`) |
| IR bên | Bảng mm riêng từng mắt (`adc.c`): trái 19 điểm (10–100 mm), phải 27 điểm (10–140 mm). Ngưỡng có vách `WALL_SIDE_PRESENT_MM` 80 |
| IR trước | Bảng FL→FR 17 điểm (`IR_FL_SAT` 3840). Ngưỡng `WALL_TARGET_IR` 3000, `WALL_SLOW_IR` 450, `WALL_STOP_IR` 3500, `MAZE_FRONT_FAR_IR` 400, `MAZE_FRONT_NEAR_IR` 700 (lấy **trung bình** 2 mắt) |
| Nút ảo (mắt IR trái) | Nhấn > 3300, nhả < 2700 (`UI_IR_*`) |
| Mốc LED (chỉ MODE 3 đo) | Mốc giữa ô của mắt bên, dùng để cân giữa ô. Mốc mắt trước: quay trái 90° nhìn tường Tây, đo, **chỉ lưu và in**, rồi quay về Bắc. Cả hai lưu trong Flash v3; MODE 1/2 và lúc bật nguồn nạp lại |
| PID | Trái Ks 384 / Ks_rev 600 / Kf 0.607 / Ka 0.349 / Kp 6.07 / Ki 7.40. Phải 292 / 0 / 0.554 / 0.244 / 5.54 / 8.79. `ROT_*` feedforward khi quay. `PWM_MAX` 2168 |
| An toàn | Phát hiện nhấc xe (IMU) và trượt encoder thì tạm dừng; đặt lại xe và đứng yên 3 s thì chạy tiếp. Phát hiện va chạm đang **tắt** (`FEAT_COLLISION_DETECT`, ngưỡng chưa chỉnh). Ghi vết cờ in ra khi có lỗi (`#TRACE_BEGIN…#TRACE_END`) |

## 5. CHƯA chạy trên xe thật (đừng coi là đã đúng)

- Toàn bộ quy trình mê cung trên HSM với động cơ mới, bao gồm tốc độ 0.4 / 2 m/s và cả hai loại cung.
- Độ bám bánh: gia tốc ngang 0.46 g, gia tốc hãm 0.31–0.36 g. Khe hở của cung rộng.
- Bảng IR mới, nhất là mắt phải khi **không có vách**: phải đọc < 650, nếu không sẽ thành vách giả.
- Ngưỡng tường trước, cổng chống báo nhầm nhấc xe (`LIFT_GATE_*`), sửa hệ hướng theo vách (`WALL_FRAME_*`).
- Gỡ lỗi MODE 1, lùi ép tường định kỳ, mốc LED giữa ô và mốc LED trước, Flash v3.
- PID với `Kp = 10·Kf`. Trên giá kê, mô hình dự đoán **gần dao động**, nên đừng chạy bài 5 (vòng kín) trên giá kê.
- Những gì đã có số đo thật (động cơ trên giá/sàn, Curve_Test, Gyro_Wall_Test...) đều được ghi rõ ngày và đường dẫn log trong
  CLAUDE.md.

## 6. Quyết định của người dùng, phải tôn trọng

- **Tắt căn tường trước.** Hướng gyro được giữ bằng sửa hệ hướng theo vách bên, lùi ép tường sau và đặt lại hướng khi lùi ép.
- **Các bản sửa "IR trước dừng nhầm ghi tường giả" đã bị hoàn tác** theo yêu cầu (02/12): so ngưỡng bằng mắt yếu hơn, chạy tiếp
  sau khi dừng nhầm, tự gỡ vùng bị bao kín, in ảnh chụp lúc dừng.
  - Bản ghi phân tích còn trong bộ nhớ của agent cũ. Bản sao code nằm ở scratchpad (`hsmsim/src_heal2`).
  - Đừng tự thêm lại. Nếu lỗi tái diễn, đề xuất và **hỏi trước**.
- Gỡ lỗi MODE 1 nghĩa là **xóa dữ liệu 5 ô**. Người dùng đã nói rõ: "không đi lùi lại".
- Lùi ép tường định kỳ sau mỗi 3 lần rẽ là chọn lựa của người dùng. Người dùng chấp nhận thời gian dò map tăng khoảng 1.3–2.4
  lần. Núm chỉnh là `MAZE_ALIGN_EVERY_TURNS`.
- Mốc LED trước đo ngay tâm ô dù 2 mắt bão hòa (mũi cách tường khoảng 14 mm), và **chỉ lưu + in**.
- Cung rộng chỉ dùng khi chạy nhanh. Dò map và quay về dùng cung 140 mm với hồ sơ SEARCH.

## 7. Build và kiểm tra

**Build biến thể người dùng đang đặt** (Git Bash, ở gốc repo). Không sửa `app_config.h`:
```bash
TC=/c/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins
export PATH="$TC/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.win32_1.0.0.202411081344/tools/bin:$TC/com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.0.202409170845/tools/bin:$PATH"
make -C Debug -j8 all 2>&1 | grep -E "warning|error|^ +[0-9]+"   # phải 0 cảnh báo
```

**Kiểm tra biến thể còn lại ngoài cây thư mục.** Chép `app_config.h` vào một thư mục tạm, đổi `APP_MAZE` ở bản chép, rồi đặt thư
mục đó **đầu tiên** trong danh sách `-I`:
```bash
TMP=/tmp/cfg; mkdir -p $TMP
sed 's/^#define APP_MAZE          1/#define APP_MAZE          0/' Core/Inc/app_config.h > $TMP/app_config.h
cd Debug && for f in pid robot_hsm solving_maze mode_manager flash_storage main; do
  arm-none-eabi-gcc ../Core/Src/$f.c -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c \
   -I$TMP -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy \
   -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../USB_DEVICE/App -I../USB_DEVICE/Target \
   -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc \
   -O0 -ffunction-sections -fdata-sections -Wall --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o $TMP/$f.o; done
```
Nếu file `app_config.h` đang là `APP_MAZE 0` thì đảo lệnh `sed` cho phù hợp. Cảnh báo phát sinh từ `main.c` của người dùng, ví
dụ gọi một hàm bị ẩn bởi `APP_OLD_TESTS`, không phải lỗi của bạn: chỉ báo lại cho người dùng.

**Nạp chương trình:** chỉ làm khi người dùng yêu cầu. Lệnh nằm trong CLAUDE.md (`STM32_Programmer_CLI ... -w Debug/version1.elf
-v -rst`).

**Mô phỏng trên máy tính.** Dùng gcc MSYS2 ở `/c/msys64/ucrt64/bin`. Các bộ mô phỏng nằm trong thư mục scratchpad **tạm** của
phiên cũ:
`C:\Users\ADMIN\AppData\Local\Temp\claude\1a43b02a46cf0dea\657eb6f5-9ee2-45d7-8d5d-2b826a9cd777\scratchpad\`.
Thư mục này **có thể đã bị xóa**. Nếu còn, nên đề nghị người dùng chép sang `tools/sim/` để giữ lâu dài. Nội dung:
- `hsmsim/`: mô phỏng toàn xe, biên dịch các file **thật** `robot_hsm.c`, `pid.c`, `solving_maze.c`, `mode_manager.c`, `adc.c`.
  - Mô hình bánh xe có ROT 0.3 / YAWF 650. IR dò tia trên file mê cung. Flash và IMU là giả lập.
  - Build bằng `PATCH='sed -i -e "s/^#define APP_MAZE          0/#define APP_MAZE          1/" -e "s/^#define APP_OLD_TESTS     1/#define APP_OLD_TESTS     0/" app_config.h' SRCDIR=src_x OUTEXE=hsmsim_x.exe sh run2.sh`.
    Script chép nguồn từ repo rồi sửa trên **bản chép**.
  - Hồi quy 13 mê cung (MODE 3 rồi MODE 2): `sh sweep13.sh hsmsim_x.exe sw_x`, xem kết quả bằng `sh summ.sh sw_x`.
  - Chạy lẻ: `hsmsim.exe <file mê cung> <chuỗi mode, vd "31"> <test> <t_max>`.
  - Các test (tham số thứ 3): `none`, `motor_off`, `curve_off`, `crash_off`, `crash_on`, `backpush`, `lift`, `poison`,
    `flglare`, `flglare1`, `yawkick1`.
  - Biến môi trường: `ROT`, `YAWF`, `QUIET`, `FRONTK`, `IRRK`, `LATSTAT`, `TRACE`, `STICK`, `GNOISE`.
  - Kết quả cần đạt: 13/13 chạy xong, `loi 0`, va chạm (`cham`) chỉ có cột `EP_SAU` (lùi ép tường có chủ đích).
- `flashtest/`: kiểm tra `flash_storage.c` thật trên Flash giả lập. Trước khi chạy phải chép lại header của repo vào `inc/` (đặt
  `APP_MAZE` 1 trong bản chép). Kết quả cần đạt: "TAT CA DAT".
- `curve2/`: script Python tính toán cua và ngưỡng. `prof.py` là bản sao `Curve_Profile`. `wide.py` tính hình học và khe hở
  cung. `front_thr.py` mô phỏng dừng trước tường.
- `charsim/`: mô phỏng bản test (`Straight_Test`, `Curve_Test`, `motor_char`).
- `backup_pre_*`: bản chép nguồn trước mỗi thay đổi lớn.

## 8. Quy trình cho mỗi task

1. Đọc phần CLAUDE.md và code liên quan. Tìm `#define` gốc trong `pid.h` hoặc `solving_maze.h`, đừng đoán.
2. Yêu cầu mơ hồ thì hỏi (xem mục 0). Kể cả khi rõ ràng, việc lớn vẫn nên tóm tắt kế hoạch một dòng trước khi làm.
3. Sửa ở phạm vi nhỏ nhất, giữ đúng phong cách:
   - comment tiếng Việt, ghi ngày và lời người dùng nếu đó là thay đổi theo yêu cầu;
   - chuỗi UART là ASCII không dấu;
   - `#define` mới đặt ở header của module, bọc `#ifndef` nếu mô phỏng cần ghi đè.
4. Nên sao lưu file sắp sửa vào thư mục tạm.
5. Build **0 cảnh báo** cho biến thể hiện tại, rồi biên dịch biến thể còn lại ngoài cây.
6. Đụng logic chạy thì chạy hsmsim: hồi quy 13 mê cung cộng các test checklist. Đụng Flash thì chạy flashtest. Ghi số liệu trước
   và sau.
7. Cập nhật **CLAUDE.md**:
   - viết tiếng Anh, đúng văn phong hiện có;
   - mở đầu bằng tiêu đề đậm gồm ngày và câu gốc của người dùng;
   - các ý gạch đầu dòng: thay đổi gì, vì sao, số liệu kiểm tra;
   - luôn ghi rõ "Not run on hardware" khi chưa chạy trên xe.

   Không xóa lịch sử cũ. Ghi chú "superseded" nếu bị thay thế.
8. Báo cáo bằng tiếng Việt như mục 0.

## 9. Bẫy đã từng gặp

- Dùng `sed` để bật/tắt `APP_MAZE` trong repo đã ghi đè cài đặt của người dùng. Hãy build ngoài cây thư mục (mục 7).
- Viết script Python bằng heredoc trong bash làm hỏng chuỗi `"\r\n"` thành xuống dòng thật. Hãy ghi script ra file bằng công cụ
  ghi file rồi chạy file đó.
- `Debug/` là thư mục sinh tự động và gitignored. Kích thước build thay đổi theo `main.c` của người dùng: `--gc-sections` bỏ các
  hàm không được gọi.
- Cửa sổ nối cua rất ngắn: ở 339 mm/s, đoạn từ điểm đọc tới đầu cung chỉ khoảng 25 ms. Đừng thêm việc chặn vào vòng lặp chính.
- Ở tâm ô, mũi xe cách tường trước khoảng 14 mm, nên cả 2 mắt trước bão hòa. Quay đầu tại chỗ chỉ còn khoảng 3.4 mm khe hở với
  tường, nên xe phải ở đúng tâm ô.
- Mắt bên nhìn chéo 20° về trước. Điểm đọc vách nằm trước trục 91.5 mm (`SIDE_EYE_LOOK_MM`) và quyết định thời điểm đọc tường.
- Mắt phải mới phẳng hơn mắt trái: khoảng 14 IR/mm so với khoảng 40 ở tâm ô. Độ sáng LED đổi 10 % làm số mm lệch khoảng 7 mm.
- Thêm trường mới vào `MotionGoal_t` thì mọi chỗ khởi tạo phải là `MotionGoal_t g = { 0 };`.
- Viewer chạy Python 3.13: đừng kế thừa `threading.Thread` với tên hàm riêng kiểu `_handle`.
- Lúc ghi bản v3 đầu tiên (xóa sector rồi ghi), nếu mất điện ngay khe đó sẽ mất bản đồ. Đây là đánh đổi đã ghi trong CLAUDE.md.
