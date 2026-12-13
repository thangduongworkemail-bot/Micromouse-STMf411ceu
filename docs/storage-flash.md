# Lưu bản đồ trong Flash (sector 7)

Dự án không có database. Dữ liệu bền vững duy nhất là bản đồ mê cung và trạng thái kèm theo, lưu trong Flash nội của
STM32F411CEU6 bởi [flash_storage.c](../Core/Src/flash_storage.c). Tài liệu mô tả vùng nhớ, định dạng bản ghi, thuật toán
ghi / đọc, khả năng chịu mất điện và các thời điểm lưu / đọc.

## 1. Vùng nhớ

| Sector | Địa chỉ | Kích thước | Dùng cho |
| :---: | :--- | :---: | :--- |
| 0–3 | 0x08000000 – 0x0800FFFF | 4 × 16 KB | Chương trình (bảng vector ở sector 0) |
| 4 | 0x08010000 – 0x0801FFFF | 64 KB | Chương trình |
| 5 | 0x08020000 – 0x0803FFFF | 128 KB | Chương trình |
| 6 | 0x08040000 – 0x0805FFFF | 128 KB | Chương trình |
| 7 | 0x08060000 – 0x0807FFFF | 128 KB | **Bản đồ** (`FLASH_MAP_ADDR`, `FLASH_MAP_SECTOR` = 7) |

Linker script `STM32F411CEUX_FLASH.ld`:

```ld
MEMORY
{
  RAM    (xrw)    : ORIGIN = 0x20000000,   LENGTH = 128K
  FLASH    (rx)    : ORIGIN = 0x8000000,   LENGTH = 384K
}
```

- Chương trình chỉ được đặt trong sector 0–6 (384 KB). Code lớn hơn sẽ lỗi lúc link.
- Nạp lại firmware bằng file `.elf` chỉ xóa / ghi vùng chương trình, **bản đồ trong sector 7 được giữ**. Xóa toàn chip
  (full chip erase, `-e all`) hoặc hạ mức bảo vệ đọc (RDP) sẽ xóa luôn bản đồ.
- Code hiện tại không có chức năng xóa bản đồ từ giao diện: `Flash_EraseMap()` có nhưng không được gọi ở đâu. Muốn "xóa",
  chọn MODE 3 (ghi một bản đồ trống đè lên) hoặc xóa toàn chip.

## 2. Bản ghi `FlashMapData` v4 (296 byte)

Khai báo trong [flash_storage.h](../Core/Inc/flash_storage.h). Lịch sử phiên bản: v1 (280 byte) → v2 (01/12/2026, 288 byte, thêm mốc LED giữa ô đo lúc khởi động MODE 3) → **v4 (12/12/2026, 296 byte)** thêm 4 trường cho chuỗi quay đo đầu MODE 3 (mốc không tường mắt bên + mốc 2 mắt trước). **Cùng ngày chuỗi quay đo bị bỏ** (người dùng: chỉ giữ mốc giữa ô trái / phải), nên 4 trường mới luôn ghi 0, không cờ, không đọc; bố cục v4 giữ nguyên để bản ghi đã lưu vẫn đọc được. Số 3 bị bỏ qua có chủ ý: một bản v3 296 byte cũ (khác bố cục, đã mất khỏi code) có thể còn trong Flash, không được đọc nhầm. Kích thước là bội số của 4 (ghi theo word 32-bit), được kiểm tra lúc biên dịch bằng `_Static_assert`.

| Offset | Trường | Kiểu | Ý nghĩa |
| :---: | :--- | :--- | :--- |
| 0 | `magic_word` | `uint32_t` | `FLASH_MAP_MAGIC` = 0xA5A5B6B6 (Flash trống đọc ra 0xFFFFFFFF) |
| 4 | `version` | `uint16_t` | `FLASH_MAP_VERSION` = **4** (vẫn đọc tương thích ngược v2 288 byte `FLASH_MAP_V2_BYTES` và v1 280 byte `FLASH_MAP_V1_BYTES`) |
| 6 | `record_size` | `uint16_t` | `sizeof(FlashMapData)` = **296** |
| 8 | `sequence` | `uint32_t` | Số thứ tự lần lưu, bản hợp lệ cuối cùng + 1 (bắt đầu từ 1) |
| 12 | `maze_map[256]` | `uint8_t[]` | Bản đồ, byte của ô (x, y) ở chỉ số x × 16 + y; bit 0..3 tường N E S W, bit 4..7 đã biết N E S W |
| 268 | `last_x` | `uint8_t` | Ô của xe lúc lưu (`Maze_GetPose`) |
| 269 | `last_y` | `uint8_t` | |
| 270 | `last_heading` | `uint8_t` | 0 Bắc, 1 Đông, 2 Nam, 3 Tây |
| 271 | `phase` | `uint8_t` | `MazePhase`: 0 `SEARCH_GOAL`, 1 `SEARCH_START`, 2 `SPEED_RUN`, 3 `DONE`, 4 `RETURN` |
| 272 | `rounds` | `uint8_t` | Số vòng khám phá đã xong (`MazeStats.rounds`) |
| 273 | `reason` | `uint8_t` | 0 `FLASH_SAVE_NEW`, 1 `GOAL`, 2 `EXPLORED`, 3 `LIFTED`, 4 `ERROR` |
| 274 | `flags` | `uint8_t` | bit 0 `FLASH_MAP_HAS_PATH`; bit 1 `FLASH_MAP_EXPLORED`; bit 2 `FLASH_MAP_LEDCAL` (`0x04`, mốc LED hợp lệ); bit 3–5 `FLASH_MAP_OPEN_L` / `OPEN_R` / `FRONTCAL` (v4, không còn đặt) |
| 275 | `reserved` | `uint8_t` | `MM_Save_Map` ghi 0 |
| 276 | `led_ctr_l_x10` | `int16_t` | Mép thân trái – vách khi xe ở giữa ô (mm × 10, chỉ MODE 3 đo) |
| 278 | `led_ctr_r_x10` | `int16_t` | Mép thân phải – vách khi xe ở giữa ô (mm × 10) |
| 280 | `led_raw_l` | `uint16_t` | IR trái thô trung bình lúc đo mốc (đối chiếu `print_LED`) |
| 282 | `led_raw_r` | `uint16_t` | IR phải thô trung bình lúc đo mốc |
| 284 | `led_open_l` | `uint16_t` | v4: IR trái thô khi không có vách — **luôn ghi 0** (`MM_Save_Map`) |
| 286 | `led_open_r` | `uint16_t` | v4: IR phải thô khi không có vách — luôn ghi 0 |
| 288 | `front_ctr_fl` | `uint16_t` | v4: mắt trước trái ở tâm ô nhìn vách — luôn ghi 0 |
| 290 | `front_ctr_fr` | `uint16_t` | v4: mắt trước phải — luôn ghi 0 |
| 292 | `checksum` | `uint32_t` | CRC-32 của 292 byte phía trước |

CRC-32 (`Crc32`): đa thức đảo 0xEDB88320, giá trị đầu 0xFFFFFFFF, đảo bit kết quả, tính từng bit (không dùng bảng tra).
Bản ghi hợp lệ (`Rec_Valid`) khi đúng magic, version 4, `record_size` 296 và CRC. Bản cũ kiểm bằng `Rec_ValidOld(p, ver, bytes)` (checksum ở `bytes − 4`); `_Static_assert` bảo đảm phần đầu bản v4 trùng bố cục v1 và v2. Lần ghi đầu tiên lên sector còn dữ liệu cũ (v1 / v2 / rác) sẽ tự xóa sector để chuyển sạch sang v4 (bản đồ hiện tại nằm trong bản ghi mới, chỉ mất lịch sử cũ).

## 3. Ghi nối tiếp nhiều ô (wear leveling)

Sector 7 được chia thành `SLOT_COUNT` = 131072 / 296 = **442 ô** liên tiếp (dư 240 byte cuối sector không dùng). Ô i bắt
đầu tại 0x08060000 + i × 296: ô 0 = 0x08060000, ô 1 = 0x08060128, ô 2 = 0x08060250, …, ô 441 = 0x0807FDE8.

```text
0x08060000 0x08060128 0x08060250              0x0807FDE8
+----------+----------+----------+-- ... --+----------+--------+
|  ô 0     |  ô 1     |  ô 2     |         |  ô 441   |240 byte|
| seq = 1  | seq = 2  | trống FF |         | trống FF | dư     |
+----------+----------+----------+-- ... --+----------+--------+
```

### 3.1 `Scan(latest, seq, next_free)`
1. Từ ô 0 đi tới ô đầu tiên có **word đầu** = 0xFFFFFFFF → `next_free` (442 nếu không còn). Vì bản ghi được ghi từ word
   đầu, mọi ô sau ô này đều trống.
2. Từ `next_free − 1` dò ngược, chép ô vào RAM, ô hợp lệ đầu tiên gặp được là bản mới nhất → `latest`, `seq`. Thường chỉ
   phải kiểm tra CRC 1 ô. Không có ô hợp lệ → `latest` = `NO_SLOT`, `seq` = 0.

### 3.2 `Flash_SaveMap(rec)`
1. `Scan`.
2. Điền `magic_word`, `version = 4`, `record_size = 296`, `sequence = seq + 1`, `checksum`.
3. Ô "trống theo word đầu" mà còn rác ở word sau → bỏ qua, sang ô kế (`Slot_Blank` kiểm tra đủ 74 word).
4. `HAL_FLASH_Unlock()`, xóa cờ lỗi Flash.
5. Hết ô (`slot` ≥ 442) hoặc phát hiện sector còn dữ liệu nhưng không có bản v4 nào (bản v1 / v2 cũ / rác) hoặc `FLASH_ERASE_EVERY_SAVE` = 1 (hiện 0) → `Erase_Sector()` (`HAL_FLASHEx_Erase`, sector 7,
   `FLASH_VOLTAGE_RANGE_3`), ô = 0. Lỗi xóa → `FLASH_ERR_ERASE`.
6. Ghi 74 word bằng `HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, …)`; lỗi → `FLASH_ERR_PROGRAM`.
7. `HAL_FLASH_Lock()`, `Flash_FlushDataCache()` (tắt, reset, bật lại ART data cache nếu `DCEN` đang bật) để lần đọc sau
   thấy dữ liệu mới.
8. So sánh 296 byte trong Flash với `rec` → khác thì `FLASH_ERR_VERIFY`, giống thì `FLASH_OK`.

### 3.3 `Flash_LoadMap(out)`
`Scan`; có bản v4 hợp lệ → chép 296 byte của ô `latest` vào `out`, `FLASH_OK`. Không có → thử `Load_Old(out, 2, 288, cờ mới)` (firmware 01–12/12/2026) rồi `Load_Old(out, 1, 280, cờ mới | FLASH_MAP_LEDCAL)` (trước 01/12/2026): chép phần chung, phần mới = 0, xóa cờ của phần không có, `out->version` giữ số cũ để người gọi biết (`MM_*` in `ban ghi cu: lan luu sau se chuyen sang ban moi`). Không có gì → `FLASH_EMPTY`.

### 3.4 Độ bền
- Một sector chỉ bị xóa khi đã ghi hết 442 ô, tức khoảng 442 lần lưu mới xóa 1 lần. Comment trong `flash_storage.h` ghi
  Flash chịu khoảng 10 000 lần xóa mỗi sector (số này lấy từ comment, chưa đối chiếu datasheet trong repo).
- Ghi 1 bản ghi mất vài ms; xóa sector mất khoảng 1–2 s (theo comment trong code).

## 4. Mất điện giữa chừng

| Thời điểm mất điện | Hậu quả | Lần khởi động sau |
| :--- | :--- | :--- |
| Đang ghi các word của ô k | Word đầu (magic) được ghi trước nên ô k không còn trống; CRC sai | `Scan` đi qua ô k, dò ngược thấy ô k không hợp lệ và dùng ô k − 1; lần lưu sau ghi vào ô k + 1 |
| Mất điện đúng lúc đang ghi word đầu, word đầu vẫn đọc 0xFFFFFFFF | Ô k vẫn trống (các word sau chưa được ghi vì vòng ghi dừng ở lỗi đầu tiên) | Ô k được dùng lại ở lần lưu sau. `Slot_Blank` kiểm tra đủ 70 word trước khi ghi, phòng trường hợp ô có word đầu trống mà word sau có dữ liệu |
| Trong lúc xóa sector (chỉ khi sector đầy) hoặc sau khi xóa mà chưa ghi xong | Toàn bộ bản ghi cũ đã / đang bị xóa | Có thể **không còn bản hợp lệ nào** → `FLASH_EMPTY`. Rủi ro chỉ có ở các lần lưu phải xóa sector (lần thứ 469, 937, …) |

So với cách "xóa rồi ghi" ở mỗi lần lưu, cách ghi nối tiếp giới hạn rủi ro mất cả hai bản vào đúng lần xóa khi sector đầy.

## 5. Khi nào lưu, khi nào đọc

Từ ngày 30/11/2026, các lần lưu và đọc đều đi qua [robot_hsm.c](../Core/Src/robot_hsm.c) gọi các hàm dịch vụ `MM_*`
trong [mode_manager.c](../Core/Src/mode_manager.c) (mọi thao tác đều chạy ở trạng thái tĩnh của HSM, động cơ đã được
`Motion_BrakeHold()` phanh, và chỉ thực hiện khi `FEAT_FLASH_AUTOSAVE` đang bật).

### 5.1 Lưu (`MM_Save_Map(reason)` trong [mode_manager.c](../Core/Src/mode_manager.c))

| Lý do | Gọi từ | Tình huống |
| :--- | :--- | :--- |
| `FLASH_SAVE_NEW` | `MM_Mode_Start(MODE_3)` (vào `ST_RUN_DECIDE` từ `ST_PREP_ZERO_GYRO`) | Bắt đầu MODE 3, ngay sau `Maze_Init()`: bản đồ trống đè bản cũ, để tắt nguồn giữa chừng không bị dò tiếp nhầm mê cung cũ |
| `FLASH_SAVE_GOAL` | `ST_RUN_CHECKPOINT` (`Robot_MainExecute`) | Mỗi lần chạm đích trong lúc dò (mỗi vòng khám phá). Từ 12/12/2026 (`MAZE_EXPLORE_NO_STOP_TURN` = 1) xe đi xuyên ô đích không dừng, nên lần lưu này **hoãn tới lần dừng kế tiếp** (`save_pending` trong `solving_maze.c`, bước 1a của `Decide`) |
| `FLASH_SAVE_EXPLORED` | `ST_RUN_FINISH` (MODE 1 / 3) | Dò xong, đã về (0,0) và quay mũi về Bắc |
| `FLASH_SAVE_LIFTED` | `ST_PAUSE_SAVE` (MODE 1 / 3; **bỏ qua ở MODE 2** từ 04/12/2026) | Bị nhấc / va chạm / mất tải bánh trong lượt chạy |
| `FLASH_SAVE_ERROR` | `ST_ERR_LOG_SAVE` (khi `run_active` = true và **`run_mode != MODE_2`** từ 04/12/2026) | Lỗi trong lượt (không còn đường, lệch hướng > 30°, quá giờ kể cả `ST_STRAIGHT_BRAKE` quá 2,5 s) ở MODE 1 / 3 khi đã hết lượt gỡ lỗi (`MAZE_RECOVER_MAX`; từ 12/12/2026 MODE 3 cũng gỡ lỗi như MODE 1 thay vì dừng ngay). Luồng chính gọi `Trace_Dump()` in `#TRACE_BEGIN…#TRACE_END` qua UART **trước** rồi mới gọi `MM_Save_Map` và `Maze_SendMap()` |

Không lưu: khi `FEAT_FLASH_AUTOSAVE` tắt, **toàn bộ lượt MODE 2** (chạy nhanh tới đích, quay về xong, và từ 04/12/2026 kể cả khi tạm dừng `ST_PAUSE_SAVE` hay gặp lỗi `ST_ERR_LOG_SAVE` để không bao giờ ghi đè bản đồ Flash đã dò sẵn), khi chọn chế độ bị từ
chối (`ERR_UI_INVALID`), khi chờ xuất phát quá 20 s (`ERR_PREP_TIMEOUT`) hoặc khi `MM_Mode_Start(MODE_2)` thất bại.

Trình tự `MM_Save_Map`: kiểm `FEAT_FLASH_AUTOSAVE` → `Maze_ExportMap` → ô / hướng (`Maze_GetPose`) → `phase` →
`rounds` → `reason` → `flags` (`Maze_HasPath()`, `Maze_IsExplored()`) → `reserved` = 0 → 4 trường v4 = 0 → `Flash_SaveMap` → in qua
`MM_Print` chuỗi
`LUU FLASH (<lý do>) lan #<sequence>: o (x,y) huong <hướng>, <co / chua co duong>[ (do xong)] -> <kết quả>`. Kết quả lỗi
chỉ được in, lượt chạy không dừng vì lỗi Flash.

### 5.2 Đọc

| Gọi từ | Mục đích |
| :--- | :--- |
| `MM_PrintBootInfo` (`ST_BOOT_FLASH_LOAD`) | Chỉ in trạng thái: "Flash: co map (lan luu #…, co / chua co duong[, do xong])" hoặc "Flash: trong (chua co map)" |
| `MM_Mode_Validate(MODE_1)` (`ST_UI_VALIDATE`) | Bắt buộc `FLASH_OK`, rồi `Maze_ImportMap` phải nhận bản đồ |
| `MM_Mode_Validate(MODE_2)` (`ST_UI_VALIDATE`) | Như MODE 1, thêm cờ `FLASH_MAP_HAS_PATH` trước khi nạp và `Maze_HasPath()` sau khi nạp |

`Maze_ImportMap` từ chối bản đồ khi một cạnh biên không phải tường đã biết, hoặc một cạnh trong có bit "đã biết" / bit
tường khác nhau giữa 2 ô kề; khi từ chối, bản đồ RAM giữ nguyên.

Các trường `last_x`, `last_y`, `last_heading` chỉ được dùng khi `MODE1_START_AT_SAVED_POS` = 1 (hiện 0: MODE 1 luôn
xuất phát từ (0,0) hướng Bắc). Trường `phase` và `rounds` được lưu nhưng code hiện không đọc lại khi bắt đầu chạy.

## 6. Ảnh hưởng tới thời gian thực

STM32F411 chỉ có 1 bank Flash. Trong lúc ghi (vài ms) hoặc xóa (1–2 s), CPU không đọc được lệnh từ Flash nên mọi ngắt
(PID 2 ms, IMU, SysTick) bị hoãn; timer PWM vẫn xuất giá trị CCR cũ. Vì vậy:
- Các lần lưu đều gọi ở trạng thái tĩnh của HSM (`ST_RUN_DECIDE` / `ST_RUN_CHECKPOINT` / `ST_RUN_FINISH` /
  `ST_PAUSE_SAVE` / `ST_ERR_LOG_SAVE`), nơi `Motor_Reflex_ISR()` chạy `Motion_BrakeHold()` giữ phanh (PWM = 0). Ở `ST_ERR_LOG_SAVE`, xe đứng phanh ~4 s trong lúc `Trace_Dump()` in vết cờ qua UART rồi mới ghi Flash.
- Không có lần lưu nào xảy ra trong lúc xe đang chạy.
- Chỉ gọi các hàm `Flash_*` từ luồng chính, không gọi trong ngắt.
