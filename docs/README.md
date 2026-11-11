# Tài liệu kỹ thuật firmware Micromouse (STM32F411CEU6)

Bộ tài liệu này mô tả **cách firmware đang hoạt động theo mã nguồn hiện tại**: kiến trúc, luồng dữ liệu, máy trạng thái,
các hàm quan trọng, lưu trữ Flash và các thông số phần cứng. Mọi mô tả được đối chiếu trực tiếp với code; chỗ nào không
xác minh được từ code đều ghi rõ "Chưa xác minh được".

## 1. Phạm vi và thời điểm đối chiếu

- Mã nguồn đối chiếu: nhánh `test`, commit `51acefa` cộng các thay đổi **chưa commit** trong working tree tới ngày
  26/10/2026 (`pid.c/.h`, `solving_maze.c/.h`, `main.c`, `mpu6500.c/.h`, `mode_manager.c/.h`, file mới `collision.c/.h`).
  Các thay đổi đó gồm:
  - cua cong 90° nối tiếp khi giải mê cung (xe không dừng), điểm hãm của đoạn thẳng, vận tốc thay đổi dọc cung (vào / ra
    cua ~335 mm/s, giữa cung ~243), tốc độ dò map 500 mm/s;
  - `Turn_Left`/`Turn_Right` với góc 90° chuyển sang cua cong; `while(1)` trong `main.c` gọi lại
    `ModeManager_Init()`/`ModeManager_Update()` (vòng thử cua cong hình vuông của commit `51acefa` được comment lại);
  - báo lỗi qua USART lúc bật nguồn / khi chọn mode / khi chờ chạy, sửa lỗi kẹt "bị nhấc" mãi sau hiệu chỉnh gyro hỏng;
  - phát hiện va chạm bằng module `collision.c` (thay `Crash_Update`), đi thẳng không còn hủy theo lệch hướng 30°.
- Số liệu (ngưỡng, hằng số) lấy từ các `#define` trong code tại thời điểm trên. Comment trong code và file `CLAUDE.md`
  có chỗ ghi giá trị cũ (xem mục 5); tài liệu này theo `#define`.
- Dự án là firmware nhúng: **không có frontend web, backend hay database**. Các thành phần tương đương:
  - "Giao diện người dùng" trên xe: che tay trước mắt IR trái + còi PB8 + LED PB14/PB15 + dòng chữ qua UART.
  - "Ứng dụng phía máy tính": `maze/maze_viewer.py` (Python/Tkinter) nhận bản đồ qua Bluetooth HC-05.
  - "Lưu trữ bền vững": Flash nội sector 7 (xem [storage-flash.md](storage-flash.md)).
- `Simulator/mms-c/` là chương trình chạy trên máy tính cho trình mô phỏng mms, **không được biên dịch vào firmware**
  (IDE chỉ biên dịch `Core`, `Drivers`, `Middlewares`, `USB_DEVICE`). Bộ tài liệu này không mô tả nó.

## 2. Danh mục tài liệu

| File | Nội dung chính |
| :--- | :--- |
| [architecture.md](architecture.md) | Hai miền thực thi (ngắt 2 ms và vòng lặp chính), sơ đồ module, đồ thị gọi hàm, phân bổ ngoại vi / DMA / NVIC, biến dùng chung giữa ngắt và luồng chính |
| [data-flow.md](data-flow.md) | Truy vết dữ liệu từ cảm biến tới động cơ / bản đồ / Flash / máy tính: IR, IMU, encoder–PID–chuyển động, bản đồ & quyết định đường đi, lưu Flash, gửi bản đồ, giao diện người dùng |
| [maze-run.md](maze-run.md) | **Hoạt động của xe khi giải mê cung, hàm nào dùng khi nào**: các tầng gọi nhau, một lượt chạy từ bật nguồn tới xong, từng trạng thái của `Maze_Step`, việc xảy ra trong một đoạn thẳng, bảng "tình huống → hàm", các hàm không được dùng khi đang chạy |
| [business-flows.md](business-flows.md) | Trình tự khởi động, máy trạng thái Mode Manager, chọn chế độ, máy trạng thái giải mê cung, cua cong nối tiếp, căn tường, an toàn (nhấc xe / va chạm), tạm dừng – chạy tiếp, xử lý lỗi |
| [function-reference.md](function-reference.md) | Tra cứu các hàm quan trọng theo module: nơi gọi, ngữ cảnh (ngắt / luồng chính), tham số, dữ liệu đọc/ghi, các bước xử lý, giá trị trả về, lỗi |
| [sequence-diagrams.md](sequence-diagrams.md) | Sơ đồ trình tự: nhịp ngắt 2 ms, chọn chế độ, chạy thẳng + cua nối tiếp, ngõ cụt (căn tường + quay đầu), nhấc xe – chạy tiếp, lưu/đọc Flash, xin bản đồ từ máy tính |
| [storage-flash.md](storage-flash.md) | Sector 7, cấu trúc `FlashMapData` (offset từng trường), ghi nối tiếp nhiều ô, CRC-32, mất điện giữa chừng, thời điểm lưu / đọc |
| [hardware-integration.md](hardware-integration.md) | Xung nhịp, chân, cầu H, encoder, cảm biến IR (bảng quy đổi), IMU, hình học xe, bảng tham số hiệu chỉnh |

Thứ tự đọc gợi ý cho người mới: `architecture.md` → `maze-run.md` → `data-flow.md` → `business-flows.md`; tra chi
tiết ở `function-reference.md`.

## 3. Quy ước dùng trong tài liệu

- **Luồng chính**: code chạy trong `while(1)` của `main()` (thread mode), hiện chỉ gọi `ModeManager_Update()`.
- **Ngắt 2 ms**: `HAL_TIM_PeriodElapsedCallback` của TIM9. **Callback I2C**: `HAL_I2C_MemRxCpltCallback`, chạy khi DMA
  đọc xong 14 byte IMU. Mọi ngắt ngoại vi cùng mức ưu tiên 0 nên không chen ngang nhau; SysTick ở mức 15.
- **Hướng trong mê cung**: 0 = Bắc, 1 = Đông, 2 = Nam, 3 = Tây. Ô (0,0) là ô xuất phát (góc Tây-Nam), x tăng về Đông,
  y tăng về Bắc. Khoảng cách tâm hai ô kề nhau 180 mm (`MAZE_CELL_MM`).
- **Hướng xe** (`Robot_Heading()`, độ): dương = quay trái, không quấn về ±180.
- **Thang IR chuẩn**: hai mắt trước quy về thang của mắt trước-phải (IRFR); hai mắt bên quy về thang mắt phải (IRR).
  `IR_*_Filt()` trả giá trị đã lọc theo thang chuẩn; `adc_value[]` là số ADC thô.
- Đơn vị: mm, mm/s, mm/s², độ, độ/s, ms. Tên hàm / biến / macro giữ nguyên như trong code.

## 4. Những điểm chưa xác minh được

| Nội dung | Lý do / thông tin còn thiếu |
| :--- | :--- |
| Hướng nhìn thật của 2 mắt IR bên (nhìn chéo ~45° hay nhìn ngang) | Code giả định nhìn chéo (`MAZE_SENSE_BEFORE_MM` = 90, `CURVE_SENSE_BEFORE_MM` = 90). Không có số đo trong repo. Cua cong nối tiếp phụ thuộc giả định này |
| Quan hệ IR ↔ khoảng cách (mm) | Chưa có code đổi IR ra mm (mục "chưa có code" trong `adc.h`). Mọi ngưỡng tường là số IR |
| LED phát IR thứ 4 | Code chỉ bật PA8, PA9, PA10 (`ADC_IR_EmittersOn`) |
| Mục đích chân PB12 | CubeMX cấu hình input có pull-up, nhưng không có code ứng dụng nào đọc chân này |
| Ngưỡng va chạm `COLLISION_*`, ngưỡng nhấc xe bằng encoder | Comment trong code ghi chưa hiệu chỉnh / chưa đo trên xe. Mô phỏng (mô hình IMU) cho thấy quệt tường bên ở ~300 mm/s chưa được phát hiện với ngưỡng mặc định |
| Cua cong (đứng riêng và nối tiếp) trên xe thật | Chưa có kết quả chạy thử trên phần cứng trong repo |
| Khoảng hở mũi xe – tường ở `WALL_TARGET_IR` (1700) | Chưa đo; quay tại chỗ chỉ còn dư khoảng 3 mm theo hình học (xem [hardware-integration.md](hardware-integration.md)) |

## 5. Ghi chú đối chiếu: chỗ comment / ghi chú khác code

Các giá trị dưới đây được tài liệu ghi **theo code**. Comment trong code hoặc file `CLAUDE.md` ở gốc repo còn ghi giá trị
cũ, cần lưu ý khi đọc:

| Hằng số / hành vi | Code hiện tại | Ghi chú cũ |
| :--- | :--- | :--- |
| `WALL_SIDE_PRESENT_IR` (ngưỡng có vách bên) | 130 | 170 (`CLAUDE.md`; comment `PICKUP_IR_SEEN_SIDE` "= WALL_SIDE_PRESENT_IR") |
| `WALL_ALIGN_MAX_MS` (giới hạn 1 lần căn tường) | 2500 ms | 4000 ms (`CLAUDE.md`) |
| `WALL_SLOW_IR` (bắt đầu giảm tốc trước tường) | 500 | 300 (`CLAUDE.md`) |
| `MAX_SPEED_MMS` | 600 mm/s | 350 mm/s (`CLAUDE.md`) |
| `BUZZ_ON_MS` (độ dài 1 tiếng còi) | 250 ms | 0,5 s (comment đầu `mode_manager.h`, `CLAUDE.md`) |
| `PAUSE_STILL_MS` (đứng im để chạy tiếp) | 3000 ms | 5 s (comment đầu `mode_manager.h`, comment trong `ModeManager_Update`) |
| `UI_IR_PRESS_RAW` / `UI_IR_RELEASE_RAW` | 2000 / 1500 | 3000 / 2000 (`CLAUDE.md`) |
| `MODE_START_DELAY_MS`, `CONFIRM_LONG_BEEP_MS` | 500 ms, 1000 ms | 1 s, 1500 ms (`CLAUDE.md`) |
| Bộ lọc ngõ vào encoder (`IC1Filter` TIM2, TIM3) | 15 | 0 – "tắt" (`CLAUDE.md`) |
| `Turn_Left(90)` / `Turn_Right(90)` | Cua cong (đi 1 ô, cua, dừng ở tâm ô sau cua) | Quay tại chỗ; `Rectangle_Test` vì vậy không còn đo quay tại chỗ |

## 6. Tài liệu khác trong thư mục

- `Micromouse_tien_trinh_hoat_dong.docx`: báo cáo dạng Word ghi "theo mã nguồn ngày 14/10/2026", tức là trước khi có
  Mode Manager, lưu Flash, phát hiện va chạm và cua cong. Nội dung không còn khớp với code hiện tại. Lượt cập nhật này
  **không sửa** file `.docx`; các file `.md` ở trên là bản cập nhật.
