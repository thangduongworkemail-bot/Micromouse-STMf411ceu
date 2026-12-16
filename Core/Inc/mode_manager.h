/**
  ******************************************************************************
  * @file    mode_manager.h
  * @brief   Quản lý chế độ chạy (Mode Manager) + hệ thống bảo vệ (Safety) cho Micromouse
  *
  * 3 CHẾ ĐỘ (bản đồ lưu ở Flash sector 7, flash_storage.c - còn sau khi tắt nguồn):
  *   MODE 1  dò TIẾP map cũ: đọc Flash, đúng Magic_Word -> chép bản đồ vào RAM, giữ mọi vách đã biết, flood fill dò
  *           tiếp phần chưa biết (map đã đủ vẫn chạy: tới đích rồi về, kiểm tra lại)
  *   MODE 2  chạy nhanh: bản đồ Flash phải có đường xuất phát -> đích chỉ qua cạnh đã biết. Bứt tốc tới đích, còi
  *           2 nhịp (0.5s - nghỉ 0.5s - 0.5s), quay 180 độ, chạy đường ngắn nhất về xuất phát, mũi về Bắc
  *   MODE 3  dò map MỚI: xóa trắng bản đồ RAM (ghi luôn 1 bản đồ trống đè lên bản cũ trong Flash), dò từ đầu
  *   Lưu Flash (xe đứng yên, đã phanh): dò map chạm đích, dò xong, bị nhấc, lỗi. Không lưu trong lúc chạy.
  * GIAO DIỆN bằng cảm biến (không có nút): đưa tay sát mắt IR TRÁI (IRL thô > UI_IR_PRESS_RAW) = 1 lần "che".
  *   SỐ LẦN CHE = SỐ MODE, không gợi ý, không tự đổi mode. Mỗi lần che còi kêu 1 tiếng (0.5s) để đếm.
  *   Che xong, còi tắt + UI_WINDOW_MS (3s) không che nữa -> chốt số lần che, KIỂM TRA AN TOÀN (xe chưa chạy):
  *     Che 1 lần  MODE 1. Flash trống / hỏng            -> 3 bíp lỗi ("tít tít tít"), không chạy, về IDLE
  *     Che 2 lần  MODE 2. Flash trống / hỏng / map dở   -> 3 bíp lỗi, không chạy (map dở = chưa có đường tới đích)
  *     Che 3 lần  MODE 3. Luôn hợp lệ                   -> 1 tiếng bíp dài (CONFIRM_LONG_BEEP_MS) rồi chạy
  *     Che >= 4 lần: không hợp lệ -> 3 bíp lỗi (tránh che lố tay mà xóa mất map)
  *     Mọi mode: IMU không trả lời (I2C) / động cơ bị khóa (CubeMX) -> 3 bíp lỗi, in lý do, không chạy
  *   Hợp lệ mà chưa chạy được (xe chưa nằm yên trên sàn, tay còn che mắt trái): in lý do mỗi START_WAIT_REPORT_MS,
  *   quá START_WAIT_MAX_MS thì bỏ (3 bíp lỗi, về IDLE). Lúc bật nguồn: in lỗi IMU / động cơ (nếu có) trước "SAN SANG"
  * Bảo vệ: bị nhấc (gia tốc kế / encoder / IR, Check_Robot_Picked_Up) -> STATE_PAUSED: động cơ tắt, giữ bản đồ + ô
  *   hiện tại. Đặt lại xuống ĐÚNG Ô ĐÓ, ĐÚNG HƯỚNG ĐÓ (in qua UART), đứng im liên tục PAUSE_STILL_MS (5s) ->
  *   STATE_RESUME -> chạy tiếp phần đang dở.
  *
  * KHÔNG CHẶN: ModeManager_Update() gọi liên tục trong while(1). Không có HAL_Delay: mọi khoảng thời gian (còi,
  * cửa sổ 3s, đứng im 5s) là "mốc HAL_GetTick() lúc bắt đầu + so (now - mốc) >= thời lượng" trong máy trạng thái.
  * Phép trừ không dấu 32 bit nên đúng cả khi HAL_GetTick() tràn (49.7 ngày). Ngắt PID / IR / IMU chạy độc lập.
  * Check_Robot_Picked_Up() chạy trong ngắt TIM9 (2ms) -> phát hiện nhấc xe kể cả lúc luồng chính bận.
  ******************************************************************************
  */
#ifndef MODE_MANAGER_H
#define MODE_MANAGER_H

#include <stdint.h>
#include "main.h"
#include "app_config.h"

/* ===== CÒI (PB8, CubeMX: GPIO_Output) ===== */
#define BUZZ_ON_MS               250U      /* MỖI LẦN còi kêu dài chừng này (người dùng đặt 15/10/2026, trước: 2s / 150ms) */
#define BUZZER_PORT              GPIOB
#define BUZZER_PIN               GPIO_PIN_8
#define BUZZER_ON                GPIO_PIN_SET      /* Mức làm còi kêu (còi kêu ở mức thấp thì đổi 2 dòng này) */
#define BUZZER_OFF               GPIO_PIN_RESET

/* ===== NÚT ẢO = MẮT IR TRÁI (adc_value[1], số thô như cột IRL của print_LED) ===== */
/* 01/12/2026 (LED mới): xe giữa ô có vách trái đọc IRL ~1510 (lệch 20 mm về vách ~2600) -> ngưỡng bỏ tay cũ 1500 làm xe
 * ở ô xuất phát (luôn có vách trái) tưởng tay còn che: không chọn được mode, ST_PREP_WAIT_SAFE chờ tới lỗi 20 s.
 * Tay sát mắt (< 1 cm) đọc >= ~3850 */
#define UI_IR_PRESS_RAW          3300U     /* > mức này = đang nhấn (đưa tay sát mắt trái, mép thân ~1.4 cm) */
#define UI_IR_RELEASE_RAW        2700U     /* < mức này = đã bỏ tay (mép thân > ~2.2 cm); bỏ tay rồi mới nhận lần nhấn tiếp */
/* NÚT ẢO BÊN PHẢI = MẮT IR PHẢI (adc_value[2], cùng cơ chế chống dội với mắt trái):
 *   - MODE 2 (che trái 2 lần): che phải 0 / 1 lần = tầng 1 (Edge-Graph Dijkstra), 2 lần = tầng 2 (Path_CompileDiagonal),
 *     3 lần = tầng 3 (Flood_Fill 3D 4 hướng), >= 4 lần = lỗi
 *   - MODE 3 (che trái 3 lần): BẮT BUỘC che phải đúng 1 lần để xác nhận (0 hoặc >= 2 lần = báo lỗi, không xóa map) */
#define UI_IR_R_PRESS_RAW        UI_IR_PRESS_RAW
#define UI_IR_R_RELEASE_RAW      UI_IR_RELEASE_RAW
#define UI_DEBOUNCE_MS           30U       /* Trên ngưỡng liên tục chừng này mới tính 1 lần nhấn (chống nhiễu) */
#define UI_BEEP_MS               BUZZ_ON_MS /* Mỗi lần che: còi kêu 1 tiếng chừng này */
#define UI_BEEP_GAP_MS           300U      /* Che lúc còi đang kêu: lặng chừng này rồi mới kêu tiếng mới (đếm được) */
#define UI_WINDOW_MS             3000U     /* Hết còi mà chừng này không che nữa -> chốt số lần che (người dùng: 3s) */
#define MODE_START_DELAY_MS      500U     /* Chọn xong: chờ bỏ tay ra khỏi xe thêm chừng này rồi mới chạy */
#define START_WAIT_REPORT_MS     3000U     /* Chọn xong mà chưa chạy được chừng này: in lý do đang chờ (lặp lại) */
#define START_WAIT_MAX_MS        20000U    /* Chờ quá chừng này: bỏ, in lý do, 3 bíp lỗi, về IDLE */

/* ===== CÒI BÁO ===== */
#define CONFIRM_LONG_BEEP_MS     1000U     /* Che 3 lần (MODE 3, luôn hợp lệ): 1 tiếng bíp dài xác nhận rồi chạy */
#define GOAL_BEEP_MS             BUZZ_ON_MS /* MODE 2 tới đích: kêu - nghỉ GOAL_BEEP_GAP_MS - kêu */
#define GOAL_BEEP_GAP_MS         500U
#define ERROR_BEEP_MS            BUZZ_ON_MS /* Lỗi ("tít tít tít"): chọn mode không hợp lệ, kẹt / lệch hướng lúc chạy... */
#define ERROR_BEEP_GAP_MS        150U      /* Nghỉ giữa 2 bíp lỗi (3 bíp dồn dập, khác nhịp 300ms lúc đếm che) */
/* Bước 2 của MODE 2 (sau tiếng bíp chốt cấu hình MODE 2, cửa sổ UI_WINDOW_MS = 3s):
 *   - Mắt IR TRÁI: chọn tốc độ thẳng (0 = 1.0 m/s mặc định, 1 = 1.5, 2 = 2.0, 3 = 2.5 m/s)
 *   - Mắt IR PHẢI: chọn phương án chạy (0 / 1 = Tầng 1 Ổn định mặc định, 2 = Tầng 2 Tối đa + Reset Offset, >= 3 = lỗi) */
#define MODE2_SPEED_DEFAULT_MMS  1000.0f   /* Không che IR trái trong 3s: mặc định 1.0 m/s */
#define MODE2_SPEED_1_MMS        1500.0f   /* Che IR trái 1 lần: 1.5 m/s */
#define MODE2_SPEED_2_MMS        2000.0f   /* Che IR trái 2 lần: 2.0 m/s */
#define MODE2_SPEED_3_MMS        2500.0f   /* Che IR trái 3 lần: 2.5 m/s */
#define MODE1_START_AT_SAVED_POS 0         /* 0: dò tiếp từ ô xuất phát (0,0) hướng Bắc. 1: từ ô / hướng lưu cuối cùng
                                              trong Flash (phải đặt xe đúng ô, đúng hướng đó - in qua UART) */

/* ===== TẠM DỪNG / CHẠY TIẾP ===== */
#define PAUSE_STILL_MS           3000U     /* Đứng im liên tục chừng này (và IMU xác nhận đã đặt xuống) -> chạy tiếp */
#define PAUSE_IR_TOL             25.0f     /* 1 mắt IR (đã lọc) đổi quá max(mức này, PAUSE_IR_TOL_FRAC x giá trị) */
#define PAUSE_IR_TOL_FRAC        0.08f     /*   -> chưa đứng im (tay còn gần, đang chỉnh xe), đếm lại từ đầu */
#define PAUSE_ENC_TOL_MM         1.0f      /* Bánh lăn quá chừng này -> chưa đứng im */
#define PAUSE_GYRO_DPS           2.0f      /* Quay nhanh hơn chừng này -> chưa đứng im */
                                           /* Gia tốc: rung quá LIFT_PLACE_ACC_DEV_G (4mg, mpu6500.h) -> chưa đứng im */

/* ===== PHÁT HIỆN NHẤC XE (Check_Robot_Picked_Up, ngắt TIM9) =====
 * 1. Gia tốc kế (mpu6500.c, luôn bật, nhạy nhất): nghiêng > LIFT_TILT_DEG hoặc vận tốc đứng > LIFT_VZ_MS
 * 2. Encoder (chỉ khi đang chạy MODE): bánh quay NHANH HƠN tốc độ đặt quá PICKUP_ENC_OVERSPEED_MMS liên tục
 *    PICKUP_ENC_MS = mất tải (nhấc lên, bánh quay tự do). Va tường / kẹt bánh làm bánh CHẬM lại nên không bị nhầm */
#define PICKUP_ENC_ENABLE        1
#define PICKUP_ENC_OVERSPEED_MMS 120.0f
#define PICKUP_ENC_MIN_REF_MMS   50.0f     /* Chỉ xét bánh đang được lệnh chạy nhanh hơn mức này */
#define PICKUP_ENC_MS            30U
#define PICKUP_ENC_DECEL_STEP    1.5f      /* |ref| giảm quá mức này / 2 ms (750 mm/s^2) = đang giảm tốc / phanh */
#define PICKUP_ENC_DECEL_HOLD_MS 50U       /* Giữ tắt kiểm tra mất tải sau khi hết hãm (chờ lọc vận tốc + bánh bám lại) */
/* 3. IR (chỉ khi đang chạy MODE): xe ĐỨNG YÊN đang thấy tường rõ mà cả 4 mắt cùng tụt về mức không tường =
 *    bị nhấc khỏi mê cung (tường không tự biến mất). Lúc đang chạy thì không dùng: đi ra chỗ trống cũng tụt */
#define PICKUP_IR_ENABLE         0
#define PICKUP_IR_SEEN_FRONT     300.0f    /* "Thấy tường rõ": mắt trước >= mức này ... */
#define PICKUP_IR_SEEN_SIDE      170.0f    /* ... hoặc mắt bên >= mức này (KHÔNG DÙNG: nhánh IR bỏ từ HSM; số LED cũ) */
#define PICKUP_IR_LOST_FRONT     130.0f    /* "Mất hết": cả 2 mắt trước < mức này VÀ ... */
#define PICKUP_IR_LOST_SIDE      110.0f    /* ... cả 2 mắt bên < mức này (không tường: ~40-110) */
#define PICKUP_IR_RECENT_MS      300U      /* Lúc bắt đầu mất, tường phải vừa thấy trong khoảng này (mất đột ngột) */
#define PICKUP_IR_MS             60U       /* "Mất hết" liên tục chừng này */
#define PICKUP_STILL_MMS         10.0f     /* Đứng yên: cả 2 bánh chậm hơn mức này */

/* Lý do bị nhấc (Check_Robot_Picked_Up, in khi tạm dừng) */
#define PICKUP_BY_IMU            0x01U
#define PICKUP_BY_ENCODER        0x02U
#define PICKUP_BY_IR             0x04U
#define PICKUP_BY_CRASH          0x08U     /* IMU báo va chạm (độ giật, mpu6500.c) - xử lý như bị nhấc */

typedef enum
{
    MODE_NONE = 0,        /* Chưa chọn mode nào từ lúc bật nguồn */
    MODE_1 = 1,           /* Dò tiếp map cũ (từ Flash) */
    MODE_2 = 2,           /* Chạy nhanh + quay về */
    MODE_3 = 3            /* Dò map mới tinh */
} RunMode;

/* ===== DỊCH VỤ CHO HSM (robot_hsm.c) - 30/11/2026: máy trạng thái của Mode Manager đã gộp vào robot_hsm.c, ở đây chỉ còn
 * các việc thực thi. LUỒNG CHÍNH (MM_*): còi không chặn, kiểm tra / bắt đầu mode, lưu Flash, in UART.
 * NGẮT TIM9 (MM_*_ISR): hàm kiểm tra THUẦN, chỉ trả kết quả / bật bit sự kiện, không đổi trạng thái, không khóa IMU ===== */
#if APP_MAZE
void        MM_Print(const char *s);            /* UART_Print nếu FEAT_UART_TELEMETRY bật */
void        MM_Buzzer_Update(void);             /* Mỗi vòng lặp: phát mẫu còi (HAL_GetTick) */
uint8_t     MM_Buzzer_Busy(void);               /* 1: đang kêu (FEAT_BUZZER tắt: luôn 0) */
void        MM_Beep_Press(void);                /* 1 tiếng đếm che mắt trái, cách tiếng trước >= UI_BEEP_GAP_MS */
void        MM_Beep_Confirm(void);              /* MODE 3: 1 tiếng dài */
void        MM_Beep_Goal(void);                 /* MODE 2 tới đích: 2 nhịp */
void        MM_Beep_Error(void);                /* "tít tít tít" */
const char *MM_Mode_Validate(uint8_t count, uint8_t r_count);  /* Kiểm tra an toàn số lần che mắt trái + phải (xe đứng yên).
                                                                  NULL = hợp lệ (MODE 1/2: map Flash đã chép vào RAM) */
uint8_t     MM_Mode_Start(uint8_t mode, uint8_t mode2_algo, float mode2_speed_mms, uint8_t mode2_tier);  /* Bắt đầu lượt (MODE 2 dùng algo + speed + tier). 0: không có đường */
void        MM_Save_Map(uint8_t reason);        /* FLASH_SAVE_*, chỉ khi xe đứng yên; FEAT_FLASH_AUTOSAVE tắt: bỏ qua */
/* MỐC LED GIỮA Ô (pid.h LEDCAL_*, 01/12/2026): chỉ MODE 3 đo lại; mọi bản ghi Flash mang theo; MODE 1 / 2 và lúc bật nguồn
 * nạp từ Flash. Không hợp lệ -> giữ mốc đang có (Flash / mặc định 44 mm) */
void        MM_LedCal_FromStart(float l_mm, float r_mm, uint16_t raw_l, uint16_t raw_r, uint16_t n);   /* MODE 3 */
void        MM_LedCal_FromRecord(void);         /* Từ bản ghi Flash vừa đọc (MM_Mode_Validate / lúc bật nguồn) */
void        MM_PrintBootInfo(void);             /* Lỗi phần cứng + Flash có map không (lúc khởi động) */
const char *MM_DirName(uint8_t h);
const char *MM_ModeName(uint8_t m);
const char *MM_Mode2AlgoName(uint8_t algo);     /* Tên ngắn của thuật toán MODE 2 (tầng 1 / 2 / 3) */
const char *MM_Mode2TierName(uint8_t tier);     /* Tên ngắn của phương án MODE 2 (1 = Ổn định, 2 = Tối đa) */
void        MM_UI_Debounce_ISR(uint32_t tick, uint32_t *evt);   /* Mắt IR trái + phải -> EVT_UI_*_IR_PRESSED / _RELEASED */
uint8_t     MM_EncSlip_ISR(uint8_t active);     /* 1: bánh nhanh hơn vận tốc đặt quá PICKUP_ENC_OVERSPEED_MMS liên tục
                                                   PICKUP_ENC_MS (mất tải). active = 0: xóa bộ đếm */
void        MM_Still_Restart_ISR(void);         /* Chụp mốc IR / encoder cho kiểm tra đứng yên */
uint8_t     MM_Still_Holding_ISR(void);         /* 1: vẫn đứng yên so với mốc (IR, bánh, rung gia tốc, gyro) */
uint8_t     MM_HandOnLeftEye(void);             /* 1: tay còn che mắt IR trái (>= UI_IR_RELEASE_RAW) */
uint8_t     MM_HandOnRightEye(void);            /* 1: tay còn che mắt IR phải (>= UI_IR_R_RELEASE_RAW) */
#endif

#endif /* MODE_MANAGER_H */
