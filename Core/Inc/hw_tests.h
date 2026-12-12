/**
  ******************************************************************************
  * @file    hw_tests.h
  * @brief   Bài test phần cứng + vùng đệm RAM dùng chung của chúng (11/12/2026)
  ******************************************************************************
  * Công tắc ở app_config.h: APP_TESTS (cả nhóm), APP_TEST_MOTOR_CHAR / APP_TEST_GYRO_CAL / APP_TEST_MOTION, APP_OLD_TESTS.
  * APP_TESTS = 0: không có vùng đệm, không có bài test, không có móc ghi log trong ngắt TIM9 (0 byte RAM).
  *
  * Nơi đặt code:
  *   hw_tests.c               : vùng đệm chung + mượn / trả (HwTest_Buf*), MPU6500_Test
  *   hw_tests_motion.inc      : bài test chuyển động + Gyro_Spin_Calibrate + bài test cũ. pid.c #include ở cuối file
  *                              (cùng 1 đơn vị dịch -> dùng được biến static của pid.c mà không phải lộ ra ngoài)
  *   motor_char.c             : Motor_Char_Sequence / Motor_Char_Poll / Motor_Char_Tick
  * Prototype của từng bài giữ nguyên tên + chỗ cũ (pid.h, motor_char.h) để main.c / tools/motor_char_report.py không đổi;
  * file này include các header đó nên main.c chỉ cần #include "hw_tests.h".
  *
  * VÙNG ĐỆM CHUNG: 1 mảng tĩnh, căn 4 byte, kích thước = nhóm lớn nhất đang bật (HWT_BUF_BYTES). Mỗi bài khi bắt đầu:
  *   1. HwTest_BufAcquire(chủ, số byte): xóa 0 + ghi tên chủ (bài trước mất dữ liệu). _Static_assert ở chỗ gọi kiểm số
  *      byte <= HWT_BUF_BYTES.
  *   2. Gắn con trỏ cho ngắt TIM9 + bật cờ ghi trong __disable_irq() / __enable_irq(). Ngắt chỉ ghi khi con trỏ khác
  *      NULL và chỉ số còn nhỏ hơn dung lượng.
  *   3. In xong: tắt cờ + đưa con trỏ về NULL (tắt ngắt).
  *   *_Poll() in lại chỉ khi HwTest_BufOwner() vẫn là bài đó (HwTest_BufPeek), gọi bài khác thì dữ liệu cũ bị ghi đè.
  ******************************************************************************
  */
#ifndef HW_TESTS_H
#define HW_TESTS_H

#include "app_config.h"
#include <stdint.h>
#include "pid.h"            // Prototype bài test chuyển động / Gyro_Spin_Calibrate, SPIN_CAL_MAX, ST_MAX_RUNS
#include "motor_char.h"     // Prototype Motor_Char_*, CHAR_LOG_SIZE
#include "mpu6500.h"        // MPU_TEMP_LOG_MAX

/* ===== KÍCH THƯỚC TỪNG PHẦN (byte), giữ đúng dung lượng của các mảng tĩnh cũ =====
   (số nguyên thuần để còn dùng được trong #if) */
#define HWT_SPIN_BYTES        (SPIN_CAL_MAX * 12)          // spin_rec cũ: 3000 x 12 B = 36000 (Gyro_Spin_Calibrate, bộ đệm mượn)
#define HWT_CHAR_BASE_BYTES   (CHAR_LOG_SIZE * 16)         // ch_log cũ: 2400 x 16 B = 38400 (motor_char)
#define HWT_ST_META_BYTES     (ST_MAX_RUNS * 312)          // st_runs cũ: 24 x 312 B = 7488 (Straight_Test / Curve_Test...)
#define HWT_MPU_TEMP_BYTES    (MPU_TEMP_LOG_MAX * 24)      // imu_temp_log cũ: 600 x 24 B = 14400 (MPU6500_Test)
#define HWT_OLD_PID_BYTES     (PID_LOG_SIZE * 12)          // pid_log cũ (PID_Test, APP_OLD_TESTS)
#define HWT_OLD_CURVE_BYTES   (CURVE_LOG_N * 18)           // cv_log cũ (Smooth_Turn_Test, APP_OLD_TESTS)

#define HWT_MAX(a, b)         (((a) > (b)) ? (a) : (b))

/* Nhu cầu từng nhóm (0 = nhóm tắt) */
#if APP_TEST_MOTION
/* Curve_Test: st_runs + StRec trên 36000 + 38400 B (như cũ: bộ đệm Gyro_Spin_Calibrate + ch_log của motor_char) */
#define HWT_NEED_MOTION       (HWT_ST_META_BYTES + HWT_SPIN_BYTES + HWT_CHAR_BASE_BYTES)
#else
#define HWT_NEED_MOTION       0
#endif
#if APP_OLD_TESTS
#define HWT_NEED_OLD          HWT_MAX(HWT_OLD_PID_BYTES, HWT_OLD_CURVE_BYTES)
#else
#define HWT_NEED_OLD          0
#endif
#if APP_TEST_MOTOR_CHAR
#define HWT_NEED_CHAR         (HWT_CHAR_BASE_BYTES + HWT_SPIN_BYTES)   // ch_log + phần mượn thêm như cũ = 4650 mẫu
#else
#define HWT_NEED_CHAR         0
#endif
#if APP_TEST_GYRO_CAL
#define HWT_NEED_GYRO         HWT_MAX(HWT_SPIN_BYTES, HWT_MPU_TEMP_BYTES)
#else
#define HWT_NEED_GYRO         0
#endif

#define HWT_BUF_BYTES         HWT_MAX(HWT_MAX(HWT_NEED_MOTION, HWT_NEED_OLD), HWT_MAX(HWT_NEED_CHAR, HWT_NEED_GYRO))

/* Bài đang giữ vùng đệm (dữ liệu trong vùng đệm là của bài này) */
typedef enum {
    HWT_OWNER_NONE = 0,
    HWT_OWNER_ST,             // Straight_Test, Curve_Test, Back_Align_Test, Gyro_Wall_Test (Straight_Test_Poll in lại)
    HWT_OWNER_WALLSCAN,       // Wall_Scan_4Cells_Test
    HWT_OWNER_MAXPERF,        // Max_Accel_Brake_Test
    HWT_OWNER_FULLEXPLORE,    // Maze_FullExplore_Loop_Test
    HWT_OWNER_OLD_PID,        // PID_Test (APP_OLD_TESTS)
    HWT_OWNER_OLD_CURVE,      // Smooth_Turn_Test (APP_OLD_TESTS)
    HWT_OWNER_MOTOR_CHAR,     // Motor_Char_Sequence (Motor_Char_Poll in lại)
    HWT_OWNER_GYRO_SPIN,      // Gyro_Spin_Calibrate
    HWT_OWNER_MPU_TEST        // MPU6500_Test
} HwTestOwner;

#if APP_TEST_MOTOR_CHAR || APP_TEST_GYRO_CAL || APP_TEST_MOTION
#define HWT_HAS_BUF           1
/* Kiểm lúc dịch ở chỗ mượn: count phần tử kiểu type vừa vùng đệm, và type không cần căn lề hơn 4 byte */
#define HWT_ASSERT_FITS(type, count) \
    _Static_assert((sizeof(type) * (uint32_t)(count)) <= (uint32_t)HWT_BUF_BYTES, "vung dem chung khong du cho " #type); \
    _Static_assert(_Alignof(type) <= 4U, #type " can can le hon 4 byte")
/* Luồng chính, lúc không có móc ngắt nào của bài trước còn gắn. Trả đầu vùng đệm (đã xóa 0 'bytes' byte đầu) và ghi
   owner làm chủ; NULL nếu bytes > HWT_BUF_BYTES (khi đó chủ = NONE) */
void       *HwTest_BufAcquire(HwTestOwner owner, uint32_t bytes);
void        HwTest_BufRelease(HwTestOwner owner);   // Thôi giữ (chỉ khi đúng chủ); dữ liệu không bị xóa
HwTestOwner HwTest_BufOwner(void);
void       *HwTest_BufPeek(HwTestOwner owner);      // Đầu vùng đệm nếu owner còn là chủ, NULL nếu không (để *_Poll in lại)
#else
#define HWT_HAS_BUF           0
#endif

/* ===== BÀI TEST (prototype khác: pid.h, motor_char.h) ===== */
// Đo nhiễu IMU khi tắt PWM / PWM băm xung / bánh quay, rồi theo dõi bias gyro theo nhiệt độ
// trong temp_seconds giây (0 = bỏ qua, tối đa MPU_TEMP_LOG_MAX). KÊ BÁNH LÊN. Xong chờ máy tính mở cổng COM rồi in báo cáo.
// APP_TEST_GYRO_CAL
void MPU6500_Test(uint16_t temp_seconds);
// Đo thời gian ổn định mắt thu IR sau khi BẬT / TẮT LED phát (12/12/2026): quét độ trễ 'đổi LED -> ADC lấy mẫu' từ 0
// tới d_max_us (bước step_us, mỗi điểm reps lần lấy trung bình; 0 = mặc định 1000 / 10 / 32, d_max tối đa 1000), in
// CSV + tóm tắt qua USART1 (HC-05). Chờ 1 ký tự UART trước khi đo. Xe đứng yên, đặt vật cản trước các mắt, KHÔNG bão hòa
// (mắt trước < ~3800: tường trước ~8-10 cm). Mất ~40 s (mặc định). Gọi trong while(1) để đo lại ở vị trí khác.
// APP_TESTS, nên dùng bản test (APP_MAZE 0)
void IR_Settle_Test(uint16_t d_max_us, uint16_t step_us, uint16_t reps);

#endif /* HW_TESTS_H */
