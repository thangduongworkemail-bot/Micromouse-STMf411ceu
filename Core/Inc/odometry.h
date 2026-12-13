/**
  ******************************************************************************
  * @file    odometry.h
  * @brief   Ước lượng tư thế (x, y, θ) của xe trong HỆ TOẠ ĐỘ MÊ CUNG (13/12/2026, hướng A)
  *
  * GIAI ĐOẠN 1 = CHẠY SONG SONG: chỉ tính và cho đọc (Odo_GetPose), KHÔNG đi vào điều khiển. Vòng ngoài pid.c và bộ giải
  * vẫn theo dõi vị trí như cũ (quãng đường từng đoạn + đếm ô). Mục đích: đo xem tư thế chung có đủ chính xác không (mô phỏng
  * hsmsim so với tư thế thật, rồi xe thật) trước khi dùng nó cho ô lúc tạm dừng / y0 đầu cung / kiểm tra lệch MODE 2.
  *
  * HỆ TOẠ ĐỘ: gốc = tâm ô (0,0); x hướng Đông, y hướng Bắc; tâm ô (i, j) ở (180 i, 180 j) mm. Vị trí = TÂM TRỤC BÁNH.
  * θ (độ) ngược chiều kim đồng hồ từ hướng Đông (Bắc = 90). Hướng lấy thẳng từ Robot_Heading() (gyro, đã được
  * Wall_FrameUpdate / Back_Align sửa) cộng độ lệch cố định đặt lúc đặt gốc -> odometry không giữ hướng riêng.
  *
  * MỖI 2 ms (ngắt TIM9, Motor_Sensors_Update): x += ds cos θ, y += ds sin θ (ds = quãng tâm trục theo encoder). Không tốn
  * thêm sin / cos: pid.c đã tính cos / sin của Robot_Heading() cho odo_x_mm / odo_y_mm, ở đây chỉ quay theo độ lệch.
  *
  * HIỆU CHỈNH (đều trong ngắt, dùng lại số đo các cơ chế sẵn có, không đọc thêm cảm biến):
  *   - DỌC theo lưới, đoạn thẳng vuông góc: PostEdge (cạnh mất tường) và FrontFix (tường trước trước cung MODE 2) cho
  *     "pha" vị trí dọc thật so với tâm ô (s_grid sau khi sửa, chu kỳ 180 mm). Trộn theo phương sai (Kalman 1 chiều,
  *     ODO_Q_* / ODO_R_*): nguồn nhiễu (PostEdge) kéo ít, nguồn chắc (FrontFix, ép tường) kéo gần hết.
  *   - DỌC theo lưới, đoạn chéo 45 độ: DiagPost (đỉnh trụ góc), pha theo bước chéo 127.28 mm (tâm ô / trụ ở pha 0).
  *     MẶC ĐỊNH TẮT (ODO_DIAG_FIX_ENABLE): sim cho thấy số đo lệch hệ thống ~+11 mm.
  *   - NGANG, đoạn thẳng vuông góc có vách bên chắc (Wall_CenterOffset): lệch ngang mắt bên quy về trục bánh (trừ cánh
  *     tay đòn ODO_EYE_LEVER_MM x sin lệch hướng), lọc thông thấp ODO_LAT_TAU_S.
  *   - ÉP TƯỜNG SAU xong (Back_Update): trục cách tâm ô BACK_FWD_MM về phía tường.
  *   - TỈ LỆ QUÃNG ĐƯỜNG (ODO_SCALE_EST): học từ các số đo dọc, bù sai đường kính bánh (Odo_GetScale).
  *   Mỗi lần sửa chỉ dịch theo 1 trục (dọc hoặc ngang của hướng lưới đang chạy); sai lệch quá cổng ODO_*_GATE_MM bị bỏ.
  *
  * ĐẶT GỐC: Motion_SetOriginISR (bắt đầu lượt / chạy tiếp sau tạm dừng) gọi Odo_OriginISR (chốt hướng lưới); sau đó luồng
  * chính (xe đứng yên) gọi Odo_SetCell với ô + hướng bộ giải đang tin (lượt mới: (0,0) Bắc, có thể áp tường sau).
  ******************************************************************************
  */
#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

#ifndef ODO_ENABLE
#define ODO_ENABLE            APP_MAZE    /* Chỉ bản mê cung (HSM). Bản test: macro rỗng, 0 byte */
#endif

#define ODO_CELL_MM           180.0f      /* Chu kỳ lưới vuông góc (tâm ô) */
/* In tư thế qua UART (robot_hsm.c Main_OdoPrint) khi xe ĐỨNG YÊN: lần dừng lưu Flash sau khi qua đích (MODE 1 / 3), MODE 2 tới đích, về nhà xong,
 * tạm dừng, lỗi. 2 dòng ~0.25 s ở 9600 baud mỗi lần (xe đang dừng, không ảnh hưởng điểm đọc tường). 0: không in */
#ifndef ODO_PRINT
#define ODO_PRINT             1
#endif
#define ODO_DIAG_STEP_MM      127.2792206f/* Chu kỳ lưới chéo 45 độ (180 / sqrt 2): tâm ô / trụ góc ở pha 0 */
#ifndef ODO_EYE_LEVER_MM
#define ODO_EYE_LEVER_MM      70.0f       /* Mắt bên ở trước trục chừng này: lệch hướng psi làm mắt lệch thêm L sin(psi) */
#endif
#ifndef ODO_LAT_TAU_S
#define ODO_LAT_TAU_S         0.10f       /* Hằng thời gian kéo toạ độ ngang về số đo vách bên (lọc nhiễu IR) */
#endif
#ifndef ODO_LAT_GATE_MM
#define ODO_LAT_GATE_MM       30.0f       /* Số đo ngang lệch odometry quá mức này: bỏ (cột / vách xiên / đọc sai) */
#endif
#ifndef ODO_ALONG_GATE_MM
#define ODO_ALONG_GATE_MM     45.0f       /* Sửa dọc lớn hơn mức này: bỏ (pha nhảy sai chu kỳ) */
#endif
#ifndef ODO_GATE_NSIG
#define ODO_GATE_NSIG         3.0f        /* Số đo dọc lệch quá 3 sigma (theo P + R): bỏ. Sim: 1 lần PostEdge sai 25.8 mm */
#endif
#define ODO_GATE_INFLATE      2.0f        /* Mỗi lần bỏ: phương sai dọc x2 (lệch dai dẳng được nhận sau vài lần) */
/* TRỘN SỐ ĐO DỌC KIỂU KALMAN 1 CHIỀU (13/12/2026, sau sim lần 1: kéo cứng về PostEdge làm xấu đi vì PostEdge nhiễu ~5-6 mm
 * mỗi lần, encoder giữa 2 lần sửa chính xác hơn thế). Mỗi trục x / y giữ 1 phương sai P (mm^2): lớn dần theo quãng đi
 * (Q x |ds|), mỗi số đo dọc nguồn i (phương sai R_i) kéo về theo hệ số K = P / (P + R_i) rồi P *= (1 - K). */
#ifndef ODO_Q_ALONG
#define ODO_Q_ALONG           0.02f       /* mm^2 / mm: sai dọc ~1.9 mm sau 1 ô (sai số đường kính bánh / trượt ~1 %) */
#endif
#ifndef ODO_Q_LAT
#define ODO_Q_LAT             0.02f       /* mm^2 / mm: sai ngang theo quãng (sai hướng ~0.5 độ) */
#endif
#define ODO_P_START_MM2       4.0f        /* Đặt xe tay đúng ô: +-2 mm */
#define ODO_P_MAX_MM2         2500.0f     /* Trần phương sai (50 mm) */
#define ODO_P_LAT_WALL_MM2    9.0f        /* Đang có vách bên chắc: phương sai ngang không quá (3 mm)^2 */
#ifndef ODO_R_POSTEDGE_MM2
#define ODO_R_POSTEDGE_MM2    30.0f       /* PostEdge: sim SIDEBEAM 18.5 sai ~5.5 mm RMS mỗi lần */
#endif
#ifndef ODO_R_FRONTFIX_MM2
#define ODO_R_FRONTFIX_MM2    4.0f        /* FrontFix: trung bình nhiều mẫu mắt trước */
#endif
#ifndef ODO_R_DIAGPOST_MM2
#define ODO_R_DIAGPOST_MM2    9.0f
#endif
#ifndef ODO_R_BACK_MM2
#define ODO_R_BACK_MM2        1.0f        /* Ép tường sau: đuôi áp tường */
#endif
/* ƯỚC LƯỢNG TỈ LỆ QUÃNG ĐƯỜNG (13/12/2026): sai đường kính bánh / trượt dọc đều làm sai số dọc tăng TỈ LỆ với quãng, Q
 * không bù được (sim bánh thật lớn hơn 1 %: thô 23 mm RMS, chỉ trộn Kalman vẫn 8 mm). Mỗi số đo dọc (trừ ép tường sau)
 * cho sai tỉ lệ e / quãng-từ-lần-sửa-trước -> odo_scale nhích ODO_SCALE_ETA lần. Odo_GetScale() = gợi ý hiệu chỉnh
 * WHEEL_DIAMETER (đường kính đúng ~ đường kính đang dùng x odo_scale) */
#ifndef ODO_SCALE_EST
#define ODO_SCALE_EST         1
#endif
#ifndef ODO_SCALE_ETA
#define ODO_SCALE_ETA         0.05f       /* Bước học (sim: 0.10 học nhanh hơn nhưng dao động khi bánh đã đúng) */
#endif
#ifndef ODO_SCALE_MIN_MM
#define ODO_SCALE_MIN_MM      150.0f      /* Chỉ học khi đã đi đủ quãng (sai số đo / quãng nhỏ) */
#endif
#define ODO_SCALE_STEP_MAX    0.03f       /* Kẹp sai tỉ lệ mỗi số đo (+-3 %) */
#define ODO_SCALE_LIM         0.05f       /* Kẹp tổng (+-5 %) */
#ifndef ODO_DIAG_FIX_ENABLE
#define ODO_DIAG_FIX_ENABLE   0           /* 13/12/2026: TẮT. Sim: DiagPost lệch hệ thống ~+11 mm (DIAG_POST_IR_DELAY_S
                                             8.7 ms còn theo bộ lọc IR cũ / tầm nhìn trụ) -> làm odometry chéo xấu hơn thô */
#endif

/* Loại hiệu chỉnh (đếm số lần, cho thống kê / in) */
enum {
    ODO_FIX_ALONG = 0,    /* PostEdge, đoạn vuông góc */
    ODO_FIX_DIAG,         /* DiagPost, đoạn chéo */
    ODO_FIX_LAT,          /* Vách bên (đếm chu kỳ 2 ms có số đo) */
    ODO_FIX_BACK,         /* Ép tường sau */
    ODO_FIX_FRONT,        /* FrontFix (tường trước trước cung MODE 2) */
    ODO_FIX_REJECT,       /* Số đo bị cổng loại */
    ODO_FIX_COUNT
};

#if ODO_ENABLE
extern volatile uint32_t odo_fix_n[ODO_FIX_COUNT];   /* Đếm số lần sửa mỗi nguồn (cộng dồn từ lúc bật nguồn) */
extern volatile float    odo_raw_x, odo_raw_y;  /* Cùng tích phân nhưng KHÔNG hiệu chỉnh (so sánh) */
#ifdef ODO_DEBUG_RAW                           /* Chỉ mô phỏng */
extern volatile float    odo_dbg_meas[ODO_FIX_COUNT];
extern volatile uint8_t  odo_dbg_dir[ODO_FIX_COUNT];
extern volatile uint32_t odo_dbg_seq[ODO_FIX_COUNT];
#endif

/* --- Ngắt TIM9 --- */
void Odo_OriginISR(float h_grid_ref_deg);                       /* Motion_SetOriginISR: chốt hướng lưới, chờ Odo_SetCell */
void Odo_PredictISR(float ds_mm, float cos_h, float sin_h);     /* ds tâm trục, cos / sin của Robot_Heading() */
/* Pha dọc thật s_meas_mm (mm, cùng hệ lưới: tâm ô = bội 180 khi vuông góc, trụ / tâm ô = bội 127.28 khi chéo) theo hướng
 * lưới gần heading_tgt_deg nhất (bội 45 độ). kind: ODO_FIX_* (chọn phương sai số đo) */
void Odo_AlongFixISR(float s_meas_mm, float heading_tgt_deg, uint8_t kind);
/* Lệch ngang đo ở MẮT BÊN (mm, + = lệch trái đường tâm ô), lệch hướng thân so với lưới (độ, + = trái) */
void Odo_LatFixISR(float lat_eye_mm, float head_err_deg, float heading_tgt_deg);

/* --- Luồng chính (xe đứng yên) --- */
void Odo_SetCell(uint8_t cx, uint8_t cy, uint8_t dir, float back_off_mm);   /* dir 0 Bắc 1 Đông 2 Nam 3 Tây */
bool Odo_IsValid(void);
void Odo_GetPose(float *x_mm, float *y_mm, float *th_deg);      /* th: [-180, 180) */
void Odo_GetSigma(float *sx_mm, float *sy_mm);                  /* Độ lệch chuẩn ước lượng theo x / y (mm) */
void Odo_GetRaw(float *x_mm, float *y_mm);                      /* Tích phân thô (không hiệu chỉnh), cùng hệ mê cung */
float Odo_GetScale(void);                                       /* Hệ số tỉ lệ quãng đã học (1 = encoder đúng) */

#define ODO_ORIGIN_ISR(h)                 Odo_OriginISR(h)
#define ODO_PREDICT_ISR(d, c, s)          Odo_PredictISR((d), (c), (s))
#define ODO_ALONG_FIX_ISR(s, h, k)        Odo_AlongFixISR((s), (h), (k))
#define ODO_LAT_FIX_ISR(l, e, h)          Odo_LatFixISR((l), (e), (h))
#else
#define ODO_ORIGIN_ISR(h)                 ((void)0)
#define ODO_PREDICT_ISR(d, c, s)          ((void)0)
#define ODO_ALONG_FIX_ISR(s, h, k)        ((void)0)
#define ODO_LAT_FIX_ISR(l, e, h)          ((void)0)
#endif

#endif /* ODOMETRY_H */
