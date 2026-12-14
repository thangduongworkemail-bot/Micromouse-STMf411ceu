/**
  ******************************************************************************
  * @file    collision.h
  * @brief   Phát hiện va chạm CHỈ bằng gia tốc kế MPU6500 (25/10/2026, thay Crash_Update cũ trong mpu6500.c)
  *
  * Dùng lại mẫu IMU có sẵn (DMA 500 Hz, ±8 g): mpu6500.c gọi Collision_Update() trong Lift_Update cho mỗi mẫu, không
  * đọc thêm MPU6500. Va chạm -> Lift_Lock(IMU_STATE_CRASHED) (cơ chế dừng có sẵn: hủy chuyển động, phanh, Mode Manager
  * tạm dừng "VA CHAM" rồi chạy tiếp khi xe nằm yên). Không sửa bản đồ.
  *
  * THUẬT TOÁN (mỗi mẫu, trong callback I2C, chỉ vài phép tính):
  *   1. Trung vị 3 mẫu từng trục (bỏ gai 1 mẫu do I2C).
  *   2. Nền = lọc thông thấp COLLISION_BASE_TAU_S (trọng lực + offset accel + phần đổi chậm); gia tốc động = mẫu - nền,
  *      chiếu lên 2 trục NẰM NGANG theo hướng trọng lực lúc xe nằm trên sàn (vấp gờ sàn chủ yếu theo chiều đứng).
  *   3. D = |gia tốc động ngang| (g); J = |thay đổi gia tốc động ngang trong COLLISION_JERK_LAG_SAMPLES mẫu| (g);
  *      DV = |tổng gia tốc động ngang x dt trong COLLISION_WINDOW_SAMPLES mẫu gần nhất| (m/s, ~ vận tốc bị mất).
  *   4. Xác nhận va chạm khi CÙNG LÚC: trong cửa sổ có >= COLLISION_CONFIRM_SAMPLES mẫu D >= COLLISION_THRESHOLD_G, có
  *      ít nhất 1 mẫu J >= COLLISION_JERK_THRESHOLD_G (khởi đầu đột ngột) và DV >= COLLISION_DV_THRESHOLD_MS. Rung động
  *      có trung bình 0 (DV nhỏ), tăng tốc / phanh / cua theo lệnh <= ~0.2 g và đổi chậm (D, J nhỏ).
  *   5. 1 sự kiện mỗi lần va chạm: sau khi báo, khóa COLLISION_COOLDOWN_MS VÀ phải có COLLISION_WINDOW_SAMPLES mẫu liên
  *      tiếp D < COLLISION_QUIET_G (tín hiệu về bình thường) mới cho báo lần mới.
  *   Chỉ xét khi xe trên sàn, đã có hướng trọng lực, PID đang chạy (armed); không armed vẫn cập nhật nền / cửa sổ.
  *
  * NGƯỠNG CHƯA HIỆU CHỈNH TRÊN XE THẬT: số mặc định dưới đây là điểm xuất phát (ước lượng vật lý + mô hình IMU trong
  * mô phỏng), KHÔNG bảo đảm độ chính xác. Hiệu chỉnh:
  *   a) Chạy bình thường (đi thẳng, tăng tốc, phanh gấp, quay tại chỗ, cua 90, qua gờ sàn), gọi print_collision() lặp
  *      trong while(1): cột d_max / j_max / dv_max = lớn nhất kể từ dòng trước. Ghi lại giá trị lớn nhất N.
  *   b) Va chạm có kiểm soát (đâm tường trước khi đi thẳng ở vài tốc độ, quệt tường bên khi cua; wall_guard = 0 để xe
  *      không tự dừng trước tường): sau mỗi lần, xe dừng -> Collision_LogPrint() in dạng sóng quanh lúc va (D, J, DV
  *      từng mẫu 2 ms) + print_collision(). Ghi giá trị lớn nhất C của mỗi lần.
  *   c) Mỗi ngưỡng đặt giữa N (lớn nhất lúc chạy bình thường) và C (nhỏ nhất lúc va chạm muốn bắt), nghiêng về phía N
  *      nếu muốn nhạy hơn. N và C chồng lấn thì ưu tiên DV (ít chịu ảnh hưởng của bộ lọc DLPF 20 Hz trong chip).
  ******************************************************************************
  */
#ifndef COLLISION_H
#define COLLISION_H

#include <stdint.h>

/* ===== CẤU HÌNH (đơn vị: g, m/s, mẫu = 2 ms ở 500 Hz, ms) =====
 * 14/12/2026: nâng từ mức xe cũ (<= 0.2 g) lên khớp xe MODE 2 MPROF_RUN (đề-pa 0.51 g, phanh 0.46 g, cua 0.41 g,
 * hợp lực cua+hãm tới ~0.62 g) và cộng thêm gia tốc đặt a_cmd_g trong Collision_Update() để tuyệt đối không báo
 * va chạm giả khi cua gắt / tăng phanh mạnh, trong khi đâm tường thật (2.5-6 g, DV >= 0.5 m/s) vẫn khóa ngay. */
#define COLLISION_ENABLE            1         /* 0: chỉ tính + ghi log, không báo va chạm (dùng khi hiệu chỉnh) */
#define COLLISION_BASE_TAU_S        0.5f      /* Hằng số thời gian của nền (s): dài hơn xung va chạm (10-40 ms) nhiều */
#define COLLISION_THRESHOLD_G       1.20f     /* D nền: gia tốc động ngang vượt mức này (+ a_cmd_g) = 1 mẫu va chạm */
#define COLLISION_JERK_LAG_SAMPLES  5U        /* J so với mẫu cách chừng này (5 = 10 ms) */
#define COLLISION_JERK_THRESHOLD_G  0.85f     /* J: độ giật gia tốc ngang trong 10 ms (g; chuyển tiếp SS180 ~0.4-0.55 g) */
#define COLLISION_DV_THRESHOLD_MS   0.30f     /* DV nền: vận tốc ngang mất trong 40 ms (+ a_cmd_g*g*0.04 s) */
#define COLLISION_WINDOW_SAMPLES    20U       /* Cửa sổ xác nhận (20 mẫu = 40 ms) */
#define COLLISION_CONFIRM_SAMPLES   3U        /* Số mẫu D >= ngưỡng cần có trong cửa sổ */
#define COLLISION_COOLDOWN_MS       500U      /* Sau 1 lần báo: không báo lại ít nhất chừng này */
#define COLLISION_QUIET_G           0.65f     /* D dưới mức này (+ a_cmd_g) = bình thường (cho phép rearm sau cua) */
#define COLLISION_LOG_PRE           50U       /* Log dạng sóng: số mẫu trước lúc bắt đầu ghi (100 ms) */
#define COLLISION_LOG_POST          100U      /* ... và sau đó (200 ms) */

/* Số liệu của lần va chạm gần nhất (để in / hiệu chỉnh) */
typedef struct {
    uint32_t t_ms;                /* HAL_GetTick() lúc xác nhận */
    uint32_t count;               /* Số lần va chạm đã báo từ lúc bật nguồn */
    float    d_max_g;             /* D lớn nhất trong đợt (g) */
    float    j_max_g;             /* J lớn nhất trong đợt (g / COLLISION_JERK_LAG_SAMPLES mẫu) */
    float    dv_ms;               /* DV lúc xác nhận (m/s) */
} CollisionEvent;

/* ===== API ===== */
extern volatile uint8_t collision_detected;   /* 1: có va chạm chưa được tầng trên xử lý (đọc qua Collision_Detected) */
void    Collision_Init(void);     /* Xóa trạng thái (MPU6500_Setup gọi) */
/* GỌI TRONG NGẮT (callback I2C, mỗi mẫu IMU mới): a_g = gia tốc 3 trục chip (g), e1 / e2 = 2 trục nằm ngang (vector
 * đơn vị, hệ chip), dt = thời gian từ mẫu trước (s), armed = 1 khi xe trên sàn + PID đang chạy, a_cmd_g = độ lớn gia
 * tốc ngang+dọc đặt bởi bộ điều khiển (g, >= 0) để bù ngưỡng động khi cua/tăng/phanh mạnh.
 * Trả 1 đúng 1 lần cho mỗi va chạm được xác nhận (người gọi dừng xe), 0 còn lại */
uint8_t Collision_Update(const float a_g[3], const float e1[3], const float e2[3], float dt, uint8_t armed, float a_cmd_g);
uint8_t Collision_Detected(void);                    /* collision_detected: 1 = có va chạm chưa xử lý */
uint8_t Collision_GetEvent(CollisionEvent *out);     /* Chép số liệu lần gần nhất; trả collision_detected */
void    Collision_Clear(void);                       /* Tầng trên đã xử lý xong: xóa collision_detected */
/* ===== LOG HIỆU CHỈNH (luồng chính, in qua UART - chặn, chỉ gọi khi xe đứng yên hoặc lúc chạy thử) ===== */
void    print_collision(void);    /* 1 dòng CSV: D, J, DV hiện tại + lớn nhất kể từ dòng trước, số lần va chạm */
uint8_t Collision_LogReady(void); /* 1: đã ghi xong 1 đoạn dạng sóng (từ lúc D >= COLLISION_QUIET_G) */
void    Collision_LogPrint(void); /* In đoạn dạng sóng (~150 dòng, ~3 s ở 9600 baud) rồi cho ghi đoạn mới */

#endif /* COLLISION_H */
