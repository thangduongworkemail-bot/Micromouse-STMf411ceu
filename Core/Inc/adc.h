/**
  ******************************************************************************
  * @file    adc.h
  * @brief   4 cảm biến hồng ngoại đo tường: ADC1 IN4..IN7 (PA4..PA7),
  *          quét bằng DMA2 Stream0 vòng tròn, TIM4 CC4 kích ~5kHz
  *
  * LƯU Ý: không bật "Generate peripheral initialization as a pair of .c/.h files"
  * trong CubeMX - CubeMX sẽ sinh Core/Src/adc.c riêng và đè lên file này.
  ******************************************************************************
  */
#ifndef ADC_H
#define ADC_H

#include "main.h"

#define ADC_IR_CHANNELS       4           // = ADC1 NbrOfConversion trong CubeMX

// [0] = trước-trái (FL), [1] = trái (L), [2] = phải (R), [3] = trước-phải (FR)
// DMA ghi liên tục vào đây -> volatile
extern volatile uint16_t adc_value[ADC_IR_CHANNELS];

void ADC_IR_Start(void);                  // Bật DMA trước rồi mới bật TIM4 kích chuyển đổi
void ADC_IR_EmittersOn(void);             // Bật LED phát hồng ngoại

// ===== QUY ĐỔI 2 MẮT TRƯỚC VỀ CÙNG THANG (cùng khoảng cách -> cùng giá trị) =====
// IRFR làm CHUẨN; IRFL quy đổi theo bảng nội suy (adc.c) về thang IRFR. Bảng phải đo khi xe VUÔNG GÓC THẬT với tường
// (lệch 1% giữa 2 mắt ~ căn sai vài độ, xem adc.c). Đổi LED / điện trở / hướng mắt thì đo lại.
// 01/12/2026: người dùng đổi LED cả 4 mắt, bảng đo lại (19 lần đặt yên vuông góc): FR/FL ~0.72 (trước ~0.4).
// IRFL tuyến tính tới IRFR ~2500 (thô ~3543), nén mạnh từ thô ~3836, coi bão hòa từ IR_FL_SAT (quy đổi kẹp ~3130).
// -> vùng căn tường (WALL_TARGET_IR) không còn bị IRFL bão hòa như LED cũ
#define IR_FL_SAT             3840        // IRFL từ mức này trở lên coi là bão hòa
uint16_t IR_FL_ToRef(uint16_t fl_raw);    // Quy đổi 1 giá trị IRFL thô về thang IRFR

// ===== 2 MẮT BÊN (LED mới 01/12/2026) =====
// Tường bên song song với xe, khoảng cách từ MÉP THÂN xe tới tường; mỗi mắt 1 bảng (adc.c). Trái IRL: 10..100 mm bước 5,
// bão hòa ~3850 ở 10 mm. Phải IRR (đo lại lần 2 cùng ngày): 10..140 mm bước 5, 1920 ở 10 mm, không bão hòa. Xe giữa ô
// (mép thân cách tường 44 mm): IRL ~1510, IRR ~994. IRR làm CHUẨN: Lq của print_LED = IRR ở cùng khoảng cách với IRL
uint16_t IR_L_ToRef(uint16_t l_raw);      // Quy đổi 1 giá trị IRL thô về thang IRR (qua mm)
// Khoảng cách MÉP THÂN - tường bên (mm) theo bảng: điều khiển (cân giữa ô, né tường, có / không có vách) dùng số này.
// Ngoài bảng (trái > 100, phải > 140 mm) chỉ là ước lượng "xa" theo 1/d^2, kẹp IR_SIDE_FAR_MM; gần hơn 10 mm trả
// IR_SIDE_NEAR_MM
#define IR_SIDE_NEAR_MM       10.0f
#define IR_SIDE_FAR_MM        250.0f
float IR_L_RawToMM(uint16_t raw);         // 1 giá trị IRL thô -> mm
float IR_R_RawToMM(uint16_t raw);         // 1 giá trị IRR thô -> mm
float IR_L_MM(void);                      // Từ IRL đã lọc (IR_Tick) -> mm
float IR_R_MM(void);                      // Từ IRR đã lọc -> mm
// MẮT TRƯỚC -> mm (01/12/2026, bảng người dùng IRFR theo khoảng cách MŨI XE - tường 2.5-15 cm, chỉ để theo dõi / in;
// điều khiển vẫn so ngưỡng IR, pid.h WALL_*_IR). Ngoài bảng: xa hơn 150 mm theo d^-1.38 (kẹp IR_FRONT_FAR_MM), gần hơn
// 25 mm trả IR_FRONT_NEAR_MM
#define IR_FRONT_NEAR_MM      25.0f
#define IR_FRONT_FAR_MM       400.0f
float IR_F_RawToMM(float ir_fr_scale);    // 1 giá trị thang IRFR -> mm mũi - tường
float IR_F_MM(void);                      // max(FLq, FR) đã lọc -> mm mũi - tường

// ===== IR ĐÃ LỌC (cho điều khiển theo tường, pid.c) =====
// IR_Tick() gọi mỗi 2ms trong ngắt TIM9: trung vị 3 mẫu (bỏ gai, mẫu tụt về 0) + lọc thông thấp IR_FILT_K.
// Các hàm _Filt trả về theo thang chuẩn (trước: thang IRFR, bên: thang IRR): IRFL, IRL đã quy đổi theo bảng
#define IR_FILT_K             0.3f        // Hệ số lọc mỗi 2ms (~6ms)
void  IR_Tick(void);
float IR_FL_Filt(void);
float IR_FR_Filt(void);
float IR_L_Filt(void);
float IR_R_Filt(void);

void print_LED(void);                     // Debug: in 4 giá trị ADC (+ FLq, Lq, r, dL / dR mm)

#endif /* ADC_H */
