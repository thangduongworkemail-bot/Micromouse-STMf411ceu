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

// LẤY NHIỀU MẪU (13/12/2026, giảm trễ IR): DMA vòng ghi ADC_IR_OVS_N lượt quét 4 kênh liên tiếp vào adc_dma[] (TIM4 5 kHz
// -> 10 lượt = đúng 2 ms giữa 2 lần IR_Tick). Trước đây DMA chỉ có 4 ô (mẫu sau đè mẫu trước), IR_Tick lấy 1 mẫu / 2 ms
// rồi phải lọc trung vị 3 + IIR K 0.3 (trễ ~7-8 ms); nay trung bình cả khối 2 ms (trễ ~1 ms) + IIR nhẹ
#define ADC_IR_OVS_N          10U         // Số lượt quét trong vùng DMA (= 2 ms x tần số TIM4 5 kHz). Đổi TIM4 thì đổi theo
extern volatile uint16_t adc_dma[ADC_IR_OVS_N * ADC_IR_CHANNELS];   // [lượt k * 4 + kênh], DMA ghi liên tục

// [0] = trước-trái (FL), [1] = trái (L), [2] = phải (R), [3] = trước-phải (FR)
// 13/12/2026: KHÔNG còn do DMA ghi. IR_Tick (ngắt TIM9, mỗi 2 ms) ghi trung bình khối 2 ms (bỏ mẫu lớn nhất + nhỏ nhất)
// của từng kênh, chưa qua IIR. Thang thô như cũ (print_LED, nút ảo mắt trái mode_manager.c dùng)
extern volatile uint16_t adc_value[ADC_IR_CHANNELS];

void ADC_IR_Start(void);                  // Bật DMA trước rồi mới bật TIM4 kích chuyển đổi
// Lượt quét 4 kênh HOÀN TẤT gần nhất trong adc_dma[] (theo bộ đếm DMA), không qua trung bình. Cho IR_Settle_Test (đo
// ngay sau 1 lần kích cụ thể, ngắt đang tắt nên adc_value[] không cập nhật)
void ADC_IR_LatestSet(uint16_t out[ADC_IR_CHANNELS]);
void ADC_IR_EmittersOn(void);
void ADC_IR_EmittersOFF(void);// Tắt LED phát hồng ngoại

// ===== 2 MẮT TRƯỚC (03/12/2026: bảng trực tiếp IRFL -> mm và IRFR -> mm, bỏ bảng quy đổi IRFL->IRFR riêng) =====
// Mỗi mắt 1 bảng riêng 1.0 .. 14.0 cm bước 0.5 cm (27 điểm, adc.c). IR_FL_ToRef() quy đổi IRFL -> mm -> thang IRFR
// qua 2 bảng này (giống IR_L_ToRef cho mắt bên). IRFL bắt đầu vào gối bão hòa từ ~3848 (2.0 cm)
#define IR_FL_SAT             3850        // IRFL từ mức này trở lên coi là bão hòa
uint16_t IR_FL_ToRef(uint16_t fl_raw);    // Quy đổi 1 giá trị IRFL thô về thang IRFR (qua mm)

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
// MẮT TRƯỚC -> mm (03/12/2026, bảng 1.0..14.0 cm bước 0.5 cm cho cả IRFL và IRFR). Ngoài bảng: xa hơn 140 mm theo
// d^-1.38 (kẹp IR_FRONT_FAR_MM), gần hơn 10 mm trả IR_FRONT_NEAR_MM
#define IR_FRONT_NEAR_MM      10.0f
#define IR_FRONT_FAR_MM       400.0f
float IR_FL_RawToMM(uint16_t raw);        // 1 giá trị IRFL thô -> mm mũi - tường
float IR_FR_RawToMM(uint16_t raw);        // 1 giá trị IRFR thô -> mm mũi - tường
float IR_FL_MM(void);                     // Từ IRFL đã lọc -> mm mũi - tường
float IR_FR_MM(void);                     // Từ IRFR đã lọc -> mm mũi - tường
float IR_F_RawToMM(float ir_fr_scale);    // 1 giá trị thang IRFR -> mm mũi - tường
float IR_F_MM(void);                      // min(dFL, dFR) đã lọc -> mm mũi - tường (mắt gần tường hơn)

// ===== IR ĐÃ LỌC (cho điều khiển theo tường, pid.c) =====
// IR_Tick() gọi mỗi 2ms trong ngắt TIM9: trung bình khối 2 ms của adc_dma[] (ADC_IR_OVS_N mẫu, bỏ lớn nhất + nhỏ nhất:
// chặn gai / mẫu tụt về 0) + lọc thông thấp IR_FILT_K.
// Các hàm _Filt trả về theo thang chuẩn (trước: thang IRFR, bên: thang IRR): IRFL, IRL đã quy đổi theo bảng
// 13/12/2026: 0.3 -> 0.6. Trễ tổng (với khối trung bình ~1 ms + mắt thu ~0.5 ms) ~7-8 ms -> ~2.5-3 ms; nhiễu trắng còn
// ~0.22 lần 1 mẫu (trước ~0.34). Chưa đo nhiễu / trễ trên xe thật. PostEdge (pid.c) đọc adc_value[] + trung vị 3 riêng,
// không qua IIR: trước trễ ~2-2.5 ms, nay thêm ~1 ms (khối trung bình) -> mốc POST_EDGE_OFFSET_MM (Wall_Scan 400 mm/s)
// dời ~0.4 mm. WALL_STOP_LEAD_S (0.04 s, tính cả ~9 ms trễ lọc cũ) nay dư an toàn ~5 ms
#define IR_FILT_K             0.6f        // Hệ số lọc mỗi 2ms (~1.3 ms)
void  IR_Tick(void);
float IR_FL_Filt(void);
float IR_FR_Filt(void);
float IR_L_Filt(void);
float IR_R_Filt(void);
// 11/12/2026: mắt bên CHƯA qua lọc IIR IR_FILT_K (ít trễ hơn) - cho bộ theo dõi vách theo quãng đường (pid.c
// SideWallHold) và đọc vách dự phòng của bộ giải. 13/12/2026: trước là trung vị 3 mẫu 2 ms gần nhất (trễ ~2 ms), nay là
// trung bình khối 2 ms (= adc_value[1] / [2], trễ ~1 ms); tên hàm giữ nguyên
uint16_t IR_L_MedRaw(void);               // IRL thô (thang IRL, chưa quy đổi), trung bình khối 2 ms
uint16_t IR_R_MedRaw(void);               // IRR thô, trung bình khối 2 ms
float    IR_L_MedMM(void);                // IR_L_RawToMM(IR_L_MedRaw())
float    IR_R_MedMM(void);                // IR_R_RawToMM(IR_R_MedRaw())

void print_LED(void);                     // Debug: in 4 giá trị ADC (+ FLq, Lq, r, dL / dR mm)

#endif /* ADC_H */
