/**
  ******************************************************************************
  * @file    adc.c
  * @brief   4 cảm biến hồng ngoại đo tường
  *
  * Phần cứng (CubeMX): ADC1 quét IN4..IN7, mỗi lần TIM4 CC4 (~5kHz) kích 1 lượt 4 kênh,
  * DMA2 Stream0 vòng tròn chép kết quả vào adc_value[] -> CPU không phải làm gì,
  * đọc adc_value[] lúc nào cũng được giá trị mới nhất.
  ******************************************************************************
  */
#include "adc.h"
#include <stdio.h>          // sprintf
#include <math.h>           // sqrtf (khoảng cách ngoài bảng mắt bên)

extern ADC_HandleTypeDef hadc1;           // main.c (CubeMX)
extern TIM_HandleTypeDef htim4;

// Thêm từ khóa volatile để báo cho CPU biết mảng này bị thay đổi ngầm bởi DMA
volatile uint16_t adc_value[ADC_IR_CHANNELS];

static char msg[200];                     // Bộ đệm in USB của module này

// ===== KHỞI ĐỘNG =====
// Kích hoạt ADC ở chế độ DMA TRƯỚC để nó nằm chờ tín hiệu, rồi mới bật TIM4 phát xung kích.
// Ngược lại (TIM4 trước): xung kích có thể rơi vào lúc ADC đã bật mà DMA chưa bật
// -> ADC tràn (OVR), DMA ngừng nhận yêu cầu và adc_value[] đứng im mãi.
void ADC_IR_Start(void)
{
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_value, ADC_IR_CHANNELS);
    // Kích Hoạt Tim4 nguồn trig cho DMA ADC 5khz
    // TIM 4 CH4 no output generator PWWM
    HAL_TIM_Base_Start(&htim4);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}
// Bật tất cả LED phát (Chỉ để test, nếu làm mạch thật cần băm xung theo Timer)
// (PA3 là IN1 động cơ phải nên không bật ở đây)
void ADC_IR_EmittersOn(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_SET);
}

// ===== QUY ĐỔI 2 MẮT TRƯỚC VỀ CÙNG THANG (xem adc.h) =====
// Bảng IRFL thô -> IRFR cùng khoảng cách. Đổi linh kiện / chỉnh độ nhạy LED thì phải đo lại bảng.
// BẢNG PHẢI ĐO KHI XE VUÔNG GÓC THẬT với tường: 2 mắt chỉ cần lệch nhau ~1% là căn tường sai vài độ.
// ĐO LẠI 01/12/2026 sau khi người dùng đổi LED / điện trở CẢ 4 MẮT (log "2 led truoc", 2061 dòng print_LED): xe đặt
// VUÔNG GÓC với tường, lùi dần từ chạm tường ra xa (không theo khoảng cách cố định) -> 19 lần đặt yên. Mỗi nút = trung
// vị IRFL / IRFR của 1 lần đặt (12-125 mẫu). FR/FL 0.71-0.73 ở IRFR 1000-2500, 0.75-0.78 ở 520-870 (trước: ~0.4).
// IRFL không còn bão hòa ở vùng căn tường: tới IRFR ~2500 (thô 3543) vẫn tuyến tính, sau đó vào "gối" (3836 -> 3098,
// 3867 -> 3621), chạm tường cả 2 mắt ~3950. Bảng cũ (5 lần đo 10-14/10/2026, LED cũ) bỏ hẳn.
static const uint16_t ir_fl_raw[] = {  669,  738,  796,  875,  998, 1149, 1291, 1492, 1677, 1934,
                                      2126, 2363, 2714, 3100, 3543, 3836, 3867 };
static const uint16_t ir_fl_ref[] = {  524,  572,  618,  677,  759,  866,  944, 1081, 1214, 1389,
                                      1540, 1711, 1946, 2214, 2500, 3098, 3621 };
#define IR_FL_TAB_N  (sizeof(ir_fl_raw) / sizeof(ir_fl_raw[0]))

// ===== 2 MẮT BÊN (đo lại 01/12/2026, LED mới) =====
// Người dùng đặt tường bên song song với xe, khoảng cách từ MÉP THÂN xe tới tường 1.0 .. 10.0 cm (bước 0.5 cm), đọc IRL
// và IRR. Mắt phải sáng hơn ~2 lần (IRR/IRL 1.0 ở 1 cm, 1.5-2.2 từ 2.5 cm) và BÃO HÒA ~3700-3900 khi mép thân < ~3 cm.
// Cùng chỉ số i: ir_side_l[i] / ir_side_r[i] là số đọc khi mép thân cách tường ir_side_mm[i] (IR tăng dần, mm giảm dần)
static const uint16_t ir_side_l[]  = {  530,  576,  625,  675,  747,  810,  880,  989, 1100, 1180,
                                       1300, 1470, 1670, 1890, 2170, 2520, 2950, 3500, 3850 };
static const uint16_t ir_side_r[]  = { 1147, 1240, 1390, 1430, 1500, 1614, 1763, 1892, 2066, 2215,
                                       2454, 2700, 3071, 3298, 3705, 3821, 3861, 3879, 3895 };
static const uint16_t ir_side_mm[] = {  100,   95,   90,   85,   80,   75,   70,   65,   60,   55,
                                         50,   45,   40,   35,   30,   25,   20,   15,   10 };
#define IR_SIDE_TAB_N  (sizeof(ir_side_mm) / sizeof(ir_side_mm[0]))
// Bảng IRL thô -> IRR cùng khoảng cách = 2 cột của bảng trên (Lq trong print_LED)
#define ir_l_raw     ir_side_l
#define ir_l_ref     ir_side_r
#define IR_L_TAB_N   IR_SIDE_TAB_N

// Nội suy tuyến tính từng đoạn trong bảng x -> y (x tăng dần, n >= 2).
// Dưới bảng (xa hơn điểm xa nhất đã đo): tỉ lệ y0/x0. Trên bảng: kéo dài đoạn cuối, tối đa 4095
static uint16_t IR_Interp(const uint16_t *x, const uint16_t *y, uint32_t n, uint16_t raw)
{
    if (raw <= x[0]) return (uint16_t)((uint32_t)raw * y[0] / x[0]);
    uint32_t i = 1;
    while (i < n - 1 && raw > x[i]) i++;              // Đoạn [i-1, i] chứa raw (cuối bảng thì kéo dài đoạn cuối)
    int32_t v = y[i - 1] + ((int32_t)y[i] - y[i - 1]) * ((int32_t)raw - x[i - 1]) / ((int32_t)x[i] - x[i - 1]);
    if (v > 4095) v = 4095;
    return (uint16_t)v;
}
uint16_t IR_FL_ToRef(uint16_t fl_raw)
{
    if (fl_raw > IR_FL_SAT) fl_raw = IR_FL_SAT;       // Bão hòa: không biết gần hơn bao nhiêu
    return IR_Interp(ir_fl_raw, ir_fl_ref, IR_FL_TAB_N, fl_raw);
}
uint16_t IR_L_ToRef(uint16_t l_raw)  { return IR_Interp(ir_l_raw, ir_l_ref, IR_L_TAB_N, l_raw); }

// ===== LỌC NHIỄU IR (cho điều khiển theo tường) =====
// Mỗi 2ms (ngắt TIM9, pid.c gọi IR_Tick): trung vị 3 mẫu gần nhất (bỏ gai / mẫu tụt về 0) rồi lọc thông thấp
// IR_FILT_K (~6ms). Trả về theo thang chuẩn: IRFL, IRL đã quy đổi theo bảng (trễ ~6-8ms, nhiễu còn ~1/3)
static uint16_t ir_hist[ADC_IR_CHANNELS][3];
static uint8_t  ir_hist_i = 0;
static float    ir_filt[ADC_IR_CHANNELS];
static uint8_t  ir_filt_ok = 0;
static uint16_t Median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) b = c;
    return (a > b) ? a : b;
}
void IR_Tick(void)
{
    for (int c = 0; c < ADC_IR_CHANNELS; c++) {
        uint16_t v = adc_value[c];
        if (!ir_filt_ok) {                            // Lần đầu: điền đầy lịch sử
            ir_hist[c][0] = ir_hist[c][1] = ir_hist[c][2] = v;
            ir_filt[c] = v;
        }
        ir_hist[c][ir_hist_i] = v;
        float m = Median3(ir_hist[c][0], ir_hist[c][1], ir_hist[c][2]);
        ir_filt[c] += IR_FILT_K * (m - ir_filt[c]);
    }
    ir_hist_i = (uint8_t)((ir_hist_i + 1) % 3);
    ir_filt_ok = 1;
}
float IR_FL_Filt(void) { return IR_FL_ToRef((uint16_t)ir_filt[0]); }
float IR_FR_Filt(void) { return ir_filt[3]; }
float IR_L_Filt(void)  { return IR_L_ToRef((uint16_t)ir_filt[1]); }
float IR_R_Filt(void)  { return ir_filt[2]; }

// ===== ĐỔI ADC MẮT BÊN -> KHOẢNG CÁCH MÉP THÂN - TƯỜNG (mm) =====
// Nội suy ngược trong bảng đo (IR tăng dần). Gần hơn điểm 10 mm: trả IR_SIDE_NEAR_MM. Xa hơn điểm 100 mm (IR nhỏ hơn
// điểm xa nhất): kéo dài theo IR ~ 1/d^2 từ điểm đó, kẹp IR_SIDE_FAR_MM (chỉ dùng để biết "xa / không có tường")
static float IR_SideMM(const uint16_t *ir, uint16_t raw)
{
    uint32_t i = 1U;
    if (raw <= ir[0]) {
        const float d = (float)ir_side_mm[0] * sqrtf((float)ir[0] / (float)((raw > 0U) ? raw : 1U));
        return (d < IR_SIDE_FAR_MM) ? d : IR_SIDE_FAR_MM;
    }
    if (raw >= ir[IR_SIDE_TAB_N - 1U]) {
        return IR_SIDE_NEAR_MM;
    }
    while (raw > ir[i]) {
        i++;
    }
    return (float)ir_side_mm[i - 1U] - ((float)ir_side_mm[i - 1U] - (float)ir_side_mm[i]) *
           (float)(raw - ir[i - 1U]) / (float)(ir[i] - ir[i - 1U]);
}
float IR_L_RawToMM(uint16_t raw) { return IR_SideMM(ir_side_l, raw); }
float IR_R_RawToMM(uint16_t raw) { return IR_SideMM(ir_side_r, raw); }
float IR_L_MM(void) { return IR_SideMM(ir_side_l, (uint16_t)ir_filt[1]); }
float IR_R_MM(void) { return IR_SideMM(ir_side_r, (uint16_t)ir_filt[2]); }
// Mắt trước (thang IRFR) -> mm mũi xe - tường, bảng người dùng 01/12/2026 (adc.h IR_F_*). Nội suy tuyến tính giữa 2 điểm
static const uint16_t ir_front_ir[] = { 400, 440, 470, 500, 530, 570, 620, 650, 670, 700, 760, 840, 900, 970, 1026, 1160,
                                        1250, 1417, 1580, 1759, 1950, 2420, 3090, 3620 };
static const uint16_t ir_front_mm[] = { 150, 140, 135, 130, 125, 120, 115, 110, 105, 100, 95, 90, 85, 80, 75, 70,
                                        65, 60, 50, 45, 40, 35, 30, 25 };
#define IR_FRONT_TAB_N (sizeof(ir_front_mm) / sizeof(ir_front_mm[0]))
float IR_F_RawToMM(float v)
{
    uint32_t i;
    if (v <= (float)ir_front_ir[0]) {
        const float d = (float)ir_front_mm[0] * powf((float)ir_front_ir[0] / fmaxf(v, 1.0f), 1.0f / 1.38f);
        return fminf(d, IR_FRONT_FAR_MM);
    }
    if (v >= (float)ir_front_ir[IR_FRONT_TAB_N - 1U]) return IR_FRONT_NEAR_MM;
    for (i = 1U; i < IR_FRONT_TAB_N; i++) {
        if (v <= (float)ir_front_ir[i]) {
            const float f = (v - (float)ir_front_ir[i - 1U]) / (float)(ir_front_ir[i] - ir_front_ir[i - 1U]);
            return (float)ir_front_mm[i - 1U] + f * ((float)ir_front_mm[i] - (float)ir_front_mm[i - 1U]);
        }
    }
    return IR_FRONT_NEAR_MM;
}
float IR_F_MM(void) { return IR_F_RawToMM(fmaxf(IR_FL_Filt(), IR_FR_Filt())); }

// ===== DEBUG =====
//Hàm test LED
void print_LED(){
	      // Sử dụng hàm CDC_Print của bạn để tránh mất gói tin khi USB Busy
	      // FLq: IRFL đã quy đổi về thang IRFR (cùng khoảng cách thì FLq ~ IRFR), "BH" = IRFL bão hòa
	      // Lq : IRL đã quy đổi về thang IRR (cùng khoảng cách thì Lq ~ IRR)
	      // r  : lệch 2 mắt trước (FL - FR) / (FL + FR) đã lọc - đặt xe vuông góc THẬT với tường ở ~WALL_TARGET_IR,
	      //      giá trị này chính là WALL_R_OFFSET (pid.h)
	      // dL / dR: khoảng cách mép thân trái / phải - tường (mm, theo bảng mắt bên; > 100 = ngoài bảng, xa)
	      // dF: khoảng cách MŨI XE - tường trước (mm, bảng mắt trước theo max(FLq, IRFR); > 150 = ngoài bảng, xa)
	      uint16_t fl = adc_value[0], l = adc_value[1], r = adc_value[2], fr = adc_value[3];
	      float ffl = IR_FL_Filt(), ffr = IR_FR_Filt();
	      sprintf(msg, "IRFL:%u | IRL:%u | IRR:%u | IRFR:%u | FLq:%u%s | Lq:%u | r:%+.3f | dL:%.0f dR:%.0f | dF:%.0f\r\n",
	              fl, l, r, fr, IR_FL_ToRef(fl), (fl >= IR_FL_SAT) ? " BH" : "", IR_L_ToRef(l),
	              (ffl + ffr > 1.0f) ? (ffl - ffr) / (ffl + ffr) : 0.0f, IR_L_RawToMM(l), IR_R_RawToMM(r),
	              IR_F_RawToMM(fmaxf((float)IR_FL_ToRef(fl), (float)fr)));
	        UART_Print(msg);
		  HAL_Delay(20);
}
