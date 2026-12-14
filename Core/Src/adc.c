/**
  ******************************************************************************
  * @file    adc.c
  * @brief   4 cảm biến hồng ngoại đo tường
  *
  * Phần cứng (CubeMX): ADC1 quét IN4..IN7, mỗi lần TIM4 CC4 (~5kHz) kích 1 lượt 4 kênh,
  * DMA2 Stream0 vòng tròn chép kết quả vào adc_dma[] (ADC_IR_OVS_N lượt = 2 ms) -> CPU không phải làm gì.
  * 13/12/2026: IR_Tick (mỗi 2 ms) lấy trung bình cả khối vào adc_value[] rồi lọc (trước: DMA ghi thẳng adc_value[4]).
  ******************************************************************************
  */
#include "adc.h"
#include <stdio.h>          // sprintf
#include <math.h>           // sqrtf (khoảng cách ngoài bảng mắt bên)

extern ADC_HandleTypeDef hadc1;           // main.c (CubeMX)
extern TIM_HandleTypeDef htim4;

// DMA ghi liên tục (volatile): ADC_IR_OVS_N lượt quét x 4 kênh, [k * 4 + kênh]
volatile uint16_t adc_dma[ADC_IR_OVS_N * ADC_IR_CHANNELS];
// Trung bình khối 2 ms của từng kênh (IR_Tick ghi trong ngắt TIM9, luồng chính đọc -> volatile)
volatile uint16_t adc_value[ADC_IR_CHANNELS];

static char msg[200];                     // Bộ đệm in USB/UART của module này

// ===== KHỞI ĐỘNG =====
// Kích hoạt ADC ở chế độ DMA TRƯỚC để nó nằm chờ tín hiệu, rồi mới bật TIM4 phát xung kích.
// Ngược lại (TIM4 trước): xung kích có thể rơi vào lúc ADC đã bật mà DMA chưa bật
// -> ADC tràn (OVR), DMA ngừng nhận yêu cầu và adc_value[] đứng im mãi.
void ADC_IR_Start(void)
{
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_dma, ADC_IR_OVS_N * ADC_IR_CHANNELS);   // 13/12/2026: vùng nhiều lượt
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT | DMA_IT_TC);   // DMA vòng tròn tự chạy phần cứng, bỏ ngắt rỗng đỡ tốn CPU
    HAL_NVIC_DisableIRQ(TIM4_IRQn);                                  // Không dùng ngắt TIM4 ở cơ chế đọc liên tục
    HAL_TIM_Base_Start(&htim4);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}
// Lượt quét 4 kênh hoàn tất gần nhất (13/12/2026, cho IR_Settle_Test). Bộ đếm DMA (NDTR) = số ô còn lại tới cuối vùng
// -> ô sẽ ghi tiếp; lượt chứa ô đó có thể đang dở nên lấy lượt ngay trước nó
void ADC_IR_LatestSet(uint16_t out[ADC_IR_CHANNELS])
{
    const uint32_t total = ADC_IR_OVS_N * ADC_IR_CHANNELS;
    const uint32_t next  = (total - (uint32_t)__HAL_DMA_GET_COUNTER(hadc1.DMA_Handle)) % total;
    const uint32_t start = (((next / ADC_IR_CHANNELS) + ADC_IR_OVS_N - 1U) % ADC_IR_OVS_N) * ADC_IR_CHANNELS;
    for (uint32_t k = 0U; k < ADC_IR_CHANNELS; k++) {
        out[k] = adc_dma[start + k];
    }
}
// Bật tất cả LED phát (PA3 là IN1 động cơ phải nên không bật ở đây)
void ADC_IR_EmittersOn(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_SET);
}
void ADC_IR_EmittersOFF(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);
}
// ===== 2 MẮT TRƯỚC -> KHOẢNG CÁCH MŨI XE - TƯỜNG (03/12/2026) =====
// Bỏ bảng quy đổi IRFL -> IRFR riêng; mỗi mắt trước dùng bảng trực tiếp IR -> mm (1.0 .. 14.0 cm bước 0.5 cm, 27 điểm).
// IR tăng dần, mm giảm dần; cùng chỉ số i: ir_front_fl[i] / ir_front_fr[i] đo ở khoảng cách ir_front_mm[i] (mm).
static const uint16_t ir_front_fl[] = {  548,  574,  605,  615,  638,  674,  709,  751,  800,  851,
                                         916,  981, 1059, 1150, 1260, 1380, 1514, 1698, 1862, 2143,
                                        2368, 2713, 3144, 3620, 3848, 3882, 3916 };
static const uint16_t ir_front_fr[] = {  447,  469,  490,  501,  513,  542,  574,  608,  647,  690,
                                         737,  796,  859,  935, 1024, 1112, 1228, 1354, 1528, 1676,
                                        1948, 2193, 2528, 3061, 3793, 3898, 3932 };
static const uint16_t ir_front_mm[] = {  140,  135,  130,  125,  120,  115,  110,  105,  100,   95,
                                          90,   85,   80,   75,   70,   65,   60,   55,   50,   45,
                                          40,   35,   30,   25,   20,   15,   10 };
#define IR_FRONT_TAB_N  (sizeof(ir_front_mm) / sizeof(ir_front_mm[0]))
_Static_assert(sizeof(ir_front_fl) == sizeof(ir_front_mm), "bang mat truoc trai: so diem IR != so diem mm");
_Static_assert(sizeof(ir_front_fr) == sizeof(ir_front_mm), "bang mat truoc phai: so diem IR != so diem mm");
static float    IR_FrontMM(const uint16_t *ir, const uint16_t *mm, uint32_t n, float v);
static uint16_t IR_FrontIRAt(const uint16_t *ir, const uint16_t *mm, uint32_t n, float d);

// ===== 2 MẮT BÊN (LED mới 01/12/2026) =====
// Người dùng đặt tường bên song song với xe, đo khoảng cách từ MÉP THÂN xe tới tường. Mỗi mắt 1 bảng riêng (IR tăng dần,
// mm giảm dần; cùng chỉ số i: ir_side_x[i] đọc khi mép thân cách tường ir_side_x_mm[i]).
// MẮT TRÁI (IRL, lần đo 1): 1.0 .. 10.0 cm bước 0.5 cm, 19 điểm. Bão hòa ~3850 ở 1 cm
static const uint16_t ir_side_l[]    = {  290,  330,  375,  400,  440,  480,  550,  600, 650, 730,
                                         830, 930, 1000, 1170, 1269, 1400, 1700, 1890, 2130 };
static const uint16_t ir_side_l_mm[] = {  100,   95,   90,   85,   80,   75,   70,   65,   60,   55,
                                           50,   45,   40,   35,   30,   25,   20,   15,   10 };
// MẮT PHẢI (IRR, cập nhật 03/12/2026 theo ảnh đo mới): 1.0 .. 12.0 cm bước 0.5 cm, 23 điểm (1 cm: 3742; giữa ô 44 mm ~1910)
static const uint16_t ir_side_r[]    = {  170,200,  250,  300,  330,  350,  400,
                                         450, 465, 520, 640, 750, 870, 1000, 1171, 1420, 1680,
                                         1860, 2150, 2400, 2660, 3333, 3742 };
static const uint16_t ir_side_r_mm[] = {  120,  115,  110,  105,  100,   95,
                                           90,   85,   80,   75,   70,   65,   60,   55,   50,   45,
                                           40,   35,   30,   25,   20,   15,   10 };
#define IR_SIDE_L_N  (sizeof(ir_side_l_mm) / sizeof(ir_side_l_mm[0]))
#define IR_SIDE_R_N  (sizeof(ir_side_r_mm) / sizeof(ir_side_r_mm[0]))
_Static_assert(sizeof(ir_side_l) == sizeof(ir_side_l_mm), "bang mat trai: so diem IR != so diem mm");
_Static_assert(sizeof(ir_side_r) == sizeof(ir_side_r_mm), "bang mat phai: so diem IR != so diem mm");
static float IR_SideMM(const uint16_t *ir, const uint16_t *mm, uint32_t n, uint16_t raw);
static uint16_t IR_SideIRAt(const uint16_t *ir, const uint16_t *mm, uint32_t n, float d);

// IRFL thô -> IRFR cùng khoảng cách (qua 2 bảng mm, bỏ bảng quy đổi IRFL->IRFR riêng)
uint16_t IR_FL_ToRef(uint16_t fl_raw)
{
    if (fl_raw > IR_FL_SAT) fl_raw = IR_FL_SAT;       // Bão hòa: không biết gần hơn bao nhiêu
    return IR_FrontIRAt(ir_front_fr, ir_front_mm, IR_FRONT_TAB_N,
                        IR_FrontMM(ir_front_fl, ir_front_mm, IR_FRONT_TAB_N, (float)fl_raw));
}
// IRL thô -> IRR cùng khoảng cách (Lq trong print_LED): IRL -> mm theo bảng trái -> IRR theo bảng phải (2 bảng khác lưới)
uint16_t IR_L_ToRef(uint16_t l_raw)
{
    return IR_SideIRAt(ir_side_r, ir_side_r_mm, IR_SIDE_R_N, IR_SideMM(ir_side_l, ir_side_l_mm, IR_SIDE_L_N, l_raw));
}

// ===== LỌC NHIỄU IR (cho điều khiển theo tường) =====
// Mỗi 2ms (ngắt TIM9, pid.c gọi IR_Tick): trung bình ADC_IR_OVS_N mẫu của khối 2 ms vừa qua trong adc_dma[] (bỏ mẫu lớn
// nhất + nhỏ nhất: chặn gai / mẫu tụt về 0) -> adc_value[], rồi lọc thông thấp IR_FILT_K. Trả về theo thang chuẩn: IRFL,
// IRL đã quy đổi theo bảng. 13/12/2026: thay trung vị 3 mẫu 2 ms + IIR 0.3 (trễ ~7-8 ms) -> trễ ~2.5-3 ms, nhiễu ít hơn
static float    ir_filt[ADC_IR_CHANNELS];
static uint8_t  ir_filt_ok = 0;
// Cache khoảng cách mm tính đúng 1 lần mỗi chu kỳ 2 ms trong IR_Tick() (14/12/2026): tránh tra bảng / gọi powf() lặp
// 4-6 lần trong cùng 1 tick TIM9. Khởi tạo mặc định "xa / không tường" an toàn trước tick 2 ms đầu tiên.
static volatile float ir_mm_cache[ADC_IR_CHANNELS] = {
    IR_FRONT_FAR_MM, IR_SIDE_FAR_MM, IR_SIDE_FAR_MM, IR_FRONT_FAR_MM
};
static volatile float ir_med_mm_cache[2] = { IR_SIDE_FAR_MM, IR_SIDE_FAR_MM };
void IR_Tick(void)
{
    for (uint32_t c = 0U; c < ADC_IR_CHANNELS; c++) {
        uint32_t sum = 0U;
        uint16_t vmin = 0xFFFFU, vmax = 0U;
        for (uint32_t k = 0U; k < ADC_IR_OVS_N; k++) {
            const uint16_t v = adc_dma[k * ADC_IR_CHANNELS + c];   // DMA vẫn ghi trong lúc đọc: lệch tối đa 1 lượt, không sao
            sum += v;
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
        }
        const float m = (float)(sum - vmin - vmax) / (float)(ADC_IR_OVS_N - 2U);
        adc_value[c] = (uint16_t)(m + 0.5f);
        if (!ir_filt_ok) {                            // Lần đầu: khởi tạo bộ lọc
            ir_filt[c] = m;
        }
        ir_filt[c] += IR_FILT_K * (m - ir_filt[c]);
    }
    ir_filt_ok = 1;
    ir_mm_cache[0]     = IR_FrontMM(ir_front_fl, ir_front_mm, IR_FRONT_TAB_N, ir_filt[0]);
    ir_mm_cache[1]     = IR_SideMM(ir_side_l, ir_side_l_mm, IR_SIDE_L_N, (uint16_t)ir_filt[1]);
    ir_mm_cache[2]     = IR_SideMM(ir_side_r, ir_side_r_mm, IR_SIDE_R_N, (uint16_t)ir_filt[2]);
    ir_mm_cache[3]     = IR_FrontMM(ir_front_fr, ir_front_mm, IR_FRONT_TAB_N, ir_filt[3]);
    ir_med_mm_cache[0] = IR_SideMM(ir_side_l, ir_side_l_mm, IR_SIDE_L_N, adc_value[1]);
    ir_med_mm_cache[1] = IR_SideMM(ir_side_r, ir_side_r_mm, IR_SIDE_R_N, adc_value[2]);
}
float IR_FL_Filt(void) { return IR_FL_ToRef((uint16_t)ir_filt[0]); }
float IR_FR_Filt(void) { return ir_filt[3]; }
float IR_L_Filt(void)  { return IR_L_ToRef((uint16_t)ir_filt[1]); }
float IR_R_Filt(void)  { return ir_filt[2]; }
// Trung bình khối 2 ms (IR_Tick đã ghi cho chu kỳ này), không qua IIR. Kênh 1 = IRL, 2 = IRR. 13/12/2026: trước là
// trung vị 3 mẫu 2 ms gần nhất
uint16_t IR_L_MedRaw(void) { return adc_value[1]; }
uint16_t IR_R_MedRaw(void) { return adc_value[2]; }

// ===== ĐỔI ADC MẮT BÊN -> KHOẢNG CÁCH MÉP THÂN - TƯỜNG (mm) =====
// Nội suy ngược trong bảng đo (IR tăng dần). Gần hơn điểm gần nhất (10 mm): trả IR_SIDE_NEAR_MM. Xa hơn điểm xa nhất
// (trái 100 mm, phải 140 mm): kéo dài theo IR ~ 1/d^2 từ điểm đó, kẹp IR_SIDE_FAR_MM (chỉ để biết "xa / không có tường")
static float IR_SideMM(const uint16_t *ir, const uint16_t *mm, uint32_t n, uint16_t raw)
{
    uint32_t i = 1U;
    if (raw <= ir[0]) {
        const float d = (float)mm[0] * sqrtf((float)ir[0] / (float)((raw > 0U) ? raw : 1U));
        return (d < IR_SIDE_FAR_MM) ? d : IR_SIDE_FAR_MM;
    }
    if (raw >= ir[n - 1U]) {
        return IR_SIDE_NEAR_MM;
    }
    while (raw > ir[i]) {
        i++;
    }
    return (float)mm[i - 1U] - ((float)mm[i - 1U] - (float)mm[i]) * (float)(raw - ir[i - 1U]) / (float)(ir[i] - ir[i - 1U]);
}
// Ngược lại: IR của 1 mắt khi mép thân cách tường d mm (cho IR_L_ToRef). Xa hơn bảng: IR ~ 1/d^2; gần hơn: điểm gần nhất
static uint16_t IR_SideIRAt(const uint16_t *ir, const uint16_t *mm, uint32_t n, float d)
{
    uint32_t i = 1U;
    if (d >= (float)mm[0]) {
        return (uint16_t)((float)ir[0] * ((float)mm[0] / d) * ((float)mm[0] / d));
    }
    if (d <= (float)mm[n - 1U]) {
        return ir[n - 1U];
    }
    while (d < (float)mm[i]) {
        i++;
    }
    return (uint16_t)((float)ir[i - 1U] + ((float)ir[i] - (float)ir[i - 1U]) * ((float)mm[i - 1U] - d) /
                      ((float)mm[i - 1U] - (float)mm[i]));
}
float IR_L_RawToMM(uint16_t raw) { return IR_SideMM(ir_side_l, ir_side_l_mm, IR_SIDE_L_N, raw); }
float IR_R_RawToMM(uint16_t raw) { return IR_SideMM(ir_side_r, ir_side_r_mm, IR_SIDE_R_N, raw); }
float IR_L_MM(void)              { return ir_mm_cache[1]; }
float IR_R_MM(void)              { return ir_mm_cache[2]; }
float IR_L_MedMM(void)           { return ir_med_mm_cache[0]; }
float IR_R_MedMM(void)           { return ir_med_mm_cache[1]; }
// Mắt trước -> mm mũi xe - tường (bảng ir_front_fl / ir_front_fr / ir_front_mm đầu file, 03/12/2026). Nội suy tuyến tính
static float IR_FrontMM(const uint16_t *ir, const uint16_t *mm, uint32_t n, float v)
{
    uint32_t i;
    if (v <= (float)ir[0]) {
        const float d = (float)mm[0] * powf((float)ir[0] / fmaxf(v, 1.0f), 1.0f / 1.38f);
        return fminf(d, IR_FRONT_FAR_MM);
    }
    if (v >= (float)ir[n - 1U]) return IR_FRONT_NEAR_MM;
    for (i = 1U; i < n; i++) {
        if (v <= (float)ir[i]) {
            const float f = (v - (float)ir[i - 1U]) / (float)(ir[i] - ir[i - 1U]);
            return (float)mm[i - 1U] + f * ((float)mm[i] - (float)mm[i - 1U]);
        }
    }
    return IR_FRONT_NEAR_MM;
}
static uint16_t IR_FrontIRAt(const uint16_t *ir, const uint16_t *mm, uint32_t n, float d)
{
    uint32_t i = 1U;
    if (d >= (float)mm[0]) {
        return (uint16_t)((float)ir[0] * powf((float)mm[0] / d, 1.38f));
    }
    if (d <= (float)mm[n - 1U]) {
        return ir[n - 1U];
    }
    while (d < (float)mm[i]) {
        i++;
    }
    return (uint16_t)((float)ir[i - 1U] + ((float)ir[i] - (float)ir[i - 1U]) * ((float)mm[i - 1U] - d) /
                      ((float)mm[i - 1U] - (float)mm[i]));
}
float IR_FL_RawToMM(uint16_t raw) { return IR_FrontMM(ir_front_fl, ir_front_mm, IR_FRONT_TAB_N, (float)raw); }
float IR_FR_RawToMM(uint16_t raw) { return IR_FrontMM(ir_front_fr, ir_front_mm, IR_FRONT_TAB_N, (float)raw); }
float IR_FL_MM(void)              { return ir_mm_cache[0]; }
float IR_FR_MM(void)              { return ir_mm_cache[3]; }
float IR_F_RawToMM(float v)       { return IR_FrontMM(ir_front_fr, ir_front_mm, IR_FRONT_TAB_N, v); }
float IR_F_MM(void)               { return fminf(ir_mm_cache[0], ir_mm_cache[3]); }

// ===== DEBUG =====
//Hàm test LED
void print_LED(){
	      // Sử dụng hàm CDC_Print của bạn để tránh mất gói tin khi USB Busy
	      // FLq: IRFL đã quy đổi về thang IRFR (cùng khoảng cách thì FLq ~ IRFR), "BH" = IRFL bão hòa
	      // Lq : IRL đã quy đổi về thang IRR (cùng khoảng cách thì Lq ~ IRR)
	      // r  : lệch 2 mắt trước (FL - FR) / (FL + FR) đã lọc - đặt xe vuông góc THẬT với tường ở ~WALL_TARGET_MM,
	      //      giá trị này chính là WALL_R_OFFSET (pid.h)
	      // dL / dR: khoảng cách mép thân trái / phải - tường (mm, theo bảng mắt bên; > 100 = ngoài bảng, xa)
	      // dF: khoảng cách MŨI XE - tường trước (mm, mắt gần tường hơn theo bảng IRFL / IRFR; > 140 = ngoài bảng, xa)
	      uint16_t fl = adc_value[0], l = adc_value[1], r = adc_value[2], fr = adc_value[3];
	      float ffl = IR_FL_Filt(), ffr = IR_FR_Filt();
	      sprintf(msg, "IRFL:%u | IRL:%u | IRR:%u | IRFR:%u | FLq:%u%s | Lq:%u | r:%+.3f | dL:%.0f dR:%.0f | dF:%.0f\r\n",
	              fl, l, r, fr, IR_FL_ToRef(fl), (fl >= IR_FL_SAT) ? " BH" : "", IR_L_ToRef(l),
	              (ffl + ffr > 1.0f) ? (ffl - ffr) / (ffl + ffr) : 0.0f, IR_L_RawToMM(l), IR_R_RawToMM(r),
	              fminf(IR_FL_RawToMM(fl), IR_FR_RawToMM(fr)));
	        UART_Print(msg);
		  HAL_Delay(20);
}
