/**
  ******************************************************************************
  * @file    solving_maze.h
  * @brief   Giải mê cung Micromouse bằng flood fill, xe chạy LIÊN TỤC:
  *          gộp các ô thẳng liên tiếp thành 1 đoạn đi thẳng, chỉ hãm và dừng ở tâm ô cần rẽ trái / rẽ phải /
  *          quay đầu (hoặc ô đích). Trong lúc chạy vẫn đọc IR để vạch tường từng ô mà không làm xe dừng.
  *
  * Chia 2 lớp (trong solving_maze.c):
  *   - Lớp thuật toán: bản đồ tường, flood fill, chọn hướng, gộp ô thẳng. Không gọi phần cứng.
  *   - Lớp phần cứng (HW_*): đọc IR + gửi lệnh cho HSM (robot_hsm.c): điền g_robot.goal rồi bật CMD_REQ_*.
  *
  * KHÔNG CÒN MÁY TRẠNG THÁI RIÊNG (30/11/2026, HSM): trạng thái xe duy nhất là g_robot.state. Luồng chính của HSM
  * (Robot_MainExecute, robot_hsm.c) gọi:
  *     bắt đầu lượt: Maze_Init() (MODE 3) / Maze_ImportMap() + Maze_StartContinue() (MODE 1) / Maze_StartSpeedRun() (MODE 2)
  *     ST_RUN_DECIDE (vào):        Maze_OnEnterDecide(g_robot.last_motion_result) - chốt kết quả lệnh trước (ô + hướng mới,
  *                                 tường trước nếu IR chặn), flood fill, gửi lệnh tiếp (CMD_REQ_STRAIGHT / PIVOT / ALIGN_FRONT
  *                                 / ALIGN_BACK / CHECKPOINT / GOAL_BEEP / FINISH; không còn đường: ERR_NO_PATH)
  *     ST_STRAIGHT_* / ST_CURVE_*: Maze_SenseWalls_OnStraight() mỗi vòng lặp - đọc tường ở điểm đọc, kéo dài / rút ngắn
  *                                 đoạn đang chạy, nối cua cong (CMD_REQ_CURVE)
  *     ST_PAUSE_SAVE (vào):        Maze_OnPauseRecordPose(trạng thái bị ngắt) - chốt ô theo quãng đã đi
  *     ST_PAUSE_RESUMING (vào):    Maze_OnResume()
  *     ST_RUN_GOAL_BEEP xong:      Maze_StartReturn() (quay 180 rồi đường ngắn nhất về (0,0))
  * Gốc hướng: bộ phân xử đặt (Motion_SetOriginISR) lúc bắt đầu lượt / chạy tiếp, sau khi zero gyro.
  ******************************************************************************
  */
#ifndef SOLVING_MAZE_H
#define SOLVING_MAZE_H

#include <stdint.h>
#include <stdbool.h>
#include "robot_hsm.h"      /* RobotState_t */

/* ===== MÊ CUNG ===== */
#define MAZE_SIZE                 16U        /* Số ô mỗi cạnh */
#define MAZE_CELLS                (MAZE_SIZE * MAZE_SIZE)
#define MAZE_CELL_MM              180.0f     /* Khoảng cách tâm 2 ô kề nhau */
#define MAZE_GOAL_LO              7U         /* Đích = 4 ô tâm: x, y trong [MAZE_GOAL_LO, MAZE_GOAL_HI] */
#define MAZE_GOAL_HI              8U
#define MAZE_START_EAST_WALL      1          /* 1: luật thi - ô xuất phát (0,0) có tường phía Đông (3 phía kín) */

/* ===== TỐC ĐỘ / VÒNG KHÁM PHÁ ===== */
#ifndef MAZE_SEARCH_SPEED_MMS
#define MAZE_SEARCH_SPEED_MMS     800.0f     /* Tốc độ khi khám phá (07/12/2026: nâng lên 0.8 m/s; ô đã biết thẳng >= 2 ô chạy 800,
                                                ô có thể phải rẽ / vào & thoát cua khóa cứng ở 400 mm/s theo MPROF_SEARCH) */
#endif
#ifndef MAZE_RUN_SPEED_MMS
#define MAZE_RUN_SPEED_MMS        2000.0f    /* Tốc độ chạy nhanh tới đích (người dùng 01/12/2026: 2 m/s; trước 1000). Hồ sơ
                                                MPROF_RUN: hãm 3500 mm/s^2, vào cua 518 mm/s -> ô rẽ theo kế hoạch có điểm
                                                hãm từ ~3 ô trước (2000 -> 518: 533 mm). Đường đã biết hết nên không có rẽ
                                                bất ngờ; chỉ đạt 2000 trên đoạn thẳng >= ~6 ô */
#endif
#ifndef MAZE_MAX_ROUNDS
#define MAZE_MAX_ROUNDS           3U         /* Số vòng khám phá tối đa (đi tâm + về) trước khi chạy nhanh */
#endif
#ifndef MAZE_RETURN_SPEED_MMS
#define MAZE_RETURN_SPEED_MMS     MAZE_SEARCH_SPEED_MMS   /* Tốc độ quay về ô xuất phát sau khi chạy nhanh: bằng tốc độ
                                                dò map (0.4 m/s từ 01/12/2026), hồ sơ MPROF_SEARCH */
#endif
#ifndef MAZE_STOP_SHORT_MM
#define MAZE_STOP_SHORT_MM        10.0f      /* Đoạn thẳng DỪNG ở ô có tường trước đã biết (ngõ cụt / quay đầu / không kịp cua):
                                                dừng sớm chừng này trước tâm ô. Quay tại chỗ quét 80.6 mm, vách cách tâm
                                                84 -> chỉ hở ~3 mm; dừng lố vài mm là chạm (mô phỏng 01/12/2026 sau khi tắt căn
                                                tường trước). Phía sau luôn trống (xe vừa đi qua). Sau quay đầu, lùi chạm
                                                tường sau đưa xe về đúng tâm ô; sau quay 90 lệch 10 mm về phía trống, cân
                                                giữa ô theo tường bên sửa dần. Ô làm tròn theo quãng đã đi nên không đổi */
#endif
#ifndef MAZE_UTURN_PICK_SIDE
#define MAZE_UTURN_PICK_SIDE      1          /* 1: quay đầu về phía mép thân - vách RỘNG hơn (mắt bên, mm). Quay trái thì góc mũi
                                                xe chỉ quét vách trước + trái, quay phải chỉ quét trước + phải -> lệch ngang
                                                thành chỗ hở thêm thay vì bớt (xe giữa ô chỉ hở ~3.4 mm). 0: luôn quay trái */
#endif
#ifndef MAZE_TURN_TIMEOUT_MS
#define MAZE_TURN_TIMEOUT_MS      4000U      /* Mỗi lần quay tại chỗ / cua cong tối đa (kẹt bánh -> lỗi) */
#endif
/* RẼ 90 ĐỘ = CUA CONG NỐI TIẾP, XE KHÔNG DỪNG (Move_Straight_ChainTurn, pid.c): quyết định rẽ ở điểm đọc của ô góc
 * (MAZE_SENSE_BEFORE_MM trước tâm ô, ngay trước đầu cung ~82mm). Vì vậy tới điểm đọc của ô CÓ THỂ phải rẽ (ô còn cạnh
 * chưa biết khi khám phá, hoặc ô kế hoạch rẽ) xe phải đã ở tốc độ VÀO cua (Smooth_Turn_Speed = vận tốc đầu cung, ~334
 * mm/s; trong cung xe tự hãm về ~243 ở giữa cung rồi tăng lại): khám phá vùng chưa biết chạy đều ở tốc độ vào cua, chỉ
 * nhanh hơn (tới MAZE_*_SPEED_MMS) trên các ô đã biết đi thẳng.
 * Chỉ dừng hẳn khi: quay đầu (ngõ cụt), tới đích, cua bị chặn / không kịp cua, tạm dừng */
#ifndef MAZE_FAST_MIN_CELLS
#define MAZE_FAST_MIN_CELLS       2U         /* Chỉ tăng tốc quá tốc độ vào cua khi ô có thể phải rẽ kế tiếp còn cách
                                                >= chừng này ô (gần hơn: giữ đều tốc độ vào cua, không tăng rồi hãm lại
                                                -> không khựng) */
#endif
#ifndef MAZE_STRAIGHT_TIMEOUT_MS
#define MAZE_STRAIGHT_TIMEOUT_MS  3000U      /* Mỗi đoạn thẳng tối đa: chừng này + 2 lần thời gian chạy ở tốc độ tối đa */
#endif

/* ===== ĐỌC TƯỜNG BẰNG IR (giá trị IR_*_Filt, thang đã quy đổi; IR lớn = gần tường) =====
 * Đọc tường của ô k khi TRỤC BÁNH còn cách tâm ô k đúng MAZE_SENSE_BEFORE_MM (105 mm, đo thực nghiệm từ 3 log 400/800/2000 mm/s:
 * vùng phẳng vách bên nằm ở 149..29 mm trước tâm ô, mắt trước đạt ~550-650 > 400 khi có tường trước):
 *   - Với cung tối ưu L = 130 mm (D = 76.0 mm) và bắt mềm -6 mm, cửa sổ nối cua rộng 105 - 76 + 6 = 35.0 mm (thay vì 7.7 mm cũ)
 *   - Biết ô k phải dừng (ngõ cụt / đích) thì còn 105 mm để hãm (dư chỗ tới ~790 mm/s với MP_SEARCH_DECEL 3000) */
#ifndef MAZE_SENSE_BEFORE_MM
#define MAZE_SENSE_BEFORE_MM      105.0f     /* 105.0 mm trước tâm ô (mở rộng cửa sổ nối cua từ 7.7 mm lên 35.0 mm) */
#endif
#ifndef MAZE_SIDE_WALL_MM
#define MAZE_SIDE_WALL_MM         WALL_SIDE_PRESENT_MM   /* Mép thân - vách bên (mm, IR_L_MM / IR_R_MM) <= mức này = có
                                                            vách, xa hơn = không (80, pid.h - chung với cân giữa ô) */
#endif
/* 2 ngưỡng tường trước theo bảng IRFR - mũi xe của người dùng (01/12/2026, xem pid.h WALL_STOP_IR; sai số 5-10 %):
 *   ĐANG CHẠY, điểm đọc ô k (trục 91.5 mm trước tâm ô): tường trước ô k cách mũi 105.5 mm -> IR ~670 (-10 %: ~600);
 *   không có -> tường gần nhất là của ô k+1, 285.5 mm -> ~165 (+10 %: ~180). Ngưỡng 400 (~15 cm): dư 1.5 / 2.2 lần
 *   ĐỨNG ở ô (lệch tâm tới 40 mm): có tường mũi 14-54 mm -> IR >= ~1500; không có -> mũi >= 194 mm, IR <= ~310.
 *   Ngưỡng 700 (~10 cm): dư ~2 lần mỗi phía. (Người dùng đặt 500 / 600 trước khi có bảng; LED cũ 120 / 400) */
#ifndef MAZE_FRONT_FAR_IR
#define MAZE_FRONT_FAR_IR         400.0f     /* TB 2 mắt trước ở điểm đọc: trên mức này = ô k có tường trước */
#endif
#ifndef MAZE_FRONT_NEAR_IR
#define MAZE_FRONT_NEAR_IR        700.0f     /* TB 2 mắt trước lúc đứng ở tâm ô: trên mức này = có tường trước */
#endif
/* GỠ LỖI Ở MODE 1 (01/12/2026, người dùng: "khi lỗi ... xóa dữ liệu 5 ô đã ghi gần nhất, quên tường 5 ô đó, dò tiếp").
 * Lỗi lệch hướng > 30 độ / quá giờ chuyển động / không còn đường trong MODE 1 không về ERROR nữa: xe phanh, chốt ô theo
 * quãng đã đi (như tạm dừng), xóa mọi tường đã ghi của MAZE_RECOVER_CELLS ô ghi gần nhất (trừ biên ngoài và tường Đông ô
 * xuất phát), quay lại đúng hướng lưới nếu lệch, rồi quyết định lại. Tối đa MAZE_RECOVER_MAX lần mỗi lượt, quá thì báo lỗi
 * như cũ. MODE 2 / 3 không đổi */
/* CUNG RỘNG KHI CHẠY NHANH (01/12/2026, pid.h CURVE_WIDE_LEN_MM): 1 = rẽ bằng cung rộng (vào ~710 mm/s) ở ô góc là ô thứ
 * >= 2 của đoạn thẳng và sau góc còn >= 2 ô thẳng; còn lại cung thường. Chỉ MAZE_PHASE_SPEED_RUN */
#ifndef MAZE_WIDE_TURN
#define MAZE_WIDE_TURN            1
#endif
/* CHẠY CHÉO 45 ĐỘ & HÀNG ĐỢI 7 CUNG CUA C^2 Ở MODE 2 (09/12/2026):
 *   MAZE_DIAG_SPEEDRUN = 1 : biên dịch đường chạy nhanh tới đích thành hàng đợi run_queue[] nối trực tiếp trong ngắt TIM9
 *   MAZE_EDGE_DIJKSTRA = 1 : tìm đường tối ưu thời gian trên đồ thị cạnh (Edge-Graph Dijkstra, tự chọn cầu thang chéo);
 *                        0 : dùng trình biên dịch trượt cửa sổ Path_CompileDiagonal trên đường 4 hướng để đối chiếu A/B */
#ifndef MAZE_DIAG_SPEEDRUN
#define MAZE_DIAG_SPEEDRUN        1
#endif
#ifndef MAZE_EDGE_DIJKSTRA
#define MAZE_EDGE_DIJKSTRA        1
#endif
#define RUN_QUEUE_MAX             128U

typedef enum
{
    RSEG_STRAIGHT = 0U,   /* Đoạn thẳng vuông góc (is_diag = 0) hoặc chéo 45 độ (is_diag = 1) */
    RSEG_ARC      = 1U    /* Pha cung cong thuần CV_ARC theo CurveType_t (pid.h) */
} RunSegKind_t;

typedef struct
{
    uint8_t kind;              /* RunSegKind_t */
    uint8_t curve_type;        /* CurveType_t (khi kind == RSEG_ARC) */
    int8_t  turn_dir;          /* +1: rẽ trái, -1: rẽ phải (quy ước góc nội bộ pid.c) */
    uint8_t is_diag;           /* 1: chạy thẳng chéo 45 độ, 0: chạy thẳng vuông góc */
    uint8_t stop_end;          /* 1: đoạn cuối vào tâm ô đích -> hãm về 0 qua ST_STRAIGHT_BRAKE */
    uint8_t cell_x;            /* Ô đại diện của phần tử (phục vụ chốt vị trí khi bị nhấc giữa chừng) */
    uint8_t cell_y;
    uint8_t heading_cardinal;  /* Hướng lưới gần nhất 0..3 */
    float   dist_mm;           /* RSEG_STRAIGHT: tổng quãng thẳng (đã cộng post_mm cung trước + pre_mm cung sau) */
    float   edge_off_mm;       /* RSEG_STRAIGHT chéo: khoảng cách từ đầu đoạn tới trung điểm cạnh đầu tiên (= post_mm) */
    float   v_max_mms;         /* RSEG_STRAIGHT: trần vận tốc; RSEG_ARC: vận tốc tâm hằng trong cung */
    float   v_end_mms;         /* RSEG_STRAIGHT: vận tốc đích ở cuối đoạn (từ Backward Speed Pass) */
} RunSeg_t;
#ifndef MAZE_WEIGHTED_PATH
#define MAZE_WEIGHTED_PATH        1
#endif
#ifndef MAZE_W_TURN_NORM
#define MAZE_W_TURN_NORM          26U
#endif
#ifndef MAZE_W_TURN_WIDE
#define MAZE_W_TURN_WIDE          16U
#endif
#ifndef MAZE_W_UTURN
#define MAZE_W_UTURN              80U
#endif
#ifndef MAZE_RECOVER_MAX
#define MAZE_RECOVER_MAX          3U
#endif
#ifndef MAZE_RECOVER_CELLS
#define MAZE_RECOVER_CELLS        5U         /* Số ô ghi gần nhất bị xóa (ô ghi = ô vừa đọc tường lúc chạy / đứng) */
#endif
#ifndef MAZE_RECOVER_TURN_MIN_DEG
#define MAZE_RECOVER_TURN_MIN_DEG 5.0f       /* Sau lỗi lệch hướng hơn mức này so với hướng lưới thì quay tại chỗ lại trước */
#endif
/* LÙI ÉP TƯỜNG SAU ĐỊNH KỲ (01/12/2026, người dùng: "khi cua 3 lần thì tự áp tường căn lại một lần nếu có tường ở ô tiếp
 * theo"). Đếm mọi lần rẽ 90 độ (cua cong nối + quay 90 tại chỗ; quay đầu không tính). Đủ MAZE_ALIGN_EVERY_TURNS lần: ô kế
 * tiếp trên đường có tường trước đã biết -> dừng ở tâm ô đó (không cua), quay đầu, lùi ép đuôi vào tường (Back_Align: sửa
 * hướng gyro + vị trí dọc trong ô), rồi quyết định tiếp. Ô không có tường trước: đi tiếp, chờ ô có tường. Mọi lần lùi ép
 * (kể cả ở ngõ cụt) đếm lại từ 0. 0 = tắt */
#ifndef MAZE_ALIGN_EVERY_TURNS
#define MAZE_ALIGN_EVERY_TURNS    15U        /* 07/12/2026: đổi từ 3 -> 15 lần rẽ 90 độ liên tiếp chưa áp tường mới áp tường 1 lần */
#endif
#ifndef MAZE_ALIGN_TURNS_IN_SPEED_RUN
#define MAZE_ALIGN_TURNS_IN_SPEED_RUN 0     /* 0: không dừng căn khi chạy nhanh tới đích (MODE 2, 2 m/s); về nhà vẫn căn */
#endif
#ifndef MAZE_ALIGN_ON_FRONT_WALL
#define MAZE_ALIGN_ON_FRONT_WALL  0          /* 1: khi xe vào ngõ cụt (U-turn) có tường trước thì Wall_Align (sửa hướng gyro + khoảng
                                                cách tới tường); đặt WALL_TARGET_IR = IR ở tâm ô. 0 (người dùng 01/12/2026:
                                                TẮT căn tường trước; ngưỡng IR tường trước của LED mới chưa đo). Lùi chạm
                                                tường sau (MAZE_BACK_ALIGN_ON_UTURN) vẫn sửa hướng + tâm ô sau quay đầu */
#endif
#ifndef MAZE_BACK_ALIGN_ON_UTURN
#define MAZE_BACK_ALIGN_ON_UTURN  1          /* 1: quay đầu xong ở ngõ cụt (tường sau đã biết) thì lùi chạm tường sau (Back_Align,
                                                pid.h): vuông góc cơ học, đặt lại hướng gyro + offset, về đúng tâm ô. Bật
                                                30/11/2026 (đã chạy trên xe trong Curve_Test / Gyro_Wall_Test).
                                                BACK_AXLE_TO_TAIL_MM vẫn CHƯA ĐO: sai bao nhiêu thì tâm ô lệch bấy nhiêu */
#endif
#ifndef MAZE_ALIGN_MIN_INTERVAL_MS
#define MAZE_ALIGN_MIN_INTERVAL_MS 0U        /* Căn tường cách nhau ít nhất chừng này (mỗi lần căn ~1-1.5s gồm 0.5s đo
                                                lại gyro). 0 = lần nào có tường trước cũng căn (hướng chuẩn nhất) */
#endif

/* ===== BÁO CÁO (CHỈ để in / maze_viewer.py: #STATE). KHÔNG phải máy trạng thái - xem robot_hsm.h ===== */
typedef enum
{
    MAZE_STATE_IDLE = 0,       /* Chưa Maze_Init */
    MAZE_STATE_DECIDE_PATH,    /* Đứng ở tâm ô: đọc tường trước, flood fill, chọn hướng / số ô đi thẳng */
    MAZE_STATE_MOVE_STRAIGHT,  /* Đang chạy thẳng nhiều ô (không chặn), đọc tường + kéo dài / rút ngắn đoạn */
    MAZE_STATE_TURN_LEFT,      /* Quay trái 90 độ tại tâm ô */
    MAZE_STATE_TURN_RIGHT,     /* Quay phải 90 độ tại tâm ô */
    MAZE_STATE_U_TURN,         /* Quay đầu 180 độ tại tâm ô */
    MAZE_STATE_FINISHED,       /* Xong lượt (khám phá xong / tới đích / về tới xuất phát) */
    MAZE_STATE_ERROR,          /* Không có đường / chuyển động hỏng (lệch hướng, kẹt, quá giờ) */
    MAZE_STATE_PAUSED,         /* Bị nhấc xe: dừng, giữ bản đồ + ô hiện tại, chờ Maze_Resume() */
    MAZE_STATE_ALIGN,          /* Căn tường trước (không chặn) trước khi rẽ */
    MAZE_STATE_CHECKPOINT,     /* Đang dò map, vừa chạm đích: xe đứng yên chờ lưu Flash, Maze_CheckpointDone() để đi tiếp */
    MAZE_STATE_BACK_ALIGN      /* Vừa quay đầu ở ngõ cụt: lùi chạm tường sau (Back_Align) rồi về tâm ô (MAZE_BACK_ALIGN_ON_UTURN) */
} MazeState;

typedef enum
{
    MAZE_PHASE_SEARCH_GOAL = 0,  /* Khám phá: xuất phát -> tâm (tường chưa biết coi như mở) */
    MAZE_PHASE_SEARCH_START,     /* Khám phá: tâm -> xuất phát */
    MAZE_PHASE_SPEED_RUN,        /* Chạy nhanh: xuất phát -> tâm, chỉ đi qua tường đã biết */
    MAZE_PHASE_DONE,
    MAZE_PHASE_RETURN            /* Quay về: đích -> xuất phát theo đường ngắn nhất đã biết */
} MazePhase;

/* Thống kê (xem / in sau khi chạy) */
typedef struct
{
    uint16_t straights;        /* Số đoạn đi thẳng đã chạy */
    uint16_t cells;            /* Tổng số ô đã đi */
    uint16_t turns90;          /* Số lần rẽ 90 độ */
    uint16_t uturns;           /* Số lần quay đầu */
    uint16_t extends;          /* Số lần kéo dài đoạn đang chạy */
    uint16_t shortens;         /* Số lần rút ngắn đoạn đang chạy (thấy tường mới) */
    uint16_t wall_stops;       /* Số lần IR trước dừng xe sớm (tường không thấy kịp từ xa) */
    uint16_t run_cells;        /* Số ô của lượt chạy nhanh */
    uint8_t  rounds;           /* Số vòng khám phá đã chạy */
} MazeStats;

/* ===== API ===== */
void      Maze_Init(void);             /* Dò map mới (MODE 3): xóa bản đồ, xe ở (0,0) hướng Bắc, khám phá */
void      Maze_StartContinue(uint8_t x, uint8_t y, uint8_t h);  /* Dò tiếp (MODE 1): GIỮ bản đồ, xe ở ô (x,y) hướng h */
bool      Maze_IsExplored(void);       /* Đường ngắn nhất đã chắc chắn (chỉ qua cạnh đã biết = lạc quan): hết cần dò */
void      Maze_ExportMap(uint8_t out[MAZE_CELLS]);       /* Chép bản đồ RAM ra (byte ô x*MAZE_SIZE+y) */
bool      Maze_ImportMap(const uint8_t in[MAZE_CELLS]);  /* Nạp bản đồ vào RAM. false: dữ liệu sai (giữ bản đồ cũ) */
bool      Maze_HasPath(void);          /* Đã có đường ngắn nhất xuất phát -> đích CHỈ qua cạnh đã biết */
bool      Maze_StartSpeedRun(void);    /* MODE 2: xe ở (0,0) hướng Bắc, chạy nhanh tới đích. false: chưa có đường */
void      Maze_StartReturn(void);      /* Đang ở đích: quay 180 rồi chạy đường ngắn nhất về (0,0) */
void      Maze_GetPose(uint8_t *x, uint8_t *y, uint8_t *h);   /* Ô + hướng hiện tại (0 Bắc 1 Đông 2 Nam 3 Tây) */
/* Điều phối từ HSM (luồng chính, xem đầu file) */
void      Maze_OnEnterDecide(uint8_t last_motion_result);     /* MRES_* (robot_hsm.h) */
void      Maze_SenseWalls_OnStraight(void);
void      Maze_OnPauseRecordPose(RobotState_t interrupted);   /* g_robot.prev_state lúc vào ST_PAUSE_SAVE */
void      Maze_OnResume(void);
MazeState Maze_GetState(void);         /* Chỉ để báo cáo */
MazePhase Maze_GetPhase(void);
const MazeStats *Maze_GetStats(void);
void      Maze_PrintMap(void);         /* In bản đồ + vị trí qua UART (chặn ~2s ở 9600 baud): chỉ gọi khi xe đứng */
/* Gửi bản đồ dạng máy đọc cho maze/maze_viewer.py qua UART (chặn ~1s ở 9600 baud): chỉ gọi khi xe đứng yên.
 *   #MAZE_BEGIN <size>
 *   #STATE <MazeState> <MazePhase> <rounds>
 *   #ROBOT <x> <y> <hướng 0 Bắc 1 Đông 2 Nam 3 Tây>
 *   #STATS <straights> <cells> <turns90> <uturns> <extends> <shortens> <wall_stops> <run_cells>
 *   #ROW <y> <size byte hex, x = 0..size-1>   (y từ size-1 xuống 0; byte: bit 0..3 tường N E S W,
 *                                              bit 4..7 cạnh N E S W đã biết)
 *   #MAZE_END <tổng các byte ô, mod 65536>    (kiểm tra mất ký tự qua Bluetooth) */
void      Maze_SendMap(void);
uint16_t  Maze_GetRunQueueLen(void);
const RunSeg_t *Maze_GetRunSeg(uint16_t idx);

#endif /* SOLVING_MAZE_H */
