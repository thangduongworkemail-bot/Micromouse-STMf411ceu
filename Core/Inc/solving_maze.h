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
#define MAZE_GOAL_LO              7U         /* Đích khi thi = 4 ô tâm: x, y trong [MAZE_GOAL_LO, MAZE_GOAL_HI] */
#define MAZE_GOAL_HI              8U
#define MAZE_START_EAST_WALL      1          /* 1: luật thi - ô xuất phát (0,0) có tường phía Đông (3 phía kín) */
#ifndef MAZE_START_AT_BACK_WALL
#define MAZE_START_AT_BACK_WALL   1          /* 1: đặt xe xuất phát ở (0,0) hướng Bắc với ĐUÔI ÁP SÁT TƯỜNG SAU
                                                (-BACK_FWD_MM = -54 mm) cho cả MODE 1/2/3 -> 2 mắt bên nhìn đúng giữa
                                                lòng vách (0,0) (+37.5 mm, không lọt cột góc / ô (0,1)), khóa góc 0 độ
                                                & vị trí dọc chính xác, LED CAL MODE 3 chuẩn và thêm 54 mm đà đề-pa */
#endif

/* 11/12/2026 (người dùng): CHẠY THỬ MODE 1/2/3 THẬT TRONG MÊ CUNG NHỎ 5 x 4 Ô (sàn nhà), đích = 1 ô đánh dấu X.
 * Bản đồ vẫn 16 x 16: mê cung nhỏ nằm ở góc (0,0), vách bao của nó xe tự dò ra (ngoài vách là ô không tới được).
 * Đặt xe: ô góc DƯỚI-PHẢI (nhìn như ảnh chụp), mũi chỉ sang TRÁI = (0,0) hướng Bắc của bộ giải; ô này kín 3 phía
 * (sau, trái, phải) như luật thi -> MAZE_START_EAST_WALL giữ 1. Trục bộ giải: Bắc (y+) = sang trái ảnh, Đông (x+) = lên trên ảnh
 * -> ô X (cột 3, hàng 2 tính từ góc dưới-trái ảnh) = (x 2, y 1). Viewer Python vẫn tô đích 4 ô tâm (chỉ hiển thị).
 * Bản đồ mê cung nhỏ ghi đè bản đồ trong Flash (sector 7) như MODE 3 bình thường.
 * !!! ĐẶT MAZE_SMALL_TEST = 0 KHI THI (đích 4 ô tâm) !!! */
#ifndef MAZE_SMALL_TEST
#define MAZE_SMALL_TEST           0
#endif
#if (MAZE_SMALL_TEST != 0)
#ifndef MAZE_GOAL_X_LO
#define MAZE_GOAL_X_LO            2U         /* Ô X: x = 2 (hàng 2 trong ảnh) */
#endif
#ifndef MAZE_GOAL_X_HI
#define MAZE_GOAL_X_HI            2U
#endif
#ifndef MAZE_GOAL_Y_LO
#define MAZE_GOAL_Y_LO            1U         /* Ô X: y = 1 (cột thứ 2 tính từ phải trong ảnh) */
#endif
#ifndef MAZE_GOAL_Y_HI
#define MAZE_GOAL_Y_HI            1U
#endif
#else
#define MAZE_GOAL_X_LO            MAZE_GOAL_LO
#define MAZE_GOAL_X_HI            MAZE_GOAL_HI
#define MAZE_GOAL_Y_LO            MAZE_GOAL_LO
#define MAZE_GOAL_Y_HI            MAZE_GOAL_HI
#endif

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
#ifndef MAZE_GOAL_DEEP_RUN
#define MAZE_GOAL_DEEP_RUN        1          /* 16/12/2026 (MODE 2 SPEED_RUN): lao xuyên sâu vào ô đích phía trong của vùng đích
                                                2x2 (+180 mm quãng hãm ngay trong lòng ô đích) thay vì giảm tốc sớm trước cửa đích;
                                                giữ tốc độ qua cửa đích gần gấp đôi (740 -> 1370-1500 mm/s), cập nhật đúng tâm ô
                                                đích sâu nhất cho lượt quay về Maze_StartReturn() và lùi ép tường hậu Back_Align */
#endif
#ifndef MAZE_GOAL_OPEN_EXTRA_MM
#define MAZE_GOAL_OPEN_EXTRA_MM   0.0f       /* Quãng chạy lố thêm (mm) khi ô đích cuối KHÔNG có tường hậu (mặc định 0 để giữ tâm ô) */
#endif
#ifndef MAZE_EXPLORE_NO_STOP_TURN
#define MAZE_EXPLORE_NO_STOP_TURN 1          /* 12/12/2026 (người dùng: tắt quay 90 độ tại chỗ khi dò map, "không bao giờ dừng
                                                để rẽ"): dò map (MODE 1/3) chạm ô đích KHÔNG dừng - đổi giai đoạn ngay lúc đọc
                                                ô đích rồi tính tiếp (đi thẳng / nối cua / dừng quay đầu); ô đích là điểm
                                                hãm về tốc độ vào cua. Lưu Flash (checkpoint) hoãn tới lần dừng kế tiếp. Quay
                                                90 độ tại chỗ chỉ còn dự phòng khi dừng ngoài kế hoạch (tường trước bất ngờ,
                                                cua bị chặn...), mỗi lần in "QUAY 90 DU PHONG". 0: dừng ở đích như cũ */
#endif
#ifndef MAZE_UTURN_PICK_SIDE
#define MAZE_UTURN_PICK_SIDE      1          /* 1: quay đầu về phía mép thân - vách RỘNG hơn (mắt bên, mm). Quay trái thì góc mũi
                                                xe chỉ quét vách trước + trái, quay phải chỉ quét trước + phải -> lệch ngang
                                                thành chỗ hở thêm thay vì bớt (xe giữa ô chỉ hở ~3.4 mm). 0: luôn quay trái */
#endif
#ifndef MAZE_UTURN_LAT_MIN_MM
#define MAZE_UTURN_LAT_MIN_MM     1.0f       /* 12/12/2026: chọn chiều quay đầu theo lệch ngang ước lượng lúc chạy (pid.h
                                                Motion_GetLateralMM) khi |lệch| >= mức này; không có / nhỏ hơn thì so số đọc
                                                mắt bên như cũ. Sim chùm tia rộng: đứng ở ngõ cụt 2 mắt bên đều trúng tường
                                                trước (đọc 33 / 34 mm) -> chọn sai phía 5/7 lần, kẹt khi quay */
#endif
#ifndef MAZE_TURN_TIMEOUT_MS
#define MAZE_TURN_TIMEOUT_MS      4000U      /* Mỗi lần quay tại chỗ / cua cong tối đa (kẹt bánh -> lỗi) */
#endif
/* RẼ 90 ĐỘ = CUA CONG NỐI TIẾP, XE KHÔNG DỪNG (Move_Straight_ChainTurn, pid.c): quyết định rẽ ở điểm đọc của ô góc
 * (MAZE_SENSE_BEFORE_MM trước tâm ô, trước đầu cung ~82mm). Vì vậy tới điểm đọc của ô CÓ THỂ phải rẽ (ô còn cạnh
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
 * Đọc tường của ô k khi TRỤC BÁNH còn cách tâm ô k đúng MAZE_SENSE_BEFORE_MM (từ 12/12/2026: 130 mm, xem dưới; cũ 105 mm, đo thực nghiệm từ 3 log 400/800/2000 mm/s:
 * vùng phẳng vách bên nằm ở 149..29 mm trước tâm ô, mắt trước đạt ~550-650 > 400 khi có tường trước):
 *   - Với cung tối ưu L = 130 mm (D = 76.0 mm) và bắt mềm -6 mm, cửa sổ nối cua rộng 105 - 76 + 6 = 35.0 mm (thay vì 7.7 mm cũ)
 *   - Biết ô k phải dừng (ngõ cụt / đích) thì còn 105 mm để hãm (dư chỗ tới ~790 mm/s với MP_SEARCH_DECEL 3000) */
/* 12/12/2026 (người dùng 12/12/2026: "thay đổi thông số này thành 130 điều chỉnh các quỹ đạo hàm cua tương ứng"): 105 -> 130.
 *   - Tia mắt bên (91.5 mm trước trục) chạm vách ô k ở 38.5 mm trước tâm ô k (vẫn trong lòng vách ô k)
 *   - Cung L140 (D 81.8 mm): từ điểm đọc tới đầu cung còn 48.2 mm (trước 23.2), cửa sổ nối cua 48.2 + 6 = 54.2 mm
 *   - Cửa sổ chốt vách bên đóng ở đây (pid.h WALL_HOLD_WIN_END_MM / OPEN_HOLD_WIN_END_MM = 130): có tường 140 -> 130
 *   - Điểm hãm về tốc độ vào cua dời từ điểm đọc tới ĐẦU CUNG (solving_maze.c Straight_SetSlow): tới điểm đọc xe còn
 *     nhanh hơn tốc độ vào cua, sau khi quyết định rẽ hãm trong 48 mm (hồ sơ dò map: tới ~700 mm/s ở điểm đọc)
 *   - Ô phải dừng (ngõ cụt / đích) còn 130 mm để hãm */
/* 13/12/2026 (người dùng: "trong lúc xe đang đi dò map thì hay mắc phải lỗi dò cột thành tường", "lỗi xảy ra khi cua
 * sau", "dùng phương án tốt nhất để bỏ được lỗi"): 130 -> 115. Ở 130 cửa sổ có tường (pid.h WALL_HOLD_WIN_*) cho tia mắt
 * bên chỉ cách mặt cột phía sau (cột giữa ô k-1 / k, mặt ở 84 mm trước tâm ô k) 35-45 mm, mà chùm tia thật còn thấy cột
 * thêm ~20 mm (log Wall_Scan 12/12: tụt 50 % khi trục +24 mm, hình học +4.5) và sau cua vị trí dọc có thể sai 10-15 mm
 * -> ô k (ô 2 sau cua, ô 1 có vách) bị ghi vách ảo. Mô phỏng hsmsim chùm tia 18.5 độ (đuôi ~20 mm như xe thật): 62 vách
 * ảo / 13 mê cung. Ở 115 tia cách mặt cột 50-60 mm.
 *   - Cung L140 (D 81.8 mm): cửa sổ nối cua 115 - 81.8 + 6 = 39.2 mm (~67 ms ở ~584 mm/s tại điểm đọc, ngang bản
 *     105 / cung 130 trước 03/12: 35 mm, 67-73 ms). Tốc độ không đổi (điểm hãm ở đầu cung)
 *   - Tường trước ô k cách mũi 115 - 70 + 84 = 129 mm, không có -> ~309 mm: MAZE_FRONT_FAR_MM 200 vẫn ở giữa
 *   - Vẫn > 98.2 mm (điểm ra cung trước tâm ô kế): ô đầu sau cua nối / cua khẩn cấp vẫn đọc ngay lúc ra cung
 *   - Ô phải dừng còn 115 - MAZE_STOP_SHORT_MM = 105 mm để hãm (~584 mm/s ở điểm đọc ô chưa biết: cần ~64 mm) */
#ifndef MAZE_SENSE_BEFORE_MM
#define MAZE_SENSE_BEFORE_MM      115.0f     /* 115 mm trước tâm ô (105 -> 130 ngày 12/12/2026, 130 -> 115 ngày 13/12/2026) */
#endif
/* 12/12/2026 (người dùng 12/12/2026: "thay đổi thông số này thành 130 điều chỉnh các quỹ đạo hàm cua tương ứng", chọn "chỉ trường hợp A"): MODE 1 / 3 dò map KHÔNG từ chối nối cua vì xe quá nhanh: vẫn
 * nhận cua, đoạn tiếp cận hãm hết mức (MP->decel_mms2), không kịp thì vào cung nhanh hơn bảng (có thể trượt / lệch,
 * pid.c curve_force_fast_n đếm số lần). Lệnh tới quá trễ (đã qua đầu cung) vẫn từ chối -> dừng ở tâm ô góc, quay tại chỗ.
 * 0: như cũ (quá nhanh -> từ chối, dừng, "QUAY 90 DU PHONG") */
#ifndef MAZE_EXPLORE_FORCE_CURVE
#define MAZE_EXPLORE_FORCE_CURVE  1
#endif
/* Vách bên: mép thân - vách (mm, IR_L_MM / IR_R_MM) <= mức này = có vách. 12/12/2026: 80 -> 100 -> 80 mm
 * (SIDE_WALL_DETECT_MM); ngưỡng từng mắt đo ở MODE 3 (FCAL_*) đã bỏ cùng ngày -> lại dùng 1 ngưỡng chung */
#ifndef MAZE_SIDE_WALL_MM
#define MAZE_SIDE_WALL_MM         SIDE_WALL_DETECT_MM   /* 80 mm, pid.h - chung với PostEdge / cửa sổ vách ô k */
#endif
/* 12/12/2026 (người dùng: "đổi các mốc ir trước thành khoảng cách mm"): 2 ngưỡng dưới tính bằng mm mũi xe - tường của
 * IR TRUNG BÌNH 2 mắt trước (HW_FrontMM: (IRFL quy đổi + IRFR) / 2 -> mm theo bảng IRFR). Trung bình IR rồi mới đổi mm
 * (không trung bình mm): 1 mắt lọt khe thì mm của nó bị kẹp xa (IR_FRONT_FAR_MM 400) và kéo lệch trung bình mm.
 * Quy đổi: FAR IR 400 -> 150 mm; NEAR IR 1500 (người dùng đổi 700 -> 1500 cùng ngày) -> 51 mm. Lập luận cũ (theo IR):
 * 2 ngưỡng tường trước theo bảng IRFR - mũi xe của người dùng (01/12/2026, xem pid.h WALL_STOP_MM; sai số 5-10 %):
 *   ĐANG CHẠY, điểm đọc ô k (trục 91.5 mm trước tâm ô): tường trước ô k cách mũi 105.5 mm -> IR ~670 (-10 %: ~600);
 *   không có -> tường gần nhất là của ô k+1, 285.5 mm -> ~165 (+10 %: ~180). Ngưỡng 400 (~15 cm): dư 1.5 / 2.2 lần
 *   ĐỨNG ở ô (lệch tâm tới 40 mm): có tường mũi 14-54 mm -> IR >= ~1500; không có -> mũi >= 194 mm, IR <= ~310.
 *   Ngưỡng 700 (~10 cm): dư ~2 lần mỗi phía. (Người dùng đặt 500 / 600 trước khi có bảng; LED cũ 120 / 400) */
#ifndef MAZE_FRONT_FAR_MM
#define MAZE_FRONT_FAR_MM         200.0f     /* Ở điểm đọc: mũi - tường (mm, TB 2 mắt) dưới mức này = ô k có tường trước.
                                                12/12/2026 điểm đọc 130 mm: tường ô k cách mũi 130 - 70 + 84 = 144 mm,
                                                không có -> tường ô k+1 ~324 mm (150 -> 200: giữa 2 mức, IR ~430 / ~150) */
#endif
#ifndef MAZE_FRONT_NEAR_MM
#define MAZE_FRONT_NEAR_MM        85.0f      /* Đứng yên trong ô: mũi - tường dưới mức này = có tường trước.
                                                13/12/2026: nâng 51 -> 85 mm (khớp pid.h WALL_PRESENT_MM = 85 mm) để bao
                                                trọn cả dừng non (44-54 mm) và trạng thái áp tường sau at_back_wall
                                                (-54 mm -> mũi cách tường 68 mm, đo thực tế Wall_Scan Lần 4 là 61-70 mm);
                                                khi không có tường thì tường ô kế cách mũi >= 162-248 mm */
#endif
/* GỠ LỖI Ở MODE 1 / 3 (01/12/2026, người dùng: "khi lỗi ... xóa dữ liệu 5 ô đã ghi gần nhất, quên tường 5 ô đó, dò tiếp"; số ô nay là MAZE_RECOVER_CELLS = 2;
 * 12/12/2026: MODE 3 đồng bộ y hệt MODE 1 - "chức năng cơ bản mode 3 và mode 1 phải đồng bộ giống nhau").
 * Lỗi lệch hướng > 30 độ / quá giờ chuyển động / không còn đường trong MODE 1 / 3 không về ERROR nữa: xe phanh, chốt ô theo
 * quãng đã đi (như tạm dừng), xóa mọi tường đã ghi của MAZE_RECOVER_CELLS ô ghi gần nhất (trừ biên ngoài và tường Đông ô
 * xuất phát), quay lại đúng hướng lưới nếu lệch, rồi quyết định lại. Tối đa MAZE_RECOVER_MAX lần mỗi lượt, quá thì báo lỗi
 * như cũ. MODE 2 (bản đồ cố định) không đổi: lỗi là dừng ERROR */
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
/* Chọn thuật toán MODE 2 lúc chạy (nút ảo mắt IR phải):
 *   1 (mặc định khi che phải 0 hoặc 1 lần): Tầng 1 — Edge-Graph Dijkstra (3072 trạng thái, 15 động tác)
 *   2 (che phải 2 lần)                    : Tầng 2 — Trượt cửa sổ Path_CompileDiagonal trên đường 4 hướng
 *   3 (che phải 3 lần)                    : Tầng 3 — Flood_Fill 3D có trọng số 4 hướng (không chạy chéo) */
#define MAZE_M2_ALGO_DIJKSTRA     1U
#define MAZE_M2_ALGO_COMPILE      2U
#define MAZE_M2_ALGO_FLOOD3D      3U
/* Chọn tầng chạy MODE 2 ở bước chọn tốc độ bằng mắt IR phải (16/12/2026):
 *   1 (che phải 0 hoặc 1 lần): Phương án 1 — Ổn định (MPROF_RUN: ramp 3 vùng 3800->1600, phanh 3600, trượt < +-7 mm)
 *   2 (che phải 2 lần)       : Phương án 2 — Tối đa tốc độ + Bù trượt tiền định + Reset Offset mạnh (MPROF_RUN_MAX) */
#define MAZE_M2_TIER_STABLE       1U
#define MAZE_M2_TIER_MAX          2U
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
    uint8_t front_ref_mm;      /* RSEG_STRAIGHT ngay trước cung có tường trước: số đọc mắt trước (mm mũi - tường) lúc bắt
                                * đầu cung, 0 = không dùng (pid.c FRONT_FIX_*, 13/12/2026) */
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
#define MAZE_RECOVER_CELLS        2U         /* Số ô ghi gần nhất bị xóa (ô ghi = ô vừa đọc tường lúc chạy / đứng) */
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
#define MAZE_ALIGN_EVERY_TURNS    0U         /* 07/12/2026: đổi từ 3 -> 15 lần rẽ 90 độ liên tiếp chưa áp tường mới áp tường 1 lần.
                                                11/12/2026 (người dùng): 15 -> 0 = TẮT lùi ép tường định kỳ; chỉ lùi ép tường sau khi
                                                quay đầu ở ngõ cụt (MAZE_BACK_ALIGN_ON_UTURN) */
#endif
#ifndef MAZE_ALIGN_TURNS_IN_SPEED_RUN
#define MAZE_ALIGN_TURNS_IN_SPEED_RUN 0     /* 0: không dừng căn khi chạy nhanh tới đích (MODE 2, 2 m/s); về nhà vẫn căn */
#endif
#ifndef MAZE_ALIGN_ON_FRONT_WALL
#define MAZE_ALIGN_ON_FRONT_WALL  0          /* 1: khi xe vào ngõ cụt (U-turn) có tường trước thì Wall_Align (sửa hướng gyro + khoảng
                                                cách tới tường); đặt WALL_TARGET_MM = mm ở tâm ô. 0 (người dùng 01/12/2026:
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
void      Maze_SetSpeedRunAlgo(uint8_t algo);   /* Chọn thuật toán MODE 2: MAZE_M2_ALGO_DIJKSTRA / _COMPILE / _FLOOD3D */
uint8_t   Maze_GetSpeedRunAlgoUsed(void);       /* Thuật toán MODE 2 thực tế đang dùng sau khi Maze_StartSpeedRun() chạy */
void      Maze_SetSpeedRunSpeed(float speed_mms); /* Đặt vận tốc thẳng tối đa MODE 2 (vd 1500 / 2000 / 2500 mm/s) */
float     Maze_GetSpeedRunSpeed(void);
void      Maze_SetSpeedRunTier(uint8_t tier);   /* Chọn tầng chạy MODE 2: MAZE_M2_TIER_STABLE (1) / MAZE_M2_TIER_MAX (2) */
uint8_t   Maze_GetSpeedRunTier(void);
bool      Maze_StartSpeedRun(void);    /* MODE 2: xe ở (0,0) hướng Bắc, chạy nhanh tới đích. false: chưa có đường */
void      Maze_StartReturn(void);      /* Đang ở đích: quay 180 rồi chạy đường ngắn nhất về (0,0) */
void      Maze_GetPose(uint8_t *x, uint8_t *y, uint8_t *h);   /* Ô + hướng hiện tại (0 Bắc 1 Đông 2 Nam 3 Tây) */
bool      Maze_AtBackWall(void);       /* Xe đang áp đuôi tường sau của ô hiện tại (trục cách tâm ô BACK_FWD_MM) */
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
