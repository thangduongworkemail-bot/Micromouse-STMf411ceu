#include "app_config.h"
#if APP_MAZE   /* Giải mê cung / Mode Manager / lưu map: tắt ở bản chỉ để test (app_config.h) */
/**
  ******************************************************************************
  * @file    solving_maze.c
  * @brief   Giải mê cung flood fill + chạy liên tục (xem solving_maze.h)
  *
  * Bố cục:
  *   1. Hằng số, dữ liệu
  *   2. Lớp thuật toán: bản đồ tường, flood fill, chọn hướng, GỘP Ô THẲNG, chuyển giai đoạn
  *   3. Lớp phần cứng HW_*: chỗ DUY NHẤT gọi hàm của pid.c / adc.c / mpu6500.c / HAL (đều không chặn)
  *   4. Máy trạng thái (DECIDE_PATH, MOVE_STRAIGHT, TURN_LEFT, TURN_RIGHT, U_TURN, ALIGN, PAUSED)
  *   5. API + in bản đồ
  *
  * Tọa độ: (0,0) = ô xuất phát (góc Tây-Nam), x tăng về Đông, y tăng về Bắc. Hướng: 0 Bắc, 1 Đông, 2 Nam, 3 Tây.
  * Quãng đường đoạn thẳng tính từ TÂM ô bắt đầu: tâm ô thứ k cách k x MAZE_CELL_MM.
  * Phong cách MISRA C:2012 (có chủ ý lệch: không có). Không cấp phát động, không đệ quy, mảng tĩnh, mọi switch có
  * default, kiểu có độ rộng cố định, ép kiểu tường minh, không dùng stdio.
  ******************************************************************************
  */
#include "solving_maze.h"
#include "main.h"           /* HAL_GetTick, UART_Print */
#include "pid.h"            /* Move_Straight_Begin..., Turn_Angle_Begin, Wall_Align_Begin/Poll, Motion_SetOrigin */
#include "adc.h"            /* IR_FL_Filt, IR_FR_Filt, IR_L_Filt, IR_R_Filt */
#include "robot_hsm.h"      /* g_robot, Robot_SubmitMotionCmd, CMD_REQ_*, MRES_* */
#include "mode_manager.h"   /* MODE_1 (gỡ lỗi MODE 1) */
#include <math.h>           /* sqrtf, fminf (Backward Speed Pass) */

/* =====================================================================================================
 * 1. HẰNG SỐ + DỮ LIỆU
 * =================================================================================================== */
#define DIR_N           0U
#define DIR_E           1U
#define DIR_S           2U
#define DIR_W           3U
#define DIR_NONE        0xFFU
#define REL_STRAIGHT    0U          /* Hướng cần đi so với hướng xe: (d - h) & 3 */
#define REL_RIGHT       1U
#define REL_BACK        2U
#define REL_LEFT        3U
#define DIST_INF        0xFFFFU
#define MAP_LINE_LEN    (4U * MAZE_SIZE + 4U)   /* 1 dòng in bản đồ: "+---" x SIZE + "+\r\n" + '\0' */

static const int8_t dir_dx[4] = { 0, 1, 0, -1 };
static const int8_t dir_dy[4] = { 1, 0, -1, 0 };

/* Bản đồ: mỗi ô 1 byte. Bit 0..3: có tường N E S W. Bit 4..7: cạnh N E S W đã biết */
static uint8_t   maze_map[MAZE_SIZE][MAZE_SIZE];
#if (MAZE_WEIGHTED_PATH == 0)
static uint16_t  maze_dist[MAZE_SIZE][MAZE_SIZE];   /* Flood fill: số ô tới đích gần nhất, DIST_INF = không tới */
static uint16_t  bfs_queue[MAZE_CELLS];             /* Mỗi ô vào hàng đợi tối đa 1 lần */
static bool      dist_cached = false;               /* MODE 2 (bản đồ cố định): maze_dist đã tính sẵn cho dist_cached_phase */
static MazePhase dist_cached_phase = MAZE_PHASE_DONE;
#else
#define NODE_COUNT        (MAZE_CELLS * 4U)
#define ED_STATE_COUNT    (MAZE_CELLS * 12U)   /* 16x16x4 cạnh có hướng x 3 góc vào (ORTHO, DIAG_L, DIAG_R) = 3072 */
#define HEAP_CAP          ED_STATE_COUNT
#define HEAP_POS_NONE     0xFFFFU
static const uint16_t straight_cost_tab[MAZE_SIZE] = {
    0U, 14U, 24U, 32U, 39U, 45U, 50U, 54U, 58U, 62U, 66U, 70U, 74U, 78U, 82U, 86U
};
static uint16_t  w_cost[MAZE_SIZE][MAZE_SIZE][4];
static uint8_t   w_best_dir[MAZE_SIZE][MAZE_SIZE][4];
static uint8_t   w_run_len[MAZE_SIZE][MAZE_SIZE][4];
static uint8_t   w_end_dir[MAZE_SIZE][MAZE_SIZE][4];
static uint16_t  heap_states[HEAP_CAP];
static uint16_t  heap_pos[HEAP_CAP];
static uint16_t  heap_sz = 0U;
static uint8_t   heap_mode = 0U;                /* 0: w_cost (Flood_Fill 3D), 1: ed_cost (Edge-Graph Dijkstra) */
static bool      plan_dirty = true;
static MazePhase plan_ph = MAZE_PHASE_DONE;
static bool      plan_opt = false;
#endif

/* Hàng đợi quỹ đạo chạy nhanh chéo & cua C^2 cho MODE 2 (MAZE_PHASE_SPEED_RUN, 09/12/2026) */
#ifndef ED_STATE_COUNT
#define ED_STATE_COUNT    (MAZE_CELLS * 12U)
#endif
static uint16_t  ed_cost[ED_STATE_COUNT];       /* Đơn vị 0.5 ms (tối đa ~32.7 s) */
static uint16_t  ed_back[ED_STATE_COUNT];       /* Gói (parent_state << 4) | act_id (12 + 4 bit) */
static RunSeg_t  run_queue[RUN_QUEUE_MAX];
static uint16_t  rq_len = 0U;
static bool      rq_ready = false;
static bool      rq_from_back = false;                  /* 1: run_queue[0] đã tính từ tường sau (-BACK_FWD_MM) */
static bool      rq_return_built = false;               /* 1: đã thử dựng hàng đợi Edge_Dijkstra cho pha RETURN */
static uint8_t   rq_algo_req  = MAZE_M2_ALGO_DIJKSTRA;  /* Thuật toán MODE 2 được chọn qua nút ảo mắt phải (1 / 2 / 3) */
static uint8_t   rq_algo_used = MAZE_M2_ALGO_FLOOD3D;   /* Thuật toán MODE 2 thực tế dùng sau khi biên dịch */
static float     run_speed_mms = MAZE_RUN_SPEED_MMS;    /* Vận tốc thẳng tối đa MODE 2 (1000 / 1500 / 2000 / 2500 mm/s) */
static uint8_t   run_tier     = MAZE_M2_TIER_STABLE;    /* Tầng chạy MODE 2: 1=Ổn định (MPROF_RUN), 2=Tối đa (MPROF_RUN_MAX) */
static uint8_t Maze_RunProfile(void)
{
    return (run_tier == MAZE_M2_TIER_MAX) ? (uint8_t)MPROF_RUN_MAX : (uint8_t)MPROF_RUN;
}
static uint8_t   rq_start_x = 0U;
static uint8_t   rq_start_y = 0U;
static uint8_t   rq_start_h = DIR_N;
static uint8_t   rq_goal_x = 0U;
static uint8_t   rq_goal_y = 0U;
static uint8_t   rq_goal_h = DIR_N;
static uint16_t  rq_stat_cells = 0U;
static uint16_t  rq_stat_straights = 0U;
static uint16_t  rq_stat_turns90 = 0U;
static uint16_t  rq_stat_uturns = 0U;

/* Vị trí + hướng xe theo ô */
static uint8_t   rob_x = 0U;
static uint8_t   rob_y = 0U;
static uint8_t   rob_h = DIR_N;
static MazePhase maze_phase = MAZE_PHASE_SEARCH_GOAL;
static MazePhase done_from = MAZE_PHASE_SEARCH_GOAL;   /* Giai đoạn vừa xong khi sang MAZE_PHASE_DONE */
static MazeStats maze_stats;
/* CHỈ ĐỂ BÁO CÁO (#STATE của Maze_SendMap, maze_viewer.py): không phải máy trạng thái - trạng thái xe là g_robot.state */
static MazeState maze_report = MAZE_STATE_IDLE;

/* Lệnh đang chờ kết quả (đã gửi cho HSM). Maze_OnEnterDecide dùng để chốt kết quả khi xe về ST_RUN_DECIDE */
typedef enum
{
    ACT_NONE = 0,
    ACT_STRAIGHT,       /* Đoạn thẳng (có thể nối cua cong) */
    ACT_RUN_QUEUE,      /* Chuỗi quỹ đạo chéo & cua C^2 đã biên dịch sẵn cho MODE 2 */
    ACT_PIVOT,          /* Quay tại chỗ */
    ACT_ALIGN_FRONT,    /* Căn tường trước, xong thì quay (al_deg) */
    ACT_ALIGN_BACK,     /* Lùi ép tường sau sau khi quay đầu */
    ACT_CHECKPOINT,     /* Chạm đích lúc dò: chờ lưu Flash */
    ACT_STOP,           /* Xong lượt / chờ còi đích / lỗi */
    ACT_BACK_TO_CENTER  /* 11/12/2026: đang áp tường sau mà bước kế không phải đi thẳng: tiến BACK_FWD_MM ra tâm ô rồi
                           quyết định lại ở tâm (quay tại chỗ ở -54 mm thì góc đuôi quệt tường sau) */
} MazeAct;
static MazeAct act = ACT_NONE;
static uint8_t pv_new_h = DIR_N;    /* Hướng sau khi quay */
static bool    pv_uturn = false;
static float   al_deg = 0.0f;       /* Lệnh quay sau khi căn tường trước */
static uint8_t al_new_h = DIR_N;
static bool    pending_uturn = false;   /* Maze_StartReturn: quay 180 độ trước */
static bool    pv_align = false;        /* Quay đầu này để lùi ép tường định kỳ (MAZE_ALIGN_EVERY_TURNS) */
static uint8_t turns_since_align = 0U;  /* Số lần rẽ 90 độ từ lần lùi ép tường gần nhất */
/* 11/12/2026: xe đang áp đuôi vào tường sau (lùi ép tường xong, bộ phân xử KHÔNG tiến ra tâm ô): trục ở -BACK_FWD_MM so với
 * tâm ô, mắt bên nhìn giữa lòng vách ô (+37.5 mm) -> đọc được vách bên. Đứng ở tâm ô thì mắt bên nhìn đúng cột ở +91.5 mm
 * nên Decide KHÔNG ghi vách bên (tin số đọc lúc chạy ở điểm đọc). Đi thẳng luôn từ đây với start_off_mm = BACK_FWD_MM */
static bool    at_back_wall = false;
static float   st_start_off = 0.0f;     /* Lệnh đi thẳng sắp gửi: trục ở trước tâm ô bắt đầu chừng này (gửi 1 lần) */
/* Ô ghi gần nhất (gỡ lỗi MODE 1): MAZE_RECOVER_CELLS ô KHÁC NHAU, chỉ số x*16+y, [0] = ô ghi gần nhất */
static uint8_t rec_cells[MAZE_RECOVER_CELLS];
static uint8_t rec_n = 0U;              /* Số ô đang giữ */

/* Đoạn thẳng đang chạy */
static uint8_t  st_x0 = 0U;         /* Ô bắt đầu (xe ở tâm ô này lúc bắt đầu) */
static uint8_t  st_y0 = 0U;
static uint8_t  st_h = DIR_N;
static uint8_t  st_cells = 0U;      /* Đích hiện tại = tâm ô thứ st_cells kể từ ô bắt đầu */
static uint8_t  st_sensed = 0U;     /* Đã đọc tường tới ô thứ mấy */
#if (MAZE_WEIGHTED_PATH != 0)
static uint8_t  st_end_dir = DIR_NONE; /* Hướng dự kiến tại cuối đoạn thẳng (từ Dijkstra 3D) */
#endif
static float    st_speed = MAZE_SEARCH_SPEED_MMS;
static float    st_slow_mm = 0.0f;  /* Điểm hãm (Straight_SetSlow), gửi cùng lệnh đoạn thẳng */
static float    st_slow_v = 0.0f;
/* Cua cong nối tiếp đang chạy: xe không dừng, ra cung là 1 đoạn thẳng mới */
static bool     st_curving = false;   /* Đang cua (tiếp cận / cung), chưa sang đoạn thẳng sau cua */
static bool     save_pending = false;   /* 12/12/2026: dò map đi xuyên ô đích, chưa lưu Flash (MAZE_EXPLORE_NO_STOP_TURN) */
static uint16_t pivot90_fallback = 0U;  /* 12/12/2026: số lần dò map vẫn phải quay 90 độ tại chỗ (dừng ngoài kế hoạch) */
/* Chẩn đoán nguyên nhân QUAY 90 DU PHONG trong dò map (13/12/2026) */
#define P90_NONE        0U              /* Đầu lượt (ô xuất phát) */
#define P90_CBLOCK      1U              /* Mắt bên thấy tường phía rẽ ngay trước cung (MRES_CURVE_BLOCKED) */
#define P90_FWALL       2U              /* Mắt trước phanh khẩn cấp (MRES_FRONT_WALL) */
#define P90_REFUSED     3U              /* Bộ phân xử / Motion_ChainCurve từ chối nối cua (CHAIN_REFUSED) */
#define P90_NOCHAIN     4U              /* Đoạn thẳng dừng MRES_DONE mà không nối cua */
#define P90_RECOV       5U              /* Sau khi gỡ lỗi chuyển động (MRES_RECOVER) */
#define P90_PAUSE       6U              /* Sau tạm dừng / nhấc xe (Maze_OnResume) */
#define P90_BACK        7U              /* Sau lùi ép tường / tiến ra tâm ô */
#define P90_PIVOT       8U              /* Sau 1 lần quay tại chỗ khác */
#define NC_PLAN         0U              /* Straight_Replan đặt dừng theo kế hoạch (tới tâm ô đổi ý rẽ 90) */
#define NC_ALIGN        1U              /* Dừng để lùi ép tường định kỳ (Align_Due) */
#define NC_M0           2U              /* Straight_ChainTurn trả false (sau cua m == 0) */
#define NC_NOSENSE      3U              /* Xe dừng trước khi kịp đọc tường ô cuối (st_sensed < st_cells) */
static uint8_t  p90_why = P90_NONE;
static uint8_t  st_nc_why = NC_PLAN;
static bool     st_chain_refused = false;
static bool     st_after_curve = false; /* 12/12/2026: đoạn thẳng hiện tại bắt đầu ngay ở điểm ra cung của cua nối (ô 1 của
                                          đoạn: rẽ được bằng cua khẩn cấp, pid.h CURVE_EMG_*) */
static uint8_t  ch_k = 0U;            /* Ô góc = ô thứ ch_k của đoạn thẳng đang chạy */
static uint8_t  ch_h = DIR_N;         /* Hướng sau cua */
static uint8_t  ch_cells = 0U;        /* Đích đoạn thẳng sau cua: số ô tính từ ô góc */
static uint8_t  ch_exits = 0U;        /* HW_CurveExits() lúc gửi lệnh nối cua */
static bool     ch_counted = false;   /* Đã đếm lần rẽ này (khi bộ phân xử nhận cua) */
static bool     ch_wide = false;      /* Lệnh nối cua đang chờ / đang chạy là cung rộng */
static int16_t  wide_block_k = -1;    /* Ô góc (chỉ số trong đoạn) vừa bị từ chối cung rộng: chỉ thử cung thường */
#if (MAZE_ALIGN_ON_FRONT_WALL != 0)
static uint32_t  align_t = 0U;        /* Lúc căn tường gần nhất */
static bool      align_done = false;  /* Đã căn lần nào chưa */
#endif

/* =====================================================================================================
 * 2. LỚP THUẬT TOÁN (không gọi phần cứng)
 * =================================================================================================== */
static uint8_t Dir_Left(uint8_t h)  { return (uint8_t)((h + 3U) & 3U); }
static uint8_t Dir_Right(uint8_t h) { return (uint8_t)((h + 1U) & 3U); }
static uint8_t Dir_Back(uint8_t h)  { return (uint8_t)((h + 2U) & 3U); }
static uint8_t Wall_Bit(uint8_t d)  { return (uint8_t)(1U << d); }
static uint8_t Known_Bit(uint8_t d) { return (uint8_t)(0x10U << d); }

static bool Cell_Inside(int16_t x, int16_t y)
{
    return (x >= 0) && (y >= 0) && (x < (int16_t)MAZE_SIZE) && (y < (int16_t)MAZE_SIZE);
}
/* Ô thứ k theo hướng h kể từ (x0, y0) - người gọi bảo đảm còn trong mê cung */
static uint8_t Cell_StepX(uint8_t x0, uint8_t h, uint8_t k)
{
    return (uint8_t)((int16_t)x0 + ((int16_t)k * (int16_t)dir_dx[h]));
}
static uint8_t Cell_StepY(uint8_t y0, uint8_t h, uint8_t k)
{
    return (uint8_t)((int16_t)y0 + ((int16_t)k * (int16_t)dir_dy[h]));
}
static bool Cell_IsGoal(uint8_t x, uint8_t y)
{
    /* 11/12/2026: x, y tách riêng để đích được là 1 ô bất kỳ (MAZE_SMALL_TEST, solving_maze.h) */
    return (x >= MAZE_GOAL_X_LO) && (x <= MAZE_GOAL_X_HI) && (y >= MAZE_GOAL_Y_LO) && (y <= MAZE_GOAL_Y_HI);
}
/* Ô đích của giai đoạn: về xuất phát (khám phá về / quay về) -> (0,0), còn lại -> 4 ô tâm */
static bool Cell_IsTarget(uint8_t x, uint8_t y, MazePhase ph)
{
    bool t;
    if ((ph == MAZE_PHASE_SEARCH_START) || (ph == MAZE_PHASE_RETURN))
    {
        t = (x == 0U) && (y == 0U);
    }
    else
    {
        t = Cell_IsGoal(x, y);
    }
    return t;
}

/* Mode được gỡ lỗi kiểu xóa MAZE_RECOVER_CELLS ô ghi gần nhất + dò tiếp: MODE 1 và MODE 3 (dò map). 12/12/2026 người dùng: "chức năng
 * cơ bản mode 3 và mode 1 phải đồng bộ giống nhau" (trước chỉ MODE 1, MODE 3 gặp lỗi là dừng ERROR) */
static bool Mode_CanRecover(void)
{
    return (g_robot.run_mode == (uint8_t)MODE_1) || (g_robot.run_mode == (uint8_t)MODE_3);
}

static bool Phase_ReadOnlyMap(MazePhase ph)
{
    /* MODE 2 (chạy nhanh tới đích + quay về): chỉ chạy theo bản đồ cố định, KHÔNG ghi tường mới / sửa map,
     * KHÔNG ghi rec_cells và KHÔNG tự xóa MAZE_RECOVER_CELLS ô khi lỗi như MODE 1 / 3 */
    return (ph == MAZE_PHASE_SPEED_RUN) || (ph == MAZE_PHASE_RETURN);
}

static bool Map_IsKnown(uint8_t x, uint8_t y, uint8_t d) { return (maze_map[x][y] & Known_Bit(d)) != 0U; }
static bool Map_HasWall(uint8_t x, uint8_t y, uint8_t d) { return (maze_map[x][y] & Wall_Bit(d)) != 0U; }

/* Ghi 1 cạnh, cả 2 phía (ô bên kia ghi hướng ngược lại).
 * force = false: chỉ ghi khi cạnh chưa biết (đọc lúc đang chạy / từ xa kém tin cậy hơn lúc đứng ở tâm ô) */
static void Map_SetEdge(uint8_t x, uint8_t y, uint8_t d, bool wall, bool force)
{
    if (force || (!Map_IsKnown(x, y, d)))
    {
        const int16_t nx = (int16_t)x + (int16_t)dir_dx[d];
        const int16_t ny = (int16_t)y + (int16_t)dir_dy[d];
        const uint8_t old_a = maze_map[x][y];
        const bool    was_known = (old_a & Known_Bit(d)) != 0U;
        const bool    was_wall  = (old_a & Wall_Bit(d)) != 0U;
        bool          changed = false;
        /* 13/12/2026: biên ngoài mê cung (và tường Đông ô xuất phát theo luật thi) là bất biến — tuyệt đối không
         * cho cảm biến xóa mất Wall_Bit khi force = true (tránh lưu Flash bản đồ bị Map_Consistent từ chối) */
        if (!Cell_Inside(nx, ny))
        {
            wall = true;
        }
#if (MAZE_START_EAST_WALL != 0)
        if (((x == 0U) && (y == 0U) && (d == DIR_E)) || ((x == 1U) && (y == 0U) && (d == DIR_W)))
        {
            wall = true;
        }
#endif
        maze_map[x][y] |= Known_Bit(d);
        if (wall)
        {
            maze_map[x][y] |= Wall_Bit(d);
        }
        else
        {
            maze_map[x][y] &= (uint8_t)(~Wall_Bit(d));
        }
        if (maze_map[x][y] != old_a)
        {
            changed = true;
        }
        if (Cell_Inside(nx, ny))
        {
            const uint8_t od = Dir_Back(d);
            const uint8_t old_b = maze_map[(uint8_t)nx][(uint8_t)ny];
            maze_map[(uint8_t)nx][(uint8_t)ny] |= Known_Bit(od);
            if (wall)
            {
                maze_map[(uint8_t)nx][(uint8_t)ny] |= Wall_Bit(od);
            }
            else
            {
                maze_map[(uint8_t)nx][(uint8_t)ny] &= (uint8_t)(~Wall_Bit(od));
            }
            if (maze_map[(uint8_t)nx][(uint8_t)ny] != old_b)
            {
                changed = true;
            }
        }
#if (MAZE_WEIGHTED_PATH != 0)
        if (changed)
        {
            /* 13/12/2026: khi bảng đang giữ ở chế độ dò lạc quan (plan_opt == true), việc xác nhận thêm cạnh MỞ từ
             * chưa biết không làm đổi tính thông thoáng của bất kỳ cạnh nào -> không cần chạy lại cả bảng Dijkstra 3D */
            const bool affects_opt = was_known ? (wall != was_wall) : wall;
            if ((!plan_opt) || affects_opt)
            {
                plan_dirty = true;
            }
        }
#else
        (void)was_known;
        (void)was_wall;
        (void)changed;
#endif
    }
}
/* Đi được từ (x,y) sang ô kề theo d: còn trong mê cung và (đã biết không tường, hoặc chưa biết mà optimistic).
 * optimistic = true khi khám phá (tường chưa biết coi như mở), false khi chạy nhanh (chỉ tin cạnh đã biết) */
static bool Map_CanPass(uint8_t x, uint8_t y, uint8_t d, bool optimistic)
{
    bool ok = false;
    const int16_t nx = (int16_t)x + (int16_t)dir_dx[d];
    const int16_t ny = (int16_t)y + (int16_t)dir_dy[d];
    if (Cell_Inside(nx, ny))
    {
        if (Map_IsKnown(x, y, d))
        {
            ok = !Map_HasWall(x, y, d);
        }
        else
        {
            ok = optimistic;
        }
    }
    return ok;
}
/* Bản đồ trống: biên ngoài là tường, ô xuất phát kín phía Đông (luật thi) */
static void Map_Init(void)
{
    uint8_t i;
    uint8_t j;
    for (i = 0U; i < MAZE_SIZE; i++)
    {
        for (j = 0U; j < MAZE_SIZE; j++)
        {
            maze_map[i][j] = 0U;
#if (MAZE_WEIGHTED_PATH == 0)
            maze_dist[i][j] = DIST_INF;
#endif
        }
    }
    for (i = 0U; i < MAZE_SIZE; i++)
    {
        Map_SetEdge(i, 0U, DIR_S, true, true);
        Map_SetEdge(i, (uint8_t)(MAZE_SIZE - 1U), DIR_N, true, true);
        Map_SetEdge(0U, i, DIR_W, true, true);
        Map_SetEdge((uint8_t)(MAZE_SIZE - 1U), i, DIR_E, true, true);
    }
#if (MAZE_START_EAST_WALL != 0)
    Map_SetEdge(0U, 0U, DIR_E, true, true);
#endif
#if (MAZE_WEIGHTED_PATH == 0)
    dist_cached = false;
#else
    plan_dirty = true;
#endif
}

#if (MAZE_WEIGHTED_PATH == 0)
/* FLOOD FILL: maze_dist = số ô từ mỗi ô tới ô đích gần nhất của giai đoạn ph. BFS nhiều nguồn (mọi ô đích vào hàng
 * đợi với khoảng cách 0), lan qua các cạnh Map_CanPass. Không đệ quy, mỗi ô vào hàng đợi 1 lần: O(số ô) */
static void Flood_Fill(MazePhase ph, bool optimistic)
{
    uint16_t head = 0U;
    uint16_t tail = 0U;
    uint8_t  x;
    uint8_t  y;
    uint8_t  d;
    for (x = 0U; x < MAZE_SIZE; x++)
    {
        for (y = 0U; y < MAZE_SIZE; y++)
        {
            if (Cell_IsTarget(x, y, ph))
            {
                maze_dist[x][y] = 0U;
                bfs_queue[tail] = (uint16_t)(((uint16_t)x * MAZE_SIZE) + (uint16_t)y);
                tail++;
            }
            else
            {
                maze_dist[x][y] = DIST_INF;
            }
        }
    }
    while (head < tail)
    {
        const uint16_t idx = bfs_queue[head];
        head++;
        x = (uint8_t)(idx / MAZE_SIZE);
        y = (uint8_t)(idx % MAZE_SIZE);
        for (d = 0U; d < 4U; d++)
        {
            if (Map_CanPass(x, y, d, optimistic))
            {
                const uint8_t nx = (uint8_t)((int16_t)x + (int16_t)dir_dx[d]);
                const uint8_t ny = (uint8_t)((int16_t)y + (int16_t)dir_dy[d]);
                if (maze_dist[nx][ny] == DIST_INF)
                {
                    maze_dist[nx][ny] = (uint16_t)(maze_dist[x][y] + 1U);
                    bfs_queue[tail] = (uint16_t)(((uint16_t)nx * MAZE_SIZE) + (uint16_t)ny);
                    tail++;
                }
            }
        }
    }
    dist_cached = Phase_ReadOnlyMap(ph) && (!optimistic);
    dist_cached_phase = ph;
}

/* Đảm bảo maze_dist hợp lệ cho giai đoạn ph: ở MODE 2 (bản đồ cố định) chỉ tính 1 lần duy nhất cho cả pha,
 * KHÔNG gọi lại Flood_Fill ở mỗi ô lúc đang chạy nhanh (Straight_Replan / Straight_FromCorner) */
static void Plan_EnsureDist(MazePhase ph, bool optimistic)
{
    if (Phase_ReadOnlyMap(ph) && (!optimistic) && dist_cached && (dist_cached_phase == ph))
    {
        return;
    }
    Flood_Fill(ph, optimistic);
}

/* Hướng đi tiếp từ (x,y) khi xe nhìn hướng h (sau Flood_Fill): ô kề có khoảng cách NHỎ HƠN ô hiện tại và nhỏ nhất.
 * Bằng nhau thì ưu tiên ĐI THẲNG -> phải -> trái -> quay đầu: đi thẳng trước để đoạn thẳng dài, ít phải dừng rẽ */
static uint8_t Plan_BestDir(uint8_t x, uint8_t y, uint8_t h, bool optimistic)
{
    static const uint8_t order[4] = { REL_STRAIGHT, REL_RIGHT, REL_LEFT, REL_BACK };
    uint8_t  best = DIR_NONE;
    uint16_t best_dist = maze_dist[x][y];
    uint8_t  i;
    for (i = 0U; i < 4U; i++)
    {
        const uint8_t d = (uint8_t)((h + order[i]) & 3U);
        if (Map_CanPass(x, y, d, optimistic))
        {
            const uint8_t nx = (uint8_t)((int16_t)x + (int16_t)dir_dx[d]);
            const uint8_t ny = (uint8_t)((int16_t)y + (int16_t)dir_dy[d]);
            if (maze_dist[nx][ny] < best_dist)
            {
                best_dist = maze_dist[nx][ny];
                best = d;
            }
        }
    }
    return best;
}

/* GỘP Ô THẲNG (sau Flood_Fill): từ ô (x,y) đi hướng h, đếm số ô đi thẳng liên tiếp mà đường flood fill vẫn giữ hướng
 * h - dừng đếm ở ô đích, hoặc ô mà hướng tốt nhất không còn là h (ô đó phải rẽ / quay đầu -> xe dừng ở TÂM ô đó).
 * Trả về số ô (0: ngay ô (x,y) đã phải rẽ hoặc là đích). Xe chạy 1 đoạn liền tới tâm ô cuối, không dừng ở các ô giữa */
static uint8_t Plan_StraightCells(uint8_t x, uint8_t y, uint8_t h, MazePhase ph, bool optimistic)
{
    uint8_t n = 0U;
    uint8_t cx = x;
    uint8_t cy = y;
    bool    go = true;
    while (go && (n < (MAZE_SIZE - 1U)))
    {
        if (Cell_IsTarget(cx, cy, ph))
        {
            go = false;
        }
        else if (Plan_BestDir(cx, cy, h, optimistic) != h)
        {
            go = false;
        }
        else
        {
            cx = Cell_StepX(cx, h, 1U);
            cy = Cell_StepY(cy, h, 1U);
            n++;
        }
    }
    return n;
}
#else
_Static_assert(MAZE_SIZE == 16U, "Flood_Fill bit shifts assume MAZE_SIZE == 16");
/* 13/12/2026: Debug build dùng -O0 ở 60 MHz làm Flood_Fill 3D (1024 đỉnh) tốn ~100-150 ms -> xe trôi lố điểm nối cua
 * 40-55 mm (REFUSED LATE / FWALL). Bật -O2 riêng cho lõi Dijkstra + dịch bit thay chia/mod giảm xuống ~3-6 ms */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC push_options
#pragma GCC optimize("O2")
#endif
static inline uint16_t State_Id(uint8_t x, uint8_t y, uint8_t h)
{
    return (uint16_t)(((((uint16_t)x << 4U) | (uint16_t)y) << 2U) | (uint16_t)h);
}

static inline uint16_t Heap_NodeCost(uint16_t id)
{
    if (heap_mode != 0U)
    {
        return ed_cost[id];
    }
    {
        const uint16_t cell = (uint16_t)(id >> 2U);
        return w_cost[(uint8_t)(cell >> 4U)][(uint8_t)(cell & 0x0FU)][(uint8_t)(id & 3U)];
    }
}

static void Heap_SiftUp(uint16_t pos)
{
    uint16_t cur = pos;
    const uint16_t id = heap_states[cur];
    const uint16_t cost = Heap_NodeCost(id);
    while (cur > 0U)
    {
        const uint16_t par = (uint16_t)((cur - 1U) >> 1U);
        const uint16_t par_id = heap_states[par];
        if (cost < Heap_NodeCost(par_id))
        {
            heap_states[cur] = par_id;
            heap_pos[par_id] = cur;
            cur = par;
        }
        else
        {
            break;
        }
    }
    heap_states[cur] = id;
    heap_pos[id] = cur;
}

static void Heap_SiftDown(uint16_t pos)
{
    uint16_t cur = pos;
    const uint16_t id = heap_states[cur];
    const uint16_t cost = Heap_NodeCost(id);
    for (;;)
    {
        const uint16_t left = (uint16_t)((cur << 1U) + 1U);
        const uint16_t right = (uint16_t)(left + 1U);
        uint16_t best = cur;
        uint16_t best_cost = cost;
        if (left < heap_sz)
        {
            const uint16_t lc = Heap_NodeCost(heap_states[left]);
            if (lc < best_cost)
            {
                best = left;
                best_cost = lc;
            }
        }
        if (right < heap_sz)
        {
            const uint16_t rc = Heap_NodeCost(heap_states[right]);
            if (rc < best_cost)
            {
                best = right;
            }
        }
        if (best != cur)
        {
            const uint16_t best_id = heap_states[best];
            heap_states[cur] = best_id;
            heap_pos[best_id] = cur;
            cur = best;
        }
        else
        {
            break;
        }
    }
    heap_states[cur] = id;
    heap_pos[id] = cur;
}

static void Heap_PushOrDecrease(uint16_t id)
{
    if (heap_pos[id] == HEAP_POS_NONE)
    {
        const uint16_t pos = heap_sz;
        heap_sz++;
        heap_states[pos] = id;
        heap_pos[id] = pos;
        Heap_SiftUp(pos);
    }
    else
    {
        Heap_SiftUp(heap_pos[id]);
    }
}

static uint16_t Heap_Pop(void)
{
    const uint16_t top = heap_states[0];
    heap_pos[top] = HEAP_POS_NONE;
    heap_sz--;
    if (heap_sz > 0U)
    {
        const uint16_t last = heap_states[heap_sz];
        heap_states[0] = last;
        heap_pos[last] = 0U;
        Heap_SiftDown(0U);
    }
    return top;
}

/* DIJKSTRA 3D TRỌNG SỐ PHI TUYẾN (1024 trạng thái = 16x16x4): ưu tiên đoạn thẳng dài (straight_cost_tab hàm lõm)
 * và cua cung rộng Turn_Wide (k >= 2 && k_out >= 2). Cache theo (plan_dirty, plan_ph, plan_opt) */
static void Flood_Fill(MazePhase ph, bool optimistic)
{
    uint8_t  x;
    uint8_t  y;
    uint8_t  d;
    uint16_t i;
    if ((!plan_dirty) && (plan_ph == ph) && (plan_opt == optimistic))
    {
        return;
    }
    heap_mode = 0U;
    for (i = 0U; i < NODE_COUNT; i++)
    {
        heap_pos[i] = HEAP_POS_NONE;
    }
    heap_sz = 0U;
    for (x = 0U; x < MAZE_SIZE; x++)
    {
        for (y = 0U; y < MAZE_SIZE; y++)
        {
            const bool tgt = Cell_IsTarget(x, y, ph);
            for (d = 0U; d < 4U; d++)
            {
                w_best_dir[x][y][d] = DIR_NONE;
                w_run_len[x][y][d]  = 0U;
                w_end_dir[x][y][d]  = DIR_NONE;
                if (tgt)
                {
                    w_cost[x][y][d] = 0U;
                    Heap_PushOrDecrease(State_Id(x, y, d));
                }
                else
                {
                    w_cost[x][y][d] = DIST_INF;
                }
            }
        }
    }
    while (heap_sz > 0U)
    {
        const uint16_t id = Heap_Pop();
        const uint16_t cell = (uint16_t)(id >> 2U);
        const uint8_t  cx = (uint8_t)(cell >> 4U);
        const uint8_t  cy = (uint8_t)(cell & 0x0FU);
        const uint8_t  h_out = (uint8_t)(id & 3U);
        const uint16_t cur_cost = w_cost[cx][cy][h_out];
        const bool     is_tgt = Cell_IsTarget(cx, cy, ph);
        const uint8_t  k_out = w_run_len[cx][cy][h_out];
        if ((!is_tgt) && (w_best_dir[cx][cy][h_out] != h_out))
        {
            continue;
        }
        if (is_tgt)
        {
            const uint8_t h_in = h_out;
            const uint8_t rev = (uint8_t)((h_in + 2U) & 3U);
            const uint8_t kbit = (uint8_t)(0x10U << rev);
            const uint8_t wbit = (uint8_t)(1U << rev);
            const int8_t  dx = dir_dx[rev];
            const int8_t  dy = dir_dy[rev];
            int16_t px = (int16_t)cx;
            int16_t py = (int16_t)cy;
            uint8_t k;
            for (k = 1U; k < MAZE_SIZE; k++)
            {
                const uint8_t m = maze_map[px][py];
                const int16_t nx = px + (int16_t)dx;
                const int16_t ny = py + (int16_t)dy;
                uint32_t cand;
                if ((nx < 0) || (ny < 0) || (nx >= (int16_t)MAZE_SIZE) || (ny >= (int16_t)MAZE_SIZE))
                {
                    break;
                }
                if (((m & kbit) != 0U) ? ((m & wbit) != 0U) : (!optimistic))
                {
                    break;
                }
                px = nx;
                py = ny;
                cand = (uint32_t)cur_cost + (uint32_t)straight_cost_tab[k];
                if (cand < (uint32_t)w_cost[px][py][h_in])
                {
                    w_cost[px][py][h_in]     = (uint16_t)cand;
                    w_best_dir[px][py][h_in] = h_in;
                    w_run_len[px][py][h_in]  = k;
                    w_end_dir[px][py][h_in]  = DIR_NONE;
                    Heap_PushOrDecrease(State_Id((uint8_t)px, (uint8_t)py, h_in));
                }
            }
        }
        else
        {
            const uint8_t back_out = (uint8_t)((h_out + 2U) & 3U);
            uint8_t h_in;
            for (h_in = 0U; h_in < 4U; h_in++)
            {
                const uint8_t rev = (uint8_t)((h_in + 2U) & 3U);
                const uint8_t kbit = (uint8_t)(0x10U << rev);
                const uint8_t wbit = (uint8_t)(1U << rev);
                const int8_t  dx = dir_dx[rev];
                const int8_t  dy = dir_dy[rev];
                uint16_t pen0;
                uint32_t cand0;
                int16_t  px = (int16_t)cx;
                int16_t  py = (int16_t)cy;
                uint8_t  k;
                if (h_in == h_out)
                {
                    continue;
                }
                pen0 = (h_in == back_out) ? (uint16_t)MAZE_W_UTURN : (uint16_t)MAZE_W_TURN_NORM;
                cand0 = (uint32_t)cur_cost + (uint32_t)pen0;
                if (cand0 < (uint32_t)w_cost[cx][cy][h_in])
                {
                    w_cost[cx][cy][h_in]     = (uint16_t)cand0;
                    w_best_dir[cx][cy][h_in] = h_out;
                    w_run_len[cx][cy][h_in]  = 0U;
                    w_end_dir[cx][cy][h_in]  = DIR_NONE;
                    Heap_PushOrDecrease(State_Id(cx, cy, h_in));
                }
                for (k = 1U; k < MAZE_SIZE; k++)
                {
                    const uint8_t m = maze_map[px][py];
                    const int16_t nx = px + (int16_t)dx;
                    const int16_t ny = py + (int16_t)dy;
                    uint16_t pen;
                    uint32_t cand;
                    if ((nx < 0) || (ny < 0) || (nx >= (int16_t)MAZE_SIZE) || (ny >= (int16_t)MAZE_SIZE))
                    {
                        break;
                    }
                    if (((m & kbit) != 0U) ? ((m & wbit) != 0U) : (!optimistic))
                    {
                        break;
                    }
                    px = nx;
                    py = ny;
                    if (h_in == back_out)
                    {
                        pen = (uint16_t)MAZE_W_UTURN;
                    }
                    else if ((MAZE_WIDE_TURN != 0) && (k >= 2U) && (k_out >= 2U))
                    {
                        pen = (uint16_t)MAZE_W_TURN_WIDE;
                    }
                    else
                    {
                        pen = (uint16_t)MAZE_W_TURN_NORM;
                    }
                    cand = (uint32_t)cur_cost + (uint32_t)pen + (uint32_t)straight_cost_tab[k];
                    if (cand < (uint32_t)w_cost[px][py][h_in])
                    {
                        w_cost[px][py][h_in]     = (uint16_t)cand;
                        w_best_dir[px][py][h_in] = h_in;
                        w_run_len[px][py][h_in]  = k;
                        w_end_dir[px][py][h_in]  = h_out;
                        Heap_PushOrDecrease(State_Id((uint8_t)px, (uint8_t)py, h_in));
                    }
                }
            }
        }
    }
    plan_ph    = ph;
    plan_opt   = optimistic;
    plan_dirty = false;
}
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC pop_options
#endif

static void Plan_EnsureDist(MazePhase ph, bool optimistic)
{
    Flood_Fill(ph, optimistic);
}

static uint8_t Plan_BestDir(uint8_t x, uint8_t y, uint8_t h, bool optimistic)
{
    (void)optimistic;
    return w_best_dir[x][y][h];
}

static uint8_t Plan_StraightCells(uint8_t x, uint8_t y, uint8_t h, MazePhase ph, bool optimistic)
{
    (void)optimistic;
    return ((!Cell_IsTarget(x, y, ph)) && (w_best_dir[x][y][h] == h)) ? w_run_len[x][y][h] : 0U;
}
#endif

/* Ghi nhớ 1 ô vừa đọc tường (gỡ lỗi MODE 1): đưa lên đầu danh sách; ô đã có thì chỉ dời lên, đầy thì bỏ ô cũ nhất */
static void Rec_Cell(uint8_t x, uint8_t y)
{
    const uint8_t idx = (uint8_t)((x * MAZE_SIZE) + y);
    uint8_t j = 0U;
    while ((j < rec_n) && (rec_cells[j] != idx))
    {
        j++;
    }
    if (j == rec_n)
    {
        if (rec_n < MAZE_RECOVER_CELLS)
        {
            rec_n++;
        }
        j = (uint8_t)(rec_n - 1U);              /* Không có: dời cả danh sách (ô cũ nhất rơi ra nếu đầy) */
    }
    while (j > 0U)
    {
        rec_cells[j] = rec_cells[j - 1U];
        j--;
    }
    rec_cells[0] = idx;
}
/* Xóa (về "chưa biết") mọi tường của các ô đã ghi nhớ, trừ biên ngoài và tường Đông ô xuất phát (luật thi). Ghi danh
 * sách ô vào line từ vị trí p (để in), trả về vị trí mới. Xóa xong danh sách bắt đầu lại */
static uint16_t Str_Put(char *buf, uint16_t pos, const char *s);
static uint16_t Str_PutU16(char *buf, uint16_t pos, uint16_t v);
static void     Str_SendLine(char *buf, uint16_t pos);
static void     Pose_FromMotion(void);
static uint16_t Map_ForgetRecent(char *line, uint16_t p)
{
    uint8_t i;
    for (i = 0U; i < rec_n; i++)
    {
        const uint8_t idx = rec_cells[i];
        const uint8_t x = (uint8_t)(idx / MAZE_SIZE);
        const uint8_t y = (uint8_t)(idx % MAZE_SIZE);
        uint8_t d;
        for (d = 0U; d < 4U; d++)
        {
            const int16_t nx = (int16_t)x + (int16_t)dir_dx[d];
            const int16_t ny = (int16_t)y + (int16_t)dir_dy[d];
            const bool start_rule = (MAZE_START_EAST_WALL != 0) && (x == 0U) && (y == 0U) && (d == DIR_E);
            if (Cell_Inside(nx, ny) && (!start_rule))
            {
                const uint8_t od = Dir_Back(d);
                maze_map[x][y] &= (uint8_t)(~(uint8_t)(Known_Bit(d) | Wall_Bit(d)));
                maze_map[(uint8_t)nx][(uint8_t)ny] &= (uint8_t)(~(uint8_t)(Known_Bit(od) | Wall_Bit(od)));
            }
        }
        p = Str_Put(line, p, " (");
        p = Str_PutU16(line, p, (uint16_t)x);
        p = Str_Put(line, p, ",");
        p = Str_PutU16(line, p, (uint16_t)y);
        p = Str_Put(line, p, ")");
    }
    rec_n = 0U;
#if (MAZE_WEIGHTED_PATH != 0)
    plan_dirty = true;
#else
    dist_cached = false;
#endif
    return p;
}

/* Độ dài đường ngắn nhất xuất phát -> tâm (chi phí / số ô). optimistic = false: chỉ qua cạnh đã biết mở */
static uint16_t Plan_PathLength(bool optimistic)
{
    Flood_Fill(MAZE_PHASE_SEARCH_GOAL, optimistic);
#if (MAZE_WEIGHTED_PATH != 0)
    return w_cost[0][0][DIR_N];
#else
    return maze_dist[0][0];
#endif
}

/* =====================================================================================================
 * 3. LỚP PHẦN CỨNG - chỉ ở đây đọc cảm biến (adc.c / pid.c) và GỬI LỆNH cho bộ phân xử HSM (robot_hsm.c): điền
 *    g_robot.goal rồi bật CMD_REQ_* (Robot_SubmitMotionCmd / Robot_SetCmd). Không gọi chuyển động, không đổi trạng thái
 * =================================================================================================== */
/* 12/12/2026: mũi xe - tường (mm) theo IR TRUNG BÌNH 2 mắt trước (thang IRFR, solving_maze.h MAZE_FRONT_*_MM) */
static float    HW_FrontMM(void)        { return IR_F_RawToMM(0.5f * (IR_FL_Filt() + IR_FR_Filt())); }
/* Có vách bên: mép thân - vách theo mắt bên (đã lọc, bảng mm) <= MAZE_SIDE_WALL_MM */
static float    HW_LeftMM(void)         { return IR_L_MM(); }   /* Mép thân - vách trái (mm, mắt bên đã lọc) */
static float    HW_RightMM(void)        { return IR_R_MM(); }
static bool     HW_LeftWall(void)       { return IR_L_MM() <= MAZE_SIDE_WALL_MM; }
static bool     HW_RightWall(void)      { return IR_R_MM() <= MAZE_SIDE_WALL_MM; }
/* 11/12/2026: vách ô k lúc chạy thẳng theo bộ theo dõi vách trong ngắt (pid.c SideWallHold). false: không đủ dữ liệu */
static bool     HW_SideWallHold(uint8_t k, bool *left, bool *right) { return Motion_GetSideWallConfirmed(k, left, right); }
static bool     HW_LateralMM(float *lat_mm) { return Motion_GetLateralMM(lat_mm); }
/* Dự phòng khi bộ theo dõi không đủ dữ liệu: đọc trực tiếp trung vị 3 mẫu (ít trễ hơn IR_*_MM) */
static bool     HW_LeftWallMed(void)    { return IR_L_MedMM() <= MAZE_SIDE_WALL_MM; }
static bool     HW_RightWallMed(void)   { return IR_R_MedMM() <= MAZE_SIDE_WALL_MM; }
static float    HW_Traveled(void)       { return Move_Straight_Traveled(); }   /* Quãng đã đi từ gốc đoạn thẳng / cua */
static uint8_t  HW_CurveExits(void)     { return Motion_CurveExits(); }        /* Đổi = cua nối đã ra cung (đoạn mới) */
static float    HW_Speed(void)          { return 0.5f * (ref_speed_left + ref_speed_right); }  /* Vận tốc đặt (sau ramp) */
/* Cung rộng (chỉ chạy nhanh): tốc độ vào cung, đầu cung cách tâm ô góc */
static float    HW_WideTurnSpeed(float v_max)
{
    const float vt = Smooth_Turn_WideSpeed();
    return (vt < v_max) ? vt : v_max;
}
static float    HW_WideD(void)          { return Curve_WideD(); }
static float    HW_CurveD(void)         { return Curve_NormalD(); }   /* Cung thường: đầu cung cách tâm ô góc (mm) */
/* Tốc độ vào cua (đầu cung): tự tính theo hình học cua (pid.c), không quá tốc độ của giai đoạn */
static float    HW_TurnSpeed(float v_max)
{
    const float vt = Smooth_Turn_Speed();
    return (vt < v_max) ? vt : v_max;
}
#if (MAZE_ALIGN_ON_FRONT_WALL != 0)
static uint32_t HW_Millis(void)         { return HAL_GetTick(); }
#endif
static void     HW_Print(const char *s) { if (FEAT_IS_ON(FEAT_UART_TELEMETRY)) { UART_Print(s); } }
/* Gỡ lỗi MODE 1: góc cần quay về hướng lưới (0: đã đặt thẳng hướng đích, không cần quay) */
static float    HW_RecoverHeading(void) { return Motion_RecoverHeading(MAZE_RECOVER_TURN_MIN_DEG); }
/* ST_RUN_DECIDE: bắt đầu đoạn thẳng; đang ST_STRAIGHT_CRUISE: đổi đích + điểm hãm (cùng lệnh, bộ phân xử phân biệt) */
/* start_off_mm: trục đang ở trước tâm ô bắt đầu chừng này (chỉ có tác dụng ở lệnh bắt đầu từ ST_RUN_DECIDE) */
static void     HW_Straight(float dist_mm, float speed_mms, float slow_mm, float slow_v, float start_off_mm)
{
    MotionGoal_t g = { 0 };
    g.target_dist_mm = dist_mm;
    g.max_speed_mms  = speed_mms;
    g.slow_dist_mm   = slow_mm;
    g.exit_speed_mms = slow_v;
    g.start_off_mm   = start_off_mm;
    Robot_SubmitMotionCmd(CMD_REQ_STRAIGHT, &g);
}
/* Đang chạy thẳng: nối cua cong (dir +1 trái, -1 phải), tâm ô góc cách gốc đoạn corner_mm, ra cua đi thẳng tiếp exit_mm
 * (từ tâm ô góc). Bộ phân xử trả chain_status ACCEPTED (-> ST_CURVE_ENTRY) / REFUSED (đoạn thẳng dừng ở tâm ô góc) */
static void     HW_ChainCurve(int8_t dir, float corner_mm, float exit_mm, bool wide, bool emg, bool force)
{
    MotionGoal_t g = { 0 };
    g.wide_arc       = wide ? 1U : 0U;
    g.emg_arc        = emg ? 1U : 0U;
    g.force_arc      = force ? 1U : 0U;
    g.target_dist_mm = corner_mm;
    g.exit_dist_mm   = exit_mm;
    g.turn_dir       = (dir > 0) ? (int8_t)-1 : (int8_t)1;     /* Đặc tả HSM: -1 trái, +1 phải */
    g.chain_straight = 1U;
    g_robot.chain_status = CHAIN_PENDING;
    Robot_SubmitMotionCmd(CMD_REQ_CURVE, &g);
}
/* Quay tại chỗ deg (dương = trái): |deg| > 135 = quay đầu */
static void     HW_Pivot(float deg)
{
    MotionGoal_t g = { 0 };
    g.target_angle_deg = deg;
    Robot_SubmitMotionCmd(((deg > 135.0f) || (deg < -135.0f)) ? CMD_REQ_PIVOT_180 : CMD_REQ_PIVOT_90, &g);
}
static const CurveSpec_t *HW_CurveSpec(CurveType_t type) { return Curve_GetSpec(type); }
static float    HW_CurveSpeed(CurveType_t type, uint8_t prof) { return Curve_SpecSpeed(type, prof); }
static float    HW_ProfDecel(uint8_t prof)               { return Motion_ProfileOf(prof)->decel_mms2; }
static bool     HW_SmoothCurveOn(void)                   { return FEAT_IS_ON(FEAT_SMOOTH_CURVE); }

/* =====================================================================================================
 * 3B. QUY HOẠCH ĐƯỜNG CHÉO & TRÌNH BIÊN DỊCH HÀNG ĐỢI run_queue[] CHO MODE 2 (09/12/2026)
 * =================================================================================================== */
enum
{
    EMODE_ORTHO  = 0U,   /* Vào qua trung điểm cạnh theo đúng pháp tuyến d (vuông góc) */
    EMODE_DIAG_L = 1U,   /* Vào qua trung điểm cạnh lệch +45 độ về phía Dir_Left(d) */
    EMODE_DIAG_R = 2U    /* Vào qua trung điểm cạnh lệch -45 độ về phía Dir_Right(d) */
};

enum
{
    EACT_ORTHO   = 0U,   /* Đi thẳng vuông góc 1 ô (180 mm) */
    EACT_SS90_L  = 1U,   /* Cua 90 trái 1 ô (CURVE_SS90, +1) */
    EACT_SS90_R  = 2U,   /* Cua 90 phải 1 ô (CURVE_SS90, -1) */
    EACT_SS90W_L = 3U,   /* Cua 90 rộng trái 3 ô (CURVE_SS90_WIDE, +1) */
    EACT_SS90W_R = 4U,   /* Cua 90 rộng phải 3 ô (CURVE_SS90_WIDE, -1) */
    EACT_SS180_L = 5U,   /* Quay chữ U 180 trái qua 2 ô (CURVE_SS180, +1) */
    EACT_SS180_R = 6U,   /* Quay chữ U 180 phải qua 2 ô (CURVE_SS180, -1) */
    EACT_SD45_L  = 7U,   /* Thẳng -> Chéo 45 trái qua 2 ô (CURVE_SD45, +1) */
    EACT_SD45_R  = 8U,   /* Thẳng -> Chéo 45 phải qua 2 ô (CURVE_SD45, -1) */
    EACT_SD135_L = 9U,   /* Thẳng -> Chéo 135 trái qua 2 ô (CURVE_SD135, +1) */
    EACT_SD135_R = 10U,  /* Thẳng -> Chéo 135 phải qua 2 ô (CURVE_SD135, -1) */
    EACT_DIAG    = 11U,  /* Đi thẳng chéo 1 bước (127.28 mm) */
    EACT_DS45    = 12U,  /* Chéo -> Thẳng 45 qua 2 ô (CURVE_DS45, dấu suy từ EMODE_DIAG_L/R) */
    EACT_DS135   = 13U,  /* Chéo -> Thẳng 135 qua 2 ô (CURVE_DS135, dấu suy từ EMODE_DIAG_L/R) */
    EACT_DD90    = 14U,  /* Chéo -> Chéo 90 qua 2 ô (CURVE_DD90, dấu suy từ EMODE_DIAG_L/R) */
    EACT_COUNT   = 15U,
    EACT_NONE    = 15U
};

static uint16_t Ed_State(uint8_t x, uint8_t y, uint8_t d, uint8_t m)
{
    return (uint16_t)((((((uint16_t)x * MAZE_SIZE) + (uint16_t)y) * 4U + (uint16_t)d) * 3U) + (uint16_t)m);
}

static void Ed_Unpack(uint16_t s, uint8_t *x, uint8_t *y, uint8_t *d, uint8_t *m)
{
    const uint16_t t = (uint16_t)(s / 3U);
    const uint16_t cell = (uint16_t)(t >> 2U);
    *m = (uint8_t)(s % 3U);
    *d = (uint8_t)(t & 3U);
    *x = (uint8_t)(cell / MAZE_SIZE);
    *y = (uint8_t)(cell % MAZE_SIZE);
}

static bool Ed_CanStep(uint8_t cx, uint8_t cy, uint8_t dir, uint8_t *nx, uint8_t *ny)
{
    bool ok = false;
    if (Map_CanPass(cx, cy, dir, false))
    {
        *nx = Cell_StepX(cx, dir, 1U);
        *ny = Cell_StepY(cy, dir, 1U);
        ok = true;
    }
    return ok;
}

/* Chuyển trạng thái tất định trên đồ thị cạnh cho cả 15 động tác. Trả false nếu vướng tường đã biết / sai góc vào */
static bool Ed_Step(uint16_t u, uint8_t act_id, MazePhase target_ph, uint16_t *v_out, uint8_t *cells_out)
{
    uint8_t x, y, d, m;
    uint8_t x1, y1, x2, y2, x3, y3;
    uint8_t dl, dr, db;
    bool    ok = false;

    Ed_Unpack(u, &x, &y, &d, &m);
    dl = Dir_Left(d);
    dr = Dir_Right(d);
    db = Dir_Back(d);

    if (m == EMODE_ORTHO)
    {
        switch (act_id)
        {
        case EACT_ORTHO:
            if (Ed_CanStep(x, y, d, &x1, &y1))
            {
                *v_out = Ed_State(x1, y1, d, EMODE_ORTHO);
                *cells_out = 1U;
                ok = true;
            }
            break;
        case EACT_SS90_L:
            if (Ed_CanStep(x, y, dl, &x1, &y1))
            {
                *v_out = Ed_State(x1, y1, dl, EMODE_ORTHO);
                *cells_out = 1U;
                ok = true;
            }
            break;
        case EACT_SS90_R:
            if (Ed_CanStep(x, y, dr, &x1, &y1))
            {
                *v_out = Ed_State(x1, y1, dr, EMODE_ORTHO);
                *cells_out = 1U;
                ok = true;
            }
            break;
        case EACT_SS90W_L:
            if ((MAZE_WIDE_TURN != 0) && Ed_CanStep(x, y, d, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) &&
                Ed_CanStep(x1, y1, dl, &x2, &y2) && (!Cell_IsTarget(x2, y2, target_ph)) && Ed_CanStep(x2, y2, dl, &x3, &y3))
            {
                *v_out = Ed_State(x3, y3, dl, EMODE_ORTHO);
                *cells_out = 3U;
                ok = true;
            }
            break;
        case EACT_SS90W_R:
            if ((MAZE_WIDE_TURN != 0) && Ed_CanStep(x, y, d, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) &&
                Ed_CanStep(x1, y1, dr, &x2, &y2) && (!Cell_IsTarget(x2, y2, target_ph)) && Ed_CanStep(x2, y2, dr, &x3, &y3))
            {
                *v_out = Ed_State(x3, y3, dr, EMODE_ORTHO);
                *cells_out = 3U;
                ok = true;
            }
            break;
        case EACT_SS180_L:
            if (Ed_CanStep(x, y, dl, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, db, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, db, EMODE_ORTHO);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_SS180_R:
            if (Ed_CanStep(x, y, dr, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, db, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, db, EMODE_ORTHO);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_SD45_L:
            if (Ed_CanStep(x, y, d, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, dl, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, dl, EMODE_DIAG_R);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_SD45_R:
            if (Ed_CanStep(x, y, d, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, dr, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, dr, EMODE_DIAG_L);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_SD135_L:
            if (Ed_CanStep(x, y, dl, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, db, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, db, EMODE_DIAG_R);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_SD135_R:
            if (Ed_CanStep(x, y, dr, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, db, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, db, EMODE_DIAG_L);
                *cells_out = 2U;
                ok = true;
            }
            break;
        default:
            break;
        }
    }
    else
    {
        const uint8_t side   = (m == EMODE_DIAG_L) ? dl : dr;
        const uint8_t opp_m  = (m == EMODE_DIAG_L) ? EMODE_DIAG_R : EMODE_DIAG_L;
        switch (act_id)
        {
        case EACT_DIAG:
            if (Ed_CanStep(x, y, side, &x1, &y1))
            {
                *v_out = Ed_State(x1, y1, side, opp_m);
                *cells_out = 1U;
                ok = true;
            }
            break;
        case EACT_DS45:
            if (Ed_CanStep(x, y, side, &x1, &y1) && Ed_CanStep(x1, y1, side, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, side, EMODE_ORTHO);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_DS135:
            if (Ed_CanStep(x, y, side, &x1, &y1) && Ed_CanStep(x1, y1, db, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, db, EMODE_ORTHO);
                *cells_out = 2U;
                ok = true;
            }
            break;
        case EACT_DD90:
            if (Ed_CanStep(x, y, side, &x1, &y1) && (!Cell_IsTarget(x1, y1, target_ph)) && Ed_CanStep(x1, y1, db, &x2, &y2))
            {
                *v_out = Ed_State(x2, y2, db, opp_m);
                *cells_out = 2U;
                ok = true;
            }
            break;
        default:
            break;
        }
    }
    return ok;
}

/* Bảng chi phí thời gian vật lý (đơn vị 0.5 ms) cho 15 động tác ở hồ sơ prof_idx và tốc độ thẳng vmax_mms */
static void Ed_BuildCostTable(uint16_t cost_tab[EACT_COUNT], uint8_t prof_idx, float vmax_mms)
{
    static const CurveType_t act_curve[EACT_COUNT] = {
        CURVE_SS90,      /* EACT_ORTHO (không dùng) */
        CURVE_SS90,      CURVE_SS90,
        CURVE_SS90_WIDE, CURVE_SS90_WIDE,
        CURVE_SS180,     CURVE_SS180,
        CURVE_SD45,      CURVE_SD45,
        CURVE_SD135,     CURVE_SD135,
        CURVE_SS90,      /* EACT_DIAG (không dùng) */
        CURVE_DS45,      CURVE_DS135,     CURVE_DD90
    };
    const float v0_cap = (prof_idx == MPROF_RUN_MAX) ? 1950.0f : 1750.0f;
    const float v0 = fmaxf(fminf(vmax_mms, v0_cap), 300.0f);  /* Vận tốc hành trình tham chiếu thực tế */
    const float ad = fmaxf(HW_ProfDecel(prof_idx), 1000.0f);
    uint8_t a;

    cost_tab[EACT_ORTHO] = (uint16_t)(2000.0f * (MAZE_CELL_MM / v0) + 0.5f);
    cost_tab[EACT_DIAG]  = (uint16_t)(2000.0f * (DIAG_STEP_MM / v0) + 0.5f);
    for (a = 1U; a < EACT_COUNT; a++)
    {
        if (a == EACT_DIAG)
        {
            continue;
        }
        {
            const CurveType_t ct = act_curve[a];
            const CurveSpec_t *sp = HW_CurveSpec(ct);
            const float vt = fmaxf(fminf(HW_CurveSpeed(ct, prof_idx), v0), 150.0f);
            float v_arc = vt;
            const float l_arc = 2.0f * sp->l_t_mm + sp->l_c_mm;
            if (ct == CURVE_SS90_WIDE)
            {
                v_arc = 0.84f * vt;   /* Bảng cv_vprof_wide: vào/ra 1000, giữa 700 -> TB ~840 mm/s */
            }
            else if (ct == CURVE_SS90)
            {
                v_arc = 0.88f * vt;   /* Bảng cv_vprof: vào/ra 676, giữa 538 -> TB ~595 mm/s */
            }
            {
                const float t_arc = l_arc / v_arc;
                const float t_pad = (sp->pre_mm + sp->post_mm) / v0;
                const float t_pen = ((v0 - vt) * (v0 - vt)) / (ad * v0);
                const float units = 2000.0f * (t_arc + t_pad + t_pen);
                cost_tab[a] = (units > 60000.0f) ? 60000U : (uint16_t)(units + 0.5f);
            }
        }
    }
}

/* Giải mã 1 động tác sang thông tin cung cua (trả false nếu là bước đi thẳng EACT_ORTHO / EACT_DIAG) */
static bool Ed_ActionCurveInfo(uint8_t act_id, uint8_t enter_mode, CurveType_t *ct_out, int8_t *dir_out, uint8_t *exit_diag_out)
{
    bool is_curve = true;
    const int8_t diag_dir = (enter_mode == EMODE_DIAG_L) ? (int8_t)1 : (int8_t)-1;
    switch (act_id)
    {
    case EACT_SS90_L:  *ct_out = CURVE_SS90;      *dir_out =  1; *exit_diag_out = 0U; break;
    case EACT_SS90_R:  *ct_out = CURVE_SS90;      *dir_out = -1; *exit_diag_out = 0U; break;
    case EACT_SS90W_L: *ct_out = CURVE_SS90_WIDE; *dir_out =  1; *exit_diag_out = 0U; break;
    case EACT_SS90W_R: *ct_out = CURVE_SS90_WIDE; *dir_out = -1; *exit_diag_out = 0U; break;
    case EACT_SS180_L: *ct_out = CURVE_SS180;     *dir_out =  1; *exit_diag_out = 0U; break;
    case EACT_SS180_R: *ct_out = CURVE_SS180;     *dir_out = -1; *exit_diag_out = 0U; break;
    case EACT_SD45_L:  *ct_out = CURVE_SD45;      *dir_out =  1; *exit_diag_out = 1U; break;
    case EACT_SD45_R:  *ct_out = CURVE_SD45;      *dir_out = -1; *exit_diag_out = 1U; break;
    case EACT_SD135_L: *ct_out = CURVE_SD135;     *dir_out =  1; *exit_diag_out = 1U; break;
    case EACT_SD135_R: *ct_out = CURVE_SD135;     *dir_out = -1; *exit_diag_out = 1U; break;
    case EACT_DS45:    *ct_out = CURVE_DS45;      *dir_out = diag_dir; *exit_diag_out = 0U; break;
    case EACT_DS135:   *ct_out = CURVE_DS135;     *dir_out = diag_dir; *exit_diag_out = 0U; break;
    case EACT_DD90:    *ct_out = CURVE_DD90;      *dir_out = diag_dir; *exit_diag_out = 1U; break;
    default:           is_curve = false; break;
    }
    return is_curve;
}

/* Duyệt ngược vận tốc (Backward Speed Pass) trên run_queue[0..rq_len-1] theo hồ sơ prof_idx */
static void RunQueue_FinalizeSpeeds(uint8_t prof_idx)
{
    const float a_dec = fmaxf(HW_ProfDecel(prof_idx), 1000.0f);
    float v_req = 0.0f;
    int16_t i;
    for (i = (int16_t)rq_len - 1; i >= 0; i--)
    {
        RunSeg_t *seg = &run_queue[i];
        if (seg->kind == (uint8_t)RSEG_ARC)
        {
            /* Kẹp tốc độ cung <= tốc độ đoạn phía sau còn cho phép (v_req): cung sau nối thẳng (pre + post = 0) hoặc đoạn
             * thẳng phía sau quá ngắn để hãm kịp. Bảng tốc độ cung RUN đối xứng (vào = ra) nên kẹp vào cũng kẹp luôn ra.
             * 13/12/2026: trước chỉ kẹp khi đoạn sau là cung -> sót đoạn thẳng 1.31 mm (đệm SD135 / DS135): DS135 -> SS180
             * ra cung 610 mm/s nhưng SS180 chỉ vào được 450 (hãm 1.31 mm chỉ xuống 463); SS90 -> SD135: 630 vào 610 */
            if ((i + 1 < (int16_t)rq_len) && (v_req > 0.0f))
            {
                seg->v_max_mms = fminf(seg->v_max_mms, v_req);
            }
            seg->v_end_mms = seg->v_max_mms;
            v_req = seg->v_max_mms;
        }
        else
        {
            const float ve = (seg->stop_end != 0U) ? 0.0f : v_req;
            const float v_allow = sqrtf((ve * ve) + (2.0f * a_dec * seg->dist_mm));
            seg->v_end_mms = ve;
            if ((i == 0) && (v_allow < seg->v_max_mms))
            {
                /* Đoạn xuất phát vẫn được đặt trần MAZE_RUN_SPEED_MMS; pid.c tự hãm theo v_end_mms */
            }
            v_req = fminf(seg->v_max_mms, v_allow);
        }
    }
}

/* 13/12/2026: mốc mắt trước cho đoạn thẳng ngay trước cung (pid.c FRONT_FIX_*). Chỉ cung đi trong ô (x, y) và ô bên cạnh
 * (SS90 / SS180 / SD135) và tường trước ô (x, y) theo hướng d đã biết là CÓ: số đọc mũi - tường lúc bắt đầu cung
 * = FRONT_FIX_EDGE_MM - pre_mm. SD45 / cung rộng đi thẳng sang ô trước: tường trước xa ngoài bảng mắt trước -> 0 */
static uint8_t RunQueue_FrontRef(CurveType_t ct, const CurveSpec_t *sp, uint8_t x, uint8_t y, uint8_t d, float straight_mm)
{
    uint8_t ref = 0U;
#if (FRONT_FIX_ENABLE != 0)
    if (((ct == CURVE_SS90) || (ct == CURVE_SS180) || (ct == CURVE_SD135)) && (straight_mm >= FRONT_FIX_MIN_STRAIGHT_MM) &&
        Map_IsKnown(x, y, d) && Map_HasWall(x, y, d))
    {
        ref = (uint8_t)(FRONT_FIX_EDGE_MM - sp->pre_mm + 0.5f);
    }
#else
    (void)ct; (void)sp; (void)x; (void)y; (void)d; (void)straight_mm;
#endif
    return ref;
}

/* In ngắn gọn chuỗi đoạn của run_queue[] ra UART để kiểm chứng ngay quỹ đạo MODE 2 (đi / về) */
static void RunQueue_PrintSummary(void)
{
    static const char *const cn[CURVE_COUNT] = { "SS90", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90", "SS90W" };
    char     line[176];
    uint16_t p = Str_Put(line, 0U, "[RQ] ");
    uint16_t i;
    for (i = 0U; (i < rq_len) && (p < (uint16_t)(sizeof(line) - 18U)); i++)
    {
        const RunSeg_t *s = &run_queue[i];
        if (i > 0U)
        {
            p = Str_Put(line, p, ",");
        }
        if (s->kind == (uint8_t)RSEG_ARC)
        {
            p = Str_Put(line, p, (s->curve_type < (uint8_t)CURVE_COUNT) ? cn[s->curve_type] : "ARC");
            p = Str_Put(line, p, (s->turn_dir > 0) ? "L" : "R");
        }
        else
        {
            p = Str_Put(line, p, (s->is_diag != 0U) ? "D" : "S");
            p = Str_PutU16(line, p, (s->dist_mm > 0.0f) ? (uint16_t)(s->dist_mm + 0.5f) : 0U);
        }
    }
    if (i < rq_len)
    {
        p = Str_Put(line, p, ",...");
    }
    Str_SendLine(line, p);
}

/* Biến chuỗi động tác act_seq[0..act_n-1] thành run_queue[] cho cả lượt đi SPEED_RUN lẫn lượt về RETURN.
 * from_back_wall = true: trục bánh đứng tại -BACK_FWD_MM (+36 mm từ cạnh sau ô (sx,sy)), u bắt đầu tại (sx,sy,sh,ORTHO)
 *                        -> cho phép vào ngay SD45 / SS90W từ ô xuất phát (pre_mm > 36 mm)!
 * from_back_wall = false: trục bánh ở tâm ô (sx,sy), u bắt đầu tại biên ra (sx+dx, sy+dy, sh, ORTHO), acc_dist = 90 mm */
static bool RunQueue_EmitFromActs(uint8_t sx, uint8_t sy, uint8_t sh, bool from_back_wall, MazePhase target_ph,
                                  uint8_t prof_idx, float vmax_mms, const uint8_t *act_seq, uint16_t act_n)
{
    uint16_t u;
    float    acc_dist;
    float    acc_edge_off;
    uint8_t  acc_diag = 0U;
    uint8_t  acc_cx = sx;
    uint8_t  acc_cy = sy;
    uint8_t  acc_ch = sh;
    uint16_t i;

    if (from_back_wall)
    {
        u            = Ed_State(sx, sy, sh, EMODE_ORTHO);
        acc_dist     = -((0.5f * MAZE_CELL_MM) - BACK_FWD_MM);  /* -36 mm: đã qua cạnh sau (sx,sy) được 36 mm */
        acc_edge_off = (0.5f * MAZE_CELL_MM) + BACK_FWD_MM;     /* +144 mm tới trung điểm biên phía trước của (sx,sy) */
        rq_stat_cells = 0U;
    }
    else
    {
        u            = Ed_State(Cell_StepX(sx, sh, 1U), Cell_StepY(sy, sh, 1U), sh, EMODE_ORTHO);
        acc_dist     = 0.5f * MAZE_CELL_MM;                     /* 90 mm từ tâm (sx,sy) tới biên ra */
        acc_edge_off = 0.5f * MAZE_CELL_MM;
        rq_stat_cells = 1U;
    }

    rq_len = 0U;
    rq_stat_straights = 0U;
    rq_stat_turns90 = 0U;
    rq_stat_uturns = 0U;

    for (i = 0U; i < act_n; i++)
    {
        const uint8_t a = act_seq[i];
        uint8_t  ux, uy, ud, um;
        uint16_t u_next = 0U;
        uint8_t  nc = 0U;
        CurveType_t ct = CURVE_SS90;
        int8_t   tdir = 1;
        uint8_t  exit_diag = 0U;

        Ed_Unpack(u, &ux, &uy, &ud, &um);
        if (!Ed_Step(u, a, target_ph, &u_next, &nc))
        {
            return false;
        }
        rq_stat_cells = (uint16_t)(rq_stat_cells + nc);

        if (!Ed_ActionCurveInfo(a, um, &ct, &tdir, &exit_diag))
        {
            /* Bước thẳng vuông góc (180 mm) hoặc chéo (127.28 mm): gộp vào bộ tích lũy hiện tại */
            acc_dist += (a == EACT_DIAG) ? DIAG_STEP_MM : MAZE_CELL_MM;
        }
        else
        {
            const CurveSpec_t *sp = HW_CurveSpec(ct);
            acc_dist += sp->pre_mm;
            if (acc_dist < -0.5f)
            {
                return false;
            }
            if (acc_dist >= 0.5f)
            {
                if (rq_len >= RUN_QUEUE_MAX) { return false; }
                run_queue[rq_len] = (RunSeg_t){
                    .kind             = (uint8_t)RSEG_STRAIGHT,
                    .curve_type       = 0U,
                    .turn_dir         = 0,
                    .is_diag          = acc_diag,
                    .stop_end         = 0U,
                    .cell_x           = acc_cx,
                    .cell_y           = acc_cy,
                    .heading_cardinal = acc_ch,
                    .front_ref_mm     = (acc_diag != 0U) ? 0U : RunQueue_FrontRef(ct, sp, ux, uy, ud, acc_dist),
                    .dist_mm          = acc_dist,
                    .edge_off_mm      = acc_edge_off,
                    .v_max_mms        = vmax_mms,
                    .v_end_mms        = 0.0f
                };
                rq_len++;
                rq_stat_straights++;
            }
            if (rq_len >= RUN_QUEUE_MAX) { return false; }
            run_queue[rq_len] = (RunSeg_t){
                .kind             = (uint8_t)RSEG_ARC,
                .curve_type       = (uint8_t)ct,
                .turn_dir         = tdir,
                .is_diag          = 0U,
                .stop_end         = 0U,
                .cell_x           = ux,
                .cell_y           = uy,
                .heading_cardinal = ud,
                .dist_mm          = (2.0f * sp->l_t_mm) + sp->l_c_mm,
                .edge_off_mm      = 0.0f,
                .v_max_mms        = fminf(HW_CurveSpeed(ct, prof_idx), vmax_mms),
                .v_end_mms        = 0.0f
            };
            rq_len++;
            if (ct == CURVE_SS180)
            {
                rq_stat_uturns++;
            }
            else
            {
                rq_stat_turns90++;
            }
            {
                uint8_t nx, ny, nd, nm;
                Ed_Unpack(u_next, &nx, &ny, &nd, &nm);
                acc_dist     = sp->post_mm;
                acc_edge_off = sp->post_mm;
                acc_diag     = exit_diag;
                acc_cx       = nx;
                acc_cy       = ny;
                acc_ch       = nd;
            }
        }
        u = u_next;
    }

    /* Trạng thái kết thúc phải vào ô đích của giai đoạn theo góc vuông góc EMODE_ORTHO để dừng đúng tâm ô */
    {
        uint8_t gx, gy, gd, gm;
        Ed_Unpack(u, &gx, &gy, &gd, &gm);
        if ((gm != EMODE_ORTHO) || (!Cell_IsTarget(gx, gy, target_ph)) || (rq_len >= RUN_QUEUE_MAX))
        {
            return false;
        }
#if (MAZE_GOAL_DEEP_RUN != 0)
        /* 16/12/2026 (MODE 2 SPEED_RUN): xuyên sâu qua các ô đích liên tiếp trống phía trước (vùng đích 2x2: +180 mm)
         * để không phải giảm tốc sớm trước cửa đích; dừng an toàn tại tâm ô đích sâu nhất (-MAZE_STOP_SHORT_MM nếu có tường hậu) */
        if (target_ph == MAZE_PHASE_SPEED_RUN)
        {
            uint8_t nx, ny;
            while (Ed_CanStep(gx, gy, gd, &nx, &ny) && Cell_IsGoal(nx, ny))
            {
                acc_dist += MAZE_CELL_MM;
                gx = nx;
                gy = ny;
                rq_stat_cells++;
            }
        }
#endif
        acc_dist += 0.5f * MAZE_CELL_MM;
#if (MAZE_GOAL_DEEP_RUN != 0)
        if (target_ph == MAZE_PHASE_SPEED_RUN)
        {
            if (Map_HasWall(gx, gy, gd))
            {
                if (acc_dist > (MAZE_STOP_SHORT_MM + 10.0f))
                {
                    acc_dist -= MAZE_STOP_SHORT_MM;
                }
            }
            else if (MAZE_GOAL_OPEN_EXTRA_MM > 0.0f)
            {
                acc_dist += MAZE_GOAL_OPEN_EXTRA_MM;
            }
        }
#endif
        run_queue[rq_len] = (RunSeg_t){
            .kind             = (uint8_t)RSEG_STRAIGHT,
            .curve_type       = 0U,
            .turn_dir         = 0,
            .is_diag          = 0U,
            .stop_end         = 1U,
            .cell_x           = gx,
            .cell_y           = gy,
            .heading_cardinal = gd,
            .dist_mm          = acc_dist,
            .edge_off_mm      = acc_edge_off,
            .v_max_mms        = vmax_mms,
            .v_end_mms        = 0.0f
        };
        rq_len++;
        rq_stat_straights++;
        rq_start_x   = sx;
        rq_start_y   = sy;
        rq_start_h   = sh;
        rq_from_back = from_back_wall;
        rq_goal_x    = gx;
        rq_goal_y    = gy;
        rq_goal_h    = gd;
    }
    RunQueue_FinalizeSpeeds(prof_idx);
    RunQueue_PrintSummary();
    return (rq_len > 0U);
}

#if (MAZE_WEIGHTED_PATH != 0)
/* Kiểm tra động tác hợp lệ tại nút xuất phát áp tường sau u_start = (sx, sy, sh, ORTHO):
 * chỉ cho các động tác có bước đầu đi thẳng theo sh và pre_mm > 36 mm (ORTHO, SD45_L/R, SS90W_L/R) */
static bool Ed_AllowedFromBackStart(uint8_t a)
{
    return (a == EACT_ORTHO) || (a == EACT_SD45_L) || (a == EACT_SD45_R) || (a == EACT_SS90W_L) || (a == EACT_SS90W_R);
}

/* Giai đoạn 2B: Tìm đường tối ưu thời gian trên đồ thị cạnh (Edge-Graph Dijkstra, 3072 trạng thái) cho cả lượt đi & về */
__attribute__((unused)) static bool Edge_Dijkstra_PlanEx(uint8_t sx, uint8_t sy, uint8_t sh, bool from_back_wall,
                                                         MazePhase target_ph, uint8_t prof_idx, float vmax_mms)
{
    uint16_t cost_tab[EACT_COUNT];
    uint8_t  act_rev[RUN_QUEUE_MAX];
    uint8_t  act_fwd[RUN_QUEUE_MAX];
    uint16_t u_goal = HEAP_POS_NONE;
    uint16_t u_start;
    uint16_t i;

    if (!Map_CanPass(sx, sy, sh, false))
    {
        return false;
    }
    Ed_BuildCostTable(cost_tab, prof_idx, vmax_mms);
    heap_mode = 1U;
    heap_sz   = 0U;
    for (i = 0U; i < ED_STATE_COUNT; i++)
    {
        ed_cost[i]  = DIST_INF;
        ed_back[i]  = HEAP_POS_NONE;
        heap_pos[i] = HEAP_POS_NONE;
    }

    u_start = from_back_wall
                  ? Ed_State(sx, sy, sh, EMODE_ORTHO)
                  : Ed_State(Cell_StepX(sx, sh, 1U), Cell_StepY(sy, sh, 1U), sh, EMODE_ORTHO);
    ed_cost[u_start] = 0U;
    Heap_PushOrDecrease(u_start);

    while (heap_sz > 0U)
    {
        const uint16_t u = Heap_Pop();
        const uint16_t c_u = ed_cost[u];
        uint8_t ux, uy, ud, um;
        uint8_t a;

        Ed_Unpack(u, &ux, &uy, &ud, &um);
        if ((um == EMODE_ORTHO) && Cell_IsTarget(ux, uy, target_ph))
        {
            u_goal = u;
            break;
        }
        for (a = 0U; a < EACT_COUNT; a++)
        {
            uint16_t v = 0U;
            uint8_t  nc = 0U;
            if (from_back_wall && (u == u_start) && (!Ed_AllowedFromBackStart(a)))
            {
                continue;
            }
            if (Ed_Step(u, a, target_ph, &v, &nc))
            {
                const uint32_t cand = (uint32_t)c_u + (uint32_t)cost_tab[a];
                if ((cand < (uint32_t)DIST_INF) && ((uint16_t)cand < ed_cost[v]))
                {
                    ed_cost[v] = (uint16_t)cand;
                    ed_back[v] = (uint16_t)((u << 4U) | ((uint16_t)a & 0x0FU));
                    Heap_PushOrDecrease(v);
                }
            }
        }
    }
    heap_mode = 0U;

    if (u_goal == HEAP_POS_NONE)
    {
        return false;
    }
    {
        uint16_t n = 0U;
        uint16_t cur = u_goal;
        while (cur != u_start)
        {
            const uint16_t bk = ed_back[cur];
            if ((bk == HEAP_POS_NONE) || (n >= RUN_QUEUE_MAX))
            {
                return false;
            }
            act_rev[n] = (uint8_t)(bk & 0x0FU);
            cur = (uint16_t)(bk >> 4U);
            n++;
        }
        for (i = 0U; i < n; i++)
        {
            act_fwd[i] = act_rev[n - 1U - i];
        }
        return RunQueue_EmitFromActs(sx, sy, sh, from_back_wall, target_ph, prof_idx, vmax_mms, act_fwd, n);
    }
}

__attribute__((unused)) static bool Edge_Dijkstra_Plan(void)
{
    return Edge_Dijkstra_PlanEx(0U, 0U, DIR_N, (MAZE_START_AT_BACK_WALL != 0),
                                MAZE_PHASE_SPEED_RUN, Maze_RunProfile(), run_speed_mms);
}
#endif

/* Giai đoạn 2A: Trình biên dịch trượt cửa sổ Path_CompileDiagonal từ đường đi vuông góc 4 hướng */
static bool Diag_MatchStep(uint16_t u, uint8_t act_id, uint16_t idx, uint16_t total,
                           const uint8_t *px, const uint8_t *py, const uint8_t *pd,
                           uint16_t *v_out, uint8_t *nc_out)
{
    uint16_t v = 0U;
    uint8_t  nc = 0U;
    if (Ed_Step(u, act_id, MAZE_PHASE_SPEED_RUN, &v, &nc) && ((uint16_t)(idx + nc) <= total))
    {
        uint8_t vx, vy, vd, vm;
        const uint16_t t_idx = (uint16_t)(idx + nc);
        Ed_Unpack(v, &vx, &vy, &vd, &vm);
        if ((vx == px[t_idx]) && (vy == py[t_idx]) && (vd == pd[t_idx - 1U]))
        {
            *v_out  = v;
            *nc_out = nc;
            return true;
        }
    }
    return false;
}

/* Kiểm tra từ trạng thái chéo u tại bước idx có thể đóng sạch về EMODE_ORTHO trước hoặc tại đích total không */
static bool Diag_CanCloseToOrtho(uint16_t u, uint16_t idx, uint16_t total,
                                 const uint8_t *px, const uint8_t *py, const uint8_t *pd)
{
    uint16_t cur_u = u;
    uint16_t cur_i = idx;
    while (cur_i < total)
    {
        uint16_t v = 0U;
        uint8_t  nc = 0U;
        if (Diag_MatchStep(cur_u, EACT_DS45, cur_i, total, px, py, pd, &v, &nc) ||
            Diag_MatchStep(cur_u, EACT_DS135, cur_i, total, px, py, pd, &v, &nc))
        {
            return true;
        }
        if (Diag_MatchStep(cur_u, EACT_DIAG, cur_i, total, px, py, pd, &v, &nc))
        {
            cur_u = v;
            cur_i = (uint16_t)(cur_i + nc);
        }
        else if (Diag_MatchStep(cur_u, EACT_DD90, cur_i, total, px, py, pd, &v, &nc))
        {
            cur_u = v;
            cur_i = (uint16_t)(cur_i + nc);
        }
        else
        {
            return false;
        }
    }
    return false;
}

__attribute__((unused)) static bool Path_CompileDiagonal(void)
{
    uint8_t  px[MAZE_CELLS];
    uint8_t  py[MAZE_CELLS];
    uint8_t  pd[MAZE_CELLS];
    uint8_t  act_seq[RUN_QUEUE_MAX];
    uint16_t m_steps = 0U;
    uint8_t  cx = 0U;
    uint8_t  cy = 0U;
    uint8_t  ch = DIR_N;

    Plan_EnsureDist(MAZE_PHASE_SPEED_RUN, false);
    px[0] = 0U;
    py[0] = 0U;
    while ((!Cell_IsGoal(cx, cy)) && (m_steps < (MAZE_CELLS - 1U)))
    {
        const uint8_t d = Plan_BestDir(cx, cy, ch, false);
        if ((d == DIR_NONE) || (!Map_CanPass(cx, cy, d, false)))
        {
            return false;
        }
        if ((m_steps == 0U) && (d != DIR_N))
        {
            return false;
        }
        pd[m_steps] = d;
        cx = Cell_StepX(cx, d, 1U);
        cy = Cell_StepY(cy, d, 1U);
        ch = d;
        m_steps++;
        px[m_steps] = cx;
        py[m_steps] = cy;
    }
    if ((m_steps < 1U) || (!Cell_IsGoal(cx, cy)))
    {
        return false;
    }

    /* Khi xuất phát áp tường sau (MAZE_START_AT_BACK_WALL = 1), bắt đầu từ u = (0,0,DIR_N,ORTHO), idx = 0 để mở khóa
     * vào SD45 / SS90W ngay từ ô xuất phát; ngược lại bắt đầu từ (0,1,DIR_N,ORTHO), idx = 1 */
    {
        const bool from_back = (MAZE_START_AT_BACK_WALL != 0);
        uint16_t u = from_back ? Ed_State(0U, 0U, DIR_N, EMODE_ORTHO) : Ed_State(0U, 1U, DIR_N, EMODE_ORTHO);
        uint16_t idx = from_back ? 0U : 1U;
        uint16_t act_n = 0U;

        while (idx < m_steps)
        {
            uint8_t  ux, uy, ud, um;
            uint16_t v = 0U;
            uint8_t  nc = 0U;
            uint8_t  chosen = EACT_NONE;

            if (act_n >= RUN_QUEUE_MAX) { return false; }
            Ed_Unpack(u, &ux, &uy, &ud, &um);

            if (from_back && (idx == 0U))
            {
                static const uint8_t start_diag[2]  = { EACT_SD45_L, EACT_SD45_R };
                static const uint8_t start_ortho[3] = { EACT_SS90W_L, EACT_SS90W_R, EACT_ORTHO };
                uint8_t k;
                for (k = 0U; (k < 2U) && (chosen == EACT_NONE); k++)
                {
                    if (Diag_MatchStep(u, start_diag[k], idx, m_steps, px, py, pd, &v, &nc) &&
                        Diag_CanCloseToOrtho(v, (uint16_t)(idx + nc), m_steps, px, py, pd))
                    {
                        chosen = start_diag[k];
                    }
                }
                for (k = 0U; (k < 3U) && (chosen == EACT_NONE); k++)
                {
                    if (Diag_MatchStep(u, start_ortho[k], idx, m_steps, px, py, pd, &v, &nc))
                    {
                        chosen = start_ortho[k];
                    }
                }
            }
            else if (um == EMODE_ORTHO)
            {
                static const uint8_t diag_entries[4] = { EACT_SD45_L, EACT_SD45_R, EACT_SD135_L, EACT_SD135_R };
                static const uint8_t ortho_moves[7]  = {
                    EACT_SS180_L, EACT_SS180_R, EACT_SS90W_L, EACT_SS90W_R, EACT_SS90_L, EACT_SS90_R, EACT_ORTHO
                };
                uint8_t k;
                for (k = 0U; (k < 4U) && (chosen == EACT_NONE); k++)
                {
                    if (Diag_MatchStep(u, diag_entries[k], idx, m_steps, px, py, pd, &v, &nc) &&
                        Diag_CanCloseToOrtho(v, (uint16_t)(idx + nc), m_steps, px, py, pd))
                    {
                        chosen = diag_entries[k];
                    }
                }
                for (k = 0U; (k < 7U) && (chosen == EACT_NONE); k++)
                {
                    if (Diag_MatchStep(u, ortho_moves[k], idx, m_steps, px, py, pd, &v, &nc))
                    {
                        chosen = ortho_moves[k];
                    }
                }
            }
            else
            {
                if (Diag_MatchStep(u, EACT_DD90, idx, m_steps, px, py, pd, &v, &nc) &&
                    Diag_CanCloseToOrtho(v, (uint16_t)(idx + nc), m_steps, px, py, pd))
                {
                    chosen = EACT_DD90;
                }
                else if (Diag_MatchStep(u, EACT_DIAG, idx, m_steps, px, py, pd, &v, &nc) &&
                         Diag_CanCloseToOrtho(v, (uint16_t)(idx + nc), m_steps, px, py, pd))
                {
                    chosen = EACT_DIAG;
                }
                else if (Diag_MatchStep(u, EACT_DS45, idx, m_steps, px, py, pd, &v, &nc))
                {
                    chosen = EACT_DS45;
                }
                else if (Diag_MatchStep(u, EACT_DS135, idx, m_steps, px, py, pd, &v, &nc))
                {
                    chosen = EACT_DS135;
                }
                else
                {
                    return false;
                }
            }
            if (chosen == EACT_NONE)
            {
                return false;
            }
            act_seq[act_n] = chosen;
            act_n++;
            u = v;
            idx = (uint16_t)(idx + nc);
        }
        return RunQueue_EmitFromActs(0U, 0U, DIR_N, from_back, MAZE_PHASE_SPEED_RUN, Maze_RunProfile(), run_speed_mms, act_seq, act_n);
    }
}

static void RunQueue_BuildReturn(void)
{
    rq_return_built = true;
    rq_ready        = false;
    rq_len          = 0U;
#if (MAZE_DIAG_SPEEDRUN != 0) && (MAZE_WEIGHTED_PATH != 0) && (MAZE_EDGE_DIJKSTRA != 0)
    if (HW_SmoothCurveOn())
    {
        rq_ready = Edge_Dijkstra_PlanEx(rob_x, rob_y, rob_h, at_back_wall, MAZE_PHASE_RETURN,
                                        MPROF_SEARCH, MAZE_RETURN_SPEED_MMS);
        if (rq_ready)
        {
            HW_Print("MODE 2 QUAY VE: Edge-Graph Dijkstra\r\n");
        }
        else
        {
            HW_Print("MODE 2 QUAY VE: du phong Flood_Fill 3D\r\n");
        }
    }
#endif
}

static void RunQueue_Build(void)
{
    rq_ready     = false;
    rq_len       = 0U;
    rq_algo_used = MAZE_M2_ALGO_FLOOD3D;
#if (MAZE_DIAG_SPEEDRUN != 0)
    if (HW_SmoothCurveOn() && (rq_algo_req != MAZE_M2_ALGO_FLOOD3D))
    {
        if (rq_algo_req == MAZE_M2_ALGO_DIJKSTRA)
        {
#if (MAZE_WEIGHTED_PATH != 0) && (MAZE_EDGE_DIJKSTRA != 0)
            rq_ready = Edge_Dijkstra_Plan();
            if (rq_ready)
            {
                rq_algo_used = MAZE_M2_ALGO_DIJKSTRA;
            }
#endif
        }
        if (!rq_ready)
        {
            rq_ready = Path_CompileDiagonal();
            if (rq_ready)
            {
                rq_algo_used = MAZE_M2_ALGO_COMPILE;
            }
        }
    }
#endif
}

void Maze_SetSpeedRunAlgo(uint8_t algo)
{
    if ((algo >= MAZE_M2_ALGO_DIJKSTRA) && (algo <= MAZE_M2_ALGO_FLOOD3D))
    {
        rq_algo_req = algo;
    }
    else
    {
        rq_algo_req = MAZE_M2_ALGO_DIJKSTRA;
    }
}

uint8_t Maze_GetSpeedRunAlgoUsed(void)
{
    return rq_algo_used;
}

void Maze_SetSpeedRunSpeed(float speed_mms)
{
    if ((speed_mms >= 400.0f) && (speed_mms <= 3000.0f))
    {
        run_speed_mms = speed_mms;
    }
    else
    {
        run_speed_mms = MAZE_RUN_SPEED_MMS;
    }
}

float Maze_GetSpeedRunSpeed(void)
{
    return run_speed_mms;
}

void Maze_SetSpeedRunTier(uint8_t tier)
{
    run_tier = (tier == MAZE_M2_TIER_MAX) ? MAZE_M2_TIER_MAX : MAZE_M2_TIER_STABLE;
}

uint8_t Maze_GetSpeedRunTier(void)
{
    return run_tier;
}

uint16_t Maze_GetRunQueueLen(void)
{
    return rq_len;
}

const RunSeg_t *Maze_GetRunSeg(uint16_t idx)
{
    return (idx < rq_len) ? &run_queue[idx] : (const RunSeg_t *)0;
}

/* =====================================================================================================
 * 4. ĐIỀU PHỐI (không chặn, không có máy trạng thái riêng): HSM gọi
 *    Maze_OnEnterDecide       - mỗi lần vào ST_RUN_DECIDE: chốt kết quả lệnh trước, flood fill, gửi lệnh tiếp
 *    Maze_SenseWalls_OnStraight - mỗi vòng lặp lúc đang chạy thẳng / cua: đọc tường, kéo dài / rút ngắn, nối cua
 *    Maze_OnPauseRecordPose   - vào ST_PAUSE_SAVE: chốt ô hiện tại theo quãng đã đi
 * =================================================================================================== */
/* Khám phá: tường chưa biết coi như mở. Chạy nhanh / quay về: chỉ đi qua cạnh đã biết là mở */
static bool Phase_Optimistic(MazePhase ph)
{
    return (ph == MAZE_PHASE_SEARCH_GOAL) || (ph == MAZE_PHASE_SEARCH_START);
}
static float Phase_Speed(MazePhase ph)
{
    float v = MAZE_SEARCH_SPEED_MMS;
    if (ph == MAZE_PHASE_SPEED_RUN)
    {
        v = run_speed_mms;
    }
    else if (ph == MAZE_PHASE_RETURN)
    {
        v = MAZE_RETURN_SPEED_MMS;
    }
    else
    {
        /* Khám phá */
    }
    return v;
}

/* Tới ô đích của giai đoạn: chuyển giai đoạn.
 * Khám phá về tới xuất phát: so đường ngắn nhất CHỈ qua cạnh đã biết với đường lạc quan (cạnh chưa biết coi như mở).
 * Bằng nhau = đường đã biết chắc chắn ngắn nhất -> xong MODE 1 (DONE); chưa bằng -> khám phá thêm vòng nữa (tối đa
 * MAZE_MAX_ROUNDS). Chạy nhanh tới đích / quay về tới xuất phát -> DONE */
static void Phase_Advance(void)
{
    done_from = maze_phase;
    switch (maze_phase)
    {
    case MAZE_PHASE_SEARCH_GOAL:
        maze_phase = MAZE_PHASE_SEARCH_START;
        break;
    case MAZE_PHASE_SEARCH_START:
    {
        const uint16_t known = Plan_PathLength(false);
        const uint16_t optim = Plan_PathLength(true);
        maze_stats.rounds++;
        if ((known != DIST_INF) && ((known == optim) || (maze_stats.rounds >= MAZE_MAX_ROUNDS)))
        {
            maze_phase = MAZE_PHASE_DONE;
        }
        else
        {
            maze_phase = MAZE_PHASE_SEARCH_GOAL;
        }
        break;
    }
    case MAZE_PHASE_SPEED_RUN:
    case MAZE_PHASE_RETURN:
        maze_phase = MAZE_PHASE_DONE;
        break;
    default:
        break;
    }
}

/* Đọc tường ô thứ k của đoạn thẳng. Gọi khi trục bánh còn cách tâm ô k MAZE_SENSE_BEFORE_MM:
 * mắt bên -> vách trái / phải của ô k, mắt trước (từ xa) -> tường phía trước của ô k */
static void Straight_SenseCell(uint8_t k)
{
    const uint8_t x = Cell_StepX(st_x0, st_h, k);
    const uint8_t y = Cell_StepY(st_y0, st_h, k);
    bool          wl;
    bool          wr;
    /* 11/12/2026: vách bên theo bộ theo dõi theo quãng đường (phân biệt cột đơn lẻ / vách thật, chốt trước điểm đọc).
     * Không đủ dữ liệu (ô 1 ngay sau cua nối: xe ra cung đã qua cửa sổ của ô này, tia đang ở giữa vách cách 2 cột > 70 mm)
     * -> đọc trực tiếp trung vị 3 mẫu, giữ nguyên cửa sổ nối cua */
    if (!HW_SideWallHold(k, &wl, &wr))
    {
        wl = HW_LeftWallMed();
        wr = HW_RightWallMed();
    }
    Map_SetEdge(x, y, Dir_Left(st_h), wl, false);
    Map_SetEdge(x, y, Dir_Right(st_h), wr, false);
    Map_SetEdge(x, y, st_h, HW_FrontMM() < MAZE_FRONT_FAR_MM, false);
    Rec_Cell(x, y);
}
/* Đủ MAZE_ALIGN_EVERY_TURNS lần rẽ từ lần lùi ép tường gần nhất (không tính lúc chạy nhanh tới đích, xem solving_maze.h) */
static bool Align_Due(void)
{
    return (MAZE_ALIGN_EVERY_TURNS > 0U) && (turns_since_align >= MAZE_ALIGN_EVERY_TURNS) &&
           ((MAZE_ALIGN_TURNS_IN_SPEED_RUN != 0) || (maze_phase != MAZE_PHASE_SPEED_RUN));
}
/* Kiểm tra tại ô góc (corner_x, corner_y) khi xe đang đi hướng h: có phải sẽ rẽ 90 độ (trái/phải) hay không */
static uint8_t Plan_CornerTurnDir(uint8_t corner_x, uint8_t corner_y, uint8_t h, MazePhase ph, bool opt)
{
    uint8_t turn_d = DIR_NONE;
    if (!Cell_IsTarget(corner_x, corner_y, ph))
    {
        const uint8_t next_d = Plan_BestDir(corner_x, corner_y, h, opt);
        if (next_d != DIR_NONE)
        {
            const uint8_t rel = (uint8_t)((next_d + 4U - h) & 3U);
            if ((rel == REL_LEFT) || (rel == REL_RIGHT))
            {
                turn_d = next_d;
            }
        }
    }
    return turn_d;
}
/* Khám phá, kế hoạch đi thẳng qua ô (x,y) theo hướng h: còn phải rẽ ở ô đó được không -> chỉ khi chưa biết tường TRƯỚC.
 * Tường chưa biết coi như mở: đọc thấy vách bên chỉ làm khoảng cách tăng ở những đường đi QUA ô này, mà ô phía trước gần
 * đích hơn ô này nên đường của nó không qua đây -> đi thẳng vẫn tốt nhất. Chỉ thấy tường trước mới buộc rẽ / quay đầu */
static bool Cell_Undecided(uint8_t x, uint8_t y, uint8_t h)
{
    return !Map_IsKnown(x, y, h);
}

/* ĐIỂM HÃM của đoạn đang chạy (sau Flood_Fill; đã đọc tới ô k, đích hiện tại = ô want): tìm ô đầu tiên trong
 * k+1..want có thể phải rẽ ở đó - ô cuối kế hoạch là ô rẽ, hoặc (khám phá) ô chưa biết tường trước. Tới ĐIỂM ĐỌC của ô đó
 * xe phải chạy đúng tốc độ vào cua: đọc xong mà phải rẽ thì cua cong được ngay, không dừng. Không có ô nào: bỏ điểm
 * hãm (đích là ô dừng: đích / quay đầu, hãm theo quãng còn lại như cũ). Kết quả vào st_slow_mm / st_slow_v, gửi cùng
 * lệnh đoạn thẳng (Straight_Send).
 * Ô đó gần hơn MAZE_FAST_MIN_CELLS ô mà xe không nhanh hơn tốc độ vào cua: giữ đều tốc độ vào cua (tăng tốc rồi hãm
 * lại trong 1 ô chỉ làm xe khựng theo từng ô, gần như không nhanh hơn) */
static bool Turn_Wide(uint8_t k, uint8_t d);
/* 12/12/2026: dò map tới ô đích (x, y) mà không dừng (MAZE_EXPLORE_NO_STOP_TURN) */
static bool Explore_PassGoal(uint8_t x, uint8_t y)
{
#if (MAZE_EXPLORE_NO_STOP_TURN != 0)
    return (maze_phase == MAZE_PHASE_SEARCH_GOAL) && Cell_IsTarget(x, y, maze_phase);
#else
    (void)x;
    (void)y;
    return false;
#endif
}
static void Straight_SetSlow(uint8_t k, uint8_t want)
{
    const bool  opt = Phase_Optimistic(maze_phase);
    float       vt = HW_TurnSpeed(st_speed);
    /* Điểm hãm: đầu cung (cung thường D ~81.8 mm / cung rộng). 12/12/2026: trước là điểm đọc MAZE_SENSE_BEFORE_MM; điểm
     * đọc dời ra 130 mm nên từ điểm đọc còn 48 mm để hãm về tốc độ vào cua sau khi quyết định rẽ (Motion_ChainCurve kiểm
     * đúng đường hãm này) */
    float       slow_before = HW_CurveD();
    uint8_t     j = (uint8_t)(k + 1U);
    bool        found = false;
    while ((!found) && (j <= want))
    {
        const uint8_t x = Cell_StepX(st_x0, st_h, j);
        const uint8_t y = Cell_StepY(st_y0, st_h, j);
        if (j == want)
        {
            uint8_t td;
#if (MAZE_WEIGHTED_PATH != 0)
            if ((st_end_dir == Dir_Left(st_h)) || (st_end_dir == Dir_Right(st_h)))
            {
                td = st_end_dir;
            }
            else if (st_end_dir == DIR_NONE)
            {
                td = Plan_CornerTurnDir(x, y, st_h, maze_phase, opt);
            }
            else
            {
                td = DIR_NONE;
            }
#else
            td = Plan_CornerTurnDir(x, y, st_h, maze_phase, opt);
#endif
            found = (td != DIR_NONE) || Explore_PassGoal(x, y);   /* Đích khi dò: có thể rẽ ngay ở đó */
            if (found && Turn_Wide(j, td))
            {
                vt = HW_WideTurnSpeed(st_speed);       /* Rẽ bằng cung rộng: tới đầu cung đúng tốc độ vào cung rộng */
                slow_before = HW_WideD();
            }
        }
        else
        {
            found = opt && Cell_Undecided(x, y, st_h);
        }
        if (!found)
        {
            j++;
        }
    }
    if (!found)
    {
        j = want;                                          /* Ô dừng cũng không đáng tăng tốc nếu quá gần */
    }
    if (((uint8_t)(j - k) < MAZE_FAST_MIN_CELLS) && (HW_Speed() <= (vt + 5.0f)))
    {
        st_slow_mm = 0.0f;                                 /* Gần: giữ đều tốc độ vào cua ngay từ bây giờ */
        st_slow_v  = vt;
    }
    else if (found)
    {
        st_slow_mm = ((float)j * MAZE_CELL_MM) - slow_before;
        st_slow_v  = vt;
    }
    else
    {
        st_slow_mm = 0.0f;                                 /* Chỉ hãm dừng ở đích đoạn (hãm theo quãng còn lại) */
        st_slow_v  = 0.0f;
    }
}
/* Gửi đoạn thẳng hiện tại (đích st_cells + điểm hãm): bắt đầu (ST_RUN_DECIDE) hoặc cập nhật (đang chạy thẳng).
 * Ô đích có tường trước đã biết: dừng sớm MAZE_STOP_SHORT_MM (quay tại chỗ sau đó còn chỗ, xem solving_maze.h) */
static void Straight_Send(void)
{
    const uint8_t x = Cell_StepX(st_x0, st_h, st_cells);
    const uint8_t y = Cell_StepY(st_y0, st_h, st_cells);
    float dist = (float)st_cells * MAZE_CELL_MM;
    if ((st_cells > 0U) && Map_HasWall(x, y, st_h))
    {
        dist -= MAZE_STOP_SHORT_MM;
    }
    HW_Straight(dist, st_speed, st_slow_mm, st_slow_v, st_start_off);
    st_start_off = 0.0f;                /* Chỉ lệnh bắt đầu đoạn mang start_off (các lệnh cập nhật sau bộ phân xử bỏ qua) */
}

/* Bắt đầu đoạn thẳng n ô từ tâm ô hiện tại (sau Flood_Fill). Rẽ 90 độ ở cuối đoạn không phải dừng: tới điểm đọc của ô
 * đó (Straight_Replan) xe nối cua cong luôn */
/* Kéo dài thêm đoạn thẳng 4 hướng xuyên sâu vào vùng đích 2x2 khi MODE 2 SPEED_RUN (Algo 3 Flood3D) */
static uint8_t Plan_ExtendGoalCells(uint8_t x0, uint8_t y0, uint8_t h, uint8_t n, MazePhase ph)
{
#if (MAZE_GOAL_DEEP_RUN != 0)
    if ((ph == MAZE_PHASE_SPEED_RUN) && (n >= 1U))
    {
        uint8_t cx = Cell_StepX(x0, h, n);
        uint8_t cy = Cell_StepY(y0, h, n);
        if (Cell_IsGoal(cx, cy))
        {
            uint8_t nx, ny;
            while (Ed_CanStep(cx, cy, h, &nx, &ny) && Cell_IsGoal(nx, ny))
            {
                cx = nx;
                cy = ny;
                n++;
            }
        }
    }
#else
    (void)x0;
    (void)y0;
    (void)h;
    (void)ph;
#endif
    return n;
}

static void Straight_Start(uint8_t n)
{
    n = Plan_ExtendGoalCells(rob_x, rob_y, rob_h, n, maze_phase);
    st_x0 = rob_x;
    st_y0 = rob_y;
    st_h = rob_h;
    st_cells = n;
    st_sensed = 0U;
#if (MAZE_WEIGHTED_PATH != 0)
    st_end_dir = w_end_dir[st_x0][st_y0][st_h];
#endif
    st_curving = false;
    st_after_curve = false;
    st_chain_refused = false;
    st_nc_why = NC_PLAN;
    wide_block_k = -1;
    st_speed = Phase_Speed(maze_phase);
    act = ACT_STRAIGHT;
    maze_report = MAZE_STATE_MOVE_STRAIGHT;
    maze_stats.straights++;
    Straight_SetSlow(0U, n);
    Straight_Send();
}

/* Rẽ ở ô k của đoạn đang chạy theo hướng d bằng CUNG RỘNG được không (solving_maze.h MAZE_WIDE_TURN): chỉ khi chạy nhanh,
 * k >= 2 (đầu cung rộng cách tâm ô góc 128.6 mm phải sau gốc đoạn / sau cung trước) và sau góc còn >= 2 ô thẳng (cung rộng
 * ra cách tâm ô góc 128.6 mm, cua kế tiếp phải còn chỗ). Cần Flood_Fill hiện hành */
static bool Turn_Wide(uint8_t k, uint8_t d)
{
    bool ok = false;
#if (MAZE_WIDE_TURN != 0)
    if ((maze_phase == MAZE_PHASE_SPEED_RUN) && (k >= 2U) && ((int16_t)k != wide_block_k) && (d != DIR_NONE))
    {
        const uint8_t cx = Cell_StepX(st_x0, st_h, k);
        const uint8_t cy = Cell_StepY(st_y0, st_h, k);
        ok = (Plan_StraightCells(cx, cy, d, maze_phase, Phase_Optimistic(maze_phase)) >= 2U);
    }
#else
    (void)k;
    (void)d;
#endif
    return ok;
}

/* Đang chạy, vừa đọc ô k và kế hoạch rẽ sang hướng d ở ô k: gửi lệnh nối cua cong (xe không dừng). Đoạn sau cua đi tiếp
 * theo kế hoạch hiện tại từ ô góc (tới điểm đọc của ô đầu tiên sau cua sẽ tính lại). false: sau cua không có ô nào.
 * wide: cung rộng (gửi từ điểm đọc của ô TRƯỚC ô góc).
 * 12/12/2026: ô góc là ô 1 của đoạn bắt đầu từ điểm ra cung của cua nối (xe đã qua điểm đọc, không còn quãng chuẩn bị)
 * -> cua khẩn cấp (đầu cung = điểm ra cung trước, pid.h CURVE_EMG_*) */
static bool Straight_ChainTurn(uint8_t k, uint8_t d, bool wide)
{
    const uint8_t cx = Cell_StepX(st_x0, st_h, k);
    const uint8_t cy = Cell_StepY(st_y0, st_h, k);
    const uint8_t m = Plan_ExtendGoalCells(cx, cy, d,
                                           Plan_StraightCells(cx, cy, d, maze_phase, Phase_Optimistic(maze_phase)),
                                           maze_phase);
    const int8_t  dir = (d == Dir_Left(st_h)) ? 1 : -1;
    bool          ok = false;
    if (m >= 1U)
    {
        ch_exits = HW_CurveExits();     /* Đọc TRƯỚC khi gửi: cua chưa thể ra cung trước lúc này */
        st_curving = true;
        ch_k = k;
        ch_h = d;
        ch_cells = m;
        ch_counted = false;
        ch_wide = wide;
        HW_ChainCurve(dir, (float)k * MAZE_CELL_MM, (float)m * MAZE_CELL_MM, wide,
                      (!wide) && (k == 1U) && st_after_curve,
                      (MAZE_EXPLORE_FORCE_CURVE != 0) && Phase_Optimistic(maze_phase));   /* Dò map: không từ chối vì tốc độ */
        ok = true;
    }
    return ok;
}

/* Đã biết tường ô k: tính lại từ ô k - XE KHÔNG DỪNG.
 *   từ ô k còn đi thẳng được m ô -> đích = tâm ô k + m (kéo dài: xe chạy tiếp không giảm tốc)
 *   phải rẽ trái / phải ở ô k -> nối cua cong (tới đây xe đã ở tốc độ vào cua nhờ điểm hãm)
 *   ô k là đích / phải quay đầu -> đích = tâm ô k (còn MAZE_SENSE_BEFORE_MM để hãm), dừng ở đó */
static void Straight_Replan(uint8_t k)
{
    const uint8_t x = Cell_StepX(st_x0, st_h, k);
    const uint8_t y = Cell_StepY(st_y0, st_h, k);
    if (Explore_PassGoal(x, y))
    {
        /* 12/12/2026: dò map đọc tới ô đích - đổi giai đoạn ngay (về xuất phát), tính tiếp không dừng; lưu Flash hoãn */
        Phase_Advance();
        save_pending = true;
        plan_dirty = true;
    }
    const bool    opt = Phase_Optimistic(maze_phase);
    uint8_t       want = k;
    st_nc_why = NC_PLAN;
#if (MAZE_WEIGHTED_PATH != 0)
    const bool    had_dirty = plan_dirty;
    Flood_Fill(maze_phase, opt);
    if (Align_Due() && Map_IsKnown(x, y, st_h) && Map_HasWall(x, y, st_h))
    {
        /* Đủ số lần rẽ, ô k có tường trước: dừng ở tâm ô k (không cua) để lùi ép tường căn lại (Decide) */
        st_nc_why = NC_ALIGN;
    }
    else if ((!had_dirty) && (k < st_cells))
    {
        /* Không có tường mới giữa đoạn thẳng hàm lõm: giữ nguyên want = st_cells */
        want = st_cells;
        if (want == (uint8_t)(k + 1U))
        {
            const uint8_t d2 = ((st_end_dir == Dir_Left(st_h)) || (st_end_dir == Dir_Right(st_h)))
                               ? st_end_dir : DIR_NONE;
            if (Turn_Wide(want, d2) && Straight_ChainTurn(want, d2, true))
            {
                st_cells = want;
                return;
            }
        }
    }
    else if ((!had_dirty) && (k == st_cells))
    {
        if (!Cell_IsTarget(x, y, maze_phase))
        {
            const uint8_t d = (st_end_dir != DIR_NONE) ? st_end_dir : Plan_BestDir(x, y, st_h, opt);
            if ((d == Dir_Left(st_h)) || (d == Dir_Right(st_h)))
            {
                if (Straight_ChainTurn(k, d, false))
                {
                    return;
                }
                st_nc_why = NC_M0;
            }
            else if (d == st_h)
            {
                want = (uint8_t)(k + Plan_ExtendGoalCells(x, y, st_h, Plan_StraightCells(x, y, st_h, maze_phase, opt), maze_phase));
                st_end_dir = w_end_dir[x][y][st_h];
            }
            else
            {
                /* Quay đầu / hết đường: dừng ở tâm ô k */
            }
        }
    }
    else if (!Cell_IsTarget(x, y, maze_phase))
    {
        const uint8_t d = Plan_BestDir(x, y, st_h, opt);
        if (d == st_h)
        {
            want = (uint8_t)(k + Plan_ExtendGoalCells(x, y, st_h, Plan_StraightCells(x, y, st_h, maze_phase, opt), maze_phase));
            st_end_dir = w_end_dir[x][y][st_h];
            if (want == (uint8_t)(k + 1U))
            {
                const uint8_t d2 = ((st_end_dir == Dir_Left(st_h)) || (st_end_dir == Dir_Right(st_h)))
                                   ? st_end_dir : DIR_NONE;
                if (Turn_Wide(want, d2) && Straight_ChainTurn(want, d2, true))
                {
                    st_cells = want;
                    return;
                }
            }
        }
        else if ((d == Dir_Left(st_h)) || (d == Dir_Right(st_h)))
        {
            if (Straight_ChainTurn(k, d, false))
            {
                return;
            }
            st_nc_why = NC_M0;
        }
        else
        {
            /* Quay đầu / hết đường: dừng ở tâm ô k */
        }
    }
    else
    {
        /* Ô k là đích: dừng ở tâm ô k */
    }
#else
    Plan_EnsureDist(maze_phase, opt);
    if (Align_Due() && Map_IsKnown(x, y, st_h) && Map_HasWall(x, y, st_h))
    {
        /* Đủ số lần rẽ, ô k có tường trước: dừng ở tâm ô k (không cua) để lùi ép tường căn lại (Decide) */
        st_nc_why = NC_ALIGN;
    }
    else if (!Cell_IsTarget(x, y, maze_phase))
    {
        const uint8_t d = Plan_BestDir(x, y, st_h, opt);
        if (d == st_h)
        {
            want = (uint8_t)(k + Plan_StraightCells(x, y, st_h, maze_phase, opt));
            if (want == (uint8_t)(k + 1U))
            {
                /* Chạy nhanh: rẽ ở ô kế tiếp bằng cung rộng -> nối cua ngay từ điểm đọc này (đầu cung rộng 128.6 mm trước tâm
                 * ô góc, đã qua điểm đọc của chính ô góc) */
                const uint8_t nx = Cell_StepX(st_x0, st_h, want);
                const uint8_t ny = Cell_StepY(st_y0, st_h, want);
                const uint8_t d2 = Plan_CornerTurnDir(nx, ny, st_h, maze_phase, opt);
                if (Turn_Wide(want, d2) && Straight_ChainTurn(want, d2, true))
                {
                    st_cells = want;
                    return;
                }
            }
        }
        else if ((d == Dir_Left(st_h)) || (d == Dir_Right(st_h)))
        {
            if (Straight_ChainTurn(k, d, false))
            {
                return;                 /* Không kịp cua: bộ phân xử tự đặt đích = tâm ô góc (CHAIN_REFUSED) */
            }
            st_nc_why = NC_M0;
        }
        else
        {
            /* Quay đầu / hết đường: dừng ở tâm ô k */
        }
    }
    else
    {
        /* Ô k là đích: dừng ở tâm ô k */
    }
#endif
    if (want > st_cells)      { maze_stats.extends++; }
    else if (want < st_cells) { maze_stats.shortens++; }
    else                      { /* Giữ đích */ }
    st_cells = want;
    Straight_SetSlow(k, want);
    Straight_Send();
}

/* Ô hiện tại theo quãng đã đi của đoạn thẳng (làm tròn tới tâm ô gần nhất) */
static void Straight_SetPosition(float traveled)
{
    float   cells_f = (traveled / MAZE_CELL_MM) + 0.5f;
    uint8_t k;
    if (cells_f < 0.0f)
    {
        cells_f = 0.0f;
    }
    k = (uint8_t)cells_f;
    if (k > st_cells)
    {
        k = st_cells;
    }
    rob_x = Cell_StepX(st_x0, st_h, k);
    rob_y = Cell_StepY(st_y0, st_h, k);
    rob_h = st_h;
    maze_stats.cells = (uint16_t)(maze_stats.cells + k);
    if (maze_phase == MAZE_PHASE_SPEED_RUN)
    {
        maze_stats.run_cells = (uint16_t)(maze_stats.run_cells + k);
    }
}

/* Cua nối vừa ra khỏi cung (bộ phân xử đã nạp đoạn thẳng theo hướng mới, gốc quãng đường = tâm ô góc): đoạn thẳng
 * mới bắt đầu từ ô góc, xe vẫn chạy. Ô góc đã đọc đủ tường lúc vào cua. send: gửi điểm hãm mới (chỉ khi xe còn chạy) */
static void Straight_FromCorner(bool send)
{
    const uint8_t cx = Cell_StepX(st_x0, st_h, ch_k);
    const uint8_t cy = Cell_StepY(st_y0, st_h, ch_k);
    maze_stats.cells = (uint16_t)(maze_stats.cells + ch_k);
    if (maze_phase == MAZE_PHASE_SPEED_RUN)
    {
        maze_stats.run_cells = (uint16_t)(maze_stats.run_cells + ch_k);
    }
    if (!Phase_ReadOnlyMap(maze_phase))
    {
        Map_SetEdge(cx, cy, ch_h, false, false);        /* Vừa đi qua: cạnh phía rẽ của ô góc mở */
    }
    st_x0 = cx;
    st_y0 = cy;
    st_h = ch_h;
    wide_block_k = -1;
    rob_x = cx;
    rob_y = cy;
    rob_h = ch_h;
    st_cells = ch_cells;
    st_sensed = 0U;
    st_curving = false;
    st_after_curve = send;              /* Đang chạy tiếp sau cua (send = false: xe đã dừng) */
    st_chain_refused = false;
    st_nc_why = NC_PLAN;
    maze_stats.straights++;
    Plan_EnsureDist(maze_phase, Phase_Optimistic(maze_phase));
#if (MAZE_WEIGHTED_PATH != 0)
    st_end_dir = w_end_dir[st_x0][st_y0][st_h];
#endif
    Straight_SetSlow(0U, st_cells);
    if (send)
    {
        Straight_Send();
    }
}

/* Đang cua mà dừng / bị ngắt (nhấc xe, tường trước): vị trí theo quãng đã đi của đoạn vào cua. Trước tâm ô góc:
 * làm tròn như đi thẳng (hướng cũ); qua tâm ô góc (đã quay quá nửa): ô góc, hướng mới */
static void Curve_SetPosition(float traveled)
{
    st_cells = ch_k;
    if (traveled < ((float)ch_k * MAZE_CELL_MM))
    {
        Straight_SetPosition(traveled);
    }
    else
    {
        Straight_SetPosition((float)ch_k * MAZE_CELL_MM);
        rob_h = ch_h;
    }
    st_curving = false;
}

/* Đoạn thẳng (có thể kèm cua nối) đã kết thúc, xe đứng yên: cập nhật ô hiện tại theo kết quả.
 * Trả false khi MODE 2 (bản đồ chỉ đọc) gặp tường trước bất ngờ không có trong bản đồ -> dừng báo lỗi (tránh lặp vô tận
 * DECIDE -> CRUISE -> E:FWALL -> BRAKE -> DECIDE, 08/12/2026) */
static bool Straight_Done(uint8_t res)
{
    bool ok = true;
    if (st_curving && (HW_CurveExits() == ch_exits))
    {
        /* Dừng lúc đang cua (chưa ra được đoạn sau cua) */
        if (res == MRES_CURVE_BLOCKED)
        {
            /* Mắt bên thấy tường phía rẽ ngay trước cung: đã hủy cua, dừng ở tâm ô góc, hướng cũ. Ghi KHÔNG đè (1 lần
             * đọc nhầm không xóa cạnh đã biết là mở); quyết định sau đứng yên đọc lại tường */
            st_cells = ch_k;
            st_curving = false;
            Straight_SetPosition((float)ch_k * MAZE_CELL_MM);
            if (!Phase_ReadOnlyMap(maze_phase))
            {
                Map_SetEdge(rob_x, rob_y, ch_h, true, false);
            }
        }
        else
        {
            Curve_SetPosition(HW_Traveled());
            if (res == MRES_FRONT_WALL)
            {
                maze_stats.wall_stops++;
                if (!Phase_ReadOnlyMap(maze_phase))
                {
                    Map_SetEdge(rob_x, rob_y, rob_h, true, true);
                }
                else if ((!Cell_IsTarget(rob_x, rob_y, maze_phase)) && (!Map_HasWall(rob_x, rob_y, rob_h)))
                {
                    ok = false;
                }
                else
                {
                    /* Ô đích hoặc tường đã biết trong bản đồ: Decide xử lý bình thường */
                }
            }
        }
    }
    else
    {
        if (st_curving)
        {
            Straight_FromCorner(false);             /* Đã ra cung rồi dừng ngay: đoạn mới từ ô góc */
        }
        Straight_SetPosition(HW_Traveled());
        if (res == MRES_FRONT_WALL)
        {
            /* IR trước dừng xe sớm: có tường mà từ xa không thấy -> chỉ ghi khi đang dò (MODE 1 / 3) */
            maze_stats.wall_stops++;
            if (!Phase_ReadOnlyMap(maze_phase))
            {
                Map_SetEdge(rob_x, rob_y, rob_h, true, true);
            }
            else if ((!Cell_IsTarget(rob_x, rob_y, maze_phase)) && (!Map_HasWall(rob_x, rob_y, rob_h)))
            {
                ok = false;
            }
            else
            {
                /* Ô đích hoặc tường đã biết trong bản đồ: Decide xử lý bình thường */
            }
        }
    }
    st_curving = false;
    return ok;
}

/* Quay tại chỗ deg (dương = trái), xong thì hướng = new_h */
static void Pivot_Start(float deg, uint8_t new_h)
{
    act = ACT_PIVOT;
    pv_new_h = new_h;
    pv_uturn = (deg > 135.0f) || (deg < -135.0f);
    if (pv_uturn)
    {
        maze_stats.uturns++;
        maze_report = MAZE_STATE_U_TURN;
    }
    else
    {
        maze_stats.turns90++;
        turns_since_align++;
        maze_report = (deg > 0.0f) ? MAZE_STATE_TURN_LEFT : MAZE_STATE_TURN_RIGHT;
#if (MAZE_EXPLORE_NO_STOP_TURN != 0)
        if (Phase_Optimistic(maze_phase))
        {
            /* 12/12/2026: dò map không còn dừng để rẽ theo kế hoạch; tới đây là dừng ngoài kế hoạch (xe đang đứng).
             * 13/12/2026: in kèm ô, hướng và nguyên nhân gốc (CBLOCK / REFUSED / FWALL / NOCHAIN / ...) để chẩn đoán */
            char     line[112];
            uint16_t p;
            uint8_t  ref_why = 0U;
            uint8_t  ref_emg = 0U;
            uint8_t  blk_emg = 0U;
            float    ref_room = 0.0f;
            float    blk_ir = 0.0f;
            Motion_GetCurveDiag(&ref_why, &ref_emg, &ref_room, &blk_emg, &blk_ir);
            pivot90_fallback++;
            p = Str_Put(line, 0U, "QUAY 90 DU PHONG lan ");
            p = Str_PutU16(line, p, pivot90_fallback);
            p = Str_Put(line, p, " o(");
            p = Str_PutU16(line, p, (uint16_t)rob_x);
            p = Str_Put(line, p, ",");
            p = Str_PutU16(line, p, (uint16_t)rob_y);
            p = Str_Put(line, p, ")h");
            p = Str_PutU16(line, p, (uint16_t)rob_h);
            p = Str_Put(line, p, ": ");
            switch (p90_why)
            {
            case P90_CBLOCK:
                p = Str_Put(line, p, (blk_emg != 0U) ? "CBLOCK(EMG dSide=" : "CBLOCK(NORM dSide=");
                p = Str_PutU16(line, p, (blk_ir > 0.0f) ? (uint16_t)(blk_ir + 0.5f) : 0U);
                p = Str_Put(line, p, "mm)");
                break;
            case P90_REFUSED:
                p = Str_Put(line, p, (ref_emg != 0U) ? "REFUSED(EMG," : "REFUSED(NORM,");
                if (ref_why == 1U)      { p = Str_Put(line, p, "EXIT"); }
                else if (ref_why == 2U) { p = Str_Put(line, p, "LATE"); }
                else if (ref_why == 3U) { p = Str_Put(line, p, "FAST"); }
                else                    { p = Str_Put(line, p, "BRAKE/FEAT"); }
                if ((ref_why == 2U) || (ref_why == 3U))
                {
                    p = Str_Put(line, p, " room=");
                    if (ref_room < 0.0f)
                    {
                        p = Str_Put(line, p, "-");
                        ref_room = -ref_room;
                    }
                    p = Str_PutU16(line, p, (uint16_t)(ref_room + 0.5f));
                    p = Str_Put(line, p, "mm");
                }
                p = Str_Put(line, p, ")");
                break;
            case P90_FWALL:
            {
                const float df = HW_FrontMM();
                p = Str_Put(line, p, "FWALL(dF=");
                p = Str_PutU16(line, p, (df > 0.0f) ? (uint16_t)(df + 0.5f) : 0U);
                p = Str_Put(line, p, "mm)");
                break;
            }
            case P90_NOCHAIN:
                p = Str_Put(line, p, "NOCHAIN(");
                if (st_nc_why == NC_ALIGN)        { p = Str_Put(line, p, "ALIGN)"); }
                else if (st_nc_why == NC_M0)      { p = Str_Put(line, p, "M0)"); }
                else if (st_nc_why == NC_NOSENSE) { p = Str_Put(line, p, "NOSENSE)"); }
                else                              { p = Str_Put(line, p, "PLAN)"); }
                break;
            case P90_RECOV:
                p = Str_Put(line, p, "RECOV");
                break;
            case P90_PAUSE:
                p = Str_Put(line, p, "PAUSE");
                break;
            case P90_BACK:
                p = Str_Put(line, p, "BACK");
                break;
            case P90_PIVOT:
                p = Str_Put(line, p, "PIVOT");
                break;
            default:
                p = Str_Put(line, p, "START");
                break;
            }
            Str_SendLine(line, p);
        }
#endif
    }
    HW_Pivot(deg);
}
/* Gỡ lỗi MODE 1: quay tại chỗ về đúng hướng lưới (rob_h giữ nguyên, không tính là lần rẽ) */
static void Pivot_Fix(float deg)
{
    act = ACT_PIVOT;
    pv_new_h = rob_h;
    pv_uturn = false;
    pv_align = false;
    maze_report = (deg > 0.0f) ? MAZE_STATE_TURN_LEFT : MAZE_STATE_TURN_RIGHT;
    HW_Pivot(deg);
}

/* CHIỀU QUAY ĐẦU (01/12/2026): quay trái (CCW) thì 2 góc mũi xe (bán kính 80.6 mm) quét vách TRƯỚC rồi vách TRÁI, không
 * bao giờ tới vách phải (góc mũi phải đi từ -30 độ lên, y chỉ tăng); quay phải thì ngược lại. Vách cách tâm ô 84 mm nên
 * xe ở giữa chỉ hở ~3.4 mm: lệch ngang vài mm (sau cua nhanh, chỉ 1 ô thẳng chưa kịp cân giữa) là chạm nếu quay về phía
 * gần. Đọc khoảng cách mép thân - vách 2 bên (mắt bên, mm; không có vách = rộng) và quay về phía RỘNG hơn: lệch ngang
 * thành chỗ hở thêm */
static float Uturn_Deg(void)
{
#if (MAZE_UTURN_PICK_SIDE != 0)
    float lat = 0.0f;
    if (HW_LateralMM(&lat) && (fabsf(lat) >= MAZE_UTURN_LAT_MIN_MM))
    {
        return (lat > 0.0f) ? -180.0f : 180.0f;   /* 12/12/2026: lệch trái -> bên phải rộng -> quay phải */
    }
    return (HW_LeftMM() >= HW_RightMM()) ? 180.0f : -180.0f;
#else
    return 180.0f;
#endif
}

/* Đang ĐỨNG ở tâm ô mà phải quay sang hướng d: quay tại chỗ. Chạy bình thường chỉ gặp khi quay đầu (ngõ cụt); rẽ 90 độ
 * tại chỗ chỉ còn khi xe đã đứng ở ô góc (sau khi chạm đích, cua bị chặn, không kịp cua, tạm dừng). Quay đầu có tường
 * trước -> căn tường trước trước (sửa hướng gyro + khoảng cách tới tường, tức vị trí dọc trong ô) rồi mới quay */
static void Turn_Toward(uint8_t d)
{
    const uint8_t rel = (uint8_t)((d + 4U - rob_h) & 3U);
    float         deg;
    uint8_t       new_h;
    if (rel == REL_RIGHT)
    {
        deg = -90.0f;
        new_h = Dir_Right(rob_h);
    }
    else if (rel == REL_LEFT)
    {
        deg = 90.0f;
        new_h = Dir_Left(rob_h);
    }
    else
    {
        deg = Uturn_Deg();
        new_h = Dir_Back(rob_h);
    }
#if (MAZE_ALIGN_ON_FRONT_WALL != 0)
    /* Chỉ căn chỉnh lại IMU khi xe đi vào ngõ cụt (U-turn) và trước mặt có tường. FEAT_FRONT_WALL_ALIGN tắt: bộ phân xử
     * trả ngay MRES_SKIPPED, Maze_OnEnterDecide quay luôn */
    if ((rel == REL_BACK) && (Map_HasWall(rob_x, rob_y, rob_h) || (HW_FrontMM() < MAZE_FRONT_NEAR_MM)) &&
        ((!align_done) || ((HW_Millis() - align_t) >= MAZE_ALIGN_MIN_INTERVAL_MS)))
    {
        align_t = HW_Millis();
        align_done = true;
        act = ACT_ALIGN_FRONT;
        al_deg = deg;
        al_new_h = new_h;
        maze_report = MAZE_STATE_ALIGN;
        Robot_SetCmd(CMD_REQ_ALIGN_FRONT);
        return;
    }
#endif
    Pivot_Start(deg, new_h);
}

/* 11/12/2026: đang áp tường sau - bước kế tiếp của Decide có phải ĐI THẲNG (4a) không. Cùng điều kiện, cùng thứ tự với
 * Decide (2 đích, 3a xong lượt, 3a' lùi ép định kỳ, 3b hàng đợi MODE 2, 4a hướng tốt nhất = hướng đang nhìn); không đổi
 * trạng thái nào ngoài bảng khoảng cách (Plan_EnsureDist, Decide cũng tính) */
static bool BackWall_CanGoStraight(void)
{
    bool ok = false;
    const bool run_queue = ((maze_phase == MAZE_PHASE_SPEED_RUN) || (maze_phase == MAZE_PHASE_RETURN)) && rq_ready &&
                           (rob_x == rq_start_x) && (rob_y == rq_start_y) && (rob_h == rq_start_h) && HW_SmoothCurveOn();
    if ((!Cell_IsTarget(rob_x, rob_y, maze_phase)) && (maze_phase != MAZE_PHASE_DONE) &&
        (!(Align_Due() && Map_HasWall(rob_x, rob_y, rob_h))))
    {
        if (run_queue)
        {
            /* Khi run_queue[0] đã cộng sẵn BACK_FWD_MM (rq_from_back == true):
             * phóng thẳng từ tường sau không cần dừng giữa chừng ở tâm ô */
            ok = rq_from_back;
        }
        else
        {
            const bool opt = Phase_Optimistic(maze_phase);
            Plan_EnsureDist(maze_phase, opt);
            ok = (Plan_BestDir(rob_x, rob_y, rob_h, opt) == rob_h);
        }
    }
    return ok;
}

/* QUYẾT ĐỊNH: xe đứng ở tâm ô (rob_x, rob_y) nhìn rob_h (hoặc áp đuôi tường sau của ô đó: at_back_wall) */
static void Decide(void)
{
    bool    opt;
    uint8_t d;
    /* 1. Đứng yên ở tâm ô -> chỉ đọc cảm biến cập nhật bản đồ khi đang dò (MODE 1 / MODE 3).
     *    MODE 2 (SPEED_RUN / RETURN) bản đồ cố định: không ghi thêm tường mới, không sửa map, không ghi rec_cells */
    if (!Phase_ReadOnlyMap(maze_phase))
    {
        Map_SetEdge(rob_x, rob_y, rob_h, HW_FrontMM() < MAZE_FRONT_NEAR_MM, true);
        /* 11/12/2026: vách bên CHỈ ghi khi đang áp tường sau (mắt bên nhìn giữa lòng vách ô). Đứng ở tâm ô (0 / -10 mm)
         * mắt bên nhìn đúng cột góc ô (+91.5 / +81.5 mm) -> có thể nhận cột là vách: tin số đọc lúc chạy (Straight_SenseCell) */
        if (at_back_wall)
        {
            Map_SetEdge(rob_x, rob_y, Dir_Left(rob_h), HW_LeftWall(), false);
            Map_SetEdge(rob_x, rob_y, Dir_Right(rob_h), HW_RightWall(), false);
        }
        Rec_Cell(rob_x, rob_y);
    }
    /* 1a. 12/12/2026: đã đi xuyên ô đích lúc dò map (MAZE_EXPLORE_NO_STOP_TURN) -> lưu Flash ở lần dừng này */
    if (save_pending)
    {
        save_pending = false;
        if (!Phase_ReadOnlyMap(maze_phase))
        {
            act = ACT_CHECKPOINT;
            maze_report = MAZE_STATE_CHECKPOINT;
            Robot_SetCmd(CMD_REQ_CHECKPOINT);
            return;
        }
    }
    /* 1a'. MODE 2 lượt chạy về: sau khi quay 180 (+ ép tường sau nếu có), dựng hàng đợi Edge_Dijkstra về (0,0) */
    if ((maze_phase == MAZE_PHASE_RETURN) && (!rq_return_built) && (!Cell_IsTarget(rob_x, rob_y, maze_phase)))
    {
        RunQueue_BuildReturn();
    }
    /* 1b. Đang áp tường sau (ngõ cụt): đi thẳng được thì đi luôn từ tường (4a, start_off_mm); mọi bước khác (quay, đích,
     *     xong lượt, hàng đợi MODE 2 chưa từ tường sau, hết đường) -> tiến ra tâm ô trước rồi quyết định lại ở tâm. Xét TRƯỚC bước 2 để
     *     Phase_Advance chỉ chạy 1 lần (ở lần quyết định tại tâm) */
    if (at_back_wall && (!BackWall_CanGoStraight()))
    {
        at_back_wall = false;
        act = ACT_BACK_TO_CENTER;
        maze_report = MAZE_STATE_MOVE_STRAIGHT;
        HW_Straight(BACK_FWD_MM, BACK_FWD_MMS, 0.0f, 0.0f, 0.0f);
        return;
    }
    /* 2. Tới ô đích của giai đoạn -> sang giai đoạn sau */
    if (Cell_IsTarget(rob_x, rob_y, maze_phase))
    {
        const bool explore_goal = (maze_phase == MAZE_PHASE_SEARCH_GOAL);
        Phase_Advance();
        if (explore_goal)
        {
            /* Đang dò map, chạm đích: ST_RUN_CHECKPOINT (xe phanh, main lưu Flash) rồi đi tiếp */
            act = ACT_CHECKPOINT;
            maze_report = MAZE_STATE_CHECKPOINT;
            Robot_SetCmd(CMD_REQ_CHECKPOINT);
            return;
        }
    }
    if (maze_phase == MAZE_PHASE_DONE)
    {
        /* 3a. Xong lượt. Đang ở ô xuất phát thì quay mũi về hướng Bắc (sẵn sàng cho lượt sau) rồi mới xong */
        if ((rob_x == 0U) && (rob_y == 0U) && (rob_h != DIR_N))
        {
            Turn_Toward(DIR_N);
        }
        else
        {
            act = ACT_STOP;
            maze_report = MAZE_STATE_FINISHED;
            /* Chạy nhanh tới đích: còi đích rồi quay về (ST_RUN_GOAL_BEEP); còn lại: hết lượt (ST_RUN_FINISH) */
            Robot_SetCmd((done_from == MAZE_PHASE_SPEED_RUN) ? CMD_REQ_GOAL_BEEP : CMD_REQ_FINISH);
        }
    }
    else if (Align_Due() && Map_HasWall(rob_x, rob_y, rob_h))
    {
        /* 3a'. Đủ số lần rẽ và trước mặt có tường: quay đầu rồi lùi ép đuôi vào tường (Maze_OnEnterDecide, ACT_PIVOT) */
        Pivot_Start(Uturn_Deg(), Dir_Back(rob_h));
        pv_align = true;
    }
    else
    {
        /* 3b. MODE 2 chạy nhanh tới đích & lượt quay về: phát hàng đợi quỹ đạo chéo & cua C^2 đã biên dịch sẵn */
        if (((maze_phase == MAZE_PHASE_SPEED_RUN) || (maze_phase == MAZE_PHASE_RETURN)) && rq_ready &&
            (rob_x == rq_start_x) && (rob_y == rq_start_y) && (rob_h == rq_start_h) && HW_SmoothCurveOn())
        {
            at_back_wall = false;
            rq_ready = false;
            act = ACT_RUN_QUEUE;
            maze_report = MAZE_STATE_MOVE_STRAIGHT;
            g_robot.rq_len = rq_len;
            Robot_SetCmd(CMD_REQ_RUN_QUEUE);
            return;
        }
        /* 3c. Flood fill (MODE 2 dùng lại bảng đã tính sẵn cho cả pha), chọn hướng */
        opt = Phase_Optimistic(maze_phase);
        Plan_EnsureDist(maze_phase, opt);
        d = Plan_BestDir(rob_x, rob_y, rob_h, opt);
        if ((d == DIR_NONE) && (!Phase_ReadOnlyMap(maze_phase)) && Mode_CanRecover() &&
            (g_robot.recover_count < MAZE_RECOVER_MAX))
        {
            /* MODE 1 / 3 không còn đường: xóa tường MAZE_RECOVER_CELLS ô ghi gần nhất, đọc lại quanh xe, tính lại (solving_maze.h) */
            char     line[128];
            uint16_t p;
            g_robot.recover_count++;
            p = Str_Put(line, 0U, (g_robot.run_mode == (uint8_t)MODE_3) ? "MODE 3 LOI: khong con duong -> xoa tuong o"
                                                                         : "MODE 1 LOI: khong con duong -> xoa tuong o");
            p = Map_ForgetRecent(line, p);
            p = Str_Put(line, p, ", do tiep (lan ");
            p = Str_PutU16(line, p, (uint16_t)g_robot.recover_count);
            p = Str_Put(line, p, "/");
            p = Str_PutU16(line, p, (uint16_t)MAZE_RECOVER_MAX);
            p = Str_Put(line, p, ")");
            Str_SendLine(line, p);
            Map_SetEdge(rob_x, rob_y, rob_h, HW_FrontMM() < MAZE_FRONT_NEAR_MM, true);
            if (at_back_wall)                                /* Như bước 1: ở tâm ô không ghi vách bên */
            {
                Map_SetEdge(rob_x, rob_y, Dir_Left(rob_h), HW_LeftWall(), false);
                Map_SetEdge(rob_x, rob_y, Dir_Right(rob_h), HW_RightWall(), false);
            }
            Rec_Cell(rob_x, rob_y);
            Flood_Fill(maze_phase, opt);
            d = Plan_BestDir(rob_x, rob_y, rob_h, opt);
        }
        if (d == DIR_NONE)
        {
            act = ACT_STOP;                                  /* Không còn đường tới đích */
            maze_report = MAZE_STATE_ERROR;
            Robot_RequestError(ERR_NO_PATH);
        }
        else if (d == rob_h)
        {
            /* 4a. Đi thẳng: gộp mọi ô thẳng phía trước thành 1 đoạn. Rẽ ở ô cuối = cua cong nối tiếp lúc tới điểm đọc
             *     của ô đó (Straight_Replan), xe không dừng */
            st_start_off = at_back_wall ? BACK_FWD_MM : 0.0f;   /* Từ tường sau: quãng đoạn bắt đầu ở -BACK_FWD_MM */
            at_back_wall = false;
            Straight_Start(Plan_StraightCells(rob_x, rob_y, rob_h, maze_phase, opt));
        }
        else
        {
            /* 4b. Phải rẽ / quay đầu ngay tại tâm ô này */
            Turn_Toward(d);
        }
    }
}

void Maze_OnEnterDecide(uint8_t res)
{
    /* Xe đứng yên ở đây (ST_RUN_DECIDE): chọn hồ sơ tốc độ của giai đoạn cho đoạn thẳng / cua sắp gửi (pid.h MPROF_*):
     * chạy nhanh tới đích = RUN (hãm / cua mạnh hơn), dò map + quay về = SEARCH. Đổi trước Straight_SetSlow vì tốc độ vào
     * cua (điểm hãm) lấy theo hồ sơ đang chọn */
    Motion_SetProfile((maze_phase == MAZE_PHASE_SPEED_RUN) ? Maze_RunProfile() : MPROF_SEARCH);
    if (res == MRES_RECOVER)
    {
        /* Tách riêng biệt dò map và MODE 2: chỉ MODE 1 / 3 (dò map, 12/12/2026 đồng bộ) mới tự xóa MAZE_RECOVER_CELLS ô ghi gần nhất và
         * dò tiếp. MODE 2 bản đồ cố định: không bao giờ xóa map, gặp lỗi thì dừng và báo lỗi luôn */
        if (Phase_ReadOnlyMap(maze_phase) || (!Mode_CanRecover()))
        {
            act = ACT_STOP;
            st_curving = false;
            maze_report = MAZE_STATE_ERROR;
            Robot_RequestError(ERR_MOTION_ABORT);
            return;
        }
        /* MODE 1 / 3 lỗi chuyển động (bộ phân xử đã gỡ, xe đã đứng): chốt ô theo quãng đã đi, xóa tường MAZE_RECOVER_CELLS ô ghi gần nhất,
         * quay về đúng hướng lưới nếu lệch, rồi quyết định lại */
        char     line[128];
        uint16_t p;
        float    fix;
        if (act == ACT_STRAIGHT)
        {
            Pose_FromMotion();
        }
        else if (act == ACT_PIVOT)
        {
            rob_h = pv_new_h;                       /* Hướng đích của lệnh quay đã đặt sẵn (Motion_LoadPivot) */
        }
        else
        {
            /* Ô + hướng giữ nguyên */
        }
        g_robot.chain_status = CHAIN_IDLE;
        st_curving = false;
        pv_align = false;
        pending_uturn = false;
        at_back_wall = false;                       /* Không chắc còn áp tường: quyết định như đứng ở tâm ô */
        p90_why = P90_RECOV;
        act = ACT_NONE;
        maze_report = MAZE_STATE_DECIDE_PATH;
        p = Str_Put(line, 0U, "  xe o (");
        p = Str_PutU16(line, p, (uint16_t)rob_x);
        p = Str_Put(line, p, ",");
        p = Str_PutU16(line, p, (uint16_t)rob_y);
        p = Str_Put(line, p, ") huong ");
        p = Str_PutU16(line, p, (uint16_t)rob_h);
        p = Str_Put(line, p, ", xoa tuong o");
        p = Map_ForgetRecent(line, p);
        Str_SendLine(line, p);
        fix = HW_RecoverHeading();
        if (fix != 0.0f)
        {
            Pivot_Fix(fix);                         /* Xong: Maze_OnEnterDecide(ACT_PIVOT) -> Decide */
            return;
        }
        Decide();
        return;
    }
    switch (act)
    {
    case ACT_RUN_QUEUE:
        if (res == MRES_FRONT_WALL)
        {
            /* 13/12/2026: đoạn cuối vào ô đích (thường S90 = 90 mm) có thể dừng trước tường ô đích ngay khi traveled <= 0
             * (cung trước kết thúc sớm theo gyro hoặc trôi dọc nhẹ -> rem = 90..120 mm, vẫn chắc chắn nằm trong lòng ô đích
             * vì tường của ô trước ô đích cách tâm đích >= 180 mm) */
            const float rem_goal = (rq_len > 0U) ? (run_queue[rq_len - 1U].dist_mm - HW_Traveled()) : MAZE_CELL_MM;
            const bool  at_goal_wall = (rq_len > 0U) && (g_robot.rq_idx == (uint16_t)(rq_len - 1U)) &&
                                       Map_HasWall(rq_goal_x, rq_goal_y, rq_goal_h) &&
                                       (rem_goal > -(0.5f * MAZE_CELL_MM)) && (rem_goal < (0.75f * MAZE_CELL_MM));
            maze_stats.wall_stops++;
            if (!at_goal_wall)
            {
                char           line[128];
                uint16_t       p;
                const uint16_t idx  = g_robot.rq_idx;
                const float    trav = HW_Traveled();
                const float    df   = HW_FrontMM();
                p = Str_Put(line, 0U, "LOI MODE 2: gap tuong truoc bat ngo (rq ");
                p = Str_PutU16(line, p, idx);
                p = Str_Put(line, p, "/");
                p = Str_PutU16(line, p, rq_len);
                if (idx < rq_len)
                {
                    const RunSeg_t *seg = &run_queue[idx];
                    const float     dst = seg->dist_mm;
                    float           tr_abs = trav;
                    p = Str_Put(line, p, (seg->kind == (uint8_t)RSEG_ARC) ? " ARC o (" : (seg->is_diag ? " DIAG o (" : " STRAIGHT o ("));
                    p = Str_PutU16(line, p, (uint16_t)seg->cell_x);
                    p = Str_Put(line, p, ",");
                    p = Str_PutU16(line, p, (uint16_t)seg->cell_y);
                    p = Str_Put(line, p, ") s=");
                    if (tr_abs < 0.0f)
                    {
                        p = Str_Put(line, p, "-");
                        tr_abs = -tr_abs;
                    }
                    p = Str_PutU16(line, p, (uint16_t)(tr_abs + 0.5f));
                    p = Str_Put(line, p, "/");
                    p = Str_PutU16(line, p, (dst > 0.0f) ? (uint16_t)(dst + 0.5f) : 0U);
                    p = Str_Put(line, p, "mm");
                }
                p = Str_Put(line, p, " dF=");
                p = Str_PutU16(line, p, (df > 0.0f) ? (uint16_t)(df + 0.5f) : 0U);
                p = Str_Put(line, p, "mm)");
                Str_SendLine(line, p);
                act = ACT_STOP;
                maze_report = MAZE_STATE_ERROR;
                Robot_RequestError(ERR_MODE2_WALL);
                return;
            }
        }
        if ((res == MRES_DONE) || (res == MRES_FRONT_WALL))
        {
            rob_x = rq_goal_x;
            rob_y = rq_goal_y;
            rob_h = rq_goal_h;
            maze_stats.cells     = (uint16_t)(maze_stats.cells + rq_stat_cells);
            if (maze_phase == MAZE_PHASE_SPEED_RUN)
            {
                maze_stats.run_cells = (uint16_t)(maze_stats.run_cells + rq_stat_cells);
            }
            maze_stats.straights = (uint16_t)(maze_stats.straights + rq_stat_straights);
            maze_stats.turns90   = (uint16_t)(maze_stats.turns90 + rq_stat_turns90);
            maze_stats.uturns    = (uint16_t)(maze_stats.uturns + rq_stat_uturns);
        }
        break;
    case ACT_STRAIGHT:
    {
        const bool refused = st_chain_refused || (g_robot.chain_status == CHAIN_REFUSED);
        if (g_robot.chain_status == CHAIN_REFUSED)
        {
            g_robot.chain_status = CHAIN_IDLE;
        }
        if (!Straight_Done(res))
        {
            /* MODE 2 gặp tường trước bất ngờ không có trên bản đồ cố định: dừng báo lỗi ngay thay vì lặp lại lệnh đi thẳng */
            char        line[128];
            uint16_t    p;
            const float trav = HW_Traveled();
            const float df   = HW_FrontMM();
            p = Str_Put(line, 0U, "LOI MODE 2: gap tuong truoc bat ngo (o (");
            p = Str_PutU16(line, p, (uint16_t)rob_x);
            p = Str_Put(line, p, ",");
            p = Str_PutU16(line, p, (uint16_t)rob_y);
            p = Str_Put(line, p, ") h=");
            p = Str_PutU16(line, p, (uint16_t)rob_h);
            p = Str_Put(line, p, " s=");
            p = Str_PutU16(line, p, (trav > 0.0f) ? (uint16_t)(trav + 0.5f) : 0U);
            p = Str_Put(line, p, "mm dF=");
            p = Str_PutU16(line, p, (df > 0.0f) ? (uint16_t)(df + 0.5f) : 0U);
            p = Str_Put(line, p, "mm)");
            Str_SendLine(line, p);
            act = ACT_STOP;
            maze_report = MAZE_STATE_ERROR;
            Robot_RequestError(ERR_MODE2_WALL);
            return;
        }
        if (res == MRES_CURVE_BLOCKED)
        {
            p90_why = P90_CBLOCK;
        }
        else if (res == MRES_FRONT_WALL)
        {
            p90_why = P90_FWALL;
        }
        else if (refused)
        {
            p90_why = P90_REFUSED;
        }
        else
        {
            p90_why = P90_NOCHAIN;
            if (st_sensed < st_cells)
            {
                st_nc_why = NC_NOSENSE;
            }
        }
        break;
    }
    case ACT_PIVOT:
        rob_h = pv_new_h;
        p90_why = P90_PIVOT;
        /* Quay đầu xong, sau lưng là tường đã biết: lùi chạm tường cho vuông góc + về đúng tâm ô. Ngõ cụt
         * (MAZE_BACK_ALIGN_ON_UTURN) hoặc lùi ép định kỳ (pv_align). FEAT_BACK_WALL_ALIGN tắt: bộ phân xử trả MRES_SKIPPED */
        if (pv_uturn && ((MAZE_BACK_ALIGN_ON_UTURN != 0) || pv_align) && Map_HasWall(rob_x, rob_y, Dir_Back(rob_h)))
        {
            pv_align = false;
            act = ACT_ALIGN_BACK;
            maze_report = MAZE_STATE_BACK_ALIGN;
            Robot_SetCmd(CMD_REQ_ALIGN_BACK);
            return;
        }
        pv_align = false;
        break;
    case ACT_ALIGN_BACK:
        turns_since_align = 0U;                     /* Đã lùi ép tường (ngõ cụt / định kỳ): đếm lại số lần rẽ */
        p90_why = P90_BACK;
        /* 11/12/2026: ép thành công -> bộ phân xử KHÔNG tiến ra tâm ô, xe áp đuôi ở -BACK_FWD_MM: Decide đọc tường ở đây
         * rồi đi thẳng luôn từ tường. Hỏng / không có tường / bỏ qua: bộ phân xử đã đưa xe về tâm ô (hoặc chỗ cũ) */
        at_back_wall = (res == MRES_DONE);
        break;
    case ACT_BACK_TO_CENTER:
        p90_why = P90_BACK;
        at_back_wall = false;                       /* Đã ra tâm ô (MRES_FRONT_WALL: dừng sớm trước tường, vẫn coi như tâm
                                                       ô; Decide đọc lại tường trước) -> quyết định lại ở tâm */
        break;
    case ACT_ALIGN_FRONT:
        Pivot_Start(al_deg, al_new_h);              /* Căn xong / không căn được / bỏ qua: quay như đã chọn */
        return;
    default:
        break;                                      /* ALIGN_BACK / CHECKPOINT / STOP / NONE: ô + hướng giữ nguyên */
    }
    act = ACT_NONE;
    maze_report = MAZE_STATE_DECIDE_PATH;
    if (pending_uturn)
    {
        pending_uturn = false;                      /* Maze_StartReturn: quay 180 độ trước rồi mới tính đường về */
        Pivot_Start(Uturn_Deg(), Dir_Back(rob_h));
        return;
    }
    Decide();
}

void Maze_SenseWalls_OnStraight(void)
{
    float traveled;
    if (act != ACT_STRAIGHT)
    {
        return;
    }
    /* 0. Đang cua nối */
    if (st_curving)
    {
        if (HW_CurveExits() != ch_exits)
        {
            Straight_FromCorner(true);              /* Đã ra cung: đoạn thẳng mới từ ô góc, gửi điểm hãm mới */
        }
        else if (g_robot.chain_status == CHAIN_REFUSED)
        {
            /* Không kịp cua / cua cong tắt: bộ phân xử đã đặt đích = tâm ô góc, xe dừng ở đó rồi quay tại chỗ.
             * Cung rộng bị từ chối: đoạn thẳng vẫn chạy, hãm theo cung thường rồi thử cung thường ở điểm đọc ô góc */
            g_robot.chain_status = CHAIN_IDLE;
            st_curving = false;
            st_cells = ch_k;
            if (ch_wide)
            {
                ch_wide = false;
                wide_block_k = (int16_t)ch_k;
                Straight_SetSlow(st_sensed, st_cells);
                Straight_Send();
            }
            else
            {
                st_chain_refused = true;
            }
        }
        else
        {
            if ((g_robot.chain_status == CHAIN_ACCEPTED) && (!ch_counted))
            {
                ch_counted = true;
                maze_stats.turns90++;
                turns_since_align++;
            }
            return;                                 /* Tiếp cận / cung: ô góc đã đọc, chờ ra cung */
        }
    }
    traveled = HW_Traveled();
    /* 1. Có thể vượt nhiều điểm đọc 1 lúc nếu vòng lặp bị chậm (vd in UART): xử lý lần lượt.
     *    MODE 2 (SPEED_RUN / RETURN): bản đồ cố định, KHÔNG gọi Straight_SenseCell để ghi tường mới;
     *    chỉ gọi Straight_Replan (dùng maze_dist đã tính sẵn) để nối cua đúng thời điểm */
    while ((!st_curving) && (st_sensed < st_cells) &&
           (traveled >= ((((float)st_sensed + 1.0f) * MAZE_CELL_MM) - MAZE_SENSE_BEFORE_MM)))
    {
        st_sensed++;
        if (!Phase_ReadOnlyMap(maze_phase))
        {
            Straight_SenseCell(st_sensed);
        }
        Straight_Replan(st_sensed);
    }
}

/* Đoạn thẳng / cua nối bị ngắt giữa chừng (tạm dừng / gỡ lỗi MODE 1): ô hiện tại theo quãng đã đi */
static void Pose_FromMotion(void)
{
    if (st_curving && (HW_CurveExits() == ch_exits))
    {
        Curve_SetPosition(HW_Traveled());           /* Đang cua: ô góc, hướng theo phần cung đã đi */
    }
    else
    {
        if (st_curving)
        {
            Straight_FromCorner(false);             /* Vừa ra cung mà chưa kịp xử lý: đoạn mới từ ô góc */
        }
        Straight_SetPosition(HW_Traveled());        /* Đang chạy thẳng: làm tròn tới tâm ô gần nhất */
    }
}

void Maze_OnPauseRecordPose(RobotState_t interrupted)
{
    const uint8_t grp = HSM_GROUP_OF(interrupted);
    const bool    moving = (HSM_SUPER_OF(interrupted) == (uint8_t)SUPER_ACTIVE_RUN) &&
                           ((grp == (uint8_t)GRP_RUN_STRAIGHT) || (grp == (uint8_t)GRP_RUN_CURVE));
    if ((act == ACT_STRAIGHT) && moving)
    {
        Pose_FromMotion();
    }
    else if ((act == ACT_RUN_QUEUE) && moving && (rq_len > 0U))
    {
        const uint16_t q_i = (g_robot.rq_idx < rq_len) ? g_robot.rq_idx : (uint16_t)(rq_len - 1U);
        rob_x = run_queue[q_i].cell_x;
        rob_y = run_queue[q_i].cell_y;
        rob_h = (uint8_t)(run_queue[q_i].heading_cardinal & 3U);
        rq_ready = false;
    }
    /* Quay / căn tường / chưa kịp chạy: giữ ô + hướng cũ (người dùng đặt lại xe đúng ô, đúng hướng in ra) */
    act = ACT_NONE;
    st_curving = false;
    at_back_wall = false;                           /* Người dùng đặt lại xe ở TÂM ô */
    st_start_off = 0.0f;
    maze_report = MAZE_STATE_PAUSED;
}

void Maze_OnResume(void)
{
    act = ACT_NONE;
    st_curving = false;
    at_back_wall = false;
    st_start_off = 0.0f;
    p90_why = P90_PAUSE;
    maze_report = MAZE_STATE_DECIDE_PATH;           /* Đọc lại tường trước, tính lại đường từ ô đã chốt */
}

/* =====================================================================================================
 * 5. API
 * =================================================================================================== */
static void Maze_ResetRun(void)
{
#if (MAZE_ALIGN_ON_FRONT_WALL != 0)
    align_done = false;
#endif
    act = ACT_NONE;
    st_curving = false;
    st_chain_refused = false;
    st_nc_why = NC_PLAN;
    p90_why = P90_NONE;
    rq_ready = false;
    rq_from_back = false;
    rq_return_built = false;
    pending_uturn = false;
    pv_align = false;
    save_pending = false;
#if (MAZE_START_AT_BACK_WALL != 0)
    /* Đặt xe xuất phát ở (0,0) hướng Bắc với đuôi áp sát tường sau (-BACK_FWD_MM = -54 mm) cho cả MODE 1/2/3 */
    at_back_wall = ((rob_x == 0U) && (rob_y == 0U) && (rob_h == DIR_N));
#else
    at_back_wall = false;               /* 11/12/2026: lượt mới, xe đặt ở tâm ô */
#endif
    st_start_off = 0.0f;
    turns_since_align = 0U;
    rec_n = 0U;
    done_from = maze_phase;
    maze_report = MAZE_STATE_DECIDE_PATH;
}

void Maze_Init(void)
{
    Map_Init();
    rob_x = 0U;
    rob_y = 0U;
    rob_h = DIR_N;
    maze_phase = MAZE_PHASE_SEARCH_GOAL;
    maze_stats = (MazeStats){ 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
    Maze_ResetRun();
}

bool Maze_HasPath(void)
{
    return Plan_PathLength(false) != DIST_INF;
}

bool Maze_StartSpeedRun(void)
{
    const bool ok = Maze_HasPath();
    if (ok)
    {
        rob_x = 0U;
        rob_y = 0U;
        rob_h = DIR_N;
        maze_phase = MAZE_PHASE_SPEED_RUN;
        maze_stats.run_cells = 0U;
        Maze_ResetRun();
        Flood_Fill(MAZE_PHASE_SPEED_RUN, false);    /* Tính 1 lần duy nhất cho cả pha chạy nhanh (kèm dự phòng 4 hướng) */
        RunQueue_Build();                           /* Biên dịch hàng đợi chạy chéo & 7 cung C^2 cho ngắt TIM9 */
    }
    return ok;
}

void Maze_StartReturn(void)
{
    maze_phase = MAZE_PHASE_RETURN;
    act = ACT_NONE;
    rq_ready = false;
    rq_from_back = false;
    rq_return_built = false;            /* Dựng hàng đợi Edge_Dijkstra về (0,0) ngay sau khi quay đầu 180 (+ ép tường) */
    at_back_wall = false;               /* 11/12/2026: quay đầu ở tâm ô đích trước khi về */
    st_start_off = 0.0f;
    pending_uturn = true;               /* Lần quyết định tới: quay 180 độ trước, rồi Edge_Dijkstra về (0,0) */
    Flood_Fill(MAZE_PHASE_RETURN, false);           /* Tính 1 lần duy nhất làm dự phòng 4 hướng */
}

void Maze_StartContinue(uint8_t x, uint8_t y, uint8_t h)
{
    rob_x = (x < MAZE_SIZE) ? x : 0U;
    rob_y = (y < MAZE_SIZE) ? y : 0U;
    rob_h = (uint8_t)(h & 3U);
    maze_phase = Cell_IsGoal(rob_x, rob_y) ? MAZE_PHASE_SEARCH_START : MAZE_PHASE_SEARCH_GOAL;
    maze_stats = (MazeStats){ 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U };
    Maze_ResetRun();                    /* Bản đồ giữ nguyên: flood fill chỉ còn dò các cạnh chưa biết */
}

bool Maze_IsExplored(void)
{
    const uint16_t known = Plan_PathLength(false);
    return (known != DIST_INF) && (known == Plan_PathLength(true));
}

void Maze_ExportMap(uint8_t out[MAZE_CELLS])
{
    uint8_t x;
    uint8_t y;
    for (x = 0U; x < MAZE_SIZE; x++)
    {
        for (y = 0U; y < MAZE_SIZE; y++)
        {
            uint8_t c = maze_map[x][y];
            /* Phòng thủ trước khi ghi Flash: luôn đảm bảo biên ngoài bật đủ Known_Bit + Wall_Bit */
            if (y == (MAZE_SIZE - 1U)) { c |= (uint8_t)(Known_Bit(DIR_N) | Wall_Bit(DIR_N)); }
            if (x == (MAZE_SIZE - 1U)) { c |= (uint8_t)(Known_Bit(DIR_E) | Wall_Bit(DIR_E)); }
            if (y == 0U)               { c |= (uint8_t)(Known_Bit(DIR_S) | Wall_Bit(DIR_S)); }
            if (x == 0U)               { c |= (uint8_t)(Known_Bit(DIR_W) | Wall_Bit(DIR_W)); }
            out[((uint16_t)x * MAZE_SIZE) + y] = c;
        }
    }
}

/* Bản đồ nạp vào phải hợp lệ: biên ngoài là tường đã biết, mỗi cạnh trong giống hệt nhau ở 2 ô kề */
static bool Map_Consistent(const uint8_t in[MAZE_CELLS])
{
    bool    ok = true;
    uint8_t x;
    uint8_t y;
    uint8_t d;
    for (x = 0U; (x < MAZE_SIZE) && ok; x++)
    {
        for (y = 0U; (y < MAZE_SIZE) && ok; y++)
        {
            const uint8_t c = in[((uint16_t)x * MAZE_SIZE) + y];
            for (d = 0U; (d < 4U) && ok; d++)
            {
                const int16_t nx = (int16_t)x + (int16_t)dir_dx[d];
                const int16_t ny = (int16_t)y + (int16_t)dir_dy[d];
                const uint8_t mask = (uint8_t)(Known_Bit(d) | Wall_Bit(d));
                if (!Cell_Inside(nx, ny))
                {
                    ok = ((c & mask) == mask);
                }
                else
                {
                    const uint8_t o  = in[((uint16_t)nx * MAZE_SIZE) + (uint16_t)ny];
                    const uint8_t od = Dir_Back(d);
                    const bool    ka = (c & Known_Bit(d)) != 0U;
                    const bool    kb = (o & Known_Bit(od)) != 0U;
                    const bool    wa = (c & Wall_Bit(d)) != 0U;
                    const bool    wb = (o & Wall_Bit(od)) != 0U;
                    ok = (ka == kb) && (wa == wb);
                }
            }
        }
    }
    return ok;
}

bool Maze_ImportMap(const uint8_t in[MAZE_CELLS])
{
    const bool ok = Map_Consistent(in);
    uint8_t    x;
    uint8_t    y;
    if (ok)
    {
        for (x = 0U; x < MAZE_SIZE; x++)
        {
            for (y = 0U; y < MAZE_SIZE; y++)
            {
                maze_map[x][y] = in[((uint16_t)x * MAZE_SIZE) + y];
            }
        }
#if (MAZE_WEIGHTED_PATH != 0)
        plan_dirty = true;
#else
        dist_cached = false;
#endif
    }
    return ok;
}

void Maze_GetPose(uint8_t *x, uint8_t *y, uint8_t *h)
{
    *x = rob_x;
    *y = rob_y;
    *h = rob_h;
}

bool Maze_AtBackWall(void)
{
    return at_back_wall;
}

MazeState        Maze_GetState(void) { return maze_report; }
MazePhase        Maze_GetPhase(void) { return maze_phase; }
const MazeStats *Maze_GetStats(void) { return &maze_stats; }

/* ===== Gửi bản đồ cho máy tính (maze/maze_viewer.py), định dạng xem solving_maze.h. Không dùng stdio ===== */
static uint16_t Str_Put(char *buf, uint16_t pos, const char *s)
{
    uint16_t p = pos;
    uint16_t i = 0U;
    while (s[i] != '\0')
    {
        buf[p] = s[i];
        p++;
        i++;
    }
    return p;
}
static uint16_t Str_PutU16(char *buf, uint16_t pos, uint16_t v)
{
    char     tmp[5];
    uint8_t  n = 0U;
    uint16_t val = v;
    uint16_t p = pos;
    do
    {
        tmp[n] = (char)('0' + (char)(val % 10U));
        n++;
        val = (uint16_t)(val / 10U);
    } while (val != 0U);
    while (n > 0U)
    {
        n--;
        buf[p] = tmp[n];
        p++;
    }
    return p;
}
static uint16_t Str_PutHex2(char *buf, uint16_t pos, uint8_t v)
{
    static const char hex[16] = { '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B', 'C', 'D', 'E', 'F' };
    buf[pos] = hex[(v >> 4U) & 0x0FU];
    buf[pos + 1U] = hex[v & 0x0FU];
    return (uint16_t)(pos + 2U);
}
static void Str_SendLine(char *buf, uint16_t pos)
{
    buf[pos] = '\r';
    buf[pos + 1U] = '\n';
    buf[pos + 2U] = '\0';
    HW_Print(buf);
}
void Maze_SendMap(void)
{
    char     line[MAP_LINE_LEN + 16U];
    uint16_t p;
    uint16_t sum = 0U;
    uint8_t  row;
    p = Str_Put(line, 0U, "#MAZE_BEGIN ");
    p = Str_PutU16(line, p, (uint16_t)MAZE_SIZE);
    Str_SendLine(line, p);
    p = Str_Put(line, 0U, "#STATE ");
    p = Str_PutU16(line, p, (uint16_t)maze_report);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, (uint16_t)maze_phase);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, (uint16_t)maze_stats.rounds);
    Str_SendLine(line, p);
    p = Str_Put(line, 0U, "#ROBOT ");
    p = Str_PutU16(line, p, (uint16_t)rob_x);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, (uint16_t)rob_y);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, (uint16_t)rob_h);
    Str_SendLine(line, p);
    p = Str_Put(line, 0U, "#STATS ");
    p = Str_PutU16(line, p, maze_stats.straights);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.cells);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.turns90);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.uturns);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.extends);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.shortens);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.wall_stops);
    p = Str_Put(line, p, " ");
    p = Str_PutU16(line, p, maze_stats.run_cells);
    Str_SendLine(line, p);
    for (row = 0U; row < MAZE_SIZE; row++)
    {
        const uint8_t y = (uint8_t)(MAZE_SIZE - 1U - row);
        uint8_t x;
        p = Str_Put(line, 0U, "#ROW ");
        p = Str_PutU16(line, p, (uint16_t)y);
        p = Str_Put(line, p, " ");
        for (x = 0U; x < MAZE_SIZE; x++)
        {
            p = Str_PutHex2(line, p, maze_map[x][y]);
            sum = (uint16_t)(sum + maze_map[x][y]);
        }
        Str_SendLine(line, p);
    }
    p = Str_Put(line, 0U, "#MAZE_END ");
    p = Str_PutU16(line, p, sum);
    Str_SendLine(line, p);
}

/* In bản đồ (ASCII, Bắc ở trên): "---" / "|" tường đã biết, " . " / ":" chưa biết, chữ ^ > v < = xe */
static void Map_PrintRowWalls(uint8_t y, uint8_t d)
{
    char    line[MAP_LINE_LEN];
    uint8_t x;
    uint8_t p = 0U;
    for (x = 0U; x < MAZE_SIZE; x++)
    {
        const char c = (!Map_IsKnown(x, y, d)) ? '.' : (Map_HasWall(x, y, d) ? '-' : ' ');
        line[p] = '+';
        line[p + 1U] = (c == '.') ? ' ' : c;
        line[p + 2U] = c;
        line[p + 3U] = (c == '.') ? ' ' : c;
        p = (uint8_t)(p + 4U);
    }
    line[p] = '+';
    line[p + 1U] = '\r';
    line[p + 2U] = '\n';
    line[p + 3U] = '\0';
    HW_Print(line);
}
void Maze_PrintMap(void)
{
    static const char robot_ch[4] = { '^', '>', 'v', '<' };
    char    line[MAP_LINE_LEN];
    uint8_t row;
    for (row = 0U; row < MAZE_SIZE; row++)
    {
        const uint8_t y = (uint8_t)(MAZE_SIZE - 1U - row);
        uint8_t x;
        uint8_t p = 0U;
        Map_PrintRowWalls(y, DIR_N);
        for (x = 0U; x < MAZE_SIZE; x++)
        {
            line[p] = (!Map_IsKnown(x, y, DIR_W)) ? ':' : (Map_HasWall(x, y, DIR_W) ? '|' : ' ');
            line[p + 1U] = ' ';
            line[p + 2U] = ((x == rob_x) && (y == rob_y)) ? robot_ch[rob_h & 3U] : ' ';
            line[p + 3U] = ' ';
            p = (uint8_t)(p + 4U);
        }
        line[p] = '|';
        line[p + 1U] = '\r';
        line[p + 2U] = '\n';
        line[p + 3U] = '\0';
        HW_Print(line);
    }
    Map_PrintRowWalls(0U, DIR_S);
}
#endif /* APP_MAZE */
