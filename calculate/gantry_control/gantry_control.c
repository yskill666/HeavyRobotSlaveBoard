/**
 * @file gantry_control.c
 * @brief 从板龙门架（前后 X / 升降 Z 各 2 颗 M2006）四电机独立卡弹回零 + 位置-速度双环实现
 *
 * @details
 * 配置按电机索引集中为 static const：每颗电机独享一套外环/内环 PID 参数（对标底盘
 * s_chassis_pid_cfg[CHASSIS_MOTOR_COUNT]），运行期为 4 套独立实例 s_angle_pid[] / s_speed_pid[]。
 * 回零完成后的双环阶段再叠加两项前馈/耦合：
 *   - 速度前馈：用软限位裁剪后的共享目标角差分算 v_ref，换算成转子 rpm 后叠加到两颗电机；
 *     SWD 调参阶段、归零阶段以及使能/归零切换的首帧前馈强制为 0；
 *   - 同轴交叉耦合同步：按两颗电机实际角偏差产生反向转速补偿，叠加后统一限幅送入各自速度环；
 *     仅归零完成后的正常闭环阶段生效，回零状态机内严格不参与，SWD 调参接管时旁路。
 *
 * 上电/重新上线后按 HOME_X → HOME_Z → HOME_DONE 串行回零：
 *   - 四颗 M2006 各自保存零点偏移，所有控制/软限位/调参反馈统一使用相对零点角度；
 *   - 回零时四颗 M2006 按独立拨盘处理：各电机独立匀速拉目标、独立双环、独立两层卡弹确认和零点；
 *   - 同轴先到位的一颗清零 PID 后以低限流原地锁在自身 0°，绝不提前微退/放大电流；两颗都到位才整轴收尾；
 *   - 整轴两颗都到位后按各自索引恢复默认外环/内环配置（含 8000 限流）、共享目标设为 home_backoff_deg（当前 0°原地停住），再进入下一轴；
 *   - 只有对应轴任一 M2006 的 FDCAN1 反馈超时才清除该轴 homed 标志，切出龙门架挡、ESTOP/通信超时都不清；
 *   - 正常切出龙门架挡且已回零时保持目标双环锁位；急停/主从通信超时只断输出并把 PID 恢复默认、清零运行态，保持零点与目标。
 */
#include "gantry_control.h"

#include <math.h>
#include "board_comm_slave.h"
#include "main.h"
#include "pos_tune.h"

/* 正常双环电流输出总开关：1=按计算结果发力（回零完成后的微退与 Z 轴锁位保持需要正常输出） */
#define GANTRY_ACTUATION_ENABLED    (1)
/* 1=使能上电/重新上线后的低流堵转回零；0=调试期跳过回零，首个有效反馈位置直接作为 0° */
#define GANTRY_HOMING_ENABLED       (1U)

#define GANTRY_M2006_RATIO          (DJ_MOTOR_M2006_REDUCTION_RATIO) /* 36:1 */
#define GANTRY_HALF_ECD             ((int32_t)(DJ_MOTOR_ENCODER_RESOLUTION / 2U))
#define GANTRY_ECD_TO_OUT_DEG       (360.0f / ((float)DJ_MOTOR_ENCODER_RESOLUTION * GANTRY_M2006_RATIO))

typedef struct
{
    uint8_t  motor_id[GANTRY_MOTOR_COUNT];
    bool     reversed[GANTRY_MOTOR_COUNT];
    float    max_dps_x;             /* 正常模式下 X 摇杆满量程目标角速度（输出轴 deg/s） */
    float    max_dps_z;             /* 正常模式下 Z 摇杆满量程目标角速度（输出轴 deg/s） */
    float    ff_rpm_per_dps;        /* 输出轴设定角速度 → 转子前馈转速：M2006 36:1 时 1 deg/s = 6 rpm */
    float    ff_max_rpm;            /* 速度前馈单独限幅 ±rpm */
    float    sync_kp;               /* 同轴双电机交叉耦合比例（rpm/deg） */
    float    sync_max_rpm;          /* 同步补偿限幅 ±rpm */
    float    target_rpm_max;        /* 外环输出 + 前馈 + 同步补偿叠加后的目标转速总限幅 ±rpm */
    float    soft_min_x_deg;        /* X 轴相对零点软限位下限 */
    float    soft_max_x_deg;        /* X 轴相对零点软限位上限 */
    float    soft_min_z_deg;        /* Z 轴相对零点软限位下限 */
    float    soft_max_z_deg;        /* Z 轴相对零点软限位上限 */
    float    deadband;              /* 主板归一化指令死区 */
    float    cmd_max;               /* 正常锁位/调参双环电流指令限幅 */
    uint32_t offline_ms;            /* M2006 反馈离线阈值（ms） */
    float    ctrl_dt_s;             /* 正常模式目标角积分周期（s） */
    float    x_home_dir;            /* X 回零方向：负=向结实收回侧，符号按实车可改 */
    float    z_home_dir;            /* Z 回零方向：负=向结实落底侧，符号按实车可改 */
    float    x_home_cmd_max;        /* X 回零低流限幅（C610 电流原始值） */
    float    z_home_cmd_max;        /* Z 回零低流限幅（C610 电流原始值） */
    float    home_slew_dps;         /* 回零目标角匀速牵引速度（输出轴 deg/s = 720 rpm 转子） */
    float    home_lead_limit_deg;   /* 回零目标沿回零方向最多领先 raw_total 的角度 */
    float    stall_pos_err_deg;     /* 卡弹第一层 a：|home_target - raw_total| 大于该值 */
    float    stall_current_min;     /* 卡弹第一层 b：|given_current| 大于该值（C610 原始值） */
    float    stall_rpm_thresh;      /* 卡弹第一层 c：|speed_rpm| 小于该值 */
    float    stall_ms_confirm;      /* 卡弹第二层：三条件连续同时成立的确认时间（ms） */
    float    home_backoff_deg;      /* 回零完成后沿伸出/抬升正方向微退角度（deg） */
    uint32_t home_timeout_ms;       /* 整轴总超时（ms）：防断皮带/空转/方向反 */
} gantry_cfg_t;

static const gantry_cfg_t s_gantry_cfg =
{
    .motor_id          = {3U, 4U, 1U, 2U},          /* 按[X0,X1,Z0,Z1]：X轴=ID3/ID4(0x203/0x204)，Z轴=ID1/ID2(0x201/0x202) */
    .reversed          = {false, true, false, true}, /* 新索引：X(ID3)正/X(ID4)反；Z(ID1)正/Z(ID2)反，实测后按需调整 */
    .max_dps_x         = 333.3333f,                 /* 摇杆满量程 333.3333°/s ≈ 转子 2000 rpm */
    .max_dps_z         = 333.3333f,
    .ff_rpm_per_dps    = 6.0f,                      /* M2006 36:1：输出轴 1 deg/s = 转子 6 rpm */
    .ff_max_rpm        = 2500.0f,
    .sync_kp           = 80.0f,                     /* rpm/deg：同轴实际角每偏差 1° 产生 80 rpm 差速纠偏 */
    .sync_max_rpm      = 400.0f,
    .target_rpm_max    = 3000.0f,                   /* 前馈、同步叠加后送入内环前的统一限幅 */
    .soft_min_x_deg    = 10.0f,                     /* X 轴（前后，ID3/ID4，gantry_x）软限位 10~1500° */
    .soft_max_x_deg    = 1500.0f,
    .soft_min_z_deg    = 10.0f,                     /* Z 轴（上下，ID1/ID2，gantry_z）软限位 10~880° */
    .soft_max_z_deg    = 880.0f,
    .deadband          = 0.05f,
    .cmd_max           = 8000.0f,                   /* 正常双环电流指令上限（C610 协议原始值上限 10000） */
    .offline_ms        = 150U,                      /* 四颗 M2006 均按 150 ms 判离线 */
    .ctrl_dt_s         = 0.002f,
    .x_home_dir        = -1.0f,
    .z_home_dir        = -1.0f,
    .x_home_cmd_max    = 2800.0f,
    .z_home_cmd_max    = 2500.0f,
    .home_slew_dps     = 120.0f,                      /* 输出轴 120°/s = 转子 720 rpm（×36 减速比） */
    .home_lead_limit_deg = 30.0f,
    .stall_pos_err_deg = 15.0f,
    .stall_current_min = 1800.0f,
    .stall_rpm_thresh  = 30.0f,
    .stall_ms_confirm  = 200.0f,
    .home_backoff_deg  = 0.0f,                       /* 顶到位记零点后原地停在0°，不再反向微退 */
    .home_timeout_ms   = 10000U,                     /* 整轴总行程保护：超过 10 s 仍有电机未到位则停机报故障 */
};

/*外环*/
static const pid_loc_cfg_t s_gantry_angle_pid_cfg[GANTRY_MOTOR_COUNT] =
{
    [GANTRY_MOTOR_X0] = { .kp = 225.0f, .ki = 0.0f, .kd = 0.0f, .max_out = 3000.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_NONE },
    [GANTRY_MOTOR_X1] = { .kp = 225.0f, .ki = 0.0f, .kd = 0.0f, .max_out = 3000.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_NONE },
    [GANTRY_MOTOR_Z0] = { .kp = 295.0f, .ki = 0.0f, .kd = 0.0f, .max_out = 3200.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_NONE },
    [GANTRY_MOTOR_Z1] = { .kp = 295.0f, .ki = 0.0f, .kd = 0.0f, .max_out = 3200.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_NONE },
};
/*内环*/
static const pid_loc_cfg_t s_gantry_speed_pid_cfg[GANTRY_MOTOR_COUNT] =
{
    [GANTRY_MOTOR_X0] = { .kp = 16.5f, .ki = 50.0f, .kd = 0.0f, .max_out = 8000.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_INTEGRAL_LIMIT, .integral_limit = 3000.0f },
    [GANTRY_MOTOR_X1] = { .kp = 16.5f, .ki = 50.0f, .kd = 0.0f, .max_out = 8000.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_INTEGRAL_LIMIT, .integral_limit = 3000.0f },
    [GANTRY_MOTOR_Z0] = { .kp = 12.8f, .ki = 50.0f, .kd = 0.0f, .max_out = 8000.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_INTEGRAL_LIMIT, .integral_limit = 3000.0f },
    [GANTRY_MOTOR_Z1] = { .kp = 12.8f, .ki = 50.0f, .kd = 0.0f, .max_out = 8000.0f, .deadband = 0.0f, .improve = PID_LOC_IMPROVE_INTEGRAL_LIMIT, .integral_limit = 3000.0f },
};

/* 运行时 4 套独立实例：外环/内环均按电机索引一一绑定上面的默认配置 */
static pid_loc_t s_angle_pid[GANTRY_MOTOR_COUNT];
static pid_loc_t s_speed_pid[GANTRY_MOTOR_COUNT];

static gantry_ctrl_t s_gantry;
gantry_dbg_t g_gantry_dbg;
static bool s_prev_enable_all = false; /* 上一控制周期的主板 ENABLE_ALL，用于检测急停恢复上升沿 */

#if SAFE_TUNE_ENABLED
__attribute__((used)) pos_tune_t    g_gantry_x_tune    = {0};
__attribute__((used)) pos_tune_fb_t g_gantry_x_tune_fb = {0};
__attribute__((used)) pos_tune_t    g_gantry_z_tune    = {0};
__attribute__((used)) pos_tune_fb_t g_gantry_z_tune_fb = {0};
static uint32_t s_gantry_x_tune_last_seq = 0U;
static uint32_t s_gantry_z_tune_last_seq = 0U;
static bool s_tune_engaged[2] = {false, false}; /* [0]=X [1]=Z：对应轴是否处于 SWD 调参接管，退出时恢复默认 PID */
#endif

/* ==================== 基础工具 ==================== */

static float gantry_clamp(float val, float limit)
{
    if (val > limit)
    {
        return limit;
    }
    if (val < -limit)
    {
        return -limit;
    }
    return val;
}

/* 单颗电机内外环恢复为其索引下的 static const 默认配置，同时清空积分等全部运行态 */
static void gantry_pid_restore_default(uint8_t motor_idx)
{
    (void)pid_loc_init(&s_angle_pid[motor_idx], &s_gantry_angle_pid_cfg[motor_idx]);
    (void)pid_loc_init(&s_speed_pid[motor_idx], &s_gantry_speed_pid_cfg[motor_idx]);
}

/* 整轴两颗电机恢复默认参数并清电流快照：初始化、归零退出、SWD 调参退出与失能复位共用 */
static void gantry_pid_reset_axis(uint8_t axis)
{
    uint8_t base = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    for (uint8_t i = 0U; i < 2U; i++)
    {
        uint8_t idx = (uint8_t)(base + i);
        gantry_pid_restore_default(idx);
        s_gantry.given_current[idx] = 0;
    }
}

/* 轴角度软限位；min/max 同为 0 时视为尚未配置，不启用角度限位 */
static float gantry_limit_axis(float val, float min_v, float max_v)
{
    if (max_v <= min_v)
    {
        return val;
    }
    if (val < min_v)
    {
        return min_v;
    }
    if (val > max_v)
    {
        return max_v;
    }
    return val;
}

static float gantry_norm_cmd(int16_t raw_cmd)
{
    float norm = (float)raw_cmd / (float)BOARD_GANTRY_CMD_LIMIT;
    norm = gantry_clamp(norm, 1.0f);
    if (norm > s_gantry_cfg.deadband)
    {
        return norm;
    }
    if (norm < -s_gantry_cfg.deadband)
    {
        return norm;
    }
    return 0.0f;
}

/* 单颗 M2006 单圈编码器展开为逻辑方向多圈原始输出轴角度 raw_total_deg */
static float gantry_enc_update(gantry_enc_t *enc, uint16_t raw_ecd, bool reversed)
{
    if (!enc->has_last)
    {
        enc->last_ecd  = raw_ecd;
        enc->total_ecd = 0;
        enc->has_last  = true;
        return 0.0f;
    }

    int32_t delta = (int32_t)raw_ecd - (int32_t)enc->last_ecd;
    if (delta > GANTRY_HALF_ECD)
    {
        delta -= (int32_t)DJ_MOTOR_ENCODER_RESOLUTION;
    }
    if (delta < -GANTRY_HALF_ECD)
    {
        delta += (int32_t)DJ_MOTOR_ENCODER_RESOLUTION;
    }

    enc->last_ecd = raw_ecd;
    if (reversed)
    {
        delta = -delta;
    }
    enc->total_ecd += delta;
    return (float)enc->total_ecd * GANTRY_ECD_TO_OUT_DEG;
}

/* ==================== 调参钩子辅助 ==================== */

#if SAFE_TUNE_ENABLED
static void gantry_tune_deactivate(uint8_t axis)
{
    if (s_tune_engaged[axis])
    {
        /* 调参接管过的轴退出时：丢掉被 SWD 改写的 kp/ki/max_out，按索引恢复 static const 默认并清积分 */
        s_tune_engaged[axis] = false;
        gantry_pid_reset_axis(axis);
    }
    if (axis == 0U)
    {
        g_gantry_x_tune_fb.active = 0U;
        g_gantry_x_tune.enable    = 0U;
        return;
    }
    g_gantry_z_tune_fb.active = 0U;
    g_gantry_z_tune.enable    = 0U;
}

static void gantry_tune_activate(uint8_t axis)
{
    if (axis == 0U)
    {
        g_gantry_x_tune_fb.active        = 1U;
        g_gantry_x_tune_fb.limit_min_deg = s_gantry_cfg.soft_min_x_deg;
        g_gantry_x_tune_fb.limit_max_deg = s_gantry_cfg.soft_max_x_deg;
        return;
    }
    g_gantry_z_tune_fb.active        = 1U;
    g_gantry_z_tune_fb.limit_min_deg = s_gantry_cfg.soft_min_z_deg;
    g_gantry_z_tune_fb.limit_max_deg = s_gantry_cfg.soft_max_z_deg;
}
#endif

/* ==================== 回零状态/零点辅助 ==================== */

static void gantry_progress_reset(void)
{
    s_gantry.home_timer_started = false;
    s_gantry.home_start_tick    = 0U;
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        s_gantry.stall_ms[i] = 0.0f;
    }
}

static void gantry_progress_reset_axis(uint8_t axis)
{
    uint8_t base = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    for (uint8_t i = 0U; i < 2U; i++)
    {
        uint8_t idx = (uint8_t)(base + i);
        s_gantry.stall_ms[idx] = 0.0f;
    }
}

/* 整轴就绪：同轴两颗 M2006 都独立确认到位才为 true */
static bool gantry_axis_homed(uint8_t axis)
{
    uint8_t base = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    bool ready = s_gantry.homed[base];
    if (!s_gantry.homed[base + 1U])
    {
        ready = false;
    }
    return ready;
}

/* 根据整轴 homed 同步待回零目标状态（X 未完成时永远先 X，即使 Z 已保持回零） */
static gantry_home_state_e gantry_pending_state(void)
{
    if (!gantry_axis_homed(0U))
    {
        return GANTRY_HOME_X;
    }
    if (!gantry_axis_homed(1U))
    {
        return GANTRY_HOME_Z;
    }
    return GANTRY_HOME_DONE;
}

/* enable_all 0→1 上升沿：已回零轴把目标对齐当前相对角度并复位该轴双环，防 ESTOP 手推后猛抽回旧目标 */
static void gantry_resync_on_enable(const float rel_deg[GANTRY_MOTOR_COUNT])
{
    if (gantry_axis_homed(0U))
    {
        s_gantry.target_deg_x = gantry_limit_axis(rel_deg[GANTRY_MOTOR_X0],
                                                  s_gantry_cfg.soft_min_x_deg,
                                                  s_gantry_cfg.soft_max_x_deg);
        gantry_pid_reset_axis(0U);
        s_gantry.target_prev_valid[0U] = false; /* 使能刚切换：下一拍首帧只同步 target_prev，不做差分 */
    }
    if (gantry_axis_homed(1U))
    {
        s_gantry.target_deg_z = gantry_limit_axis(rel_deg[GANTRY_MOTOR_Z0],
                                                  s_gantry_cfg.soft_min_z_deg,
                                                  s_gantry_cfg.soft_max_z_deg);
        gantry_pid_reset_axis(1U);
        s_gantry.target_prev_valid[1U] = false;
    }
}

/* 仅 FDCAN1 反馈离线时调用：唯一允许清除对应轴 homed 标志的入口 */
static void gantry_invalidate_axis(uint8_t axis)
{
    gantry_home_state_e old_state = s_gantry.home_state;

    if (axis == 0U)
    {
        s_gantry.homed[GANTRY_MOTOR_X0] = false;
        s_gantry.homed[GANTRY_MOTOR_X1] = false;
        s_gantry.home_x_fault = false;
    }
    else
    {
        s_gantry.homed[GANTRY_MOTOR_Z0] = false;
        s_gantry.homed[GANTRY_MOTOR_Z1] = false;
        s_gantry.home_z_fault = false;
    }

    gantry_pid_reset_axis(axis);
    gantry_progress_reset_axis(axis);
    s_gantry.target_prev_valid[axis] = false;
#if SAFE_TUNE_ENABLED
    gantry_tune_deactivate(axis);
#endif

    gantry_home_state_e next_state = gantry_pending_state();
    if (next_state != old_state)
    {
        gantry_progress_reset();
    }
    s_gantry.home_state = next_state;
    if (next_state == (gantry_home_state_e)axis)
    {
        /* 该轴尚未回零：本轴计时重启，等待反馈恢复后重新开始确认堵转 */
        s_gantry.home_timer_started = false;
        s_gantry.home_start_tick    = 0U;
    }
}

/* ==================== 调试量/状态输出 ==================== */

static void gantry_sync_debug(const float rel_deg[GANTRY_MOTOR_COUNT],
                              bool all_online)
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        g_gantry_dbg.actual_deg[i] = rel_deg[i];
    }
    g_gantry_dbg.target_x   = s_gantry.target_deg_x;
    g_gantry_dbg.target_z   = s_gantry.target_deg_z;
    g_gantry_dbg.sync_err_x = rel_deg[GANTRY_MOTOR_X0] - rel_deg[GANTRY_MOTOR_X1];
    g_gantry_dbg.sync_err_z = rel_deg[GANTRY_MOTOR_Z0] - rel_deg[GANTRY_MOTOR_Z1];

    /* 回零故障/在线状态只保留内部状态与通信层回填，不再暴露到精简后的 g_gantry_dbg */
    bool any_fault = false;
    if (s_gantry.home_x_fault)
    {
        any_fault = true;
    }
    if (s_gantry.home_z_fault)
    {
        any_fault = true;
    }
    bool bus_fault = !all_online;
    if (any_fault)
    {
        bus_fault = true;
    }
    board_comm_slave_set_gantry(all_online, bus_fault);
}

/* 将本拍 cmd_out 写入四颗电机；四颗同属 0x200，写齐后才发一帧 */
static void gantry_write_motors(const int16_t cmd_out[GANTRY_MOTOR_COUNT])
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        (void)dj_motor_set_command(&s_gantry.motors[i], cmd_out[i]);
    }
}

/* ==================== 急停 / 主从通信超时：仅断输出，不清零点 ==================== */

static void gantry_output_off(const float rel_deg[GANTRY_MOTOR_COUNT],
                              bool all_online)
{
    /* 切入急停/失能：允许复位回零超时锁存；下次恢复 GANTRY 权限时从头重跑当前未完成轴的回零 */
    s_gantry.home_x_fault = false;
    s_gantry.home_z_fault = false;
#if SAFE_TUNE_ENABLED
    gantry_tune_deactivate(0U);
    gantry_tune_deactivate(1U);
#endif
    /* 失能/急停：四颗全部恢复 static const 默认 PID 并清积分；任一轴若刚从回零或调参退出也在此收口 */
    gantry_pid_reset_axis(0U);
    gantry_pid_reset_axis(1U);
    s_gantry.target_prev_valid[0U] = false;
    s_gantry.target_prev_valid[1U] = false;
    (void)dj_motor_zero_and_flush(s_gantry.bus, DJ_MOTOR_GROUP_200);
    gantry_progress_reset(); /* 复位回零计时与各电机 stall_ms，不改 homed/零点/目标 */

    gantry_sync_debug(rel_deg, all_online);
}

/* ==================== 正常双环输出：轴相对目标角度 + 相对反馈 ==================== */

/* 速度前馈：target_now 已过软限位；使能/归零/调参切换后的首帧只把 target_prev 同步为 target_now 并返回 0，
 * 防止首帧差分尖峰。归零状态机不调用本函数，SWD 调参接管时调用方也不调用，前馈恒为 0。 */
static float gantry_ff_calc(uint8_t axis, float target_now)
{
    float dt = s_gantry_cfg.ctrl_dt_s;
    if (!s_gantry.target_prev_valid[axis])
    {
        s_gantry.target_prev_deg[axis]   = target_now;
        s_gantry.target_prev_valid[axis] = true;
        return 0.0f;
    }

    float v_ref = (target_now - s_gantry.target_prev_deg[axis]) / dt;
    s_gantry.target_prev_deg[axis] = target_now;
    return gantry_clamp(v_ref * s_gantry_cfg.ff_rpm_per_dps, s_gantry_cfg.ff_max_rpm);
}

/* 同轴双电机实际角偏差 actual[a] - actual[b] 与限幅后的同步补偿（rpm） */
static float gantry_sync_calc(uint8_t axis, const float rel_deg[GANTRY_MOTOR_COUNT])
{
    uint8_t a = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    uint8_t b = (uint8_t)(a + 1U);
    float sync_err = rel_deg[a] - rel_deg[b];
    return gantry_clamp(s_gantry_cfg.sync_kp * sync_err, s_gantry_cfg.sync_max_rpm);
}

/* 归零完成后的同轴双电机闭环：外环比例输出 → 叠加前馈/同步补偿 → 统一限幅 → 各自速度内环 → 电流限幅。
 * ff_sync_enable=false 用于 SWD 调参接管（前馈、同步均不参与）；回零状态机自行计算，不调用本函数。 */
static void gantry_dual_loop_axis(uint8_t axis,
                                  float target_deg,
                                  const float rel_deg[GANTRY_MOTOR_COUNT],
                                  const dj_motor_feedback_t fb[GANTRY_MOTOR_COUNT],
                                  bool ff_sync_enable,
                                  int16_t cmd_out[GANTRY_MOTOR_COUNT],
                                  int16_t computed_cmd[2])
{
    uint8_t a = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    uint8_t b = (uint8_t)(a + 1U);
    uint8_t idx[2] = {a, b};

    float target_rpm[2];
    target_rpm[0] = pid_loc_calc(&s_angle_pid[a], target_deg, rel_deg[a]);
    target_rpm[1] = pid_loc_calc(&s_angle_pid[b], target_deg, rel_deg[b]);

    float ff_rpm = 0.0f;
    if (ff_sync_enable)
    {
        ff_rpm = gantry_ff_calc(axis, target_deg);
    }
    float sync_comp = 0.0f;
    if (ff_sync_enable)
    {
        sync_comp = gantry_sync_calc(axis, rel_deg);
    }

    /* 叠加顺序：外环输出 + 速度前馈；X0/Z0 减同步补偿、X1/Z1 加同步补偿；再统一限幅后送各自速度环 */
    target_rpm[0] = gantry_clamp((target_rpm[0] + ff_rpm) - sync_comp, s_gantry_cfg.target_rpm_max);
    target_rpm[1] = gantry_clamp((target_rpm[1] + ff_rpm) + sync_comp, s_gantry_cfg.target_rpm_max);

    for (uint8_t i = 0U; i < 2U; i++)
    {
        uint8_t k = idx[i];
        float out = pid_loc_calc(&s_speed_pid[k], target_rpm[i], (float)fb[k].speed_rpm);
        int16_t current = (int16_t)gantry_clamp(out, s_gantry_cfg.cmd_max);
        computed_cmd[i] = current;
#if GANTRY_ACTUATION_ENABLED
        cmd_out[k] = current;
        s_gantry.given_current[k] = current;
#else
        cmd_out[k] = 0;
        s_gantry.given_current[k] = 0;
#endif
    }
}

static void gantry_control_axis(uint8_t axis,
                                const board_cmd_t *cmd,
                                const float rel_deg[GANTRY_MOTOR_COUNT],
                                const dj_motor_feedback_t fb[GANTRY_MOTOR_COUNT],
                                int16_t cmd_out[GANTRY_MOTOR_COUNT])
{
#if SAFE_TUNE_ENABLED
    uint8_t a = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    uint8_t b = (uint8_t)(a + 1U);
#endif
    float *target = &s_gantry.target_deg_z;
    float soft_min = s_gantry_cfg.soft_min_z_deg;
    float soft_max = s_gantry_cfg.soft_max_z_deg;
    float max_dps  = s_gantry_cfg.max_dps_z;
    int16_t raw_cmd = cmd->gantry_z;
    if (axis == 0U)
    {
        target   = &s_gantry.target_deg_x;
        soft_min = s_gantry_cfg.soft_min_x_deg;
        soft_max = s_gantry_cfg.soft_max_x_deg;
        max_dps  = s_gantry_cfg.max_dps_x;
        raw_cmd  = cmd->gantry_x;
    }
    bool tune_active = false;

#if SAFE_TUNE_ENABLED
    gantry_tune_activate(axis);
    pos_tune_t *tune = &g_gantry_z_tune;
    uint32_t *last_seq = &s_gantry_z_tune_last_seq;
    if (axis == 0U)
    {
        tune     = &g_gantry_x_tune;
        last_seq = &s_gantry_x_tune_last_seq;
    }
    if (tune->enable != 0U)
    {
        /* 自动调参接管：跳过摇杆目标增量，左右两颗外环/内环同步更新；调参阶段前馈/同步补偿不参与 */
        tune_active = true;
        s_tune_engaged[axis] = true;
        s_gantry.target_prev_valid[axis] = false;
        (void)pos_tune_apply_dual(tune, last_seq,
                                  &s_angle_pid[a], &s_speed_pid[a],
                                  &s_angle_pid[b], &s_speed_pid[b],
                                  target);
    }
    else
    {
        if (s_tune_engaged[axis])
        {
            /* SWD 调参退出：丢弃被改写的 kp/ki/max_out，按循环下标 [a,b] 恢复各自默认外环/内环并清残积分 */
            s_tune_engaged[axis] = false;
            for (uint8_t i = 0U; i < 2U; i++)
            {
                uint8_t k = (uint8_t)(a + i);
                gantry_pid_restore_default(k);
                s_gantry.given_current[k] = 0;
            }
        }
        float norm_cmd = gantry_norm_cmd(raw_cmd);
        *target += norm_cmd * max_dps * s_gantry_cfg.ctrl_dt_s;
    }
#else
    float norm_cmd = gantry_norm_cmd(raw_cmd);
    *target += norm_cmd * max_dps * s_gantry_cfg.ctrl_dt_s;
#endif

    /* 软限位在调参/遥控目标写入之后统一执行，调参绝不能绕过 */
    *target = gantry_limit_axis(*target, soft_min, soft_max);

    /* 调参阶段完全旁路前馈与同步；正常闭环阶段二者均启用。前馈基于限幅后的目标角差分。 */
    int16_t computed_cmd[2] = {0, 0};
    gantry_dual_loop_axis(axis, *target, rel_deg, fb, !tune_active, cmd_out, computed_cmd);

#if SAFE_TUNE_ENABLED
    if (axis == 0U)
    {
        g_gantry_x_tune_fb.target_deg = s_gantry.target_deg_x;
        g_gantry_x_tune_fb.actual_deg = rel_deg[GANTRY_MOTOR_X0];
        g_gantry_x_tune_fb.speed_rpm  = fb[GANTRY_MOTOR_X0].speed_rpm;
        g_gantry_x_tune_fb.cmd        = computed_cmd[0];
    }
    else
    {
        g_gantry_z_tune_fb.target_deg = s_gantry.target_deg_z;
        g_gantry_z_tune_fb.actual_deg = rel_deg[GANTRY_MOTOR_Z0];
        g_gantry_z_tune_fb.speed_rpm  = fb[GANTRY_MOTOR_Z0].speed_rpm;
        g_gantry_z_tune_fb.cmd        = computed_cmd[0];
    }
#endif
}

/* 正常切出龙门架挡（enable_all=1,gantry_en=0）：已回零轴保持原目标双环锁位，忽略摇杆/调参 */
static void gantry_hold_homed(const float rel_deg[GANTRY_MOTOR_COUNT],
                              const dj_motor_feedback_t fb[GANTRY_MOTOR_COUNT],
                              bool all_online)
{
    int16_t cmd_out[GANTRY_MOTOR_COUNT] = {0, 0, 0, 0};
    int16_t computed_cmd[2] = {0, 0};
#if SAFE_TUNE_ENABLED
    /* 非龙门架挡不继续调参：若调参正接管，deactivate 内按索引恢复默认 PID，再以默认参数原地锁位 */
    gantry_tune_deactivate(0U);
    gantry_tune_deactivate(1U);
#endif
    /* 非龙门架模式不继续回零：清各电机 stall_ms；仅复位未整轴就绪的 PID，已回零轴继续锁位 */
    gantry_progress_reset();
    if (!gantry_axis_homed(0U))
    {
        gantry_pid_reset_axis(0U);
    }
    if (!gantry_axis_homed(1U))
    {
        gantry_pid_reset_axis(1U);
    }

    for (uint8_t axis = 0U; axis < 2U; axis++)
    {
        bool homed = gantry_axis_homed(0U);
        float *target = &s_gantry.target_deg_x;
        float soft_min = s_gantry_cfg.soft_min_x_deg;
        float soft_max = s_gantry_cfg.soft_max_x_deg;
        if (axis == 1U)
        {
            homed    = gantry_axis_homed(1U);
            target   = &s_gantry.target_deg_z;
            soft_min = s_gantry_cfg.soft_min_z_deg;
            soft_max = s_gantry_cfg.soft_max_z_deg;
        }
        if (!homed)
        {
            continue;
        }
        *target = gantry_limit_axis(*target, soft_min, soft_max);
        /* 已回零轴保持闭环锁位：目标不随摇杆变化，故前馈差分恒为 0；同步环在归零完成后照常纠偏 */
        gantry_dual_loop_axis(axis, *target, rel_deg, fb, true, cmd_out, computed_cmd);
    }

    gantry_write_motors(cmd_out);
    gantry_sync_debug(rel_deg, all_online);
}

/* ==================== 低流堵转回零状态机 ==================== */

#if GANTRY_HOMING_ENABLED
static void gantry_home_axis(uint8_t axis,
                             const float raw_deg[GANTRY_MOTOR_COUNT],
                             const dj_motor_feedback_t fb[GANTRY_MOTOR_COUNT],
                             uint32_t now_tick,
                             int16_t cmd_out[GANTRY_MOTOR_COUNT])
{
    uint8_t a = (axis == 0U) ? GANTRY_MOTOR_X0 : GANTRY_MOTOR_Z0;
    uint8_t b = (uint8_t)(a + 1U);
    uint8_t idx[2] = {a, b};
    float home_dir = s_gantry_cfg.z_home_dir;
    float home_cmd_max = s_gantry_cfg.z_home_cmd_max;
    float *target = &s_gantry.target_deg_z;
    if (axis == 0U)
    {
        home_dir     = s_gantry_cfg.x_home_dir;
        home_cmd_max = s_gantry_cfg.x_home_cmd_max;
        target       = &s_gantry.target_deg_x;
    }
    /* 回零阶段严格关闭前馈与同步：每拍都让差分基线失效，归零完成后首帧只做 target_prev 同步 */
    s_gantry.target_prev_valid[axis] = false;

    if (!s_gantry.home_timer_started)
    {
        /* 进入本轴回零：两颗电机全部重新开始独立拨盘卡弹流程，清零点标志/滤波/PID 并切回低限流 */
        s_gantry.home_timer_started = true;
        s_gantry.home_start_tick    = now_tick;
        for (uint8_t i = 0U; i < 2U; i++)
        {
            uint8_t k = idx[i];
            s_gantry.homed[k]           = false;
            s_gantry.stall_ms[k]        = 0.0f;
            s_gantry.home_target[k]     = raw_deg[k];
            s_gantry.given_current[k]   = 0;
            /* 每颗电机按自身索引取回默认配置，再把内环 max_out 临时收紧到该轴回零低限流 */
            gantry_pid_restore_default(k);
            s_speed_pid[k].cfg.max_out = home_cmd_max;
        }
    }

    if ((uint32_t)(now_tick - s_gantry.home_start_tick) >= s_gantry_cfg.home_timeout_ms)
    {
        /* 整轴总超时（只防断皮带/空转/方向反，不参与卡弹到位判断）：该轴停机锁存故障 */
        if (axis == 0U)
        {
            s_gantry.home_x_fault = true;
        }
        else
        {
            s_gantry.home_z_fault = true;
        }
        gantry_pid_reset_axis(axis); /* 超时退出回零：两颗均恢复默认外环/内环配置并清积分/电流快照 */
        gantry_progress_reset();
        return;
    }

    float dt    = s_gantry_cfg.ctrl_dt_s;
    float dt_ms = dt * 1000.0f;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        uint8_t k = idx[i];
        if (!s_gantry.homed[k])
        {
            /* 单电机独立匀速牵引原始角度目标，并限制目标沿回零方向最多领先实际 raw 30° */
            float next_target = s_gantry.home_target[k] + (home_dir * s_gantry_cfg.home_slew_dps * dt);
            float lead_bound  = raw_deg[k] + (home_dir * s_gantry_cfg.home_lead_limit_deg);
            if (home_dir > 0.0f)
            {
                if (next_target > lead_bound)
                {
                    next_target = lead_bound;
                }
            }
            else
            {
                if (next_target < lead_bound)
                {
                    next_target = lead_bound;
                }
            }
            s_gantry.home_target[k] = next_target;

            /* 该电机独立走原有位置外环→速度内环，目标/反馈都用 raw_total_deg，内环 max_out 已限到本轴回零限流 */
            float target_rpm = pid_loc_calc(&s_angle_pid[k], next_target, raw_deg[k]);
            float out_f      = pid_loc_calc(&s_speed_pid[k], target_rpm, (float)fb[k].speed_rpm);
            int16_t current  = (int16_t)gantry_clamp(out_f, home_cmd_max);
            s_gantry.given_current[k]   = current;
            cmd_out[k]                   = current;

            /* 两层卡弹判断：位置追不上、电流确实大、转速确实低，三者缺一不可 */
            bool pos_not_reached = false;
            if (fabsf(next_target - raw_deg[k]) > s_gantry_cfg.stall_pos_err_deg)
            {
                pos_not_reached = true;
            }
            bool current_rising = false;
            if (fabsf((float)current) > s_gantry_cfg.stall_current_min)
            {
                current_rising = true;
            }
            bool speed_stuck = false;
            if (fabsf((float)fb[k].speed_rpm) < s_gantry_cfg.stall_rpm_thresh)
            {
                speed_stuck = true;
            }

            bool all_stall_conditions = false;
            if (pos_not_reached)
            {
                if (current_rising)
                {
                    if (speed_stuck)
                    {
                        all_stall_conditions = true;
                    }
                }
            }

            if (all_stall_conditions)
            {
                s_gantry.stall_ms[k] += dt_ms;
            }
            else
            {
                s_gantry.stall_ms[k] = 0.0f;
            }

            if (s_gantry.stall_ms[k] >= s_gantry_cfg.stall_ms_confirm)
            {
                /* 该颗独立到位：记录自身零点，彻底清外环/内环积分，之后原地低限流锁 0° 等同伴 */
                s_gantry.zero_offset_deg[k] = raw_deg[k];
                pid_loc_reset(&s_angle_pid[k]);
                pid_loc_reset(&s_speed_pid[k]);
                s_gantry.homed[k]           = true;
                s_gantry.given_current[k]   = 0;
                cmd_out[k]                  = 0;
            }
        }
        else
        {
    /* 本颗已到位、同轴另一颗仍在找零：保持低 max_out，不提前恢复/移动，原地双环锁在自己的零点 */
            float rel_deg = raw_deg[k] - s_gantry.zero_offset_deg[k];
            s_speed_pid[k].cfg.max_out = home_cmd_max;
            float target_rpm = pid_loc_calc(&s_angle_pid[k], 0.0f, rel_deg);
            float out_f      = pid_loc_calc(&s_speed_pid[k], target_rpm, (float)fb[k].speed_rpm);
            int16_t current  = (int16_t)gantry_clamp(out_f, home_cmd_max);
            s_gantry.given_current[k]   = current;
            cmd_out[k]                   = current;
        }
    }

    /* 整轴收尾：只有本轴两颗都 homed 才按索引恢复两颗的默认外环/内环配置（8000 限流、kp/ki/积分限幅等）、
     * 清积分与电流快照，设共享目标 home_backoff_deg（当前 0°）并切下一轴，绝不提前 */
    if (gantry_axis_homed(axis))
    {
        gantry_pid_reset_axis(axis);
        cmd_out[a] = 0;
        cmd_out[b] = 0;
        *target = s_gantry_cfg.home_backoff_deg;
        s_gantry.target_prev_valid[axis] = false; /* 归零刚完成：下一拍正常双环首帧只同步 target_prev，前馈为 0 */
        gantry_progress_reset();

        if (axis == 0U)
        {
            s_gantry.home_x_fault = false;
            s_gantry.home_state   = GANTRY_HOME_DONE;
            if (!gantry_axis_homed(1U))
            {
                s_gantry.home_state = GANTRY_HOME_Z;
            }
        }
        else
        {
            s_gantry.home_z_fault = false;
            s_gantry.home_state   = GANTRY_HOME_DONE;
            if (!gantry_axis_homed(0U))
            {
                s_gantry.home_state = GANTRY_HOME_X;
            }
        }
    }
}
#endif /* GANTRY_HOMING_ENABLED */

/* 调试期跳过回零：两轴首次都有有效反馈时，直接以当前原始角度写入零点并锁定目标 0° */
#if !GANTRY_HOMING_ENABLED
static void gantry_reference_current(const float raw_deg[GANTRY_MOTOR_COUNT],
                                     const bool motor_online[GANTRY_MOTOR_COUNT])
{
    if (!gantry_axis_homed(0U))
    {
        if (motor_online[GANTRY_MOTOR_X0])
        {
            if (motor_online[GANTRY_MOTOR_X1])
            {
                s_gantry.zero_offset_deg[GANTRY_MOTOR_X0] = raw_deg[GANTRY_MOTOR_X0];
                s_gantry.zero_offset_deg[GANTRY_MOTOR_X1] = raw_deg[GANTRY_MOTOR_X1];
                s_gantry.target_deg_x                 = 0.0f;
                s_gantry.homed[GANTRY_MOTOR_X0]            = true;
                s_gantry.homed[GANTRY_MOTOR_X1]            = true;
            }
        }
    }

    if (!gantry_axis_homed(1U))
    {
        if (motor_online[GANTRY_MOTOR_Z0])
        {
            if (motor_online[GANTRY_MOTOR_Z1])
            {
                s_gantry.zero_offset_deg[GANTRY_MOTOR_Z0] = raw_deg[GANTRY_MOTOR_Z0];
                s_gantry.zero_offset_deg[GANTRY_MOTOR_Z1] = raw_deg[GANTRY_MOTOR_Z1];
                s_gantry.target_deg_z                 = 0.0f;
                s_gantry.homed[GANTRY_MOTOR_Z0]            = true;
                s_gantry.homed[GANTRY_MOTOR_Z1]            = true;
            }
        }
    }

    if (!gantry_axis_homed(0U))
    {
        s_gantry.home_state = GANTRY_HOME_X;
        return;
    }
    if (!gantry_axis_homed(1U))
    {
        s_gantry.home_state = GANTRY_HOME_Z;
        return;
    }
    s_gantry.home_state = GANTRY_HOME_DONE;
}
#endif /* !GANTRY_HOMING_ENABLED */

/* ==================== 对外接口 ==================== */

err_t gantry_control_init(dj_motor_bus_t *can1_bus)
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        err_t ret = dj_motor_init(&s_gantry.motors[i], can1_bus, DJ_MOTOR_M2006,
                                  s_gantry_cfg.motor_id[i], s_gantry_cfg.reversed[i]);
        if (ret != OK)
        {
            return ret;
        }
    }

    s_gantry.bus        = can1_bus;
    s_gantry.home_state = GANTRY_HOME_X;
    s_prev_enable_all   = false;
    s_gantry.inited     = true;
    return OK;
}

void gantry_pid_init(void)
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        /* 4 套独立实例，按同一循环下标 i 绑定各自的外环/内环 static const 默认配置 */
        (void)pid_loc_init(&s_angle_pid[i], &s_gantry_angle_pid_cfg[i]);
        (void)pid_loc_init(&s_speed_pid[i], &s_gantry_speed_pid_cfg[i]);
    }
    /* 外环限速已放开到各 cfg 的 max_out=3000 rpm，不再做额外覆盖；前馈基线从首帧重新同步 */
    s_gantry.target_prev_valid[0U] = false;
    s_gantry.target_prev_valid[1U] = false;
#if !GANTRY_HOMING_ENABLED
    s_gantry.home_state = GANTRY_HOME_X;
#endif
}

void Gantry_Mode(void)
{
    if (!s_gantry.inited)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();
    dj_motor_feedback_t fb[GANTRY_MOTOR_COUNT];
    float raw_deg[GANTRY_MOTOR_COUNT] = {0};
    bool motor_online[GANTRY_MOTOR_COUNT] = {false};

    /* ---------- 1. 读四轮反馈，维护原始多圈角度与单电机在线状态 ---------- */
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        if (dj_motor_get_feedback(&s_gantry.motors[i], &fb[i]) != OK)
        {
            fb[i].speed_rpm = 0;
            continue;
        }
        raw_deg[i]      = gantry_enc_update(&s_gantry.enc[i], fb[i].encoder_raw, s_gantry_cfg.reversed[i]);
        motor_online[i] = dj_motor_is_online(&s_gantry.motors[i], now_tick, s_gantry_cfg.offline_ms);
    }

    /* ---------- 2. FDCAN1 电机离线：唯一允许清 homed 的来源（分轴独立） ---------- */
    if (!motor_online[GANTRY_MOTOR_X0])
    {
        gantry_invalidate_axis(0U);
    }
    if (!motor_online[GANTRY_MOTOR_X1])
    {
        gantry_invalidate_axis(0U);
    }
    if (!motor_online[GANTRY_MOTOR_Z0])
    {
        gantry_invalidate_axis(1U);
    }
    if (!motor_online[GANTRY_MOTOR_Z1])
    {
        gantry_invalidate_axis(1U);
    }

    bool all_online = true;
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        if (!motor_online[i])
        {
            all_online = false;
        }
    }

#if !GANTRY_HOMING_ENABLED
    /* 调试期跳过回零：首次有效反馈即建立零点（无论当前是否在龙门架挡） */
    gantry_reference_current(raw_deg, motor_online);
#endif

    float rel_deg[GANTRY_MOTOR_COUNT];
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        rel_deg[i] = raw_deg[i] - s_gantry.zero_offset_deg[i];
    }

    /* ---------- 3. 主板心跳/命令：超时或 ENABLE_ALL=0 → 仅断输出，不清零点 ---------- */
    board_cmd_t cmd;
    bool cmd_ok = board_comm_slave_get_cmd(now_tick, &cmd);
    bool enable_all = false;
    bool gantry_en = false;
    if (cmd_ok)
    {
        if ((cmd.flags & BOARD_FLAG_ENABLE_ALL) != 0U)
        {
            enable_all = true;
        }
        if ((cmd.flags & BOARD_FLAG_GANTRY_EN) != 0U)
        {
            gantry_en = true;
        }
    }

    /* 急停/通信丢失解除的上升沿：按当前实际角度原地接管，不沿用急停前的旧目标 */
    if (enable_all)
    {
        if (!s_prev_enable_all)
        {
            gantry_resync_on_enable(rel_deg);
        }
    }
    s_prev_enable_all = enable_all;

    if (!enable_all)
    {
        gantry_output_off(rel_deg, all_online);
        return;
    }

    /* ---------- 4. 正常切出龙门架挡：不清 homed，已回零轴原地双环锁位 ---------- */
    if (!gantry_en)
    {
        gantry_hold_homed(rel_deg, fb, all_online);
        return;
    }

    /* ---------- 5. 龙门架模式：按需回零；未回零轴完全屏蔽摇杆/调参 ---------- */
#if GANTRY_HOMING_ENABLED
    int16_t cmd_out[GANTRY_MOTOR_COUNT] = {0, 0, 0, 0};

    if (!gantry_axis_homed(0U))
    {
#if SAFE_TUNE_ENABLED
        gantry_tune_deactivate(0U);
#endif
        if (s_gantry.home_state == GANTRY_HOME_X)
        {
            bool x_online = motor_online[GANTRY_MOTOR_X0];
            if (!motor_online[GANTRY_MOTOR_X1])
            {
                x_online = false;
            }
            if (x_online)
            {
                if (!s_gantry.home_x_fault)
                {
                    gantry_home_axis(0U, raw_deg, fb, now_tick, cmd_out);
                }
            }
        }
    }

    if (gantry_axis_homed(0U))
    {
        if (!gantry_axis_homed(1U))
        {
#if SAFE_TUNE_ENABLED
            gantry_tune_deactivate(1U);
#endif
            if (s_gantry.home_state == GANTRY_HOME_Z)
            {
                bool z_online = motor_online[GANTRY_MOTOR_Z0];
                if (!motor_online[GANTRY_MOTOR_Z1])
                {
                    z_online = false;
                }
                if (z_online)
                {
                    if (!s_gantry.home_z_fault)
                    {
                        gantry_home_axis(1U, raw_deg, fb, now_tick, cmd_out);
                    }
                }
            }
        }
    }

    /* 回零可能刚更新零点偏移，重新计算相对零点角度 */
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        rel_deg[i] = raw_deg[i] - s_gantry.zero_offset_deg[i];
    }
#else
    int16_t cmd_out[GANTRY_MOTOR_COUNT] = {0, 0, 0, 0};
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        rel_deg[i] = raw_deg[i] - s_gantry.zero_offset_deg[i];
    }
#endif

    /* ---------- 6. 已回零轴运行正常/调参双环；未回零/故障轴保持 0 输出 ---------- */
    if (gantry_axis_homed(0U))
    {
        gantry_control_axis(0U, &cmd, rel_deg, fb, cmd_out);
    }

    if (gantry_axis_homed(1U))
    {
        gantry_control_axis(1U, &cmd, rel_deg, fb, cmd_out);
    }

    /* ---------- 7. 四颗写齐发一帧；回零/正常/保持输出均在 cmd_out 内 ---------- */
    gantry_write_motors(cmd_out);
    gantry_sync_debug(rel_deg, all_online);
}
