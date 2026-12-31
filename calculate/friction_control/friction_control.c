/**
 * @file friction_control.c
 * @brief 从板双摩擦轮（2×M3508 反向对转速度环）控制实现
 */
#include "friction_control.h"

#include <math.h>
#include "board_comm_slave.h"
#include "main.h"

/* 0: 只解算不发电流（首测安全锁）；1: 正常发电流 */
#define FRICTION_ACTUATION_ENABLED  (1)

typedef struct
{
    uint8_t  motor_id[FRICTION_MOTOR_COUNT];
    bool     reversed[FRICTION_MOTOR_COUNT];
    float    target_rpm;
    float    ready_tol_rpm;
    float    cmd_max;
    uint32_t offline_ms;
} friction_cfg_t;

static const friction_cfg_t s_fric_cfg =
{
    .motor_id      = {1U, 2U},      /* FDCAN2 组 0x200 槽 0/1，反馈 0x201/0x202 */
    .reversed      = {false, true}, /* 反向对转；出弹方向相反时对调 */
    .target_rpm    = 5000.0f,       /* 逻辑正方向目标转子 RPM */
    .ready_tol_rpm = 300.0f,        /* 判定 friction_ready 的容差 */
    .cmd_max       = 12000.0f,
    .offline_ms    = 50U,
};

static const pid_inc_cfg_t s_speed_pid_cfg =
{
    .kp       = 12.0f,
    .ki       = 50.0f,
    .kd       = 0.0f,
    .max_out  = 12000.0f,
    .deadband = 0.0f,
    .improve  = PID_INC_IMPROVE_NONE,
};

static friction_ctrl_t s_fric;
friction_dbg_t g_friction_dbg;

static float fric_clamp(float val, float limit)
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

static void fric_stop(int16_t rpm_l, int16_t rpm_r, bool all_online)
{
    for (uint8_t i = 0U; i < FRICTION_MOTOR_COUNT; i++)
    {
        pid_inc_reset(&s_fric.pid_speed[i]);
        g_friction_dbg.cmd[i] = 0;
    }
    (void)dj_motor_zero_and_flush(s_fric.bus, DJ_MOTOR_GROUP_200);

    g_friction_dbg.target_rpm = 0.0f;
    g_friction_dbg.ready      = 0U;
    g_friction_dbg.online     = all_online ? 1U : 0U;

    board_comm_slave_set_friction(false, rpm_l, rpm_r);
}

err_t friction_control_init(dj_motor_bus_t *can2_bus)
{
    for (uint8_t i = 0U; i < FRICTION_MOTOR_COUNT; i++)
    {
        err_t ret = dj_motor_init(&s_fric.motors[i], can2_bus, DJ_MOTOR_M3508,
                                  s_fric_cfg.motor_id[i], s_fric_cfg.reversed[i]);
        if (ret != OK)
        {
            return ret;
        }
    }

    s_fric.bus    = can2_bus;
    s_fric.inited = true;
    return OK;
}

void friction_pid_init(void)
{
    for (uint8_t i = 0U; i < FRICTION_MOTOR_COUNT; i++)
    {
        (void)pid_inc_init(&s_fric.pid_speed[i], &s_speed_pid_cfg);
    }
}

void Friction_Mode(void)
{
    if (!s_fric.inited)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();
    dj_motor_feedback_t fb[FRICTION_MOTOR_COUNT];
    bool all_online = true;

    for (uint8_t i = 0U; i < FRICTION_MOTOR_COUNT; i++)
    {
        if (dj_motor_get_feedback(&s_fric.motors[i], &fb[i]) != OK)
        {
            fb[i].speed_rpm = 0;
            all_online      = false;
            continue;
        }
        g_friction_dbg.speed_rpm[i] = fb[i].speed_rpm;

        if (!dj_motor_is_online(&s_fric.motors[i], now_tick, s_fric_cfg.offline_ms))
        {
            all_online = false;
        }
    }

    int16_t rpm_l = fb[FRICTION_WHEEL_L].speed_rpm;
    int16_t rpm_r = fb[FRICTION_WHEEL_R].speed_rpm;

    board_cmd_t cmd;
    if (!board_comm_slave_get_cmd(now_tick, &cmd))
    {
        fric_stop(rpm_l, rpm_r, all_online);
        return;
    }

    if ((cmd.flags & BOARD_FLAG_ENABLE_ALL) == 0U)
    {
        fric_stop(rpm_l, rpm_r, all_online);
        return;
    }

    if ((cmd.flags & BOARD_FLAG_FRICTION_EN) == 0U)
    {
        fric_stop(rpm_l, rpm_r, all_online);
        return;
    }

    if (!all_online)
    {
        fric_stop(rpm_l, rpm_r, false);
        return;
    }

    bool ready = true;
    for (uint8_t i = 0U; i < FRICTION_MOTOR_COUNT; i++)
    {
        float out = pid_inc_calc(&s_fric.pid_speed[i],
                                 s_fric_cfg.target_rpm,
                                 (float)fb[i].speed_rpm);
        int16_t current = (int16_t)fric_clamp(out, s_fric_cfg.cmd_max);
        g_friction_dbg.cmd[i] = current;

        if (fabsf((float)fb[i].speed_rpm - s_fric_cfg.target_rpm) > s_fric_cfg.ready_tol_rpm)
        {
            ready = false;
        }

#if FRICTION_ACTUATION_ENABLED
        (void)dj_motor_set_command(&s_fric.motors[i], current);
#else
        (void)dj_motor_set_command(&s_fric.motors[i], 0);
#endif
    }

    g_friction_dbg.target_rpm = s_fric_cfg.target_rpm;
    g_friction_dbg.ready      = ready ? 1U : 0U;
    g_friction_dbg.online     = 1U;

    board_comm_slave_set_friction(ready, rpm_l, rpm_r);
}
