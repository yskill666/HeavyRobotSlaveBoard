/**
 * @file gantry_control.c
 * @brief 从板龙门架（2 颗前后 + 2 颗升降 M3508 速度环）控制实现
 */
#include "gantry_control.h"

#include "board_comm_slave.h"
#include "main.h"

/* 0: 只解算不发电流（首测安全锁）；1: 正常发电流 */
#define GANTRY_ACTUATION_ENABLED    (0)

typedef struct
{
    uint8_t  motor_id[GANTRY_MOTOR_COUNT];
    bool     reversed[GANTRY_MOTOR_COUNT];
    float    max_rpm_x;
    float    max_rpm_z;
    float    deadband;
    float    cmd_max;
    uint32_t offline_ms;
} gantry_cfg_t;

static const gantry_cfg_t s_gantry_cfg =
{
    .motor_id   = {1U, 2U, 3U, 4U},          /* FDCAN1 组 0x200 槽 0~3，反馈 0x201~0x204 */
    .reversed   = {false, true, false, true}, /* 左右对装默认一正一反，实测后按需调整 */
    .max_rpm_x  = 2000.0f,                   /* 前后满杆转子 RPM 上限（首测保守值） */
    .max_rpm_z  = 2000.0f,                   /* 升降满杆转子 RPM 上限（首测保守值） */
    .deadband   = 0.05f,                     /* 归一化死区 */
    .cmd_max    = 10000.0f,                  /* 电流指令上限（M3508 协议最大 16384） */
    .offline_ms = 50U,
};

static const pid_inc_cfg_t s_speed_pid_cfg =
{
    .kp       = 12.0f,
    .ki       = 50.0f,
    .kd       = 0.0f,
    .max_out  = 10000.0f,
    .deadband = 0.0f,
    .improve  = PID_INC_IMPROVE_NONE,
};

static gantry_ctrl_t s_gantry;
gantry_dbg_t g_gantry_dbg;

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

static void gantry_stop(bool all_online)
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        pid_inc_reset(&s_gantry.pid_speed[i]);
        g_gantry_dbg.target_rpm[i] = 0.0f;
        g_gantry_dbg.cmd[i]        = 0;
    }
    (void)dj_motor_zero_and_flush(s_gantry.bus, DJ_MOTOR_GROUP_200);

    g_gantry_dbg.online  = all_online ? 1U : 0U;
    g_gantry_dbg.enabled = 0U;

    board_comm_slave_set_gantry(all_online, !all_online);
}

err_t gantry_control_init(dj_motor_bus_t *can1_bus)
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        err_t ret = dj_motor_init(&s_gantry.motors[i], can1_bus, DJ_MOTOR_M3508,
                                  s_gantry_cfg.motor_id[i], s_gantry_cfg.reversed[i]);
        if (ret != OK)
        {
            return ret;
        }
    }

    s_gantry.bus    = can1_bus;
    s_gantry.inited = true;
    return OK;
}

void gantry_pid_init(void)
{
    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        (void)pid_inc_init(&s_gantry.pid_speed[i], &s_speed_pid_cfg);
    }
}

void Gantry_Mode(void)
{
    if (!s_gantry.inited)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();
    dj_motor_feedback_t fb[GANTRY_MOTOR_COUNT];
    bool all_online = true;

    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        if (dj_motor_get_feedback(&s_gantry.motors[i], &fb[i]) != OK)
        {
            fb[i].speed_rpm = 0;
            all_online      = false;
            continue;
        }
        g_gantry_dbg.speed_rpm[i] = fb[i].speed_rpm;

        if (!dj_motor_is_online(&s_gantry.motors[i], now_tick, s_gantry_cfg.offline_ms))
        {
            all_online = false;
        }
    }

    board_cmd_t cmd;
    if (!board_comm_slave_get_cmd(now_tick, &cmd))
    {
        gantry_stop(all_online);
        return;
    }

    if ((cmd.flags & BOARD_FLAG_ENABLE_ALL) == 0U)
    {
        gantry_stop(all_online);
        return;
    }

    if ((cmd.flags & BOARD_FLAG_GANTRY_EN) == 0U)
    {
        gantry_stop(all_online);
        return;
    }

    if (!all_online)
    {
        gantry_stop(false);
        return;
    }

    float x_rpm = gantry_norm_cmd(cmd.gantry_x) * s_gantry_cfg.max_rpm_x;
    float z_rpm = gantry_norm_cmd(cmd.gantry_z) * s_gantry_cfg.max_rpm_z;

    float target[GANTRY_MOTOR_COUNT] =
    {
        [GANTRY_X_L] = x_rpm,
        [GANTRY_X_R] = x_rpm,
        [GANTRY_Z_L] = z_rpm,
        [GANTRY_Z_R] = z_rpm,
    };

    for (uint8_t i = 0U; i < GANTRY_MOTOR_COUNT; i++)
    {
        float out = pid_inc_calc(&s_gantry.pid_speed[i],
                                 target[i],
                                 (float)fb[i].speed_rpm);
        int16_t current = (int16_t)gantry_clamp(out, s_gantry_cfg.cmd_max);

        g_gantry_dbg.target_rpm[i] = target[i];
        g_gantry_dbg.cmd[i]        = current;

#if GANTRY_ACTUATION_ENABLED
        (void)dj_motor_set_command(&s_gantry.motors[i], current);
#else
        (void)dj_motor_set_command(&s_gantry.motors[i], 0);
#endif
    }

    g_gantry_dbg.online  = 1U;
    g_gantry_dbg.enabled = 1U;

    board_comm_slave_set_gantry(true, false);
}
