/**
 * @file friction_control.h
 * @brief 从板摩擦轮控制接口（2×M3508，FDCAN2 ID 1/2，组 0x200）
 */
#ifndef CALCULATE_FRICTION_CONTROL_H
#define CALCULATE_FRICTION_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "pid_incremental.h"

#define FRICTION_MOTOR_COUNT    (2U)

typedef enum
{
    FRICTION_WHEEL_L = 0,
    FRICTION_WHEEL_R = 1
} friction_wheel_idx_e;

typedef struct
{
    dj_motor_bus_t *bus;
    dj_motor_t      motors[FRICTION_MOTOR_COUNT];
    pid_inc_t       pid_speed[FRICTION_MOTOR_COUNT];
    bool            inited;
} friction_ctrl_t;

typedef struct
{
    float   target_rpm;
    int16_t speed_rpm[FRICTION_MOTOR_COUNT];
    int16_t cmd[FRICTION_MOTOR_COUNT];
    uint8_t ready;
    uint8_t online;
} friction_dbg_t;

extern friction_dbg_t g_friction_dbg;

err_t friction_control_init(dj_motor_bus_t *can2_bus);
void  friction_pid_init(void);
void  Friction_Mode(void);

#endif /* CALCULATE_FRICTION_CONTROL_H */
