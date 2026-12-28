/**
 * @file gantry_control.h
 * @brief 从板龙门架控制接口（4×M3508，FDCAN1 ID 1~4，组 0x200）
 */
#ifndef CALCULATE_GANTRY_CONTROL_H
#define CALCULATE_GANTRY_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "pid_incremental.h"

#define GANTRY_MOTOR_COUNT  (4U)

typedef enum
{
    GANTRY_X_L = 0, /* 前后左：ID 1 */
    GANTRY_X_R = 1, /* 前后右：ID 2 */
    GANTRY_Z_L = 2, /* 升降左：ID 3 */
    GANTRY_Z_R = 3  /* 升降右：ID 4 */
} gantry_motor_idx_e;

typedef struct
{
    dj_motor_bus_t *bus;
    dj_motor_t      motors[GANTRY_MOTOR_COUNT];
    pid_inc_t       pid_speed[GANTRY_MOTOR_COUNT];
    bool            inited;
} gantry_ctrl_t;

typedef struct
{
    float   target_rpm[GANTRY_MOTOR_COUNT];
    int16_t speed_rpm[GANTRY_MOTOR_COUNT];
    int16_t cmd[GANTRY_MOTOR_COUNT];
    uint8_t online;
    uint8_t enabled;
} gantry_dbg_t;

extern gantry_dbg_t g_gantry_dbg;

err_t gantry_control_init(dj_motor_bus_t *can1_bus);
void  gantry_pid_init(void);
void  Gantry_Mode(void);

#endif /* CALCULATE_GANTRY_CONTROL_H */
