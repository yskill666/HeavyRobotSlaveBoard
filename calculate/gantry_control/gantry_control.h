/**
 * @file gantry_control.h
 * @brief 从板龙门架控制接口（4×M2006，FDCAN1 ID 1~4，组 0x200）
 */
#ifndef CALCULATE_GANTRY_CONTROL_H
#define CALCULATE_GANTRY_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "pid_location.h"

/* 龙门架电机索引枚举，固定 [X0, X1, Z0, Z1]，与 4 套 PID 配置数组下标一一对应 */
typedef enum
{
    GANTRY_MOTOR_X0 = 0,    /* X 轴（前后，gantry_x）：ID 3，反馈 0x203 */
    GANTRY_MOTOR_X1 = 1,    /* X 轴（前后，gantry_x）：ID 4，反馈 0x204 */
    GANTRY_MOTOR_Z0 = 2,    /* Z 轴（上下，gantry_z）：ID 1，反馈 0x201 */
    GANTRY_MOTOR_Z1 = 3,    /* Z 轴（上下，gantry_z）：ID 2，反馈 0x202 */
    GANTRY_MOTOR_COUNT = 4
} gantry_motor_index_e;

typedef enum
{
    GANTRY_HOME_X = 0,      /* 正在/待执行 X 轴回零 */
    GANTRY_HOME_Z = 1,      /* 正在/待执行 Z 轴回零 */
    GANTRY_HOME_DONE = 2    /* X、Z 均已完成回零 */
} gantry_home_state_e;

/* 单颗 M2006 编码器多圈展开状态（转子单圈 8192 计数） */
typedef struct
{
    uint16_t last_ecd;
    int32_t  total_ecd;
    bool     has_last;
} gantry_enc_t;

typedef struct
{
    dj_motor_bus_t *bus;
    dj_motor_t      motors[GANTRY_MOTOR_COUNT];
    gantry_enc_t    enc[GANTRY_MOTOR_COUNT];
    float           zero_offset_deg[GANTRY_MOTOR_COUNT]; /* 各电机零位原始输出轴角度（deg） */
    float           target_deg_x;                  /* X 轴共享目标角（相对零点，输出轴多圈 deg） */
    float           target_deg_z;                  /* Z 轴共享目标角（相对零点，输出轴多圈 deg） */
    bool            homed[GANTRY_MOTOR_COUNT];     /* 各 M2006 独立到位/零点已建立标志 */
    float           home_target[GANTRY_MOTOR_COUNT]; /* 回零期间各电机独立原始角度目标（raw deg） */
    float           stall_ms[GANTRY_MOTOR_COUNT];  /* 各电机三条件同时成立的连续滤波时间（ms） */
    int16_t         given_current[GANTRY_MOTOR_COUNT]; /* 本拍实际给定电流指令快照 */
    gantry_home_state_e home_state;                /* 串行回零状态：X → Z → DONE */
    bool            home_x_fault;                  /* X 轴回零超时故障锁存（急停/离线复位） */
    bool            home_z_fault;                  /* Z 轴回零超时故障锁存 */
    bool            home_timer_started;            /* 当前回零轴计时是否已启动 */
    uint32_t        home_start_tick;               /* 当前回零轴起始 HAL tick */
    float           target_prev_deg[2];            /* 速度前馈用上一拍限幅目标角 [0]=X [1]=Z（deg） */
    bool            target_prev_valid[2];          /* 上一拍目标角是否有效；非正常闭环阶段清零 */
    bool            inited;
} gantry_ctrl_t;

typedef struct
{
    float target_x;                         /* X 轴目标角度 (deg) */
    float target_z;                         /* Z 轴目标角度 (deg) */
    float actual_deg[GANTRY_MOTOR_COUNT];   /* 4 电机零点校准后实际角度 [X0, X1, Z0, Z1] (deg) */
    float sync_err_x;                       /* X 轴双电机偏差 actual_deg[X0] - actual_deg[X1] (deg) */
    float sync_err_z;                       /* Z 轴双电机偏差 actual_deg[Z0] - actual_deg[Z1] (deg) */
} gantry_dbg_t;

extern gantry_dbg_t g_gantry_dbg;

err_t gantry_control_init(dj_motor_bus_t *can1_bus);
void  gantry_pid_init(void);
void  Gantry_Mode(void);

#endif /* CALCULATE_GANTRY_CONTROL_H */
