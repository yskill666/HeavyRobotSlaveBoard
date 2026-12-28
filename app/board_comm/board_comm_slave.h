/**
 * @file board_comm_slave.h
 * @brief 从板侧 FDCAN3 主从通信接口（0x300 接收 / 0x301 发送）
 */
#ifndef APP_BOARD_COMM_SLAVE_H
#define APP_BOARD_COMM_SLAVE_H

#include <stdbool.h>
#include <stdint.h>
#include "board_comm_def.h"
#include "comp_cmd.h"

/* 供 Live Watch 观测 */
typedef struct
{
    uint8_t rx_flags;
    uint8_t rx_seq;
    int16_t rx_gantry_x;
    int16_t rx_gantry_z;
    uint8_t tx_status;
    uint8_t tx_seq;
    int16_t tx_rpm_l;
    int16_t tx_rpm_r;
    uint8_t online;
} board_slave_dbg_t;

extern board_slave_dbg_t g_slave_board_dbg;

/**
 * @brief 订阅 FDCAN3 的 0x300 命令帧（须在 bsp_can_start 之前调用）
 */
err_t board_comm_slave_init(void);

/**
 * @brief 周期入口（按 20 ms 分频发送 0x301 反馈帧）
 */
void  board_comm_slave_step(void);

/**
 * @brief 判断主板心跳是否在线（100 ms 超时判定）
 */
bool  board_comm_slave_is_online(uint32_t now_tick);

/**
 * @brief 线程安全读取最新主板命令；离线或无数据时返回 false 并清零 out_cmd
 */
bool  board_comm_slave_get_cmd(uint32_t now_tick, board_cmd_t *out_cmd);

/**
 * @brief 摩擦轮控制层回填状态
 */
void  board_comm_slave_set_friction(bool ready, int16_t rpm_l, int16_t rpm_r);

/**
 * @brief 龙门架控制层回填状态
 */
void  board_comm_slave_set_gantry(bool online, bool fault);

#endif /* APP_BOARD_COMM_SLAVE_H */
