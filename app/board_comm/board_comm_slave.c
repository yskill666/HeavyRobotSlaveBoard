/**
 * @file board_comm_slave.c
 * @brief 从板侧 FDCAN3 收发（0x300 接收 / 0x301 发送）
 */
#include "board_comm_slave.h"

#include <string.h>
#include "bsp_can.h"
#include "main.h"

typedef struct
{
    board_cmd_t rx_cmd;
    uint32_t    last_rx_tick;
    uint32_t    last_tx_tick;
    uint8_t     tx_seq;
    bool        rx_valid;
    bool        friction_ready;
    bool        gantry_online;
    bool        gantry_fault;
    int16_t     friction_rpm_l;
    int16_t     friction_rpm_r;
    bool        inited;
} board_slave_ctx_t;

static board_slave_ctx_t s_bs;
board_slave_dbg_t g_slave_board_dbg;

static uint32_t bs_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void bs_unlock(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void bs_rx_cb(bsp_can_id_t can_id, const bsp_can_frame_t *frame, void *ctx)
{
    (void)ctx;

    if (can_id != BSP_CAN3)
    {
        return;
    }
    if (frame == NULL)
    {
        return;
    }
    if (frame->is_ext)
    {
        return;
    }
    if (frame->len != BSP_CAN_DATA_SIZE)
    {
        return;
    }
    if (frame->id != BOARD_CAN_ID_CMD)
    {
        return;
    }

    board_cmd_t cmd;
    board_unpack_cmd(frame->data, &cmd);
    s_bs.rx_cmd       = cmd;
    s_bs.last_rx_tick = HAL_GetTick();
    s_bs.rx_valid     = true;
}

err_t board_comm_slave_init(void)
{
    memset(&s_bs, 0, sizeof(s_bs));
    memset(&g_slave_board_dbg, 0, sizeof(g_slave_board_dbg));

#ifndef FDCAN3
    return NOT_SUPPORT;
#else
    err_t ret = bsp_can_subscribe(BSP_CAN3, bs_rx_cb, NULL);
    if (ret != OK)
    {
        return ret;
    }

    s_bs.inited = true;
    return OK;
#endif
}

bool board_comm_slave_is_online(uint32_t now_tick)
{
    uint32_t primask = bs_lock();
    bool valid       = s_bs.rx_valid;
    uint32_t tick    = s_bs.last_rx_tick;
    bs_unlock(primask);

    if (!valid)
    {
        return false;
    }
    return ((uint32_t)(now_tick - tick) <= BOARD_COMM_TIMEOUT_MS);
}

bool board_comm_slave_get_cmd(uint32_t now_tick, board_cmd_t *out_cmd)
{
    if (out_cmd == NULL)
    {
        return false;
    }

    uint32_t primask = bs_lock();
    bool valid       = s_bs.rx_valid;
    uint32_t tick    = s_bs.last_rx_tick;
    board_cmd_t cmd  = s_bs.rx_cmd;
    bs_unlock(primask);

    if (!valid)
    {
        memset(out_cmd, 0, sizeof(*out_cmd));
        return false;
    }
    if ((uint32_t)(now_tick - tick) > BOARD_COMM_TIMEOUT_MS)
    {
        memset(out_cmd, 0, sizeof(*out_cmd));
        return false;
    }

    *out_cmd = cmd;
    return true;
}

void board_comm_slave_set_friction(bool ready, int16_t rpm_l, int16_t rpm_r)
{
    uint32_t primask    = bs_lock();
    s_bs.friction_ready = ready;
    s_bs.friction_rpm_l = rpm_l;
    s_bs.friction_rpm_r = rpm_r;
    bs_unlock(primask);
}

void board_comm_slave_set_gantry(bool online, bool fault)
{
    uint32_t primask   = bs_lock();
    s_bs.gantry_online = online;
    s_bs.gantry_fault  = fault;
    bs_unlock(primask);
}

void board_comm_slave_step(void)
{
    if (!s_bs.inited)
    {
        return;
    }

    uint32_t now_tick = HAL_GetTick();
    board_cmd_t cmd;
    bool online = board_comm_slave_get_cmd(now_tick, &cmd);

    g_slave_board_dbg.online      = online ? 1U : 0U;
    g_slave_board_dbg.rx_flags    = cmd.flags;
    g_slave_board_dbg.rx_seq      = cmd.seq;
    g_slave_board_dbg.rx_gantry_x = cmd.gantry_x;
    g_slave_board_dbg.rx_gantry_z = cmd.gantry_z;

    if ((uint32_t)(now_tick - s_bs.last_tx_tick) < BOARD_FB_PERIOD_MS)
    {
        return;
    }
    s_bs.last_tx_tick = now_tick;

    uint32_t primask = bs_lock();
    bool f_ready     = s_bs.friction_ready;
    bool g_online    = s_bs.gantry_online;
    bool g_fault     = s_bs.gantry_fault;
    int16_t rpm_l    = s_bs.friction_rpm_l;
    int16_t rpm_r    = s_bs.friction_rpm_r;
    bs_unlock(primask);

    board_fb_t fb;
    memset(&fb, 0, sizeof(fb));

    if (f_ready)
    {
        fb.status |= BOARD_STAT_FRICTION_READY;
    }
    if (g_online)
    {
        fb.status |= BOARD_STAT_GANTRY_ONLINE;
    }
    if (g_fault)
    {
        fb.status |= BOARD_STAT_FAULT;
    }
    if (!g_online)
    {
        fb.status |= BOARD_STAT_FAULT;
    }

    s_bs.tx_seq++;
    fb.seq            = s_bs.tx_seq;
    fb.friction_rpm_l = rpm_l;
    fb.friction_rpm_r = rpm_r;

    g_slave_board_dbg.tx_status = fb.status;
    g_slave_board_dbg.tx_seq    = fb.seq;
    g_slave_board_dbg.tx_rpm_l  = fb.friction_rpm_l;
    g_slave_board_dbg.tx_rpm_r  = fb.friction_rpm_r;

    bsp_can_frame_t frame;
    frame.id     = BOARD_CAN_ID_FB;
    frame.is_ext = false;
    frame.len    = BSP_CAN_DATA_SIZE;
    board_pack_fb(&fb, frame.data);

    (void)bsp_can_send(BSP_CAN3, &frame);
}
