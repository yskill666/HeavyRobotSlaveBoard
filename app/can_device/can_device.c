#include "can_device.h"

#include "board_comm_slave.h"
#include "bsp_can.h"
#include "dj_motor_ctrl.h"
#include "friction_control.h"
#include "gantry_control.h"
#include "main.h"

static dj_motor_bus_t s_can1_dj_bus;
static dj_motor_bus_t s_can2_dj_bus;

static void can_device_check(err_t status)
{
    if (status != OK)
    {
        Error_Handler();
    }
}

void can_device_init(void)
{
    can_device_check(bsp_can_init());
    can_device_check(can_device_register_all());
    can_device_check(can_device_start_all());
}

err_t can_device_register_all(void)
{
    err_t status;

    /* FDCAN1: 龙门架 4×M3508 (ID 1~4, 组 0x200) */
    status = dj_motor_bus_init(&s_can1_dj_bus, BSP_CAN1);
    if (status != OK)
    {
        return status;
    }

    status = gantry_control_init(&s_can1_dj_bus);
    if (status != OK)
    {
        return status;
    }

    /* FDCAN2: 摩擦轮 2×M3508 (ID 1~2, 组 0x200) */
    status = dj_motor_bus_init(&s_can2_dj_bus, BSP_CAN2);
    if (status != OK)
    {
        return status;
    }

    status = friction_control_init(&s_can2_dj_bus);
    if (status != OK)
    {
        return status;
    }

    /* FDCAN3: 主从通信 (0x300 收 / 0x301 发) */
    status = board_comm_slave_init();
    if (status != OK)
    {
        return status;
    }

    return OK;
}

err_t can_device_start_all(void)
{
    return bsp_can_start();
}
