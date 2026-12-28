#include "slave_ctrl_task.h"

#include "FreeRTOS.h"
#include "friction_control.h"
#include "gantry_control.h"
#include "task.h"

void slave_ctrl_task(void *argument)
{
    (void)argument;

    friction_pid_init();
    gantry_pid_init();

    while (1)
    {
        Friction_Mode();
        Gantry_Mode();
        vTaskDelay(pdMS_TO_TICKS(2U));
    }
}
