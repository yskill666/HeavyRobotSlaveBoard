#include "comm_task.h"

#include "FreeRTOS.h"
#include "board_comm_slave.h"
#include "task.h"

void comm_task(void *argument)
{
    (void)argument;

    while (1)
    {
        board_comm_slave_step();
        vTaskDelay(pdMS_TO_TICKS(2U));
    }
}
