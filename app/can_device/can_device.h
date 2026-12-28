#ifndef APP_CAN_DEVICE_H
#define APP_CAN_DEVICE_H

#include "comp_cmd.h"

void  can_device_init(void);
err_t can_device_register_all(void);
err_t can_device_start_all(void);

#endif /* APP_CAN_DEVICE_H */
