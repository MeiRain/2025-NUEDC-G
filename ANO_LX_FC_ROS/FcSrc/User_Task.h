#ifndef __USER_TASK_H
#define __USER_TASK_H

#include "SysConfig.h"

void UserTask_OneKeyCmd(void);

u8 API_Take_Off(u16 dt,u16 height_cm);

u8 API_landing(u16 dt);
void Reset_vel(void);
#endif
