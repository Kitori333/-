#ifndef __USER_TASK_H
#define __USER_TASK_H

#include "SysConfig.h"
#include "PID.h"
#include "Date_info.h"

extern u8 MY_Pos_data[2];
extern u8 back_flag;
void UserTask_OneKeyCmd(void);
extern u16 W_time_cnt;
extern u8 W_step;
extern u16 x,y;
#endif
