#include "send_uart.h"

static uint8_t send_delta_to_car[19];
static uint8_t send_aim_to_car[11];

#include "User_Task.h"
u16 lcj[2];
u16 base_link_lcj_old[2] ={0};

void send_delta(void)
{
	u8 len_cnt = 0;
	send_delta_to_car[len_cnt++] = 0xAA;
	send_delta_to_car[len_cnt++] = 0xFF;
	send_delta_to_car[len_cnt++] = key_to_fly;
	send_delta_to_car[len_cnt++] = MY_Pos_data[0];
	send_delta_to_car[len_cnt++] = MY_Pos_data[1];
	
	send_delta_to_car[len_cnt++] = BYTE0(lcj[0]);
	send_delta_to_car[len_cnt++] = BYTE1(lcj[0]);	
	
	send_delta_to_car[len_cnt++] = BYTE0(lcj[1]);
	send_delta_to_car[len_cnt++] = BYTE1(lcj[1]);
	
	send_delta_to_car[len_cnt++] = 0xCD;
	DrvUart3SendBuf(send_delta_to_car,len_cnt);
}

void get_lcj(void)
{
	lcj[0] += ABS(base_link.pose_x_cm - base_link_lcj_old[0]);
	lcj[1] += ABS(base_link.pose_y_cm - base_link_lcj_old[1]);
}

