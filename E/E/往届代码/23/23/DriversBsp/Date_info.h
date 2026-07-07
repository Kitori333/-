#ifndef  __DATE_INFO_H
#define  __DATE_INFO_H


#include "SysConfig.h"
#include "Ano_Math.h"

typedef struct
{
	u8 rasypi_mod; // 0 什么都没有 1 只有t265 2只有雷达 3全部都有
	u8 of_rasypi_update_cnt;  //T265速度等数据更新计数。
	u8 pos_rasypi_update_cnt;
	//  
	u8 rasypi_link_sta; //连接状态：0，未连接。1，已连接。
	u8 rasypi_work_sta; //工作状态：0，异常。1，正常
	
	u8 t265_of_quality;
	//t265的速度信息，单位cm
	float speed_x_cms;
	float speed_y_cms;
	u32 alt_cm;
	//里程计信息
	float pose_x_cm;
	float pose_y_cm;
	
	s32 dist_1;   
	s32 dist_2;
	s32 dist_3;
	s32 dist_4;
	s32 dist_5;
	
	u8  my_dist;
}DATA_Flight;


typedef union
{
	s32 Data[4];
	u8 byet[16];
}rasypi_delta;

typedef union
{
	s32 Data[5];
	u8 byet[20];
}rasypi_dist;

typedef union
{
	float Data[5];
	u8 byet[20];
}float_u8_opmv_or_k210;


extern u8 key_to_fly;
extern DATA_Flight base_link;
extern rasypi_delta get_base_link;
void Openmv_or_k210_GetOneByte(uint8_t data);
void rasypi_GetOneByte_delta(uint8_t data);
void rastpi_GetOneByte_dist(uint8_t date);
void Get_key_to_fly(u8 data);
void Get_ChaoShengBo_Distance(u8 data);
extern DATA_Flight my_date;



#endif
