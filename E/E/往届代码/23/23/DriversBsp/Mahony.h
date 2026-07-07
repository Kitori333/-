#ifndef __MAHONY_H_
#define __MAHONY_H_

#include "SysConfig.h"
#include "Ano_Math.h"

typedef struct
{
	float pos_Kp;
	float vel_Ki;

	float pos_e[2];
	float vel_ei[2];	
	
  float pos_Limit;
	float vel_Limit;
	
	float pos_out[2];
	float vel_out[2];
}MAHONY_DATA;

extern MAHONY_DATA Mahony;

void Mahony_Cal(float Vel[2],float Pos[2],float DT_ms);
void Mahony_Para_Init(void);
void Mahony_Data_Reset(void);

#endif
