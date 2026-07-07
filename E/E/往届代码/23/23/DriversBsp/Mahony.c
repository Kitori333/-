#include "Mahony.h"

MAHONY_DATA Mahony;
#define N_TIMES 100

float Old_pos[2];
float Obs_vel[2];
float Est_vel[2],Est_pos[2];
void Mahony_Cal(float Vel[2],float Pos[2],float DT_ms)
{
	static u8 cyc_xn;
	float DT = DT_ms * 1e-3f;
	float N_Hz = safe_div(1,N_TIMES * 1e-3f,0);
	

	cyc_xn += DT_ms;
	cyc_xn %= N_TIMES;
	
	if(!cyc_xn) //以10hz为频率 获取观测速度 激光雷达为10hz
	{
		for(u8 i = 0;i < 2;i++)
		{
			Obs_vel[i] = (Pos[i] - Old_pos[i]) * N_Hz;
			Old_pos[i] = Pos[i];
		}
	}		
	
	for(u8 i = 0;i < 2;i++)
	{
		Est_vel[i] = Vel[i] + Mahony.vel_ei[i];  //通过一阶互补滤波求出 速度
		Mahony.vel_ei[i] += Mahony.vel_Ki * (Obs_vel[i] - Est_vel[i]) * DT;
		Mahony.vel_ei[i] = LIMIT(Mahony.vel_ei[i],-Mahony.vel_Limit,Mahony.vel_Limit); //估计值与观察者误差积分限幅
		
		Est_pos[i] += (Est_vel[i] + Mahony.pos_e[i]) * DT; //通过二阶互补求出估计位置
		Mahony.pos_e[i] = Mahony.pos_Kp * (Pos[i] - Est_pos[i]);//误差
		Mahony.pos_e[i] = LIMIT(Mahony.pos_e[i],-Mahony.pos_Limit,Mahony.pos_Limit);//估计值与观察者误差限幅

		Mahony.vel_out[i] = Est_vel[i];
		Mahony.pos_out[i] = Est_pos[i];
	}
}

void Mahony_Para_Init(void)
{
	Mahony.vel_Ki = 0.1f;
	Mahony.pos_Kp = 0.5f; 
	
	Mahony.vel_Limit = 100;
	Mahony.pos_Limit = 200;		
}

void Mahony_Data_Reset(void)
{ 
	for(u8 i = 0;i < 2;i++)
	{
		Old_pos[i] =
		Obs_vel[i] =
		Est_vel[i] =
		Est_pos[i] =
		Mahony.vel_ei[i] =
		Mahony.pos_e[i] =
		Mahony.vel_out[i] =
		Mahony.pos_out[i] = 0;
	}
}
