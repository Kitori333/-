/*==========================================================================
 * 名称   匿名科技开源飞控传感器程序
 * 创建时间：2020-02-06 
 * 作者     匿名科技-Jyoun
 * 官网    www.anotc.com
 * 淘宝    anotc.taobao.com
 * 技术QQ群 190169595
 * 项目电话 18084888982、18061373080
============================================================================
 * 匿名创团队感谢大家的支持，欢迎大家进群多交流、讨论、学习。
 * 我们能力有限，程序中有不妥的地方，欢迎大家拍砖指正。
 * 您的支持，是我们创作的最大动力。
 * 本程序完全开源，也欢迎您选用、扩展、完善。希望您在使用时保留版权信息。
 * 我们坦诚相待，不耍小聪明，不吹嘘误导，亦未曾有过抹黑同行的行为。  
 * 开源不易，且行且珍惜，希望大家一起努力，互帮互助，共同进步。
 * 唯有您的支持，才能让我们做得更好。  
===========================================================================*/
#include "LX_FC_EXT_Sensor.h"
#include "Drv_AnoOf.h"
#include "ANO_DT_LX.h"

_fc_ext_sensor_st ext_sens;

//光流速度数据处理（通过速度传感器数据）
static inline void General_Velocity_Data_Handle()
{
	static u8 of_update_cnt, of_alt_update_cnt;
	static u8 dT_ms = 0;
	//每一帧dT_ms+1，用来判断是否超时导致数据无效
	if (dT_ms != 255)
	{
		dT_ms++;
	}
	//判断OF数据是否更新
	if (of_update_cnt != ano_of.of_update_cnt)
	{
		of_update_cnt = ano_of.of_update_cnt;
		//XY_VEL
		if (ano_of.of1_sta && ano_of.work_sta) //光流有效
		{
			ext_sens.gen_vel.st_data.hca_velocity_cmps[0] = ano_of.of1_dx;
			ext_sens.gen_vel.st_data.hca_velocity_cmps[1] = ano_of.of1_dy;
		}
		else //无效
		{
			ext_sens.gen_vel.st_data.hca_velocity_cmps[0] = 0x8000;
			ext_sens.gen_vel.st_data.hca_velocity_cmps[1] = 0x8000;
		}
	}
	if (of_alt_update_cnt != ano_of.alt_update_cnt)
	{
		//
		of_alt_update_cnt = ano_of.alt_update_cnt;
		//锁定Z轴速度，让Z速度赋值为无效
		ext_sens.gen_vel.st_data.hca_velocity_cmps[2] = 0x8000;
		//数据更新通知
		dt.fun[0x33].WTS = 1;
		//reset
		dT_ms = 0;
	}
}
#include "data.h"

//用雷达传感器代替现有速度数据，替换原有的光流速度数据
static inline void General_Velocity_Data_From_Radar_Handle()
{
	static u8 of_update_cnt;
	static uint16_t dT_ms = 0;
	//每一帧dT_ms+1，用来判断是否超时导致数据无效
	if (dT_ms != 0xFFFF)
	{
		dT_ms++;
	}
	//先判断是否有新数据（优先级最高，即使超时也能恢复）
	if (of_update_cnt != orange_data.update_cnt)
	{
		of_update_cnt = orange_data.update_cnt;
		dT_ms = 0;
		//XY_VEL
		if (orange_data.orangepi_work_sta) //雷达有效
		{
			ext_sens.gen_vel.st_data.hca_velocity_cmps[0] = (s16)(orange_data.vel_x);
			ext_sens.gen_vel.st_data.hca_velocity_cmps[1] = (s16)(orange_data.vel_y);
		}
		else //无效
		{
			ext_sens.gen_vel.st_data.hca_velocity_cmps[0] = 0x8000;
			ext_sens.gen_vel.st_data.hca_velocity_cmps[1] = 0x8000;
		}
		ext_sens.gen_vel.st_data.hca_velocity_cmps[2] = 0x8000;
		dt.fun[0x33].WTS = 1;
		return;
	}
	//无新数据，超时判断：500ms 无新数据则标记无效
	if (dT_ms >= 500)
	{
		dT_ms = 500;
		ext_sens.gen_vel.st_data.hca_velocity_cmps[0] = 0x8000;
		ext_sens.gen_vel.st_data.hca_velocity_cmps[1] = 0x8000;
		ext_sens.gen_vel.st_data.hca_velocity_cmps[2] = 0x8000;
		orange_data.orangepi_work_sta = 0;
		dt.fun[0x33].WTS = 1;
	}
}

static inline void Pos_Data()
{
	static u8 of_update_cnt;
	static uint16_t dT_ms = 0;
	//每一帧dT_ms+1，用来判断是否超时导致数据无效
	if (dT_ms != 0xFFFF)
	{
		dT_ms++;
	}
	//先判断是否有新数据（优先级最高，即使超时也能恢复）
	if (of_update_cnt != orange_data.update_cnt)
	{
		of_update_cnt = orange_data.update_cnt;
		dT_ms = 0;
		//XY_VEL
		if (orange_data.orangepi_work_sta) //t265有效
		{
			ext_sens.gen_pos.st_data.ulhca_pos_cm[0] = (s32)(orange_data.px);
			ext_sens.gen_pos.st_data.ulhca_pos_cm[1] = (s32)(orange_data.py);
			ext_sens.gen_pos.st_data.ulhca_pos_cm[2] = (s32)(orange_data.pz);
		}
		else //无效
		{
			ext_sens.gen_pos.st_data.ulhca_pos_cm[0] = 0x80000000;
			ext_sens.gen_pos.st_data.ulhca_pos_cm[1] = 0x80000000;
			ext_sens.gen_pos.st_data.ulhca_pos_cm[2] = 0x80000000;
		}
		
		dt.fun[0x32].WTS = 1;
		dt.fun[0xF1].WTS = 1;
		dt.fun[0xF2].WTS = 1;
		dt.fun[0xF3].WTS = 1;
		return;
	}
	//无新数据，超时判断：500ms 无新数据则标记无效
	if (dT_ms >= 500)
	{
		dT_ms = 500;
		ext_sens.gen_pos.st_data.ulhca_pos_cm[0] = 0x80000000;
		ext_sens.gen_pos.st_data.ulhca_pos_cm[1] = 0x80000000;
		ext_sens.gen_pos.st_data.ulhca_pos_cm[2] = 0x80000000;
		dt.fun[0x32].WTS = 1;
		dt.fun[0xF1].WTS = 1;
		dt.fun[0xF2].WTS = 1;
		dt.fun[0xF3].WTS = 1;
	}
	
}

static inline void General_Distance_Data_Handle()
{
	static u8 of_alt_update_cnt;
	if (of_alt_update_cnt != ano_of.alt_update_cnt)
	{
		//
		of_alt_update_cnt = ano_of.alt_update_cnt;
		//
		ext_sens.gen_dis.st_data.direction = 0;
		ext_sens.gen_dis.st_data.angle_100 = 270;
		ext_sens.gen_dis.st_data.distance_cm = ano_of.of_alt_cm;
		//数据更新通知
		dt.fun[0x34].WTS = 1;
	}
}

void LX_FC_EXT_Sensor_Task(float dT_s) //1ms
{
	//
	if(orange_data.mod == 1)
	{
		General_Velocity_Data_From_Radar_Handle();
		Pos_Data();
		// 用雷达XY位置替换GPS经纬度，上传给地面站

	}
	else
	{
		General_Velocity_Data_Handle();
	}
	//
	General_Distance_Data_Handle();
}
