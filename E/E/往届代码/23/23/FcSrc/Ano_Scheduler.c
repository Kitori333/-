/******************** (C) COPYRIGHT 2017 ANO Tech ********************************
 * 作者    ：匿名科创
 * 官网    ：www.anotc.com
 * 淘宝    ：anotc.taobao.com
 * 技术Q群 ：190169595
 * 描述    ：任务调度
**********************************************************************************/
#include "Ano_Scheduler.h"
#include "User_Task.h"
#include "Mahony.h"
#include "Date_info.h"
#include "Drv_led.h"
#include "send_uart.h"

//////////////////////////////////////////////////////////////////////
//用户程序调度器
//////////////////////////////////////////////////////////////////////

static void Loop_1000Hz(void) //1ms执行一次
{
	//////////////////////////////////////////////////////////////////////
	
	//////////////////////////////////////////////////////////////////////
}

static void Loop_500Hz(void) //2ms执行一次
{
	//////////////////////////////////////////////////////////////////////

	//////////////////////////////////////////////////////////////////////
}

static void Loop_200Hz(void) //5ms执行一次
{
	//////////////////////////////////////////////////////////////////////
	
	//////////////////////////////////////////////////////////////////////
}

static void Loop_100Hz(void) //10ms执行一次
{
	//////////////////////////////////////////////////////////////////////
	if(base_link.rasypi_mod >=2)
	{
		float Vel[2],Pos[2];
		Vel[0] = base_link.speed_x_cms;
		Vel[1] = base_link.speed_y_cms;
		Pos[0] = base_link.pose_x_cm;
		Pos[1] = base_link.pose_y_cm;	
		Mahony_Cal(Vel,Pos,10);
	}
	//////////////////////////////////////////////////////////////////////
}

static void Loop_50Hz(void) //20ms执行一次
{
	//////////////////////////////////////////////////////////////////////
	UserTask_OneKeyCmd();
	//////////////////////////////////////////////////////////////////////
}

static void Loop_20Hz(void) //50ms执行一次
{
	//////////////////////////////////////////////////////////////////////
	send_delta();
	base_link_lcj_old[0] = base_link.pose_x_cm;
	base_link_lcj_old[1] = base_link.pose_y_cm;
//	DrvUart3SendBuf(&flag,1);
	u8 F1_DataSend[30];
	u8 _f1_len=5;
	u8 _data_f1=0;
	
	
	F1_DataSend[_data_f1++]=0xAA;
	F1_DataSend[_data_f1++]=0xFF;
	F1_DataSend[_data_f1++]=0xF1;
	F1_DataSend[_data_f1++]=_f1_len;
	F1_DataSend[_data_f1++]=base_link.rasypi_mod;
	F1_DataSend[_data_f1++]=base_link.speed_x_cms;
	F1_DataSend[_data_f1++]=base_link.speed_y_cms;
	F1_DataSend[_data_f1++]=base_link.pose_x_cm;
	F1_DataSend[_data_f1++]=base_link.pose_y_cm;
	u8 sumcheck = 0;
	u8 addcheck = 0;
	for(u8 i=0; i < (F1_DataSend[3]+4); i++)
	{
		sumcheck += F1_DataSend[i]; //从帧头开始，对每一字节进行求和，直到DATA区结束
		addcheck += sumcheck; //每一字节的求和操作，进行一次sumcheck的累加
		}
	F1_DataSend[_data_f1++]=sumcheck;
	F1_DataSend[_data_f1++]=addcheck;
	DrvUart5SendBuf(F1_DataSend,_data_f1);
	_data_f1=0;
	//////////////////////////////////////////////////////////////////////
}

static void Loop_2Hz(void) //500ms执行一次
{
	DrvLedOnOff_red(1);
}
//////////////////////////////////////////////////////////////////////
//调度器初始化
//////////////////////////////////////////////////////////////////////
//系统任务配置，创建不同执行频率的“线程”
static sched_task_t sched_tasks[] =
	{
		{Loop_1000Hz, 1000, 0, 0},
		{Loop_500Hz, 500, 0, 0},
		{Loop_200Hz, 200, 0, 0},
		{Loop_100Hz, 100, 0, 0},
		{Loop_50Hz, 50, 0, 0},
		{Loop_20Hz, 20, 0, 0},
		{Loop_2Hz, 2, 0, 0},
};
//根据数组长度，判断线程数量
#define TASK_NUM (sizeof(sched_tasks) / sizeof(sched_task_t))

void Scheduler_Setup(void)
{
	uint8_t index = 0;
	//初始化任务表
	for (index = 0; index < TASK_NUM; index++)
	{
		//计算每个任务的延时周期数
		sched_tasks[index].interval_ticks = TICK_PER_SECOND / sched_tasks[index].rate_hz;
		//最短周期为1，也就是1ms
		if (sched_tasks[index].interval_ticks < 1)
		{
			sched_tasks[index].interval_ticks = 1;
		}
	}
}
//这个函数放到main函数的while(1)中，不停判断是否有线程应该执行
void Scheduler_Run(void)
{
	uint8_t index = 0;
	//循环判断所有线程，是否应该执行

	for (index = 0; index < TASK_NUM; index++)
	{
		//获取系统当前时间，单位MS
		uint32_t tnow = GetSysRunTimeMs();
		//进行判断，如果当前时间减去上一次执行的时间，大于等于该线程的执行周期，则执行线程
		if (tnow - sched_tasks[index].last_run >= sched_tasks[index].interval_ticks)
		{
			//更新线程的执行时间，用于下一次判断
			sched_tasks[index].last_run = tnow;
			//执行线程函数，使用的是函数指针
			sched_tasks[index].task_func();
		}
	}
}

/******************* (C) COPYRIGHT 2014 ANO TECH *****END OF FILE************/
