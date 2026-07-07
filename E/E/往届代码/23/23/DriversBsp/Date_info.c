#include "Date_info.h"
#include "Drv_Uart.h"
DATA_Flight base_link;    //飞控数据
u8 key_to_fly = 0;
u8 gan_distance = 0;//超声波测杆的距离
u8 my_dist = 0;

/*******************************************************
	函数名：
	输  入:
	输  出:
	功能说明：树莓派信息接收解包
	
********************************************************/

rasypi_delta get_base_link; 
rasypi_dist  get_base_link_rpldar;
//static s32 rasypi_data_old[4];
#define T265_hz 100
#define Rader_hz 10
//协议0xAA 0xFF mod Vx Vy X Y 0xCD 0XDC
void rasypi_GetOneByte_delta(u8 data)
{
	static u8 DataReceive[30];
	static u8 my_flag = 0;
	static u8 _datalen = 0;		//数据长度
	static u8 Radar_cnt = 0,Rader_up = T265_hz / Rader_hz;
	
	static u8 DataReceive_dist[30];
	static u8 my_flag_dist = 0;
	static u8 _datalen_dist = 0;		//数据长度
	

	switch (my_flag)
	{
		case 0:
		{
			if(data == 0xAA)
				my_flag++;
			_datalen = 0;
		}
		break;
		case 1:
		{
			if(data == 0xFF)
				my_flag++;
			else
				my_flag = 0;
		}
		break;		
		case 2:
		{	
			DataReceive[_datalen++] = data;
			if(_datalen == 17)
				my_flag++;
		}
		break;
		case 3:
		{
			if(data == 0xCD)
				my_flag++;
			else
				my_flag = 0;
		}
		break;
		case 4:
		{
			if(data == 0xDC )
			{
				base_link.rasypi_mod = DataReceive[0];
				for(u8 i = 0;i < 16;i++)
					get_base_link.byet[i] = DataReceive[i+1];
				
//				for(u8 i = 0;i < 4;i++)
//					if(ABS(float_get_base_link.Data[i] - rasypi_data_old[i]) > 200)
//						float_get_base_link.Data[i] = rasypi_data_old[i];
				
				if(ABS(get_base_link.Data[0]) < 20000)
					S_LPF_1(0.5f,get_base_link.Data[0] * 0.01f,base_link.speed_x_cms); 
				if(ABS(get_base_link.Data[1]) < 20000)
					S_LPF_1(0.5f,get_base_link.Data[1] * 0.01f,base_link.speed_y_cms);				
				base_link.of_rasypi_update_cnt++;
				
				Radar_cnt++;
				Radar_cnt %= Rader_up;					
				if(Radar_cnt == 0)
				{
					base_link.pose_x_cm =  get_base_link.Data[2] * 0.01f;
					base_link.pose_y_cm =  get_base_link.Data[3] * 0.01f;
					base_link.pos_rasypi_update_cnt++;
				}
											
				base_link.rasypi_work_sta = 1;
			}
			my_flag = 0;
		}
		break;
		default:break;
	}
	//接收雷达测距的距离
	switch(my_flag_dist)
	{
		case 0:
		{
			if(data == 0xBB)
				my_flag_dist++;
			_datalen_dist = 0;
		}
		break;
		case 1:
		{
			if(data == 0xCC)
				my_flag_dist++;
			else 
				my_flag_dist = 0;
		}
		break;
		case 2:
		{
			DataReceive_dist[_datalen_dist++] = data;
			if(_datalen_dist == 17)
				my_flag_dist++;
		}
		break;
		case 3:
		{
			if(data == 0xAF)
				my_flag_dist++;
			else
				my_flag_dist= 0;
		}
		break;
		case 4:
		{
			if(data == 0xAF)
			{
				for(u8 i = 0;i < 20;i++)
					get_base_link_rpldar.byet[i] = DataReceive_dist[i+1];
				
				base_link.dist_1 = get_base_link_rpldar.Data[0];
				base_link.dist_1 = get_base_link_rpldar.Data[1];
				base_link.dist_1 = get_base_link_rpldar.Data[2];
				base_link.dist_1 = get_base_link_rpldar.Data[3];
				base_link.dist_1 = get_base_link_rpldar.Data[4];
			}
			else
				my_flag_dist= 0;
		}
		break;
		default : break;
	}
	
}

/*******************************************************
	函数名：
	输  入:
	输  出:
	功能说明：Openmv or k210 信息接收解包
	
********************************************************/

float_u8_opmv_or_k210 float_get_opmv_or_k210;

 //协议0xAA 0xFA  数据1  数据2 数据3 0xEE
void Openmv_or_k210_GetOneByte(uint8_t data)
{
	 static u8 RxBuffer2[20];
	 static u8 rxstate1 = 0,RxCounter2 = 0;

	switch(rxstate1){
		case 0:
		{
		  if (data == 0xAA) 
				rxstate1++;
		}break;
		case 1:
		{
		  if (data == 0xFA) 
				rxstate1++;
			else
				rxstate1=0;
		}break;
		case 2:
		{
		  RxBuffer2[RxCounter2++] = data;
			if(RxCounter2 == 12)
				rxstate1++;
		}break;
		case 3:
		{
			rxstate1 = 0;
			RxCounter2 = 0;
			if(data == 0xEE)
			{
				for(u8 i = 0;i < 12;i++)
				  float_get_opmv_or_k210.byet[i] = RxBuffer2[i];
				
			}
		}break;
		default:break;
	}
}

void Get_key_to_fly(u8 data)
{
	static u8 DataReceive[3];
	static u8 fly_flag = 0;
	
	switch(fly_flag)
	{
		case 0 :
		{
			if(data == 0xCC)
				fly_flag++;
		}
		break;
		case 1:
		{
			DataReceive[0] = data;
			key_to_fly=  DataReceive[0];
			fly_flag++;
		}
		break;
		case 2:
		{
			if(data == 0xcc)
			{}
			else 	DataReceive[0] = 0;		
			
		}
		break;
		default:break;
	}
}

void Get_ChaoShengBo_Distance(u8 data)//超声波测距
{
	static u8 DataReceive;
	static u8 data_flag = 0;
	switch(data_flag)//状态机
	{
		case 0 :
		{
			if(data == 0xCB)//帧头
				data_flag++;
			else data_flag=0;
		}
		break;
		case 1:
		{
			DataReceive = data;
			data_flag++;
		}
		break;
		case 2:
		{
			if(data == 0xBC)//帧尾
			{
				base_link.my_dist = DataReceive;
			}
			data_flag=0;
		}
		break;
		default:break;
	}
}

/*******************************************************
	函数名：
	输  入:
	输  出:
	功能说明：Openmv or k210 信息接收解包
	
********************************************************/
