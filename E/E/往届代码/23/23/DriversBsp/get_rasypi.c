//#include "get_rasypi.h"

//rasypi_info base_link;
//float_u8 float_get_base_link;
//u8 DataReceive[60];
//static float rasypi_data_old[6];

////协议0xAA 0xFF Vx Vy X Y 0xCD 0XDC
//void rasypi_GetOneByte(u8 data)
//{
//	static u8 my_flag = 0;
//	static u8 _datalen = 0;		//数据长度
//	static u8 _datacnt = 0;   //已经接收到的数据长度
//	
//	switch (my_flag)
//	{
//		case 0:
//		{
//			if(data == 0xAA)
//				my_flag++;
//			_datalen = 0;
//		}
//		break;
//		case 1:
//		{
//			if(data == 0xFF)
//				my_flag++;
//		}
//		break;		
//		case 2:
//		{	
//			DataReceive[_datalen++] = data;
//			if(_datalen == 24)
//				my_flag++;
//		}
//		break;
//		case 3:
//		{
//			if(data == 0xEA )
//			{
//				for(u8 i = 0;i < 24;i++)
//					float_get_base_link.byet[i] = DataReceive[i];
//				
//				for(u8 i = 0;i < 6;i++)
//					if(ABS(float_get_base_link.Data[i] - rasypi_data_old[i]) > 0.2f)
//						float_get_base_link.Data[i] = rasypi_data_old[i];
//				
//				S_LPF_1(0.5f,-float_get_base_link.Data[0] * 100,base_link.speed_x_cms); //x,y取反
//				S_LPF_1(0.5f,-float_get_base_link.Data[1] * 100,base_link.speed_y_cms);
//				S_LPF_1(0.5f,float_get_base_link.Data[2] * 100,base_link.pose_x_cm);
//      	S_LPF_1(0.5f,-float_get_base_link.Data[3] * 100,base_link.pose_y_cm);
//		
//				for(u8 i = 0;i < 6;i++)
//					rasypi_data_old[i] = float_get_base_link.Data[i];
//				
//				base_link.of_rasypi_update_cnt++;
//				base_link.alt_rasypi_update_cnt++;
//				base_link.pos_rasypi_update_cnt++;
//				base_link.rasypi_work_sta = 1;
//			}
//			my_flag = 0;
//		}
//		break;
//		default:break;
//	
//	}
//	
//}