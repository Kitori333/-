//#include "OPENMV.h"
//#include "Ano_Math.h"
///*******************************************************
//	函数名：
//	输  入:
//	输  出:
//	功能说明：Openmv信息接收解包
//	
//********************************************************/
//float_u8_opmv float_get_opmv;

// //协议0xAA 0xFA  数据1  数据2 数据3 0xEE
//void Openmv_GetOneByte(uint8_t data)
//{
//	 static u8 RxBuffer2[20];
//	 static u8 rxstate1 = 0,RxCounter2 = 0;

//	switch(rxstate1){
//		case 0:
//		{
//		  if (data == 0xAA) 
//				rxstate1++;
//		}break;
//		case 1:
//		{
//		  if (data == 0xFA) 
//				rxstate1++;
//			else
//				rxstate1=0;
//		}break;
//		case 2:
//		{
//		  RxBuffer2[RxCounter2++] = data;
//			if(RxCounter2 == 12)
//				rxstate1++;
//		}break;
//		case 3:
//		{
//			rxstate1 = 0;
//			RxCounter2 = 0;
//			if(data == 0xEE)
//			{
//				for(u8 i = 0;i < 12;i++)
//				  float_get_opmv.byet[i] = RxBuffer2[i];
//				
//			}
//		}break;
//		default:break;
//	}
//}







