#include "Drv_Uart.h"
#include "data.h"
#include "Drv_TJCHMI.h"
#include "camera.h"


//香橙派信息接收解包
orange_data_t orange_data = {0};

// 雷达(orangepi)数据帧格式示例:
//   AA FF A1 12 00 0A 00 14 00 00 00 00 00 00 00 00 00 00 00 0A FF F4 51
//   ├─┘├─┘├─┘├─┘├─────────────────────── 18B data ──────────────────────┘├─┘
//   AA-帧头1  FF-帧头2  A1-功能码  12-数据长度(=18)
//   00 0A=px(10cm)  00 14=py(20cm)  00 00=pz(0)  00 00=roll  00 00=pitch
//   00 00=yaw  00 0A=vel_x(10cm/s)  FF F4=vel_y(-12cm/s)  00 00=vel_z(0)
//   51-校验和(前面所有字节累加)
ano_tc_data_u ano_tc_data;
void orangepi_GetOneByte(u8 data)
{
	static u8 DataReceive[30];
	static u8 _datalen = 0;		//数据长度
	static uint8_t data_cnt =0;  //接收计数
	static uint8_t checksum = 0;       // 校验和
    static u32 dbg_cnt = 0;
    dbg_cnt++;  

	
			
	switch (orange_data.flag)
	{
		case 0:
		{
			if(data == 0xAA)
			{
				orange_data.flag = 1;
				checksum = data;
				data_cnt = 0;
//				return;
			}
				
		}
     	break;		
		case 1:
		{
			if(data == 0xFF)
			{
				orange_data.flag = 2;
				checksum += data;
			
			}	
			else
			{
				orange_data.flag = 0;

			}
		}
		break;		
		case 2:
		{
			if(data == 0xA1)
			{
				orange_data.flag = 3;
				checksum += data;
			}
			else
			{
				orange_data.flag = 0;
			}
				
		}
		break;	
		case 3:
		{	
			_datalen = data;
			data_cnt = 0;
            checksum += data;
			//防炸
			if(_datalen > 30)
            {
                orange_data.flag = 0;
                break;
            }
            orange_data.flag = 4;
		}
		break;
		case 4:
		{
//			//防止越界
//			if(data_cnt >= sizeof(DataReceive))
//			{
//				orange_flag = 0;
//				break;
//			}
			
			DataReceive[data_cnt++] = data;
			checksum += data;
			if(  data_cnt >= _datalen )
			{
				orange_data.flag = 5;
			}
		}
		break;
		case 5:
        {
			if(data == checksum)
				orange_data.flag = 6;
			else
				orange_data.flag = 0;
	
        }
        break;
		case 6:
		{
				uint8_t i = 0;
				int16_t temp;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]) ;
				orange_data.px = temp * 1.0f; i += 2;
                
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.py = temp * 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.pz = temp * 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.roll = temp * 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.pitch = temp * 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.yaw = temp * 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.vel_x = temp* 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.vel_y = temp * 1.0f; i += 2;
				
				temp = (int16_t) ((DataReceive[i] << 8) | DataReceive[i + 1]);
                orange_data.vel_z = temp * 1.0f;
                // 更新计数
                orange_data.update_cnt++;
				if( orange_data.update_cnt >= 50)
				{
					orange_data.mod =1;
				
				}
				
                // 标记工作正常
                orange_data.orangepi_work_sta = 1;
				//解析完成
				orange_data.flag = 0;
		}
		break;
		
		default:
			orange_data.flag = 0;
		break;
	}
	ano_tc_data.data[0] = orange_data.px;
	ano_tc_data.data[1] = orange_data.py;
	ano_tc_data.data[2] = orange_data.pz;//赋值给用户帧数据
}








////#include <stdio.h>
 int col = 0;
 int row = 0;
 int last_col = -1;
 int last_row = -1;
 int A = 0;//X
 int B = 0;//Y
void update_grid_output(int grid_px, int grid_py)
{
	
    col = (int)(grid_py / GRID_SIZE);
    row = (int)(grid_px / GRID_SIZE);

    // 限幅
    if(col < 0) col = 0;
    if(col > 8) col = 8;

    if(row < 0) row = 0;
    if(row > 6) row = 6;

    // 只在进入新格子时输出
    if(col != last_col )
    {
        last_col = col;
		A = 9 - col;
		
	}
	if(row != last_row )
    {
        last_row = row;
		B =  row+1;

	}	
	TJCPrintf("n5.val=%d",A);
	TJCPrintf("n6.val=%d",B);
	if(A==1&&B==2){TJCPrintf("click m0,1");}
	else if(A==8&&B==2){TJCPrintf("click m1,1");}
	else if(A==7&&B==3){TJCPrintf("click m2,1");}
	else if(A==1&&B==3){TJCPrintf("click m3,1");}
	else if(A==3&&B==5){TJCPrintf("click m4,1");}
	else if(A==5&&B==7){TJCPrintf("click m5,1");}

		
//		UART_TX_MCU(col,row);
//        char grid[20];
//        sprintf(grid, "(A%d, B%d)", col+1, row+1);
		
//		TJCPrintf("click n5=col");
//		TJCPrintf("click n6=row");
		
		
		
//        printf("当前格子: %s\r\n", grid);
//		last_animal_cnt = animal_cnt;
//		if( animal_cnt !=  last_animal_cnt)
//		{

//		}
}


//void UART_TX_MCU(int col,int row)
//{
//    uint8_t buf[30];
//    uint8_t i = 0;
//    uint8_t sum = 0;

//    
//    buf[i++] = 0xAA;
//    buf[i++] = 0x55;
//	buf[i++] = 0x00;
//    // 数据 =====

//    buf[i++] = col;
//	buf[i++] = row;

//    // 校验 
//    for(uint8_t j = 0; j < i; j++)
//    {
//        sum += buf[j];
//    }
//    buf[i++] = sum;
//	
//    buf[3] = i-3;//长度
//    DrvUart2SendBuf(buf, i);
//	
//}



//mcu_data_t mcu_data = {0};

//void MCU_GetOneByte(u8 data)
//{
//	static u8 DataReceive[30];
//	static u8 _datalen = 0;		//数据长度
//	static uint8_t data_cnt =0;  //接收计数
//	static uint8_t sum = 0;       // 校验和

//		
//	switch (mcu_data.flag)
//	{
//		case 0:
//		{
//			if(data == 0xAA)
//			{
//				mcu_data.flag = 1;
//				sum = data;
//				data_cnt = 0;
////				return;
//			}
//				
//		}
//     	break;		
//		case 1:
//		{
//			if(data == 0x55)
//			{
//				mcu_data.flag = 2;
//				sum += data;
//			
//			}	
//			else
//			{
//				mcu_data.flag = 0;

//			}
//		}
//		break;		
//		case 2:
//		{	
//			_datalen = data;
//			data_cnt = 0;
//            sum += data;
//			//防炸
//			if(_datalen > 15)
//            {
//                mcu_data.flag = 0;
//                break;
//            }
//            mcu_data.flag = 3;
//		}
//		break;
//		case 3:
//		{

//			DataReceive[data_cnt++] = data;
//			sum += data;
//			if(  data_cnt >= _datalen )
//			{
//				mcu_data.flag = 4;
//			}
//		}
//		break;
//		case 4:
//        {
//			if(data == sum)
//				mcu_data.flag = 5;
//			else
//				mcu_data.flag = 0;
//	
//        }
//        break;
//		case 5:
//		{
//				uint8_t i = 0;
//				int16_t temp;
//				
//				temp = (int16_t) (DataReceive[i]) ;
//				mcu_data.col= temp +1; i += 1;
//				temp = (int16_t) (DataReceive[i]) ;
//				mcu_data.row= temp +1; 
//			
//                // 更新计数
//                mcu_data.update_cnt++;

//                // 标记工作正常
//                mcu_data.mcu_work_sta = 1;
//				//解析完成
//				mcu_data.flag = 0;
//		}
//		break;
//		
//		default:
//			mcu_data.flag = 0;
//		break;
//	}

//}





