#include "Drv_Uart.h"
#include "camera.h"
#include "Drv_TJCHMI.h"

uint8_t k230_animal_counts[5] = {0};
uint8_t k230_link_ok = 0; // 状态标志位，指示是否正常收到数据
static uint16_t k230_timeout_cnt = 0;
u8 animal_cnt =0;
u8 last_animal_cnt =0;

//K230 串口数据解析函数 (状态机)
// 挂载在 Drv_Uart.c 的 U2GetOneByte 宏上
void K230_Data_Receive_Anl(uint8_t data) 
{
    static uint8_t state = 0;
    static uint8_t rx_buf[15];
    static uint8_t data_len = 0;
    static uint8_t data_cnt = 0;

    switch(state)
    {
        case 0: // 等待帧头
            if(data == 0xAA) { rx_buf[0] = data; state = 1; }
            break;
        case 1: // 目标地址
            rx_buf[1] = data; state = 2;
            break;
        case 2: // 功能码 (灵活格式帧 0xF1)
            if(data == 0xF1) { rx_buf[2] = data; state = 3; }
            else state = 0;
            break;
        case 3: // 数据长度 (5字节)
            if(data == 5) { rx_buf[3] = data; data_len = data; data_cnt = 0; state = 4; }
            else state = 0;
            break;
        case 4: // 接收 5 个动物的数量数据
            rx_buf[4 + data_cnt] = data;
            data_cnt++;
            if(data_cnt >= data_len) state = 5;
            break;
        case 5: // 接收和校验 SC
            rx_buf[4 + data_len] = data;
            state = 6;
            break;
        case 6: // 接收附加校验 AC 并验证
            rx_buf[4 + data_len + 1] = data;
            {
                uint8_t sc = 0, ac = 0;
                for(uint8_t i = 0; i < 4 + data_len; i++) {
                    sc += rx_buf[i];
                    ac += sc;
                }
                // 校验通过
                if(sc == rx_buf[4 + data_len] && ac == rx_buf[4 + data_len + 1]) 
                {
                    // 实时存入数组
					
                    k230_animal_counts[0] = rx_buf[4]; //  老虎
                    k230_animal_counts[1] = rx_buf[5]; // 大象 
                    k230_animal_counts[2] = rx_buf[6]; // 猴子
                    k230_animal_counts[3] = rx_buf[7]; // 孔雀
                    k230_animal_counts[4] = rx_buf[8]; // 狼
                    
					animal_cnt = k230_animal_counts[0] +
								k230_animal_counts[1] +
								k230_animal_counts[2] +
								k230_animal_counts[3] +
								k230_animal_counts[4] ;
					
					k230_link_ok = 1; 
					k230_timeout_cnt = 0; // 重置超时计数
				}   
				
            }
            state = 0;
            break;
        default:
            state = 0;
            break;
    }
}


void UserTask_K230_Logic(void)
{
    // --- 1. 通信超时监测 ---
    if(k230_link_ok)
    {
        if(++k230_timeout_cnt > 100) 
        {
            k230_link_ok = 0;
            for(uint8_t i=0; i<5; i++) k230_animal_counts[i] = 0; 
        }
    }

    // --- 2. 串口屏联动 ---
    if(k230_link_ok)
    {
        // 飞控每跑一次 (20ms)，就直接发一次指令						  
        if(k230_animal_counts[0] > 0) TJCPrintf("click n0,1");		      //  老虎
        if(k230_animal_counts[1] > 0) TJCPrintf("click m1,1");            // 大象 
        if(k230_animal_counts[2] > 0) TJCPrintf("click m2,1");            // 猴子
        if(k230_animal_counts[3] > 0) TJCPrintf("click m3,1");            // 孔雀
        if(k230_animal_counts[4] > 0) TJCPrintf("click m4,1");            // 狼
    }
}

