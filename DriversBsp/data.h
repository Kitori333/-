#ifndef  __DATE_H
#define  __DATE_H


#include "Ano_Math.h"


#define GRID_SIZE 50   // 50cm

//数据
typedef struct
{
    // 位置 (单位: cm)
    float px;
    float py;
    float pz;
    
    // 姿态角 (单位: 度)
    float roll;
    float pitch;
    float yaw;
    
    // 速度 (单位: cm/s)
    float vel_x;
    float vel_y;
    float vel_z;
    
    // 状态
	u8 mod; // 0 什么都没有 1有雷达 
	uint8_t flag;
    uint32_t update_cnt;    // 数据更新计数
    uint8_t orangepi_work_sta;      // 0=异常 1=正常
} orange_data_t;

typedef struct
{
	int col;
	int row;
    
    // 状态
	u8 mod; // 0 什么都没有 1有雷达 
	uint8_t flag;
    uint32_t update_cnt;    // 数据更新计数
    uint8_t mcu_work_sta;      // 0=异常 1=正常
} mcu_data_t;


void orangepi_GetOneByte(u8 data);
void update_grid_output(int grid_px, int grid_py);
void UART_TX_MCU(int col,int row);

extern orange_data_t orange_data;

extern int col ;
extern int row ;
extern int last_col ;
extern int last_row ;


typedef union
{
	u8 send_data[12];
	float data[3];
} ano_tc_data_u;

extern ano_tc_data_u ano_tc_data;
















#endif


