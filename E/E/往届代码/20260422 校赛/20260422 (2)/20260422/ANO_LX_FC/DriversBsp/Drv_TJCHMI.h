/**
 * @file    Drv_TJCHMI.h
 * @brief  淘晶驰串口屏通信驱动 —— 头文件
 * @note   提供 TJCPrintf、画线、接收回调、清屏等接口。
 *          坐标计算使用固定间距，左上角第一个方格中心为 (73,42)，
 *          相邻方格中心水平/垂直间距均为 52 像素。
 */

#ifndef __DRV_TJCHMI_H__
#define __DRV_TJCHMI_H__

#include "Drv_Uart.h"   /* 使用 u8 类型定义 */

/* ==================== 网格定义（固定间距） ==================== */
/*
 * 左上角第一个方格（第0行第0列）中心的屏幕像素坐标
 * 根据用户提供：51+22 = 73 (X)，20+22 = 42 (Y)
 */
#define GRID_ORIGIN_X        73   /* 第0列中心 X */
#define GRID_ORIGIN_Y        42   /* 第0行中心 Y */

/*
 * 相邻方格中心间距（固定 52 像素，水平和垂直相同）
 */
#define CELL_SPACING         52

/* 网格行列数 */
#define GRID_COLS            9    /* 列数 */
#define GRID_ROWS            7    /* 行数 */


//ertern

extern volatile u8 auto_mission_flag ;

/* ==================== 公开函数声明 ==================== */

/**
 * @brief  向串口屏发送格式化指令（自动追加结束符 0xFF 0xFF 0xFF）
 * @param  format : 格式化字符串（类似 printf）
 * @param  ...    : 可变参数
 * @note   用法示例：
 *         TJCPrintf("page 0");
 *         TJCPrintf("t0.txt=\"%d\"", val);
 */
void TJCPrintf(const char *format, ...);

/**
 * @brief  在屏幕上绘制一条连接两个网格方格的线段
 * @param  x1, y1 : 起点网格坐标 (列, 行)
 * @param  x2, y2 : 终点网格坐标 (列, 行)
 * @param  color  : 线条颜色值（如 63488=RED, 2016=GREEN, 65535=WHITE）
 * @note   内部根据 GRID_ORIGIN 和 CELL_SPACING 计算像素坐标。
 */
void TJCHMI_DrawLine(u8 x1, u8 y1, u8 x2, u8 y2, uint16_t color);

/**
 * @brief  串口屏数据接收回调（由 UART3 中断服务函数调用）
 * @param  data : 接收到的单个字节
 * @note   该函数实现状态机帧解析，必须在串口中断的接收钩子中注册。
 *         通常在 Drv_Uart.c 中通过宏定义为 U3GetOneByte。
 */
void TJCHMI_Data_Receive(u8 data);

/**
 * @brief  一键清空所有航点、禁飞区，并恢复屏幕默认外观
 * @note   会发送 cls 清屏指令，并将所有方格文字颜色重置为白色。
 */
void TJCHMI_ClearAll(void);
/**
 * @brief  自动巡查任务（蛇形全覆盖 + A* 寻路）
 * @note   使用全局禁飞区数组 forbiddenpoint_x/y 生成地图。
 *         起点为右下角 (8,6)。所有画线/高亮通过 TJCPrintf 完成。
 *         需在主循环或调度器中调用（通常由 0x04 命令触发标志位后执行）。
 */
void RunAutoMission(void);
#endif /* __DRV_TJCHMI_H__ */


