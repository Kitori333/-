/**
 * @file    Drv_TJCHMI.c
 * @brief  淘晶驰串口屏（TJC）通信驱动 —— 极详细注释版
 *
 * 功能：
 *   1. 通过 UART3 接收串口屏发来的数据（中断驱动状态机）
 *   2. 解析自定义协议帧（帧头 0x55 + 命令字 + 数据 + 帧尾 0xFF 0xFF 0xFF）
 *   3. 根据命令字执行：禁飞区设置、手动航点记录、模式切换等
 *   4. 反向控制屏幕：高亮方格、画航线、清屏等
 *   5. 所有发送操作通过 TJCPrintf 函数封装，自动添加淘晶驰协议要求的结束符
 *
 * 坐标约定：
 *   - 网格为 9 列 × 7 行
 *   - 逻辑坐标系：左下角为原点 (0,0)，X 向右增大，Y 向上增大
 *   - 屏幕像素坐标系：左上角为原点 (73,42)，相邻方格中心间距 52 像素
 *   - 映射关系：逻辑 row=0 对应屏幕最下方 Y=354，逻辑 row=6 对应屏幕最上方 Y=42
 *   - 蛇形巡查：起始行为 row=0（最底行），从右向左扫描，然后换行到左侧，下一行从左向右扫描，以此类推。
 */

#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stddef.h>
#include "Drv_Uart.h"
#include "Drv_TJCHMI.h"

/* ==================== 配置宏 ==================== */
#define STR_LENGTH           100   /* 通用字符串缓冲区备用长度 */
#define MAX_WAYPOINTS        64    /* 航点数组最多存储 64 个点 */
#define MAX_FORBIDDENPOINTS  3     /* 禁飞区最多 3 个（赛题要求） */
#define TJC_TX_BUF_SIZE      128   /* 发送缓冲区大小 */
#define TJC_RX_BUF_SIZE      128   /* 接收帧缓冲区大小 */

/*
 * 网格起始中心与间距（已在头文件中定义，此处再注释说明）
 * GRID_ORIGIN_X = 73  第0列中心 X
 * GRID_ORIGIN_Y = 42  第0行中心 Y（屏幕最上方）
 * CELL_SPACING  = 52  相邻方格中心间距（像素）
 */

/* ==================== 全局数据 ==================== */

/* 航点数组：记录用户依次点击的网格坐标 */
static u8 waypoint_x[MAX_WAYPOINTS];
static u8 waypoint_y[MAX_WAYPOINTS];
static u8 waypoint_count = 0;           /* 已记录的航点数量 */

/* 禁飞区数组：存储已设置的禁飞区坐标 */
static u8 forbiddenpoint_x[MAX_FORBIDDENPOINTS];
static u8 forbiddenpoint_y[MAX_FORBIDDENPOINTS];
static u8 forbiddenpoint_count = 0;     /* 已设置的禁飞区数量 */

/* 帧接收缓冲区：在状态机运行过程中临时存储当前帧的所有字节 */
static u8 TJC_RxBuffer[TJC_RX_BUF_SIZE];
static u8 TJC_RxLen = 0;                /* 当前帧已接收的字节数 */

/* 状态机枚举 */
typedef enum {
    STATE_IDLE = 0,   /* 等待帧头 0x55 */
    STATE_CMD,        /* 已获得帧头，等待命令字 */
    STATE_DATA,       /* 正在接收数据负载（同时监视帧尾 0xFF） */
    STATE_TAIL1,      /* 已收到第一个 0xFF，等待第二个 0xFF */
    STATE_TAIL2       /* 已收到第二个 0xFF，等待第三个 0xFF */
} TJC_RxState_t;

/* 状态机当前状态（仅在中断上下文中访问） */
static TJC_RxState_t tjc_rx_state = STATE_IDLE;
u8 cmd_test;
u8 rx_data;
volatile u8 auto_mission_flag = 0;

/* ==================== 内部函数声明 ==================== */
static void TJCHMI_ParseFrame(u8 *frame, u8 len);  /* 帧解析函数 */
static int  GetPixelX(u8 col);                     /* 列号 → X 像素 */
static int  GetPixelY(u8 row);                     /* 行号 → Y 像素 */

/* ==================== 坐标计算函数（固定间距 52 像素） ==================== */

/**
 * @brief  将网格列号（0~8）转换为该方格中心的屏幕 X 像素坐标
 * @param  col : 列号 (0 = 最左列, 8 = 最右列)
 * @return 屏幕 X 坐标（整数）
 * 公式：X = 第0列中心_X + col * 52
 */
static int GetPixelX(u8 col)
{
    return GRID_ORIGIN_X + col * CELL_SPACING;
}

/**
 * @brief  将网格行号（0~6）转换为该方格中心的屏幕 Y 像素坐标
 * @param  row : 行号 (0 = 最下行, 6 = 最上行)
 * @return 屏幕 Y 坐标（整数）
 * 公式：Y = 最上方中心_Y + (6 - row) * 52
 *       即 row=0 → 354，row=6 → 42
 */
static int GetPixelY(u8 row)
{
    return GRID_ORIGIN_Y + (6 - row) * CELL_SPACING;
}

/* ==================== 屏幕控制接口 ==================== */

/**
 * @brief  向串口屏发送一条完整的指令（自动添加结束符）
 * @param  format : 格式化字符串（类似 printf，支持 %d, %s 等）
 * @param  ...    : 可变参数，对应 format 中的占位符
 */
void TJCPrintf(const char *format, ...)
{
    u8 buffer[TJC_TX_BUF_SIZE];
    va_list args;

    va_start(args, format);
    int len = vsnprintf((char*)buffer, TJC_TX_BUF_SIZE - 3, format, args);
    va_end(args);

    if (len > 0 && len + 3 <= TJC_TX_BUF_SIZE) {
        buffer[len++] = 0xFF;
        buffer[len++] = 0xFF;
        buffer[len++] = 0xFF;
        DrvUart2SendBuf(buffer, len);
    }
    MyDelayMs(5);
}

/**
 * @brief  在屏幕上画一条连接两个网格方格的线段
 * @param  x1, y1 : 起点网格坐标 (列, 行) — 逻辑坐标
 * @param  x2, y2 : 终点网格坐标 (列, 行) — 逻辑坐标
 * @param  color  : 线条颜色值，例如 63488=红色, 2016=绿色, 65535=白色
 */
void TJCHMI_DrawLine(u8 x1, u8 y1, u8 x2, u8 y2, uint16_t color)
{
    int px1 = GetPixelX(x1);
    int py1 = GetPixelY(y1);
    int px2 = GetPixelX(x2);
    int py2 = GetPixelY(y2);

    TJCPrintf("line %d,%d,%d,%d,%d", px1, py1, px2, py2, color);
    MyDelayMs(7);
}

/* ==================== 帧解析函数 ==================== */
static void TJCHMI_ParseFrame(u8 *frame, u8 len)
{
    if (len < 5) return;

    u8 cmd = frame[1];
    cmd_test = cmd;
    u8 *data_ptr = &frame[2];
    u8 data_len = len - 5;

    switch (cmd)
    {
        case 0x01:
            if (data_len >= 2) {
                u8 led_id = data_ptr[0];
                u8 state  = data_ptr[1];
                /* 可调用用户自己的硬件控制函数 */
            }
            break;

        case 0x02:
            if (data_len >= 2 && forbiddenpoint_count < MAX_FORBIDDENPOINTS)
            {
                forbiddenpoint_x[forbiddenpoint_count] = data_ptr[0];
                forbiddenpoint_y[forbiddenpoint_count] = data_ptr[1];
                forbiddenpoint_count++;
            }
            break;

        case 0x03:
            if (data_len >= 2 && waypoint_count < MAX_WAYPOINTS)
            {
                waypoint_x[waypoint_count] = data_ptr[0];
                waypoint_y[waypoint_count] = data_ptr[1];
                waypoint_count++;
            }
            break;

        case 0x04:
            if (data_len >= 1) {
                auto_mission_flag = 1;
            }
            break;

        default:
            break;
    }
}

/* ==================== 接收状态机 ==================== */
void TJCHMI_Data_Receive(u8 data)
{
    switch (tjc_rx_state)
    {
        case STATE_IDLE:
            if (data == 0x55) {
                TJC_RxBuffer[0] = data;
                TJC_RxLen = 1;
                tjc_rx_state = STATE_CMD;
            }
            break;

        case STATE_CMD:
            TJC_RxBuffer[TJC_RxLen++] = data;
            tjc_rx_state = STATE_DATA;
            break;

        case STATE_DATA:
            if (TJC_RxLen >= TJC_RX_BUF_SIZE) {
                tjc_rx_state = STATE_IDLE;
                TJC_RxLen = 0;
                break;
            }
            TJC_RxBuffer[TJC_RxLen++] = data;
            if (data == 0xFF) {
                tjc_rx_state = STATE_TAIL1;
            }
            break;

        case STATE_TAIL1:
            if (data == 0xFF) {
                TJC_RxBuffer[TJC_RxLen++] = data;
                tjc_rx_state = STATE_TAIL2;
            } else {
                TJC_RxBuffer[TJC_RxLen++] = data;
                tjc_rx_state = STATE_DATA;
            }
            break;

        case STATE_TAIL2:
            if (data == 0xFF) {
                TJC_RxBuffer[TJC_RxLen++] = data;
                TJCHMI_ParseFrame(TJC_RxBuffer, TJC_RxLen);
            } else {
                TJC_RxBuffer[TJC_RxLen++] = data;
                tjc_rx_state = STATE_DATA;
                return;
            }
            tjc_rx_state = STATE_IDLE;
            TJC_RxLen = 0;
            break;

        default:
            tjc_rx_state = STATE_IDLE;
            TJC_RxLen = 0;
            break;
    }
}

/* ==================== 清空航线函数 ==================== */
void TJCHMI_ClearAll(void)
{
    TJCPrintf("cls White");
    waypoint_count = 0;
    forbiddenpoint_count = 0;
    for (int i = 0; i < GRID_COLS * GRID_ROWS; i++) {
        TJCPrintf("t%d.pco=65535", i);
    }
}

/* ================================================================
 * 自动巡查相关定义与函数
 * ================================================================ */
#define MAP_COLS      9
#define MAP_ROWS      7
#define MAX_PATH_LEN  128

typedef struct {
    uint8_t x, y;
    uint16_t g, h, f;
    int8_t parent;
    uint8_t closed;
} AStarNode;

static AStarNode astar_nodes[MAP_ROWS * MAP_COLS];
static uint8_t map_grid[MAP_ROWS][MAP_COLS];

static uint16_t manhattan(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
{
    return 10 * (abs(x1 - x2) + abs(y1 - y2));
}

static uint8_t a_star_search(uint8_t sx, uint8_t sy, uint8_t gx, uint8_t gy,
                             uint8_t path[][2], uint8_t *len)
{
    for (int i = 0; i < MAP_ROWS * MAP_COLS; i++) {
        astar_nodes[i].x = i % MAP_COLS;
        astar_nodes[i].y = i / MAP_COLS;
        astar_nodes[i].g = 0xFFFF;
        astar_nodes[i].h = 0xFFFF;
        astar_nodes[i].f = 0xFFFF;
        astar_nodes[i].parent = -1;
        astar_nodes[i].closed = 0;
    }

    uint8_t open_list[MAP_ROWS * MAP_COLS];
    uint8_t open_cnt = 0;

    uint8_t start_idx = sy * MAP_COLS + sx;
    astar_nodes[start_idx].g = 0;
    astar_nodes[start_idx].h = manhattan(sx, sy, gx, gy);
    astar_nodes[start_idx].f = astar_nodes[start_idx].g + astar_nodes[start_idx].h;
    open_list[open_cnt++] = start_idx;

    const int8_t dirs[4][2] = {{1,0}, {-1,0}, {0,1}, {0,-1}};

    while (open_cnt > 0) {
        uint8_t best_i = 0;
        for (uint8_t i = 1; i < open_cnt; i++) {
            if (astar_nodes[open_list[i]].f < astar_nodes[open_list[best_i]].f)
                best_i = i;
        }
        uint8_t cur_idx = open_list[best_i];
        open_list[best_i] = open_list[--open_cnt];

        AStarNode *cur = &astar_nodes[cur_idx];
        cur->closed = 1;

        if (cur->x == gx && cur->y == gy) {
            uint8_t path_len = 0;
            int idx = cur_idx;
            while (idx != -1) {
                path[path_len][0] = astar_nodes[idx].x;
                path[path_len][1] = astar_nodes[idx].y;
                path_len++;
                idx = astar_nodes[idx].parent;
            }
            for (uint8_t i = 0; i < path_len / 2; i++) {
                uint8_t tx = path[i][0], ty = path[i][1];
                path[i][0] = path[path_len - 1 - i][0];
                path[i][1] = path[path_len - 1 - i][1];
                path[path_len - 1 - i][0] = tx;
                path[path_len - 1 - i][1] = ty;
            }
            if (path_len > 1) {
                memmove(path, path + 1, (path_len - 1) * sizeof(path[0]));
                *len = path_len - 1;
            } else {
                *len = 0;
            }
            return 0;
        }

        for (int d = 0; d < 4; d++) {
            int8_t nx = cur->x + dirs[d][0];
            int8_t ny = cur->y + dirs[d][1];
            if (nx < 0 || nx >= MAP_COLS || ny < 0 || ny >= MAP_ROWS) continue;
            if (map_grid[ny][nx] == 1) continue;

            uint8_t nidx = ny * MAP_COLS + nx;
            AStarNode *neighbor = &astar_nodes[nidx];
            if (neighbor->closed) continue;

            uint16_t new_g = cur->g + 10;
            if (new_g < neighbor->g) {
                neighbor->g = new_g;
                neighbor->h = manhattan(nx, ny, gx, gy);
                neighbor->f = neighbor->g + neighbor->h;
                neighbor->parent = cur_idx;

                uint8_t found = 0;
                for (uint8_t i = 0; i < open_cnt; i++) {
                    if (open_list[i] == nidx) { found = 1; break; }
                }
                if (!found) open_list[open_cnt++] = nidx;
            }
        }
    }

    *len = 0;
    return 1;
}

/**
 * @brief  生成蛇形目标序列
 * 规则：从最底行 (row=0) 开始，向上逐行。
 *       起始行因为起点在右下角，所以采用从右向左扫描；
 *       下一行采用从左向右扫描，如此交替。
 */
static void build_zigzag_targets(uint8_t targets[][2], uint8_t *count)
{
    *count = 0;
    /* 从最底行 row=0 向上遍历到 row=6 */
    for (int row = 0; row < MAP_ROWS; row++) {
        /*
         * 方向判断：
         *   row=0 (最底行)：反向，从右向左（因为起点在右下角）
         *   row=1：正向，从左向右
         *   row=2：反向，从右向左
         *   ... 以此类推
         * 具体实现：row%2 == 0 时反向，row%2 == 1 时正向
         */
        if (row % 2 == 1) {  // 正向：列号从小到大
            for (int col = 0; col < MAP_COLS; col++) {
                if (map_grid[row][col] == 0) {
                    targets[*count][0] = col;
                    targets[*count][1] = row;
                    (*count)++;
                }
            }
        } else {              // 反向：列号从大到小
            for (int col = MAP_COLS - 1; col >= 0; col--) {
                if (map_grid[row][col] == 0) {
                    targets[*count][0] = col;
                    targets[*count][1] = row;
                    (*count)++;
                }
            }
        }
    }
}

void RunAutoMission(void)
{
    memset(map_grid, 0, sizeof(map_grid));
    for (int i = 0; i < forbiddenpoint_count; i++) {
        uint8_t x = forbiddenpoint_x[i];
        uint8_t y = forbiddenpoint_y[i];
        if (x < MAP_COLS && y < MAP_ROWS) {
            map_grid[y][x] = 1;
        }
    }

    uint8_t targets[MAP_ROWS * MAP_COLS][2];
    uint8_t target_cnt = 0;
    build_zigzag_targets(targets, &target_cnt);
    if (target_cnt == 0) return;

    /* 起点：右下角 (8,0) */
    uint8_t cur_x = 8, cur_y = 0;
    if (map_grid[cur_y][cur_x] == 1) return;

    uint8_t path[MAX_PATH_LEN][2];
    uint8_t path_len;

    for (int i = 0; i < target_cnt; i++) {
        uint8_t gx = targets[i][0];
        uint8_t gy = targets[i][1];
        if (gx == cur_x && gy == cur_y) continue;

        if (a_star_search(cur_x, cur_y, gx, gy, path, &path_len) == 0) {
            for (int j = 0; j < path_len; j++) {
                uint8_t px = path[j][0];
                uint8_t py = path[j][1];
                if (j > 0) {
                    TJCHMI_DrawLine(path[j-1][0], path[j-1][1], px, py, 63488);
                } else {
                    TJCHMI_DrawLine(cur_x, cur_y, px, py, 63488);
                }
            }
            cur_x = gx;
            cur_y = gy;
        }
    }

    /* 返回起点 (8,0) */
    if (cur_x != 8 || cur_y != 0) {
        if (a_star_search(cur_x, cur_y, 8, 0, path, &path_len) == 0) {
            for (int j = 0; j < path_len; j++) {
                uint8_t px = path[j][0];
                uint8_t py = path[j][1];
                if (j == 0) {
                    TJCHMI_DrawLine(cur_x, cur_y, px, py, 63488);
                } else {
                    TJCHMI_DrawLine(path[j-1][0], path[j-1][1], px, py, 63488);
                }
            }
        }
    }
}