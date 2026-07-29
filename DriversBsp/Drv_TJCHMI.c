/**
 * @file    Drv_TJCHMI.c
 * @brief  �Ծ��۴�������TJC��ͨ������ ���� ����ϸע�Ͱ�
 *
 * ���ܣ�
 *   1. ͨ�� UART3 ���մ��������������ݣ��ж�����״̬����
 *   2. �����Զ���Э��֡��֡ͷ 0x55 + ������ + ���� + ֡β 0xFF 0xFF 0xFF��
 *   3. ����������ִ�У����������á��ֶ������¼��ģʽ�л���
 *   4. ���������Ļ���������񡢻����ߡ�������
 *   5. ���з��Ͳ���ͨ�� TJCPrintf ������װ���Զ������Ծ���Э��Ҫ��Ľ�����
 *
 * ����Լ����
 *   - ����Ϊ 9 �� �� 7 ��
 *   - �߼�����ϵ�����½�Ϊԭ�� (0,0)��X ��������Y ��������
 *   - ��Ļ��������ϵ�����Ͻ�Ϊԭ�� (73,42)�����ڷ������ļ�� 52 ����
 *   - ӳ���ϵ���߼� row=0 ��Ӧ��Ļ���·� Y=354���߼� row=6 ��Ӧ��Ļ���Ϸ� Y=42
 *   - ����Ѳ�飺��ʼ��Ϊ row=0������У�����������ɨ�裬Ȼ���е���࣬��һ�д�������ɨ�裬�Դ����ơ�
 */

#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stddef.h>
#include "Drv_Uart.h"
#include "Drv_TJCHMI.h"

/* ==================== ���ú� ==================== */
#define STR_LENGTH           100   /* ͨ���ַ������������ó��� */
#define MAX_WAYPOINTS        64    /* �����������洢 64 ���� */
#define MAX_FORBIDDENPOINTS  3     /* ��������� 3 ��������Ҫ�� */
#define TJC_TX_BUF_SIZE      128   /* ���ͻ�������С */
#define TJC_RX_BUF_SIZE      128   /* ����֡��������С */

/*
 * ������ʼ�������ࣨ����ͷ�ļ��ж��壬�˴���ע��˵����
 * GRID_ORIGIN_X = 73  ��0������ X
 * GRID_ORIGIN_Y = 42  ��0������ Y����Ļ���Ϸ���
 * CELL_SPACING  = 52  ���ڷ������ļ�ࣨ���أ�
 */

/* ==================== ȫ������ ==================== */

/* �������飺��¼�û����ε������������ */
static u8 waypoint_x[MAX_WAYPOINTS];
static u8 waypoint_y[MAX_WAYPOINTS];
static u8 waypoint_count = 0;           /* �Ѽ�¼�ĺ������� */

/* ���������飺�洢�����õĽ��������� */
static u8 forbiddenpoint_x[MAX_FORBIDDENPOINTS];
static u8 forbiddenpoint_y[MAX_FORBIDDENPOINTS];
static u8 forbiddenpoint_count = 0;     /* �����õĽ��������� */

/* ֡���ջ���������״̬�����й�������ʱ�洢��ǰ֡�������ֽ� */
static u8 TJC_RxBuffer[TJC_RX_BUF_SIZE];
static u8 TJC_RxLen = 0;                /* ��ǰ֡�ѽ��յ��ֽ��� */

/* ״̬��ö�� */
typedef enum {
    STATE_IDLE = 0,   /* �ȴ�֡ͷ 0x55 */
    STATE_CMD,        /* �ѻ��֡ͷ���ȴ������� */
    STATE_DATA,       /* ���ڽ������ݸ��أ�ͬʱ����֡β 0xFF�� */
    STATE_TAIL1,      /* ���յ���һ�� 0xFF���ȴ��ڶ��� 0xFF */
    STATE_TAIL2       /* ���յ��ڶ��� 0xFF���ȴ������� 0xFF */
} TJC_RxState_t;

/* ״̬����ǰ״̬�������ж��������з��ʣ� */
static TJC_RxState_t tjc_rx_state = STATE_IDLE;
u8 cmd_test;
u8 rx_data;
volatile u8 auto_mission_flag = 0;

/* ==================== �ڲ��������� ==================== */
static void TJCHMI_ParseFrame(u8 *frame, u8 len);  /* ֡�������� */
static int  GetPixelX(u8 col);                     /* �к� �� X ���� */
static int  GetPixelY(u8 row);                     /* �к� �� Y ���� */

/* ==================== ������㺯�����̶���� 52 ���أ� ==================== */

/**
 * @brief  �������кţ�0~8��ת��Ϊ�÷������ĵ���Ļ X ��������
 * @param  col : �к� (0 = ������, 8 = ������)
 * @return ��Ļ X ���꣨������
 * ��ʽ��X = ��0������_X + col * 52
 */
static int GetPixelX(u8 col)
{
    return GRID_ORIGIN_X + col * CELL_SPACING;
}

/**
 * @brief  �������кţ�0~6��ת��Ϊ�÷������ĵ���Ļ Y ��������
 * @param  row : �к� (0 = ������, 6 = ������)
 * @return ��Ļ Y ���꣨������
 * ��ʽ��Y = ���Ϸ�����_Y + (6 - row) * 52
 *       �� row=0 �� 354��row=6 �� 42
 */
static int GetPixelY(u8 row)
{
    return GRID_ORIGIN_Y + (6 - row) * CELL_SPACING;
}

/* ==================== ��Ļ���ƽӿ� ==================== */

/**
 * @brief  �򴮿�������һ��������ָ��Զ����ӽ�������
 * @param  format : ��ʽ���ַ��������� printf��֧�� %d, %s �ȣ�
 * @param  ...    : �ɱ��������Ӧ format �е�ռλ��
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
 * @brief  ����Ļ�ϻ�һ�������������񷽸���߶�
 * @param  x1, y1 : ����������� (��, ��) �� �߼�����
 * @param  x2, y2 : �յ��������� (��, ��) �� �߼�����
 * @param  color  : ������ɫֵ������ 63488=��ɫ, 2016=��ɫ, 65535=��ɫ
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

/* ==================== ֡�������� ==================== */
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
                /* �ɵ����û��Լ���Ӳ�����ƺ��� */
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

/* ==================== ����״̬�� ==================== */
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

/* ==================== ��պ��ߺ��� ==================== */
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
 * �Զ�Ѳ����ض����뺯��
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
 * @brief  ��������Ŀ������
 * ���򣺴������ (row=0) ��ʼ���������С�
 *       ��ʼ����Ϊ��������½ǣ����Բ��ô�������ɨ�裻
 *       ��һ�в��ô�������ɨ�裬��˽��档
 */
static void build_zigzag_targets(uint8_t targets[][2], uint8_t *count)
{
    *count = 0;
    /* ������� row=0 ���ϱ����� row=6 */
    for (int row = 0; row < MAP_ROWS; row++) {
        /*
         * �����жϣ�
         *   row=0 (�����)�����򣬴���������Ϊ��������½ǣ�
         *   row=1�����򣬴�������
         *   row=2�����򣬴�������
         *   ... �Դ�����
         * ����ʵ�֣�row%2 == 0 ʱ����row%2 == 1 ʱ����
         */
        if (row % 2 == 1) {  // �����кŴ�С����
            for (int col = 0; col < MAP_COLS; col++) {
                if (map_grid[row][col] == 0) {
                    targets[*count][0] = col;
                    targets[*count][1] = row;
                    (*count)++;
                }
            }
        } else {              // �����кŴӴ�С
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

    /* ��㣺���½� (8,0) */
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

    /* ������� (8,0) */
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