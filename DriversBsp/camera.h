#ifndef  __CAMERA_H
#define  __CAMERA_H


#include "Ano_Math.h"

extern u8 animal_cnt ;
extern u8 last_animal_cnt ;

extern u8 k230_qr_id;     // 当前看到的 QR id
extern u8 k230_qr_data;   // QR 数据内容

void K230_Data_Receive_Anl(uint8_t data) ;
void UserTask_K230_Logic(void);



#endif


