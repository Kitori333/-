#ifndef  __CAMERA_H
#define  __CAMERA_H


#include "Ano_Math.h"

extern u8 animal_cnt ;
extern u8 last_animal_cnt ;

void K230_Data_Receive_Anl(uint8_t data) ;
void UserTask_K230_Logic(void);



#endif


