#ifndef __DATA_PROC_H
#define __DATA_PROC_H

void Data_Proc(void);
void Data_Display(void);
void Data_Send(void);
int CanArm(void);
void SampleValid(int ok);

int MotKey(uint8_t event,uint8_t raw,uint8_t stable);
int MotUrgent(void);
#endif
