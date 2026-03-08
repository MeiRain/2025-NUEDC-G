#ifndef __MY_PARAMETER__
#define __MY_PARAMETER__

#include "SysConfig.h"

extern u8 DataGet[256];
extern u8 DataToSend[100];

void AnoDT_SendPar(u16 _id, s32 _val);
void AnoDT_Anl(void);
void AnoRasp_RecvOneByte(u8 data);





#endif


