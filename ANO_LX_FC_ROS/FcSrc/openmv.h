#ifndef _OPENMV_H_
#define _OPENMV_H_

#include "stm32f4xx.h"
#include "SysConfig.h"
#include "Drv_Uart.h"
#include "ANO_DT_LX.h"



typedef struct
{
	u8 _isUsed;
		
}__attribute__ ((__packed__)) User_myTPTv7TxStruct;


typedef struct
{
	u8 head;
	u8 addr;
	u8 ID;
	u8 dataLen;
	u8 dataBuf[5];  ///发送数据数组
	u8 sc1;
//	u8 sc2;
}__attribute__ ((__packed__)) User_myTAnoPTv7Struct;

typedef union  //联合体
{
	User_myTAnoPTv7Struct frame;
	u8 rawBytes[sizeof(User_myTAnoPTv7Struct)];
}__attribute__ ((__packed__)) User_myTAnoPTv7Frame;

//用于发送的结构体，data保存帧内容，cmd保存发送参数
typedef struct
{
	User_myTAnoPTv7Frame data;		
	User_myTPTv7TxStruct cmd; 			
}__attribute__ ((__packed__)) User_myTPTv7TxFrame;


extern u8 User_TrigRaspRGBASend;

void User_Mv_Byte(u8 data);
void User_DTRaspRunTask1Ms(void);


typedef struct {
	
    u8 id;       // 动物编号 (1-5)
    u8 quantity; // 动物数量
} AnimalEntry;





/***************************************/
//typedef struct
//{
//    u8 move_left;     // 向左运动标志（0=无，1=有）
//    u8 move_right;    // 向右运动标志
//    u8 move_forward;  // 向前运动标志
//    u8 move_backward; // 向后运动标志
//	u8 is_center;     // 离杆的距离    1-是， 0-不是
//	u8 is_recognized; // 是否识别成功
//	u8 code_num;
//} _mv_st;

//extern _mv_st mv_state;

void User_Openmv(u8 data);
//void Ano_MoveLeft(void);
//void Ano_MoveRight(void);
//void Ano_MoveForword(void);
//void Ano_MoveBackword(void);

extern User_myTAnoPTv7Frame rxFrame;


#endif




