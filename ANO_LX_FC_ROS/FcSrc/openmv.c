#include "openmv.h"
#include "ANO_LX.h"
/***************************************************************************
主要跟mv通信
****************************************************************************/
static void User_openmvDataFrameAnl(void);
static void User_openmvSendCheck(void);
/******************获取mv数据**********************************/
#define NUM_ENTRIES 18
//接收数据缓冲
User_myTAnoPTv7Frame rxFrame;

AnimalEntry animal_data[NUM_ENTRIES];

//接收Openmv的数据
void User_Openmv(u8 data)
{
	static u16 _recv_cnt = 0; //接收次数
	static u16 _data_cnt = 0; //数据长度
	static u8 rxstate = 0;  //接收状态

	//判断帧头是否满足匿名协议的0xAA
	if (rxstate == 0 && data == 0xAA)
	{
		_recv_cnt = 0;
		rxFrame.rawBytes[_recv_cnt++] = data;//rxFrame.rawBytes[_recv_cnt++] 数据缓冲区
		rxstate ++;
	}
	//数据地址字节
	else if (rxstate == 1)
	{
		rxFrame.rawBytes[_recv_cnt++] = data;
		rxstate ++;
	}
	//帧ID
	else if (rxstate == 2)
	{
		rxFrame.rawBytes[_recv_cnt++] = data;
		rxstate ++;
	}
	//接收数据长度
	else if (rxstate == 3)
	{
		rxFrame.rawBytes[_recv_cnt++] = data;
		rxFrame.frame.dataLen = data;
		_data_cnt = 0;
		rxstate ++;
	}
	//接收数据
	else if (rxstate == 4)
	{
		rxFrame.rawBytes[_recv_cnt++] = data;
		_data_cnt++;
		if(_data_cnt >= rxFrame.frame.dataLen)
		{
			rxstate ++;
		}
	}
	//接收SC1
	else  if (rxstate == 5)
	{
		rxFrame.frame.sc1 = data;
		rxstate =0;
		User_openmvDataFrameAnl();
	}
	//接收SC2
//	else  if (rxstate == 6)
//	{
//		rxFrame.frame.sc2 = data;
//		rxstate = 0;
//		//所有数据接收完毕，进行解析
//		User_openmvDataFrameAnl();
//	}
	else
	{
		rxstate = 0;
	}
}


/* ************************************
    解析接收到的Openmv的数据
**************************************/
static void User_openmvDataFrameAnl(void)
{
	u8 check_sum1 = 0, check_sum2 = 0;
	//根据收到的数据计算校验字节1和2
	for (u16 i = 0; i < (rxFrame.frame.dataLen + 4); i++)
	{
		check_sum1 += rxFrame.rawBytes[i];
		check_sum2 += check_sum1;
	}
	//计算出的校验字节和收到的校验字节做对比，完全一致代表本帧数据合法，不一致则跳出解析函数
	if ((check_sum1 != rxFrame.frame.sc1)) //判断sum校验      // || (check_sum2 != rxFrame.frame.sc2)
		return;

/* ************************************
        解析接收到的ID数据
**************************************/
    switch(rxFrame.frame.ID) //根据需要发送的frame.ID填入
    {
        case   0x03:  //解析网格+动物名称+动物数量
        {
//			mv_state.move_left = *((u8 *)(rxFrame.frame.dataBuf));
//			mv_state.move_right = *((u8 *)(rxFrame.frame.dataBuf + 1));
//			
//			
//			animal_data[0].

			
		}
        default : break;
    }
}




void Ano_MoveLeft(void)
{
	fc.acc_y = 5;
	fc.acc_x = 0;
	fc.acc_z = 0;
	fc.yaw = 0;
}

void Ano_MoveRight(void)
{
	fc.acc_y = -5;
	fc.acc_x = 0;
	fc.acc_z = 0;
	fc.yaw = 0;
}

void Ano_MoveForword(void)
{
	fc.acc_y = 0;
	fc.acc_x = 5;
	fc.acc_z = 0;
	fc.yaw = 0;
}


void Ano_MoveBackword(void)
{
	fc.acc_y = 0;
	fc.acc_x = -5;
	fc.acc_z = 0;
	fc.yaw = 0;
}








