#include "My_Parameter.h"
#include "ANO_DT_LX.h"
#include "McuConfig.h"
#include "Drv_Uart.h"

u8 DataGet[256];
u8 DataToSend[100];
s32 userPar10 = 123;


//void AnoDT_SendPar(u16 _id, s32 _val)
//{
//	u8 _cnt = 0;
//	
//	DataToSend[_cnt++] = 0xAA;
//	DataToSend[_cnt++] = 0xFF;
//	DataToSend[_cnt++] = 0xE2;
//	DataToSend[_cnt++] = 0;
//	DataToSend[_cnt++] = BYTE0(_id);
//	DataToSend[_cnt++] = BYTE1(_id);
//	DataToSend[_cnt++] = BYTE3(_val);
//	DataToSend[_cnt++] = BYTE0(_val);
//	DataToSend[_cnt++] = BYTE1(_val);
//	DataToSend[_cnt++] = BYTE2(_val);

//	DataToSend[3] = _cnt - 4;
//	u8 check_sum1 = 0, check_sum2 = 0;
//	for(u8 i = 0; i < _cnt; i++)
//	{
//		check_sum1 += DataToSend[i];
//		check_sum2 += check_sum1;
//	}
//	DataToSend[_cnt++] = check_sum1;
//	DataToSend[_cnt++] = check_sum2;
//	
//	UartSendLXIMU(DataToSend, _cnt);
//	
//}




//===================================================================
//数据接收程序
//===================================================================

void AnoRasp_RecvOneByte(u8 data)
{
	static u8 _data_len = 0, _data_cnt = 0;
	static u8 rxstate = 0;

	//判断帧头是否满足匿名协议的0xAA
	if (rxstate == 0 && data == 0xAA)
	{
		rxstate = 1;
		DataGet[0] = data;
	}
	//判断是不是发送给本模块的数据或者是广播数据
	else if (rxstate == 1)
	{
		rxstate = 2;
		DataGet[1] = data;
	}
	//接收帧CMD字节
	else if (rxstate == 2)
	{
		rxstate = 3;
		DataGet[2] = data;
	}
	//接收数据长度字节
	else if (rxstate == 3 && data < 250)
	{
		rxstate = 4;
		DataGet[3] = data;
		_data_len = data;
		_data_cnt = 0;
	}
	//接收数据区
	else if (rxstate == 4 && _data_len > 0)
	{
		_data_len--;
		DataGet[4 + _data_cnt++] = data;
		if (_data_len == 0)
			rxstate = 5;
	}
	//接收校验字节1
	else if (rxstate == 5)
	{
		rxstate = 6;
		DataGet[4 + _data_cnt++] = data;
	}
	//接收校验字节2，表示一帧数据接收完毕，调用数据解析函数
	else if (rxstate == 6)
	{
		rxstate = 0;
		DataGet[4 + _data_cnt] = data;
//		DrvUart1SendBuf(DataGet , 30);                         //将数据发送至串口一进行查看
	}
	else
	{
		rxstate = 0;
	}
}

void AnoDT_Anl(void)
{
	u8 sc = 0;        //和校验
	
	u8 _datalen = DataGet[3];
	
	for(u8 i = 0; i < DataGet[3] + 4; i++)
	{
		sc += DataGet[i];
	}
	if((sc != DataGet[_datalen + 4]))
		return;
}


