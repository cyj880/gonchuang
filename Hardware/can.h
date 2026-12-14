#ifndef __CAN_H
#define __CAN_H

#include "board.h"

/**********************************************************
***	ZDT_X57步进闭环控制例程
***	编写作者：ZHANGDATOU
***	技术支持：张大头闭环伺服
***	淘宝店铺：https://zhangdatou.taobao.com
***	CSDN博客：http s://blog.csdn.net/zhangdatou666
***	qq交流群：262438510
**********************************************************/

typedef struct {
	__IO CanRxMsg CAN_RxMsg;
	__IO CanTxMsg CAN_TxMsg;

	__IO bool rxFrameFlag;
	__IO uint8_t wheelSpeedOption[4]; /* addresses 1..4: 0 unknown, 1 RPM, 2 0.1 RPM */
}CAN_t;

uint8_t can_SendCmd(__IO uint8_t *cmd, uint8_t len);

extern __IO CAN_t can;

#endif
