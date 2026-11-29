#ifndef ARM_ZDT_H
#define ARM_ZDT_H

#include "can.h"

#define ARM_ZDT_ADDR        7u     /* 与步进电机1～6共用CAN2 */
#define ARM_ZDT_MAX_PUL     4300u
#define ARM_ZDT_DIR         0u     /* 绝对正行程方向：0=CW，1=CCW；现场确认 */
#define ARM_ZDT_SPEED_RPM   120u   /* 调试初值，电机端转速 */
#define ARM_ZDT_ACC         200u
#define ARM_ZDT_TIMEOUT_MS  5000u

/* 按旧角度0～650°线性映射到0～4300脉冲（四舍五入），实测后直接改表。
 * 左上、右上先沿用同一旧位置，但可单独标定。同步带/丝杆/舵机不参与此换算。 */
#define ARM_RAW_PRE_PUL           3010u /* 旧455°：原料区进站预定位 */
#define ARM_RAW_READY_PUL         2812u /* 旧425°：对位后及前两块返回 */
#define ARM_RAW_CENTER_PUL        1191u /* 旧180°：中下物料 */
#define ARM_RAW_LEFT_PUL          4035u /* 旧610°：左上物料 */
#define ARM_RAW_RIGHT_PUL         4035u /* 旧610°：右上物料 */
#define ARM_RAW_RIGHT_LIFT_PUL    3572u /* 旧540°：右上夹紧后回转再抬丝杆 */
#define ARM_RAW_HOME_PUL            66u /* 旧10°：原料区搬运及末块收起 */
#define ARM_RAW_DEBUG_HOME_PUL     119u /* 旧18°：独立1A纯机构搬运 */
#define ARM_RAW_DEBUG_RETURN_PUL  1918u /* 旧290°：独立1A纯机构前两块返回 */
#define ARM_RING_PRE_PUL          1257u /* 旧190°：圆环站视觉预定位 */
#define ARM_ROUGH_HOME_PUL          99u /* 旧15°：粗加工取料/取回收臂 */
#define ARM_STORAGE_HOME_PUL       119u /* 旧18°：暂存取料/取回收臂 */
#define ARM_RING_1_PUL            2024u /* 旧306°：环1 */
#define ARM_RING_2_PUL            1204u /* 旧182°：环2 */
#define ARM_RING_3_PUL            2090u /* 旧316°：环3 */

enum { ARM_ZDT_TX_NONE, ARM_ZDT_TX_FAILED, ARM_ZDT_TX_SENT };
#define ARM_ZDT_NO_REPLY 0x100u

typedef struct
{
    uint16_t status;    /* 0x3A状态字，超时则为NO_REPLY。 */
    uint16_t position;  /* 手动下发后最近的0xFD应答；无应答为NO_REPLY。 */
    uint8_t tx;
} Arm_ZDT_ManualDiag;

/* 只从 MotorTask 调用发送和轮询；CAN IRQ 仅捕获应答。 */
void Arm_ZDT_OnCanRx(const volatile CanRxMsg *frame);
void Arm_ZDT_Poll(void);
uint8_t Arm_ZDT_MoveManual(uint16_t pul); /* 只下发，不等待回包。 */
uint8_t Arm_ZDT_SetTarget(uint16_t pul);
uint8_t Arm_ZDT_Ready(void);
uint8_t Arm_ZDT_AtTarget(void);
void Arm_ZDT_Stop(void);
uint16_t Arm_ZDT_Target(void);
uint8_t Arm_ZDT_Status(void);
void Arm_ZDT_GetManualDiag(uint16_t requested, Arm_ZDT_ManualDiag *diag);

#endif
