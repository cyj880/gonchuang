#ifndef ARM_ZDT_H
#define ARM_ZDT_H

#include "can.h"
#include "lift_zdt.h"

#define ARM_ZDT_ADDR        7u     /* 与步进电机1～6共用CAN2 */
#define ARM_ZDT_MAX_PUL     4300u
#define ARM_ZDT_DIR         0u     /* 绝对正行程方向：0=CW，1=CCW；现场确认 */
#define ARM_ZDT_SPEED_RPM   300u   /* 电机端转速(2026-12-16 03:11, 240→300) */
#define ARM_ZDT_ACC         220u   /* (2026-12-16 03:11, 210→220) */
/* 到位等待上限(2026-12-05)：自本次下发起满1秒即放行，与丝杆/同步带一致；不停止电机。
   原 ARM_ZDT_TIMEOUT_MS 5000：5秒未到位(或堵转标志/掉线)即报RM故障停车蜂鸣。 */
#define ARM_ZDT_WAIT_LIMIT_MS  1000u

/* 按旧角度0～650°线性映射到0～4300脉冲（四舍五入），实测后直接改表。
 * 左上、右上已分别标定。同步带/丝杆/舵机不参与此换算。 */
#define ARM_RAW_ENTRY_PUL         2700u /* 原料区进站准备 */
#define ARM_RAW_READY_PUL         2100u /* 原料区视觉对位后及回识别位 */
#define ARM_RAW_CENTER_PUL        1191u /* 旧180°：中下物料 */
#define ARM_RAW_LEFT_PUL          4200u /* 旧620°：左上物料(2026-12-11, 原4100) */
#define ARM_RAW_RIGHT_PUL         4150u /* 旧612°：右上物料(2026-12-11, 原4050) */
#define ARM_RAW_RIGHT_LIFT_PUL    3572u /* 旧540°：右上夹紧后回转再抬丝杆 */
#define ARM_RAW_HOME_PUL            66u /* 旧10°：原料区搬运及末块收起 */
#define ARM_RAW_DEBUG_HOME_PUL     119u /* 旧18°：独立1A纯机构搬运 */
#define ARM_RAW_DEBUG_RETURN_PUL  1918u /* 旧290°：独立1A纯机构前两块返回 */
#define ARM_RING_PRE_PUL          1257u /* 旧190°：圆环站视觉预定位 */
#define ARM_ROUGH_HOME_PUL          99u /* 旧15°：粗加工取料/取回收臂 */
#define ARM_STORAGE_HOME_PUL       119u /* 旧18°：暂存取料/取回收臂 */
#define ARM_RING_1_PUL            2408u /* 环1(2026-12-16 20:14, 原2410, 配带5396) */
#define ARM_RING_2_PUL            1545u /* 环2(2026-12-11, 原1540, 配带7095) */
#define ARM_RING_3_PUL            2439u /* 环3(2026-12-16 20:14, 原2440, 配带8792) */

/* 上电碰撞回零(2026-12-05)：与丝杆/同步带共用Zdt_HomeProfile，main.c在调度器启动前调用。
   向坐标减小方向(3000→0)撞机械限位，完成后把停留位置清零。 */
#define ARM_HOME_DIR             1u      /* 回零方向dir字节：正目标用ARM_ZDT_DIR=0(CW)，坐标沿CW增大，减小方向=CCW */
#define ARM_HOME_SPEED_RPM       30u
#define ARM_HOME_TIMEOUT_MS      15000u  /* 全程4300脉冲约1.3~1.8圈，30RPM约3~4秒 */
#define ARM_STALL_SPEED_RPM      10u
#define ARM_STALL_CURRENT_MA     300u    /* 碰撞检测电流(2026-12-08, 200→300: 电机7单独加大, 丝杆/同步带仍200)；没到限位就停继续调大 */
#define ARM_STALL_TIME_MS        80u     /* 碰撞检测时间(2026-12-08, 40→80: 电机7单独加大)；刚启动就误判碰撞继续调大 */
#define ARM_ZERO_TOLERANCE       4u

enum { ARM_ZDT_TX_NONE, ARM_ZDT_TX_FAILED, ARM_ZDT_TX_SENT };
#define ARM_ZDT_NO_REPLY 0x100u
#define ARM_ZDT_POS_NONE INT32_MIN /* 位置回读无应答 */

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
uint8_t Arm_ZDT_SetTargetSpeed(uint16_t pul, uint16_t speed_rpm, uint8_t acc); /* 指定转速/档位下发(取回专用) */
/* 2026-12-05起地址7不再让流程停车：Ready恒为1(各流程的检查保留)，到位等待由AtTarget满1秒放行。
   LinkOk/Late只供屏幕诊断：LinkOk=在线+状态帧未过期+无堵转标志，Late=已超等待上限且仍未到位。 */
uint8_t Arm_ZDT_Ready(void);
uint8_t Arm_ZDT_LinkOk(void);
uint8_t Arm_ZDT_AtTarget(void);
uint8_t Arm_ZDT_AtTargetWithin(uint16_t limit_ms); /* 同上, 但等待上限由调用方指定(如原料区第1/3/5步0.8秒) */
uint8_t Arm_ZDT_Late(void);
void Arm_ZDT_Stop(void);
uint16_t Arm_ZDT_Target(void);
uint8_t Arm_ZDT_Status(void);
void Arm_ZDT_GetManualDiag(uint16_t requested, Arm_ZDT_ManualDiag *diag);
uint8_t Arm_ZDT_QueryPos(int32_t *pos); /* MotorTask内回读当前脉冲(上电回零处为0), 最长等40ms; 1=成功 */

/* 夹爪轴上电自动回零开关(定义在main.c): 1=开机阻塞回零,失败卡死不开机; 0=跳过回零直接开机。 */
extern uint8_t Arm_AutoHome_RunFlag;
extern volatile LiftHomeDiag_t g_arm_home_diag;

/* 阻塞到回零结束或失败；CAN2+Delay就绪、调度器未启动时调用。失败时已发退出回零+急停。 */
LiftHomeResult_t Arm_ZDT_HomeBeforeScheduler(void);

#endif
