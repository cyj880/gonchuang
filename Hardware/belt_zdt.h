#ifndef BELT_ZDT_H
#define BELT_ZDT_H

#include "can.h"
#include "lift_zdt.h"

/* CAN2地址5，Emm 0xFD绝对位置。零点=上电碰撞回零后的停留位置(Belt_ZDT_HomeBeforeScheduler；
   开关Belt_AutoHome_RunFlag=0时仍为上电时机构所在位置)；
   中心点7050，取料/收回点1540，范围0~10000。方向映射保持。
   坐标增大为CW，减小为CCW。21120脉冲=一圈。 */
#define BELT_ZDT_ADDR              5u
#define BELT_POS_MAX_PUL           10000u
#define BELT_POS_CENTER_PUL        7050   /* 当前中心标定位 */
#define BELT_POS_GRAB_PUL          1540   /* 全车取料/收回目标：原1400改为1540 */
#define BELT_POS_POSITIVE_DIR      0u     /* 正绝对目标的dir字节: 0=CW；非本次运动方向 */
#define BELT_POS_SPEED_RPM         1800u   /* 电机端转速，RPM(2026-12-15, 2200→1800) */
#define BELT_POS_ACC               200u   /* 驱动器加速度档位(2026-12-15, 220→200: 同步带降速降加速) */

/* 上电碰撞回零(2026-12-05)：与丝杆共用同一套流程，main.c在调度器启动前调用。
   向坐标减小方向(CCW，即7000→3000的方向)撞机械最逆时针处，完成后把停留位置清零。 */
#define BELT_HOME_DIR             1u      /* 回零方向dir字节: 0=CW(坐标增大) 1=CCW(坐标减小) */
#define BELT_HOME_SPEED_RPM       30u     /* 全行程约半圈，约1秒 */
#define BELT_HOME_TIMEOUT_MS      10000u
#define BELT_STALL_SPEED_RPM      10u
#define BELT_STALL_CURRENT_MA     300u    /* 5号同步带回零碰撞电流(2026-12-11, 200→300: 电机7同值; 丝杆仍200)；没到限位就停继续调大 */
#define BELT_STALL_TIME_MS        40u     /* 碰撞检测时间(2026-12-05, 100→40)；刚启动就误判碰撞则调大 */
#define BELT_ZERO_TOLERANCE       4u
void Belt_ZDT_OnCanRx(const volatile CanRxMsg *frame); /* CAN2 RX中断里调用 */

/* 位置模式到位回传(驱动器Response=Other时): 发命令前Clear, 等待中Get。 */
void Belt_ZDT_ReachedClear(void);
uint8_t Belt_ZDT_ReachedGet(void);

uint8_t Belt_ZDT_QueryPos(int32_t *pos); /* 读回同一逻辑坐标，阻塞至多40ms，1=成功 */

/* 同步带上电自动回零开关(定义在main.c): 1=开机阻塞回零,失败卡死不开机; 0=跳过回零直接开机。 */
extern uint8_t Belt_AutoHome_RunFlag;
extern volatile LiftHomeDiag_t g_belt_home_diag;

/* 阻塞到回零结束或失败；CAN2+Delay就绪、调度器未启动时调用。失败时已发退出回零+急停。 */
LiftHomeResult_t Belt_ZDT_HomeBeforeScheduler(void);

#endif
