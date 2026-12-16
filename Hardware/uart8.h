#ifndef __UART8_H
#define __UART8_H

#include "stm32f4xx.h"

/**
  * UART8 TX（PE1）连接任务码显示屏的USART1_RX（PA10），115200-8-N-1，共地。
  * STM32通过USART3从RDK接收扫码。UART8仅启用PE1 TX，PE0留空。
  *
  * 任务码（二维码原文，例如 "426+213+432+123"）：
  *   组1 = 第一批三件物料的颜色与搬运顺序
  *   组2 = 第一批物料在粗加工区/暂存区的圆环号（两个区同一环号）
  *   组3 = 第二批三件物料的颜色与搬运顺序
  *   组4 = 第二批物料在粗加工区的圆环号
  *   规则要求第二批暂存同色码垛；执行策略保留同色环，不同色分配剩余环继续放置
  *   颜色编号：红1 黄2 蓝3 绿4 黑5 浅蓝6；放置位置1~3（非六级评分环）
  *   解析层仍接受全部数字1~6；站点放料入口另校验本批环号为1/2/3排列、三色互异
  * 转发给显示屏的内容（都以 CRLF 结尾，显示屏按行解析）：
  *   任务码行：426+213+432+123
  *   搬运信息行：S,抓取正确次数,放置正确次数,当前载物数量     例：S,3,2,2
  */

#define TASK_LINK_GROUPS   4
#define TASK_LINK_GLEN     3
#define TASK_LINK_DIGITS   (TASK_LINK_GROUPS * TASK_LINK_GLEN)   /* 12 位 */


/* 解析出来的任务码 */
typedef struct
{
    uint8_t  digit[TASK_LINK_DIGITS];   /* 12 位数字字符 '1'~'6' */
    uint8_t  color[2][3];               /* color[批][第几件] = 颜色编号 1~6，批 0=第一批 */
    uint8_t  ring[2][3];                /* ring[批][第几件] = 粗加工区圆环号 1~6 */
    uint8_t  valid;                     /* 1 = 已收到过合法任务码 */
    uint8_t  bad;                       /* 1 = 12 位里有 0/7/8/9（不合法） */
    volatile uint8_t changed;           /* 1 = 来了与上次不同的新码，处理后调 UART8_ClearChanged() */
    volatile uint16_t seq;              /* 每完整收到一帧 +1（含重复帧） */
} TaskLinkCode;

/* 本端要上报的搬运信息 */
typedef struct
{
    uint8_t grab;       /* 抓取正确次数 0~12（原料区夹取6 + 粗加工取回6） */
    uint8_t place;      /* 放置正确次数 0~12（粗加工6 + 暂存6） */
    uint8_t load;       /* 当前车载（已夹取）物料数量 0~3 */
} TaskLinkStat;

extern TaskLinkCode g_link;
extern TaskLinkStat g_link_stat;

/* ---------------- 串口本身 ---------------- */
void UART8_Init(uint32_t baud);          /* PE1 TX转发给显示屏 */
void UART8_SendByte(uint8_t byte);
void UART8_SendString(const char *str);

/* ---------------- 任务码初始化与发布 ---------------- */
void     UART8_LinkInit(void);           /* 任务码与统计清零 */
uint8_t  UART8_InjectTask(const uint8_t *digits); /* RDK、开机预置和0x1B发布12位任务码('1'~'6'), 1=合法并发布 */

/* ---------------- 任务码查询 ---------------- */
uint8_t  UART8_Valid(void);
uint8_t  UART8_NewCode(void);            /* 1 = 有新码（内部不清标志） */
void     UART8_ClearChanged(void);
uint16_t UART8_Seq(void);
void     UART8_GetCode(char *out);       /* 输出 "426+213+432+123"，out 至少 16 字节 */
void     UART8_GetGroup(uint8_t g, char *out);            /* g:0~3，输出 "426" */
uint8_t  UART8_Color(uint8_t batch, uint8_t idx);         /* batch:1~2  idx:0~2 -> 1~6 */
uint8_t  UART8_Ring(uint8_t batch, uint8_t idx);          /* 粗加工区环号 1~6 */
uint8_t  UART8_StoreRing(uint8_t idx);                    /* 第一批暂存区环号（与粗加工区同环号） */
int8_t   UART8_StackRing(uint8_t idx);                    /* 同色优先，其余按物料序分配剩余环；-1=计划非法 */
const char* UART8_ColorName(uint8_t color);               /* "RED"/"YEL"/"BLU"/"GRN"/"BLK"/"LBL" */

/* ---- 物料顺序链(第k次夹取, k=0基) ----
 *   夹取颜色 color[批][k] → 车上槽位 k(A/B/C) → 粗加工区环号 ring[批][k]
 *   → 第一轮暂存区同环号(ring[批][k]) → 第二批码垛环 = 同色优先、剩余环分配(StackRing)
 * 车上槽位的取放点(270°舵机角): A=0°, B=120°, C=240°;
 * 原料区每块入槽后舵机转120/240/0°，将下一空槽送到取放点（本次机械位置减30°）。 */
const char* UART8_SlotName(uint8_t pick);                 /* pick 0~2 -> "A"/"B"/"C" */
/* 环号反查: 返回本批放在该环的块序号(=车上槽位0~2), 0xFF=本批没有块放这个环。
   用于按机构实际可达顺序放环时, 算出每次该取哪个槽/什么颜色。 */
uint8_t UART8_PickOfRing(uint8_t batch, uint8_t ring);    /* batch 1~2, ring 1~6 */

/* ---------------- 转发给任务码显示屏 ---------------- */
void     UART8_SendTaskCode(void);        /* 发一行任务码 "426+213+432+123" */
void     UART8_SendStat(void);            /* 发一行搬运信息 "S,g,p,l" */
void     UART8_SetGrab(uint8_t n);
void     UART8_SetPlace(uint8_t n);
void     UART8_SetLoad(uint8_t n);
void     UART8_GrabOk(void);              /* 抓取正确次数 +1 */
void     UART8_PlaceOk(void);             /* 放置正确次数 +1 */
void     UART8_LoadInc(void);             /* 车上物料 +1 */
void     UART8_LoadDec(void);             /* 车上物料 -1 */
void     UART8_StatClear(void);           /* 三项计数清零并立刻上报 */

/* 可选任务：只在内容变化时转发（任务码变了发任务码行，计数变了发状态行），
   不做周期心跳。不需要自动转发可以不创建该任务，改在需要的地方直接调
   UART8_SendTaskCode() / UART8_SendStat() */
void     UART8_ReportTask(void *pvParameters); /* 首次扫码成功后启动，通知可立即上报。 */

#endif
