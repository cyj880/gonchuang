#include "route_rx.h"
#include "uart7.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "arm_zdt.h"
#include "lift_zdt.h"
#include "belt_zdt.h"
#include "Light.h"
#include "route_default_data.h"
#include <string.h>

/* ================= 帧接收状态机（串口中断里逐字节喂入） =================
   当前网页20/21保存应答协议：CRC帧先发布单帧信箱，route_rx_poll任务中保存/回读确认。
   以下01/03/04为旧调试兼容接口，不用于新网页的保存确认。
   路线段帧：AA 55 | 01/03 | BATCH | N | X1L X1H Y1L Y1H | ... | SUM | 0D 0A
            （01=直角段 03=含45°斜走段, 结构相同, 收法相同）
   动作帧：  AA 55 | 04 | BATCH | CODE | SUM | 0D 0A   （CODE: 1前进/2后退/3顺时针转90度/4逆时针转90度）
   脉冲帧： AA 55 | 10 | DIR | PL0 PL1 PL2 PL3 | SUM | 0D 0A   （调试：定距运动, 原03改号）
   定位帧： AA 55 | 05 | SUB | T0 T1 T2 T3 | SUM | 0D 0A   （pos闭环/45°段/原地转向）
   高级直线:AA 55 | 08 | SUB | FLAGS | POS(4B) | YAW(2B) | SUM | 0D 0A
   链式帧： AA 55 | 07 | DIR | D0 D1 D2 D3 | L0 L1 L2 L3 | SUM | 0D 0A （一键任务链）
          SUB=0 直线定位(T=目标pos编码值) / SUB=1 右前45°段(T=段末pos) / SUB=4 左前45°段(同)
          SUB=5 缓行扫码(T=缓行目标pos) / SUB=6 二维码校准(T=0)
          SUB=2 原地左转(T=角度deg, 1~179)  / SUB=3 原地右转(T=角度deg)
   中止帧：AA 55 | 06 | SUM | 0D 0A                           （中止定位/转向闭环）
   回传帧：AA 55 | 02 | BATCH | N | X1L X1H Y1L Y1H | ... | SUM | 0D 0A
   应答帧：AA 55 | 11 | DIR | PL0 PL1 PL2 PL3 | SUM | 0D 0A   （对10帧的应答）
   帧头/命令/长度/校验/帧尾五重验证，坏帧自动丢弃重新同步。
   两批数据分存 g_route[0]/g_route[1]，帧尾 0D 0A 校验通过才置 ready 供任务取用；
   0x13选择1=第一批、2=第二批、3=两批连续，3会同时锁定两批缓存。
   01/03/04 网页协议帧校验通过后整帧原样压入回传FIFO，LCD_Task 排空经 UART7 发回网页。
   05/06 帧校验通过后先暂存，帧尾验证通过才提交 g_cmd（防坏帧触发运动）。 */

#define FRAME_HEAD1   0xAA
#define FRAME_HEAD2   0x55
#define CMD_ROUTE     0x01     /* 直角段坐标帧 */
#define CMD_ROUTE45   0x03     /* 含45°斜走段坐标帧(结构同01, 收法相同) */
#define CMD_ACTION    0x04     /* 动作指令帧(码1前进/2后退/3顺/4逆) */
#define CMD_UPLINK    0x02
#define CMD_PULSE     0x10     /* 脉冲定距运动(调试, 原0x03改号让位网页协议) */
#define CMD_POS_GO    0x05
#define CMD_POS_ABORT 0x06
#define CMD_POS_ADV   0x08
#define CMD_DEBUG_RUN 0x13
#define ROUTE_DEBUG_SEG_MAX 32u
#define FRAME_TAIL1   0x0D
#define FRAME_TAIL2   0x0A

static RouteFrame g_route[2];
static volatile uint8_t route_upload_action[2];
static volatile uint8_t route_upload_segment[2];
typedef struct
{
    uint8_t action;
    uint8_t cmd;
    uint8_t count;
    uint16_t x[ROUTE_MAX_PT];
    uint16_t y[ROUTE_MAX_PT];
} DebugRouteSegment;
static DebugRouteSegment debug_segments[2][ROUTE_DEBUG_SEG_MAX];
static volatile uint8_t debug_segment_count[2];
static volatile uint8_t route_upload_active[2];
static volatile uint8_t debug_route_busy[2];
static volatile uint8_t debug_upload_error[2];
static uint8_t debug_read_segment[2], debug_read_point[2];
static volatile uint8_t pending_action_valid;
static volatile uint8_t pending_action_batch;
static volatile uint8_t pending_action_code;

/* 20/21可靠上传：每个动作和坐标作为完整信息帧保存后确认。 */
#define ROUTE_UPLOAD_CMD 0x20u
#define ROUTE_UPLOAD_ACK 0x21u
#define ROUTE_UPLOAD_PAYLOAD_MAX (10u + 4u * ROUTE_MAX_PT)
typedef struct {
    uint32_t session;
    uint16_t expected_crc;
    uint8_t total, verified, custom, heading;
} RouteUpload;
static RouteUpload upload[2];
static uint8_t upload_rx[ROUTE_UPLOAD_PAYLOAD_MAX], upload_mail[ROUTE_UPLOAD_PAYLOAD_MAX];
static uint16_t upload_length, upload_index, upload_crc, upload_wire_crc, upload_mail_length;
static volatile uint8_t upload_pending;
static void route_upload_poll(void);
static uint16_t route_cache_crc(uint8_t index);

static uint8_t route_segment_station(const DebugRouteSegment *s)
{
    if (s->count == 2u && s->x[0] == s->x[1] && s->y[0] == s->y[1] &&
        (s->cmd == CMD_ROUTE || s->cmd == ROUTE_CMD_RING_PICK || s->cmd == ROUTE_CMD_RING_PLACE))
        return s->cmd;
    return 0;
}
static uint16_t route_crc_byte(uint16_t crc, uint8_t byte)
{
    uint8_t i;
    crc ^= byte;
    for (i = 0; i < 8u; i++) crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
    return crc;
}

/* ---- UART7 帧级发送互斥 ----
   cmd_tx_ack(MotorTask) 与 route_tx_uplink(LCD_Task) 跨任务共用 UART7,
   无锁时两帧字节交错 -> 网页与串口助手都收到坏帧。帧级锁保证一帧完整发完。 */
static SemaphoreHandle_t s_uart7_tx_mutex;
static StaticSemaphore_t s_uart7_tx_mutex_mem;
/* 独立亮度信箱，不能覆盖运动/06命令；未处理的连续设置以最后一条为准。 */
static volatile uint16_t light_request;
/* 站点身份映射(2026-11-21): [1..4]=位置i(默认布局原料/暂存/粗加工/扫码位)上的身份编号(1原料/2暂存/3粗加工/4扫码)。
   上电默认=默认布局; 0x25帧应用后更新, 06中止/重新上传不清除(属场地配置)。 */
static uint8_t stationRoleTable[5] = {0u, 1u, 2u, 3u, 4u};
static volatile uint32_t role_request;
/* 内置默认路线作废标志(2026-12-05, 见route_default_fallback)：上位机发来路线或站点布局改变后置1，
   重新上电清零。作废后PI7一键启动不再使用默认路线，只能运行上位机新传来的路线。 */
static volatile uint8_t default_route_void;
uint8_t route_station_role(uint8_t pos)
{
    return (pos >= 1u && pos <= 4u) ? stationRoleTable[pos] : 0u;
}
/* 常规第二批从当前暂存站位起步。 */
static uint8_t storage_position(void)
{
    uint8_t pos;
    for (pos = 1u; pos < 4u; ++pos)
        if (route_station_role(pos) == 2u) break;
    return pos;
}

static uint8_t route_storage_at(uint16_t x, uint16_t y)
{
    static const uint16_t xy[4][2] = {{1200,1900}, {400,1200}, {1200,400}, {2000,1200}};
    const uint16_t *point = xy[storage_position() - 1u];
    return (uint8_t)(x == point[0] && y == point[1]);
}

/* 独立信箱，参数帧不会占用运动/06命令槽。 */
static StraightTuneRequest straight_tune_mail;
static volatile uint8_t straight_tune_pending;
#define STRAIGHT_TUNE_WRITE_LEN (2u + 4u * STRAIGHT_TUNE_COUNT)

void route_rx_init(void)
{
    light_request = 0;
    straight_tune_pending = 0;
    s_uart7_tx_mutex = xSemaphoreCreateMutexStatic(&s_uart7_tx_mutex_mem);
}     /* [0]=第一批 [1]=第二批 */

/* 通用命令槽：ISR 写 / MotorTask 取（uint32 对齐写原子，ready 最后置位）
   03帧: dir=方向码 param=脉冲数; 05帧: sub=0直线/1右前45°/2左转/3右转/4左前45°/5缓行扫码/6二维码校准/7回右上角 */
typedef struct
{
    volatile uint8_t  type;         /* CMD_PULSE / CMD_POS_GO / CMD_POS_ABORT */
    volatile uint8_t  dir;          /* 03帧: 方向码 */
    volatile uint8_t  sub;          /* 05/08帧: 子命令 */
    volatile uint8_t  flags;        /* 08帧: bit0相对位置, bit1指定yaw */
    volatile uint32_t param;        /* 03帧: 脉冲数; 05帧: 目标位置; 07帧: 45°段末 */
    volatile uint32_t param2;       /* 07帧: 直线段目标位置 */
    volatile int16_t  yaw_target;   /* 08帧: LCD坐标目标yaw(0~360deg) */
    volatile uint8_t  ready;        /* 1 = 有未取走的新命令 */
    volatile uint8_t  cnt;          /* 累计收到的有效命令数(饱和255) */
} ZbeeCmdSlot;

static ZbeeCmdSlot g_cmd;

/* ---- 最近动作码(04动作帧): 已原样回传网页, 此变量供车端逻辑/调试取用 ---- */
static volatile uint8_t g_act_code = 0;      /* 1前进/2后退/3顺时针转90度/4逆时针转90度 */
static volatile uint8_t g_act_new  = 0;      /* 1 = 有未取走的新动作帧 */

typedef enum
{
    RX_H1, RX_H2, RX_CMD, RX_BATCH, RX_ACT, RX_CNT, RX_DATA, RX_SUM, RX_T1, RX_T2,
    RX_P_DATA, RX_UP_LEN_LO, RX_UP_LEN_HI, RX_UP_DATA, RX_UP_CRC_LO,
    RX_UP_CRC_HI, RX_UP_T1, RX_UP_T2
} RxState;

static RxState rx_state = RX_H1;
static uint8_t rx_cmd, rx_batch, rx_cnt, rx_idx, rx_sum_calc;
static uint8_t rx_buf[4 * ROUTE_MAX_PT];
static uint8_t rx_p_dir, rx_p_bytes[STRAIGHT_TUNE_WRITE_LEN], rx_p_idx, rx_p_len;
static uint8_t rx_act;                                /* 04帧动作码(1前进/2后退/3顺/4逆) */

/* ---- 整帧捕获缓冲: 帧头到帧尾逐字节暂存, 校验通过后整帧原样入回传FIFO ---- */
static uint8_t  rx_frame_buf[8 + 4 * ROUTE_MAX_PT];
static uint16_t rx_frame_len;
static volatile TickType_t rx_last_tick;              /* 最后喂字节时刻(超时复位用) */

/* ---- 回传FIFO: ISR把校验通过的整帧原样入队, LCD_Task排空经UART7发回网页 ----
   单生产者(UART7中断)/单消费者(LCD_Task)环形队列; 满则整帧丢弃并计数(网页帧计数可发现)。
   回传是暂态的: 车开跑前网页把路线发完、车端逐帧回传确认后, FIFO空即闲置, 不常驻占用。 */
#define ECHO_FIFO_SZ 512u
static uint8_t  echo_buf[ECHO_FIFO_SZ];
static volatile uint16_t echo_head = 0, echo_tail = 0;
static uint16_t echo_drop = 0;
static void echo_push_frame(const uint8_t *p, uint16_t n);   /* 前向声明: ISR在校验通过处(274/280)先调用, 定义在后 */

/* 喂入一个接收字节（在 UART7 中断服务函数中调用） */
void route_rx_byte(uint8_t ch)
{
    /* 整帧捕获: 帧头启动新捕获, 非空闲态字节全部追加(供校验通过后原样回传) */
    if (rx_state == RX_H1)
    {
        if (ch == FRAME_HEAD1)
        {
            rx_frame_len = 0;
            rx_frame_buf[rx_frame_len++] = ch;
        }
    }
    else if (rx_frame_len < (uint16_t)sizeof(rx_frame_buf))
    {
        rx_frame_buf[rx_frame_len++] = ch;
    }
    rx_last_tick = xTaskGetTickCount();          /*喂字节时刻(帧中途超时复位用)*/

    switch (rx_state)
    {
    case RX_H1:
        if (ch == FRAME_HEAD1) rx_state = RX_H2;
        break;

    case RX_H2:
        rx_state = (ch == FRAME_HEAD2) ? RX_CMD : RX_H1;
        break;

    case RX_CMD:
        rx_sum_calc = ch;
        rx_cmd = ch;
        if (ch == ROUTE_UPLOAD_CMD) { upload_crc = route_crc_byte(0xFFFFu, ch); rx_state = RX_UP_LEN_LO; }
        else if (ch == CMD_ROUTE || ch == CMD_ROUTE45)  rx_state = RX_BATCH;
        else if (ch == CMD_ACTION)                 rx_state = RX_BATCH;   /*批号后跟1字节动作码*/
        else if (ch == CMD_PULSE)  { rx_p_idx = 0; rx_p_len = 5; rx_state = RX_P_DATA; }
        else if (ch == CMD_POS_GO) { rx_p_idx = 0; rx_p_len = 5; rx_state = RX_P_DATA; }
        else if (ch == CMD_POS_ADV) { rx_p_idx = 0; rx_p_len = 8; rx_state = RX_P_DATA; }
        else if (ch == CMD_RDK_CENTER) { rx_p_idx = 0; rx_p_len = 2; rx_state = RX_P_DATA; }
        else if (ch == CMD_RING_ALIGN) { rx_p_idx = 0; rx_p_len = 2; rx_state = RX_P_DATA; }
        else if (ch == CMD_ARM_POS) { rx_p_idx = 0; rx_p_len = 2; rx_state = RX_P_DATA; }
        else if (ch == CMD_LIFT_POS) { rx_p_idx = 0; rx_p_len = 4; rx_state = RX_P_DATA; }
        else if (ch == CMD_SERVO_ANGLE) { rx_p_idx = 0; rx_p_len = 4; rx_state = RX_P_DATA; }
        else if (ch == CMD_BELT_POS) { rx_p_idx = 0; rx_p_len = 4; rx_state = RX_P_DATA; }
        else if (ch == CMD_GRAB_SEQ) { rx_p_idx = 0; rx_p_len = 1; rx_state = RX_P_DATA; }
        else if (ch == CMD_TASK_INJECT) { rx_p_idx = 0; rx_p_len = 6; rx_state = RX_P_DATA; }
        else if (ch == CMD_STATION_RUN) { rx_p_idx = 0; rx_p_len = 1; rx_state = RX_P_DATA; }
        else if (ch == CMD_STRAIGHT_TUNE) { rx_p_idx = 0; rx_p_len = 2; rx_state = RX_P_DATA; }
        else if (ch == CMD_LIGHT_PWM) { rx_p_idx = 0; rx_p_len = 1; rx_state = RX_P_DATA; }
        else if (ch == CMD_RAW_RUN) { rx_p_idx = 0; rx_p_len = 1; rx_state = RX_P_DATA; }
        else if (ch == CMD_PLACE_SEQ) { rx_p_idx = 0; rx_p_len = 1; rx_state = RX_P_DATA; }
        else if (ch == CMD_STATION_ROLE) { rx_p_idx = 0; rx_p_len = 4; rx_state = RX_P_DATA; }
        else if (ch == CMD_POS_ABORT || ch == CMD_RUNALL || ch == CMD_STACK_ALIGN)
            rx_state = RX_SUM;                     /*无载荷, 累加和=命令字本身*/
        else if (ch == CMD_DEBUG_RUN) { rx_p_idx = 0; rx_p_len = 1; rx_state = RX_P_DATA; }
        else if (ch == CMD_CHAIN)  { rx_p_idx = 0; rx_p_len = 9; rx_state = RX_P_DATA; }
        else                       rx_state = RX_H1;
        break;

    case RX_UP_LEN_LO:
        upload_length = ch;
        upload_crc = route_crc_byte(upload_crc, ch);
        rx_state = RX_UP_LEN_HI;
        break;
    case RX_UP_LEN_HI:
        upload_length |= (uint16_t)ch << 8;
        upload_crc = route_crc_byte(upload_crc, ch);
        upload_index = 0;
        rx_state = upload_length >= 7u && upload_length <= ROUTE_UPLOAD_PAYLOAD_MAX ? RX_UP_DATA : RX_H1;
        break;
    case RX_UP_DATA:
        upload_rx[upload_index++] = ch;
        upload_crc = route_crc_byte(upload_crc, ch);
        if (upload_index == upload_length) rx_state = RX_UP_CRC_LO;
        break;
    case RX_UP_CRC_LO: upload_wire_crc = ch; rx_state = RX_UP_CRC_HI; break;
    case RX_UP_CRC_HI:
        upload_wire_crc |= (uint16_t)ch << 8;
        rx_state = upload_wire_crc == upload_crc ? RX_UP_T1 : RX_H1;
        break;
    case RX_UP_T1: rx_state = ch == 0x0Du ? RX_UP_T2 : RX_H1; break;
    case RX_UP_T2:
        if (ch == 0x0Au && !upload_pending)
        {
            uint16_t j;
            for (j = 0; j < upload_length; j++) upload_mail[j] = upload_rx[j];
            upload_mail_length = upload_length;
            upload_pending = 1; /* 最后发布；任务处理完前ISR不覆盖mail。 */
        }
        rx_state = RX_H1;
        break;

    case RX_BATCH:
        if (ch < 1 || ch > 2) { rx_state = RX_H1; break; }   /* 批号非法丢帧 */
        rx_batch = ch;
        rx_sum_calc += ch;
        rx_state = (rx_cmd == CMD_ACTION) ? RX_ACT : RX_CNT;
        break;

    case RX_ACT:                                 /* 04帧动作码: 1前进/2后退/3顺/4逆 */
        if (ch < 1 || ch > 4) { rx_state = RX_H1; break; }
        rx_act = ch;
        rx_sum_calc += ch;
        rx_state = RX_SUM;
        break;

    case RX_CNT:
        rx_cnt = ch;
        rx_sum_calc += ch;
        if (rx_cnt == 0 || rx_cnt > ROUTE_MAX_PT) { rx_state = RX_H1; break; }
        rx_idx = 0;
        rx_state = RX_DATA;
        break;

    case RX_DATA:
        rx_buf[rx_idx++] = ch;
        rx_sum_calc += ch;
        if (rx_idx >= (uint16_t)(4 * rx_cnt)) rx_state = RX_SUM;
        break;

    /* 03/05帧载荷: 字节0(方向/子命令) + 4字节参数(小端) 共5字节, 字节0合法性即时校验 */
    case RX_P_DATA:
        if (rx_cmd == CMD_STRAIGHT_TUNE)
        {
            if (rx_p_idx == 0)
            {
                if (ch > STRAIGHT_TUNE_RESET) { rx_state = RX_H1; break; }
                if (ch == STRAIGHT_TUNE_WRITE) rx_p_len = STRAIGHT_TUNE_WRITE_LEN;
            }
            rx_p_bytes[rx_p_idx++] = ch;
            rx_sum_calc += ch;
            if (rx_p_idx == rx_p_len) rx_state = RX_SUM;
            break;
        }
        if (rx_cmd == CMD_LIFT_POS || rx_cmd == CMD_SERVO_ANGLE ||
            rx_cmd == CMD_BELT_POS)
        {
            rx_p_bytes[rx_p_idx++] = ch;
            rx_sum_calc += ch;
            if (rx_p_idx == 4) rx_state = RX_SUM;
            break;
        }
        if (rx_cmd == CMD_ARM_POS)
        {
            rx_p_bytes[rx_p_idx++] = ch;
            rx_sum_calc += ch;
            if (rx_p_idx == 2) rx_state = RX_SUM;
            break;
        }
        if (rx_cmd == CMD_RING_ALIGN)
        {
            if ((rx_p_idx == 0 && ch > 4) ||
                (rx_p_idx == 1 && ch != 0 && ch != 1 && ch != 0xFF))
            { rx_state = RX_H1; break; }
            rx_p_bytes[rx_p_idx++] = ch;
            rx_sum_calc += ch;
            if (rx_p_idx == 2) rx_state = RX_SUM;
            break;
        }
        if (rx_cmd == CMD_STATION_ROLE)
        {
            rx_p_bytes[rx_p_idx++] = ch;
            rx_sum_calc += ch;
            if (rx_p_idx == 4) rx_state = RX_SUM;
            break;
        }
        if (rx_cmd == CMD_RDK_CENTER)
        {
            /* 短帧的首字节为校验和14，不与合法方向00/01/FF冲突。 */
            if (rx_p_idx == 0 && ch == CMD_RDK_CENTER)
            {
                rx_p_len = 0;
                rx_state = RX_T1;
                break;
            }
            if (ch != 0 && ch != 1 && ch != 0xFF)
            {
                rx_state = RX_H1;
                break;
            }
            rx_p_bytes[rx_p_idx++] = ch;
            rx_sum_calc += ch;
            if (rx_p_idx >= rx_p_len) rx_state = RX_SUM;
            break;
        }
        if (rx_p_idx == 0)
        {
            uint8_t bmax = 0;
            if (rx_cmd == CMD_PULSE)       bmax = PULSE_DIR_CW;   /*方向码 0~9*/
            else if (rx_cmd == CMD_POS_GO) bmax = 7;              /*子命令 0=直线 1=右前45° 2=左转 3=右转 4=左前45° 5=缓行扫码 6=二维码校准 7=回右上角*/
            else if (rx_cmd == CMD_POS_ADV) bmax = 5;              /*0直线/1右前/2绝对yaw/3左转/4右转/5右后*/
            else if (rx_cmd == CMD_DEBUG_RUN) bmax = 3;            /*1批次1/2批次2/3两批连续*/
            else if (rx_cmd == CMD_GRAB_SEQ) bmax = 3;             /*0=按当前序号 1~3=固定第几块*/
            else if (rx_cmd == CMD_LIGHT_PWM) bmax = 100;          /* PI6亮度百分比 */
            else if (rx_cmd == CMD_RAW_RUN) bmax = 2;              /*独立原料区批次1/2*/
            else if (rx_cmd == CMD_STATION_RUN || rx_cmd == CMD_PLACE_SEQ) bmax = 4;            /*1首轮粗加工/2次轮粗加工/3首轮暂存/4次轮暂存*/
            else if (rx_cmd == CMD_TASK_INJECT) bmax = 0xFF;       /*任务码压缩字节, 半字节校验在应用层*/
            else if (rx_cmd == CMD_CHAIN)  bmax = 4;              /*方向: 仅1=右前 4=左前合法(见下)*/
            else { rx_state = RX_H1; break; }
            if (rx_cmd == CMD_CHAIN && ch != 1 && ch != 4) { rx_state = RX_H1; break; }
            if ((rx_cmd == CMD_DEBUG_RUN || rx_cmd == CMD_PLACE_SEQ || rx_cmd == CMD_RAW_RUN || rx_cmd == CMD_STATION_RUN) && ch < 1)
            { rx_state = RX_H1; break; }
            if (ch > bmax) { rx_state = RX_H1; break; }
            rx_p_dir = ch;                 /*复用: 03存方向, 05存子命令*/
        }
        else
        {
            rx_p_bytes[rx_p_idx - 1] = ch;
            if (rx_cmd == CMD_POS_ADV && rx_p_idx == 1 && ch > 3)
            {
                rx_state = RX_H1;           /*08帧只允许bit0/bit1*/
                break;
            }
        }
        rx_sum_calc += ch;
        if (++rx_p_idx >= rx_p_len) rx_state = RX_SUM;
        break;

    case RX_SUM:
        if ((uint8_t)rx_sum_calc == ch)
        {
            if (rx_cmd == CMD_PULSE || rx_cmd == CMD_POS_GO || rx_cmd == CMD_POS_ADV ||
                rx_cmd == CMD_CHAIN || rx_cmd == CMD_POS_ABORT || rx_cmd == CMD_RUNALL ||
                rx_cmd == CMD_STACK_ALIGN || rx_cmd == CMD_STRAIGHT_TUNE ||
                rx_cmd == CMD_DEBUG_RUN || rx_cmd == CMD_RDK_CENTER || rx_cmd == CMD_RING_ALIGN ||
                rx_cmd == CMD_ARM_POS || rx_cmd == CMD_LIFT_POS ||
                rx_cmd == CMD_SERVO_ANGLE || rx_cmd == CMD_BELT_POS ||
                rx_cmd == CMD_GRAB_SEQ || rx_cmd == CMD_TASK_INJECT || rx_cmd == CMD_PLACE_SEQ || rx_cmd == CMD_RAW_RUN || rx_cmd == CMD_LIGHT_PWM || rx_cmd == CMD_STATION_RUN || rx_cmd == CMD_STATION_ROLE)
            {
                /* 位置命令在帧尾通过后再提交（见 RX_T2） */
                rx_state = RX_T1;
            }
            else if (rx_cmd == CMD_ROUTE || rx_cmd == CMD_ROUTE45)
            {
                RouteFrame* f = &g_route[rx_batch - 1];
                uint8_t i;
                for (i = 0; i < rx_cnt; i++)
                {
                    f->x[i] = (uint16_t)rx_buf[4 * i]     | ((uint16_t)rx_buf[4 * i + 1] << 8);
                    f->y[i] = (uint16_t)rx_buf[4 * i + 2] | ((uint16_t)rx_buf[4 * i + 3] << 8);
                }
                f->batch = rx_batch;
                f->count = rx_cnt;
                /*ready 在帧尾校验通过后置位(见RX_T2), 防坏帧尾污染显示*/
                rx_state = RX_T1;
            }
            else if (rx_cmd == CMD_ACTION)
            {
                /*动作码已在RX_ACT校验暂存, 此处只留状态, 帧尾通过后提交(见RX_T2)*/
                rx_state = RX_T1;
            }
            else rx_state = RX_H1;
        }
        else rx_state = RX_H1;
        break;

    case RX_T1:
        rx_state = (ch == FRAME_TAIL1) ? RX_T2 : RX_H1;
        break;

    case RX_T2:
        if (ch == FRAME_TAIL2)
        {
            if (rx_cmd == CMD_STRAIGHT_TUNE)
            {
                if (!straight_tune_pending)
                {
                    straight_tune_mail.op = rx_p_bytes[0];
                    straight_tune_mail.tag = rx_p_bytes[1];
                    if (straight_tune_mail.op == STRAIGHT_TUNE_WRITE)
                        memcpy(straight_tune_mail.values, &rx_p_bytes[2], sizeof straight_tune_mail.values);
                    __DMB();
                    straight_tune_pending = 1;
                }
            }
            else if (rx_cmd == CMD_LIGHT_PWM)
            {
                light_request = (uint16_t)(0x100u | rx_p_dir); /* 帧尾通过才发布 */
            }
            else if (rx_cmd == CMD_STATION_ROLE)
            {
                /* m1..m4=位置1..4的身份编号, 须1..4且互异; 合法才进邮箱应用。 */
                if (rx_p_bytes[0] >= 1 && rx_p_bytes[0] <= 4 && rx_p_bytes[1] >= 1 && rx_p_bytes[1] <= 4 &&
                    rx_p_bytes[2] >= 1 && rx_p_bytes[2] <= 4 && rx_p_bytes[3] >= 1 && rx_p_bytes[3] <= 4 &&
                    rx_p_bytes[0] != rx_p_bytes[1] && rx_p_bytes[0] != rx_p_bytes[2] && rx_p_bytes[0] != rx_p_bytes[3] &&
                    rx_p_bytes[1] != rx_p_bytes[2] && rx_p_bytes[1] != rx_p_bytes[3] && rx_p_bytes[2] != rx_p_bytes[3])
                    role_request = (uint32_t)rx_p_bytes[0] | ((uint32_t)rx_p_bytes[1] << 8) |
                                   ((uint32_t)rx_p_bytes[2] << 16) | ((uint32_t)rx_p_bytes[3] << 24);
            }
            else if (rx_cmd == CMD_PULSE)
            {
                uint32_t pl = (uint32_t)rx_p_bytes[0] |
                              ((uint32_t)rx_p_bytes[1] << 8) |
                              ((uint32_t)rx_p_bytes[2] << 16) |
                              ((uint32_t)rx_p_bytes[3] << 24);
                if (pl >= 1 && pl <= PULSE_MAX)
                {
                    g_cmd.type   = CMD_PULSE;
                    g_cmd.param  = pl;                   /*uint32对齐写, 原子*/
                    g_cmd.dir    = rx_p_dir;
                    g_cmd.sub    = 0;
                    if (g_cmd.cnt < 255) g_cmd.cnt++;
                    g_cmd.ready  = 1;                    /*最后置位, MotorTask取走*/
                }
            }
            else if (rx_cmd == CMD_BELT_POS)
            {
                /* P=绝对坐标0~10000：上电位0、抓取1540、中心7050。 */
                int32_t sv = (int32_t)((uint32_t)rx_p_bytes[0] |
                               ((uint32_t)rx_p_bytes[1] << 8) |
                               ((uint32_t)rx_p_bytes[2] << 16) |
                               ((uint32_t)rx_p_bytes[3] << 24));
                if (sv >= 0 && sv <= (int32_t)BELT_POS_MAX_PUL)
                {
                    g_cmd.type = CMD_BELT_POS;
                    g_cmd.param = (uint32_t)sv;          /*uint32对齐写, 原子*/
                    g_cmd.dir = 0;
                    g_cmd.sub = 0;
                    g_cmd.flags = 0;
                    g_cmd.param2 = 0;
                    g_cmd.yaw_target = 0;
                    if (g_cmd.cnt < 255) g_cmd.cnt++;
                    g_cmd.ready = 1;                     /*最后置位, MotorTask取走*/
                }
            }
            else if (rx_cmd == CMD_POS_GO)
            {
                g_cmd.type   = CMD_POS_GO;
                g_cmd.sub    = rx_p_dir;                 /*0=开始 1=中止*/
                g_cmd.param  = (uint32_t)rx_p_bytes[0] |
                               ((uint32_t)rx_p_bytes[1] << 8) |
                               ((uint32_t)rx_p_bytes[2] << 16) |
                               ((uint32_t)rx_p_bytes[3] << 24);
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
            else if (rx_cmd == CMD_POS_ADV)
            {
                int16_t yaw = (int16_t)((uint16_t)rx_p_bytes[5] |
                                        ((uint16_t)rx_p_bytes[6] << 8));
                uint32_t param = (uint32_t)rx_p_bytes[1] |
                                 ((uint32_t)rx_p_bytes[2] << 8) |
                                 ((uint32_t)rx_p_bytes[3] << 16) |
                                 ((uint32_t)rx_p_bytes[4] << 24);
                if (yaw < 0 || yaw > 360 ||
                    ((rx_p_dir == 1 || rx_p_dir == 5) && (!(rx_p_bytes[0] & 0x01) ||
                                       param == 0 || param > 0x7FFFFFFFu)) ||
                    (rx_p_dir == 2 && (rx_p_bytes[0] != 0x02 || param != 0)) ||
                    ((rx_p_dir == 3 || rx_p_dir == 4) && (rx_p_bytes[0] != 0 || param > 360 || yaw != 0)))
                {
                    rx_state = RX_H1;
                    break;
                }
                g_cmd.type   = CMD_POS_ADV;
                g_cmd.sub    = rx_p_dir;
                g_cmd.flags  = rx_p_bytes[0];
                g_cmd.param  = param;
                g_cmd.yaw_target = yaw;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
            else if (rx_cmd == CMD_POS_ABORT)
            {
                g_cmd.type   = CMD_POS_ABORT;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
            else if (rx_cmd == CMD_STACK_ALIGN)
            {
                g_cmd.type   = CMD_STACK_ALIGN;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
            else if (rx_cmd == CMD_CHAIN)
            {
                g_cmd.type   = CMD_CHAIN;
                g_cmd.dir    = rx_p_dir;                 /*1=右前45° 4=左前45°*/
                g_cmd.sub    = 0;
                g_cmd.param  = (uint32_t)rx_p_bytes[0] |   /*45°段末位置*/
                               ((uint32_t)rx_p_bytes[1] << 8) |
                               ((uint32_t)rx_p_bytes[2] << 16) |
                               ((uint32_t)rx_p_bytes[3] << 24);
                g_cmd.param2 = (uint32_t)rx_p_bytes[4] |   /*直线段目标位置*/
                               ((uint32_t)rx_p_bytes[5] << 8) |
                               ((uint32_t)rx_p_bytes[6] << 16) |
                               ((uint32_t)rx_p_bytes[7] << 24);
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
            else if (rx_cmd == CMD_ROUTE || rx_cmd == CMD_ROUTE45)
            {
                default_route_void = 1;                       /*旧协议路线帧同样使内置默认路线作废*/
                g_route[rx_batch - 1].ready = 1;                 /*帧尾校验通过, 正式提交*/
                if (!debug_route_busy[rx_batch - 1] && !upload[rx_batch - 1].session &&
                    pending_action_valid && pending_action_batch == rx_batch &&
                    rx_cnt >= 2 &&
                    debug_segment_count[rx_batch - 1] < ROUTE_DEBUG_SEG_MAX)
                {
                    DebugRouteSegment *s;
                    uint8_t i;
                    uint16_t first_x = (uint16_t)rx_buf[0] | ((uint16_t)rx_buf[1] << 8);
                    uint16_t first_y = (uint16_t)rx_buf[2] | ((uint16_t)rx_buf[3] << 8);
                    /*批次1从启停区重新上传时替换旧记录，不能把两次路线拼接。*/
                    if (rx_batch == 1 && first_x == 2200 &&
                        (first_y == 2200 || first_y == 200))
                    {
                        debug_segment_count[0] = 0;
                        debug_upload_error[0] = 0;
                    }
                    s = &debug_segments[rx_batch - 1][debug_segment_count[rx_batch - 1]];
                    s->action = pending_action_code;
                    s->cmd = rx_cmd;
                    s->count = rx_cnt;
                    for (i = 0; i < rx_cnt; i++)
                    {
                        s->x[i] = (uint16_t)rx_buf[4 * i] | ((uint16_t)rx_buf[4 * i + 1] << 8);
                        s->y[i] = (uint16_t)rx_buf[4 * i + 2] | ((uint16_t)rx_buf[4 * i + 3] << 8);
                    }
                    debug_segment_count[rx_batch - 1]++;
                    route_upload_segment[rx_batch - 1] = 1;
                }
                else if (!debug_route_busy[rx_batch - 1] && !upload[rx_batch - 1].session)
                    debug_upload_error[rx_batch - 1] = 1;
                if (pending_action_batch == rx_batch) pending_action_valid = 0;
                echo_push_frame(rx_frame_buf, rx_frame_len);     /*整帧原样入回传FIFO, LCD_Task排空发回网页*/
            }
            else if (rx_cmd == CMD_ACTION)
            {
                default_route_void = 1;                       /*旧协议动作帧同样使内置默认路线作废*/
                g_act_code = rx_act;                             /*路线上传只记录动作，不提交运动命令*/
                g_act_new = 1;
                if (!debug_route_busy[rx_batch - 1] && !upload[rx_batch - 1].session)
                {
                    if (!route_upload_active[rx_batch - 1])
                    {
                        route_upload_active[rx_batch - 1] = 1;
                        debug_segment_count[rx_batch - 1] = 0;
                        debug_upload_error[rx_batch - 1] = 0;
                    }
                    else if (pending_action_valid && pending_action_batch == rx_batch)
                        debug_upload_error[rx_batch - 1] = 1;
                    pending_action_valid = 1;
                    pending_action_batch = rx_batch;
                    pending_action_code = rx_act;
                    route_upload_action[rx_batch - 1] = 1;
                    route_upload_segment[rx_batch - 1] = 0;
                }
                echo_push_frame(rx_frame_buf, rx_frame_len);     /*动作帧也原样回传网页*/
            }
            else if (rx_cmd == CMD_DEBUG_RUN)
            {
                g_cmd.type   = CMD_DEBUG_RUN;
                g_cmd.param  = rx_p_dir;                         /*批次号*/
                g_cmd.sub    = 0;
                g_cmd.flags  = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
            else if (rx_cmd == CMD_ARM_POS)
            {
                uint16_t pul = (uint16_t)rx_p_bytes[0] | ((uint16_t)rx_p_bytes[1] << 8);
                if (pul > ARM_ZDT_MAX_PUL)
                { rx_state = RX_H1; break; }
                g_cmd.type = CMD_ARM_POS;
                g_cmd.param = pul;
                g_cmd.dir = g_cmd.sub = g_cmd.flags = 0;
                g_cmd.param2 = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_RING_ALIGN)
            {
                uint8_t op = rx_p_bytes[0], value = rx_p_bytes[1];
                if ((op == 0 && value != 0) || ((op == 1 || op == 3) && value == 0) || (op == 4 && value != 0))
                { rx_state = RX_H1; break; }
                g_cmd.type = CMD_RING_ALIGN;
                g_cmd.sub = op;
                g_cmd.dir = value;
                g_cmd.flags = 0;
                g_cmd.param = g_cmd.param2 = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_SERVO_ANGLE)
            {
                uint16_t a180 = (uint16_t)(rx_p_bytes[0] |
                                ((uint16_t)rx_p_bytes[1] << 8));
                uint16_t a270 = (uint16_t)(rx_p_bytes[2] |
                                ((uint16_t)rx_p_bytes[3] << 8));
                if (a180 > 180u || a270 > 270u)
                { rx_state = RX_H1; break; }
                g_cmd.type = CMD_SERVO_ANGLE;
                g_cmd.param = a180;             /*180°舵机角度*/
                g_cmd.param2 = a270;            /*270°舵机角度*/
                g_cmd.dir = g_cmd.sub = g_cmd.flags = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_LIFT_POS)
            {
                uint32_t pul = (uint32_t)rx_p_bytes[0] |
                               ((uint32_t)rx_p_bytes[1] << 8) |
                               ((uint32_t)rx_p_bytes[2] << 16) |
                               ((uint32_t)rx_p_bytes[3] << 24);
                if (pul > LIFT_POS_MAX_PUL)
                { rx_state = RX_H1; break; }
                g_cmd.type = CMD_LIFT_POS;
                g_cmd.param = pul;
                g_cmd.dir = g_cmd.sub = g_cmd.flags = 0;
                g_cmd.param2 = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_GRAB_SEQ || rx_cmd == CMD_PLACE_SEQ || rx_cmd == CMD_RAW_RUN || rx_cmd == CMD_STATION_RUN)
            {
                g_cmd.type = rx_cmd;
                g_cmd.param = rx_p_dir;                  /*1A块序选择 / 1C站点选择*/
                g_cmd.dir = 0;
                g_cmd.sub = 0;
                g_cmd.flags = 0;
                g_cmd.param2 = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_TASK_INJECT)
            {
                g_cmd.type = CMD_TASK_INJECT;
                /* 通用载荷接收将首字节放rx_p_dir，其余5字节放rx_p_bytes[0..4]。 */
                g_cmd.param = ((uint32_t)rx_p_dir << 24) |
                              ((uint32_t)rx_p_bytes[0] << 16) |
                              ((uint32_t)rx_p_bytes[1] << 8)  |
                              (uint32_t)rx_p_bytes[2];
                g_cmd.param2 = ((uint32_t)rx_p_bytes[3] << 8) |
                               (uint32_t)rx_p_bytes[4];
                g_cmd.dir = 0;
                g_cmd.sub = 0;
                g_cmd.flags = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_RDK_CENTER)
            {
                if (rx_p_len == 2 && rx_p_bytes[0] == 0 && rx_p_bytes[1] == 0)
                {
                    rx_state = RX_H1;              /*两个轴均禁用时不启动*/
                    break;
                }
                g_cmd.type = CMD_RDK_CENTER;
                g_cmd.dir = (rx_p_len == 2) ? rx_p_bytes[0] : 0;
                g_cmd.sub = (rx_p_len == 2) ? rx_p_bytes[1] : 0;
                g_cmd.flags = (rx_p_len == 2) ? 1 : 0;
                g_cmd.param = 0;
                g_cmd.param2 = 0;
                g_cmd.yaw_target = 0;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready = 1;
            }
            else if (rx_cmd == CMD_RUNALL)
            {
                g_cmd.type   = CMD_RUNALL;
                if (g_cmd.cnt < 255) g_cmd.cnt++;
                g_cmd.ready  = 1;
            }
        }
        rx_state = RX_H1;
        break;

    default:
        rx_state = RX_H1;
        break;
    }

    if (rx_state == RX_H1) rx_frame_len = 0;   /*回同步/收完: 捕获清零(整帧已在T2入回传FIFO)*/
}

/* ---- 回传FIFO入队（ISR内调用, 只入队不发送）; 满则整帧丢弃并计数 ---- */
static void echo_push_frame(const uint8_t *p, uint16_t n)
{
    uint16_t free = (uint16_t)((echo_tail - echo_head - 1u + ECHO_FIFO_SZ) % ECHO_FIFO_SZ);
    uint16_t k;
    if (n > free) { echo_drop++; return; }
    for (k = 0; k < n; k++)
    {
        echo_buf[echo_head] = p[k];
        echo_head = (uint16_t)((echo_head + 1u) % ECHO_FIFO_SZ);
    }
}

static uint16_t route_cache_crc(uint8_t index)
{
    uint16_t crc = 0xFFFFu;
    uint8_t i, j;
    if (debug_segment_count[index] > ROUTE_DEBUG_SEG_MAX) return 0;
    for (i = 0; i < debug_segment_count[index]; i++)
    {
        DebugRouteSegment *s = &debug_segments[index][i];
        if (s->count < 2u || s->count > ROUTE_MAX_PT) return 0;
        crc = route_crc_byte(crc, s->action);
        crc = route_crc_byte(crc, s->cmd);
        crc = route_crc_byte(crc, s->count);
        for (j = 0; j < s->count; j++)
        {
            crc = route_crc_byte(crc, (uint8_t)s->x[j]);
            crc = route_crc_byte(crc, (uint8_t)(s->x[j] >> 8));
            crc = route_crc_byte(crc, (uint8_t)s->y[j]);
            crc = route_crc_byte(crc, (uint8_t)(s->y[j] >> 8));
        }
    }
    return crc;
}

/* 状态：0保存成功，1运行中，2会话不符，3序号不符，4内容非法，5缓存核验失败。 */
static void route_upload_poll(void)
{
    uint8_t *p = upload_mail;
    uint8_t op, batch, seq, index, status = 0, j;
    uint32_t session;
    uint16_t n, digest, crc;
    uint8_t ack[20];
    if (!upload_pending) return;
    n = upload_mail_length;
    op = p[0]; batch = p[1]; seq = p[6];
    session = (uint32_t)p[2] | ((uint32_t)p[3] << 8) | ((uint32_t)p[4] << 16) | ((uint32_t)p[5] << 24);
    if (batch < 1u || batch > 2u || !session) { upload_pending = 0; return; }
    index = batch - 1u;
    if (debug_route_busy[index]) status = 1;
    else if (op == 0u && seq == 0u &&
             (n == 10u || (n == 11u && p[10] <= 3u && (batch == 2u || p[10] == 0u))) &&
             p[7] && p[7] <= ROUTE_DEBUG_SEG_MAX)
    {
        uint16_t expected = (uint16_t)p[8] | ((uint16_t)p[9] << 8);
        if (upload[index].session == session)
        {
            if (upload[index].total != p[7] || upload[index].expected_crc != expected ||
                upload[index].custom != (n == 11u) ||
                (n == 11u && upload[index].heading != p[10])) status = 4;
        }
        else
        {
            upload[index].session = session;
            default_route_void = 1; /*上位机开始上传新路线，内置默认路线作废*/
            upload[index].total = p[7];
            upload[index].expected_crc = expected;
            upload[index].verified = 0;
            upload[index].custom = (uint8_t)(n == 11u);
            upload[index].heading = n == 11u ? p[10] : 0u;
            debug_segment_count[index] = debug_upload_error[index] = 0;
            debug_read_segment[index] = 0; debug_read_point[index] = 1;
            route_upload_action[index] = route_upload_segment[index] = route_upload_active[index] = 0;
            if (pending_action_batch == batch) pending_action_valid = 0;
        }
    }
    else if (upload[index].session != session) status = 2;
    else if (op == 1u && n >= 18u)
    {
        uint8_t count = p[9];
        uint8_t ring_job = (uint8_t)(p[8] == ROUTE_CMD_RING_PICK || p[8] == ROUTE_CMD_RING_PLACE);
        if (!seq || seq > upload[index].total || count < 2u || count > ROUTE_MAX_PT ||
            n != 10u + 4u * count || p[7] < 1u || p[7] > 4u ||
            (p[8] != CMD_ROUTE && p[8] != CMD_ROUTE45 && !ring_job) ||
            (ring_job && (!upload[index].custom || count != 2u || p[7] == CMD_ACT_BACK))) status = 4;
        else if (seq > debug_segment_count[index] + 1u) status = 3;
        else
        {
            DebugRouteSegment *s = &debug_segments[index][seq - 1u];
            uint8_t duplicate = (uint8_t)(seq <= debug_segment_count[index]);
            uint16_t first_x = (uint16_t)p[10] | ((uint16_t)p[11] << 8);
            uint16_t first_y = (uint16_t)p[12] | ((uint16_t)p[13] << 8);
            if (duplicate && (s->action != p[7] || s->cmd != p[8] || s->count != count)) status = 4;
            if (ring_job && (p[10] != p[14] || p[11] != p[15] || p[12] != p[16] || p[13] != p[17])) status = 4;
            if (seq == 1u && ((batch == 2u && !upload[index].custom &&
                !route_storage_at(first_x, first_y)) ||
                (batch == 1u && (first_x != 2200u || (first_y != 2200u && first_y != 200u))))) status = 4;
            if (seq > 1u)
            {
                DebugRouteSegment *previous = &debug_segments[index][seq - 2u];
                if (!previous->count || previous->count > ROUTE_MAX_PT ||
                    first_x != previous->x[previous->count - 1u] ||
                    first_y != previous->y[previous->count - 1u]) status = 4;
            }
            for (j = 0; j < count && !status; j++)
            {
                uint16_t offset = 10u + 4u * j;
                uint16_t x = (uint16_t)p[offset] | ((uint16_t)p[offset + 1u] << 8);
                uint16_t y = (uint16_t)p[offset + 2u] | ((uint16_t)p[offset + 3u] << 8);
                if (x > 2400u || y > 2400u || (duplicate && (s->x[j] != x || s->y[j] != y))) status = 4;
            }
            if (!status && !duplicate)
            {
                s->action = p[7]; s->cmd = p[8]; s->count = count;
                for (j = 0; j < count; j++)
                {
                    uint16_t offset = 10u + 4u * j;
                    s->x[j] = (uint16_t)p[offset] | ((uint16_t)p[offset + 1u] << 8);
                    s->y[j] = (uint16_t)p[offset + 2u] | ((uint16_t)p[offset + 3u] << 8);
                }
                debug_segment_count[index] = seq;
                upload[index].verified = 0;
            }
        }
    }
    else if (op == 2u && n == 7u && seq == upload[index].total + 1u)
    {
        if (debug_segment_count[index] != upload[index].total || route_cache_crc(index) != upload[index].expected_crc)
            status = 5;
        else
        {
            route_upload_action[index] = route_upload_segment[index] = 1;
            upload[index].verified = 1; /* 最后发布，只有完整缓存才有启动资格。 */
        }
    }
    else status = 4;
    digest = route_cache_crc(index); /* ACK回读已保存内存的前缀校验，不回显输入冒充保存。 */
    ack[0] = 0xAAu; ack[1] = 0x55u; ack[2] = ROUTE_UPLOAD_ACK; ack[3] = 11; ack[4] = 0;
    for (j = 0; j < 7; j++) ack[5u + j] = p[j];
    ack[12] = status; ack[13] = debug_segment_count[index]; ack[14] = (uint8_t)digest; ack[15] = (uint8_t)(digest >> 8);
    crc = 0xFFFFu;
    for (j = 2; j < 16; j++) crc = route_crc_byte(crc, ack[j]);
    ack[16] = (uint8_t)crc; ack[17] = (uint8_t)(crc >> 8); ack[18] = 13; ack[19] = 10;
    /* ACK在任务中按帧互斥发送；不向ISR单生产者回传FIFO插入第二个生产者。 */
    if (!s_uart7_tx_mutex || xSemaphoreTake(s_uart7_tx_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return;
    for (j = 0; j < sizeof(ack); j++) UART7_SendByte(ack[j]);
    xSemaphoreGive(s_uart7_tx_mutex);
    upload_pending = 0;
}

/* ---- 内置默认路线(2026-12-05) ----
   上电后未收到上位机路线时，PI7一键启动按内置默认路线连续跑两批(数据见route_default_data.h，
   与上位机默认场景逐段一致)。装载后的缓存状态等同旧协议上传完成；随后上位机的20上传或
   旧01/03/04帧照常覆盖。作废条件见default_route_void。 */
/* 把内置表解析进第index批缓存；字节流按route_cache_crc自检，数据表被改坏时拒绝装载。 */
static uint8_t route_default_install(uint8_t index)
{
    const uint8_t *p = index ? route_default_b2 : route_default_b1;
    const uint8_t *end = p + (index ? sizeof(route_default_b2) : sizeof(route_default_b1));
    uint16_t crc = 0xFFFFu;
    uint8_t seq = 0;

    while (p < end)
    {
        DebugRouteSegment *s;
        uint8_t action = *p++, cmd = *p++, count = *p++, j;
        if (count < 2u || count > ROUTE_MAX_PT || seq >= ROUTE_DEBUG_SEG_MAX ||
            p + 4u * count > end) return 0;
        s = &debug_segments[index][seq];
        s->action = action;
        s->cmd = cmd;
        s->count = count;
        crc = route_crc_byte(crc, action);
        crc = route_crc_byte(crc, cmd);
        crc = route_crc_byte(crc, count);
        for (j = 0; j < count; j++)
        {
            uint16_t x = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
            uint16_t y = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
            p += 4;
            s->x[j] = x;
            s->y[j] = y;
            crc = route_crc_byte(crc, (uint8_t)x);
            crc = route_crc_byte(crc, (uint8_t)(x >> 8));
            crc = route_crc_byte(crc, (uint8_t)y);
            crc = route_crc_byte(crc, (uint8_t)(y >> 8));
        }
        seq++;
    }
    if (crc != (index ? ROUTE_DEFAULT_DIGEST_B2 : ROUTE_DEFAULT_DIGEST_B1)) return 0;
    debug_segment_count[index] = seq;
    debug_upload_error[index] = 0;
    route_upload_action[index] = 1;
    route_upload_segment[index] = 1;
    route_upload_active[index] = 0;
    /* 会话号清零：按旧协议路线对待，take不做会话核验，旧01/03/04帧仍可覆盖。 */
    upload[index].session = 0;
    upload[index].verified = 0;
    upload[index].custom = 0;
    upload[index].heading = 0;
    return 1;
}

/* 仅PI7一键启动(MotorTask)在take之前调用。默认路线未作废且两批都空闲时装入两批缓存，
   返回1=已装入；返回0=保持缓存原样，由route_debug_take按上位机路线判定。 */
uint8_t route_default_fallback(void)
{
    uint8_t ok;
    taskENTER_CRITICAL();
    ok = (uint8_t)(!default_route_void && !upload_pending && !role_request &&
                   !debug_route_busy[0] && !debug_route_busy[1] &&
                   route_default_install(0) && route_default_install(1));
    taskEXIT_CRITICAL();
    return ok;
}

/* ---- 帧中途超时复位 + 回传FIFO排空（任务上下文周期调用, LCD_Task 10ms） ----
   route_rx_poll   : 帧中途 >200ms 无新字节 -> 丢弃半帧回空闲(防字节丢失卡死状态机)
   route_echo_flush: 把回传FIFO里校验通过的整帧逐字节经 UART7 原样发回网页(逐帧原样回传) */
void route_rx_poll(void)
{
    uint16_t request;
    uint32_t irq_mask = __get_PRIMASK();
    /* UART7上传期优先级0，BASEPRI临界区屏蔽不了；仅几条指令原子取信箱。 */
    __disable_irq();
    request = light_request;
    light_request = 0;
    __set_PRIMASK(irq_mask);
    if (request & 0x100u)
    {
        ZbeeCmd ack = {0};
        ack.type = CMD_LIGHT_PWM;
        ack.param = (uint8_t)request;
        Light_SetPercent((uint8_t)request);
        cmd_tx_ack(&ack); /* 实际应用后ACK，ISR不发送、不控制PWM。 */
    }
    if (role_request != 0u)
    {
        ZbeeCmd ack = {0};
        uint32_t pack = role_request;
        uint8_t m1 = (uint8_t)pack, m2 = (uint8_t)(pack >> 8);
        uint8_t m3 = (uint8_t)(pack >> 16), m4 = (uint8_t)(pack >> 24);
        role_request = 0;
        taskENTER_CRITICAL();
        if ((debug_route_busy[0] || debug_route_busy[1]) &&
            (stationRoleTable[1] != m1 || stationRoleTable[2] != m2 ||
             stationRoleTable[3] != m3 || stationRoleTable[4] != m4))
        {
            taskEXIT_CRITICAL();
            return;
        }
        if (stationRoleTable[1] != m1 || stationRoleTable[2] != m2 ||
            stationRoleTable[3] != m3 || stationRoleTable[4] != m4)
        {
            /* 已上传路线的作业航向按旧布局生成，变更后必须重传。 */
            default_route_void = 1; /*内置默认路线按默认布局规划，布局改变后作废*/
            route_upload_action[0] = route_upload_action[1] = 0;
            route_upload_segment[0] = route_upload_segment[1] = 0;
            /* 使还在上传的旧布局会话一并失效。 */
            upload[0].verified = upload[1].verified = 0;
            upload[0].session = upload[1].session = 0;
            debug_segment_count[0] = debug_segment_count[1] = 0;
        }
        stationRoleTable[1] = m1;
        stationRoleTable[2] = m2;
        stationRoleTable[3] = m3;
        stationRoleTable[4] = m4;
        taskEXIT_CRITICAL();
        ack.type = CMD_STATION_ROLE;
        ack.param = pack;
        cmd_tx_ack(&ack); /* 映射已应用后原样ACK（任务上下文，与0x1F同模式）。 */
    }
    route_upload_poll(); /* 存储/校验/ACK均在任务处理，UART7 ISR不等待。 */
    if (rx_state != RX_H1)
    {
        if ((xTaskGetTickCount() - rx_last_tick) > pdMS_TO_TICKS(200))
            rx_state = RX_H1;                    /*帧中途超时: 丢弃半帧重新同步*/
    }
}

uint8_t route_act_get(void)
{
    if (g_act_new)
    {
        g_act_new = 0;
        return g_act_code;
    }
    return 0;
}

void route_echo_flush(void)
{
    if (s_uart7_tx_mutex == 0) return;
    if (xSemaphoreTake(s_uart7_tx_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return;  /*回传/应答帧在发*/

    while (echo_tail != echo_head)
    {
        UART7_SendByte(echo_buf[echo_tail]);
        echo_tail = (uint16_t)((echo_tail + 1u) % ECHO_FIFO_SZ);
    }
    xSemaphoreGive(s_uart7_tx_mutex);
}

uint8_t   route_ready(uint8_t batch)         { return g_route[batch - 1].ready; }
void      route_clear_ready(uint8_t batch)   { g_route[batch - 1].ready = 0; }
RouteFrame* route_get(uint8_t batch)         { return &g_route[batch - 1]; }

uint8_t route_upload_processing(void) { return (uint8_t)(upload_pending || role_request); }

uint8_t route_debug_custom(uint8_t batch) { return upload[batch - 1u].custom; }
uint16_t route_debug_start_heading(uint8_t batch)
{
    static const uint16_t storage_yaw[4] = {90, 0, 270, 180};
    if (batch == 2u && !upload[1].custom) return storage_yaw[storage_position() - 1u];
    return 90u * upload[batch - 1u].heading;
}

uint8_t route_debug_take(uint8_t batch)
{
    uint8_t i, ready = 1;
    if (batch < 1 || batch > 3) return 0;
    taskENTER_CRITICAL();
    if (upload_pending || role_request)
    {
        taskEXIT_CRITICAL();
        return 0;
    }
    for (i = 0; i < 2; i++)
        if ((batch & (1u << i)) &&
            !(route_upload_action[i] && route_upload_segment[i] &&
              debug_segment_count[i] && !debug_upload_error[i] && !debug_route_busy[i]))
            ready = 0;
    for (i = 0; i < 2; i++)
        if ((batch & (1u << i)) && upload[i].session &&
            (!upload[i].verified || debug_segment_count[i] != upload[i].total ||
             route_cache_crc(i) != upload[i].expected_crc)) ready = 0;
    /* 连跑时第二批起点必须与第一批终点衔接。常规旧协议保留固定暂存位。 */
    if (ready && (batch & 2u))
    {
        DebugRouteSegment *first = &debug_segments[1][0];
        if (!upload[1].custom && !route_storage_at(first->x[0], first->y[0])) ready = 0;
        if (batch == 3u && upload[0].custom != upload[1].custom) ready = 0;
        if (ready && batch == 3)
        {
            DebugRouteSegment *last = &debug_segments[0][debug_segment_count[0] - 1];
            if (last->x[last->count - 1] != first->x[0] ||
                last->y[last->count - 1] != first->y[0]) ready = 0;
        }
    }
    if (ready)
    {
        for (i = 0; i < 2; i++)
            if (batch & (1u << i))
            {
                route_upload_action[i] = 0;
                route_upload_segment[i] = 0;
                route_upload_active[i] = 0;
                debug_route_busy[i] = 1;
                debug_read_segment[i] = 0;
                debug_read_point[i] = 1;
            }
    }
    taskEXIT_CRITICAL();
    return ready;
}

uint8_t route_debug_finished(uint8_t batch)
{
    uint8_t finished;
    if (batch < 1 || batch > 2) return 0;
    taskENTER_CRITICAL();
    finished = (uint8_t)(debug_route_busy[batch - 1] &&
                        debug_read_segment[batch - 1] >= debug_segment_count[batch - 1]);
    taskEXIT_CRITICAL();
    return finished;
}

static uint8_t route_debug_read(uint8_t batch, RouteDebugLeg *leg, uint8_t consume)
{
    uint8_t index, segment, point, ready = 0;
    if (batch < 1 || batch > 2 || !leg) return 0;
    index = batch - 1;
    taskENTER_CRITICAL();
    segment = debug_read_segment[index];
    point = debug_read_point[index];
    if (debug_route_busy[index] && segment < debug_segment_count[index])
    {
        DebugRouteSegment *s = &debug_segments[index][segment];
        /*段首必须接在上一段末尾，避免缺帧时跳到后面的已知路段。*/
        if (point > 1 || segment == 0 ||
            (s->x[0] == debug_segments[index][segment - 1].x[debug_segments[index][segment - 1].count - 1] &&
             s->y[0] == debug_segments[index][segment - 1].y[debug_segments[index][segment - 1].count - 1]))
        {
            leg->action = (point == 1) ? s->action :
                          (s->action == CMD_ACT_BACK ? CMD_ACT_BACK : CMD_ACT_FWD);
            leg->station = route_segment_station(s);
            leg->from_x = s->x[point - 1];
            leg->from_y = s->y[point - 1];
            leg->to_x = s->x[point];
            leg->to_y = s->y[point];
            if (++point >= s->count)
            {
                segment++;
                point = 1;
            }
            if (consume)
            {
                debug_read_segment[index] = segment;
                debug_read_point[index] = point;
            }
            ready = 1;
        }
    }
    taskEXIT_CRITICAL();
    return ready;
}

uint8_t route_debug_peek(uint8_t batch, RouteDebugLeg *leg)
{
    return route_debug_read(batch, leg, 0);
}

uint8_t route_debug_next(uint8_t batch, RouteDebugLeg *leg)
{
    return route_debug_read(batch, leg, 1);
}

void route_debug_release(uint8_t batch)
{
    if (batch < 1 || batch > 2) return;
    taskENTER_CRITICAL();
    debug_route_busy[batch - 1] = 0;
    taskEXIT_CRITICAL();
}

void route_debug_status(uint8_t batch, RouteDebugStatus *out)
{
    uint8_t index, segment, point;
    RouteDebugStatus status = {0};
    status.state = ROUTE_READ_INDEX;
    if (!out) return;
    if (batch < 1 || batch > 2) { *out = status; return; }
    index = batch - 1;
    taskENTER_CRITICAL();
    status.segment = segment = debug_read_segment[index];
    status.count = debug_segment_count[index];
    status.point = point = debug_read_point[index];
    status.busy = debug_route_busy[index];
    status.error = debug_upload_error[index];
    if (status.count <= ROUTE_DEBUG_SEG_MAX && segment <= status.count)
    {
        if (segment > 0)
        {
            DebugRouteSegment *previous = &debug_segments[index][segment - 1u];
            if (previous->count && previous->count <= ROUTE_MAX_PT)
            {
                status.previous_x = previous->x[previous->count - 1u];
                status.previous_y = previous->y[previous->count - 1u];
            }
        }
        if (!status.busy) status.state = ROUTE_READ_UNLOCKED;
        else if (segment == status.count) status.state = ROUTE_READ_END;
        else
        {
            DebugRouteSegment *next = &debug_segments[index][segment];
            if (next->count >= 2u && next->count <= ROUTE_MAX_PT && point && point < next->count)
            {
                status.has_leg = 1;
                status.leg.action = point == 1u ? next->action :
                    (next->action == CMD_ACT_BACK ? CMD_ACT_BACK : CMD_ACT_FWD);
                status.leg.station = route_segment_station(next);
                status.leg.from_x = next->x[point - 1u];
                status.leg.from_y = next->y[point - 1u];
                status.leg.to_x = next->x[point];
                status.leg.to_y = next->y[point];
                status.state = (point > 1u || !segment ||
                    (next->x[0] == status.previous_x && next->y[0] == status.previous_y)) ?
                    ROUTE_READ_OK : ROUTE_READ_GAP;
            }
        }
    }
    taskEXIT_CRITICAL();
    *out = status;
}

/* ================= 坐标回传：按命令字 02 帧经 UART7(ZigBee) 发回网页 =================
   帧结构与下发帧同构（AA 55 | 02 | BATCH | N | 坐标小端 | SUM | 0D 0A），
   网页端按 02 帧解析并显示在右上"STM32回传"板。任务上下文调用（阻塞发送约 4ms/帧）。 */
void route_tx_uplink(uint8_t batch)
{
    const RouteFrame* f = &g_route[batch - 1];
    uint8_t sum;
    uint8_t i;
    uint16_t x, y;

    if (batch < 1 || batch > 2) return;
    if (f->count == 0 || f->count > ROUTE_MAX_PT) return;
    if (s_uart7_tx_mutex == 0) return;
    if (xSemaphoreTake(s_uart7_tx_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return;  /*对方长帧在发, 放弃本次回传*/

    sum = (uint8_t)(CMD_UPLINK + batch + f->count);

    UART7_SendByte(FRAME_HEAD1);
    UART7_SendByte(FRAME_HEAD2);
    UART7_SendByte(CMD_UPLINK);
    UART7_SendByte(batch);
    UART7_SendByte(f->count);

    for (i = 0; i < f->count; i++)
    {
        x = f->x[i];
        y = f->y[i];
        UART7_SendByte((uint8_t)(x & 0xFF));
        UART7_SendByte((uint8_t)((x >> 8) & 0xFF));
        UART7_SendByte((uint8_t)(y & 0xFF));
        UART7_SendByte((uint8_t)((y >> 8) & 0xFF));
        sum += (uint8_t)(x & 0xFF);
        sum += (uint8_t)((x >> 8) & 0xFF);
        sum += (uint8_t)(y & 0xFF);
        sum += (uint8_t)((y >> 8) & 0xFF);
    }

    UART7_SendByte(sum);
    UART7_SendByte(FRAME_TAIL1);
    UART7_SendByte(FRAME_TAIL2);
    xSemaphoreGive(s_uart7_tx_mutex);
}

/* ================= 命令槽取用与应答（03/05/06 通用） =================
   get：MotorTask 取走新命令（先清 ready 再取值，ISR 新帧会重新置 ready）。
   last：LCD 只读最后一条（无清零）。
   ack：MotorTask 收到命令后按原命令字+载荷回显应答帧（03->04 / 05->05 / 06->06），
        串口助手看到应答帧即确认"链路+解析+执行"全通。任务上下文调用。 */
uint8_t cmd_get(ZbeeCmd *c)
{
    taskENTER_CRITICAL();          /*检查+清除+读出原子化: 防ISR中途写入新命令撕裂*/
    if (!g_cmd.ready)
    {
        taskEXIT_CRITICAL();
        return 0;
    }
    g_cmd.ready = 0;
    c->type  = g_cmd.type;
    c->dir   = g_cmd.dir;
    c->sub   = g_cmd.sub;
    c->flags = g_cmd.flags;
    c->param = g_cmd.param;
    c->param2 = g_cmd.param2;
    c->yaw_target = g_cmd.yaw_target;
    taskEXIT_CRITICAL();
    return 1;
}

void cmd_last(ZbeeCmd *c, uint8_t *cnt)
{
    taskENTER_CRITICAL();
    c->type  = g_cmd.type;
    c->dir   = g_cmd.dir;
    c->sub   = g_cmd.sub;
    c->flags = g_cmd.flags;
    c->param = g_cmd.param;
    c->param2 = g_cmd.param2;
    c->yaw_target = g_cmd.yaw_target;
    *cnt     = g_cmd.cnt;
    taskEXIT_CRITICAL();
}

uint8_t straight_tune_get(StraightTuneRequest *request)
{
    /* ISR不会覆盖尚未读取的信箱，完整复制后再释放。 */
    if (!straight_tune_pending) return 0;
    __DMB();
    *request = straight_tune_mail;
    __DMB();
    straight_tune_pending = 0;
    return 1;
}

static void route_tx_frame(uint8_t cmd, const uint8_t *payload, uint8_t length)
{
    uint8_t sum = cmd;
    uint8_t i;

    if (s_uart7_tx_mutex == 0) return;
    if (xSemaphoreTake(s_uart7_tx_mutex, pdMS_TO_TICKS(50)) != pdTRUE) return;

    UART7_SendByte(FRAME_HEAD1);
    UART7_SendByte(FRAME_HEAD2);
    UART7_SendByte(cmd);
    for (i = 0; i < length; i++)
    {
        UART7_SendByte(payload[i]);
        sum += payload[i];
    }
    UART7_SendByte(sum);
    UART7_SendByte(FRAME_TAIL1);
    UART7_SendByte(FRAME_TAIL2);
    xSemaphoreGive(s_uart7_tx_mutex);
}

void straight_tune_ack(uint8_t tag, uint8_t status, const float *values)
{
    uint8_t payload[STRAIGHT_TUNE_WRITE_LEN];
    uint8_t length = 2u;
    payload[0] = status;
    payload[1] = tag;
    if (status == STRAIGHT_TUNE_OK)
    {
        memcpy(&payload[2], values, 4u * STRAIGHT_TUNE_COUNT);
        length = sizeof payload;
    }
    route_tx_frame(CMD_STRAIGHT_TUNE_ACK, payload, length);
}

void cmd_tx_ack(const ZbeeCmd *c)
{
    uint8_t pl[9];
    uint8_t plen = 0;
    uint32_t p = c->param;

    switch (c->type)
    {
    case CMD_PULSE:
    case CMD_PULSE_ACK:
    case CMD_POS_GO:
        pl[0] = (c->type == CMD_PULSE) ? c->dir : c->sub;   /*03=方向; 05=子命令*/
        pl[1] = (uint8_t)(p & 0xFF);
        pl[2] = (uint8_t)((p >> 8) & 0xFF);
        pl[3] = (uint8_t)((p >> 16) & 0xFF);
        pl[4] = (uint8_t)((p >> 24) & 0xFF);
        plen = 5;
        break;
    case CMD_POS_ADV:
        pl[0] = c->sub;
        pl[1] = c->flags;
        pl[2] = (uint8_t)(p & 0xFF);
        pl[3] = (uint8_t)((p >> 8) & 0xFF);
        pl[4] = (uint8_t)((p >> 16) & 0xFF);
        pl[5] = (uint8_t)((p >> 24) & 0xFF);
        pl[6] = (uint8_t)(c->yaw_target & 0xFF);
        pl[7] = (uint8_t)(((uint16_t)c->yaw_target >> 8) & 0xFF);
        plen = 8;
        break;
    case CMD_CHAIN:
        pl[0] = c->dir;                                     /*1=右前45° 4=左前45°*/
        pl[1] = (uint8_t)(p & 0xFF);
        pl[2] = (uint8_t)((p >> 8) & 0xFF);
        pl[3] = (uint8_t)((p >> 16) & 0xFF);
        pl[4] = (uint8_t)((p >> 24) & 0xFF);
        pl[5] = (uint8_t)(c->param2 & 0xFF);
        pl[6] = (uint8_t)((c->param2 >> 8) & 0xFF);
        pl[7] = (uint8_t)((c->param2 >> 16) & 0xFF);
        pl[8] = (uint8_t)((c->param2 >> 24) & 0xFF);
        plen = 9;
        break;
    case CMD_POS_ABORT:
    case CMD_RUNALL:
    case CMD_STACK_ALIGN:
        plen = 0;                    /*06中止/12连跑/1C码垛对位帧无载荷*/
        break;
    case CMD_RING_ALIGN:
        pl[0] = c->sub;
        pl[1] = c->dir;
        plen = 2;
        break;
    case CMD_ARM_POS:
        pl[0] = (uint8_t)(p & 0xFF);
        pl[1] = (uint8_t)((p >> 8) & 0xFF);
        plen = 2;
        break;
    case CMD_LIFT_POS:
        pl[0] = (uint8_t)(p & 0xFF);
        pl[1] = (uint8_t)((p >> 8) & 0xFF);
        pl[2] = (uint8_t)((p >> 16) & 0xFF);
        pl[3] = (uint8_t)((p >> 24) & 0xFF);
        plen = 4;
        break;
    case CMD_SERVO_ANGLE:
        pl[0] = (uint8_t)(p & 0xFF);
        pl[1] = (uint8_t)((p >> 8) & 0xFF);
        pl[2] = (uint8_t)(c->param2 & 0xFF);
        pl[3] = (uint8_t)((c->param2 >> 8) & 0xFF);
        plen = 4;
        break;
    case CMD_BELT_POS:
        pl[0] = (uint8_t)(p & 0xFF);
        pl[1] = (uint8_t)((p >> 8) & 0xFF);
        pl[2] = (uint8_t)((p >> 16) & 0xFF);
        pl[3] = (uint8_t)((p >> 24) & 0xFF);
        plen = 4;
        break;
    case CMD_RDK_CENTER:
        if (c->flags & 1)
        {
            pl[0] = c->dir;
            pl[1] = c->sub;
            plen = 2;
        }
        break;
    case CMD_LIGHT_PWM:
    case CMD_DEBUG_RUN:
        pl[0] = (uint8_t)(p & 0xFF); /*13=启动调试路线, 载荷为批次*/
        plen = 1;
        break;
    case CMD_STATION_ROLE:
        pl[0] = (uint8_t)(p & 0xFF);          /*25=身份映射回读, 载荷m1..m4*/
        pl[1] = (uint8_t)((p >> 8) & 0xFF);
        pl[2] = (uint8_t)((p >> 16) & 0xFF);
        pl[3] = (uint8_t)((p >> 24) & 0xFF);
        plen = 4;
        break;
    case CMD_GRAB_SEQ:
    case CMD_PLACE_SEQ:
    case CMD_RAW_RUN:
    case CMD_STATION_RUN:
        pl[0] = (uint8_t)(p & 0xFF); /*1A块序选择 / 1C站点选择*/
        plen = 1;
        break;
    case CMD_TASK_INJECT:
        pl[0] = (uint8_t)(p >> 24);
        pl[1] = (uint8_t)(p >> 16);
        pl[2] = (uint8_t)(p >> 8);
        pl[3] = (uint8_t)p;
        pl[4] = (uint8_t)(c->param2 >> 8);
        pl[5] = (uint8_t)c->param2;
        plen = 6;
        break;
    default:
        return;
    }

    route_tx_frame(c->type, pl, plen);
}
