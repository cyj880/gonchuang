#include "uart8.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* UART8 TX (PE1) 转发任务码和搬运计数给显示屏。扫码通过USART3接收。 */

TaskLinkCode g_link;
TaskLinkStat g_link_stat;

/* ---------------- 任务码解析 ---------------- */
static uint8_t  rx_dig[TASK_LINK_DIGITS];
static uint8_t  rx_last[TASK_LINK_DIGITS];  /* 上一次已发布的码，用来判重 */
static uint8_t  rx_have_last;

/* ==================================================================
   一、串口本身
   ================================================================== */

void UART8_Init(uint32_t baud)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    /*开启时钟*/
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART8, ENABLE);        //UART8挂APB1
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_PinAFConfig(GPIOE, GPIO_PinSource1, GPIO_AF_UART8);     //PE1 = UART8_TX（接显示屏 RX）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;                 //TX空闲为高
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /*USART：仅发送，115200-8-N-1*/
    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx;
    USART_Init(UART8, &USART_InitStructure);

    USART_Cmd(UART8, ENABLE);
}

/* 阻塞发送一个字节（带超时保护，避免异常时死等） */
void UART8_SendByte(uint8_t byte)
{
    uint32_t timeout = 100000;

    USART_SendData(UART8, byte);
    while (USART_GetFlagStatus(UART8, USART_FLAG_TXE) == RESET)
    {
        if (--timeout == 0) break;
    }
}

/* 阻塞发送字符串 */
void UART8_SendString(const char *str)
{
    while (*str)
    {
        UART8_SendByte((uint8_t)*str++);
    }
}

/* ==================================================================
   二、任务码解析
   ================================================================== */

/* 一帧 12 位数字发布为任务码 */
static void Code_Publish(void)
{
    uint8_t i, same = 1;

    for (i = 0; i < TASK_LINK_DIGITS; i++)
    {
        g_link.digit[i] = rx_dig[i];
        if (!rx_have_last || rx_last[i] != rx_dig[i]) same = 0;
        rx_last[i] = rx_dig[i];
    }
    rx_have_last = 1;

    /* 组1/组3 -> 颜色；组2/组4 -> 环号 */
    for (i = 0; i < 3; i++)
    {
        g_link.color[0][i] = (uint8_t)(g_link.digit[i] - '0');
        g_link.ring[0][i]  = (uint8_t)(g_link.digit[3 + i] - '0');
        g_link.color[1][i] = (uint8_t)(g_link.digit[6 + i] - '0');
        g_link.ring[1][i]  = (uint8_t)(g_link.digit[9 + i] - '0');
    }

    g_link.bad = 0;
    for (i = 0; i < TASK_LINK_DIGITS; i++)
    {
        if (g_link.digit[i] < '1' || g_link.digit[i] > '6') g_link.bad = 1;
    }

    g_link.valid = 1;
    g_link.seq++;
    if (!same) g_link.changed = 1;              /* 只有内容变了才算"新码" */
}

/* RDK、开机预置值与网页0x1B共用，合法的12位ASCII数字才发布。 */
uint8_t UART8_InjectTask(const uint8_t *digits)
{
    uint8_t i;

    for (i = 0; i < TASK_LINK_DIGITS; i++)
        if (digits[i] < '1' || digits[i] > '6') return 0;
    for (i = 0; i < TASK_LINK_DIGITS; i++) rx_dig[i] = digits[i];
    Code_Publish();
    return 1;
}

/* 初始化任务码与统计。 */
void UART8_LinkInit(void)
{
    uint8_t i;

    rx_have_last = 0;

    g_link.valid   = 0;
    g_link.bad     = 0;
    g_link.changed = 0;
    g_link.seq     = 0;
    for (i = 0; i < TASK_LINK_DIGITS; i++)
    {
        g_link.digit[i] = '0';
        rx_last[i] = 0;
    }
    for (i = 0; i < 3; i++)
    {
        g_link.color[0][i] = 0; g_link.ring[0][i] = 0;
        g_link.color[1][i] = 0; g_link.ring[1][i] = 0;
    }

    g_link_stat.grab  = 0;
    g_link_stat.place = 0;
    g_link_stat.load  = 0;
}

/* ==================================================================
   三、任务码查询
   ================================================================== */
uint8_t  UART8_Valid(void)        { return g_link.valid; }
uint8_t  UART8_NewCode(void)      { return g_link.changed; }
void     UART8_ClearChanged(void) { g_link.changed = 0; }
uint16_t UART8_Seq(void)          { return g_link.seq; }

void UART8_GetCode(char *out)
{
    uint8_t i, k = 0;

    for (i = 0; i < TASK_LINK_DIGITS; i++)
    {
        out[k++] = (char)g_link.digit[i];
        if (i == 2 || i == 5 || i == 8) out[k++] = '+';
    }
    out[k] = '\0';
}

void UART8_GetGroup(uint8_t g, char *out)
{
    uint8_t i;

    if (g >= TASK_LINK_GROUPS)
    {
        out[0] = '\0';
        return;
    }
    for (i = 0; i < TASK_LINK_GLEN; i++) out[i] = (char)g_link.digit[g * TASK_LINK_GLEN + i];
    out[TASK_LINK_GLEN] = '\0';
}

uint8_t UART8_Color(uint8_t batch, uint8_t idx)
{
    if (batch < 1 || batch > 2 || idx > 2) return 0;
    return g_link.color[batch - 1][idx];
}

uint8_t UART8_Ring(uint8_t batch, uint8_t idx)
{
    if (batch < 1 || batch > 2 || idx > 2) return 0;
    return g_link.ring[batch - 1][idx];
}

/* 第一批：粗加工区和暂存区用同一个环号 */
uint8_t UART8_StoreRing(uint8_t idx)
{
    if (idx > 2) return 0;
    return g_link.ring[0][idx];
}

/* 第二批暂存：先保留全部同色底座，再按物料顺序分配剩余环(小环号优先)。
   不同色也继续放置；先全批匹配，避免前面的不同色物料抢占后面的同色环。
   调用方在任务码快照临界区内查询；不修改原始扫码环号。非法计划返回-1。 */
int8_t UART8_StackRing(uint8_t idx)
{
    uint8_t i, j, colors[2] = {0, 0}, rings = 0, used = 0;
    uint8_t target[3] = {0, 0, 0};

    if (idx > 2) return -1;
    for (i = 0; i < 3; ++i)
    {
        uint8_t ring = g_link.ring[0][i];
        if (ring < 1u || ring > 3u || (rings & (1u << ring))) return -1;
        rings |= (uint8_t)(1u << ring);
        for (j = 0; j < 2; ++j)
        {
            uint8_t color = g_link.color[j][i];
            if (color < 1u || color > 6u || (colors[j] & (1u << color))) return -1;
            colors[j] |= (uint8_t)(1u << color);
        }
    }
    for (i = 0; i < 3; ++i)
        for (j = 0; j < 3; ++j)
            if (g_link.color[1][i] == g_link.color[0][j])
            {
                target[i] = g_link.ring[0][j];
                used |= (uint8_t)(1u << target[i]);
                break;
            }
    for (i = 0; i < 3; ++i)
        if (!target[i])
            for (j = 1; j <= 3; ++j)
                if (!(used & (1u << j)))
                {
                    target[i] = j;
                    used |= (uint8_t)(1u << j);
                    break;
                }
    return (int8_t)target[idx];
}

const char* UART8_ColorName(uint8_t color)
{
    switch (color)
    {
    case 1: return "RED";       /* 红 */
    case 2: return "YEL";       /* 黄 */
    case 3: return "BLU";       /* 蓝 */
    case 4: return "GRN";       /* 绿 */
    case 5: return "BLK";       /* 黑 */
    case 6: return "LBL";       /* 浅蓝 Light Blue */
    default: return "--";
    }
}

/* 车上三工位转盘槽位名: 第pick次(0基)夹取的块放在pick号槽。
   槽位放置点(270°舵机角): A=0°, B=120°, C=240°; 放置完成后转 to 120/240/0°。 */
const char* UART8_SlotName(uint8_t pick)
{
    switch (pick)
    {
    case 0: return "A";
    case 1: return "B";
    case 2: return "C";
    default: return "-";
    }
}

/* 环号反查: 返回本批放在该环的块序号(=车上槽位), 0xFF=本批没有块放该环。 */
uint8_t UART8_PickOfRing(uint8_t batch, uint8_t ring)
{
    uint8_t k;

    if (batch < 1u || batch > 2u || ring < 1u || ring > 6u) return 0xFFu;
    for (k = 0; k < 3; k++)
    {
        if (g_link.ring[batch - 1][k] == ring) return k;
    }
    return 0xFFu;
}

/* ==================================================================
   四、转发给任务码显示屏
   ================================================================== */

/* 发一个 0~99 的十进制数（不依赖 printf，省 Flash） */
static void UART8_SendU8(uint8_t v)
{
    if (v >= 10) UART8_SendByte((uint8_t)('0' + v / 10));
    UART8_SendByte((uint8_t)('0' + v % 10));
}

static void uart8_send_code_line(const char *code)
{
    UART8_SendString(code);
    UART8_SendString("\r\n");
}

/* 显示上报任务创建失败时的直接发送。 */
void UART8_SendTaskCode(void)
{
    char buf[16];

    if (!g_link.valid) return;

    UART8_GetCode(buf);
    uart8_send_code_line(buf);
}

/* 立刻发一行状态给显示屏：S,抓取正确,放置正确,当前载物 */
void UART8_SendStat(void)
{
    UART8_SendByte('S');
    UART8_SendByte(',');
    UART8_SendU8(g_link_stat.grab);
    UART8_SendByte(',');
    UART8_SendU8(g_link_stat.place);
    UART8_SendByte(',');
    UART8_SendU8(g_link_stat.load);
    UART8_SendString("\r\n");
}

void UART8_SetGrab(uint8_t n)  { g_link_stat.grab  = (n > 12) ? 12 : n; }
void UART8_SetPlace(uint8_t n) { g_link_stat.place = (n > 12) ? 12 : n; }
void UART8_SetLoad(uint8_t n)  { g_link_stat.load  = (n > 3) ? 3 : n; }

void UART8_GrabOk(void)
{
    if (g_link_stat.grab < 12) g_link_stat.grab++;
}

void UART8_PlaceOk(void)
{
    if (g_link_stat.place < 12) g_link_stat.place++;
}

void UART8_LoadInc(void)
{
    if (g_link_stat.load < 3) g_link_stat.load++;
}

void UART8_LoadDec(void)
{
    if (g_link_stat.load > 0) g_link_stat.load--;
}

void UART8_StatClear(void)
{
    g_link_stat.grab  = 0;
    g_link_stat.place = 0;
    g_link_stat.load  = 0;
    UART8_SendStat();
}

/* ==================================================================
   六、显示上报：首次扫码成功后启动。后续扫码用通知唤醒，不等待状态轮询。
     - 任务码发布序号变化 -> 发一行任务码（下一轮同码也发）
     - 抓取/放置/载物 有变化 -> 发一行状态
   （本任务不碰 g_link.changed，上层逻辑照旧可以用
     UART8_NewCode()/UART8_ClearChanged() 判断新码）
   ================================================================== */
void UART8_ReportTask(void *pvParameters)
{
    char code[16];
    uint16_t last_seq = 0;
    uint8_t sent_code = 0;
    uint8_t last_g = 0xFF, last_p = 0xFF, last_l = 0xFF;

    (void)pvParameters;

    for (;;)
    {
        uint8_t send_code;
        taskENTER_CRITICAL();
        send_code = g_link.valid && (!sent_code || g_link.seq != last_seq);
        if (send_code)
        {
            last_seq = g_link.seq;
            UART8_GetCode(code);
        }
        taskEXIT_CRITICAL();
        if (send_code)
        {
            uart8_send_code_line(code);
            sent_code = 1;
        }

        /* 2) 搬运信息有变化 -> 转发状态行 */
        if (g_link_stat.grab  != last_g ||
            g_link_stat.place != last_p ||
            g_link_stat.load  != last_l)
        {
            UART8_SendStat();
            last_g = g_link_stat.grab;
            last_p = g_link_stat.place;
            last_l = g_link_stat.load;
        }

        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)); /* 状态变化最多等1秒。 */
    }
}
