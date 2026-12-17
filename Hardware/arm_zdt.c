#include "arm_zdt.h"
#include "Emm_V5.h"
#include "FreeRTOS.h"
#include "task.h"

#define ARM_FLAG_ENABLED  0x01u
#define ARM_FLAG_REACHED  0x02u
#define ARM_FLAG_STALL    0x0Cu
#define ARM_POLL_MS       50u
#define ARM_LINK_MS       350u

/* ISR分开发布状态与FD应答；读取不需要从中断调用RTOS API。 */
static volatile uint8_t flags, status_pending, accepted;
enum { ARM_MOTION_NONE, ARM_MOTION_AUTO, ARM_MOTION_MANUAL };
static volatile uint8_t motion;
static uint8_t arrived, online, saw_moving, poll_started;
static uint16_t target, manual_target;
static uint8_t manual_tx;
static volatile uint16_t manual_fd_reply = ARM_ZDT_NO_REPLY;
static volatile uint8_t position_pending; /* 0x36位置回读应答已到 */
static volatile int32_t position_value;
static TickType_t last_poll, last_status, move_start;

void Arm_ZDT_OnCanRx(const volatile CanRxMsg *frame)
{
    if (frame->IDE != CAN_Id_Extended || frame->RTR != CAN_RTR_Data ||
        frame->ExtId != ((uint32_t)ARM_ZDT_ADDR << 8))
        return;

    /* 位置回读应答[36][符号][位置4字节][6B]：与3A状态帧分开捕获，供故障快照使用。 */
    if (frame->DLC == 7u && frame->Data[0] == 0x36u && frame->Data[6] == 0x6Bu)
    {
        uint32_t raw = ((uint32_t)frame->Data[2] << 24) | ((uint32_t)frame->Data[3] << 16) |
                       ((uint32_t)frame->Data[4] << 8) | (uint32_t)frame->Data[5];
        position_value = frame->Data[1] == 1u ? -(int32_t)(raw & 0x7FFFFFFFu) : (int32_t)raw;
        position_pending = 1u;
        return;
    }
    if (frame->DLC != 3u || frame->Data[2] != 0x6Bu)
        return;

    if (frame->Data[0] == 0x3Au)
    {
        flags = frame->Data[1];
        status_pending = 1u;
    }
    else if (frame->Data[0] == 0xFDu)
    {
        if (motion == ARM_MOTION_MANUAL) manual_fd_reply = frame->Data[1];
        if (frame->Data[1] == 0x02u || frame->Data[1] == 0x9Fu) accepted = 1u;
    }
}

void Arm_ZDT_Poll(void)
{
    TickType_t now = xTaskGetTickCount();
    uint32_t mask = __get_PRIMASK();
    uint8_t fresh;
    uint8_t status;

    __disable_irq();
    fresh = status_pending;
    status = flags;
    status_pending = 0u;
    __set_PRIMASK(mask);
    if (fresh)
    {
        last_status = now;
        online = 1u;
        if (motion == ARM_MOTION_AUTO && now - move_start >= pdMS_TO_TICKS(ARM_POLL_MS))
        {
            if (!(status & ARM_FLAG_REACHED)) saw_moving = 1u;
            /* 用新状态确认FD对应的电机已经到位，不能将旧到位标志直接用于新动作。 */
            arrived = (uint8_t)((accepted || saw_moving) && (status & ARM_FLAG_REACHED));
        }
    }
    if (!poll_started || now - last_poll >= pdMS_TO_TICKS(ARM_POLL_MS))
    {
        poll_started = 1u;
        last_poll = now;
        Emm_V5_Read_Sys_Params(ARM_ZDT_ADDR, S_FLAG);
    }
}

/* 链路/驱动健康，仅供屏幕诊断，不参与流程：在线、状态帧未过期、无堵转标志。 */
uint8_t Arm_ZDT_LinkOk(void)
{
    TickType_t now = xTaskGetTickCount();
    return (uint8_t)(online && now - last_status < pdMS_TO_TICKS(ARM_LINK_MS) &&
        !(flags & ARM_FLAG_STALL));
}

uint8_t Arm_ZDT_Ready(void)
{
    /* 2026-12-05 用户要求与丝杆/同步带一致：5秒未到位、堵转标志、掉线、指令被拒都不再让
       流程停车报警。等待统一由Arm_ZDT_AtTarget满ARM_ZDT_WAIT_LIMIT_MS放行；
       流程各处的Ready检查保留，本函数恒为"可下发"。 */
    return 1u;
}

static uint8_t arm_send_target_ex(uint16_t pul, uint16_t speed_rpm, uint8_t acc)
{
    if ((!online || xTaskGetTickCount() - last_status >= pdMS_TO_TICKS(ARM_LINK_MS) ||
         !(flags & ARM_FLAG_ENABLED)) &&
        !Emm_V5_En_Control(ARM_ZDT_ADDR, true, false))
        return 0u;
    return Emm_V5_Pos_Control(ARM_ZDT_ADDR, ARM_ZDT_DIR, speed_rpm,
                              acc, pul, true, false);
}

static uint8_t arm_send_target(uint16_t pul)
{
    return arm_send_target_ex(pul, ARM_ZDT_SPEED_RPM, ARM_ZDT_ACC);
}

uint8_t Arm_ZDT_MoveManual(uint16_t pul)
{
    uint8_t sent;

    if (pul > ARM_ZDT_MAX_PUL) return 0u;
    manual_fd_reply = ARM_ZDT_NO_REPLY;
    motion = ARM_MOTION_MANUAL; /* 06可停止；调试不依赖状态回包。 */
    manual_target = target = pul;
    sent = arm_send_target(pul);
    manual_tx = sent ? ARM_ZDT_TX_SENT : ARM_ZDT_TX_FAILED;
    return sent;
}

uint8_t Arm_ZDT_SetTarget(uint16_t pul)
{
    uint32_t mask;

    if (pul > ARM_ZDT_MAX_PUL || !Arm_ZDT_Ready()) return 0u;
    if (motion == ARM_MOTION_AUTO && target == pul) return 1u;

    mask = __get_PRIMASK();
    __disable_irq();
    accepted = status_pending = 0u;
    __set_PRIMASK(mask);
    arrived = saw_moving = 0u;
    move_start = xTaskGetTickCount();
    motion = ARM_MOTION_AUTO; /* 多帧发送失败也让调用方可以向本轴下发停止。 */
    target = pul;
    return arm_send_target(pul);
}

/* 指定转速/加速度档下发(仅取回步骤用)：其余逻辑与 Arm_ZDT_SetTarget 一致。 */
uint8_t Arm_ZDT_SetTargetSpeed(uint16_t pul, uint16_t speed_rpm, uint8_t acc)
{
    uint32_t mask;

    if (pul > ARM_ZDT_MAX_PUL || !Arm_ZDT_Ready()) return 0u;
    if (motion == ARM_MOTION_AUTO && target == pul) return 1u;

    mask = __get_PRIMASK();
    __disable_irq();
    accepted = status_pending = 0u;
    __set_PRIMASK(mask);
    arrived = saw_moving = 0u;
    move_start = xTaskGetTickCount();
    motion = ARM_MOTION_AUTO;
    target = pul;
    return arm_send_target_ex(pul, speed_rpm, acc);
}

uint8_t Arm_ZDT_AtTargetWithin(uint16_t limit_ms)
{
    /* 已确认到位，或自本次下发起已满limit_ms放行(2026-12-06, 供个别步骤用比全局更短的上限)。
       放行只结束等待，不停止电机，仍继续走向目标。 */
    return (uint8_t)(motion == ARM_MOTION_AUTO &&
        (arrived || xTaskGetTickCount() - move_start >= pdMS_TO_TICKS(limit_ms)));
}

uint8_t Arm_ZDT_AtTarget(void)
{
    /* 到位，或自本次下发起满ARM_ZDT_WAIT_LIMIT_MS放行(2026-12-05，与丝杆/同步带一致)。 */
    return Arm_ZDT_AtTargetWithin(ARM_ZDT_WAIT_LIMIT_MS);
}

uint8_t Arm_ZDT_Late(void)
{
    return (uint8_t)(motion == ARM_MOTION_AUTO && !arrived &&
        xTaskGetTickCount() - move_start >= pdMS_TO_TICKS(ARM_ZDT_WAIT_LIMIT_MS));
}

void Arm_ZDT_Stop(void)
{
    if (motion != ARM_MOTION_NONE) Emm_V5_Stop_Now(ARM_ZDT_ADDR, false);
    motion = ARM_MOTION_NONE;
    arrived = 0u;
}

uint16_t Arm_ZDT_Target(void) { return target; }
uint8_t Arm_ZDT_Status(void) { return flags; }

void Arm_ZDT_GetManualDiag(uint16_t requested, Arm_ZDT_ManualDiag *diag)
{
    TickType_t now = xTaskGetTickCount();

    diag->status = (online && now - last_status < pdMS_TO_TICKS(ARM_LINK_MS)) ?
        flags : ARM_ZDT_NO_REPLY;
    diag->tx = requested == manual_target ? manual_tx : ARM_ZDT_TX_NONE;
    diag->position = diag->tx != ARM_ZDT_TX_NONE ? manual_fd_reply : ARM_ZDT_NO_REPLY;
}

uint8_t Arm_ZDT_QueryPos(int32_t *pos)
{
    TickType_t start;

    position_pending = 0u;
    Emm_V5_Read_Sys_Params(ARM_ZDT_ADDR, S_CPOS);
    start = xTaskGetTickCount();
    while (!position_pending)
    {
        /* 运行期只让出CPU等应答，不使用Delay_ms。 */
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(40u)) return 0u;
        vTaskDelay(pdMS_TO_TICKS(2u));
    }
    *pos = position_value;
    return 1u;
}

volatile LiftHomeDiag_t g_arm_home_diag;

/* 回零期间地址7的应答由Lift_ZDT_OnCanRx按Zdt_HomeProfile临时切换的地址捕获；
   本文件的Arm_ZDT_OnCanRx只会把其中的3A状态帧存为最新状态，不参与等待。 */
LiftHomeResult_t Arm_ZDT_HomeBeforeScheduler(void)
{
    ZdtHomeProfile_t profile;

    profile.addr = ARM_ZDT_ADDR;
    profile.dir = ARM_HOME_DIR;
    profile.speed_rpm = ARM_HOME_SPEED_RPM;
    profile.timeout_ms = ARM_HOME_TIMEOUT_MS;
    profile.stall_speed_rpm = ARM_STALL_SPEED_RPM;
    profile.stall_current_ma = ARM_STALL_CURRENT_MA;
    profile.stall_time_ms = ARM_STALL_TIME_MS;
    profile.zero_tolerance = ARM_ZERO_TOLERANCE;
    return Zdt_HomeProfile(&profile, &g_arm_home_diag);
}
