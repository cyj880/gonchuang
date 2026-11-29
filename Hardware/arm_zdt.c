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
static volatile uint8_t flags, status_pending, accepted, rejected;
enum { ARM_MOTION_NONE, ARM_MOTION_AUTO, ARM_MOTION_MANUAL };
static volatile uint8_t motion;
static uint8_t arrived, online, saw_moving, poll_started;
static uint16_t target, manual_target;
static uint8_t manual_tx;
static volatile uint16_t manual_fd_reply = ARM_ZDT_NO_REPLY;
static TickType_t last_poll, last_status, move_start;

void Arm_ZDT_OnCanRx(const volatile CanRxMsg *frame)
{
    if (frame->IDE != CAN_Id_Extended || frame->RTR != CAN_RTR_Data ||
        frame->ExtId != ((uint32_t)ARM_ZDT_ADDR << 8) ||
        frame->DLC != 3u || frame->Data[2] != 0x6Bu)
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
        else if (frame->Data[1] == 0xE2u || frame->Data[1] == 0xEEu) rejected = 1u;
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

uint8_t Arm_ZDT_Ready(void)
{
    TickType_t now = xTaskGetTickCount();
    return (uint8_t)(online && now - last_status < pdMS_TO_TICKS(ARM_LINK_MS) &&
        !(flags & ARM_FLAG_STALL) && (motion != ARM_MOTION_AUTO || (!rejected &&
        ((flags & ARM_FLAG_ENABLED) || now - move_start < pdMS_TO_TICKS(2u * ARM_POLL_MS)) &&
        (arrived || now - move_start < pdMS_TO_TICKS(ARM_ZDT_TIMEOUT_MS)))));
}

static uint8_t arm_send_target(uint16_t pul)
{
    if ((!online || xTaskGetTickCount() - last_status >= pdMS_TO_TICKS(ARM_LINK_MS) ||
         !(flags & ARM_FLAG_ENABLED)) &&
        !Emm_V5_En_Control(ARM_ZDT_ADDR, true, false))
        return 0u;
    return Emm_V5_Pos_Control(ARM_ZDT_ADDR, ARM_ZDT_DIR, ARM_ZDT_SPEED_RPM,
                              ARM_ZDT_ACC, pul, true, false);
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
    accepted = rejected = status_pending = 0u;
    __set_PRIMASK(mask);
    arrived = saw_moving = 0u;
    move_start = xTaskGetTickCount();
    motion = ARM_MOTION_AUTO; /* 多帧发送失败也让调用方可以向本轴下发停止。 */
    target = pul;
    return arm_send_target(pul);
}

uint8_t Arm_ZDT_AtTarget(void)
{
    return (uint8_t)(motion == ARM_MOTION_AUTO && arrived && (flags & ARM_FLAG_ENABLED) && Arm_ZDT_Ready());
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
