#include "FreeRTOS.h"
#include "task.h"
#include "LCD.h"
#include "route_rx.h"
#include "uart8.h"
#include "odom_task.h"
#include "motor_task.h"
#include "imu.h"
#include "rdk_center.h"
#include "ring_align.h"
#include "arm_zdt.h"
#include "Encoder_RS485.h"
#include <stdio.h>

/*
 * LCD 显示任务（1.8寸 TFT-LCD，ST7735S，128x160）
 *
 * 开机进入ODOM里程计主页面。
 * 顺带协议维护：帧中途超时复位 + 回传FIFO排空（校验通过的帧逐帧原样发回网页）。
 *
 * 引脚（A板）：PB3=SCK  PA7=SDA  PB9=DC  PB0=RES  PA6=CS  PI2=BL
 */

#define LCD_ODOM_PERIOD_MS  100     /*ODOM主页面刷新周期：100ms*/

/* 地址7故障快照：驱动状态字、目标脉冲、实际停留脉冲(rdy: 0=掉线/堵转标志/超时未到位)。
   (2026-12-05)原先画在y=112，随即被同一行的pos:/From:盖住；改为整页最后画在y=110。 */
static void lcd_odom_arm_fault_line(void)
{
    MotorGrabFault_t fault;
    char position[8];

    Motor_GrabGetFault(&fault);
    if (!Motor_NoNext() || fault.reason != MOTOR_GRAB_FAULT_ARM) return;
    if (fault.rm_position == ARM_ZDT_POS_NONE) snprintf(position, sizeof(position), "-----");
    else snprintf(position, sizeof(position), "%ld", (long)fault.rm_position);
    LCD_SetColor(LCD_YELLOW);
    LCD_Printf(0, 110, LCD_6X8, "7:%02X T%-4u P%-5s R%u   ",
               (unsigned)fault.rm_status, (unsigned)fault.rm_target, position,
               (unsigned)fault.rm_ready);
}

/* ================= ODOM 主页面 ================= */

/* cmd 行：最近收到的定位/脉冲命令(命令字/参数/累计帧数)，收到新帧即变化 */
static void lcd_odom_cmd_line(void)
{
    ZbeeCmd c;
    uint8_t ccnt;

    cmd_last(&c, &ccnt);
    LCD_SetColor(LCD_YELLOW);
    if (Motor_RunFault() != MOTOR_RUN_FAULT_NONE)
    {
        static const char *const reason[] = {"", "ODOM", "NO PROGRESS", "TIMEOUT", "QR NO CODE"};
        uint8_t fault = Motor_RunFault();
        LCD_Printf(0, 64, LCD_6X8, "%s %-16s", Motor_OdomWaiting() ? "WAIT" : "STOP", reason[fault]);
    }
    else if (Motor_NoNext())
    {
        MotorGrabFault_t fault;
        static const char *const reason[] = {"", "LIFT", "BELT", "RM", "RDK", "ODOM", "NEXT", "HOLD", "TASK"};
        Motor_GrabGetFault(&fault);
        if (fault.reason > MOTOR_GRAB_FAULT_NONE && fault.reason < sizeof(reason) / sizeof(reason[0]))
            LCD_Printf(0, 64, LCD_6X8, "no next G%uS%u %-4s ",
                       (unsigned)fault.pick, (unsigned)fault.step, reason[fault.reason]);
        else
            LCD_Printf(0, 64, LCD_6X8, "no next %-13s", Motor_NoNextState());
    }
    else if (c.type == CMD_ARM_POS)
    {
        Arm_ZDT_ManualDiag diag;
        char status[3] = "--", position[3] = "--";

        Arm_ZDT_GetManualDiag((uint16_t)c.param, &diag);
        if (diag.status != ARM_ZDT_NO_REPLY) snprintf(status, sizeof(status), "%02X", (unsigned)diag.status);
        if (diag.position != ARM_ZDT_NO_REPLY) snprintf(position, sizeof(position), "%02X", (unsigned)diag.position);
        LCD_Printf(0, 64, LCD_6X8, "7 %4u S:%s F:%s TX%c ",
                   (unsigned)c.param, status, position,
                   diag.tx == ARM_ZDT_TX_SENT ? '+' : (diag.tx == ARM_ZDT_TX_FAILED ? '!' : '-'));
    }
    else if (*Motor_StartMessage())
        LCD_Printf(0, 64, LCD_6X8, "%-21s", Motor_StartMessage());
    else if (c.type == CMD_POS_GO || c.type == CMD_POS_ADV || c.type == CMD_CHAIN)
        LCD_Printf(0, 64, LCD_6X8, "c%02X %-9ld #%-2u", c.type, (long)(int32_t)c.param, ccnt);
    else
        LCD_Printf(0, 64, LCD_6X8, "c%02X %-9lu #%-2u", c.type, (unsigned long)c.param, ccnt);
}

/* RDK扫码状态与累计有效扫码次数。 */
static void lcd_odom_qr_line(void)
{
    if (RDK_Qr_HasTarget())
    {
        LCD_SetColor(LCD_CYAN);
        LCD_Printf(0, 98, LCD_6X8, "QR  got code f=%-5lu",
                   (unsigned long)RDK_Qr_Frames());
    }
    else
    {
        LCD_SetColor(LCD_LGRAY);
        LCD_Printf(0, 98, LCD_6X8, "QR  noQR     f=%-5lu",
                   (unsigned long)RDK_Qr_Frames());
    }
}

static void lcd_odom_center_line(void)
{
    RDK_CenterDiagnostics d;
    MotorGrabStatus_t grab;
    MotorRouteStatus route;
    if (Motor_RouteGetStatus(&route))
    {
        OdomData_t o;
        odometry_get(&o);
        LCD_SetColor(LCD_YELLOW);
        LCD_Printf(0, 76, LCD_6X8, "B%u S%02u/%02u P%u K%u    ", (unsigned)route.batch,
            (unsigned)route.segment, (unsigned)route.count, (unsigned)route.point, (unsigned)route.busy);
        LCD_Printf(0, 86, LCD_6X8, "Why:%-16s", route.reason);
        LCD_Printf(0, 98, LCD_6X8, "Prev:%4u,%4u       ", (unsigned)route.previous_x, (unsigned)route.previous_y);
        if (route.has_leg)
        {
            LCD_Printf(0, 110, LCD_6X8, "From:%4u,%4u       ", (unsigned)route.from_x, (unsigned)route.from_y);
            LCD_Printf(0, 122, LCD_6X8, "To:  %4u,%4u       ", (unsigned)route.to_x, (unsigned)route.to_y);
        }
        else
        {
            LCD_Printf(0, 110, LCD_6X8, "From:--,--           ");
            LCD_Printf(0, 122, LCD_6X8, "To:  --,--           ");
        }
        LCD_Printf(0, 134, LCD_6X8, "H%u G%u A%u T%u N%u     ", (unsigned)route.heading,
            (unsigned)route.goal, (unsigned)route.action, (unsigned)route.station, (unsigned)route.next_batch);
        LCD_Printf(0, 146, LCD_6X8, "E%u V%u IM%u U%u        ", (unsigned)o.online[ODOM_POS_AXIS],
            (unsigned)o.valid_streak, (unsigned)(IMU_ConfigStatus() == IMU_CONFIG_READY), (unsigned)route.upload_error);
        return;
    }
    if (Motor_RunFault() == MOTOR_RUN_FAULT_PROGRESS)
    {
        MotorRunFaultSnapshot_t f;
        char line[22];
        Motor_RunGetFaultSnapshot(&f);
        LCD_SetColor(LCD_YELLOW);
        snprintf(line, sizeof(line), "Target:%ld", (long)f.target);
        LCD_Printf(0, 76, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "AtStop:%ld", (long)f.current);
        LCD_Printf(0, 86, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "Error:%ld", (long)f.error);
        LCD_Printf(0, 98, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "Gain:%ld/1000", (long)f.progress);
        LCD_Printf(0, 110, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "Wait:%lums", (unsigned long)f.wait_ms);
        LCD_Printf(0, 122, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "Phase:%u PIDv:%d", (unsigned)f.phase, (int)f.command_rpm);
        LCD_Printf(0, 134, LCD_6X8, "%-21s", line);
        LCD_Printf(0, 146, LCD_6X8, "P2=line P5=scan      ");
        return;
    }
    if (Motor_NoNext() || Motor_RunFault() == MOTOR_RUN_FAULT_ODOM)
    {
        MotorGrabFault_t fault;
        Motor_GrabGetFault(&fault);
        if (fault.reason == MOTOR_GRAB_FAULT_ODOM || Motor_RunFault() == MOTOR_RUN_FAULT_ODOM)
        {
            EncRS485_Diagnostics enc;
            char line[22];
            EncRS485_GetDiagnostics(&enc);
            LCD_SetColor(LCD_YELLOW);
            LCD_Printf(0, 76, LCD_6X8, "ODOM UART recovery   ");
            snprintf(line, sizeof(line), "Req:%lu OK:%lu", (unsigned long)(enc.requests % 10000u),
                     (unsigned long)(enc.successes % 10000u));
            LCD_Printf(0, 86, LCD_6X8, "%-21s", line);
            snprintf(line, sizeof(line), "RX:%lu ORE:%lu", (unsigned long)(enc.rx_bytes % 10000u),
                     (unsigned long)(enc.overruns % 10000u));
            LCD_Printf(0, 98, LCD_6X8, "%-21s", line);
            snprintf(line, sizeof(line), "CRC:%lu UART:%lu", (unsigned long)(enc.crc_errors % 10000u),
                     (unsigned long)(enc.uart_errors % 10000u));
            LCD_Printf(0, 110, LCD_6X8, "%-21s", line);
            snprintf(line, sizeof(line), "Err:%u Len:%u", (unsigned)enc.last_error, (unsigned)enc.last_rx_len);
            LCD_Printf(0, 122, LCD_6X8, "%-21s", line);
            snprintf(line, sizeof(line), "HW:%02X D:%u IRQ:%lu", (unsigned)enc.hw_flags,
                     (unsigned)enc.direction_tx, (unsigned long)(enc.irq_calls % 10000u));
            LCD_Printf(0, 134, LCD_6X8, "%-21s", line);
            snprintf(line, sizeof(line), "TX:%lu REC:%lu", (unsigned long)(enc.tx_completed % 10000u),
                     (unsigned long)(enc.recoveries % 10000u));
            LCD_Printf(0, 146, LCD_6X8, "%-21s", line);
            return;
        }
    }
    Motor_GrabGetStatus(&grab);
    if (grab.active)
    {
        static const char *const waiting[] = {"NEXT", "LIFT", "BELT", "L+B", "RM", "L+RM", "B+RM", "L+B+RM"};
        char line[22];
        LCD_SetColor(grab.waiting ? LCD_YELLOW : LCD_GREEN);
        if (grab.stage == 3u)
            snprintf(line, sizeof(line), "R%u G%uS%u %s", (unsigned)grab.region, (unsigned)grab.pick, (unsigned)grab.step,
                     !grab.started ? "SEND" : (grab.servo ? "SERVO" : waiting[grab.waiting & 7u]));
        else if (grab.stage)
            snprintf(line, sizeof(line), "RAW %s WAIT %s", grab.stage == 1u ? "PRE" : "POST",
                     waiting[grab.waiting & 7u]);
        else
            snprintf(line, sizeof(line), "G%uS%u WAIT %s", (unsigned)grab.pick,
                     (unsigned)grab.step, !grab.started ? "SEND" :
                     (grab.servo ? "SERVO" : waiting[grab.waiting & 7u]));
        LCD_Printf(0, 64, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "7 T:%u status:%02X",
                 (unsigned)Arm_ZDT_Target(), (unsigned)Arm_ZDT_Status());
        LCD_Printf(0, 76, LCD_6X8, "%-21s", line);
        snprintf(line, sizeof(line), "link:%u at:%u late:%u",
                 (unsigned)Arm_ZDT_LinkOk(), (unsigned)Arm_ZDT_AtTarget(),
                 (unsigned)Arm_ZDT_Late()); /*late=1: 已超1秒放行且仍未到位*/
        LCD_Printf(0, 86, LCD_6X8, "%-21s", line);
        if (!(grab.axes & MOTOR_GRAB_WAIT_LIFT)) snprintf(line, sizeof(line), "L:--");
        else snprintf(line, sizeof(line), "L:9F:%c T:%ld",
                      grab.feedback & MOTOR_GRAB_WAIT_LIFT ? 'Y' : 'N', (long)grab.lift_target);
        LCD_Printf(0, 98, LCD_6X8, "%-21s", line);
        if (!(grab.axes & MOTOR_GRAB_WAIT_BELT)) snprintf(line, sizeof(line), "B:--");
        else snprintf(line, sizeof(line), "B:9F:%c T:%ld",
                      grab.feedback & MOTOR_GRAB_WAIT_BELT ? 'Y' : 'N', (long)grab.belt_target);
        LCD_Printf(0, 110, LCD_6X8, "%-21s", line);
        if (grab.stage == 3u)
        {
            snprintf(line, sizeof(line), "M%u L:%02X R:%02X C:%02X", (unsigned)Raw_Grab_Mode,
                     (unsigned)grab.left, (unsigned)grab.right, (unsigned)grab.center);
            LCD_Printf(0, 122, LCD_6X8, "%-21s", line);
            if (grab.next_region)
                snprintf(line, sizeof(line), "Now:%u Next:%u R%u", (unsigned)grab.color,
                         (unsigned)grab.next_color, (unsigned)grab.next_region);
            else
                snprintf(line, sizeof(line), "Now:%u Next:--", (unsigned)grab.color);
            LCD_Printf(0, 134, LCD_6X8, "%-21s", line);
        }
        else
        {
            LCD_Printf(0, 122, LCD_6X8, "%-21s", "");
            LCD_Printf(0, 134, LCD_6X8, "%-21s", "ARM7 0.8s, step8 1s");
        }
        snprintf(line, sizeof(line), "step time:%2lus", (unsigned long)(grab.elapsed_ms / 1000u));
        LCD_Printf(0, 146, LCD_6X8, "%-21s", line);
        return;
    }
    RDK_Center_GetDiagnostics(&d);
    if (grab.vision_tx)
    {
        LCD_SetColor(LCD_CYAN);
        LCD_Printf(0, 76, LCD_6X8, "RAW VISION TX4       "); /*仅表示本次STM32已下发模式4。*/
    }
    LCD_SetColor(RDK_CenterValid() ? LCD_GREEN : LCD_LGRAY);
    if (RDK_Ring_Active())
    {
        RDK_RingResult result;
        char line[22];
        uint8_t i;
        RDK_Ring_GetResult(&result);
        LCD_Printf(0, 76, LCD_6X8, "%-21s", RingAlign_State());
        {
            int16_t before, after;
            if (RingAlign_TestYaw(&before, &after))
            {
                LCD_Printf(0, 64, LCD_6X8, "Y:%+6d > %+6d    ", (int)before, (int)after);
            }
        }
        LCD_SetColor(result.fresh ? LCD_GREEN : LCD_YELLOW);
        if (!result.fresh)
            snprintf(line, sizeof(line), "RING %s", result.sequence ? "STALE" : "WAIT");
        else if (!result.count)
            snprintf(line, sizeof(line), "R:0 NONE Y:--");
        else if (!result.yaw_valid)
            snprintf(line, sizeof(line), "R:%u Y:--", (unsigned)result.count);
        else
        {
            int yaw = result.yaw_cdeg < 0 ? -(int)result.yaw_cdeg : result.yaw_cdeg;
            snprintf(line, sizeof(line), "R:%u Y:%c%d.%02d", (unsigned)result.count,
                     result.yaw_cdeg < 0 ? '-' : '+', yaw / 100, yaw % 100);
        }
        LCD_Printf(0, 86, LCD_6X8, "%-21s", line);
        for (i = 0; i < 3; i++)
        {
            if (i < result.count)
                snprintf(line, sizeof(line), "ID%u:%3u,%3u", (unsigned)result.points[i].id,
                         (unsigned)result.points[i].x, (unsigned)result.points[i].y);
            else
                snprintf(line, sizeof(line), "R%u:--,--", (unsigned)i + 1);
            LCD_Printf(0, 98 + 12 * i, LCD_6X8, "%-21s", line);
        }
    }
    else if (RDK_GrabActive())
    {
        uint8_t ack_seen, seen;
        RDK_GrabReport report;
        char line[22];
        seen = RDK_GrabPeek(&ack_seen, &report);
        LCD_SetColor(ack_seen ? LCD_GREEN : LCD_YELLOW);
        snprintf(line, sizeof(line), "M%u Want:%u ACK:%c", (unsigned)Raw_Grab_Mode,
                 (unsigned)grab.color, ack_seen ? 'Y' : 'N');
        LCD_Printf(0, 76, LCD_6X8, "%-21s", line);
        if (seen)
            snprintf(line, sizeof(line), "L:%02X R:%02X C:%02X", (unsigned)report.left,
                     (unsigned)report.right, (unsigned)report.center);
        else
            snprintf(line, sizeof(line), "L:-- R:-- C:--");
        LCD_Printf(0, 86, LCD_6X8, "%-21s", line);
        LCD_Printf(0, 110, LCD_6X8, "%-21s", "");
        LCD_Printf(0, 122, LCD_6X8, "%-21s", "");
        {
            uint8_t tap[8], i;
            char hex[20];
            RDK_Center_LastBytes(tap);
            for (i = 0; i < 7u; i++)
                snprintf(&hex[i * 2], sizeof(hex) - i * 2, "%02X", tap[i]);
            LCD_Printf(0, 98, LCD_6X8, "RAW %-15s", hex);
        }
    }
    else if (RDK_Stack_Active())
    {
        /* 码垛对位页: 状态机阶段 + 0x14帧内容, 便于判断卡在哪一步 */
        RDK_StackResult st;
        char line[22];
        RDK_Stack_GetResult(&st);
        LCD_Printf(0, 76, LCD_6X8, "%-21s", RingAlign_State());
        LCD_SetColor(st.fresh ? LCD_GREEN : LCD_YELLOW);
        if (!st.fresh)
            snprintf(line, sizeof(line), "STK %s", st.sequence ? "STALE" : "WAIT");
        else if (!st.flags)
            snprintf(line, sizeof(line), "STK FLAGS=0 SEEK"); /*RDK没看到工位*/
        else
        {
            int yaw = st.yaw_cdeg < 0 ? -st.yaw_cdeg : st.yaw_cdeg;
            snprintf(line, sizeof(line), "S:%3u,%3u Y:%c%d.%02d",
                     (unsigned)st.x, (unsigned)st.y,
                     st.yaw_cdeg < 0 ? '-' : '+', yaw / 100, yaw % 100);
        }
        LCD_Printf(0, 86, LCD_6X8, "%-21s", line);
        {
            uint8_t tap[8], i;
            char hex[20];
            RDK_Center_LastBytes(tap);
            for (i = 0; i < 7u; i++)
                snprintf(&hex[i * 2], sizeof(hex) - i * 2, "%02X", tap[i]);
            LCD_Printf(0, 98, LCD_6X8, "RAW %-15s", hex);
        }
    }
    else if (RDK_CenterValid())
        LCD_Printf(0, 122, LCD_6X8, "RDK C:%4d,%4d      ", (int)RDK_CenterX(), (int)RDK_CenterY());
    else
        LCD_Printf(0, 122, LCD_6X8, "RDK C:--,--          ");
    LCD_SetColor(LCD_LGRAY);
    LCD_Printf(0, 134, LCD_6X8, "B:%05lu F:%05lu      ",
               (unsigned long)(d.rx_bytes % 100000u),
               (unsigned long)(d.valid_frames % 100000u));
    LCD_Printf(0, 146, LCD_6X8, "G:%u E:%04lu O:%04lu  ",
               (unsigned)d.enabled, (unsigned long)(d.errors % 10000u),
               (unsigned long)(d.overruns % 10000u));
}

static void lcd_odom_yaw_line(void)
{
    IMU_ConfigStatus_t status = IMU_ConfigStatus();
    uint8_t source = IMU_Source();
    const char *name = source == IMU_SOURCE_HWT101 ? "HWT" :
                       source == IMU_SOURCE_LUNQU ? "LQ " : "IMU";
    const char *state = status == IMU_CONFIG_READY ?
        "READY" :
        status == IMU_CONFIG_FAILED ? "ERR" :
        "WAIT";
    LCD_Printf(0, 76, LCD_6X8, "yaw %-3d %s:%-5s    ", (int)IMU_GetYawAbs360(), name, state);
}

static void lcd_draw_odom(void)
{
    OdomData_t o;

    odometry_get(&o);

    LCD_SetColor(LCD_CYAN);
    LCD_Printf(0, 0, LCD_6X8, "== ODOM (RS485) ==");

    /*主显: 站号1里程和速度，不显示不存在的第二测量轮*/
    LCD_SetColor(LCD_WHITE);
    LCD_Printf(0, 14, LCD_6X8, "d1:%-9d mm", (int)o.dist_mm[0]);
    LCD_SetColor(LCD_GREEN);
    LCD_Printf(0, 26, LCD_6X8, "v1:%-9d mm/s", (int)o.speed_mm_s[0]);

    LCD_SetColor(LCD_WHITE);
    LCD_Printf(0, 42, LCD_6X8, "p1:%-10d", (int)o.enc_pos[0]);
    LCD_SetColor(LCD_CYAN);
    LCD_Printf(0, 52, LCD_6X8, "E1:%-3s", o.online[0] ? "ON" : "OFF");

    lcd_odom_cmd_line();

    LCD_SetColor(LCD_WHITE);
    lcd_odom_yaw_line(); /* 覆盖退出抓取页后的整行，同时显示所选陀螺仪及就绪状态。 */

    if (!RDK_Ring_Active())
    {
        LCD_Printf(0, 86, LCD_6X8, "                     ");
        lcd_odom_qr_line();
        LCD_SetColor(LCD_WHITE);
        LCD_Printf(0, 110, LCD_6X8, "pos:%-17ld", (long)Motor_RoutePos(o.enc_pos[ODOM_POS_AXIS]));
    }
    lcd_odom_center_line();
    lcd_odom_arm_fault_line(); /* 覆盖同一行的pos:, 放在最后画才不会被盖住。 */
}

/* 100ms 数值行刷新：等宽字体，格式左对齐补空格，覆盖上一次的旧数字 */
static void lcd_update_odom(void)
{
    OdomData_t o;

    odometry_get(&o);

    LCD_SetColor(LCD_WHITE);
    LCD_Printf(0, 14, LCD_6X8, "d1:%-9d mm", (int)o.dist_mm[0]);
    LCD_SetColor(LCD_GREEN);
    LCD_Printf(0, 26, LCD_6X8, "v1:%-9d mm/s", (int)o.speed_mm_s[0]);
    LCD_SetColor(LCD_WHITE);
    LCD_Printf(0, 42, LCD_6X8, "p1:%-10d", (int)o.enc_pos[0]);
    LCD_SetColor(LCD_CYAN);
    LCD_Printf(0, 52, LCD_6X8, "E1:%-3s", o.online[0] ? "ON" : "OFF");
    lcd_odom_cmd_line();
    lcd_odom_yaw_line();
    if (!RDK_Ring_Active())
    {
        LCD_Printf(0, 86, LCD_6X8, "                     ");
        lcd_odom_qr_line();
        LCD_SetColor(LCD_WHITE);
        LCD_Printf(0, 110, LCD_6X8, "pos:%-17ld", (long)Motor_RoutePos(o.enc_pos[ODOM_POS_AXIS]));
    }
    lcd_odom_center_line();
    lcd_odom_arm_fault_line();
}

/* ================= 任务主体 ================= */

void LCD_Task(void *pvParameters)
{
    uint8_t    odom_frame = 0;                     /*骨架是否已画(防100ms清屏闪烁)*/
    TickType_t odom_next;

    (void)pvParameters;

    LCD_SetBackgroundColor(LCD_BLACK);
    LCD_SetColor(LCD_WHITE);

    LCD_Clear();
    odom_next = xTaskGetTickCount() + pdMS_TO_TICKS(LCD_ODOM_PERIOD_MS);

    for ( ;; )
    {
        /*—— 协议维护：帧中途超时复位 + 回传FIFO排空(校验通过的帧逐帧原样发回网页) ——*/
        route_rx_poll();
        route_echo_flush();

        /*—— 清路线帧就绪标志(路线页已取消, 数据仍由上位机回传确认) ——*/
        if (route_ready(1)) route_clear_ready(1);
        if (route_ready(2)) route_clear_ready(2);

        /* ODOM骨架画一次，之后每100ms刷新数值。 */
        if ((int32_t)(xTaskGetTickCount() - odom_next) >= 0)
        {
            odom_next += pdMS_TO_TICKS(LCD_ODOM_PERIOD_MS);
            if (!odom_frame)
            {
                LCD_ClearArea(0, 0, LCD_W, LCD_H);
                lcd_draw_odom();
                odom_frame = 1;
            }
            else
            {
                lcd_update_odom();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));              /*10ms：兼顾 UART8 回传响应速度*/
    }
}
