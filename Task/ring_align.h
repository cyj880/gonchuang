#ifndef RING_ALIGN_H
#define RING_ALIGN_H

#include "rdk_center.h"

typedef struct
{
    int vx, vy, w; /* 单位 0.1 RPM */
} RingAlignMotion;

void RingAlign_Start(uint32_t now_ms);
void RingAlign_SetNativeCrawl(uint8_t enabled);
void RingAlign_StartMode(uint8_t mode, int8_t sign, uint32_t now_ms);
void RingAlign_Stop(void); /* preserves RAM-only yaw direction */
void RingAlign_ResetTimeout(uint32_t now_ms); /* 仅首帧通信等待期间刷新超时起点。 */
void RingAlign_ResetYawSign(void); /* 使用 OP3/FF 实测有效方向：正Yaw负旋转，清除0x15覆盖 */
void RingAlign_Update(const RDK_RingResult *result, uint32_t now_ms, RingAlignMotion *out);
uint8_t RingAlign_Command(uint8_t op, int8_t value, const RDK_RingResult *result, uint32_t now_ms);
uint8_t RingAlign_Done(void);
uint8_t RingAlign_CoarseReached(void); /* 模式0粗对位到位(XY<=10px且yaw<=2°), 等主控下放丝杆 */
void RingAlign_EnterFine(void);        /* 主控下放丝杆完成后调用: 进入精对位 */
const char *RingAlign_State(void);
uint8_t RingAlign_TestYaw(int16_t *before, int16_t *after); /* after valid only when returning 1 */

#endif
