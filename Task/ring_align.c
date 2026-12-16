#include "ring_align.h"
#include <math.h>
#include <string.h>

#define RING_TIMEOUT_MS 60000u
#define RING_TEST_MS 500u
#define RING_TOL_PX 1.0f      /* 圆环对位 XY 容差：±1 px(2026-12-15 18:26, 原1.5) */
#define RING_TARGET_X_PX 320
#define RING_MID_TARGET_X_PX 320 /* 中间环(points[1])期望X：完整站点X判定单独用它，实车有固定偏差时只改这里 */
#define RING_TARGET_Y_PX 240  /* modes 0/4 center average Y; mode 3 is yaw only */
#define RING_TOL_YAW_CDEG 40  /* 圆环对位 Yaw 容差：±0.4°(2026-12-15, 原50=±0.5°) */
#define RING_SETTLE_FRAMES 15u /* 对位/码垛完成确认：连续15个新有效结果才进夹放(2026-12-08, 原8/5) */
#define RING_HOLD_PX 4        /* XY 超过4 px才清零进度 */
#define RING_HOLD_YAW_CDEG 70 /* Yaw 超过0.7°才清零进度 */
/* 2026-12-15: 对位控制律改为西理工开源视觉对位同款(USER_Code/chassis_control.c visual_pos_adj):
   纯P(v=Kp*err) + 误差非零时保证最小速度 + 最大速度限幅；容差内仍持续推向中心(目标不置0，
   误差恰为0才停)；完成判据由"15个新帧"改为"连续停留在容差内 1.0s"(开源 delay_visual>200×5ms)。
   无积分/微分；输出仍经 ramp_output 的加减速限幅。 */
#define RING_P_KP_XY        0.5f   /* XY P增益：RPM/px (2026-12-15 1.2→0.5: 末端降速，原开源值1.2) */
#define RING_P_XY_MIN_RPM   0.05f  /* 误差非零最小速度(2026-12-15 0.5→0.1→0.05: 末端降速) */
#define RING_P_XY_MAX_RPM   24.0f  /* XY 速度上限(沿用原远段上限) */
#define RING_P_XY_NEAR_PX     4.0f   /* 末端区：|误差|<=4px 时封顶(2026-12-15, 原2) */
#define RING_P_XY_NEAR_MAX_RPM 0.3f  /* 末端最大速度(2026-12-16 02:15 稍稍加快: 0.2→0.3RPM) */
#define RING_P_KP_YAW       0.02f  /* Yaw P增益：RPM/0.01° (2026-12-15 0.038→0.02: 末端降速) */
#define RING_P_YAW_MIN_RPM  0.05f  /* 2026-12-15 0.5→0.05 */
#define RING_P_YAW_MAX_RPM  8.0f   /* 沿用原 yaw 上限 */
#define RING_P_YAW_NEAR_CDEG    150.0f /* 末端区：|yaw|<=1.5° 封顶(2026-12-15, 原1°) */
#define RING_P_YAW_NEAR_MAX_RPM 0.2f   /* 末端最大旋转(2026-12-16 02:15 稍稍加快: 0.15→0.2RPM) */
#define RING_FINE_XY_CORR_MIN_RPM  0.3f  /* 仅圆环精对位：单轴超差后的最小修正速度 */
#define RING_FINE_YAW_CORR_MIN_RPM 0.2f  /* 仅圆环精对位：Yaw超差后的最小修正速度 */
#define RING_SETTLE_MS      1000u  /* 模式0 连续在容差内的时间(开源 delay_visual 200×5ms) */
#define RING_COARSE_XY_PX     5.0f  /* 2026-12-15 18:26 粗对位门限: |ex|,|ey|<=5px(原10) */
#define RING_COARSE_YAW_CDEG  200   /* 粗对位门限: |yaw|<=2.0° */
#define RING5_SETTLE_MS     500u   /* 模式5 码垛连续在容差内时间(开源目标3: 每拍+2×5ms≈0.5s) */
/* 第二轮暂存(码垛 mode5)保留独立容差和迟滞。 */
#define RING5_TOL_PX        10   /* 2026-12-16 03:36: 8→10px */
#define RING5_TOL_YAW_CDEG  100  /* 2026-12-16 03:36: 80→100(±1.0°) */
#define RING5_HOLD_PX       (2 * RING5_TOL_PX)
#define RING5_HOLD_YAW_CDEG (2 * RING5_TOL_YAW_CDEG)
#define RING_MAX_RING_Y_PX 20 /* 单环上行限制：任一环的Y偏离240超过20px本帧不计数(2026-12-08放宽一倍, 原10)，防左右环一高一低被平均抵消
                                 (x方向三环本来分散在320两侧，不能用同一目标判定) */
#define RING_FINE_XY_PX 12.0f       /* 完整站点对位：最后12像素逐步降速 */
#define RING_FINE_XY_MAX_RPM 10.0f  /* 12像素时10RPM */
#define RING_FINE_XY_REF_PX 6.0f
#define RING_FINE_XY_REF_RPM 2.0f   /* 6像素时2RPM */
#define RING_FINE_XY_NEAR_PX 5.0f
#define RING_FINE_XY_NEAR_RPM 1.0f  /* 容差外至5像素用1RPM */
#define RING_XY_MID_PX 30.0f
#define RING_XY_MID_RPM 13.0f      /* 30像素时13RPM */
#define RING_XY_FAR_GAIN 0.2f      /* 30像素外每增加1像素加0.2RPM */
#define RING_XY_FAR_MAX_RPM 24.0f
#define RING_XY_PID_KP 0.32f       /* RPM / px */
#define RING_XY_PID_KI 0.0f        /* RPM / (px·s)：实车先调PD */
#define RING_XY_PID_KD 0.045f      /* RPM / (px/s) */
#define RING_XY_PID_I_MAX_RPM 1.0f
#define RING_XY_PID_D_TAU_S 0.08f
#define RING_XY_PID_MAX_GAP_MS 120u
#define RING_XY_PID_BLEND_START_PX 10.0f /* 圆环10 px末端档与远速之间的过渡起点 */
#define RING_XY_PID_BLEND_END_PX 15.0f   /* 圆环进入15 px后开始减速 */
#define RING_CRAWL_RPM 0.5f
#define RING_CRAWL_HALF_MS 60u
#define RING5_XY_PID_BLEND_START_PX 11.0f
#define RING5_XY_PID_BLEND_END_PX 18.0f
#define RING_XY_BRAKE_RPM_S 200.0f
#define RING_YAW_BRAKE_RPM_S 60.0f
#define RING_FINE_YAW_NEAR_CDEG 100.0f /* 容差外至1°：圆环0.5 RPM，码垛1 RPM */
#define RING_FINE_YAW_CDEG 150.0f
#define RING_FINE_YAW_RPM 3.5f      /* 1.5°处接回原速度曲线 */
#define RING_YAW_FAR_MAX_RPM 8.0f
#define RING_YAW_WITH_XY_MAX_RPM 2.0f /* 平移时限制旋转，减小互相扰动 */

typedef enum
{
    ALIGN_OFF, ALIGN_WAIT_DIR, ALIGN_WAIT_DATA, ALIGN_WAIT_ID, ALIGN_BACK,
    ALIGN_FORWARD, ALIGN_YAW, ALIGN_CENTER, ALIGN_SETTLE, ALIGN_DONE,
    ALIGN_TIMEOUT, ALIGN_TEST, ALIGN_TEST_RESULT
} AlignState;

typedef struct
{
    uint32_t sequence, received_ms;
    float error, rate, i_rpm, command;
} RingXYPid;

static AlignState state;
static uint8_t align_mode; /* 0 station: XY + yaw, 3 yaw only, 4 XY, 5 stack(单中心点) */
static int8_t yaw_sign = -1; /* OP3/FF实测有效：正视觉Yaw用负旋转，粗加工/暂存共用；0x15可覆盖。 */
static uint32_t start_ms, step_ms, last_sequence, test_ms, test_sequence;
static uint8_t settled, test_after_valid;
static uint32_t settle_start_ms; /* 2026-12-15: 连续在容差内的起点(ms) */
static uint8_t fine_stage;       /* 0=粗对位(到10px/2°) 1=精对位(±1.5px/±0.4°) */
static uint8_t coarse_reached;   /* 1=粗对位已到位, 等主控下放丝杆后调 EnterFine */
static int8_t test_sign;
static int16_t test_before, test_after;
static float speed_x, speed_y, speed_w;
static RingAlignMotion last_motion;
static RingXYPid xy_pid_x, xy_pid_y;
static uint8_t native_crawl;

void RingAlign_SetNativeCrawl(uint8_t enabled)
{
    native_crawl = enabled;
}

static void reset_xy_pid(void)
{
    xy_pid_x.sequence = xy_pid_y.sequence = 0;
}

static void reset_motion(void)
{
    reset_xy_pid();
    speed_x = speed_y = speed_w = 0.0f;
    memset(&last_motion, 0, sizeof(last_motion));
}

static uint8_t full_result(const RDK_RingResult *r)
{
    return (uint8_t)(r->fresh && r->age_ms <= 300 && r->identified && r->count == 3 &&
        r->yaw_valid && r->points[0].id == 1 && r->points[1].id == 2 && r->points[2].id == 3);
}

static float slew(float current, float target, float step)
{
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

static int rpm_round(float speed)
{
    return speed < 0 ? -(int)(-speed + 0.5f) : (int)(speed + 0.5f);
}

static uint8_t is_crawl(float speed, float target)
{
    return (uint8_t)(align_mode == 0 && fabsf(target) == RING_CRAWL_RPM &&
                     fabsf(speed) <= RING_CRAWL_RPM);
}

static int rpm_command(float speed, uint8_t crawl)
{
    /* 2026-12-15: 四轮支持 0.1RPM 单位时所有速度都按 0.1RPM 下发(原仅 0.5RPM 爬行档)；
       否则 1px 误差/0.01° 的 P 输出都会被取整成 1RPM 整，末端显得又快又抖。 */
    (void)crawl;
    if (native_crawl)
        return rpm_round(speed * 10.0f);
    return 10 * rpm_round(speed);
}

static float station_slew(float current, float target, float accel, float brake, float dt)
{
    /* 换向先收至零；减速比起步快，避免视觉到位后仍沿原方向推进。 */
    if (current * target < 0.0f) target = 0.0f;
    return slew(current, target, (fabsf(target) < fabsf(current) ? brake : accel) * dt);
}

/* snap_zero=1(2026-12-15): 目标为0的轴不再按刹车斜率衰减，直接置0；
   snap_zero=0(decay_and_output, 丢帧/等待/超时等异常分支)仍按原样刹车衰减。 */
static RingAlignMotion ramp_output(float vx, float vy, float w, float dt, uint8_t snap_zero)
{
    RingAlignMotion out;
    uint8_t crawl_x, crawl_y, crawl_w;

    if (align_mode == 0 || align_mode == 5)
    {
        if (state == ALIGN_BACK || state == ALIGN_FORWARD)
        {
            /* 缺环搜索先停转，再开始平移找环。 */
            if ((vx || vy) && last_motion.w)
            {
                vx = vy = 0.0f;
                reset_xy_pid();
            }
        }
        if ((vx || vy) && fabsf(w) > RING_YAW_WITH_XY_MAX_RPM)
            w = w < 0.0f ? -RING_YAW_WITH_XY_MAX_RPM : RING_YAW_WITH_XY_MAX_RPM;
        if (snap_zero)
        {
            if (vx == 0.0f) speed_x = 0.0f;
            if (vy == 0.0f) speed_y = 0.0f;
            if (w == 0.0f) speed_w = 0.0f;
        }
        speed_x = station_slew(speed_x, vx, 100.0f, RING_XY_BRAKE_RPM_S, dt);
        speed_y = station_slew(speed_y, vy, 100.0f, RING_XY_BRAKE_RPM_S, dt);
        speed_w = station_slew(speed_w, w, 20.0f, RING_YAW_BRAKE_RPM_S, dt);
    }
    else
    {
        if (snap_zero)
        {
            if (vx == 0.0f) speed_x = 0.0f;
            if (vy == 0.0f) speed_y = 0.0f;
            if (w == 0.0f) speed_w = 0.0f;
        }
        speed_x = slew(speed_x, vx, 100.0f * dt);
        speed_y = slew(speed_y, vy, 100.0f * dt);
        speed_w = slew(speed_w, w, 20.0f * dt);
    }
    crawl_x = is_crawl(speed_x, vx);
    crawl_y = is_crawl(speed_y, vy);
    crawl_w = is_crawl(speed_w, w);
    last_motion.vx = rpm_command(speed_x, crawl_x);
    last_motion.vy = rpm_command(speed_y, crawl_y);
    last_motion.w = rpm_command(speed_w, crawl_w);
    out = last_motion;
    /* 整数模式下0.5 RPM用1 RPM走/停各半。last_motion保留运动意图，
       防止停顿半拍被XY/Yaw交接逻辑误当成已完成。 */
    if (!native_crawl && (((step_ms - start_ms) / RING_CRAWL_HALF_MS) & 1u))
    {
        if (crawl_x) out.vx = 0;
        if (crawl_y) out.vy = 0;
        if (crawl_w) out.w = 0;
    }
    return out;
}

static RingAlignMotion decay_and_output(float dt)
{
    reset_xy_pid();
    return ramp_output(0.0f, 0.0f, 0.0f, dt, 0u); /* 异常分支(丢帧/等待/超时): 保留刹车衰减 */
}

/* 2026-12-15: 正常收尾(容差内确认/ALIGN_DONE)三轴目标为0时直接置0，
   不再按刹车斜率(200/60 RPM/s)衰减；输出全0后主循环发 Motor_Stop(0xFE) 硬停。 */
static RingAlignMotion settle_and_output(float dt)
{
    reset_xy_pid();
    return ramp_output(0.0f, 0.0f, 0.0f, dt, 1u);
}

static float center_speed(float error)
{
    float distance = fabsf(error);
    float speed;
    if (align_mode == 0 || align_mode == 5)
    {
        if (distance <= RING_FINE_XY_NEAR_PX)
            speed = RING_FINE_XY_NEAR_RPM;
        else if (distance <= RING_FINE_XY_REF_PX)
        {
            speed = RING_FINE_XY_NEAR_RPM + (distance - RING_FINE_XY_NEAR_PX) *
                (RING_FINE_XY_REF_RPM - RING_FINE_XY_NEAR_RPM) /
                (RING_FINE_XY_REF_PX - RING_FINE_XY_NEAR_PX);
        }
        else if (distance <= RING_FINE_XY_PX)
        {
            speed = RING_FINE_XY_REF_RPM + (distance - RING_FINE_XY_REF_PX) *
                (RING_FINE_XY_MAX_RPM - RING_FINE_XY_REF_RPM) /
                (RING_FINE_XY_PX - RING_FINE_XY_REF_PX);
        }
        else if (distance <= RING_XY_MID_PX)
        {
            speed = RING_FINE_XY_MAX_RPM + (distance - RING_FINE_XY_PX) *
                (RING_XY_MID_RPM - RING_FINE_XY_MAX_RPM) /
                (RING_XY_MID_PX - RING_FINE_XY_PX);
        }
        else
        {
            speed = RING_XY_MID_RPM + (distance - RING_XY_MID_PX) * RING_XY_FAR_GAIN;
            if (speed > RING_XY_FAR_MAX_RPM) speed = RING_XY_FAR_MAX_RPM;
        }
    }
    else if (distance <= 4.0f) /* 独立调试速度曲线的原分界 */
        speed = distance * (2.0f / 3.0f);
    else
    {
        speed = distance * 0.5f;
        if (speed < 12.0f) speed = 12.0f;
        if (speed > 60.0f) speed = 60.0f;
        speed *= (2.0f / 3.0f) * 0.5f;
    }
    return error < 0 ? -speed : speed;
}

/* 2026-12-15: 开源同款纯P：误差非零时按 Kp*|e| 给速度，钳到[最小速度, 上限]；
   方向随误差符号。容差内也会被调用(继续朝中心推)，误差为0才返回0。 */
static float station_center_speed(RingXYPid *pid, float error, const RDK_RingResult *r)
{
    float distance = fabsf(error);
    float speed;
    (void)pid;
    (void)r;
    if (distance == 0.0f) return 0.0f;
    /* 2026-12-15 末端降速两段线性(在 NEAR 处连续，无跳变):
       |e|<=NEAR: 0→NEAR_MAX 线性; 之外: NEAR_MAX + Kp*(|e|-NEAR)，上限 MAX。 */
    if (distance <= RING_P_XY_NEAR_PX)
        speed = RING_P_XY_NEAR_MAX_RPM * distance / RING_P_XY_NEAR_PX;
    else
        speed = RING_P_XY_NEAR_MAX_RPM + RING_P_KP_XY * (distance - RING_P_XY_NEAR_PX);
    if (align_mode == 0 && fine_stage && distance > RING_TOL_PX && speed < RING_FINE_XY_CORR_MIN_RPM)
        speed = RING_FINE_XY_CORR_MIN_RPM;
    if (speed < RING_P_XY_MIN_RPM) speed = RING_P_XY_MIN_RPM;
    if (speed > RING_P_XY_MAX_RPM) speed = RING_P_XY_MAX_RPM;
    return error < 0.0f ? -speed : speed;
}

static float yaw_speed(int16_t yaw_cdeg)
{
    float error = fabsf((float)yaw_cdeg);
    float speed;
    if (error == 0.0f) return 0.0f;
    if (align_mode == 0 || align_mode == 5)
    {
        /* 2026-12-15: 开源同款纯P + 最小速度 + 上限 */
        /* 2026-12-15 末端降速两段线性(在 NEAR 处连续) */
        if (error <= RING_P_YAW_NEAR_CDEG)
            speed = RING_P_YAW_NEAR_MAX_RPM * error / RING_P_YAW_NEAR_CDEG;
        else
            speed = RING_P_YAW_NEAR_MAX_RPM + RING_P_KP_YAW * (error - RING_P_YAW_NEAR_CDEG);
        if (align_mode == 0 && fine_stage && error > RING_TOL_YAW_CDEG && speed < RING_FINE_YAW_CORR_MIN_RPM)
            speed = RING_FINE_YAW_CORR_MIN_RPM;
        if (speed < RING_P_YAW_MIN_RPM) speed = RING_P_YAW_MIN_RPM;
        if (speed > RING_P_YAW_MAX_RPM) speed = RING_P_YAW_MAX_RPM;
    }
    else
    {
        speed = error / 50.0f;
        if (speed < 2.0f) speed = 2.0f;
        if (speed > 6.0f) speed = 6.0f;
    }
    return speed * (yaw_cdeg < 0 ? -1 : 1) * yaw_sign;
}

void RingAlign_Start(uint32_t now_ms)
{
    align_mode = 0;
    start_ms = step_ms = now_ms;
    last_sequence = 0;
    settled = 0;
    fine_stage = 0;
    coarse_reached = 0;
    test_after_valid = 0;
    state = yaw_sign ? ALIGN_WAIT_DATA : ALIGN_WAIT_DIR;
    reset_motion();
}

void RingAlign_StartMode(uint8_t mode, int8_t sign, uint32_t now_ms)
{
    RingAlign_Start(now_ms);
    align_mode = mode;
    if (mode == 3) yaw_sign = sign;
    state = ALIGN_WAIT_DATA;
}

void RingAlign_ResetYawSign(void)
{
    /* 与实车验证有效的 AA 55 15 03 FF 17 0D 0A（OP3 / -1）保持一致。 */
    yaw_sign = -1;
}

uint8_t RingAlign_CoarseReached(void)
{
    return coarse_reached;
}

void RingAlign_EnterFine(void)
{
    fine_stage = 1;
    coarse_reached = 0;
    settled = 0;
}

void RingAlign_Stop(void)
{
    state = ALIGN_OFF;
    settled = 0;
    reset_motion();
}

void RingAlign_ResetTimeout(uint32_t now_ms)
{
    start_ms = now_ms; /* 首帧未到的通信等待不消耗60秒校准时间，不改模式或方向。 */
}

uint8_t RingAlign_Command(uint8_t op, int8_t value, const RDK_RingResult *r, uint32_t now_ms)
{
    if (op == 2 && (value == -1 || value == 0 || value == 1))
    {
        yaw_sign = value;
        if (state != ALIGN_OFF) RingAlign_Start(now_ms);
        return 1;
    }
    if (op == 1 && (value == -1 || value == 1) && state != ALIGN_OFF &&
        state != ALIGN_TEST && state != ALIGN_TIMEOUT &&
        !last_motion.vx && !last_motion.vy && !last_motion.w && full_result(r))
    {
        reset_motion();
        test_before = r->yaw_cdeg;
        test_after_valid = 0;
        test_ms = now_ms;
        test_sequence = r->sequence;
        test_sign = value;
        state = ALIGN_TEST;
        settled = 0;
        return 1;
    }
    return 0;
}

void RingAlign_Update(const RDK_RingResult *r, uint32_t now_ms, RingAlignMotion *out)
{
    float dt = (float)(uint32_t)(now_ms - step_ms) / 1000.0f;
    float vx = 0, vy = 0, w = 0;
    AlignState next;
    uint8_t mask = 0, i, fresh_sample;
    int sum_x, sum_y;
    *out = (RingAlignMotion){0, 0, 0};
    step_ms = now_ms;
    if (dt > 0.05f) dt = 0.05f;
    if (state == ALIGN_DONE)
    { *out = settle_and_output(dt); return; }   /* 已完成: 目标0直接置零(2026-12-15) */
    if (state == ALIGN_OFF || state == ALIGN_TIMEOUT)
    { *out = decay_and_output(dt); return; }
    if (now_ms - start_ms >= RING_TIMEOUT_MS)
    { state = ALIGN_TIMEOUT; settled = 0; *out = decay_and_output(dt); return; }

    if (state == ALIGN_TEST)
    {
        if (now_ms - test_ms >= RING_TEST_MS || !full_result(r))
        {
            state = ALIGN_TEST_RESULT;
            test_sequence = r->sequence; /* after must be a new post-stop observation */
            reset_motion();
        }
        else
        {
            out->w = 20 * test_sign;
            last_motion = *out;
        }
        return;
    }
    if (state == ALIGN_TEST_RESULT)
    {
        if (!test_after_valid && full_result(r) && r->sequence != test_sequence)
        {
            test_after = r->yaw_cdeg;
            test_after_valid = 1;
        }
        reset_motion();
        return; /* explicit direction confirmation/restart required */
    }
    if (align_mode != 4 && !yaw_sign)
    { state = ALIGN_WAIT_DIR; settled = 0; *out = decay_and_output(dt); return; }
    if (!r->fresh || r->age_ms > 300 || !r->count)
    { state = ALIGN_WAIT_DATA; settled = 0; *out = decay_and_output(dt); return; }
    if (!r->identified || r->count > 3)
    { state = ALIGN_WAIT_ID; settled = 0; *out = decay_and_output(dt); return; }
    for (i = 0; i < r->count; i++)
    {
        uint8_t id = r->points[i].id;
        if (!id || id > 3 || (mask & (1u << id)) ||
            (i && id <= r->points[i - 1].id))
        { state = ALIGN_WAIT_ID; settled = 0; *out = decay_and_output(dt); return; }
        mask |= 1u << id;
    }
    fresh_sample = (uint8_t)(r->sequence != last_sequence);
    last_sequence = r->sequence;
    if (align_mode == 3 && !full_result(r))
    { state = ALIGN_WAIT_ID; settled = 0; *out = decay_and_output(dt); return; }
    if (align_mode == 5)
    {
        /* 码垛(0x14帧)：用最新单中心点和视觉Yaw并行对位。
           图像Y->vx，图像X->vy。FLAGS=0时停车等待。 */
        /* 2026-12-15: 开源同款控制——纯P持续朝中心推(容差内不置0)，任一帧超差清停留计时，
           连续在容差内 RING5_SETTLE_MS 才 DONE。 */
        int xy_bad, yaw_bad;
        if (!r->yaw_valid)
        { state = ALIGN_WAIT_DATA; settled = 0; *out = decay_and_output(dt); return; }
        sum_x = (int)r->points[0].x - RING_TARGET_X_PX;
        sum_y = (int)r->points[0].y - RING_TARGET_Y_PX;
        xy_bad = (sum_x < -RING5_TOL_PX || sum_x > RING5_TOL_PX ||
                  sum_y < -RING5_TOL_PX || sum_y > RING5_TOL_PX);
        yaw_bad = (r->yaw_cdeg < -RING5_TOL_YAW_CDEG ||
                   r->yaw_cdeg > RING5_TOL_YAW_CDEG);
        if (sum_x || sum_y)
        {
            vy = station_center_speed(&xy_pid_y, -(float)sum_x, r);
            vx = station_center_speed(&xy_pid_x, (float)sum_y, r);
        }
        if (r->yaw_cdeg) w = yaw_speed(r->yaw_cdeg);
        if (xy_bad || yaw_bad)
        {
            settled = 0;
            next = xy_bad ? ALIGN_CENTER : ALIGN_YAW;
        }
        else
        {
            if (!settled) { settled = 1; settle_start_ms = now_ms; }
            if ((now_ms - settle_start_ms) >= RING5_SETTLE_MS)
            { state = ALIGN_DONE; *out = settle_and_output(dt); return; }
            state = ALIGN_SETTLE;
            *out = ramp_output(vx, vy, w, dt, 1u);   /* 容差内继续推 */
            return;
        }
    }
    else if (mask == (1u << 1) || mask == ((1u << 1) | (1u << 2)))
    { next = ALIGN_BACK; vy = -3; settled = 0; }
    else if (mask == (1u << 3) || mask == ((1u << 2) | (1u << 3)))
    { next = ALIGN_FORWARD; vy = 3; settled = 0; }
    else if (mask == 14 && (align_mode != 3 || full_result(r)))
    {
        /* 原料区(align_mode==4)定位容差放大一倍(2026-12-11)：原料区只校XY不校yaw，
           且三块物料分布宽，2px 会让车反复来回修正，放宽到4px。 */
        float tol_px = (align_mode == 4) ? 2.0f * RING_TOL_PX : RING_TOL_PX; /* 2026-12-15: 浮点(原料区仍2倍, 即±3px平均) */
        /* 使用最新一帧三环中心点平均（非滑动平均），减少延迟影响 */
        sum_x = (int)r->points[0].x + (int)r->points[1].x + (int)r->points[2].x - 3 * RING_TARGET_X_PX;
        sum_y = (int)r->points[0].y + (int)r->points[1].y + (int)r->points[2].y - 3 * RING_TARGET_Y_PX;
        if (align_mode == 0)
        {
            /* 2026-12-10: XY 均改用中间环(points[1], id=2)单独判定与修正——三环平均
               会把某一环的跳变稀释成1/3而漏过容差，且环距不对称时平均值本身有偏；
               三环仍用于齐全性/ID校验，并保留单环Y上限(ring_bad)做数据可信度兜底。
               判据与修正必须同源。 */
            /* 2026-12-15: 开源同款控制——纯P持续朝中心推(容差内不置0)，任一帧超差清停留计时，
               连续在容差内 RING_SETTLE_MS 才 DONE。 */
            int ex = (int)r->points[1].x - RING_MID_TARGET_X_PX;
            int ey = (int)r->points[1].y - RING_TARGET_Y_PX;
            int xy_bad = (ex < -RING_TOL_PX || ex > RING_TOL_PX ||
                          ey < -RING_TOL_PX || ey > RING_TOL_PX);
            int yaw_bad = (r->yaw_cdeg < -RING_TOL_YAW_CDEG ||
                           r->yaw_cdeg > RING_TOL_YAW_CDEG);
            int ring_bad = 0;

            if (!r->yaw_valid)
            { state = ALIGN_WAIT_DATA; settled = 0; *out = decay_and_output(dt); return; }

            /* 单环Y上限(2026-12-08)：三环Y都应在240附近，平均合格也可能是左右环
               一高一低互相抵消；任一环Y偏离超过RING_MAX_RING_Y_PX，本帧不计数。
               X方向三环本来就分散在320两侧，不能沿用同一目标值判定。 */
            for (i = 0; i < 3; i++)
            {
                int dy = (int)r->points[i].y - RING_TARGET_Y_PX;
                if (dy < -RING_MAX_RING_Y_PX || dy > RING_MAX_RING_Y_PX) ring_bad = 1;
            }

            /* 三环Y上限仅用于确认粗对位到位；超限时仍按中环XY和视觉Yaw修正。
               粗对位确认后停轮，等丝杆下放再进入精对位。 */
            if (!fine_stage)
            {
                if (!ring_bad &&
                    fabsf((float)ex) <= RING_COARSE_XY_PX && fabsf((float)ey) <= RING_COARSE_XY_PX &&
                    r->yaw_cdeg >= -RING_COARSE_YAW_CDEG && r->yaw_cdeg <= RING_COARSE_YAW_CDEG)
                {
                    coarse_reached = 1;
                    settled = 0;
                    state = ALIGN_SETTLE;
                    *out = settle_and_output(dt);
                    return;
                }
                if (ex || ey)
                {
                    vy = station_center_speed(&xy_pid_y, -(float)ex, r);
                    vx = station_center_speed(&xy_pid_x, (float)ey, r);
                }
                if (r->yaw_cdeg) w = yaw_speed(r->yaw_cdeg);
                next = (fabsf((float)ex) > RING_COARSE_XY_PX || fabsf((float)ey) > RING_COARSE_XY_PX)
                       ? ALIGN_CENTER : ALIGN_YAW;
                state = next;
                *out = ramp_output(vx, vy, w, dt, 1u);
                return;
            }

            /* 精对位阶段: 图像Y控制车体vx，图像X控制vy：误差非零就按纯P推(含容差内 ±1px)。 */
            if (ex || ey)
            {
                vy = station_center_speed(&xy_pid_y, -(float)ex, r);
                vx = station_center_speed(&xy_pid_x, (float)ey, r);
            }
            if (r->yaw_cdeg) w = yaw_speed(r->yaw_cdeg);
            if (xy_bad || yaw_bad)
            {
                settled = 0;   /* 任一帧超差：停留计时清零 */
                next = xy_bad ? ALIGN_CENTER : ALIGN_YAW;
            }
            else if (ring_bad)
            {   /* 平均合格但存在单环超限：不计数也不动，等下一帧重新识别。 */
                settled = 0;
                state = ALIGN_SETTLE;
                *out = settle_and_output(dt);
                return;
            }
            else
            {
                if (!settled) { settled = 1; settle_start_ms = now_ms; }
                if ((now_ms - settle_start_ms) >= RING_SETTLE_MS)
                { state = ALIGN_DONE; *out = settle_and_output(dt); return; }
                state = ALIGN_SETTLE;
                *out = ramp_output(vx, vy, w, dt, 1u);   /* 容差内继续推 */
                return;
            }
        }
        else if (align_mode != 4 && (r->yaw_cdeg < -RING_TOL_YAW_CDEG || r->yaw_cdeg > RING_TOL_YAW_CDEG))
        {
            next = ALIGN_YAW;
            w = yaw_speed(r->yaw_cdeg);
            settled = 0;
        }
        else if (align_mode != 3 &&
                 (sum_x < -3 * tol_px || sum_x > 3 * tol_px ||
                  (align_mode == 4 &&
                   (sum_y < -3 * tol_px || sum_y > 3 * tol_px))))
        {
            next = ALIGN_CENTER;
            if (sum_x < -3 * tol_px || sum_x > 3 * tol_px)
                vy = center_speed(-(float)sum_x / 3.0f);
            /* image Y -> vx(+1), image X -> vy(-1): turntable-measured cross mapping */
            if (align_mode == 4 &&
                (sum_y < -3 * tol_px || sum_y > 3 * tol_px))
                vx = center_speed((float)sum_y / 3.0f);
            settled = 0;
        }
        else
        {
            if (fresh_sample && ++settled >= RING_SETTLE_FRAMES) state = ALIGN_DONE;
            else state = ALIGN_SETTLE;
            *out = settle_and_output(dt);
            return;
        }
    }
    else
    { state = ALIGN_WAIT_ID; settled = 0; *out = decay_and_output(dt); return; }

    if (next != ALIGN_CENTER) reset_xy_pid();
    state = next;
    *out = ramp_output(vx, vy, w, dt, 1u); /* 2026-12-15: 单轴目标0直接置0 */
}

uint8_t RingAlign_Done(void)
{
    return (uint8_t)(state == ALIGN_DONE);
}

const char *RingAlign_State(void)
{
    static const char *names[] = {"OFF", "SET DIR", "WAIT DATA", "WAIT ID", "BACK",
        "FORWARD", "YAW", "CENTER", "SETTLE", "DONE", "TIMEOUT", "TEST", "TEST STOP"};
    if (state == ALIGN_DONE && align_mode == 3) return "YAW DONE";
    if (state == ALIGN_DONE && align_mode == 4) return "XY DONE";
    return names[state];
}

uint8_t RingAlign_TestYaw(int16_t *before, int16_t *after)
{
    *before = test_before;
    *after = test_after;
    return test_after_valid;
}
