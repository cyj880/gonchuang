#include "stm32f4xx.h"
#include "Servo.h"

/**
  * 180°舵机驱动（F427 版，源自江协 6-4 例程移植）
  *
  * PWM 输出：PD12 = TIM4_CH1（AF2 复用）
  * 时基：TIM4、TIM5 均为 84MHz（APB1 42MHz × 2），PSC = 84-1 → 1MHz 计数
  *       ARR = 20000-1 → 20ms 周期（50Hz，标准舵机频率）
  * 脉宽：CCR 500~2500 → 0.5ms~2.5ms → 0°~180°（与例程一致）
  */

/* 两个舵机使用独立的定时器，采用相同的 50Hz 时基。 */
static void Servo_TimeBaseInit(TIM_TypeDef *timer)
{
    TIM_TimeBaseInitTypeDef timebase;

    TIM_TimeBaseStructInit(&timebase);
    timebase.TIM_Period = 20000u - 1u;
    timebase.TIM_Prescaler = 84u - 1u;
    TIM_TimeBaseInit(timer, &timebase);
}

/**
  * 函    数：舵机初始化
  * 参    数：无
  * 返 回 值：无
  */
void Servo_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    /*开启时钟*/
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    /* GPIO初始化：PD12 复用推挽，映射到 TIM4_CH1。 */
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource12, GPIO_AF_TIM4);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;                 //F4复用模式
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;               //推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
    Servo_TimeBaseInit(TIM4);

    /* 输出比较通道1：PWM1模式，高电平有效。 */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = (uint16_t)(500.0f + 2000.0f * 82.0f / 180.0f); // 上电输出82°（约1411us）
    TIM_OC1Init(TIM4, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);  /* 下一周期更新，保持当前脉冲完整。 */
    TIM_Cmd(TIM4, ENABLE);
}

/**
  * 函    数：舵机设置角度
  * 参    数：Angle 要设置的舵机角度，范围：0~180
  * 返 回 值：无
  * 说    明：角度线性映射到脉宽 0.5ms~2.5ms（CCR 500~2500）
  */
void Servo_SetAngle(float Angle)
{
    if (Angle < 0.0f)   Angle = 0.0f;                            //限幅保护
    if (Angle > 180.0f) Angle = 180.0f;

    TIM_SetCompare1(TIM4, (uint16_t)(Angle / 180.0f * 2000.0f + 500.0f));
}

/* ==================== 270° 舵机（TIM4_CH2, PD13） ====================
 * 2026-12-10: 由 TIM5_CH1(PA0) 改到 TIM4_CH2(PD13)，与 180° 舵机共用 TIM4 的 50Hz 时基
 * (两路各用各的 CCR，互不影响)；PD12=180°CH1、PD13=270°CH2 相邻同排针区。
 * PA0/TIM5 现已空闲。
 * CH2 输出 0.5~2.5ms 脉宽线性映射 0~270°。
 * 信号脚: PD13(复用AF2=TIM4_CH2)；舵机电源仍从蓝色8路PWM排针"+/G"取(5V@5A)
 * 供电  : 大扭矩舵机建议从蓝色排针"+/G"取电（5V@5A），注意拨码须全OFF
 *         （该电源是拨码可调的4.99~12.24V，拨错挡位会烧5V舵机！）；
 *         或确认电流不超限时从用户自定义接口5V(VCC_5V_U)取电。
 * 若你的270°舵机脉宽规格不是500~2500us，改下面两个宏即可。 */

#define SERVO270_PULSE_MIN   500.0f    /* 0°   对应脉宽 us */
#define SERVO270_PULSE_MAX   2500.0f   /* 270° 对应脉宽 us */
#define SERVO270_RANGE       270.0f

/**
  * 函    数：270°舵机初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：PD13 = TIM4_CH2（AF2），与180°舵机共用TIM4时基
  */
void Servo270_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    /*GPIO: PD13 复用推挽，映射到 TIM4_CH2*/
    GPIO_PinAFConfig(GPIOD, GPIO_PinSource13, GPIO_AF_TIM4);
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOD, &GPIO_InitStructure);
    Servo_TimeBaseInit(TIM4);   /* 与180°舵机同参数(PSC=84-1,ARR=19999)，重复设置仅重置CNT，无副作用 */

    /*输出比较通道2：PWM1模式，上电默认60°（≈944us）并保持。*/
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = (uint16_t)(SERVO270_PULSE_MIN +
                                          (SERVO270_PULSE_MAX - SERVO270_PULSE_MIN) *
                                          (SERVO270_STARTUP_DEG / SERVO270_RANGE));
    TIM_OC2Init(TIM4, &TIM_OCInitStructure);
    TIM_Cmd(TIM4, ENABLE);
}

/**
  * 函    数：270°舵机设置角度
  * 参    数：Angle 要设置的舵机角度，范围：0~270
  * 返 回 值：无
  * 说    明：角度线性映射到脉宽 SERVO270_PULSE_MIN~MAX（CCR 500~2500）
  */
void Servo270_SetAngle(float Angle)
{
    /* 残差累积: 目标脉宽按浮点计算, 不足1个CCR计数的零头滚存到下一次,
       消除缓动曲线两端"每拍增量小于PWM分辨率"造成的丢步蠕动 */
    static float s_res = 0.0f;

    if (Angle < 0.0f)         Angle = 0.0f;                      //限幅保护
    if (Angle > SERVO270_RANGE) Angle = SERVO270_RANGE;

    float pulse = SERVO270_PULSE_MIN +
                  (SERVO270_PULSE_MAX - SERVO270_PULSE_MIN) * Angle / SERVO270_RANGE
                  + s_res;
    int32_t ccr = (int32_t)(pulse + 0.5f);                       //四舍五入到1us
    s_res = pulse - (float)ccr;                                  //零头滚存

    if (ccr < (int32_t)SERVO270_PULSE_MIN)  ccr = (int32_t)SERVO270_PULSE_MIN;
    if (ccr > (int32_t)SERVO270_PULSE_MAX)  ccr = (int32_t)SERVO270_PULSE_MAX;
    TIM_SetCompare2(TIM4, (uint16_t)ccr);
}
