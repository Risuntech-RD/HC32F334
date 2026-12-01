/**
 * @file pwm.c
 * @author your name (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2026-11-25
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "pwm.h"

/*======================= PWM =======================*/
/**
 * @brief  初始化 PWM GPIO
 * @param  None
 * @retval None
 */
void PWM_GPIO_Init(void)
{
    stc_gpio_init_t stcGpio;

    GPIO_StructInit(&stcGpio);
    stcGpio.u16PinAttr = PIN_ATTR_DIGITAL;
    GPIO_Init(PWM_TIM_PORT, PWM_TIM_PIN, &stcGpio);

    /* PA3 复用为 TMRA_4_PWM3 (Func13) */
    GPIO_SetFunc(PWM_TIM_PORT, PWM_TIM_PIN, PWM_TIM_FUNC);
}


/**
 * @brief  初始化 PWM TIM
 * @param  None
 * @retval None
 */
void PWM_TIM_Init(void)
{
    stc_tmra_init_t         stcTimInit;
    stc_tmra_pwm_init_t     stcPwmInit;

    FCG_Fcg2PeriphClockCmd(FCG2_PERIPH_TMRA_4, ENABLE);

    /* 配置 TMRA 4 为 16 位 SAWTOOTH 模式 */
    (void)TMRA_StructInit(&stcTimInit);
    stcTimInit.u8CountSrc              = TMRA_CNT_SRC_SW;
    stcTimInit.sw_count.u8ClockDiv     = TMRA_CLK_DIV1;
    stcTimInit.sw_count.u8CountMode    = TMRA_MD_SAWTOOTH;      // TMRA_MD_TRIANGLE, 
    stcTimInit.sw_count.u8CountDir     = TMRA_DIR_UP;
    stcTimInit.u32PeriodValue          = PWM_Period;                 // 120MHz / 1 / 7500 = 16kHz
    stcTimInit.u8CountReload           = TMRA_CNT_RELOAD_ENABLE;
    (void)TMRA_Init(CM_TMRA_4, &stcTimInit);

    /* 配置 PWM 通道3: 先写比较值/极性, 再使能输出 */
    (void)TMRA_PWM_StructInit(&stcPwmInit);
    stcPwmInit.u32CompareValue          = PWM_DutyCycle;
    stcPwmInit.u16StartPolarity         = TMRA_PWM_HIGH;
    stcPwmInit.u16StopPolarity          = TMRA_PWM_LOW;
    stcPwmInit.u16CompareMatchPolarity  = TMRA_PWM_LOW;
    stcPwmInit.u16PeriodMatchPolarity   = TMRA_PWM_HIGH;
    TMRA_PWM_Init(CM_TMRA_4, TMRA_CH3, &stcPwmInit);

    TMRA_PWM_OutputCmd(CM_TMRA_4, TMRA_CH3, ENABLE);

    TMRA_Start(CM_TMRA_4);
}



/*********************************************************************************** */
/**
 * @brief  初始化 PWM BSP
 * @param  None
 * @retval None
 */
void PWM_BSP_Init(void)
{
    PWM_GPIO_Init();
    PWM_TIM_Init();

}

/**
 * @brief  启动 PWM
 * @param  None
 * @retval None
 */
void PWM_Start(void)
{
    TMRA_Start(CM_TMRA_4);
}

/**
 * @brief  停止 PWM
 * @param  None
 * @retval None
 */
void PWM_Stop(void)
{
    TMRA_Stop(CM_TMRA_4);
}

/**
 * @brief  设置 PWM 占空比
 * @param  u16DutyCycle: 占空比，范围 0-65535
 * @retval None
 */
void PWM_SetDutyCycle(uint32_t u32DutyCycle)
{
    if (u32DutyCycle > PWM_Period)
        u32DutyCycle = PWM_Period;

    TMRA_SetCompareValue(CM_TMRA_4, TMRA_CH3, u32DutyCycle);
}

/**
 * @brief  获取占空比
 * @param  None
 * @retval uint32_t 占空比，范围 0-65535
 */
uint32_t PWM_GetDutyCycle(void)
{
    return TMRA_GetCompareValue(CM_TMRA_4, TMRA_CH3);
}

/**
 * @brief  设置 PWM 周期
 * @param  u32Period: 周期，范围 1-7500
 * @retval None
 */
void PWM_SetPeriod(uint32_t u32Period)
{
    TMRA_SetPeriodValue(CM_TMRA_4, u32Period);
}

/**
 * @brief  获取 PWM 周期
 * @param  None
 * @retval uint32_t 周期，范围 1-7500
 */
uint32_t PWM_GetPeriod(void)
{
    return TMRA_GetPeriodValue(CM_TMRA_4);
}




/*  ****** end of file  */
