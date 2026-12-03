/******************************************************************************
 * @file     psfb.c
 * @brief    移相全桥(PSFB)驱动初始化 —— HC32F334 + EG3013S + HYG026N10NS1C2
 *           HRPWM2(主) + HRPWM3(从) 硬件互补 + 相位偏移 + ADC触发 + DMA搬运
 *
 * 数据流 (采样):
 *   HRPWM2 周期事件 -> ADC内部触发 -> ADC转换 -> EOC
 *   -> DMA硬件请求 -> DMA写入 isenseDmaBuf[](循环回绕)
 ******************************************************************************/

#include "adc.h"


/*=========================== 全局变量 ===========================*/

volatile uint16_t   isenseDmaBuf[ISENSE_DMA_BUF_DEPTH] = {0};   // DMA搬运缓冲区



/*======================= 电流采样 (ADC+DMA) =======================*/
/**
 * @brief  初始化电流采样 GPIO
 * @param  None
 * @retval None
 */
static void ISENSE_GPIO_Init(void)
{
    stc_gpio_init_t stcGpio;

    GPIO_StructInit(&stcGpio);
    stcGpio.u16PinAttr = PIN_ATTR_ANALOG;
    GPIO_Init(ISENSE_ADC_PORT, ISENSE_ADC_PIN, &stcGpio);
}

/**
 * @brief  初始化电流采样 ADC
 * @param  None
 * @retval None
 */
static void ISENSE_ADC_Init(void)
{
    stc_adc_init_t stcAdcInit;

    FCG_Fcg3PeriphClockCmd(FCG3_PERIPH_ADC1, ENABLE);
    FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_AOS, ENABLE);

    ADC_StructInit(&stcAdcInit);
    stcAdcInit.u16ScanMode      = ADC_MD_SEQA_CONT;
    stcAdcInit.u16Resolution    = ADC_RESOLUTION_12BIT;
    stcAdcInit.u16DataAlign     = ADC_DATAALIGN_RIGHT;
    ADC_Init(ISENSE_ADC_UNIT, &stcAdcInit);

    ADC_ChCmd(ISENSE_ADC_UNIT, ADC_SEQ_A, ISENSE_ADC_CH, ENABLE);

    /* ADC1 序列A 触发源选择 EVT0 */
    ADC_TriggerConfig(ISENSE_ADC_UNIT, ADC_SEQ_A, ADC_HARDTRIG_EVT0);
    /* AOS 将 HRPWM2 下溢(CTR=valley)事件映射到 ADC1 EVT0 触发输入 */
    AOS_SetTriggerEventSrc(AOS_ADC1_0, EVT_SRC_HRPWM_2_UDF);
    ADC_TriggerCmd(ISENSE_ADC_UNIT, ADC_SEQ_A, ENABLE);

    ADC_Start(ISENSE_ADC_UNIT);
}

/**
 * @brief  初始化电流采样 DMA
 * @param  None
 * @retval None
 */
static void ISENSE_DMA_Init(void)
{
    stc_dma_init_t stcDmaInit;
    stc_dma_repeat_init_t stcDmaRepeat;

    FCG_Fcg0PeriphClockCmd(FCG0_PERIPH_DMA, ENABLE);

    DMA_StructInit(&stcDmaInit);
    stcDmaInit.u32IntEn         = DMA_INT_DISABLE;
    stcDmaInit.u32SrcAddr       = (uint32_t)&ISENSE_ADC_UNIT->DR1;
    stcDmaInit.u32DestAddr      = (uint32_t)isenseDmaBuf;
    stcDmaInit.u32DataWidth     = DMA_DATAWIDTH_16BIT;
    stcDmaInit.u32BlockSize     = 1U;
    stcDmaInit.u32TransCount    = 0U;         //0: 无限次传输模式。计数减到0后硬件会自动清除CHEN, 需手动重载计数器
    stcDmaInit.u32SrcAddrInc    = DMA_SRC_ADDR_FIX;
    stcDmaInit.u32DestAddrInc   = DMA_DEST_ADDR_INC;
    DMA_Init(ISENSE_DMA_UNIT, ISENSE_DMA_CH, &stcDmaInit);

    DMA_RepeatStructInit(&stcDmaRepeat);
    stcDmaRepeat.u32Mode        = DMA_RPT_DEST;
    stcDmaRepeat.u32DestCount   = ISENSE_DMA_BUF_DEPTH;
    DMA_RepeatInit(ISENSE_DMA_UNIT, ISENSE_DMA_CH, &stcDmaRepeat);

    /* AOS: 将 ADC1 序列A 转换结束(EOCA)事件路由到 DMA 通道0 触发输入 */
    AOS_SetTriggerEventSrc(AOS_DMA_0, EVT_SRC_ADC1_EOCA);

    /* 使能 DMA 单元(全局) 与 通道0: EN 寄存器复位值为 0, 必须置 1 DMA 才会响应请求 */
    DMA_Cmd(ISENSE_DMA_UNIT, ENABLE);
    DMA_ChCmd(ISENSE_DMA_UNIT, ISENSE_DMA_CH, ENABLE);
}

/**
 * @brief  从 DMA 缓冲区读取平均电流采样值
 * @param  None
 * @retval 16位平均电流采样值
 */
uint16_t ISENSE_ReadAvg(void)
{
    uint32_t u32Sum = 0U;
    uint8_t i;

    for (i = 0U; i < ISENSE_DMA_BUF_DEPTH; i++)
    {
        u32Sum += isenseDmaBuf[i];
    }
    return (uint16_t)(u32Sum / ISENSE_DMA_BUF_DEPTH);
}


extern void PSFB_Stop(void);
/**
 * @brief  检查是否超过最大电流
 * @param  None
 * @retval 1: 超过最大电流, 0: 未超过最大电流
 */
uint8_t ISENSE_CheckOverCurrent(void)
{
    if (ISENSE_ADC_TO_CURRENT(ISENSE_ReadAvg()) >= ISENSE_OVERCURRENT_A)
    {
        PSFB_Stop();                // 超过最大电流, 停止系统
        return 1U;
    }
    return 0U;
}

/*********************************************************************************** */
/**
 * @brief  初始化电流采样 BSP
 * @param  None
 * @retval None
 */
void ISENSE_BSP_Init(void)
{
    ISENSE_GPIO_Init();
    ISENSE_ADC_Init();
    ISENSE_DMA_Init();
}


/*  ****** end of file  */