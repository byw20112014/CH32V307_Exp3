/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Description        : CH32V307 实验3：ADC 多通道采集、DMA 传输与 UART 综合实验
*
* 硬件连接（ADC 扩展板）：
*   PA0 / ADC1_IN0 : 模拟输入 CH0（电位器1 中间抽头 或 光敏电阻分压输出，0~3.3V）
*   PA1 / ADC1_IN1 : 模拟输入 CH1（电位器2 中间抽头 或 光敏电阻分压输出，0~3.3V）
*   PA9  / UART1_TX: 接 USB 转串口 / WCH-Link 的 RXD
*   PA10 / UART1_RX: 接 USB 转串口 / WCH-Link 的 TXD
*   GND            : 与 USB 转串口 / WCH-Link 共地
*   UART1 参数     : 115200-8-N-1
*
* 功能：
*   【基础任务】
*     1) ADC1 双通道扫描：Rank1 = CH0(PA0)，Rank2 = CH1(PA1)，连续转换、软件触发
*     2) DMA1_Channel1 循环模式，把 ADC1->RDATAR 的转换结果自动搬到 g_adc_dma_buf[2]
*     3) UART1 每 500 ms 输出两路采样值（原始码值 + 电压）
*   【扩展任务】
*     4) 数字滤波：TIM6 每 10 ms 从 DMA 缓冲区取一组样本放进滑动窗口，
*        采用“防脉冲干扰平均滤波”（去掉窗口内最大、最小值后求平均），
*        每行同时输出 raw（瞬时原始值）与 filt（滤波值）
*     5) 串口指令：HELP / STATUS / PAUSE / RESUME / PERIOD / FILTER / WIN / RESET
*
* 输出格式示例（每 500 ms 一行）：
*   #0001 T=0.500s | CH0 raw=2048 filt=2047 1.648V | CH1 raw=1024 filt=1024 0.825V
*   raw    : 打印时刻从 DMA 缓冲区读到的 12 位原始码值（0~4095）
*   filt   : 滑动窗口滤波后的码值（FILTER OFF 时只显示 raw 和原始电压）
*   x.xxxV : filt（或 FILTER OFF 时的 raw）对应的电压，V = raw * 3300 / 4095 mV
*******************************************************************************/
#include "debug.h"
#include <string.h>
#include <ctype.h>

/* ============================ 用户配置 ============================ */
#define ADC_NUM_CHANNELS        2U                              /* 采集通道数：CH0 + CH1 */
#define ADC_CH0_PIN             GPIO_Pin_0                      /* PA0 = ADC1_IN0 */
#define ADC_CH1_PIN             GPIO_Pin_1                      /* PA1 = ADC1_IN1 */
#define ADC_CH0_CHANNEL         ADC_Channel_0
#define ADC_CH1_CHANNEL         ADC_Channel_1

/* ADC：PCLK2 = 96 MHz，8 分频 -> ADCCLK = 12 MHz（不超过 14 MHz 上限） */
#define ADC_CLK_DIV             RCC_PCLK2_Div8
#define ADC_CLK_HZ              12000000U
#define ADC_SAMPLE_TIME         ADC_SampleTime_239Cycles5       /* 239.5 周期采样 + 12.5 周期转换 */
#define ADC_SAMPLE_CYCLES       252U
/* 一轮扫描（2 个通道）的周期 = 252 * 2 / 12 MHz = 42 us，约 23809 轮/秒 */
#define ADC_SCAN_PERIOD_US      ((ADC_SAMPLE_CYCLES * ADC_NUM_CHANNELS) / (ADC_CLK_HZ / 1000000U))
#define ADC_SCAN_RATE_HZ        (1000000U / ADC_SCAN_PERIOD_US)

#define ADC_VREF_MV             3300U                           /* 参考电压 VDDA = 3.3 V */
#define ADC_FULL_SCALE          4095U                           /* 12 位 ADC 满量程 */

/* TIM6：96 MHz / (95+1) / (999+1) = 1 kHz -> 1 ms 时基中断 */
#define TIM6_PSC                95U
#define TIM6_ARR                999U

/* 扩展任务：滤波参数 */
#define FILTER_WIN_DEFAULT      16U                             /* 默认窗口 16 点（160 ms） */
#define FILTER_WIN_MIN          4U
#define FILTER_WIN_MAX          32U
#define FILTER_SAMPLE_PERIOD_MS 10U                             /* 每 10 ms 从 DMA 缓冲区取 1 组样本 */

/* 周期输出参数 */
#define PRINT_PERIOD_DEFAULT_MS 500U
#define PRINT_PERIOD_MIN_MS     100U
#define PRINT_PERIOD_MAX_MS     5000U

/* 串口接收环形缓冲区与命令行缓冲区大小 */
#define RX_RING_SIZE            64U
#define CMD_LINE_SIZE           48U

/* ============================ 全局变量 ============================ */
/* DMA 目的缓冲区：DMA1_Channel1 循环写入，[0] = CH0(PA0)，[1] = CH1(PA1) */
static volatile uint16_t g_adc_dma_buf[ADC_NUM_CHANNELS] = {0};
static int16_t  g_adc_cal = 0;                              /* 上电校准码（仅记录显示） */

/* TIM6 毫秒时基（中断中递增） */
static volatile uint32_t g_tick_ms = 0;

/* 滤波滑动窗口：每个通道各存 FILTER_WIN_MAX 个历史样本（中断写入，主循环读取） */
static uint16_t g_win_buf[ADC_NUM_CHANNELS][FILTER_WIN_MAX];
static volatile uint8_t  g_win_idx = 0;                     /* 下一个写入位置 */
static volatile uint8_t  g_win_count = 0;                   /* 当前有效样本数（0~g_win_len） */
static volatile uint8_t  g_win_len = FILTER_WIN_DEFAULT;    /* 窗口长度（点数） */

/* 输出控制 */
static uint8_t  g_filter_enable = 1;                        /* 1: 输出滤波值；0: 只输出原始值 */
static uint8_t  g_print_enable = 1;                         /* 1: 周期输出；0: PAUSE 暂停 */
static uint16_t g_print_period_ms = PRINT_PERIOD_DEFAULT_MS;
static uint32_t g_print_count = 0;                          /* 已打印行数 */

/* 串口接收环形缓冲区（中断写入，主循环读出） */
static volatile uint8_t g_rx_ring[RX_RING_SIZE];
static volatile uint8_t g_rx_head = 0;
static volatile uint8_t g_rx_tail = 0;

/* 命令行拼接缓冲区 */
static char g_cmd_line[CMD_LINE_SIZE];
static uint8_t g_cmd_len = 0;

/* ============================ 函数声明 ============================ */
static void ADC_GPIO_Init(void);
static void DMA1_ADC_Init(void);
static void ADC1_Init(void);
static void TIM6_Init(void);
static void UART1_Init(uint32_t baudrate);
static void UART_Poll(void);
static void Filter_Push(uint16_t raw0, uint16_t raw1);
static void Filter_Clear(void);
static void Filter_SetWindow(uint8_t len);
static uint16_t Filter_Calc(const uint16_t *win, uint8_t n);
static uint32_t ADC_ToMillivolt(uint16_t raw);
static void PrintBanner(void);
static void PrintSamples(void);
static void PrintHelp(void);
static void PrintStatus(void);
static void ProcessCommand(char *cmd);
static char *TrimSpace(char *s);
static uint8_t ParseNumber(const char *s, uint32_t *value);

/*********************************************************************
 * @fn      ADC_GPIO_Init
 *
 * @brief   PA0 / PA1 配置为模拟输入（GPIO_Mode_AIN），供 ADC1_IN0 / IN1 使用
 */
static void ADC_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin = ADC_CH0_PIN | ADC_CH1_PIN;      /* PA0 | PA1 */
    gpio.GPIO_Mode = GPIO_Mode_AIN;                 /* 模拟输入，数字部分关闭 */
    GPIO_Init(GPIOA, &gpio);
}

/*********************************************************************
 * @fn      DMA1_ADC_Init
 *
 * @brief   DMA1_Channel1 配置为 ADC1 专用搬运通道：
 *          外设地址 = ADC1->RDATAR（不自增），内存地址 = g_adc_dma_buf（自增），
 *          半字宽度，循环模式，BufferSize = 2（CH0、CH1 各一个半字）
 */
static void DMA1_ADC_Init(void)
{
    DMA_InitTypeDef dma = {0};

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    DMA_DeInit(DMA1_Channel1);

    dma.DMA_PeripheralBaseAddr = (uint32_t)(&ADC1->RDATAR);     /* ADC1 规则数据寄存器 */
    dma.DMA_MemoryBaseAddr = (uint32_t)g_adc_dma_buf;           /* 内存缓冲区 */
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;                        /* 外设 -> 内存 */
    dma.DMA_BufferSize = ADC_NUM_CHANNELS;                      /* 2 个半字 */
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;          /* 外设地址固定 */
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;                   /* 内存地址递增：buf[0]、buf[1] */
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode = DMA_Mode_Circular;                           /* 循环模式：搬完 2 个自动重装 */
    dma.DMA_Priority = DMA_Priority_High;
    dma.DMA_M2M = DMA_M2M_Disable;

    DMA_Init(DMA1_Channel1, &dma);
    DMA_Cmd(DMA1_Channel1, ENABLE);
}

/*********************************************************************
 * @fn      ADC1_Init
 *
 * @brief   ADC1 双通道扫描 + 连续转换 + DMA：
 *          Rank1 = CH0(PA0)，Rank2 = CH1(PA1)，采样时间 239.5 周期，
 *          软件触发启动后由 ADC 自动连续扫描，每次转换完成产生 DMA 请求
 */
static void ADC1_Init(void)
{
    ADC_InitTypeDef adc = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(ADC_CLK_DIV);              /* ADCCLK = PCLK2 / 8 = 12 MHz */

    ADC_DeInit(ADC1);
    adc.ADC_Mode = ADC_Mode_Independent;        /* 独立模式：只使用 ADC1 */
    adc.ADC_ScanConvMode = ENABLE;              /* 扫描模式：按 Rank1->Rank2 依次转换 */
    adc.ADC_ContinuousConvMode = ENABLE;        /* 连续转换：一轮结束后自动开始下一轮 */
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;   /* 软件触发（SWSTART） */
    adc.ADC_DataAlign = ADC_DataAlign_Right;    /* 右对齐：低 12 位为转换结果 */
    adc.ADC_NbrOfChannel = ADC_NUM_CHANNELS;    /* 规则组共 2 个通道 */
    ADC_Init(ADC1, &adc);

    /* 规则组扫描顺序：Rank1 = CH0(PA0)，Rank2 = CH1(PA1) */
    ADC_RegularChannelConfig(ADC1, ADC_CH0_CHANNEL, 1, ADC_SAMPLE_TIME);
    ADC_RegularChannelConfig(ADC1, ADC_CH1_CHANNEL, 2, ADC_SAMPLE_TIME);

    ADC_DMACmd(ADC1, ENABLE);                   /* 允许 ADC1 转换完成后发出 DMA 请求 */
    ADC_Cmd(ADC1, ENABLE);                      /* 开启 ADC1 */
    ADC_BufferCmd(ADC1, DISABLE);               /* 不使用 ADC 内部规则缓冲，数据直接进 RDATAR */

    /* 上电校准：读取校准码（Get_CalibrationValue 内部执行 10 次复位/校准并取中值） */
    g_adc_cal = Get_CalibrationValue(ADC1);

    /* 软件触发一次，之后连续扫描由硬件自动进行，CPU 不再参与每次转换 */
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

/*********************************************************************
 * @fn      TIM6_Init
 *
 * @brief   TIM6 1 ms 更新中断，作为系统毫秒时基（滤波采样节拍用）
 */
static void TIM6_Init(void)
{
    TIM_TimeBaseInitTypeDef tb = {0};
    NVIC_InitTypeDef nvic = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);

    tb.TIM_Prescaler = TIM6_PSC;                /* 96 MHz / 96 = 1 MHz */
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = TIM6_ARR;                   /* 1 MHz / 1000 = 1 kHz -> 1 ms */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM6, &tb);

    nvic.NVIC_IRQChannel = TIM6_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM6, ENABLE);
}

/*********************************************************************
 * @fn      TIM6_IRQHandler
 *
 * @brief   1 ms 中断：g_tick_ms 计数；每 10 次（10 ms）从 DMA 缓冲区取一组样本，
 *          压入两路滤波滑动窗口（与主循环打印解耦，采样节拍稳定）
 */
void TIM6_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM6_IRQHandler(void)
{
    static uint8_t sample_div = 0;

    if(TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);

        g_tick_ms++;

        sample_div++;
        if(sample_div >= FILTER_SAMPLE_PERIOD_MS)
        {
            sample_div = 0;
            Filter_Push(g_adc_dma_buf[0], g_adc_dma_buf[1]);
        }
    }
}

/*********************************************************************
 * @fn      Filter_Push
 *
 * @brief   把一组新样本写入两个通道的滑动窗口（在 TIM6 中断中调用）
 */
static void Filter_Push(uint16_t raw0, uint16_t raw1)
{
    g_win_buf[0][g_win_idx] = raw0;
    g_win_buf[1][g_win_idx] = raw1;

    if(g_win_count < g_win_len)
    {
        g_win_count++;
    }

    g_win_idx++;
    if(g_win_idx >= g_win_len)
    {
        g_win_idx = 0;
    }
}

/*********************************************************************
 * @fn      Filter_Clear
 *
 * @brief   清空滤波窗口（短暂关闭 TIM6 中断，避免与中断写入竞争）
 */
static void Filter_Clear(void)
{
    uint8_t ch;
    uint8_t i;

    TIM_ITConfig(TIM6, TIM_IT_Update, DISABLE);

    for(ch = 0; ch < ADC_NUM_CHANNELS; ch++)
    {
        for(i = 0; i < FILTER_WIN_MAX; i++)
        {
            g_win_buf[ch][i] = 0;
        }
    }
    g_win_idx = 0;
    g_win_count = 0;

    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
}

/*********************************************************************
 * @fn      Filter_SetWindow
 *
 * @brief   设置滤波窗口长度（点数，4~32），并重新开始累积样本
 */
static void Filter_SetWindow(uint8_t len)
{
    Filter_Clear();
    g_win_len = len;

    printf("[OK] Filter window = %u samples (%u ms)\r\n",
           (unsigned)len, (unsigned)len * FILTER_SAMPLE_PERIOD_MS);
}

/*********************************************************************
 * @fn      Filter_Calc
 *
 * @brief   防脉冲干扰平均滤波：去掉窗口内 1 个最大值和 1 个最小值，
 *          剩余 n-2 个样本求算术平均（四舍五入）；n <= 2 时直接算术平均
 *
 * @param   win - 窗口数据指针
 * @param   n   - 有效样本数（1~FILTER_WIN_MAX）
 *
 * @return  滤波后的 12 位码值
 */
static uint16_t Filter_Calc(const uint16_t *win, uint8_t n)
{
    uint32_t sum = 0;
    uint16_t max;
    uint16_t min;
    uint8_t i;

    if(n == 0)
    {
        return 0;
    }

    max = win[0];
    min = win[0];
    for(i = 0; i < n; i++)
    {
        sum += win[i];
        if(win[i] > max)
        {
            max = win[i];
        }
        if(win[i] < min)
        {
            min = win[i];
        }
    }

    if(n > 2U)
    {
        sum -= (uint32_t)max;
        sum -= (uint32_t)min;
        return (uint16_t)((sum + (n - 2U) / 2U) / (n - 2U));
    }

    return (uint16_t)((sum + n / 2U) / n);
}

/*********************************************************************
 * @fn      ADC_ToMillivolt
 *
 * @brief   12 位码值 -> 毫伏：mV = raw * 3300 / 4095（四舍五入）
 */
static uint32_t ADC_ToMillivolt(uint16_t raw)
{
    return ((uint32_t)raw * ADC_VREF_MV + (ADC_FULL_SCALE / 2U)) / ADC_FULL_SCALE;
}

/*********************************************************************
 * @fn      UART1_Init
 *
 * @brief   UART1：PA9(TX) 复用推挽，PA10(RX) 上拉输入，
 *          115200-8-N-1，使能接收中断（printf 也经 USART1 输出）
 */
static void UART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef usart = {0};
    NVIC_InitTypeDef nvic = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_9;                 /* TX */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10;                /* RX */
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate = baudrate;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 1;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

/*********************************************************************
 * @fn      USART1_IRQHandler
 *
 * @brief   串口接收中断：收到的字节放入环形缓冲区
 */
void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USART1_IRQHandler(void)
{
    uint8_t ch;
    uint8_t next;

    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);    /* 读 DATAR 同时清 RXNE */
        next = (uint8_t)((g_rx_head + 1U) % RX_RING_SIZE);
        if(next != g_rx_tail)                       /* 缓冲区满则丢弃新字节 */
        {
            g_rx_ring[g_rx_head] = ch;
            g_rx_head = next;
        }
    }

    /* 溢出错误：读 STATR 后再读 DATAR 清除 ORE */
    if(USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
    }
}

/* ============================ 输出与指令 ============================ */
static void PrintBanner(void)
{
    printf("\r\n============================================================\r\n");
    printf(" CH32V307 Exp3 : ADC multi-channel + DMA + UART1\r\n");
    printf(" SYSCLK=%u Hz  PCLK2=%u Hz  ADCCLK=%u Hz\r\n",
           (unsigned)SystemCoreClock, (unsigned)SystemCoreClock, (unsigned)ADC_CLK_HZ);
    printf(" ADC1  : scan 2CH  CH0=PA0(IN0) Rank1, CH1=PA1(IN1) Rank2\r\n");
    printf("         sample=239.5cyc, scan period=%u us (~%u scans/s)\r\n",
           (unsigned)ADC_SCAN_PERIOD_US, (unsigned)ADC_SCAN_RATE_HZ);
    printf(" DMA1  : CH1 circular, HalfWord, buf=0x%08lx (size=%u)\r\n",
           (unsigned long)(uint32_t)g_adc_dma_buf, (unsigned)ADC_NUM_CHANNELS);
    printf(" CAL   : %d\r\n", (int)g_adc_cal);
    printf(" UART1 : 115200-8-N-1, output period=%u ms\r\n",
           (unsigned)g_print_period_ms);
    printf(" FILTER: remove min/max average, WIN=%u samples, sample=%u ms\r\n",
           (unsigned)g_win_len, (unsigned)FILTER_SAMPLE_PERIOD_MS);
    printf(" Format: #no T=time | CH0 raw=xxxx filt=xxxx x.xxxV | CH1 ...\r\n");
    printf(" Type HELP for commands.\r\n");
    printf("============================================================\r\n");
}

static void PrintSamples(void)
{
    uint16_t raw[ADC_NUM_CHANNELS];
    uint16_t filt[ADC_NUM_CHANNELS];
    uint32_t mv[ADC_NUM_CHANNELS];
    uint8_t n = g_win_count;
    uint8_t ch;
    uint32_t t_ms = g_tick_ms;

    /* 取打印时刻 DMA 缓冲区的瞬时值（两通道相差最多不到一轮扫描 42 us） */
    raw[0] = g_adc_dma_buf[0];
    raw[1] = g_adc_dma_buf[1];

    for(ch = 0; ch < ADC_NUM_CHANNELS; ch++)
    {
        if(g_filter_enable != 0 && n > 0)
        {
            filt[ch] = Filter_Calc(g_win_buf[ch], n);
        }
        else
        {
            filt[ch] = raw[ch];
        }
        mv[ch] = ADC_ToMillivolt(filt[ch]);
    }

    g_print_count++;

    if(g_filter_enable != 0)
    {
        printf("#%04lu T=%lu.%03lus | CH0 raw=%4u filt=%4u %u.%03uV | CH1 raw=%4u filt=%4u %u.%03uV\r\n",
               (unsigned long)g_print_count,
               (unsigned long)(t_ms / 1000U), (unsigned long)(t_ms % 1000U),
               (unsigned)raw[0], (unsigned)filt[0],
               (unsigned)(mv[0] / 1000U), (unsigned)(mv[0] % 1000U),
               (unsigned)raw[1], (unsigned)filt[1],
               (unsigned)(mv[1] / 1000U), (unsigned)(mv[1] % 1000U));
    }
    else
    {
        printf("#%04lu T=%lu.%03lus | CH0 raw=%4u %u.%03uV | CH1 raw=%4u %u.%03uV\r\n",
               (unsigned long)g_print_count,
               (unsigned long)(t_ms / 1000U), (unsigned long)(t_ms % 1000U),
               (unsigned)raw[0],
               (unsigned)(mv[0] / 1000U), (unsigned)(mv[0] % 1000U),
               (unsigned)raw[1],
               (unsigned)(mv[1] / 1000U), (unsigned)(mv[1] % 1000U));
    }
}

static void PrintHelp(void)
{
    printf("\r\n---------------- COMMANDS ----------------\r\n");
    printf(" HELP / ?          : show this help\r\n");
    printf(" STATUS            : show ADC/DMA/filter/output status\r\n");
    printf(" PAUSE / RESUME    : pause / resume periodic output\r\n");
    printf(" PERIOD <100~5000> : set output period (ms), e.g. PERIOD 1000\r\n");
    printf(" FILTER ON|OFF     : show filtered value or raw value only\r\n");
    printf(" FILTER            : toggle filter display\r\n");
    printf(" WIN <4~32>        : set filter window length (samples)\r\n");
    printf(" RESET             : clear filter window\r\n");
    printf("------------------------------------------\r\n");
}

static void PrintStatus(void)
{
    uint16_t raw[ADC_NUM_CHANNELS];
    uint16_t filt[ADC_NUM_CHANNELS];
    uint32_t mv[ADC_NUM_CHANNELS];
    uint8_t n = g_win_count;
    uint8_t ch;

    raw[0] = g_adc_dma_buf[0];
    raw[1] = g_adc_dma_buf[1];

    for(ch = 0; ch < ADC_NUM_CHANNELS; ch++)
    {
        if(g_filter_enable != 0 && n > 0)
        {
            filt[ch] = Filter_Calc(g_win_buf[ch], n);
        }
        else
        {
            filt[ch] = raw[ch];
        }
        mv[ch] = ADC_ToMillivolt(filt[ch]);
    }

    printf("[STATUS] ADC1 CH0=PA0(IN0) CH1=PA1(IN1) ADCCLK=%u Hz SCAN=%u Hz\r\n",
           (unsigned)ADC_CLK_HZ, (unsigned)ADC_SCAN_RATE_HZ);
    printf("[STATUS] DMA1_CH1=CIRCULAR buf=0x%08lx [0]=%u [1]=%u\r\n",
           (unsigned long)(uint32_t)g_adc_dma_buf, (unsigned)raw[0], (unsigned)raw[1]);
    printf("[STATUS] CAL=%d FILTER=%s WIN=%u/%u SAMPLE=%u ms OUTPUT=%s PERIOD=%u ms COUNT=%lu\r\n",
           (int)g_adc_cal, (g_filter_enable != 0) ? "ON" : "OFF",
           (unsigned)g_win_len, (unsigned)n, (unsigned)FILTER_SAMPLE_PERIOD_MS,
           (g_print_enable != 0) ? "ON" : "OFF",
           (unsigned)g_print_period_ms, (unsigned long)g_print_count);
    printf("[STATUS] CH0 raw=%u filt=%u %u.%03uV | CH1 raw=%u filt=%u %u.%03uV\r\n",
           (unsigned)raw[0], (unsigned)filt[0],
           (unsigned)(mv[0] / 1000U), (unsigned)(mv[0] % 1000U),
           (unsigned)raw[1], (unsigned)filt[1],
           (unsigned)(mv[1] / 1000U), (unsigned)(mv[1] % 1000U));
}

/* 去掉字符串首尾空格/制表符，返回新的起始地址 */
static char *TrimSpace(char *s)
{
    char *end;

    while(*s == ' ' || *s == '\t')
    {
        s++;
    }

    end = s + strlen(s);
    while(end > s && (end[-1] == ' ' || end[-1] == '\t'))
    {
        end--;
    }
    *end = '\0';

    return s;
}

/* 解析纯十进制非负整数，成功返回 1，失败返回 0 */
static uint8_t ParseNumber(const char *s, uint32_t *value)
{
    uint32_t v = 0;
    uint8_t digits = 0;

    while(*s == ' ' || *s == '\t')
    {
        s++;
    }

    while(*s >= '0' && *s <= '9')
    {
        v = v * 10U + (uint32_t)(*s - '0');
        if(v > 100000U)
        {
            return 0;
        }
        s++;
        digits++;
    }

    while(*s == ' ' || *s == '\t')
    {
        s++;
    }

    if(digits == 0 || *s != '\0')
    {
        return 0;
    }

    *value = v;
    return 1;
}

static void ProcessCommand(char *cmd)
{
    char *s = TrimSpace(cmd);
    uint32_t num;
    uint8_t i;

    if(*s == '\0')
    {
        return;
    }

    for(i = 0; s[i] != '\0'; i++)
    {
        s[i] = (char)toupper((unsigned char)s[i]);
    }

    if(strcmp(s, "HELP") == 0 || strcmp(s, "?") == 0)
    {
        PrintHelp();
    }
    else if(strcmp(s, "STATUS") == 0)
    {
        PrintStatus();
    }
    else if(strcmp(s, "PAUSE") == 0)
    {
        g_print_enable = 0;
        printf("[OK] Periodic output paused\r\n");
    }
    else if(strcmp(s, "RESUME") == 0)
    {
        g_print_enable = 1;
        printf("[OK] Periodic output resumed\r\n");
    }
    else if(strcmp(s, "RESET") == 0)
    {
        Filter_Clear();
        printf("[OK] Filter window cleared\r\n");
    }
    else if(strcmp(s, "FILTER") == 0)
    {
        g_filter_enable = (g_filter_enable != 0) ? 0U : 1U;
        printf("[OK] Filter display %s\r\n", (g_filter_enable != 0) ? "ON" : "OFF");
    }
    else if(strncmp(s, "FILTER", 6) == 0)
    {
        char *arg = TrimSpace(s + 6);

        if(strcmp(arg, "ON") == 0)
        {
            g_filter_enable = 1;
            printf("[OK] Filter display ON\r\n");
        }
        else if(strcmp(arg, "OFF") == 0)
        {
            g_filter_enable = 0;
            printf("[OK] Filter display OFF\r\n");
        }
        else
        {
            printf("[ERR] Usage: FILTER [ON|OFF]\r\n");
        }
    }
    else if(strncmp(s, "PERIOD", 6) == 0)
    {
        if(ParseNumber(s + 6, &num) &&
           num >= PRINT_PERIOD_MIN_MS && num <= PRINT_PERIOD_MAX_MS)
        {
            g_print_period_ms = (uint16_t)num;
            printf("[OK] Output period = %u ms\r\n", (unsigned)g_print_period_ms);
        }
        else
        {
            printf("[ERR] Usage: PERIOD <%u~%u> (ms)\r\n",
                   (unsigned)PRINT_PERIOD_MIN_MS, (unsigned)PRINT_PERIOD_MAX_MS);
        }
    }
    else if(strncmp(s, "WIN", 3) == 0)
    {
        if(ParseNumber(s + 3, &num) &&
           num >= FILTER_WIN_MIN && num <= FILTER_WIN_MAX)
        {
            Filter_SetWindow((uint8_t)num);
        }
        else
        {
            printf("[ERR] Usage: WIN <%u~%u> (samples)\r\n",
                   (unsigned)FILTER_WIN_MIN, (unsigned)FILTER_WIN_MAX);
        }
    }
    else
    {
        printf("[ERR] Unknown command: \"%s\". Type HELP.\r\n", s);
    }
}

/*********************************************************************
 * @fn      UART_Poll
 *
 * @brief   主循环读取环形缓冲区，按行（\r 或 \n 结尾）拼命令并解析
 */
static void UART_Poll(void)
{
    char ch;

    while(g_rx_tail != g_rx_head)
    {
        ch = (char)g_rx_ring[g_rx_tail];
        g_rx_tail = (uint8_t)((g_rx_tail + 1U) % RX_RING_SIZE);

        if(ch == '\r' || ch == '\n')
        {
            if(g_cmd_len > 0)
            {
                g_cmd_line[g_cmd_len] = '\0';
                ProcessCommand(g_cmd_line);
                g_cmd_len = 0;
            }
        }
        else if(ch == '\b' || ch == 0x7F)
        {
            if(g_cmd_len > 0)
            {
                g_cmd_len--;
            }
        }
        else if(g_cmd_len < (CMD_LINE_SIZE - 1U))
        {
            if((uint8_t)ch >= 0x20U)                /* 只接受可见 ASCII 字符 */
            {
                g_cmd_line[g_cmd_len++] = ch;
            }
        }
        else
        {
            g_cmd_len = 0;
            printf("[ERR] Command too long, cleared\r\n");
        }
    }
}

/*********************************************************************
 * @fn      main
 *
 * @brief   主程序：初始化后主循环只负责串口指令与周期打印，
 *          ADC 采样 -> DMA 搬运 -> 内存缓冲区 全程由硬件完成
 */
int main(void)
{
    uint32_t last_print_tick;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();

    UART1_Init(115200);         /* PA9/PA10，115200-8-N-1，收发中断 */
    ADC_GPIO_Init();            /* PA0/PA1 模拟输入 */
    DMA1_ADC_Init();            /* DMA1_Channel1 循环搬运 ADC1->RDATAR */
    ADC1_Init();                /* ADC1 双通道扫描 + 连续转换 + 软件触发 */
    TIM6_Init();                /* 1 ms 时基 + 10 ms 滤波采样节拍 */
    Filter_Clear();             /* 初始化滤波窗口（需在 TIM6 中断使能之后） */

    printf("\r\n");
    PrintBanner();

    last_print_tick = g_tick_ms;

    while(1)
    {
        uint32_t now;

        UART_Poll();

        now = g_tick_ms;

        if(g_print_enable != 0 &&
           (uint32_t)(now - last_print_tick) >= (uint32_t)g_print_period_ms)
        {
            last_print_tick = now;
            PrintSamples();
        }
    }
}