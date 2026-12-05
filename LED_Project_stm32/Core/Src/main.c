/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  DMX_TX_IDLE = 0,
  DMX_TX_SENDING_BREAK,
  DMX_TX_SENDING_DATA
} DMX_TxState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 8 路 ADC 采样配置（PA0~PA7），当前启用前 5 路 R/G/B/C/W，后 3 路屏蔽 */
#define ADC_CH_COUNT              8U
#define ADC_ACTIVE_CH_COUNT       8U      /* PA0~PA4 (R/G/B/C/W) 有效，PA5~PA7 屏蔽 */
#define ADC_DMA_SAMPLES_PER_CH    16U     /* 每路缓存 16 点做滑动均值滤波 */
#define ADC_UPDATE_PERIOD_MS      5U      /* 每 5ms 更新一次 ADC 滤波与换算 */

/*
 * 0~10V 硬件分压换算参数（对应原理图 27kΩ / 12kΩ 分压 + LM358 电压跟随）：
 * Vadc = Vin * 12 / (27 + 12) = Vin * 0.30769V
 * 当 Vin = 10V、VDDA = 3.30V 时，理论 12位 ADC 满量程码值 ≈ 3818
 * 设置上下死区，确保 0V 稳定归 0（灯具彻底关断不微亮），10V 稳定满值 255
 */
#define ADC_RAW_ZERO_DEADZONE     35U     /* <=35 (约 0.09V 输入) 强制输出 0 */
#define ADC_RAW_FULL_SCALE        3790U   /* >=3790 (约 9.93V 输入) 强制输出 255 */
#define ADC_HYSTERESIS_LSB        4U      /* 迟滞防抖阈值(ADC 码值)，消除临界跳变 */

/* ANSI E1.11 标准 DMX512 发送参数 */
#define DMX_CHANNEL_TOTAL         512U      /* 512 = 标准满帧；串口调试时可临时改为 8U */
#define DMX_FRAME_SIZE            (1U + DMX_CHANNEL_TOTAL) /* [0]=0x00 起始码 + [1..512]通道 */
#define DMX_BREAK_BAUDRATE        75000U  /* 发 0x00 产生 120us 低电平 Break + 26.7us 高电平 MAB */
#define DMX_DATA_BAUDRATE         250000U /* 标准 DMX512 数据波特率 250kbps (8N2) */
#define DMX_REFRESH_PERIOD_MS     30U     /* 每 30ms 发送一帧（约 33Hz 刷新率） */
#define DMX_TX_TIMEOUT_MS         100U    /* 异常超时自动恢复时间 */
#define HEARTBEAT_PERIOD_MS       500U    /* LED2 系统运行心跳闪烁周期 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/*
 * 8 路模拟输入 -> DMX512 通道号映射表（范围 1~512）
 * 当前使用前 5 路：PA0~PA4 (R/G/B/C/W) -> DMX 通道 1~5；
 * PA5~PA7 (T/V/Z) 已屏蔽，对应 DMX 通道 6~8 固定输出 0
 */
static const uint16_t g_adc_to_dmx_map[ADC_CH_COUNT] = {
  1U, /* PA0 (R10Vin1) -> DMX 通道 1 */
  2U, /* PA1 (G10Vin1) -> DMX 通道 2 */
  3U, /* PA2 (B10Vin1) -> DMX 通道 3 */
  4U, /* PA3 (C10Vin1) -> DMX 通道 4 */
  5U, /* PA4 (W10Vin1) -> DMX 通道 5 */
  6U, /* PA5 (T10Vin1) -> DMX 通道 6 */
  7U, /* PA6 (V10Vin1) -> DMX 通道 7 */
  8U  /* PA7 (Z10Vin1) -> DMX 通道 8 */
};

/* 可在 Keil Debug Watch 窗口直接观察这三个全局数组/计数器 */
uint16_t g_adc_filtered[ADC_CH_COUNT];          /* 滤波后的 8 路 12位 ADC 值；后 3 路固定 0 */
uint8_t  g_dmx_channels[ADC_CH_COUNT];          /* 换算后的 8 路 DMX 亮度值；后 3 路固定 0 */
volatile uint32_t g_dmx_frame_count = 0U;       /* 已成功发送的 DMX512 总帧数 */

static uint16_t g_adc_dma_buf[ADC_DMA_SAMPLES_PER_CH][ADC_CH_COUNT];
static uint16_t g_adc_locked[ADC_CH_COUNT];
static uint8_t  g_adc_filter_inited = 0U;

static uint8_t  g_dmx_tx_buf[DMX_FRAME_SIZE];
static uint8_t  g_dmx_break_byte = 0x00U;
static volatile DMX_TxState_t g_dmx_tx_state = DMX_TX_IDLE;
static volatile uint32_t      g_dmx_tx_start_tick = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void ADC_DMX_Init(void);
static void ADC_UpdateChannels(void);
static void DMX512_SetBaudRate(uint32_t baudrate);
static void DMX512_SendFrame(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
  * @brief  绑定 PA0~PA7 全部 8 个 ADC 扫描通道（仅前 5 路参与 DMX 换算），完成校准并启动 DMA 与 MAX485 发送模式
  */
static void ADC_DMX_Init(void)
{
  static const uint32_t kAdcChannels[ADC_CH_COUNT] = {
    ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3,
    ADC_CHANNEL_4, ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7
  };
  static const uint32_t kAdcRanks[ADC_CH_COUNT] = {
    ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3, ADC_REGULAR_RANK_4,
    ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6, ADC_REGULAR_RANK_7, ADC_REGULAR_RANK_8
  };
  ADC_ChannelConfTypeDef sConfig = {0};
  uint32_t i;

  /* 确保 Rank 1~8 依次采样 PA0~PA7 (Channel 0~7) */
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  for (i = 0U; i < ADC_CH_COUNT; i++)
  {
    sConfig.Channel = kAdcChannels[i];
    sConfig.Rank = kAdcRanks[i];
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /* STM32F1 ADC 上电自校准，消除零点偏置误差 */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 启动 8 通道循环 DMA 连续采集 */
  memset(g_adc_dma_buf, 0, sizeof(g_adc_dma_buf));
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_dma_buf,
                        ADC_DMA_SAMPLES_PER_CH * ADC_CH_COUNT) != HAL_OK)
  {
    Error_Handler();
  }

  /* 拉高 PA8 (DE=1, /RE=1)，使 MAX485 保持在 DMX512 发送状态 */
  HAL_GPIO_WritePin(MCU_GPIO_EN_GPIO_Port, MCU_GPIO_EN_Pin, GPIO_PIN_SET);
  memset(g_dmx_tx_buf, 0, sizeof(g_dmx_tx_buf));
}

/**
  * @brief  对 DMA 缓冲区做 16 点均值 + 一阶低通 + 迟滞防抖，并线性映射为 0~255 DMX 值
  */
static void ADC_UpdateChannels(void)
{
  const volatile uint16_t (*dma_buf)[ADC_CH_COUNT] = g_adc_dma_buf;
  uint32_t ch;
  uint32_t s;

  for (ch = 0U; ch < ADC_ACTIVE_CH_COUNT; ch++)
  {
    uint32_t sum = 0U;
    uint16_t avg;
    uint16_t filt;
    uint16_t locked;
    uint16_t diff;
    uint8_t  dmx_val;

    for (s = 0U; s < ADC_DMA_SAMPLES_PER_CH; s++)
    {
      sum += dma_buf[s][ch];
    }
    avg = (uint16_t)(sum / ADC_DMA_SAMPLES_PER_CH);

    if (g_adc_filter_inited == 0U)
    {
      filt = avg;
      g_adc_locked[ch] = avg;
    }
    else
    {
      filt = (uint16_t)(((uint32_t)g_adc_filtered[ch] * 3U + (uint32_t)avg + 2U) >> 2U);
    }
    g_adc_filtered[ch] = filt;

    locked = g_adc_locked[ch];
    diff = (filt > locked) ? (uint16_t)(filt - locked) : (uint16_t)(locked - filt);
    if ((filt <= ADC_RAW_ZERO_DEADZONE) ||
        (filt >= ADC_RAW_FULL_SCALE) ||
        (diff >= ADC_HYSTERESIS_LSB))
    {
      locked = filt;
      g_adc_locked[ch] = locked;
    }

    if (locked <= ADC_RAW_ZERO_DEADZONE)
    {
      dmx_val = 0U;
    }
    else if (locked >= ADC_RAW_FULL_SCALE)
    {
      dmx_val = 255U;
    }
    else
    {
      uint32_t span = (uint32_t)(ADC_RAW_FULL_SCALE - ADC_RAW_ZERO_DEADZONE);
      uint32_t num  = (uint32_t)(locked - ADC_RAW_ZERO_DEADZONE) * 255U + (span >> 1U);
      dmx_val = (uint8_t)(num / span);
    }

    g_dmx_channels[ch] = dmx_val;
  }

  /* PA5~PA7 屏蔽：不参与滤波和换算，对应 DMX 通道固定输出 0 */
  for (ch = ADC_ACTIVE_CH_COUNT; ch < ADC_CH_COUNT; ch++)
  {
    g_adc_filtered[ch] = 0U;
    g_adc_locked[ch] = 0U;
    g_dmx_channels[ch] = 0U;
  }

  g_adc_filter_inited = 1U;
}

/**
  * @brief  在串口空闲时无毛刺切换 USART1 波特率（用于产生标准 Break/MAB 与 250kbps 数据流）
  */
static void DMX512_SetBaudRate(uint32_t baudrate)
{
  uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
  USART1->BRR = UART_BRR_SAMPLING16(pclk2, baudrate);
}

/**
  * @brief  启动一帧 DMX512 发送（先以 75kbps 发 0x00 产生 120us Break + 26.7us MAB，随后中断自动转 DMA 发数据）
  */
static void DMX512_SendFrame(void)
{
  uint32_t i;

  if (g_dmx_tx_state != DMX_TX_IDLE)
  {
    if ((HAL_GetTick() - g_dmx_tx_start_tick) > DMX_TX_TIMEOUT_MS)
    {
      (void)HAL_UART_AbortTransmit(&huart1);
      DMX512_SetBaudRate(DMX_DATA_BAUDRATE);
      g_dmx_tx_state = DMX_TX_IDLE;
    }
    return;
  }

  if (huart1.gState != HAL_UART_STATE_READY)
  {
    return;
  }

  HAL_GPIO_WritePin(MCU_GPIO_EN_GPIO_Port, MCU_GPIO_EN_Pin, GPIO_PIN_SET);

  /* 组装 DMX512 帧：[0]=0x00 起始码，[1..512]=各通道值 */
  g_dmx_tx_buf[0] = 0x00U;
  memset(&g_dmx_tx_buf[1], 0, DMX_CHANNEL_TOTAL);
  /* 只映射前 5 路 R/G/B/C/W，后 3 路保持 memset 后的 0 */
  for (i = 0U; i < ADC_ACTIVE_CH_COUNT; i++)
  {
    uint16_t dmx_ch = g_adc_to_dmx_map[i];
    if ((dmx_ch >= 1U) && (dmx_ch <= DMX_CHANNEL_TOTAL))
    {
      g_dmx_tx_buf[dmx_ch] = g_dmx_channels[i];
    }
  }

  g_dmx_tx_state = DMX_TX_SENDING_BREAK;
  g_dmx_tx_start_tick = HAL_GetTick();
  g_dmx_break_byte = 0x00U;

  DMX512_SetBaudRate(DMX_BREAK_BAUDRATE);
  if (HAL_UART_Transmit_IT(&huart1, &g_dmx_break_byte, 1U) != HAL_OK)
  {
    DMX512_SetBaudRate(DMX_DATA_BAUDRATE);
    g_dmx_tx_state = DMX_TX_IDLE;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (g_dmx_tx_state == DMX_TX_SENDING_BREAK)
    {
      /* Break + MAB 发送完毕，立即切回 250kbps 启动 DMA 发送 513 字节帧 */
      DMX512_SetBaudRate(DMX_DATA_BAUDRATE);
      g_dmx_tx_state = DMX_TX_SENDING_DATA;
      if (HAL_UART_Transmit_DMA(&huart1, g_dmx_tx_buf, DMX_FRAME_SIZE) != HAL_OK)
      {
        g_dmx_tx_state = DMX_TX_IDLE;
      }
    }
    else if (g_dmx_tx_state == DMX_TX_SENDING_DATA)
    {
      g_dmx_tx_state = DMX_TX_IDLE;
      g_dmx_frame_count++;
      /* 每发送 8 帧（约 240ms）翻转一次 LED3，指示 DMX512 正在正常输出 */
      if ((g_dmx_frame_count & 0x07U) == 0U)
      {
        HAL_GPIO_TogglePin(LED3_GPIO_Port, LED3_Pin);
      }
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    DMX512_SetBaudRate(DMX_DATA_BAUDRATE);
    g_dmx_tx_state = DMX_TX_IDLE;
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint32_t last_adc_tick = 0U;
  uint32_t last_dmx_tick = 0U;
  uint32_t last_led_tick = 0U;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  ADC_DMX_Init();
  HAL_Delay(5);
  ADC_UpdateChannels();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    /* 1. 每 5ms 更新一次 8 路 0~10V ADC 滤波与 0~255 换算 */
    if ((now - last_adc_tick) >= ADC_UPDATE_PERIOD_MS)
    {
      last_adc_tick = now;
      ADC_UpdateChannels();
    }

    /* 2. 每 30ms (~33Hz) 发送一帧完整 DMX512 信号 */
    if ((now - last_dmx_tick) >= DMX_REFRESH_PERIOD_MS)
    {
      if (g_dmx_tx_state == DMX_TX_IDLE)
      {
        last_dmx_tick = now;
        DMX512_SendFrame();
      }
    }

    /* 3. LED2 每 500ms 翻转一次作为系统运行心跳灯（LED3 在中断中作为 DMX 发送指示灯） */
    if ((now - last_led_tick) >= HEARTBEAT_PERIOD_MS)
    {
      last_led_tick = now;
      HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
