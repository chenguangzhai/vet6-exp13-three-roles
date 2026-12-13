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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "board.h"
#include "uart_app.h"
#include "Key.h"       /* 七态按键状态机：由 TIM2 的 1ms 中断驱动 */
#include "Adc_Knob.h"  /* 三路 ADC：PC0 光照 / PC1 烟雾 / PC2 ADC 按键 */
#include "modbus_rtu.h" /* RS485 温湿度：UART5(PC12/PD2) + 9600 */
#include "lora.h"      /* LoRa 上报：USART3(PD8/PD9) + 115200 */
#include "ml307.h"     /* 4G：UART4(PC10/PC11) + 115200，ML307C AT+MQTT */
#include "buzzer.h"    /* 蜂鸣器：PC9，低电平响 */
#include "rc522.h"     /* RFID：软件 SPI，PE2(CS)/PE3(SCK)/PE4(MOSI)/PE5(MISO)/PE6(RST) */
#include "flash_param.h" /* 掉电保存参数：片内 Flash 最后两页，A/B 交替 */
#include "cli.h"        /* 串口命令台：从日志口收行并分发到各模块 */
#include "board_module.h" /* 模块通道选择/复位：PB0/PB1/PB2 + PE7~PE12 */
#include "w25q16.h"      /* 板载 W25Q16：PB12~PB15 软件 SPI */
#include "w5500.h"       /* 板载 W5500 类网口：PA4~PA7 + PC4/PC5 软件 SPI */
#include "i2c2_bus.h"    /* I2C2：PB10/PB11，RTC + 陀螺仪 */
#include "lcd_ili9341.h" /* 2.4 寸 SPI LCD：PC6/PC7/PC8 + PD10~PD15 */
#include "rx8010.h"      /* RX8010SJ RTC：I2C2 PB10/PB11 */
#include "can_tja1050.h" /* CAN：PD0/PD1 重映射 2 */
#include "icm20608.h"    /* 六轴姿态：I2C2 PB10/PB11，与 RX8010 共总线 */
#include "pwm_light.h"   /* PA0 = TIM2_CH1 0~10V 调光 PWM */
/* ===== 2026-12-12 按官方实验 13 方案新增：角色层 + 全传感器 ===== */
#include "role.h"         /* 角色层：采集节点 / 电机节点 / 网关 三选一 */
#include "adc_sensor.h"   /* 模拟量：PC0 光照 + PC1 烟雾（ADC1 三通道 DMA 连续扫描） */
#include "adc_key.h"      /* ADC 矩阵按键：PC2，50ms 复采消抖 */
#include "sensor.h"       /* RS485 多从站传感器 + 4 路继电器（Modbus 设备表） */
#include "servo_motor.h"  /* 0xFA 私有协议步进电机（RS485，与 Modbus 共用总线） */
#include "json_util.h"    /* 官方 JSON 报文组包/解包（cJSON） */
#include "cell.h"         /* 4G/MQTT：EC600M(官方) 或 ML307C，编译期二选一 */
#include "rs485_bus.h"    /* RS485 单总线仲裁 */
#include "radiolink.h"    /* 串口槽位调度：WiFi/BLE/ZigBee/NB 与 LoRa/4G 二选一 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 模块开关：1=开 0=关。B 类板载外设（Flash/网口/RTC/屏/CAN/RFID/PWM）已全部打开，
   芯片没焊也只是开机打印一行 not found，命令台仍可用 `flash`/`eth`/`rtc`/`lcd`/`can`/`i2c` 现场探测。 */
#define EN_FLASH_CHIP   1   /* W25Q16  板载 Flash */
#define EN_ETH_CHIP     1   /* W5500   网口 */
#define EN_I2C_RTC      1   /* I2C2 扫描 + RX8010 RTC */
#define EN_LCD          1   /* ILI9341 屏 */
#define EN_CAN          1   /* CAN 收发器 */
#define EN_IMU          1   /* ICM20608 六轴（I2C2 PB10/PB11） */
#define EN_KEY_ADC      0   /* TIM2 + 三路旋钮 ADC */
#define EN_BUZZER       1   /* 蜂鸣器 */
#define EN_RFID         1   /* RC522 读卡 */
#define EN_FLASH_PARAM  0   /* 片内 Flash 参数：练手板可验 */
#define EN_4G_LORA_485  0   /* 旧通道：已由 Role_Task 接管（LoRa/Cell/Modbus），保持 0 */
#define EN_CLI          1   /* 命令台：走 USART1，练手板可验 */
#define EN_PWM_LIGHT    1   /* PA0 调光 PWM：1kHz，顶层 `pwm <0-100>` 调 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===== 掉电参数验收测试（暂关：练手板 KEY_2=PC13 是板载 LED，长按会误触发；
       掉电保存改由命令台 `fp set` 验证。将来接了按键再去掉下面的 #if 0） ===== */
#if 0
static void FlashParam_Test(void)
{
  if (Key_Check(KEY_1, KEY_LONG))
  {
    fp_params_t p = *FlashParam_Get();      /* 复制一份再改，不动内部缓存 */

    p.device_id++;
    if (p.device_id == 0U)
    {
      p.device_id = 1U;                     /* 0 是保留值，回绕到 1 */
    }

    if (FlashParam_Set(&p) != 0U)
    {
      printf("[FP] saved: id=%u\r\n", (unsigned)p.device_id);
      FlashParam_Print();
    }
    else
    {
      printf("[FP] save FAILED (flash protected or erase error)\r\n");
    }
  }

  if (Key_Check(KEY_2, KEY_LONG))
  {
    if (FlashParam_ResetToDefault() != 0U)
    {
      printf("[FP] reset to default ok\r\n");
      FlashParam_Print();
    }
    else
    {
      printf("[FP] reset FAILED\r\n");
    }
  }
}
#endif

/* ===== LED 心跳 =====
   为什么放主循环而不是定时器中断：
   1) 不跟 TIM2（按键 1ms 时基）抢优先级，也不用改 .ioc；
   2) 更重要的诊断价值——**主循环一旦卡死在某个 while 里，灯就停在某个状态不动**。
      串口卡死时你看不出"是没打印"还是"压根没跑"，但灯不再闪就一目了然。
   500ms 翻转一次 = 一秒一个完整明暗周期，肉眼刚好能看清又不晃眼。
   LED 低电平点亮，具体极性由 Board 层的 Effective_level 负责，这里不用管。 */
static void Led_Heartbeat_Task(void)
{
  static uint32_t t_beat;

  if (Timer_Expired(&t_beat, 500U) != 0U)
  {
    Board_GPIO_Toggle(LED1);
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
  MX_UART4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  MX_UART5_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ADC1 三通道「连续扫描 + 循环 DMA」：三角色共用。
     NODE1 取 PC0/PC1 光照/烟雾，NODE2 取 PC2 按键，都要先校准 + 启动 DMA，
     否则 g_adc_dma_buf 恒 0（电机节点按键会全部失效）。Adc_HwInit() 幂等。 */
  Adc_HwInit();
  Uart_Init();
  printf("Hello, VET6!\r\n");

#if EN_PWM_LIGHT
  PwmLight_Init();          /* PA0 先给 0% 占空比（恒低），避免上电灯闪一下 */
#endif

#if EN_FLASH_CHIP
  if (W25Q16_Init() == 0)
  {
    printf("[FLASH] W25Q16 JEDEC=%06lX\r\n", (unsigned long)W25Q16_JedecId());
  }
  else
  {
    printf("[FLASH] W25Q16 not found (JEDEC=%06lX)\r\n", (unsigned long)W25Q16_JedecId());
  }
#endif

#if EN_ETH_CHIP
  if (W5500_Init() == 0)
  {
    printf("[ETH] W5500 VERSION=%02X\r\n", (unsigned)W5500_Version());
  }
  else
  {
    printf("[ETH] W5500 not found (VERSION=%02X)\r\n", (unsigned)W5500_Version());
  }
#endif

#if EN_I2C_RTC
  I2C2_Init();
  {
    uint8_t found[8];
    uint8_t n = I2C2_Scan(found, sizeof(found));
    printf("[I2C2] %u device(s):", (unsigned)n);
    for (uint8_t i = 0; i < n && i < sizeof(found); i++)
    {
      printf(" 0x%02X", (unsigned)found[i]);
    }
    printf("\r\n");
  }
  {
    RX8010_Time rtc;
    if (RX8010_Init() == 0 && RX8010_Read(&rtc) == 0)
    {
      printf("[RTC] 20%02u-%02u-%02u %02u:%02u:%02u wd=%u\r\n",
             (unsigned)rtc.year, (unsigned)rtc.month, (unsigned)rtc.day,
             (unsigned)rtc.hour, (unsigned)rtc.minute, (unsigned)rtc.second,
             (unsigned)rtc.weekday);
    }
    else
    {
      printf("[RTC] RX8010 not found\r\n");
    }
  }
#endif

#if EN_LCD
  LCD_Init();
  LCD_FillRect(0, 0, 16, 16, LCD_RED);
  printf("[LCD] ILI9341 init done (16x16 red test block)\r\n");
#endif

#if EN_CAN
  if (CAN_Init() == 0)
  {
    printf("[CAN] 500kbps @ PD0/PD1 ready\r\n");
  }
  else
  {
    printf("[CAN] init failed\r\n");
  }
#endif

#if EN_IMU
  {
    int imu = Icm_Init();      /* 内部会 I2C2_Init()，与 RTC 共用总线 */

    if (imu == 0)
    {
      printf("[IMU] %s\r\n", Icm_Info());
    }
    else
    {
      printf("[IMU] not found (%d) %s\r\n", imu, Icm_Info());
    }
  }
#endif

  /* TIM2 1ms 中断是按键状态机的基准，独立于 EN_KEY_ADC 启动：
     以前它被 EN_KEY_ADC 包着，开关一关 Key_Tick 就永远不跑。 */
  HAL_TIM_Base_Start_IT(&htim2);

#if EN_KEY_ADC
  Adc_Knob_Init();
#endif

#if EN_BUZZER
  Buzzer_Init();
  printf("[APP] buzzer(PC9) ready\r\n");
#endif

#if EN_RFID
  (void)RC522_Init();
#endif

#if EN_FLASH_PARAM
  (void)FlashParam_Init();
  FlashParam_Print();
#endif


  /* 波特率自检：一眼看出 .ioc 有没有重新 Generate Code。
     VET6：debug=USART1、4G=UART4(115200)、485=UART5(9600)、LoRa/ZigBee=USART3(115200)、WiFi/BLE=USART2(115200)。
     这里要是还是老值/老端口，说明 CubeMX 没重新生成，通讯必然不通/乱码。 */
  printf("[UART] debug(USART1)=%u 4g(UART4)=%u rs485(UART5)=%u lora(USART3)=%u wifi(USART2)=%u\r\n",
         (unsigned)huart1.Init.BaudRate,
         (unsigned)huart4.Init.BaudRate,
         (unsigned)huart5.Init.BaudRate,
         (unsigned)huart3.Init.BaudRate,
         (unsigned)huart2.Init.BaudRate);
  printf("[ROLE] %s\r\n", Role_Name());

  /* Modbus 上电自检：暂时屏蔽——当前没接温湿度传感器，自检结果和后续
     超时日志都是噪音，干扰蜂鸣器/电机/第五键的验收。接回传感器后恢复本节。 */
#if 0
  {
    int mb_ret = Modbus_SelfTest();

    printf("[MB] selftest %s (%d)\r\n", (mb_ret == 0) ? "PASS" : "FAIL", mb_ret);
  }
#endif

#if EN_4G_LORA_485
  LoRa_Init();
  Ml307_Init();
#endif

  /* 槽位调度：先把三条串口的 owner 立好（USART3=LoRa、UART4=4G、USART2=空），
     并把选通/复位脚打到确定初值，再让角色层去初始化真正占着串口的模块。 */
  RadioLink_Init();

  /* 角色层：按 APP_ROLE_* 决定初始化哪些模块。
     采集节点 = ADC 传感器 + 温湿度/继电器 + LoRa255；
     电机节点 = 0xFA 步进电机 + ADC 按键 + LoRa255；
     网关     = LoRa255 收节点数据 + 4G/MQTT 上云。 */
  Role_Init();

#if EN_CLI
  Cli_Init();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Led_Heartbeat_Task(); /* 常驻：LED1 每 500ms 翻转，板子活着的肉眼信号 */

    /* 角色任务：采集/上报/转发/电机控制，内部全非阻塞 */
    Role_Task();

    /* 串口槽位：推进切换时序 + 驱动当前 owner（WiFi/BLE/ZigBee/NB 的 AT 状态机） */
    RadioLink_Task();

#if EN_KEY_ADC
    Adc_Knob_Task();

    /* ADC 矩阵按键(PC2)：Adc_Knob_KeyScan 是电平语义，这里做边沿，
       按下/松开各打一行，方便没有屏幕时验证分档（档位 1~4，0=没按）。 */
    {
      static uint8_t s_last_key;
      uint8_t k = Adc_Knob_KeyScan();

      if (k != s_last_key)
      {
        if (k != 0U)
        {
          printf("[ADCKEY] key=%u\r\n", (unsigned)k);
        }
        s_last_key = k;
      }
    }
#endif
#if EN_RFID
    RC522_Task();
#endif
#if EN_IMU
    Icm_Task();               /* 20ms 采样一次，14 字节突发读 */
#endif
#if EN_FLASH_PARAM
    /* 按键测试暂关：练手板 KEY_2=PC13 是板载 LED，长按会被误触发
       （上次日志里那条莫名的 "reset to default ok" 就是它）。
       掉电保存改由命令台 `fp set` 验证，不依赖按键。 */
#if 0
    FlashParam_Test();
#endif
#endif
#if EN_BUZZER
    Buzzer_Task();
#endif

#if EN_4G_LORA_485
    Modbus_Poll();
    LoRa_Task();
    Ml307_Task();
#endif
#if EN_CLI
    Cli_Task();
#endif

    /* 每 5s 的体检行暂时整块屏蔽（2026-12-09 21:38）：
       LoRa 关掉后 tx/rx 恒为 0，Modbus 也没接传感器，这行全是 0、纯噪音。
       恢复：去掉下面的 #if 0 / #endif，并按需补回 mb 字段。 */
#if 0
    {
      static uint32_t t_stat;
      if (Timer_Expired(&t_stat, 5000U))
      {
        printf("[STAT] lora tx=%lu rx=%lu\r\n",
               (unsigned long)LoRa_TxCount(),
               (unsigned long)LoRa_RxCount());
      }
    }
#endif

    Board_Watchdog_Feed();  /* 喂狗放最后：这一圈所有任务都跑完才算"活着" */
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
/* 1ms 周期回调：只有 TIM2 触发时才喂给按键状态机。
   Key_Tick 内部 20 分频 -> 每 20ms 扫一次键，消抖和单击/双击/长按计时都基于这个 1ms 基准。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM2)
  {
    Key_Tick();
  }
}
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
