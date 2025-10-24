/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32f4xx_hal.h"
#include "stdio.h"
#include "stdbool.h"
#include "arm_math.h"
#include "arm_const_structs.h"
#include "lcd.h"
#include "FOC.h"
#include "AS5600.h"
#include "AS5047.h"
#include "Filter.h"
#include "led.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 定义编码器类型
#define ENCODER_AS5600   0
#define ENCODER_AS5047   1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
struct MovingAverageFilter vol_avg_filter;
struct MovingAverageFilter temp1_avg_filter;
struct MovingAverageFilter temp2_avg_filter;

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint16_t Pre_d, Comp_d, Duty;
uint16_t TFT_ADC_value; 			// TFT屏幕的ADC转换值
float32_t TFT_Real_value; 			// TFT滑动变阻器实际电压值

uint16_t Voltage_ADC_value;			// 电源的ADC转换值
float32_t Voltage_Real_value; 		// 电源的实际电压值

uint16_t Temp1_ADC_value;			// 温度的ADC转换值
uint16_t Temp2_ADC_value;
float32_t Temp1_Vol_value;			// 温度的实际电压值
float32_t Temp2_Vol_value;
float32_t R1_ntc;					// NTC值
float32_t R2_ntc;
float32_t temperature1;				// 温度的实际值
float32_t temperature2;

uint8_t powerMode = 1;				// 电源供电模式
uint8_t S0_Angle = 0;				// 舵机角度
uint8_t S1_Angle = 0;

uint8_t rx_buffer[50];				// 串口缓存
uint8_t rx_len;						// 串口数据长度

// 编码器选择变量
uint8_t M0_EncoderType = ENCODER_AS5047;  // 默认使用AS5600
uint8_t M1_EncoderType = ENCODER_AS5600;  // 默认使用AS5047
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_CAN1_Init();
  MX_USART1_UART_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_SPI1_Init();
  MX_SPI3_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
//  DWT_Init();
  Start();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	// 根据编码器类型打印对应的速度值
	if (M0_EncoderType == ENCODER_AS5600 && M1_EncoderType == ENCODER_AS5600) {
		// 两个都是AS5600
		printf("%.3f, %.3f, %.3f, %.3f\n", M0_Vels.velocityTar, Sensor0.velocity * (60.0f / (2 * PI)),
										M1_Vels.velocityTar, Sensor1.velocity * (60.0f / (2 * PI)));
	} else if (M0_EncoderType == ENCODER_AS5047 && M1_EncoderType == ENCODER_AS5047) {
		// 两个都是AS5047
		printf("%.3f, %.3f, %.3f, %.3f\n", M0_Vels.velocityTar, Sensor2.velocity * (60.0f / (2 * PI)),
										M1_Vels.velocityTar, Sensor3.velocity * (60.0f / (2 * PI)));
	} else {
		// 混合情况
		float32_t M0_velocity = (M0_EncoderType == ENCODER_AS5600) ? Sensor0.velocity : Sensor2.velocity;
		float32_t M1_velocity = (M1_EncoderType == ENCODER_AS5600) ? Sensor1.velocity : Sensor3.velocity;
		printf("%.3f, %.3f, %.3f, %.3f\n", M0_Vels.velocityTar, M0_velocity * (60.0f / (2 * PI)),
										M1_Vels.velocityTar, M1_velocity * (60.0f / (2 * PI)));
	}

//	printf("%.3f, %.3f, %.3f, %.3f, %.3f\n", M1_Curs.ialpha, M1_Curs.ibeta, M1_Curs.id, M1_Curs.iq, zero);
//	printf("%.3f, %.3f, %.3f, %.3f\n", M0_Curs.iqr, M0_Curs.iq, M0_Curs.idr, M0_Curs.id);
//	printf("%.3f, %.3f, %.3f, %.3f\n", M0_Vels.velocityTar, Sensor0.velocity * (60.0f / (2 * PI)), M0_Curs.iqr, M0_Curs.iq);
//	printf("%.3f, %.3f, %.3f, %.3f\n", M1_Curs.iu, M1_Curs.iv, M1_Curs.iw, zero);
//	printf("%.3f, %.3f, %.3f, %.3f\n", TFT_Real_value, Voltage_Real_value, temperature1, temperature2);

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
uint8_t count1 = 0;
uint8_t count2 = 1;
uint8_t count3 = 0;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM4)
	{
		/* 计算TFT分压电阻电压值 */
		TFT_ADC_value = Read_ADC_Value(&hadc2, ADC_CHANNEL_0);  // 调用函数触发ADC
		TFT_Real_value = TFT_ADC_value * (3.3f / 4096);  		// 计算实际电压
		Duty = TFT_Real_value * (100 / 3.3f);					// 计算占空比
		Comp_d = Pre_d * Duty / 100;
		
		/* 设置比较值 */
		if (__HAL_TIM_GET_COMPARE(&htim4, TIM_CHANNEL_1) != Comp_d)
		{
			__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, Comp_d);
		}
		static uint8_t i = 0;
		if (i == 9)
		{
			ADC_dispose();
			i = 0;
			/* 计算电源电压值 */
			Voltage_ADC_value = Read_ADC_Value(&hadc1, ADC_CHANNEL_1);			// 调用函数触发ADC
			Voltage_ADC_value = MovingAvg_Update(&vol_avg_filter, Voltage_ADC_value);
			Voltage_Real_value = Voltage_ADC_value  * (3.3f / 4096) * 11.3f;	// 计算实际电压
			
			/* 计算热敏电阻值 */		
			Temp1_ADC_value = adcValue.value1;
			Temp2_ADC_value = adcValue.value2;
			Temp1_Vol_value = Temp1_ADC_value  * (3.3f / 4096);
			Temp2_Vol_value = Temp2_ADC_value  * (3.3f / 4096);
			R1_ntc = (3.3f * 3.0f / Temp1_Vol_value) - 1;
			R2_ntc = (3.3f * 3.0f / Temp2_Vol_value) - 1;
			temperature1 = R_ntc_to_temperature(R1_ntc, 0.0f, 60.0f, 1.0f);
			temperature2 = R_ntc_to_temperature(R2_ntc, 0.0f, 60.0f, 1.0f);
			temperature1 = MovingAvg_Update(&temp1_avg_filter, temperature1);
			temperature2 = MovingAvg_Update(&temp2_avg_filter, temperature2);
		}
		i++;
	}
	if (htim->Instance == TIM6)
	{
		count1++;
		if (count1 == 6)
		{
			count1 = 0;
			LCD_Show_Vol_Num(Voltage_Real_value);
			LCD_Show_Servo_Angle(S0_Angle, S1_Angle);
			LCD_Show_Poewr_Num(powerMode);
			LCD_Show_Temperature_Num(temperature1, temperature2);
		}

		LCD_Show_Motor_Mode(M0.mode, M1.mode);
		
		// 根据编码器类型显示对应的速度值
		float32_t M0_velocity = (M0_EncoderType == ENCODER_AS5600) ? Sensor0.velocity : Sensor2.velocity;
		float32_t M1_velocity = (M1_EncoderType == ENCODER_AS5600) ? Sensor1.velocity : Sensor3.velocity;
		
		LCD_Show_Motor_Vel(M0_velocity * (60.0f / (2 * PI)), M1_velocity * (60.0f / (2 * PI)));
		LCD_Show_Servo_Angle(S0_Angle, S1_Angle);	
	}
	if (htim->Instance == TIM7)
	{
		Update_LED_State();
	}
}

void Start(void)
{
	Motor_TIM18_Init();
	LCD_TIM4_Init();
	LCD_Init();
	Pre_d = __HAL_TIM_GET_AUTORELOAD(&htim4);
	LCD_Clear(BLACK);
	HAL_Delay(100);
	LCD_Show_O1();
	HAL_Delay(100);
	
	// 根据选择初始化对应编码器
	if (M0_EncoderType == ENCODER_AS5600 && M1_EncoderType == ENCODER_AS5600)
	{
		// 初始化AS5600编码器
		AS5600_Init();
		I2C1_AS5600_GetAngle();
		I2C2_AS5600_GetAngle();
	} else if (M0_EncoderType == ENCODER_AS5047 && M1_EncoderType == ENCODER_AS5047)
	{
		// 初始化AS5047编码器
		AS5047P_Init();
	} else {
		// 混合使用编码器的情况
		if (M0_EncoderType == ENCODER_AS5600)
		{
			AS5600_Init();
			I2C1_AS5600_GetAngle();
		} else {
			AS5047P_Init();
		}
		
		if (M1_EncoderType == ENCODER_AS5600)
		{
			if (M0_EncoderType != ENCODER_AS5600)
			{
				AS5600_Init(); // 如果M0没有初始化AS5600，则需要初始化
			}
			I2C2_AS5600_GetAngle();
		}
	}
	
	LCD_Show_O2();
	HAL_Delay(100);
	MovingAvg_Init(&vol_avg_filter, 5);
	MovingAvg_Init(&temp1_avg_filter, 20);
	MovingAvg_Init(&temp2_avg_filter, 20);
	LCD_Show_O3();
	HAL_Delay(100);
	HAL_ADC_Start_IT(&hadc1);
	LCD_Show_O4();
	HAL_Delay(100);

	HAL_ADC_Start_IT(&hadc2);
	HAL_Delay(100);
	LCD_Show_O5();

	FOC_Init();
	LCD_Show_O6();
	HAL_Delay(10);
	LCD_Show_O7();
	HAL_Delay(800);
	LCD_Show_BG();
	
	LCD_Show_Poewr_Num(Voltage_Real_value);
	LCD_Show_Temperature_Num(temperature1, temperature2);
	LCD_Show_Vol_Num(Voltage_Real_value);
	LCD_Show_Motor_Mode(M0.mode, M1.mode);
	
	LCD_Show_Motor_Vel(0.0f, 0.0f);
	LCD_Show_Servo_Angle(S0_Angle, S1_Angle);
	Other_TIM26_Init();
	TIM7_Init();

	HAL_ADCEx_InjectedStart(&hadc1);
	HAL_ADC_Start_IT(&hadc1);
	HAL_ADCEx_InjectedStart(&hadc2);
	HAL_ADC_Start_IT(&hadc2);
	HAL_ADC_Start_DMA(&hadc3, (uint32_t *)adcData, 2);
	
	__HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOC);
	__HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
	__HAL_ADC_ENABLE_IT(&hadc2, ADC_IT_JEOC);
	__HAL_TIM_ENABLE_IT(&htim8, TIM_IT_BREAK);
}

// 基于DWT的微秒级延时
void DWT_Init(void)
{
	if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk))
	{
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CYCCNT = 0;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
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

#ifdef  USE_FULL_ASSERT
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
