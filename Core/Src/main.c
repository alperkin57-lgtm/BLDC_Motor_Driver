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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h" // USB Virtual COM Port gÃ¶nderim fonksiyonu iÃ§in
#include "tsc1641.h"     // YENİ: I2C Sensör kütüphanesini dahil ettik
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */


// RPM Hesaplama değişkenleri
uint16_t prev_timer_val = 0;
uint32_t filtered_delta_t = 0;
uint16_t motor_rpm = 0;
uint8_t rpm_timeout_counter = 0; // YENİ: Motor durduğunda RPM'i sıfırlamak için

// Kendi motorunuzun kutup Ã§ifti (Pole Pairs) sayÄ±sÄ±nÄ± buraya yazÄ±n!
// Ã–rn: Hoverboard motorlarÄ± genelde 15'tir, kÃ¼Ã§Ã¼k dron motorlarÄ± 7'dir.
uint8_t POLE_PAIRS = 15;

int16_t voltages[3];
int16_t currents[3];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
void Hall_Sensor_Init(void);
uint8_t Read_Hall_State(void);
void Motor_Commutate(uint8_t duty); // Parametre eklendi
uint8_t Read_Throttle_ADC(void);    // Yeni ADC okuma fonksiyonumuz
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t current_duty = 0;



// Ham veri paketi yapÄ±sÄ± (Padding/BoÅŸluk oluÅŸmamasÄ± iÃ§in "packed" kullanÄ±yoruz)
typedef struct __attribute__((packed)) {
	uint16_t header; // Senkronizasyon baÅŸlÄ±ÄŸÄ± (0x55AA)
	uint8_t duty;    // 1 Byte
	uint16_t rpm;    // 2 Byte
	uint8_t state;   // 1 Byte
	int16_t main_v;
	int16_t b_v;
	int16_t c_v;
	int16_t main_c;
	int16_t b_c;
	int16_t c_c;
	int16_t a_c;
} MotorPacket;

MotorPacket tx_packet; // Paket nesnemizi oluÅŸturduk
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
	MX_ADC1_Init();
	MX_I2C1_Init();
	MX_TIM1_Init();
	MX_USB_DEVICE_Init();
	MX_TIM3_Init();
	MX_TIM2_Init();
	/* USER CODE BEGIN 2 */
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

	Hall_Sensor_Init();

	// Timer 1 (PWM) BaÅŸlat
	TIM1->CR1 |= TIM_CR1_CEN;
	TIM1->BDTR |= TIM_BDTR_MOE;

	// Timer 2 (RPM Kronometresi) BaÅŸlat
	HAL_TIM_Base_Start(&htim2);
	HAL_TIM_Base_Start_IT(&htim3);
	HAL_Delay(1000);
	// I2C Sürücüsünü Başlat (YENİ EKLENDİ)
	TSC1641_Init(&hi2c1, voltages, currents);
	// BaÅŸlangÄ±Ã§ komÃ¼tasyonunu tetikle
	Motor_Commutate(current_duty);
	/* USER CODE END 2 */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */

	// Paket baÅŸlÄ±ÄŸÄ±nÄ± bir kereye mahsus 0x55AA olarak belirliyoruz.
	// (Little-Endian olduÄŸu iÃ§in bellekte 0xAA, 0x55 olarak dizilecek)
	tx_packet.header = 0x55AA;

	while (1)
	{

		current_duty = Read_Throttle_ADC();
		Motor_Commutate(current_duty);

		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */

		//TSC1641_Start_IT_Reading();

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
	PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_USB;
	PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
	PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
	if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void)
{

	/* USER CODE BEGIN ADC1_Init 0 */

	/* USER CODE END ADC1_Init 0 */

	ADC_ChannelConfTypeDef sConfig = {0};

	/* USER CODE BEGIN ADC1_Init 1 */

	/* USER CODE END ADC1_Init 1 */

	/** Common config
	 */
	hadc1.Instance = ADC1;
	hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
	hadc1.Init.ContinuousConvMode = ENABLE;
	hadc1.Init.DiscontinuousConvMode = DISABLE;
	hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	hadc1.Init.NbrOfConversion = 1;
	if (HAL_ADC_Init(&hadc1) != HAL_OK)
	{
		Error_Handler();
	}

	/** Configure Regular Channel
	 */
	sConfig.Channel = ADC_CHANNEL_1;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
	if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN ADC1_Init 2 */

	/* USER CODE END ADC1_Init 2 */

}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void)
{

	/* USER CODE BEGIN I2C1_Init 0 */

	/* USER CODE END I2C1_Init 0 */

	/* USER CODE BEGIN I2C1_Init 1 */

	/* USER CODE END I2C1_Init 1 */
	hi2c1.Instance = I2C1;
	hi2c1.Init.ClockSpeed = 400000;
	hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
	hi2c1.Init.OwnAddress1 = 0;
	hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
	hi2c1.Init.OwnAddress2 = 0;
	hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
	hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN I2C1_Init 2 */

	/* USER CODE END I2C1_Init 2 */

}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void)
{

	/* USER CODE BEGIN TIM1_Init 0 */

	/* USER CODE END TIM1_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};
	TIM_OC_InitTypeDef sConfigOC = {0};
	TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

	/* USER CODE BEGIN TIM1_Init 1 */

	/* USER CODE END TIM1_Init 1 */
	htim1.Instance = TIM1;
	htim1.Init.Prescaler = 31;
	htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim1.Init.Period = 99;
	htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim1.Init.RepetitionCounter = 0;
	htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
	sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
	{
		Error_Handler();
	}
	if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
	{
		Error_Handler();
	}
	sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
	sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
	sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
	sBreakDeadTimeConfig.DeadTime = 20;
	sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
	sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
	sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
	if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM1_Init 2 */

	/* USER CODE END TIM1_Init 2 */
	HAL_TIM_MspPostInit(&htim1);

}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void)
{

	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	/* USER CODE BEGIN TIM2_Init 1 */

	/* USER CODE END TIM2_Init 1 */
	htim2.Instance = TIM2;
	htim2.Init.Prescaler = 71;
	htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim2.Init.Period = 65535;
	htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM2_Init 2 */

	/* USER CODE END TIM2_Init 2 */

}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void)
{

	/* USER CODE BEGIN TIM3_Init 0 */

	/* USER CODE END TIM3_Init 0 */

	TIM_ClockConfigTypeDef sClockSourceConfig = {0};
	TIM_MasterConfigTypeDef sMasterConfig = {0};

	/* USER CODE BEGIN TIM3_Init 1 */

	/* USER CODE END TIM3_Init 1 */
	htim3.Instance = TIM3;
	htim3.Init.Prescaler = 36;
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = 49999;
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
	{
		Error_Handler();
	}
	sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
	if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
	{
		Error_Handler();
	}
	sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
	sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
	if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
	{
		Error_Handler();
	}
	/* USER CODE BEGIN TIM3_Init 2 */

	/* USER CODE END TIM3_Init 2 */

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};
	/* USER CODE BEGIN MX_GPIO_Init_1 */
	/* USER CODE END MX_GPIO_Init_1 */

	/* GPIO Ports Clock Enable */
	__HAL_RCC_GPIOD_CLK_ENABLE();
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();

	/*Configure GPIO pin Output Level */
	HAL_GPIO_WritePin(GPIOA, TEST_LED1_Pin|TEST_LED2_Pin, GPIO_PIN_RESET);

	/*Configure GPIO pins : TEST_LED1_Pin TEST_LED2_Pin */
	GPIO_InitStruct.Pin = TEST_LED1_Pin|TEST_LED2_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	/*Configure GPIO pins : HALL_A_Pin HALL_B_Pin HALL_C_Pin */
	GPIO_InitStruct.Pin = HALL_A_Pin|HALL_B_Pin|HALL_C_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/* EXTI interrupt init*/
	HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

	/* USER CODE BEGIN MX_GPIO_Init_2 */
	/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Timer Kesmesi (50ms'de bir otomatik çalışır)
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	// Eger kesmeyi ureten Timer 3 ise (Telemetri Timer'ı)
	if (htim->Instance == TIM3)
	{
		TSC1641_Start_IT_Reading();

		// YENİ: Motor durduğunda (Hall kesmesi gelmediğinde) RPM'i sıfırlama mantığı
		if (rpm_timeout_counter < 10) {
			rpm_timeout_counter++;
		}
		if (rpm_timeout_counter >= 3) { // ~100-150ms boyunca yeni Hall verisi gelmezse
			motor_rpm = 0;
			filtered_delta_t = 0;
		}

		// Paketi güncelle
		tx_packet.duty = current_duty;
		tx_packet.rpm = motor_rpm;
		tx_packet.state = Read_Hall_State();
		tx_packet.main_v = voltages[0];
		tx_packet.b_v = voltages[1];
		tx_packet.c_v = voltages[2];
		tx_packet.main_c = currents[0];
		tx_packet.b_c = currents[1];
		tx_packet.c_c = currents[2];
		tx_packet.a_c = (-1 * currents[1]) + (-1 * currents[2]);

		// Veriyi gönder (USBD_BUSY kontrolü ile)
		uint8_t result = CDC_Transmit_FS((uint8_t*)&tx_packet, sizeof(tx_packet));

		// Sadece veri başarıyla yola çıktıysa LED'i yak-söndür
		if (result == USBD_OK) {
			HAL_GPIO_TogglePin(TEST_LED1_GPIO_Port, TEST_LED1_Pin);
			HAL_GPIO_TogglePin(TEST_LED2_GPIO_Port, TEST_LED2_Pin);
		}
	}
}


// 1. Init Fonksiyonu (Eskisi gibi kalÄ±yor)
void Hall_Sensor_Init(void) {
	RCC->APB2ENR |= (1 << 3);
	GPIOB->CRH &= ~(0xFFF << 16);
	GPIOB->CRH |= (0x444 << 16);
}

// 2. Hall Okuma Fonksiyonu (Eskisi gibi kalÄ±yor)
uint8_t Read_Hall_State(void) {
	return (GPIOB->IDR >> 12) & 0x07;
}

uint8_t Read_Throttle_ADC(void) {
	uint32_t adc_value = 0;
	uint8_t calculated_duty = 0;

	// ADC'yi baÅŸlat
	HAL_ADC_Start(&hadc1);

	// DÃ¶nÃ¼ÅŸÃ¼mÃ¼n bitmesini bekle (Maksimum 5ms)
	if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) {
		// DeÄŸeri oku (STM32F103'te 12-bit ADC: 0 - 4095 arasÄ± deÄŸer verir)
		adc_value = HAL_ADC_GetValue(&hadc1);

		// 0-4095 aralÄ±ÄŸÄ±nÄ± 0-100 aralÄ±ÄŸÄ±na oranla (Matematiksel eÅŸleÅŸtirme)
		calculated_duty = (adc_value * 80.0F) / 4095.0F;
	}

	// ADC'yi durdur
	HAL_ADC_Stop(&hadc1);

	return calculated_duty;
}

// ====================================================================
// --- YENÄ° OPTÄ°MÄ°ZE MOTOR KOMÃœTASYON KODLARI BURADAN BAÅLIYOR ---
// ====================================================================

#define CCER_CLEAR_MASK ~(TIM_CCER_CC1E | TIM_CCER_CC1NE | \
		TIM_CCER_CC2E | TIM_CCER_CC2NE | \
		TIM_CCER_CC3E | TIM_CCER_CC3NE)

static const uint32_t CCER_LUT[8] = {
		0,
		(TIM_CCER_CC2E | TIM_CCER_CC1E | TIM_CCER_CC1NE),
		(TIM_CCER_CC1E | TIM_CCER_CC3E | TIM_CCER_CC3NE),
		(TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC3NE),
		(TIM_CCER_CC3E | TIM_CCER_CC2E | TIM_CCER_CC2NE),
		(TIM_CCER_CC3E | TIM_CCER_CC1E | TIM_CCER_CC1NE),
		(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC2NE),
		0
};

// High-Side (PWM Basılacak Kanallar)
static volatile uint32_t* const CCR_LUT[8] = {
		&TIM1->CCR1, &TIM1->CCR2, &TIM1->CCR1, &TIM1->CCR2,
		&TIM1->CCR3, &TIM1->CCR3, &TIM1->CCR1, &TIM1->CCR1
};

// Low-Side (GND'ye Çekilecek Kanallar) - Akım kesintilerini ve Ground Bounce'u önler
static volatile uint32_t* const CCR_LOW_LUT[8] = {
		&TIM1->CCR1, &TIM1->CCR1, &TIM1->CCR3, &TIM1->CCR3,
		&TIM1->CCR2, &TIM1->CCR1, &TIM1->CCR2, &TIM1->CCR1
};

void Motor_Commutate(uint8_t duty) {
	if (duty > 99) {
		duty = 99;
	}
	uint8_t state = Read_Hall_State();

	// İlgili kanallara direkt atama yapılır, PWM anlık olarak sıfıra düşürülmez.
	*(CCR_LUT[state]) = duty;
	*(CCR_LOW_LUT[state]) = 0;

	TIM1->CCER = (TIM1->CCER & CCER_CLEAR_MASK) | CCER_LUT[state];
}


void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == HALL_A_Pin || GPIO_Pin == HALL_B_Pin || GPIO_Pin == HALL_C_Pin)
	{
		// 1. Komütasyonu yap
		Motor_Commutate(current_duty);

		// 2. Timeout sayacını sıfırla
		rpm_timeout_counter = 0;

		// 3. RPM Hesaplama
		uint16_t current_timer_val = __HAL_TIM_GET_COUNTER(&htim2);
		uint16_t delta_t;

		if(current_timer_val >= prev_timer_val) {
			delta_t = current_timer_val - prev_timer_val;
		} else {
			delta_t = (0xFFFF - prev_timer_val) + current_timer_val;
		}

		// YENİ: Parazit / Sıçrama (Bounce) Koruması!
		// Eğer 400 mikrosaniyeden daha kısa sürede yeni bir tetikleme geldiyse bu gürültüdür.
		if (delta_t < 400) {
			return; // İşleme katmadan direkt çık (prev_timer_val'i güncellemeyiz ki asıl süreyi kaybetmeyelim)
		}

		// Gerçek bir adım olduğu kesinleştiğine göre son zamanı güncelle
		prev_timer_val = current_timer_val;

		// RPM Filtreleme ve Hesaplama
		if (filtered_delta_t == 0) {
			filtered_delta_t = delta_t;
		} else {
			filtered_delta_t = (filtered_delta_t * 3 + delta_t) / 4;
		}

		if (filtered_delta_t > 0) {
			motor_rpm = 10000000 / (POLE_PAIRS * filtered_delta_t);
		}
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
