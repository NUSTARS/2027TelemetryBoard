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
#include <stdio.h>
#include "usbd_cdc_if.h" //enables USB virtual COM serial communication 
#include "sx126x_hal_stm32.h"
#include "sx126x.h"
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
SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
sx126x_ctx_t context = {
  .spi = &hspi1,
  .nss_port = RF_NSS_GPIO_Port,
  .nss_pin = RF_NSS_Pin,
  .busy_port = RF_BUSY_GPIO_Port,
  .busy_pin = RF_BUSY_Pin,
  .reset_port = RF_RESET_GPIO_Port,
  .reset_pin = RF_RESET_Pin,
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
    uint32_t start = HAL_GetTick();
    while (CDC_Transmit_FS((uint8_t *)ptr, len) == USBD_BUSY) {
        if (HAL_GetTick() - start > 10) break;
    }
    return len;
}

typedef enum {
  RECEIVING = 0,
  TRANSMITTING,
} transceiver_mode_t;

transceiver_mode_t t = TRANSMITTING;

static int wait_busy(const sx126x_ctx_t *c)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GPIO_ReadPin(c->busy_port, c->busy_pin) == GPIO_PIN_SET) {
        if (HAL_GetTick() - t0 > 100) { printf("BUSY timeout\r\n"); return -1; }
    }
    return 0;
}
static inline void nss_low(const sx126x_ctx_t* c)  { HAL_GPIO_WritePin(c->nss_port, c->nss_pin, GPIO_PIN_RESET); }
static inline void nss_high(const sx126x_ctx_t* c) { HAL_GPIO_WritePin(c->nss_port, c->nss_pin, GPIO_PIN_SET); }

/* Run after every reset: power the TCXO from DIO3, clear old errors, recalibrate */
static void radio_setup_tcxo(const sx126x_ctx_t *c)
{
    const uint8_t set_tcxo[]     = {0x97, 0x02, 0x00, 0x01, 0x40};  // 1.8 V, 5 ms delay
    const uint8_t clear_errors[] = {0x07, 0x00, 0x00};              // ClearDeviceErrors
    const uint8_t calibrate[]    = {0x89, 0x7F};                    // Calibrate all blocks

    wait_busy(c); nss_low(c); HAL_SPI_Transmit(c->spi, set_tcxo,     sizeof(set_tcxo),     100); nss_high(c);
    wait_busy(c); nss_low(c); HAL_SPI_Transmit(c->spi, clear_errors, sizeof(clear_errors), 100); nss_high(c);
    wait_busy(c); nss_low(c); HAL_SPI_Transmit(c->spi, calibrate,    sizeof(calibrate),    100); nss_high(c);
    wait_busy(c);   // calibration keeps BUSY high for a few ms
}

// test low level SPI using stm32's HAL and hadnling nss/busy manually
static void test_low_level_SPI(const sx126x_ctx_t *c)
{
  printf("Starting low level SPI test\r\n");
  printf("Status should start 0x22 (standby) go to 0x52 (rx) then go back to 0x22 (standby)\r\n");
 //reset chip
  nss_high(c); 
  HAL_GPIO_WritePin(c->reset_port, c->reset_pin, GPIO_PIN_RESET);
  HAL_Delay(2);   // datasheet: hold NRESET low > 100 us
  HAL_GPIO_WritePin(c->reset_port, c->reset_pin, GPIO_PIN_SET);
  wait_busy(c);

  //set up TCXO
  radio_setup_tcxo(&c);

  //read state
  uint8_t op_code = 0xC0; //op code for read state
  uint8_t TxData = 0x00; //send nothing
  uint8_t RxData;

  wait_busy(c);
  nss_low(c);
  HAL_SPI_Transmit(c->spi, &op_code, sizeof(op_code), 100);
  HAL_SPI_TransmitReceive(c->spi, &TxData, &RxData, sizeof(TxData), 100);
  nss_high(c);
  
  //print state
  printf("current status is: 0x%02X\r\n", RxData); 
  // getting 0x2A which is 0010 1010 so stby_RC failure to execute
  // after setting up TCXO, I'm getting 0x22 which is 0010 0010, meaning stby_RC 
  
  //check which error
  op_code = 0x17; //op code for error checking
  uint8_t tx[4] = {0x17, 0x00, 0x00, 0x00};
  uint8_t rx[4] = {0};
  wait_busy(c);
  nss_low(c);
  HAL_SPI_TransmitReceive(c->spi, tx, rx, sizeof(tx), 100);
  nss_high(c);
  printf("rx: %02X %02X %02X %02X\r\n", rx[0], rx[1], rx[2], rx[3]);
  // getting AA AA 00 20
  // 10101010 10101010 00000000 00100000
  // same status of 2 (ignore reserved bits) failing because XOSC is not starting
  // because DIO3 needs to be set to power on the TCXO
  //after TCXO am getting A2 A2 00 00
  // 10100010 10100010 0000 0000 no errors!


  //set sx1262 to lora and set frequency to 915 MHz
  const uint8_t set_pkt_lora[] = {0x8A, 0x01};                    // LoRa
  const uint8_t set_freq[]     = {0x86, 0x39, 0x30, 0x00, 0x00};  // 915 MHz: use your band
  wait_busy(c); nss_low(c); HAL_SPI_Transmit(c->spi, set_pkt_lora, sizeof(set_pkt_lora), 100); nss_high(c);
  wait_busy(c); nss_low(c); HAL_SPI_Transmit(c->spi, set_freq,     sizeof(set_freq),     100); nss_high(c);
  
  // set state to rx continous
  op_code = 0x82;
  uint8_t timeout_bytes[3]= {0xFF, 0xFF, 0xFF};
  wait_busy(c);
  nss_low(c);
  HAL_SPI_Transmit(c->spi, &op_code, sizeof(op_code), 100);
  HAL_SPI_Transmit(c->spi, timeout_bytes, sizeof(timeout_bytes), 100);
  nss_high(c);

  //read state
  op_code = 0xC0; //op code for read state
  TxData = 0x00; //send nothing
  
  wait_busy(c);
  nss_low(c);
  HAL_SPI_Transmit(c->spi, &op_code, sizeof(op_code), 100);
  HAL_SPI_TransmitReceive(c->spi, &TxData, &RxData, sizeof(TxData), 100);
  nss_high(c);

  
  //print state
  printf("current status is: 0x%02X\r\n", RxData); 
  // am getting 0x52 which is 0101 0010 meaning in rx and no packet yet
  // great news!! 

  // then reset chip again, then read state, should be back in standby
  //reset chip
  nss_high(c); // why this?
  HAL_GPIO_WritePin(c->reset_port, c->reset_pin, GPIO_PIN_RESET);
  HAL_Delay(2);   // datasheet: hold NRESET low > 100 us
  HAL_GPIO_WritePin(c->reset_port, c->reset_pin, GPIO_PIN_SET);
  wait_busy(c);  // let it boot; BUSY goes low when it reaches STDBY_RC

  //set up TCXO
  radio_setup_tcxo(&c);

  //read state
  op_code = 0xC0; //op code for read state
  TxData = 0x00; //send nothing
  wait_busy(c);
  nss_low(c);
  HAL_SPI_Transmit(c->spi, &op_code, sizeof(op_code), 100);
  HAL_SPI_TransmitReceive(c->spi, &TxData, &RxData, sizeof(TxData), 100);
  nss_high(c);
  
  //print state
  printf("current status is: 0x%02X\r\n", RxData); 
  // is back to 0x22 so great news, SPI is working well.
  printf("low level SPI test done\r\n");

  // clean up this function eventually, and make the function automatically output its own result
  // i.e have it return if the test passed or not rather than just printing hex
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
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  uint32_t last = HAL_GetTick();
  // if (t == RECEIVING) {
  //   SetRx()
  // }
  const sx126x_ctx_t* c = &context;
  HAL_Delay(2000);

  test_low_level_SPI(&context);
  /* USER CODE END 2 */


  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // if (t == TRANSMITTING) {
    //   printf("currently in transmitting mode %lu\r\n", HAL_GetTick());
    //   HAL_SP
    // }

    // else if (t == RECEIVING) {
    // }
    if (HAL_GetTick() - last >= 500) {
      HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
      last += 500;
    }

    //delay main loop for 10 seconds for readability
    HAL_Delay(1000);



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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, RXEN_Pin|TXEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RF_NSS_GPIO_Port, RF_NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RF_RESET_GPIO_Port, RF_RESET_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RXEN_Pin TXEN_Pin RF_NSS_Pin */
  GPIO_InitStruct.Pin = RXEN_Pin|TXEN_Pin|RF_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO1_IRQ_Pin */
  GPIO_InitStruct.Pin = DIO1_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(DIO1_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RF_BUSY_Pin */
  GPIO_InitStruct.Pin = RF_BUSY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(RF_BUSY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RF_RESET_Pin */
  GPIO_InitStruct.Pin = RF_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RF_RESET_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
