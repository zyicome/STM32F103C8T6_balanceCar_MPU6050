#ifndef __CXXMAIN_H
#define __CXXMAIN_H

//C++ includes
/* USER CODE BEGIN EC */
#include "BLDCMotor.hpp"
#include "SerialPlot.hpp"
#include "PS2.hpp"
#include "ADC.hpp"
#include "JY60.hpp"
#include "MPU6050.hpp"
/* USER CODE END EC */

extern "C" {

#include "main.h"
#include <cstdint>
#include <cstring>
//C includes
/* USER CODE BEGIN EC */

/* USER CODE END EC */

void SystemClock_Config(void);
//function prototypes
/* USER CODE BEGIN EC */
void MX_GPIO_Init(void);
void MX_DMA_Init(void);
void MX_TIM1_Init(void);
void MX_I2C1_Init(void);
void MX_USART1_UART_Init(void);
void MX_SPI1_Init(void);
void MX_TIM2_Init(void);
void MX_TIM3_Init(void);
void MX_I2C2_Init(void);
void MX_ADC1_Init(void);
void MX_TIM4_Init(void);
/* USER CODE END EC */

}

#endif /* __MAIN_H */