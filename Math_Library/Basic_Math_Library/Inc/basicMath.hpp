#ifndef BASIC_MATH_HPP
#define BASIC_MATH_HPP

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif // !M_PI

#define SYSTEM_CLOCK 72000000 //系统时钟频率为72MHz
#define SYSTICK_RELOAD_VALUE (SYSTEM_CLOCK / 1000 - 1) //SysTick重装载值为系统时钟频率除以1000，表示1毫秒
#define SYSTICK_CLK_SOURCE SYSTICK_CLKSOURCE_HCLK //SysTick时钟源为HCLK

extern "C" {
    #include "math.h"
    #include "stm32f103xb.h"
}

float invSqrt(float x); //快速求平方根的倒数
float constrain(float value, float min, float max);

float normalizeAngleFrom0To2PI(float angle); //将角度限制在0-2PI之间
float normalizeAngleFrom_PIToPI(float angle); //将角度限制在-PI-PI之间

void delayUS(uint32_t us); //微秒级延时函数

#endif // BASIC_MATH_HPP