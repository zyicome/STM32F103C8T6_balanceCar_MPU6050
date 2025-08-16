#include "basicMath.hpp"

float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i>>1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

float constrain(float value, float min, float max)
{
    if (value < min)
    {
        return min;
    }
    else if (value > max)
    {
        return max;
    }
    return value;
}

float normalizeAngleFrom0To2PI(float angle)
{
    //将角度限制在0-2PI之间
    float normalized_angle = fmod(angle, 2 * M_PI);
    if (normalized_angle < 0) {
        normalized_angle += 2 * M_PI;
    }
    return normalized_angle;
}

float normalizeAngleFrom_PIToPI(float angle)
{
    //将角度限制在-PI到PI之间
    float normalized_angle = fmod(angle + M_PI, 2 * M_PI) - M_PI;
    return normalized_angle;
}

void delayUS(uint32_t us)
{
    uint32_t ticts, told, tnow, tcnt = 0;
    uint32_t reload = SysTick->LOAD; // 获取SysTick的重载值
    ticts = us * (SYSTEM_CLOCK / 1000000); // 将微秒转换为SysTick计数值
    told = SysTick->VAL; // 获取当前SysTick计数值
    while(1)
    {
        tnow = SysTick->VAL; // 获取当前SysTick计数值
        if(tnow <= told) // 如果当前计数值小于上次计数值
        {
            tcnt += told - tnow; // 计算经过的时间
        }
        else // 如果当前计数值大于等于上次计数值
        {
            tcnt += reload - tnow + told; // 计算经过的时间
        }
        told = tnow; // 更新上次计数值为当前计数值
        if(tcnt >= ticts) // 如果经过的时间大于等于目标时间
        {
            break; // 退出循环
        }
    }
}