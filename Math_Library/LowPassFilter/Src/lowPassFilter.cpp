#include "lowPassFilter.hpp"

LowPassFilter::LowPassFilter()
{
    this->alpha_ = 0.5f; // 默认值
    this->TS_ = 0.01f; // 默认值
    this->last_output_ = 0.0f;
    this->filter_last_time_ms_ = HAL_GetTick(); // 获取当前时间
}

void LowPassFilter::setTS(float TS)
{
    this->TS_ = TS;
}

float LowPassFilter::filter(float input)
{
    //以stm32HAL库为例
    unsigned long filter_now_ms = HAL_GetTick(); // 获取当前时间

    //计算当前每次的运行间隔时间
    float filter_dt = (filter_now_ms - filter_last_time_ms_) / 1000.0f; // 转换为秒

    if(filter_dt <= 0) // 防止dt为负数或过大
    {
        filter_dt = 0.001f; // 设置一个默认值
    }
    else if(filter_dt > 0.3f)
    {
        last_output_ = input;
        filter_last_time_ms_ = filter_now_ms; // 更新上次时间
        return input;
    }
    // 计算低通滤波器输出
    alpha_ = TS_ / (TS_ + filter_dt);
    float output = this->alpha_ * this->last_output_ + (1.0f- this->alpha_) * input;
    this->last_output_ = output; // 更新上次输出
    this->filter_last_time_ms_ = filter_now_ms; // 更新上次时间

    return output; // 返回低通滤波器输出
}