#include "ADC.hpp"

ADC::ADC()
{
    // 初始化ADC通道值数组
    for (int i = 0; i < ADC_CHANNEL_MAX_COUNT; i++)
    {
        adc_value[i] = 0;
    }
    adc_resolution_ = ADC_RESOLUTION; // 设置ADC分辨率
    adc_vref_ = ADC_VREF; // 设置ADC参考电压
}

int ADC::initADC(ADC_HandleTypeDef *hadc, int channel_count)
{
    if (channel_count > ADC_CHANNEL_MAX_COUNT || channel_count <= 0)
    {
        return ADC_ERROR; // 通道数量不合法
    }
    
    hadc_ = hadc; // 设置ADC句柄
    adc_channel_count = channel_count; // 设置ADC通道数量
    
    return ADC_OK; // 初始化成功
}

int ADC::setParameters(int resolution, float vref)
{
    if (resolution <= 0 || vref <= 0.0f)
    {
        return ADC_ERROR; // 分辨率或参考电压不合法
    }
    
    adc_resolution_ = resolution; // 设置ADC分辨率
    adc_vref_ = vref; // 设置ADC参考电压
    
    return ADC_OK; // 设置成功
}

int ADC::getADCValues()
{
    if (HAL_ADC_Start(hadc_) != HAL_OK) // 启动ADC转换
    {
        return ADC_ERROR; // 启动失败
    }
    
    for (int i = 0; i < adc_channel_count; i++)
    {
        if (HAL_ADC_PollForConversion(hadc_, HAL_MAX_DELAY) != HAL_OK) // 等待ADC转换完成
        {
            return ADC_ERROR; // 转换失败
        }
        
        if (HAL_IS_BIT_SET(HAL_ADC_GetState(hadc_),HAL_ADC_STATE_REG_EOC)) // 检查是否有转换完成标志
        {
            adc_value[i] = HAL_ADC_GetValue(hadc_); // 获取ADC值
        }
        else
        {
            return ADC_ERROR; // 获取ADC值失败
        }
    }
    
    return ADC_OK; // 获取成功
}

float ADC::getADCVoltage(int channel)
{
    if (channel < 0 || channel >= adc_channel_count)
    {
        return -1.0f; // 通道不合法
    }

    // 刷新ADC值
    if (getADCValues() != ADC_OK)
    {
        return -1.0f; // 获取ADC值失败
    }
    
    return (float(adc_value[channel]) / float(adc_resolution_)) * adc_vref_; // 计算并返回电压值
}