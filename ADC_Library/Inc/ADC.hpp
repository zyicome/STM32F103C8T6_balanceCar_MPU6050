#ifndef ADC_HPP
#define ADC_HPP

extern "C" {
    #include "adc.h"
}

#define ADC_CHANNEL_MAX_COUNT 16 // ADC通道最大数量
#define ADC_RESOLUTION 4096 // 12位ADC分辨率
#define ADC_VREF 3.3f // ADC参考电压

#define ADC_OK 0
#define ADC_ERROR -1

class ADC
{
public:
    ADC();
    int initADC(ADC_HandleTypeDef *hadc, int channel_count);
    int setParameters(int resolution, float vref);
    int getADCValues();
    float getADCVoltage(int channel);

    ADC_HandleTypeDef *hadc_; // ADC句柄
    int adc_channel_count; // ADC通道数量
    uint32_t adc_value[ADC_CHANNEL_MAX_COUNT]; // ADC通道值数组
    int adc_resolution_; // ADC分辨率
    float adc_vref_; // ADC参考电压
};

#endif /* ADC_HPP */