#ifndef LOW_PASS_FILTER_HPP
#define LOW_PASS_FILTER_HPP

extern "C"{
    #include "tim.h"
}

#include "basicMath.hpp"

class LowPassFilter
{
public:
    LowPassFilter();
    void setTS(float TS);
    float filter(float input);

    float alpha_;
    float TS_;
    float last_output_;
    unsigned long filter_last_time_ms_;
};

#endif // !LOW_PASS_FILTER_HPP