#ifndef PID_HPP
#define PID_HPP

extern "C" {
    #include "tim.h"
}

#include "basicMath.hpp"

class PIDController
{
public:
    PIDController();
    PIDController(float Kp, float Ki, float Kd, float min, float max);
    void setPIDParameters(float Kp, float Ki, float Kd, float min, float max);
    float PIDControl(float error);
    float PIDControlWithRange(float error);

    float kp_;
    float ki_;
    float kd_;
    float last_error_;
    float last_integral_;
    float min_;
    float max_;
    unsigned long last_pid_time_ms_;
};

#endif /* __MAIN_H */