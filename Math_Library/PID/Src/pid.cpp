#include "pid.hpp"

PIDController::PIDController()
{
    this->kp_ = 0;
    this->ki_ = 0;
    this->kd_ = 0;
    min_ = 0;
    max_ = 0;
    last_error_ = 0;
    last_integral_ = 0;
    last_pid_time_ms_ = HAL_GetTick(); // 获取当前时间
}

PIDController::PIDController(float Kp, float Ki, float Kd, float min, float max)
{
    this->kp_ = Kp;
    this->ki_ = Ki;
    this->kd_ = Kd;

    this->min_ = min;
    this->max_ = max;

    last_error_ = 0;
    last_integral_ = 0;
    last_pid_time_ms_ = HAL_GetTick(); // 获取当前时间
}

void PIDController::setPIDParameters(float Kp, float Ki, float Kd, float min, float max)
{
    this->kp_ = Kp;
    this->ki_ = Ki;
    this->kd_ = Kd;
    this->min_ = min;
    this->max_ = max;
}

float PIDController::PIDControl(float error)
{
    unsigned long pid_now_ms = HAL_GetTick(); // 获取当前时间
    // 计算当前每次的运行间隔时间
    float pid_dt = (pid_now_ms - last_pid_time_ms_) / 1000.0f; // 转换为秒
    if(pid_dt <= 0 || pid_dt > 0.5f) // 防止dt为负数或过大
    {
        pid_dt = 0.001f; // 设置一个默认值
    }
    // 计算PID控制器输出
    float p = this->kp_ * error; // 比例项
    float i = last_integral_ + this->ki_ * pid_dt * (error + last_error_) / 2.0f; // 积分项
    float d = this->kd_ * (error - last_error_) / pid_dt; // 微分项

    float output = p + i + d;

    last_error_ = error; // 更新误差
    last_integral_ = i; // 更新积分项
    last_pid_time_ms_ = pid_now_ms; // 更新上次时间

    return output; // 返回PID控制器输出
}

float PIDController::PIDControlWithRange(float error)
{
    unsigned long pid_now_ms = HAL_GetTick(); // 获取当前时间
    // 计算当前每次的运行间隔时间
    float pid_dt = (pid_now_ms - last_pid_time_ms_) / 1000.0f; // 转换为秒
    if(pid_dt <= 0 || pid_dt > 0.5f) // 防止dt为负数或过大
    {
        pid_dt = 0.001f; // 设置一个默认值
    }
    // 计算PID控制器输出
    float p = this->kp_ * error; // 比例项
    float i = last_integral_ + this->ki_ * pid_dt * (error + last_error_) / 2.0f; // 积分项
    i = constrain(i, min_, max_); // 限制积分项
    float d = this->kd_ * (error - last_error_) / pid_dt; // 微分项

    float output = p + i + d;
    output = constrain(output, min_, max_); // 限制输出

    last_error_ = error; // 更新误差
    last_integral_ = i; // 更新积分项
    last_pid_time_ms_ = pid_now_ms; // 更新上次时间

    return output; // 返回PID控制器输出
}