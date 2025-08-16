/****************************************************************************
 * @brief   BLDCMotor
 * @version 1.0
 * @date    2025.7.2
 * @param	 none
 * @retval  none
 * @author  zyicome
 * 采用simpleFOC+AS5600的控制方法
 * BLDCMotor程序使用说明
 * 1. 初始化BLDCMotor对象 - BLDCMotor motor; // 创建BLDCMotor对象
 * 2. 设置电机参数 - motor.setMotorParameters(1, 7, 1000, 10.0f, 12.0f); // 设置电机方向、极对数、定时器自动重装值、电压限制和供电电压
 *      参数说明：
 *          DIR为1表示编码器值增大时电机正转，-1表示编码器值增大时电机反转。
 *          pole_pairs为电机的极对数，根据电机规格设置。
 *          ARR为定时器的自动重装值，根据配置的定时器来设置，关乎到PWM控制电压输出部分。
 *          voltage_limit为电机输入电压限制。
 *          voltage_power_supply为电机供电电压。
 * 3. 设置AS5600 - motor.createAs5600(&hi2c1, 0.01f); // 设置I2C句柄和采样时间
 * 4. 创建PID控制器 - motor.createPIDController(motor.velocity_pid_controller_, 1.0f, 0.1f, 0.01f, -10.0f, 10.0f); // 值根据实际需求设置PID参数
 *      注意：
 *          PID参数Kp、Ki、Kd需要根据实际电机特性进行调试，min和max为输出限制范围。
 *          需要设置velocity_pid_controller_速度控制器和angle_pid_controller_角度控制器。
 * 5. 初始化PWM通道 - motor.initPWM(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3); // 设置定时器句柄和通道
 * 6. 初始化电角度零位偏移 - motor.initZeroAngleBias(); // 初始化电角度零位偏移
 * 函数说明：
 *      getMotorAngleEl() - 通过AS5600的机械角度以及极对数来计算获取电机电角度，返回值为弧度制角度，大小限制于0-2PI范围
 *      setPhaseVoltage(float Uq, float Ud, float angle_el) - 设置电机的相电压，Uq为d轴分量，Ud为q轴分量，angle_el为电角度
 *          算法：通过帕克逆变换以及克拉克逆变换将d轴和q轴分量转换为三相电压Ua、Ub、Uc，进而转化为PWM信号输出，控制电机
 *      setMotorPwm(float Ua, float Ub, float Uc) - 设置电机的PWM信号，控制单片机信号输出
 *      velocityClosedLoop(float target_velocity) - 速度闭环控制，输入目标速度, 即可使电机按照目标速度运行
 *      velocityLoop(float target_velocity, float now_velocity) - 速度环控制，输入目标速度和当前速度，返回target
 *      angelLoop(float target_angle, float now_angle) - 角度环控制，输入目标角度和当前角度，返回target
 * 注意事项：
 * 
*/

#include "BLDCMotor.hpp"

//采用simpleFOC+AS5600的控制方法

BLDCMotor::BLDCMotor()
{
    this->DIR_ = 1;
    this->pole_pairs_ = 7;
    this->ARR_ = 1000;
    this->last_time_ms_ = HAL_GetTick();
    this->voltage_limit_ = 10.0f;
    this->voltage_power_supply_ = 12.0f;
    this->zero_angle_bias_ = 0.0f;
    this->htim_ = nullptr;
    this->channel_a_ = 0;
    this->channel_b_ = 0;
    this->channel_c_ = 0;
}

void BLDCMotor::createAs5600(I2C_HandleTypeDef *hi2c, float TS)
{
    this->as5600_ = AS5600();
    this->as5600_.setI2C(hi2c);
    this->as5600_.createLowPassFilter(TS); // 设置低通滤波器时间常数
}

void BLDCMotor::createPIDController(PIDController &pid_controller, float Kp, float Ki, float Kd, float min, float max)
{
    pid_controller = PIDController(Kp, Ki, Kd, min, max);
}

void BLDCMotor::setMotorParameters(int DIR, int8_t pole_pairs, unsigned long ARR, float voltage_limit, float voltage_power_supply)
{
    this->DIR_ = DIR;
    this->pole_pairs_ = pole_pairs;
    this->ARR_ = ARR;
    this->voltage_limit_ = voltage_limit;
    this->voltage_power_supply_ = voltage_power_supply;
}

void BLDCMotor::initPWM(TIM_HandleTypeDef *htim, uint32_t channel_a, uint32_t channel_b, uint32_t channel_c)
{
    this->htim_ = htim;
    this->channel_a_ = channel_a;
    this->channel_b_ = channel_b;
    this->channel_c_ = channel_c;
}

float BLDCMotor::getMotorAngleEl()
{
    // 计算电机电角度
    float angle_el = normalizeAngleFrom0To2PI((float)(DIR_ * pole_pairs_) * as5600_.getAngle() - zero_angle_bias_); // 计算电机的电角度
    return angle_el;
}

void BLDCMotor::setMotorPwm(float Ua, float Ub, float Uc)
{
    // 限制电压在供电电压范围内
    Ua = constrain(Ua, 0.0f, voltage_power_supply_);
    Ub = constrain(Ub, 0.0f, voltage_power_supply_);
    Uc = constrain(Uc, 0.0f, voltage_power_supply_);

    // 设置PWM信号
    // 这里需要根据具体的硬件平台实现PWM输出
    // 此处以HAL库为例
    __HAL_TIM_SetCompare(htim_, channel_a_, (uint32_t)(Ua / voltage_power_supply_ * ARR_));
    __HAL_TIM_SetCompare(htim_, channel_b_, (uint32_t)(Ub / voltage_power_supply_ * ARR_));
    __HAL_TIM_SetCompare(htim_, channel_c_, (uint32_t)(Uc / voltage_power_supply_ * ARR_));
}

void BLDCMotor::setPhaseVoltage(float Uq, float Ud, float angle_el)
{
    //帕克逆变换
    float Ualpha = Ud * cos(angle_el) - Uq * sin(angle_el);
    float Ubeta = Ud * sin(angle_el) + Uq * cos(angle_el);

    //克拉克逆变换
    float Ua = Ualpha + voltage_power_supply_ / 2;
    float Ub = -0.5 * Ualpha + sqrt(3) / 2 * Ubeta + voltage_power_supply_ / 2;
    float Uc = -0.5 * Ualpha - sqrt(3) / 2 * Ubeta + voltage_power_supply_ / 2;

    //设置电机pwm
    setMotorPwm(Ua, Ub, Uc);
}

void BLDCMotor::initZeroAngleBias()
{
    // 初始化零点偏差
    setPhaseVoltage(3, 0, DIR_ * 3 * M_PI / 2); // 设置电机相电压
    HAL_Delay(1000);
    float all_angle = 0.0f; // 累计角度
    for(int i = 0; i < 20; i++) {
        all_angle += getMotorAngleEl(); // 累计角度
        HAL_Delay(10); // 延时10ms
    }
    zero_angle_bias_ = all_angle / 20; // 计算平均角度作为零点偏差
    setPhaseVoltage(0, 0, DIR_ * 3 * M_PI / 2); // 设置电机相电压
}

float BLDCMotor::velocityClosedLoop(float target_velocity)
{
    float velocity = as5600_.getVelocity(); // 获取编码器速度
    float error = target_velocity - velocity; // 计算误差
    float Uq = velocity_pid_controller_.PIDControlWithRange(error); // PID控制器计算输出
    float angle_el = getMotorAngleEl(); // 计算电机电角度
    setPhaseVoltage(Uq, 0.0f, angle_el); // 设置电机相电压

    return Uq; // 返回电机相电压
}

float BLDCMotor::velocityLoop(float target_velocity, float now_velocity)
{
    float error = (target_velocity - now_velocity); // 计算误差, 以弧度为单位
    float target = velocity_pid_controller_.PIDControlWithRange(error); // PID控制器计算输出
    
    return target;
}

float BLDCMotor::angleLoop(float target_angle, float now_angle)
{
    float error = (target_angle - now_angle); // 计算误差, 以弧度为单位
    float target = angle_pid_controller_.PIDControlWithRange(error); // PID控制器计算输出

    return target;
}