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

#ifndef BLDC_MOTOR_HPP
#define BLDC_MOTOR_HPP

#include "basicMath.hpp"
#include "AS5600.hpp"
#include "pid.hpp"

extern "C" {
    #include "tim.h"
    #include "i2c.h"
}

class BLDCMotor
{
public:
    BLDCMotor();
    void createAs5600(I2C_HandleTypeDef *hi2c, float TS);
    void createPIDController(PIDController &pid_controller, float Kp, float Ki, float Kd, float min, float max);
    void setMotorParameters(int DIR, int8_t pole_pairs, unsigned long ARR, float voltage_limit, float voltage_power_supply);
    void initPWM(TIM_HandleTypeDef *htim, uint32_t channel_a, uint32_t channel_b, uint32_t channel_c);
    float getMotorAngleEl();
    void setPhaseVoltage(float Uq, float Ud, float angle_el);
    void setMotorPwm(float Ua, float Ub, float Uc);
    void initZeroAngleBias();
    float velocityClosedLoop(float target_velocity);
    float velocityLoop(float target_velocity, float now_velocity);
    float angleLoop(float target_angle, float now_angle);

    int DIR_; // 编码器增量方向
    int8_t pole_pairs_; // 电机极对数
    unsigned long ARR_; // 定时器自动重装值
    unsigned long last_time_ms_; // 上次更新时间
    float voltage_limit_; // 电机输入电压限制
    float voltage_power_supply_; // 电机供电电压
    float zero_angle_bias_; // 零点偏差

    TIM_HandleTypeDef * htim_; // 定时器句柄
    uint32_t channel_a_; // 定时器通道A
    uint32_t channel_b_; // 定时器通道B
    uint32_t channel_c_; // 定时器通道C

    AS5600 as5600_; // AS5600对象
    PIDController velocity_pid_controller_; // PID控制器对象
    PIDController angle_pid_controller_;
};

#endif // !BLDC_MOTOR_HPP
