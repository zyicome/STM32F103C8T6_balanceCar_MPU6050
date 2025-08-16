/****************************************************************************
 * @brief   MPU6050
 * @version 1.0
 * @date    2025.6.24
 * @param	 none
 * @retval  none
 * @author  zyicome
 * MPU6050程序使用说明
 * 1. 初始化MPU6050对象 - MPU6050 mpu6050;
 * 2. 设置MPU6050参数 - 例如mpu6050.mpu6050_params_.update_time = 0.01f; // 设置更新间隔时间为10ms，也可以使用默认
 * 3. Init - mpu6050.MPU6050Init(&hi2c1); // hi2c1为I2C句柄，请根据实际切换
 * 4. 读取数据说明
 *      - mpu6050.MPU6050ReadGyro(); // 读取原始陀螺仪数据
 *      - mpu6050.MPU6050ReadAccel(); // 读取原始加速度计数据
 *      - mpu6050.MPU6050ReadTemp(); // 读取原始温度数据
 *        单独调用即可：
 * *      - mpu6050.MPU6050GetGyroToRYP(); // 获取陀螺仪数据转换为弧度制角度   // 内置MPU6050ReadGyro()函数
 * *      - mpu6050.MPU6050AccelToRYP(); // 获取加速度计数据转换为弧度制角度   // 内置MPU6050ReadAccel()函数
 * *      - mpu6050.MPU6050GetIMUData(); // 获取IMU数据 (roll, yaw, pitch) // 内置MPU6050ReadGyro()和MPU6050ReadAccel()函数
 * 注意事项：
 * mpu6050.mpu6050_params_.update_time为采样间隔时间，单位为秒，默认值为0.01f（10ms），需要开启TIM定时器来定时调用函数读取数据。
*/

#ifndef MPU6050_HPP_
#define MPU6050_HPP_

#include "MPU6050Function.hpp"
#include "basicMath.hpp"

extern "C" {
    #include "i2c.h"
    #include "cmath"
}

struct SensorData
{
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_x;
    float accel_y;
    float accel_z;
    float temp; // 温度数据
    // offset
    float gyro_x_offset; // 陀螺仪X轴偏移值
    float gyro_y_offset; // 陀螺仪Y轴偏移值
    float gyro_z_offset; // 陀螺仪Z轴偏移值
};

struct GryoRYP // 弧度制表示的角度数据
{
    float roll;  // 滚转角
    float yaw;   // 偏航角
    float pitch; // 俯仰角
};

struct AccelRYP // 弧度制表示的加速度计角度数据
{
    float roll;  // 滚转角
    float pitch; // 俯仰角
};

struct IMUData
{
    float roll;
    float yaw;
    float pitch;
};

struct MPU6050Params
{
    uint8_t pwr_mgmt_1; // 电源管理寄存器值
    uint8_t config;
    uint8_t gyro_config; // 陀螺仪配置寄存器值
    uint8_t accel_config; // 加速度计配置寄存器值
    uint8_t smplrt_div; // 采样率分频值
    uint8_t int_pin_cfg; // 中断引脚配置寄存器值
    float update_time; // 更新间隔时间，单位为秒
};

class MPU6050
{
public:
    MPU6050();
    int MPU6050Init(I2C_HandleTypeDef *I2C_Handler);
    int MPU6050OffsetInit(); // 初始化偏移值
    void MPU6050FilterInit();
    int MPU6050ReadGyro();
    int MPU6050ReadAccel();
    int MPU6050ReadTemp();
    int MPU6050GetGyroToRYP();
    int MPU6050AccelToRYP();
    int MPU6050GetIMUData();

    uint8_t I2C_address_; // I2C address of MPU6050
    I2C_HandleTypeDef *I2C_Handler_;
    MPU6050Params mpu6050_params_; // MPU6050参数配置

    // 传感器数据
    SensorData sensor_data_;

    // 角度数据
    GryoRYP gyro_ryp_;
    GryoRYP last_gyro_ryp_; // 上一次的角度数据，用于计算角速度

    AccelRYP accel_ryp_; // 加速度计角度数据

    IMUData imu_data_; // IMU数据
    float q0_, q1_, q2_, q3_; // 四元数表示的姿态数据
    float ex_int_, ey_int_, ez_int_; // 用于IMU数据的积分误差
    float kp_, kix_, kiy_, kiz_; // PID控制器参数

    float a_filter_; // 一阶低通滤波器系数
    float b_filter_; // 一阶低通滤波器系数

    bool is_get_data_; // 是否获取到数据

    unsigned long mpu6050_last_time_ms_; // 上一次读取MPU6050的时间戳
};

#endif // !MPU6050_HPP