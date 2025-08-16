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

#include "MPU6050.hpp"

MPU6050::MPU6050()
{
    // 初始化 MPU6050 参数
    this->mpu6050_params_.pwr_mgmt_1 = 0x00; // 默认值，唤醒 MPU6050
    this->mpu6050_params_.config = 0x01; // 默认配置
    this->mpu6050_params_.gyro_config = 0x18; // 陀螺仪配置（±2000°/s）
    this->mpu6050_params_.accel_config = 0x00; // 默认加速度计配置（±2g）
    this->mpu6050_params_.smplrt_div = 0x07; // 默认采样率分频值
    this->mpu6050_params_.int_pin_cfg = 0x01; // 默认中断引脚配置（使能数据就绪中断）
    this->mpu6050_params_.update_time = 0.01f; // 默认更新间隔时间为10毫秒

    this->I2C_address_ = MPU6050_ADDR; // Default I2C address
    this->I2C_Handler_ = nullptr; // Initialize I2C handler to nullptr
    this->sensor_data_ = {0}; // Initialize sensor data to zero
    this->gyro_ryp_ = {0.0f, 0.0f, 0.0f}; // Initialize gyro RYP data to zero
    this->last_gyro_ryp_ = {0.0f, 0.0f, 0.0f}; // Initialize last gyro RYP data to zero
    this->accel_ryp_ = {0.0f, 0.0f}; // Initialize accel RYP data to zero
    this->imu_data_ = {0.0f, 0.0f, 0.0f}; // Initialize IMU data to zero
    this->q0_ = 1.0f; // Initialize quaternion values
    this->q1_ = 0.0f; // Initialize quaternion values
    this->q2_ = 0.0f; // Initialize quaternion values
    this->q3_ = 0.0f; // Initialize quaternion values
    this->is_get_data_ = false; // Initialize data retrieval flag to false
    this->mpu6050_last_time_ms_ = 0; // Initialize last time to zero

    ex_int_ = 0.0f; // Initialize integral error for x-axis
    ey_int_ = 0.0f; // Initialize integral error for y-axis
    ez_int_ = 0.0f; // Initialize integral error for z-axis
    kp_ = 50.0f; // Initialize proportional gain
    kix_ = 0.2f; // Initialize integral gain for x-axis
    kiy_ = 0.2f; // Initialize integral gain for y-axis
    kiz_ = 0.2f; // Initialize integral gain for z-axis
}

int MPU6050::MPU6050Init(I2C_HandleTypeDef *I2C_Handler)
{
    this->I2C_Handler_ = I2C_Handler; // Set the I2C handler

    uint8_t data;

    // 唤醒 MPU6050
    data = this->mpu6050_params_.pwr_mgmt_1; // 使用默认值唤醒 MPU6050
    HAL_I2C_Mem_Write(this->I2C_Handler_, this->I2C_address_ << 1, PWR_MGMT_1, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);

    // 设置采样率
    data = this->mpu6050_params_.smplrt_div; // 000 0111 采样率=陀螺仪输出率/(1+SMPLRT_DIV)
    HAL_I2C_Mem_Write(this->I2C_Handler_, this->I2C_address_ << 1, SMPLRT_DIV, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);

    // 配置陀螺仪和加速度计
    data = this->mpu6050_params_.config; // 0000 0001 使能数据就绪中断
    HAL_I2C_Mem_Write(this->I2C_Handler_, this->I2C_address_ << 1, CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);

    // 配置陀螺仪量程
    data = this->mpu6050_params_.gyro_config; // 000 0000 设置为 ±250°/s
    HAL_I2C_Mem_Write(this->I2C_Handler_, this->I2C_address_ << 1, GYRO_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);

    // 配置加速度计量程
    data = this->mpu6050_params_.accel_config; // 000 0000 设置为 ±2g
    HAL_I2C_Mem_Write(this->I2C_Handler_, this->I2C_address_ << 1, ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);

    // 使能中断
    data = this->mpu6050_params_.int_pin_cfg; // 0000 0001 使能数据就绪中断
    HAL_I2C_Mem_Write(this->I2C_Handler_, this->I2C_address_ << 1, INT_ENABLE, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);

    MPU6050FilterInit(); // 初始化滤波器

    MPU6050OffsetInit(); // 初始化偏移值

    is_get_data_ = false; // 重置数据获取标志

    return MPU_OK;
}

int MPU6050::MPU6050OffsetInit()
{
    float gyro_x_offset = 0.0f;
    float gyro_y_offset = 0.0f;
    float gyro_z_offset = 0.0f;
    for(uint8_t i = 0; i < 10; i++) // 读取10次数据以计算平均值
    {
        // 读取陀螺仪数据，计算偏移值
        if(MPU6050ReadGyro() != MPU_OK)
        {
            return MPU_ERROR; // 读取失败
        }
        gyro_x_offset += sensor_data_.gyro_x;
        gyro_y_offset += sensor_data_.gyro_y;
        gyro_z_offset += sensor_data_.gyro_z;
    }
    // 计算平均偏移值
    this->sensor_data_.gyro_x_offset = gyro_x_offset / 10.0f;
    this->sensor_data_.gyro_y_offset = gyro_y_offset / 10.0f;
    this->sensor_data_.gyro_z_offset = gyro_z_offset / 10.0f;

    return MPU_OK; // 偏移值初始化成功
}

void MPU6050::MPU6050FilterInit()
{
    float fs = 1.0f / this->mpu6050_params_.update_time / 20.0f; // 获取更新间隔时间
    float RC = 1.0f / (2.0f * M_PI * fs); // 计算RC时间常数
    this->a_filter_ = this->mpu6050_params_.update_time / (this->mpu6050_params_.update_time + RC); // 计算滤波系数
    this->b_filter_ = 1.0f - this->a_filter_; // 计算滤波系数
}

int MPU6050::MPU6050ReadGyro()
{
    if(this->I2C_Handler_ == nullptr) // 检查I2C句柄是否为nullptr
    {
        return MPU_ERROR; // 如果是，则返回错误
    }

    uint8_t data[6];
    if(HAL_I2C_Mem_Read(this->I2C_Handler_, this->I2C_address_ << 1, GYRO_XOUT_H, I2C_MEMADD_SIZE_8BIT, data, 6, 1000) != HAL_OK)
    {
        return MPU_ERROR;
    }

    // 组合高低字节
    this->sensor_data_.gyro_x = (float)((int16_t)((data[0] << 8) | data[1])) / (65536.0f / 4000.0f) - this->sensor_data_.gyro_x_offset;
    this->sensor_data_.gyro_y = (float)((int16_t)((data[2] << 8) | data[3])) / (65536.0f / 4000.0f) - this->sensor_data_.gyro_y_offset;
    this->sensor_data_.gyro_z = (float)((int16_t)((data[4] << 8) | data[5])) / (65536.0f / 4000.0f) - this->sensor_data_.gyro_z_offset;

    is_get_data_ = true; // 设置数据已获取标志

    return MPU_OK;
}

int MPU6050::MPU6050ReadAccel() 
{
    if(this->I2C_Handler_ == nullptr) // 检查I2C句柄是否为nullptr
    {
        return MPU_ERROR; // 如果是，则返回错误
    }

    uint8_t data[6];
    if(HAL_I2C_Mem_Read(this->I2C_Handler_, this->I2C_address_ << 1, ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, data, 6, 1000) != HAL_OK)
    {
        return MPU_ERROR; // 读取失败
    }

    // 组合高低字节
    float accel_x = (float)((int16_t)((data[0] << 8) | data[1])) / (65536.0f / 4.0f);
    float accel_y = (float)((int16_t)((data[2] << 8) | data[3])) / (65536.0f / 4.0f);
    float accel_z = (float)((int16_t)((data[4] << 8) | data[5])) / (65536.0f / 4.0f);

    // 应用滤波器
    this->sensor_data_.accel_x = this->a_filter_ * accel_x + this->b_filter_ * this->sensor_data_.accel_x; // 滤波处理
    this->sensor_data_.accel_y = this->a_filter_ * accel_y + this->b_filter_ * this->sensor_data_.accel_y; // 滤波处理
    this->sensor_data_.accel_z = this->a_filter_ * accel_z + this->b_filter_ * this->sensor_data_.accel_z; // 滤波处理

    is_get_data_ = true; // 设置数据已获取标志

    return MPU_OK;
}

int MPU6050::MPU6050ReadTemp()
{
    if(this->I2C_Handler_ == nullptr) // 检查I2C句柄是否为nullptr
    {
        return MPU_ERROR; // 如果是，则返回错误
    }

    uint8_t data[2];
    if(HAL_I2C_Mem_Read(this->I2C_Handler_, this->I2C_address_ << 1, TEMP_OUT_H, I2C_MEMADD_SIZE_8BIT, data, 2, 1000) != HAL_OK)
    {
        return MPU_ERROR; // 读取失败
    }

    // 组合高低字节
    int16_t temp = (int16_t)((data[0] << 8) | data[1]);
    // 温度转换公式：温度(°C) = (temp / 340.0) + 36.53
    this->sensor_data_.temp = ((float)temp / 340.0f) + 36.53;

    is_get_data_ = true; // 设置数据已获取标志

    return MPU_OK;
}

int MPU6050::MPU6050GetGyroToRYP()
{
    if(this->I2C_Handler_ == nullptr) // 检查I2C句柄是否为nullptr
    {
        return MPU_ERROR; // 如果是，则返回错误
    }

    unsigned long mpu6050_now_time_ms = HAL_GetTick(); // 获取当前时间戳

    //计算当前每次的运行间隔时间
    float mpu6050_dt = (mpu6050_now_time_ms - mpu6050_last_time_ms_) / 1000.0f; // 转换为秒

    if(mpu6050_dt <= 0 || mpu6050_dt > 0.5f) // 防止dt为负数或过大
    {
        mpu6050_dt = 0.001f; // 设置一个默认值
    }

    // float dr_dt = (float)sensor_data_.gyro_x 
    //         + (float)sensor_data_.gyro_y * (sin(gyro_ryp_.roll) * sin(gyro_ryp_.pitch) / cos(gyro_ryp_.pitch))
    //         + (float)sensor_data_.gyro_z * (cos(gyro_ryp_.roll) * sin(gyro_ryp_.pitch) / cos(gyro_ryp_.pitch));
    // float dy_dt = (float)sensor_data_.gyro_y * (sin(gyro_ryp_.roll) / cos(gyro_ryp_.pitch)) 
    //         + (float)sensor_data_.gyro_z * (cos(gyro_ryp_.roll)/ cos(gyro_ryp_.pitch));
    // float dp_dt = (float)sensor_data_.gyro_y * cos(gyro_ryp_.roll)
    //         - (float)sensor_data_.gyro_z * sin(gyro_ryp_.roll);

    // 获取陀螺仪数据
    if(MPU6050ReadGyro() != MPU_OK)
    {
        return MPU_ERROR; // 读取陀螺仪数据失败
    }

    float dr_dt = this->sensor_data_.gyro_x;
    float dy_dt = this->sensor_data_.gyro_z;
    float dp_dt = this->sensor_data_.gyro_y;

    if((dr_dt >= -1.0f && dr_dt <= 1.0f) || dr_dt > 5000)
    {
        dr_dt = 0.0f;
    }
    if((dy_dt >= -1.5f && dy_dt <= 1.5f) || dy_dt > 5000)
    {
        dy_dt = 0.0f;
    }
    if((dp_dt >= -1.0f && dp_dt <= 1.0f) || dp_dt > 5000)
    {
        dp_dt = 0.0f;
    }

    // 更新角度数据
    this->gyro_ryp_.roll = this->gyro_ryp_.roll + dr_dt * mpu6050_dt * 0.0174532925f; // 将角速度转换为弧度制
    this->gyro_ryp_.yaw = this->gyro_ryp_.yaw + dy_dt * mpu6050_dt * 0.0174532925f; // 将角速度转换为弧度制
    this->gyro_ryp_.pitch = this->gyro_ryp_.pitch + dp_dt * mpu6050_dt * 0.0174532925f; // 将角速度转换为弧度制

    // 更新上一次的时间
    mpu6050_last_time_ms_ = mpu6050_now_time_ms;

    return MPU_OK;
}

int MPU6050::MPU6050AccelToRYP()
{
    if(this->I2C_Handler_ == nullptr) // 检查I2C句柄是否为nullptr
    {
        return MPU_ERROR; // 如果是，则返回错误
    }

    // 获取加速度计数据
    if(MPU6050ReadAccel() != MPU_OK)
    {
        return MPU_ERROR; // 读取加速度计数据失败
    }

    accel_ryp_.roll = atan2f(sensor_data_.accel_y, sensor_data_.accel_z);
    accel_ryp_.pitch = -atan2f(sensor_data_.accel_x, sqrtf(sensor_data_.accel_y * sensor_data_.accel_y + sensor_data_.accel_z * sensor_data_.accel_z));

    return MPU_OK;
}

int MPU6050::MPU6050GetIMUData()
{
    if(this->I2C_Handler_ == nullptr) // 检查I2C句柄是否为nullptr
    {
        return MPU_ERROR; // 如果是，则返回错误
    }

    float norm;
    float ax, ay, az; // 加速度计数据
    float gx, gy, gz; // 陀螺仪数据
    float vx, vy, vz; // 重力分量
    float ex, ey, ez; // 通过加速度计和陀螺仪计所计算的重力向量的叉乘的误差,趋近于零说明重合,误差小

    // 获取陀螺仪数据
    if(MPU6050ReadGyro() != MPU_OK)
    {
        return MPU_ERROR; // 读取陀螺仪数据失败
    }
    // 获取加速度计数据
    if(MPU6050ReadAccel() != MPU_OK)
    {
        return MPU_ERROR; // 读取加速度计数据失败
    }

    norm = sqrtf(sensor_data_.accel_x * sensor_data_.accel_x + 
                     sensor_data_.accel_y * sensor_data_.accel_y + 
                     sensor_data_.accel_z * sensor_data_.accel_z); // 计算加速度计数据的模
    if(norm == 0.0f) // 防止除以零
    {
        return MPU_ERROR; // 加速度计数据异常或未获取到数据
    }

    ax = sensor_data_.accel_x / norm; // 归一化加速度计数据
    ay = sensor_data_.accel_y / norm; // 归一化加速度计数据
    az = sensor_data_.accel_z / norm; // 归一化加速度计数据

    gx = sensor_data_.gyro_x * 0.0174532925f; // 将陀螺仪数据转换为弧度制
    gy = sensor_data_.gyro_y * 0.0174532925f; // 将陀螺仪数据转换为弧度制
    gz = sensor_data_.gyro_z * 0.0174532925f; // 将陀螺仪数据转换为弧度制

    vx = 2 * (q1_ * q3_ - q0_ * q2_); // 计算重力分量
    vy = 2 * (q0_ * q1_ + q2_ * q3_); // 计算重力分量
    vz = q0_ * q0_ - q1_ * q1_ - q2_ * q2_ + q3_ * q3_; // 计算重力分量

    ex = ay * vz - az * vy; // 计算误差
    ey = az * vx - ax * vz; // 计算误差
    ez = ax * vy - ay * vx; // 计算误差

    // 积分误差 因为周期是10ms
    ex_int_ = ex_int_ + ex * mpu6050_params_.update_time; // 积分误差
    ey_int_ = ey_int_ + ey * mpu6050_params_.update_time; // 积分误差
    ez_int_ = ez_int_ + ez * mpu6050_params_.update_time; // 积分误差

    // PID控制器计算
    gx = gx + kp_ * ex + kix_ * ex_int_; // 计算陀螺仪X轴的PID控制输出
    gy = gy + kp_ * ey + kiy_ * ey_int_; // 计算陀螺仪Y轴的PID控制输出
    gz = gz + kp_ * ez + kiz_ * ez_int_; // 计算陀螺仪Z轴的PID控制输出

    // 更新四元数
    q0_ = q0_ + (-q1_*gx - q2_*gy - q3_*gz)* mpu6050_params_.update_time / 2.0f;
    q1_ = q1_ + ( q0_*gx + q2_*gz - q3_*gy)* mpu6050_params_.update_time / 2.0f;
    q2_ = q2_ + ( q0_*gy - q1_*gz + q3_*gx)* mpu6050_params_.update_time / 2.0f;
    q3_ = q3_ + ( q0_*gz + q1_*gy - q2_*gx)* mpu6050_params_.update_time / 2.0f;

    norm = sqrtf(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_); // 计算四元数的模
    if(norm == 0.0f) // 防止除以零
    {
        return MPU_ERROR; // 四元数归一化失败
    }
    // 归一化四元数
    q0_ /= norm;
    q1_ /= norm;
    q2_ /= norm;
    q3_ /= norm;

    // 更新IMU数据 由于加速度计无法测量yaw数值，所以yaw采用陀螺仪数据计算
    imu_data_.roll = atan2f(2.0f * (q0_ * q1_ + q2_ * q3_), 1.0f - 2.0f * (q1_ * q1_ + q2_ * q2_));
    imu_data_.yaw = atan2f(2.0f * (q0_ * q3_ + q1_ * q2_), 1.0f - 2.0f * (q2_ * q2_ + q3_ * q3_));
    imu_data_.pitch = asinf(2.0f * (q0_ * q2_ - q1_ * q3_)); // 计算俯仰角

    // 将角度限制在 -PI 到 PI 之间
    imu_data_.roll = normalizeAngleFrom_PIToPI(imu_data_.roll);
    imu_data_.yaw = normalizeAngleFrom_PIToPI(imu_data_.yaw);
    imu_data_.pitch = normalizeAngleFrom_PIToPI(imu_data_.pitch);

    return MPU_OK; // 成功获取IMU数据
}