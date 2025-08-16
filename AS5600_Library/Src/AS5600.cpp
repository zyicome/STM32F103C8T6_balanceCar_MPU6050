/****************************************************************************
 * @brief   AS5600
 * @version 1.0
 * @date    2025.7.2
 * @param	 none
 * @retval  none
 * @author  zyicome
 * AS5600程序使用说明
 * 1. 初始化AS5600对象 - AS5600 as5600; // 创建AS5600对象
 * 2. 设置I2C句柄 - as5600.setI2C(&hi2c1); // hi2c1为I2C句柄，请根据实际切换
 * 3. 创建低通滤波器 - as5600.createLowPassFilter(0.01f); // 设置采样时间为10ms
 * 4. 读取数据说明
 *      getAngle() - 获取角度, 返回值为弧度制角度
 *      getAngleWithCircle() - 获取带圈数的角度, 返回值为弧度制角度
 *      getVelocity() - 获取速度, 返回值为弧度/秒
 * 注意事项：
 * 1. 确保I2C连接正确，AS5600的I2C地址为0x36。
 * 2. 在使用getAngle()和getAngleWithCircle()方法前，确保已调用setI2C()方法设置I2C句柄。
 * 3. 低通滤波器的采样时间可以根据实际需求调整，建议在创建低通滤波器后再调用getAngle()等方法。
*/

#include "AS5600.hpp"

AS5600::AS5600()
{
    this->hi2c_ = nullptr;
    this->full_rotations_ = 0;
    this->last_full_rotations_ = 0;
    this->last_angle_ = 0.0f;
    this->last_velocity_ = 0.0f;
    this->as5600_last_time_ms_ = HAL_GetTick(); // 获取当前时间
}

void AS5600::setI2C(I2C_HandleTypeDef *hi2c)
{
    this->hi2c_ = hi2c;
}

void AS5600::createLowPassFilter(float TS)
{
    this->low_pass_filter_ = LowPassFilter();
    this->low_pass_filter_.setTS(TS);
}

unsigned char AS5600::writeReg(uint8_t reg, uint8_t *data, uint8_t len)
{
    HAL_StatusTypeDef status;
    status = HAL_I2C_Mem_Write(hi2c_, AS5600_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY);
    if (status != HAL_OK) {
        return status; // 发送失败
    }
    return status; // 成功
}

unsigned char AS5600::readReg(uint8_t reg, uint8_t *data, uint8_t len)
{
    HAL_StatusTypeDef status;
    status = HAL_I2C_Mem_Read(hi2c_, AS5600_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, data, len, HAL_MAX_DELAY);
    if (status != HAL_OK) {
        return status; // 接收失败
    }
    return status; // 成功
}

//得到弧度制角度
float AS5600::getAngle(void)
{
    if(this->hi2c_ == nullptr) {
        return AS5600_ERROR; // I2C句柄未设置
    }

    uint8_t angle_data[2];
    uint8_t reg = AS5600_REG_ANGLE_H;
    if (readReg(reg, angle_data, 2) != HAL_OK) {
        return AS5600_ERROR; // 读取失败
    }
    float in_angle = ((int16_t)angle_data[0] << 8) | (int)angle_data[1]; // 组合高低字节
    float angle_rad = ((float)in_angle / 4096.0f) * 2.0f * M_PI; // 转换为弧度

    return angle_rad; // 返回角度
}

//得到弧度制的带圈数的角度
float AS5600::getAngleWithCircle(void)
{
    if(this->hi2c_ == nullptr) {
        return AS5600_ERROR; // I2C句柄未设置
    }

    uint8_t angle_data[2];
    uint8_t reg = AS5600_REG_ANGLE_H;
    if (readReg(reg, angle_data, 2) != HAL_OK) {
        return AS5600_ERROR; // 读取失败
    }
    float in_angle = ((int16_t)angle_data[0] << 8) | (int)angle_data[1]; // 组合高低字节
    float angle_rad = ((float)in_angle / 4096.0f) * 2.0f * M_PI; // 转换为弧度

    last_full_rotations_ = full_rotations_; // 保存上次圈数

    // 计算圈数
    float val = fabs(angle_rad - last_angle_); // 计算圈数
    if(val > 0.8f * M_PI * 2) {
        if (angle_rad > last_angle_) {
            full_rotations_--;
        } else {
            full_rotations_++;
        }
    }

    last_angle_ = angle_rad; // 更新上次读取的角度
    // 计算带圈数的角度
    float angle_red_with_circle = angle_rad + full_rotations_ * 2.0f * M_PI; // 计算带圈数的角度

    return angle_red_with_circle; // 返回角度
}

float AS5600::getVelocity(void)
{
    if(this->hi2c_ == nullptr) {
        return AS5600_ERROR; // I2C句柄未设置
    }

    //以stm32HAL库为例
    unsigned long as5600_now_ms = HAL_GetTick(); // 获取当前时间

    //计算当前每次的运行间隔时间
    float dt = (as5600_now_ms - as5600_last_time_ms_) / 1000.0f; // 转换为秒

    if(dt <= 0 || dt > 0.5f) // 防止dt为负数或过大
    {
        dt = 0.001f; // 设置一个默认值
    }

    uint8_t angle_data[2];
    uint8_t reg = AS5600_REG_ANGLE_H;
    if (readReg(reg, angle_data, 2) != HAL_OK) {
        return AS5600_ERROR; // 读取失败
    }
    float in_angle = ((int16_t)angle_data[0] << 8) | (int)angle_data[1]; // 组合高低字节
    float angle_rad = ((float)in_angle / 4096.0f) * 2.0f * M_PI; // 转换为弧度

    // 计算圈数
    float val = fabs(angle_rad - last_angle_); // 计算圈数
    if(val > 0.8f * M_PI) {
        if (angle_rad > last_angle_) {
            full_rotations_--;
        } else {
            full_rotations_++;
        }
    }

    float velocity = (((float)(full_rotations_ - last_full_rotations_) * 2 * M_PI) + (angle_rad - last_angle_)) / dt; // 计算速度

    velocity = low_pass_filter_.filter(velocity); // 低通滤波器处理

    last_angle_ = angle_rad; // 更新上次读取的角度
    last_full_rotations_ = full_rotations_; // 保存上次圈数
    as5600_last_time_ms_ = as5600_now_ms; // 更新上次时间

    return velocity;
}