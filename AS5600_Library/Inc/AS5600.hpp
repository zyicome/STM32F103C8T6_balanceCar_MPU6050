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

#ifndef AS5600_HPP
#define AS5600_HPP

#include "basicMath.hpp"
#include "lowPassFilter.hpp"

extern "C" {
    #include "tim.h"
    #include "i2c.h"
}

#define write_reg 0x00 // 写寄存器命令
#define read_reg 0x01 // 读寄存器命令
#define AS5600_ADDRESS (0x36 << 1) // AS5600 I2C地址
#define AS5600_REG_ANGLE_H 0x0C // 寄存器高位地址
#define AS5600_REG_ANGLE_L 0x0D // 寄存器低位地址

#define AS5600_OK 0
#define AS5600_ERROR -1

class AS5600
{
public:
    AS5600();
    void setI2C(I2C_HandleTypeDef *hi2c);
    void createLowPassFilter(float TS);
    unsigned char writeReg(uint8_t reg, uint8_t *data, uint8_t len);
    unsigned char readReg(uint8_t reg, uint8_t *data, uint8_t len);
    float getAngle(void);
    float getAngleWithCircle(void);
    float getVelocity(void);

    I2C_HandleTypeDef *hi2c_; // I2C句柄
    int16_t full_rotations_; // 旋转圈数
    int16_t last_full_rotations_; // 上次旋转圈数
    float last_angle_; // 上次读取的角度
    float last_velocity_; // 上次读取的速度
    unsigned long as5600_last_time_ms_; // 上次更新时间

    LowPassFilter low_pass_filter_; // 低通滤波器对象
};

#endif // !AS5600_HPP