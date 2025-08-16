/****************************************************************************
 * @brief   PS2
 * @version 1.0
 * @date    2025.6.24
 * @param	 none
 * @retval  none
 * @author  zyicome
 * PS2程序使用说明
 * 1. 初始化PS2对象 - PS2 ps2;
 * 2. 设置SPI - ps2.setSPI(&hspi1); // hspi1为SPI句柄，请根据实际切换
 * 3. 获取PS2数据 - ps2.getPS2Data(); // 数据存储在 ps2.ps2_data_ 中, 请参考 PS2Data 结构体
 * 注意事项：
 * PS2使用SPI通信，确保SPI引脚连接正确，并且SPI配置正确。
 * PS2控制器需要连接到正确的引脚，CS引脚需要拉低才能开始通信。
 * SPI通信需要开一个引脚设置为输出模式，并且命名为 PS2_CS
*/

#ifndef PS2_HPP_
#define PS2_HPP_

#include "basicMath.hpp"

extern "C" {
    #include "spi.h"
}

#define PS2_OK 0
#define PS2_ERROR -1
#define BUTTON_ON 1 // 按键按下
#define BUTTON_OFF 0 // 按键未按下
#define GREEN_MODE 0x41 // 绿灯模式
#define RED_MODE 0x73 // 红灯模式

struct PS2Data
{
    uint8_t mode; // 模式 0x41绿灯模式， 0x73红灯模式， 红灯模式下摇杆输出0x00~0xff的值
    int L1; // 以下按键1是按下， 0是未按下
    int R1;
    int L2;
    int R2;
    int L3;
    int R3;
    int UP;
    int DOWN;
    int LEFT;
    int RIGHT;
    int SELECT;
    int START;
    int X;
    int Y;
    int A;
    int B;
    int left_joystick_x; // 左摇杆X轴 -128~127
    int left_joystick_y; // 左摇杆Y轴 -128~127
    int right_joystick_x; // 右摇杆X轴 -128~127
    int right_joystick_y; // 右摇杆Y轴 -128~127
};

class PS2
{
public:
    PS2();
    void setSPI(SPI_HandleTypeDef *SPI_Handler);
    int getPS2Data(); // 获取PS2控制器数据

    uint8_t cmd_[5]; // 发送指令

    PS2Data ps2_data_; // PS2控制器数据
    SPI_HandleTypeDef *SPI_Handler_; // SPI句柄
};

#endif // !PS2_HPP_
