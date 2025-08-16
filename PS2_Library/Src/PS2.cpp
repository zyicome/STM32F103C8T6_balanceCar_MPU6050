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
 * 3. 获取PS2数据 - ps2.getPS2Data();
 * 注意事项：
 * PS2使用SPI通信，确保SPI引脚连接正确，并且SPI配置正确。
 * PS2控制器需要连接到正确的引脚，CS引脚需要拉低才能开始通信。
 * SPI通信需要开一个引脚设置为输出模式，并且命名为 PS2_CS
*/

#include "PS2.hpp"

PS2::PS2()
{
    cmd_[0] = 0x01; // 初始化发送指令为0x01
    cmd_[1] = 0x42; // 第二个指令为0x42，表示设置PS2控制器的模式
    cmd_[2] = 0x00;
    // 在设置震动模式后，第三第四指令分别为WW（0x00关其他值开）和YY（0x40~0xff开，值越大震动越强），用来控制右侧电机和左侧电机的震动
    cmd_[3] = 0x00; // 默认震动模式为关闭
    cmd_[4] = 0x00; // 默认震动模式为关闭

    this->ps2_data_ = {0}; // 初始化PS2控制器数据为零
    this->SPI_Handler_ = nullptr; // 初始化SPI句柄为nullptr
}

void PS2::setSPI(SPI_HandleTypeDef *SPI_Handler)
{
    this->SPI_Handler_ = SPI_Handler; // 设置SPI句柄
}

int PS2::getPS2Data()
{
    if (this->SPI_Handler_ == nullptr) // 检查SPI句柄是否为nullptr
    {
        return PS2_ERROR; // 如果是，则返回错误
    }

    uint8_t data[9] = {0}; // 用于接收数据的变量

    HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_RESET); // 拉低CS引脚，开始通信

    // 发送命令并接收数据
    if (HAL_SPI_TransmitReceive(this->SPI_Handler_, &this->cmd_[0], &data[0], 1, 1000) != HAL_OK)
    {
        HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 发送失败，拉高CS引脚
        // 重置PS2的按键状态
        this->ps2_data_ = {0}; // 重置PS2控制器数据
        return PS2_ERROR; // 如果发送失败，则返回错误
    }
    delayUS(10); // 等待10微秒

    if (HAL_SPI_TransmitReceive(this->SPI_Handler_, &this->cmd_[1], &data[1], 1, 1000) != HAL_OK)
    {
        HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 发送失败，拉高CS引脚
        // 重置PS2的按键状态
        this->ps2_data_ = {0}; // 重置PS2控制器数据
        return PS2_ERROR; // 返回错误
    }
    if(data[1] == 0x41)
    {
        ps2_data_.mode = GREEN_MODE; // 设置为绿灯模式
    }
    else if(data[1] == 0x73)
    {
        ps2_data_.mode = RED_MODE; // 设置为红灯模式
    }
    else
    {
        HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 如果返回值不是0x41或0x73，拉高CS引脚
        // 重置PS2的按键状态
        this->ps2_data_ = {0}; // 重置PS2控制器数据
        return PS2_ERROR; // 返回错误
    }
    delayUS(10); // 等待10微秒

    if (HAL_SPI_TransmitReceive(this->SPI_Handler_, &this->cmd_[2], &data[2], 1, 1000) != HAL_OK)
    {
        HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 发送失败，拉高CS引脚
        // 重置PS2的按键状态
        this->ps2_data_ = {0}; // 重置PS2控制器数据
        return PS2_ERROR; // 返回错误
    }
    delayUS(10); // 等待10微秒

    if(data[2] != 0x5A)
    {
        HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 如果返回值不是0x5A，拉高CS引脚
        // 重置PS2的按键状态
        this->ps2_data_ = {0}; // 重置PS2控制器数据
        return PS2_ERROR; // 返回错误
    }

    for(uint8_t i = 3; i < 9; i++)
    {
        if (HAL_SPI_TransmitReceive(this->SPI_Handler_, &this->cmd_[2], &data[i], 1, 1000) != HAL_OK)
        {
            HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 发送失败，拉高CS引脚
            // 重置PS2的按键状态
            this->ps2_data_ = {0}; // 重置PS2控制器数据
            return PS2_ERROR; // 返回错误
        }
        delayUS(10); // 等待10微秒
    }

    // 处理数据3 按键顺序从低位到高位SELECT L3 R3 START UP RIGHT DOWN LEFT
    ps2_data_.SELECT = (data[3] & 0x01) ? BUTTON_OFF : BUTTON_ON; // SELECT按键
    ps2_data_.L3 = (data[3] & 0x02) ? BUTTON_OFF : BUTTON_ON; // L3按键
    ps2_data_.R3 = (data[3] & 0x04) ? BUTTON_OFF : BUTTON_ON; // R3按键
    ps2_data_.START = (data[3] & 0x08) ? BUTTON_OFF : BUTTON_ON; // START按键
    ps2_data_.UP = (data[3] & 0x10) ? BUTTON_OFF : BUTTON_ON; // UP按键
    ps2_data_.RIGHT = (data[3] & 0x20) ? BUTTON_OFF : BUTTON_ON; // RIGHT按键
    ps2_data_.DOWN = (data[3] & 0x40) ? BUTTON_OFF : BUTTON_ON; // DOWN按键
    ps2_data_.LEFT = (data[3] & 0x80) ? BUTTON_OFF : BUTTON_ON; // LEFT按键

    // 处理数据4 按键顺序从低位到高位 L2 R2 L1 R1 Y B A X
    ps2_data_.L2 = (data[4] & 0x01) ? BUTTON_OFF : BUTTON_ON; // L2按键
    ps2_data_.R2 = (data[4] & 0x02) ? BUTTON_OFF : BUTTON_ON; // R2按键
    ps2_data_.L1 = (data[4] & 0x04) ? BUTTON_OFF : BUTTON_ON; // L1按键
    ps2_data_.R1 = (data[4] & 0x08) ? BUTTON_OFF : BUTTON_ON; // R1按键
    ps2_data_.Y = (data[4] & 0x10) ? BUTTON_OFF : BUTTON_ON; // Y按键
    ps2_data_.B = (data[4] & 0x20) ? BUTTON_OFF : BUTTON_ON; // B按键
    ps2_data_.A = (data[4] & 0x40) ? BUTTON_OFF : BUTTON_ON; // A按键
    ps2_data_.X = (data[4] & 0x80) ? BUTTON_OFF : BUTTON_ON; // X按键

    // 处理数据5-8 左摇杆X轴
    if(ps2_data_.mode == GREEN_MODE) // 如果是绿灯模式
    {
        
    }
    else if(ps2_data_.mode == RED_MODE) // 如果是红灯模式
    {
        // 将0x00~0xff转化为-128~127的值
        ps2_data_.left_joystick_x = (int8_t)(data[5] - 128); // 左摇杆X轴
        ps2_data_.left_joystick_y = (int8_t)(data[6] - 128); // 左摇杆Y轴
        ps2_data_.right_joystick_x = (int8_t)(data[7] - 128); // 右摇杆X轴
        ps2_data_.right_joystick_y = (int8_t)(data[8] - 128); // 右摇杆Y轴
    }

    HAL_GPIO_WritePin(GPIOA, PS2_CS_Pin, GPIO_PIN_SET); // 拉高CS引脚，结束通信

    return PS2_OK; // 返回成功
}