/****************************************************************************
 * @brief   JY60
 * @version 1.0
 * @date    2025.8.12
 * @param	 none
 * @retval  none
 * @author  zyicome
 * JY60程序使用说明
 * 1. 初始化JY60对象 - JY60 jy60;
 * 2. 设置UART - jy60.setUART(&huart1, true); // true表示使用DMA
 * 3. 获取数据 - jy60.getData() 或 jy60.getDataDMA();
 * 4. 在主程序中编写DMA回调中断函数的实现，接收数据
 * void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
    {
        if (huart->Instance == USART1) // 如果是USART1接收事件
        {
            // if (jy60.getDataDMA() == JY60_OK) // 通过DMA获取JY60传感器数据
            // {
            //     roll = jy60.imu_datas[0]; // 获取滚转角度
            //     pitch = jy60.imu_datas[1]; // 获取俯仰角度
            //     yaw = jy60.imu_datas[2]; // 获取偏航角度
            // }
            jy60.is_data_update = true; // 设置数据更新标志位为true
            HAL_UARTEx_ReceiveToIdle_DMA(
                huart, 
                jy60.rx_buffer_dma, 
                sizeof(jy60.rx_buffer_dma)
            );
        }
    }
    5. 若是要在定时器中获取数据，可以在定时器中断回调函数中调用jy60.getDataDMA()方法。如果不，那么就在上面串口回调函数中获取数据。
*/

#include "JY60.hpp"

JY60::JY60()
{
    // 初始化JY60传感器数据
    for (int i = 0; i < 3; i++)
    {
        accel_datas[i] = 0.0f; // 加速度计数据初始化为0
        gyro_datas[i] = 0.0f; // 陀螺仪数据初始化为0
        imu_datas[i] = 0.0f; // IMU数据初始化为0
    }
    UART_Handler_ = nullptr; // 初始化UART句柄为nullptr
    is_sending = false; // 初始化发送标志位为false
    is_data_update = false; // 初始化数据更新标志位为false
}

int JY60::setUART(UART_HandleTypeDef *UART_Handler, bool is_DMA)
{
    if (UART_Handler == nullptr)
    {
        return JY60_ERROR; // 错误处理：传入的UART句柄为空
    }
    // 因为JY60的传输波特率是9600，所以需要设置UART的波特率为9600
    UART_Handler->Init.BaudRate = 9600; // 设置波特率为9600
    if (HAL_UART_Init(UART_Handler) != HAL_OK)
    {
        return JY60_ERROR; // 错误处理：UART初始化失败
    }
    UART_Handler_ = UART_Handler;
    if (is_DMA)
    {
        // 使用DMA接收数据
        HAL_UARTEx_ReceiveToIdle_DMA(
            UART_Handler_, 
            rx_buffer_dma, 
            sizeof(rx_buffer_dma)
        );
        __HAL_DMA_DISABLE_IT(UART_Handler_->hdmarx, DMA_IT_HT); // 禁用半传输中断
        __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); // 使能IDLE中断
    }
    return JY60_OK;
}

// 通过串口获取JY60传感器数据
// 串口数据类型：0x55+TYPE+DATA1L+DATA1H+DATA2L+DATA2H+DATA3L+DATA3H+DATA4L+DATA4H+SUMCRC
// 一串数据总共11帧，头帧0x55 第二帧TYPE分别为加速度计为0x51，角速度计为0x52，角度数据为0x53, 第三到第四帧为数据，数据为低8位在前，高8位在后
// 第十一帧为校验和：校验方法：SUMCRC=0x55+TYPE+DATA1L+DATA1H+DATA2L+DATA2H+DATA3L+DATA3H+DATA4L+DATA4H
// data读取方法：DATA1=(short)((short)DATA1H<<8|DATA1L)。这里一定要注意DATA1H需要先强制转换为一个有符号的short类型的数据以后再移位，并且DATA1的数据类型也是有符号的short类型，这样才能表示出负数。
int JY60::getData()
{
    if (UART_Handler_ == nullptr)
    {
        return JY60_ERROR; // 错误处理：UART句柄未设置
    }

    if (is_sending)
    {
        return JY60_ERROR; // 错误处理：正在发送数据，不能接收数据
    }

    uint8_t pos = 0; // 接收数据的位置
    bool data_received = false; // 标志位，表示是否接收到数据

    // 接收数据
    HAL_UART_Receive(UART_Handler_, rx_buffer, sizeof(rx_buffer), 1000); // 1000ms超时

    // 循环得到三项数据, 一次解析50个字节的数据
    while(pos < sizeof(rx_buffer))
    {
        // 检查数据头是否为0x55
        if (rx_buffer[pos] == 0x55)
        {
            pos++; // 跳过数据头
            // 检查数据类型
            if (pos >= sizeof(rx_buffer) || (rx_buffer[pos] != 0x51 && rx_buffer[pos] != 0x52 && rx_buffer[pos] != 0x53))
            {
                return JY60_ERROR; // 错误处理：数据类型不正确
            }
            uint8_t data_type = rx_buffer[pos];
            pos++; // 跳过数据类型
            // 检查数据长度
            if (uint8_t(pos + 8) >= sizeof(rx_buffer)) 
            {
                // 长度不足，返回
                return JY60_OK; // 可能是数据不完整，等待下一次接收
            }
            // 检查校验和
            uint8_t checksum = (0x55 + data_type + rx_buffer[pos] + rx_buffer[pos + 1] + rx_buffer[pos + 2] + 
                                rx_buffer[pos + 3] + rx_buffer[pos + 4] + rx_buffer[pos + 5] + 
                                rx_buffer[pos + 6] + rx_buffer[pos + 7]) % 256;
            if (rx_buffer[pos + 8] != checksum)
            {
                // 跳过当前数据包
                pos += 9; // 跳过数据包
                continue; // 继续下一个数据包的处理
            }
            // 读取数据
            for (int i = 0; i < 3; i++)
            {
                uint8_t data_low = rx_buffer[pos + i * 2];
                uint8_t data_high = rx_buffer[pos + i * 2 + 1];
                int16_t data_value = (short)(short(data_high << 8) | data_low); // 将低字节和高字节合并为一个有符号的short类型
                if (data_type == 0x51) // 加速度计数据
                {
                    accel_datas[i] = data_value / 32768.0f * 16.0f; // 转换为g值
                }
                else if (data_type == 0x52) // 陀螺仪数据
                {
                    gyro_datas[i] = data_value / 32768.0f * 2000.0f; // 转换为度每秒
                }
                else if (data_type == 0x53) // IMU数据
                {
                    imu_datas[i] = data_value / 32768.0f * 180.0f; // 转换为度
                }
            }
            // 继续循环下一个数据包
            data_received = true; // 标志位设置为true，表示接收到数据
            pos += 8; // 跳过数据和校验和
        }
        pos++;
    }

    if (!data_received)
    {
        return JY60_ERROR; // 错误处理：没有接收到有效数据
    }
    return JY60_OK; // 成功获取数据
}

int JY60::getDataDMA()
{
    if (UART_Handler_ == nullptr)
    {
        return JY60_ERROR; // 错误处理：UART句柄未设置
    }
    if (is_sending)
    {
        return JY60_ERROR; // 错误处理：正在发送数据，不能接收数据
    }
    if (!is_data_update)
    {
        return JY60_ERROR; // 错误处理：数据未更新
    }

    uint8_t pos = 0; // 接收数据的位置
    bool data_received = false; // 标志位，表示是否接收到数据

    // 循环得到三项数据, 一次解析50个字节的数据
    while(pos < sizeof(rx_buffer_dma))
    {
        // 检查数据头是否为0x55
        if (rx_buffer_dma[pos] == 0x55)
        {
            pos++; // 跳过数据头
            // 检查数据类型
            if (pos >= sizeof(rx_buffer_dma) || (rx_buffer_dma[pos] != 0x51 && rx_buffer_dma[pos] != 0x52 && rx_buffer_dma[pos] != 0x53))
            {
                return JY60_ERROR; // 错误处理：数据类型不正确
            }
            uint8_t data_type = rx_buffer_dma[pos];
            pos++; // 跳过数据类型
            // 检查数据长度
            if (uint8_t(pos + 8) >= sizeof(rx_buffer_dma)) 
            {
                // 长度不足，返回
                return JY60_OK; // 可能是数据不完整，等待下一次接收
            }
            // 检查校验和
            uint8_t checksum = (0x55 + data_type + rx_buffer_dma[pos] + rx_buffer_dma[pos + 1] + rx_buffer_dma[pos + 2] + 
                                rx_buffer_dma[pos + 3] + rx_buffer_dma[pos + 4] + rx_buffer_dma[pos + 5] + 
                                rx_buffer_dma[pos + 6] + rx_buffer_dma[pos + 7]) % 256;
            if (rx_buffer_dma[pos + 8] != checksum)
            {
                // 跳过当前数据包
                pos += 9; // 跳过数据包
                continue; // 继续下一个数据包的处理
            }
            // 读取数据
            for (int i = 0; i < 3; i++)
            {
                uint8_t data_low = rx_buffer_dma[pos + i * 2];
                uint8_t data_high = rx_buffer_dma[pos + i * 2 + 1];
                int16_t data_value = (short)(short(data_high << 8) | data_low); // 将低字节和高字节合并为一个有符号的short类型
                if (data_type == 0x51) // 加速度计数据
                {
                    accel_datas[i] = data_value / 32768.0f * 16.0f; // 转换为g值
                }
                else if (data_type == 0x52) // 陀螺仪数据
                {
                    gyro_datas[i] = data_value / 32768.0f * 2000.0f; // 转换为度每秒
                }
                else if (data_type == 0x53) // IMU数据
                {
                    imu_datas[i] = data_value / 32768.0f * 180.0f; // 转换为度
                }
            }
            // 继续循环下一个数据包
            data_received = true; // 标志位设置为true，表示接收到数据
            pos += 8; // 跳过数据和校验和
        }
        pos++;
    }

    if (!data_received)
    {
        return JY60_ERROR; // 错误处理：没有接收到有效数据
    }
    return JY60_OK; // 成功获取数据
}

// 发送控制指令
// 注意：数据是按照16进制方式发送的，不是ASCII码。
// 头帧0xFF， 第二帧0xAA， 第三帧CMD
int JY60::sendCmd(uint8_t cmd)
{
    if (UART_Handler_ == nullptr)
    {
        return JY60_ERROR; // 错误处理：UART句柄未设置
    }

    is_sending = true; // 设置发送标志位为true

    uint8_t cmd_buffer[3]; // 命令缓冲区
    cmd_buffer[0] = 0xFF; // 头帧
    cmd_buffer[1] = 0xAA; // 第二帧
    cmd_buffer[2] = cmd; // 第三帧为命令

    // 发送命令
    if (HAL_UART_Transmit(UART_Handler_, cmd_buffer, sizeof(cmd_buffer), 1000) != HAL_OK)
    {
        return JY60_ERROR; // 错误处理：发送失败
    }

    is_sending = false; // 发送完成，设置发送标志位为false
    
    return JY60_OK; // 成功发送命令
}

