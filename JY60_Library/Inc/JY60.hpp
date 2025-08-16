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

#ifndef JY60_HPP
#define JY60_HPP

extern "C" {
    #include "usart.h"
}

#define JY60_OK 0
#define JY60_ERROR -1

// 控制指令定义
#define JY60_CMD_ZERO_Z 0x52 // Z轴角度归
#define JY60_CMD_ACC_CALIBRATE 0x67 // 加速度计校准
#define JY60_CMD_SLEEP 0x60 // 休眠与解休眠
#define JY60_UART_MODE 0x61 // 串口9600波特率
#define JY60_IIC_MODE 0x62 // IIC模式
#define JY60_UART_MODE_115200 0x63 // 串口115200波特率
#define JY60_UART_MODE_9600 0x64 // 串口9600波特率
#define JY60_HORIZONTAL_INSTALL 0x65 // 水平安装
#define JY60_VERTICAL_INSTALL 0x66 // 垂直安装
// 带宽设置 请查看 JY60手册 https://wit-motion.yuque.com/wumwnr/ltst03/wegquy?#%20%E3%80%8AWT61%E5%8D%8F%E8%AE%AE%E3%80%8B

class JY60
{
public:
    JY60();
    int setUART(UART_HandleTypeDef *UART_Handler, bool is_DMA);
    int getData();
    int getDataDMA();
    int sendCmd(uint8_t cmd);

    UART_HandleTypeDef *UART_Handler_;
    uint8_t rx_buffer[50]; // 接收缓冲区
    bool is_data_update; // 数据更新标志位
    uint8_t rx_buffer_dma[50]; // DMA接收缓冲区
    float accel_datas[3]; // 加速度计数据
    float gyro_datas[3]; // 陀螺仪数据
    float imu_datas[3]; // IMU数据, 三轴角度数据

    bool is_sending;
};

#endif // !JY60_HPP