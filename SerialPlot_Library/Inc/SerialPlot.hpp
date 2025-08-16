/****************************************************************************
 * @brief   SerialPlot
 * @version 1.0
 * @date    2025.6.24
 * @param	 none
 * @retval  none
 * @author  zyicome
 * SerialPlot程序使用说明
 * 1. 初始化SerialPlot对象 - SerialPlot serialplot;
 * 2. 设置UART - serialplot.setUART(&huart1, Rx_Buffer, Rx_Buffer_Size, Callback_Function);
 * 3. 发送数据 - serialplot.sendData(Tx_Buffer, Tx_Buffer_Size);
 * 注意事项：
 * SerialPlot使用DMA接收数据，回调函数会在接收到数据后被调用。
 * 需要自己编写串口回调函数来处理接收到的数据。例：
 * void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
    {
        if (huart->Instance == USART2) // 如果是USART2接收事件
        {
            UART2_serialplot.UART_manager_->Callback_Function(
                UART2_serialplot.UART_manager_->Rx_Buffer,
                UART2_serialplot.UART_manager_->Rx_Buffer_Size
            );
            HAL_UARTEx_ReceiveToIdle_DMA(
                huart, 
                UART2_serialplot.UART_manager_->Rx_Buffer, 
                UART2_serialplot.UART_manager_->Rx_Buffer_Size
            );
        }
    }
*/

#ifndef SERIALPLOT_HPP_
#define SERIALPLOT_HPP_

extern "C" {
    #include "usart.h"
}

typedef void (*UART_Call_Back)(uint8_t *Buffer, uint16_t Length);

struct UARTManager
{
    UART_HandleTypeDef *UART_Handler;
    uint8_t *Rx_Buffer;
    uint16_t Rx_Buffer_Size;
    UART_Call_Back Callback_Function;
};

class SerialPlot
{
public:
    SerialPlot();
    void setUART(UART_HandleTypeDef *UART_Handler, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size, UART_Call_Back Callback_Function);
    uint8_t sendData(uint8_t *Tx_Buffer, uint16_t Tx_Buffer_Size);

    UARTManager *UART_manager_;
};

#endif // !SERIALPLOT_HPP_