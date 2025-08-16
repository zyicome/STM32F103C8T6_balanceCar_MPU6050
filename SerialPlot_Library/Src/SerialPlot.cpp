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

#include "SerialPlot.hpp"

SerialPlot::SerialPlot()
{
    this->UART_manager_ = new UARTManager();
    this->UART_manager_->UART_Handler = nullptr;
    this->UART_manager_->Rx_Buffer = nullptr;
    this->UART_manager_->Rx_Buffer_Size = 0;
    this->UART_manager_->Callback_Function = nullptr;
}

void SerialPlot::setUART(UART_HandleTypeDef *UART_Handler, uint8_t *Rx_Buffer, uint16_t Rx_Buffer_Size, UART_Call_Back Callback_Function)
{
    UART_manager_->UART_Handler = UART_Handler;
    UART_manager_->Rx_Buffer = Rx_Buffer;
    UART_manager_->Rx_Buffer_Size = Rx_Buffer_Size;
    UART_manager_->Callback_Function = Callback_Function;

    HAL_UARTEx_ReceiveToIdle_DMA(
        UART_manager_->UART_Handler,
        UART_manager_->Rx_Buffer,
        UART_manager_->Rx_Buffer_Size
    );
    __HAL_DMA_DISABLE_IT(UART_manager_->UART_Handler->hdmarx, DMA_IT_HT); // 禁用半传输中断
    __HAL_UART_ENABLE_IT(UART_manager_->UART_Handler, UART_IT_IDLE); // 使能IDLE中断
}

uint8_t SerialPlot::sendData(uint8_t *Tx_Buffer, uint16_t Tx_Buffer_Size)
{
    uint8_t status = HAL_UART_Transmit_DMA(UART_manager_->UART_Handler, Tx_Buffer, Tx_Buffer_Size);
    return status;
}