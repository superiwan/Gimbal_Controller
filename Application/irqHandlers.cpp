#include "usart.h"
#include "IMU.h"

extern "C"
{
    void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
}


uint8_t IMU_uartRxBuffer;
uint8_t commUARTBuffer[32];

extern void commUARTCallback(char *buf);

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == huart1.Instance)
    {
        IMU_PutByte(IMU_uartRxBuffer);
        HAL_UART_Receive_DMA(&huart1,&IMU_uartRxBuffer,1);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart->Instance == huart6.Instance)
    {
        
        commUARTCallback((char *)commUARTBuffer);        
    }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6,commUARTBuffer,32);
}