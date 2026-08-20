#include "FDCAN_IRQHandler.h"

#include "motor.h"
FDCAN_RxHeaderTypeDef RxHeader;
uint8_t RxData[8];
FDCAN_TxHeaderTypeDef TxHeader = {0};

void FDCAN_Send_Response(FDCAN_HandleTypeDef *hcan, uint32_t resp_id, uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef TxHeader;

    TxHeader.Identifier = 0x200;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, data);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0Index)
{
    FDCAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];
 
    if (hfdcan->Instance == FDCAN2)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
                DJmotor_Receive(RxHeader, RxData);
        }
    }
}

// void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
// {
//     if (htim->Instance == TIM2)
//     {
//         DJmotor_Func();
//     }
// }
