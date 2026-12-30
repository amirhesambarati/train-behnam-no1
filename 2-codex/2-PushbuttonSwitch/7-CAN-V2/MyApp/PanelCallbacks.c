/* If the project already defines these HAL callbacks, merge their bodies. */
#include "CurrentMeasurement.h"
#include "PanelCAN.h"
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h) { CM_ScanISR(h,0); }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h) { CM_ScanISR(h,1); }
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *h) { CM_ErrorISR(h); }
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h) { PC_RxISR(h); }
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *h) { PC_ErrorISR(h); }
#define TX_CALLBACK(N) \
void HAL_CAN_TxMailbox##N##CompleteCallback(CAN_HandleTypeDef *h) { PC_TxISR(h,CAN_TX_MAILBOX##N,1); } \
void HAL_CAN_TxMailbox##N##AbortCallback(CAN_HandleTypeDef *h) { PC_TxISR(h,CAN_TX_MAILBOX##N,0); }
TX_CALLBACK(0)
TX_CALLBACK(1)
TX_CALLBACK(2)
