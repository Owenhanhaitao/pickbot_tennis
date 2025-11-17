/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */
uint8_t CAN_RX_BUF[64];
uint8_t CAN_TX_BUF1[8];
uint8_t CAN_TX_BUF2[8];
CAN_RxHeaderTypeDef RxMessage;
CAN_TxHeaderTypeDef TxMessage;
/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_10TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
 CAN_FilterTypeDef filter1;
	filter1.SlaveStartFilterBank = 14;
	filter1.FilterBank           = 0;                      //滤波器编号
	filter1.FilterMode           = CAN_FILTERMODE_IDMASK;  //掩码模式
	filter1.FilterScale          = CAN_FILTERSCALE_32BIT;
	filter1.FilterIdHigh         = 0x0000;
	filter1.FilterIdLow          = 0x0000;
	filter1.FilterMaskIdHigh     = 0x0000;
	filter1.FilterMaskIdLow      = 0x0000;
	filter1.FilterFIFOAssignment = CAN_FILTER_FIFO0;       //FIFO0
	filter1.FilterActivation     = CAN_FILTER_ENABLE;

	if(HAL_CAN_ConfigFilter(&hcan1,&filter1)!=HAL_OK)
	{
		Error_Handler();
	}
	if((HAL_CAN_Start(&hcan1))==HAL_OK)//启动CAN1
	{
		HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);//使能中断
	}
  /* USER CODE END CAN1_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *CanHandle){
	if (CanHandle->Instance==CAN1){
		uint8_t data[8];
		HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxMessage, data);
		switch (RxMessage.StdId){
				case 0x201:
					for(int i = 0; i < 8 ;i++){
						CAN_RX_BUF[i] = data[i];
					}
					Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
				//	Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x202:
					for(int i = 8; i < 16; i++){
						CAN_RX_BUF[i] = data[i - 8];
					}
					Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
				//	Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x203:
					for(int i = 16; i < 24; i++){
						CAN_RX_BUF[i] = data[i - 16];
					}
					Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
			//		Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x204:
					for(int i = 24; i < 32; i++){
						CAN_RX_BUF[i] = data[i - 24];
					}
					Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
			//		Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x205:
					for(int i = 32; i < 40; i++){
						CAN_RX_BUF[i] = data[i - 32];
					}
					Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
			//		Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x206:
					for(int i = 40; i < 48; i++){
						CAN_RX_BUF[i] = data[i - 40];
					}
					Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
			//							Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x207:
					for(int i = 48; i < 56; i++){
						CAN_RX_BUF[i] = data[i - 48];
					}Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
		//			Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;

				case 0x208:
					for(int i = 56; i < 64; i++){
						CAN_RX_BUF[i] = data[i - 56];
					}Can_Send_Msg(CAN_TX_BUF1, 8, 0x200);
		//			Can_Send_Msg(CAN_TX_BUF2, 8, 0x1FF);
					break;
			}
	}
}

void Can_Send_Msg(uint8_t* msg, uint8_t len, uint16_t id)
{
	uint32_t timeout = 0xFFFF; // 设置超时计数??
  TxMessage.StdId=id;					 // 标准标识??
  TxMessage.ExtId=0x200;				   // 设置扩展标示??
  TxMessage.IDE=CAN_ID_STD; // 标准??
  TxMessage.RTR=CAN_RTR_DATA;		 // 数据??
  TxMessage.DLC=len;						// 要发送的数据长度
  uint32_t TxMailBox;
  if (HAL_CAN_AddTxMessage(&hcan1, &TxMessage, msg, &TxMailBox) != HAL_OK) {
          Error_Handler();
	} else {
			// 等待直到消息发???完成或超时
			while (HAL_CAN_IsTxMessagePending(&hcan1, TxMailBox) && timeout--) {
			}
			//HAL_CAN_IsTxMessagePending(&hcan1, TxMailBox);
			if (timeout == 0) {
					Error_Handler();
			}
	}
}
/* USER CODE END 1 */
