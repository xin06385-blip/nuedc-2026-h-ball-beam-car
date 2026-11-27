/**
 * @file    usart.h
 * @brief   调试串口初始化与发送函数声明
 * @author  1syY
 * @date    2026-08
 */
#ifndef	__USART_H__
#define __USART_H__

#include "ti_msp_dl_config.h"


void USART_Init(void);

void USART_SendData(unsigned char data);

#endif
