#ifndef __PER_UART3_H__
#define __PER_UART3_H__

#include "usart.h"

/* DMA 接收缓冲区大小 */
#define UART3_DMA_RX_SIZE       512

void per_uart3_init(void);

/**
 * @brief 通知 USART3 接收任务
 *
 * 可以从 USART3 或 DMA 中断中调用。
 */
void per_uart3_rx_event_from_isr(void);

/**
 * @brief 处理 DMA 新接收的数据
 */
void per_uart3_process_rx_data(void);

/**
 * @brief 接收数据回调
 */
void per_uart3_on_data(const uint8_t *data, size_t len);

#endif //__PER_UART3_H__
