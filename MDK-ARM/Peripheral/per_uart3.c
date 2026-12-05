#include "per_uart3.h"
#include "FreeRTOS.h"
#include "task.h"

/* DMA 接收缓冲区大小 */
static uint8_t uart3_dma_rx_buffer[UART3_DMA_RX_SIZE];

/* DMA 上次读取位置 */
static uint16_t uart3_old_pos = 0;

extern TaskHandle_t det_person_task_handle;

/**
 * @brief 通知 USART3 接收任务
 *
 * 可以从 USART3 或 DMA 中断中调用。
 */
void per_uart3_rx_event_from_isr(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (det_person_task_handle != NULL)
    {
        vTaskNotifyGiveFromISR(
            det_person_task_handle,
            &xHigherPriorityTaskWoken
        );

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

/**
 * @brief HAL DMA 半传输回调
 */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        per_uart3_rx_event_from_isr();
    }
}

/**
 * @brief HAL DMA 传输完成回调
 *
 * DMA 为 Circular 模式，因此传输完成后会自动重新从缓冲区头部写入。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        per_uart3_rx_event_from_isr();
    }
}

/**
 * @brief 初始化 USART3，并启动 DMA 接收
 * 
 */
void per_uart3_init(void)
{
    HAL_StatusTypeDef status;

    /*
     * 启动 DMA 循环接收
     */
    status = HAL_UART_Receive_DMA(
        &huart3,
        uart3_dma_rx_buffer,
        UART3_DMA_RX_SIZE
    );

    if (status != HAL_OK)
    {
        Error_Handler();
    }

    /*
     * HAL_UART_Receive_DMA() 默认启动 DMA TC/TE 中断。
     * 这里额外开启 HT 半传输中断。
     */
    __HAL_DMA_ENABLE_IT(huart3.hdmarx, DMA_IT_HT);

    /*
     * 开启 USART3 IDLE 空闲中断
     */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);

    uart3_old_pos = 0;
}

/**
 * @brief 获取 DMA 当前写入位置
 */
static uint16_t uart3_get_dma_pos(void)
{
    uint16_t pos;

    pos = UART3_DMA_RX_SIZE -
          __HAL_DMA_GET_COUNTER(huart3.hdmarx);

    if (pos >= UART3_DMA_RX_SIZE)
    {
        pos = 0;
    }

    return pos;
}


/**
 * @brief 处理 DMA 新接收的数据
 */
void per_uart3_process_rx_data(void)
{
    uint16_t pos;

    pos = uart3_get_dma_pos();

    if (pos == uart3_old_pos)
    {
        return;
    }

    if (pos > uart3_old_pos)
    {
        /*
         * 数据没有发生 DMA 缓冲区回绕
         */
        per_uart3_on_data(
            &uart3_dma_rx_buffer[uart3_old_pos],
            pos - uart3_old_pos
        );
    }
    else
    {
        /*
         * 数据发生 DMA 缓冲区回绕
         * 分为尾部和头部两段处理
         */

        per_uart3_on_data(
            &uart3_dma_rx_buffer[uart3_old_pos],
            UART3_DMA_RX_SIZE - uart3_old_pos
        );

        if (pos > 0)
        {
            per_uart3_on_data(
                &uart3_dma_rx_buffer[0],
                pos
            );
        }
    }

    uart3_old_pos = pos;
}

/**
 * @brief 默认接收数据回调
 *
 * 用户可以在其他 C 文件中实现同名函数覆盖此弱定义。
 */
__weak void per_uart3_on_data(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
}
