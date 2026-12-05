#include "app_det_person.h"
#include "per_uart3.h"
#include "com_debug.h"

void per_uart3_on_data(const uint8_t *data, size_t len)
{
    printf("USART3 RX: ");

    for (size_t i = 0; i < len; i++)
    {
        printf("%02X ", data[i]);
    }

    printf("\r\n");
}

void app_det_person_init(void)
{
    per_uart3_init();
}

void app_det_person_process_data(void)
{
    per_uart3_process_rx_data();
}
