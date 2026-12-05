#include "app_freertos_task.h"
#include "com_debug.h"
#include "app_data_receive.h"
#include "app_drive.h"
#include "app_det_person.h"

// 测试任务
void test_task( void *args );
#define TEST_TASK_STACK_SIZE 128
#define TEST_TASK_PRIORITY 1
#define TEST_TASK_NAME "test_task"
#define TEST_TASK_PERIOD 1000
TaskHandle_t test_task_handle;

// 通讯任务
void comm_task( void *args );
#define COMM_TASK_STACK_SIZE 128
#define COMM_TASK_PRIORITY 2
#define COMM_TASK_NAME "comm_task"
#define COMM_TASK_PERIOD 6
TaskHandle_t comm_task_handle;

// 电机驱动任务
void driver_task( void *args );
#define DRIVER_TASK_STACK_SIZE 128
#define DRIVER_TASK_PRIORITY 3
#define DRIVER_TASK_NAME "driver_task"
#define DRIVER_TASK_PERIOD 6
TaskHandle_t driver_task_handle;

// 人体检测任务
void det_person_task( void *args );
#define DET_PERSON_TASK_STACK_SIZE 128
#define DET_PERSON_TASK_PRIORITY 4
#define DET_PERSON_TASK_NAME "det_person_task"
#define DET_PERSON_TASK_PERIOD 6
TaskHandle_t det_person_task_handle;

void app_freertos_start(void)
{
    // 创建测试任务
    // xTaskCreate(test_task, 
    //     TEST_TASK_NAME, 
    //     TEST_TASK_STACK_SIZE, 
    //     NULL, 
    //     TEST_TASK_PRIORITY, 
    //     &test_task_handle);

    // 创建通讯任务
    // xTaskCreate(comm_task, 
    //     COMM_TASK_NAME, 
    //     COMM_TASK_STACK_SIZE, 
    //     NULL, 
    //     COMM_TASK_PRIORITY, 
    //     &comm_task_handle);

    // 创建电机驱动任务
    // xTaskCreate(driver_task,
    //     DRIVER_TASK_NAME,
    //     DRIVER_TASK_STACK_SIZE,
    //     NULL,
    //     DRIVER_TASK_PRIORITY,
    //     &driver_task_handle);
    
    // 创建人体检测任务
    xTaskCreate(det_person_task,
        DET_PERSON_TASK_NAME,
        DET_PERSON_TASK_STACK_SIZE,
        NULL,
        DET_PERSON_TASK_PRIORITY,
        &det_person_task_handle);

    vTaskStartScheduler();
}

void test_task( void *args )
{
    while (1)
    {
        DEBUG_PRINTF("test_task running\n");
        vTaskDelay(TEST_TASK_PERIOD);
    }
}

void comm_task(void *args)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1)
    {
        // 接收数据
        uint8_t res = app_receive_data();

        // 处理连接状态
        app_process_connect_state(res);

        // 收到关机指令，通知电源任务关机
        // if(remote_data.shutdown == 1)
        // {
        //     xTaskNotifyGive(power_task_handle);
        // }

        // 处理飞行状态
        app_process_flight_state();

        vTaskDelayUntil(&xLastWakeTime, COMM_TASK_PERIOD);
    }
}

void driver_task(void *args)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    app_drive_init();
    while (1)
    {
        // 按顺序测试电机
        // app_drive_test_seq();

        app_drive_run();

        vTaskDelayUntil(&xLastWakeTime, DRIVER_TASK_PERIOD);
    }
}

void det_person_task(void *args)
{
    app_det_person_init();
    for (;;)
    {
        /*
         * 等待 IDLE、DMA 半传输或 DMA 传输完成通知
         */
        ulTaskNotifyTake(
            pdTRUE,
            portMAX_DELAY
        );

        /*
         * 读取并处理 DMA 新接收的数据
         */
        app_det_person_process_data();
    }
}
