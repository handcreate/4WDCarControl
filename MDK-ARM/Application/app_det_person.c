#include "app_det_person.h"
#include "per_uart3.h"
#include "com_debug.h"
#include "string.h"
#include "FreeRTOS.h"
#include "task.h"

/* 发送端每个目标固定 12 字节：class、score、4 个 u16 坐标、保留 u16 */
#define DET_OBJ_WIRE_BYTES 12
#define DET_HDR_BYTES      7
#define DET_MAGIC0         0xA5
#define DET_MAGIC1         0x5A

// 分析状态机
typedef enum
{
    DET_ST_MAGIC0 = 0,
    DET_ST_MAGIC1,
    DET_ST_HDR,
    DET_ST_OBJ,
    DET_ST_CRC
} det_parse_state_t;

static det_parse_state_t s_state = DET_ST_MAGIC0;
static uint16_t s_crc = 0xFFFF;
static uint8_t s_hdr[DET_HDR_BYTES];
static uint8_t s_hdr_len = 0;
static uint8_t s_obj[DET_OBJ_WIRE_BYTES];
static uint8_t s_obj_len = 0;
static uint8_t s_obj_index = 0;
static uint8_t s_crc_buf[2];
static uint8_t s_crc_len = 0;
static uint8_t s_count_warned = 0;

static app_det_result_t s_build;
static app_det_result_t s_result;
static uint32_t s_result_seq = 0;

static uint16_t det_read_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t det_read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
        | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16)
        | ((uint32_t)p[3] << 24);
}

/* CRC-16/MODBUS，初值 0xFFFF，多项式 0xA001，结果按小端放在帧尾 */
static void det_crc_feed(uint8_t byte)
{
    s_crc ^= byte;
    for (uint8_t bit = 0; bit < 8; bit++)
    {
        if ((s_crc & 0x0001U) != 0U)
        {
            s_crc = (uint16_t)((s_crc >> 1) ^ 0xA001U);
        }
        else
        {
            s_crc >>= 1;
        }
    }
}

static void det_parser_reset(void)
{
    s_state = DET_ST_MAGIC0;
    s_crc = 0xFFFF;
    s_hdr_len = 0;
    s_obj_len = 0;
    s_obj_index = 0;
    s_crc_len = 0;
}

static void det_publish(void)
{
    // uint8_t i;

    s_build.tick_ms = HAL_GetTick();

    // 这里使用临界区域，避免多任务同时访问 s_result 引起一致性问题
    taskENTER_CRITICAL();
    s_result_seq++;
    if (s_result_seq == 0U)
    {
        s_result_seq = 1U;
    }
    s_build.seq = s_result_seq;
    s_result = s_build;
    taskEXIT_CRITICAL();

    // DEBUG_PRINTF("det seq=%u frame=%u count=%u v=%u t=%u\r\n",
    //              (unsigned)s_build.seq,
    //              (unsigned)s_build.frame_index,
    //              (unsigned)s_build.count,
    //              (unsigned)s_build.version,
    //              (unsigned)s_build.type);

    // for (i = 0; i < s_build.count; i++)
    // {
    //     const app_det_obj_t *obj = &s_build.objects[i];
    //     DEBUG_PRINTF("  [%u] class=%u score=%u x1=%u y1=%u x2=%u y2=%u\r\n",
    //                  (unsigned)i,
    //                  (unsigned)obj->category,
    //                  (unsigned)obj->score,
    //                  (unsigned)obj->x1,
    //                  (unsigned)obj->y1,
    //                  (unsigned)obj->x2,
    //                  (unsigned)obj->y2);
    // }
}

static void det_parser_feed(uint8_t byte);

static void det_parser_rescan(const uint8_t *data, uint8_t len)
{
    uint8_t i;

    det_parser_reset();
    for (i = 0; i < len; i++)
    {
        det_parser_feed(data[i]);
    }
}

static void det_parser_feed(uint8_t byte)
{
    switch (s_state)
    {
    case DET_ST_MAGIC0:
        if (byte == DET_MAGIC0)
        {
            s_crc = 0xFFFF;
            det_crc_feed(byte);
            s_state = DET_ST_MAGIC1;
        }
        break;

    case DET_ST_MAGIC1:
        if (byte == DET_MAGIC1)
        {
            det_crc_feed(byte);
            s_hdr_len = 0;
            s_state = DET_ST_HDR;
        }
        else if (byte == DET_MAGIC0)
        {
            s_crc = 0xFFFF;
            det_crc_feed(byte);
            s_state = DET_ST_MAGIC1;
        }
        else
        {
            s_state = DET_ST_MAGIC0;
        }
        break;

    case DET_ST_HDR:
        det_crc_feed(byte);
        s_hdr[s_hdr_len++] = byte;
        if (s_hdr_len < DET_HDR_BYTES)
        {
            break;
        }

        s_build.version = s_hdr[0];
        s_build.type = s_hdr[1];
        s_build.frame_index = det_read_u32_le(&s_hdr[2]);
        s_build.count = s_hdr[6];
        s_obj_index = 0;
        s_obj_len = 0;

        if (s_build.count > APP_DET_OBJ_MAX)
        {
            uint8_t hdr[DET_HDR_BYTES];

            if (s_count_warned == 0U)
            {
                s_count_warned = 1U;
                DEBUG_PRINTF("det count %u exceeds %u\r\n",
                             (unsigned)s_build.count,
                             (unsigned)APP_DET_OBJ_MAX);
            }
            memcpy(hdr, s_hdr, DET_HDR_BYTES);
            det_parser_rescan(hdr, DET_HDR_BYTES);
            break;
        }

        memset(s_build.objects, 0, sizeof(s_build.objects));
        if (s_build.count == 0U)
        {
            s_crc_len = 0;
            s_state = DET_ST_CRC;
        }
        else
        {
            s_state = DET_ST_OBJ;
        }
        break;

    case DET_ST_OBJ:
        det_crc_feed(byte);
        s_obj[s_obj_len++] = byte;
        if (s_obj_len < DET_OBJ_WIRE_BYTES)
        {
            break;
        }

        if (s_obj_index < APP_DET_OBJ_MAX)
        {
            app_det_obj_t *obj = &s_build.objects[s_obj_index];
            obj->category = s_obj[0];
            obj->score = s_obj[1];
            obj->x1 = det_read_u16_le(&s_obj[2]);
            obj->y1 = det_read_u16_le(&s_obj[4]);
            obj->x2 = det_read_u16_le(&s_obj[6]);
            obj->y2 = det_read_u16_le(&s_obj[8]);
        }

        s_obj_index++;
        s_obj_len = 0;
        if (s_obj_index >= s_build.count)
        {
            s_crc_len = 0;
            s_state = DET_ST_CRC;
        }
        break;

    case DET_ST_CRC:
        s_crc_buf[s_crc_len++] = byte;
        if (s_crc_len < 2U)
        {
            break;
        }

        {
            uint16_t rx_crc = det_read_u16_le(s_crc_buf);
            uint8_t crc_bytes[2];

            crc_bytes[0] = s_crc_buf[0];
            crc_bytes[1] = s_crc_buf[1];
            if (rx_crc == s_crc)
            {
                det_publish();
                det_parser_reset();
            }
            else
            {
                DEBUG_PRINTF("det crc mismatch calc=%04X rx=%04X\r\n",
                             (unsigned)s_crc,
                             (unsigned)rx_crc);
                det_parser_rescan(crc_bytes, 2U);
            }
        }
        break;

    default:
        det_parser_reset();
        break;
    }
}

/**
 * @brief 接收数据回调，替换默认函数实现
 */
void per_uart3_on_data(const uint8_t *data, size_t len)
{
    size_t i;

    if (data == NULL || len == 0U)
    {
        return;
    }

    for (i = 0; i < len; i++)
    {
        det_parser_feed(data[i]);
    }
}

/**
 * @brief 初始化
 */
void app_det_person_init(void)
{
    memset(&s_build, 0, sizeof(s_build));
    memset(&s_result, 0, sizeof(s_result));
    s_result_seq = 0;
    s_count_warned = 0;
    det_parser_reset();

    per_uart3_init();
}

/**
 * @brief 处理接收数据
 */
void app_det_person_process_data(void)
{
    per_uart3_process_rx_data();
}

uint32_t app_det_person_copy_result(app_det_result_t *out)
{
    uint32_t seq;

    taskENTER_CRITICAL();
    seq = s_result_seq;
    if (out != NULL)
    {
        *out = s_result;
    }
    taskEXIT_CRITICAL();

    return seq;
}
