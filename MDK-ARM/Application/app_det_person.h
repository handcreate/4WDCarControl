#ifndef APP_DET_PERSON_H_
#define APP_DET_PERSON_H_

#include "main.h"

/* 一帧里最多保存的目标数。超过则整帧丢弃并重新找帧头。 */
#define APP_DET_OBJ_MAX 16

/*
 * ESP32 二进制检测帧（小端，CRC16-Modbus）：
 *   0xA5 0x5A | version | type | frame_u32 | count |
 *   count * { class, score, x1_u16, y1_u16, x2_u16, y2_u16, reserved_u16 } |
 *   crc_u16
 * score 为 0~100。坐标是发送端 clamp 后的像素框。
 */
typedef struct
{
    uint8_t category;
    uint8_t score;
    uint16_t x1;
    uint16_t y1;
    uint16_t x2;
    uint16_t y2;
} app_det_obj_t;

typedef struct
{
    uint32_t seq;
    uint32_t tick_ms;
    uint8_t version;
    uint8_t type;
    uint32_t frame_index;
    uint8_t count;
    app_det_obj_t objects[APP_DET_OBJ_MAX];
} app_det_result_t;

void app_det_person_init(void);

void app_det_person_process_data(void);

/**
 * @brief 拷贝最近一帧 CRC 通过的检测结果
 * @param[out] out  可为 NULL，此时只返回序号
 * @return 结果序号。0 表示还没有收到有效帧
 */
uint32_t app_det_person_copy_result(app_det_result_t *out);

#endif
