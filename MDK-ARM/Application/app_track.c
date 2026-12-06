#include "app_track.h"
#include "app_det_person.h"
#include "com_debug.h"
#include "string.h"

#define TRACK_IMG_W            224
#define TRACK_IMG_H            224
#define TRACK_IMG_CX           112

#define TRACK_SCORE_MIN        50
#define TRACK_AREA_MIN         400
#define TRACK_COORD_MAX        400
#define TRACK_IOU_MILLI        150
#define TRACK_DIST_PX          40
#define TRACK_SLEW_PX          24
#define TRACK_SWITCH_FRAMES    3
#define TRACK_COAST_MS         400U
#define TRACK_STALE_MS         500U
#define TRACK_NEAR_BOTTOM      (TRACK_IMG_H - 4)
#define TRACK_TALL_PX          180
#define TRACK_OUT_LIMIT        600
#define TRACK_INTEG_LIMIT      1000000
#define TRACK_DT_MIN_MS        1U
#define TRACK_DT_MAX_MS        30U
#define TRACK_LOG_MS           300U

typedef enum
{
    TRACK_SEARCH = 0,
    TRACK_LOCKED,
    TRACK_COAST
} track_state_t;

typedef struct
{
    int32_t kp_num;
    int32_t kp_den;
    int32_t ki_num;
    int32_t ki_den;
    int32_t kd_num;
    int32_t integ_px_ms;
    int32_t limit;
    int16_t deadzone;
    int16_t prev_err;
    uint8_t has_prev;
} track_pid_t;

static track_state_t s_state = TRACK_SEARCH;
static app_det_obj_t s_goal;
static app_det_obj_t s_lock;
static app_det_obj_t s_pending;
static uint8_t s_pending_count = 0;
static uint32_t s_last_match_ms = 0;
static uint32_t s_ctrl_ms = 0;
static uint32_t s_seen_seq = 0;
static uint32_t s_log_ms = 0;
static track_state_t s_logged_state = TRACK_SEARCH;
static track_pid_t s_pid_x;
static track_pid_t s_pid_y;

static int32_t track_area(const app_det_obj_t *obj)
{
    int32_t w = (int32_t)obj->x2 - (int32_t)obj->x1;
    int32_t h = (int32_t)obj->y2 - (int32_t)obj->y1;

    if (w <= 0 || h <= 0)
    {
        return 0;
    }
    return w * h;
}

static uint8_t track_eligible(const app_det_obj_t *obj)
{
    if (obj->score < TRACK_SCORE_MIN)
    {
        return 0;
    }
    if (obj->x1 > (TRACK_IMG_W - 1) || obj->y1 > (TRACK_IMG_H - 1))
    {
        return 0;
    }
    if (obj->x2 > TRACK_COORD_MAX || obj->y2 > TRACK_COORD_MAX)
    {
        return 0;
    }
    return (track_area(obj) >= TRACK_AREA_MIN) ? 1U : 0U;
}

static int32_t track_iou_milli(const app_det_obj_t *a, const app_det_obj_t *b)
{
    int32_t x1 = ((int32_t)a->x1 > (int32_t)b->x1) ? (int32_t)a->x1 : (int32_t)b->x1;
    int32_t y1 = ((int32_t)a->y1 > (int32_t)b->y1) ? (int32_t)a->y1 : (int32_t)b->y1;
    int32_t x2 = ((int32_t)a->x2 < (int32_t)b->x2) ? (int32_t)a->x2 : (int32_t)b->x2;
    int32_t y2 = ((int32_t)a->y2 < (int32_t)b->y2) ? (int32_t)a->y2 : (int32_t)b->y2;
    int32_t iw = x2 - x1;
    int32_t ih = y2 - y1;
    int32_t inter;
    int32_t uni;

    if (iw <= 0 || ih <= 0)
    {
        return 0;
    }
    inter = iw * ih;
    uni = track_area(a) + track_area(b) - inter;
    if (uni <= 0)
    {
        return 0;
    }
    return inter * 1000 / uni;
}

static int32_t track_dist2(const app_det_obj_t *a, const app_det_obj_t *b)
{
    int32_t ax = ((int32_t)a->x1 + (int32_t)a->x2) / 2;
    int32_t ay = ((int32_t)a->y1 + (int32_t)a->y2) / 2;
    int32_t bx = ((int32_t)b->x1 + (int32_t)b->x2) / 2;
    int32_t by = ((int32_t)b->y1 + (int32_t)b->y2) / 2;
    int32_t dx = ax - bx;
    int32_t dy = ay - by;

    return dx * dx + dy * dy;
}

/* 面积比落在 0.4~2.5 */
static uint8_t track_area_ratio_ok(const app_det_obj_t *locked, const app_det_obj_t *cand)
{
    int32_t la = track_area(locked);
    int32_t ca = track_area(cand);

    if (la <= 0 || ca <= 0)
    {
        return 0;
    }
    if (ca * 5 < la * 2)
    {
        return 0;
    }
    if (ca * 2 > la * 5)
    {
        return 0;
    }
    return 1;
}

static uint8_t track_near(const app_det_obj_t *a, const app_det_obj_t *b)
{
    if (track_iou_milli(a, b) >= TRACK_IOU_MILLI)
    {
        return 1;
    }
    return (track_dist2(a, b) <= (TRACK_DIST_PX * TRACK_DIST_PX)) ? 1U : 0U;
}

static uint8_t track_is_same(const app_det_obj_t *goal, const app_det_obj_t *cand)
{
    if (track_iou_milli(goal, cand) >= TRACK_IOU_MILLI)
    {
        return 1;
    }
    if (track_dist2(goal, cand) <= (TRACK_DIST_PX * TRACK_DIST_PX)
        && track_area_ratio_ok(goal, cand))
    {
        return 1;
    }
    return 0;
}

static int track_find_largest(const app_det_result_t *result)
{
    uint8_t n = result->count;
    uint8_t i;
    int best = -1;
    int32_t best_area = 0;

    if (n > APP_DET_OBJ_MAX)
    {
        n = APP_DET_OBJ_MAX;
    }
    for (i = 0; i < n; i++)
    {
        int32_t area;

        if (!track_eligible(&result->objects[i]))
        {
            continue;
        }
        area = track_area(&result->objects[i]);
        if (area > best_area)
        {
            best_area = area;
            best = (int)i;
        }
    }
    return best;
}

static int track_find_match(const app_det_result_t *result, const app_det_obj_t *goal)
{
    uint8_t n = result->count;
    uint8_t i;
    int best = -1;
    int32_t best_iou = -1;
    int32_t best_dist = 0x7FFFFFFF;

    if (n > APP_DET_OBJ_MAX)
    {
        n = APP_DET_OBJ_MAX;
    }
    for (i = 0; i < n; i++)
    {
        int32_t iou;
        int32_t dist;

        if (!track_eligible(&result->objects[i]))
        {
            continue;
        }
        if (!track_is_same(goal, &result->objects[i]))
        {
            continue;
        }
        iou = track_iou_milli(goal, &result->objects[i]);
        dist = track_dist2(goal, &result->objects[i]);
        if (iou > best_iou || (iou == best_iou && dist < best_dist))
        {
            best_iou = iou;
            best_dist = dist;
            best = (int)i;
        }
    }
    return best;
}

static uint16_t track_slew_u16(uint16_t cur, uint16_t target, uint16_t step)
{
    int32_t delta = (int32_t)target - (int32_t)cur;

    if (delta > (int32_t)step)
    {
        return (uint16_t)(cur + step);
    }
    if (delta < -(int32_t)step)
    {
        return (uint16_t)(cur - step);
    }
    return target;
}

static void track_slew_toward(app_det_obj_t *lock, const app_det_obj_t *target)
{
    lock->x1 = track_slew_u16(lock->x1, target->x1, TRACK_SLEW_PX);
    lock->y1 = track_slew_u16(lock->y1, target->y1, TRACK_SLEW_PX);
    lock->x2 = track_slew_u16(lock->x2, target->x2, TRACK_SLEW_PX);
    lock->y2 = track_slew_u16(lock->y2, target->y2, TRACK_SLEW_PX);
    lock->category = target->category;
    lock->score = target->score;
}

static void track_accept(const app_det_obj_t *meas, uint32_t now, uint8_t snap)
{
    s_goal = *meas;
    if (snap)
    {
        s_lock = *meas;
    }
    else
    {
        track_slew_toward(&s_lock, meas);
    }
    s_state = TRACK_LOCKED;
    s_last_match_ms = now;
    s_pending_count = 0;
}

static void track_note_pending(const app_det_obj_t *alt)
{
    if (s_pending_count > 0U && track_near(&s_pending, alt))
    {
        s_pending = *alt;
        if (s_pending_count < 255U)
        {
            s_pending_count++;
        }
    }
    else
    {
        s_pending = *alt;
        s_pending_count = 1U;
    }
}

static void track_enter_search(void)
{
    s_state = TRACK_SEARCH;
    s_pending_count = 0;
}

static void track_consume_frame(const app_det_result_t *result, uint32_t now)
{
    int index;

    if (s_state == TRACK_SEARCH)
    {
        index = track_find_largest(result);
        if (index >= 0)
        {
            track_accept(&result->objects[index], now, 1U);
        }
        return;
    }

    index = track_find_match(result, &s_goal);
    if (index >= 0)
    {
        track_accept(&result->objects[index], now, 0U);
        return;
    }

    index = track_find_largest(result);
    if (index >= 0)
    {
        track_note_pending(&result->objects[index]);
        if (s_pending_count >= TRACK_SWITCH_FRAMES)
        {
            track_accept(&s_pending, now, 0U);
            return;
        }
    }
    else
    {
        s_pending_count = 0;
    }
    s_state = TRACK_COAST;
}

static void track_errors(const app_det_obj_t *box, int16_t *ex, int16_t *ey)
{
    int32_t cx = ((int32_t)box->x1 + (int32_t)box->x2) / 2;
    int32_t height = (int32_t)box->y2 - (int32_t)box->y1;
    int32_t err_x = cx - TRACK_IMG_CX;
    int32_t err_y = TRACK_IMG_H - (int32_t)box->y2;

    if ((int32_t)box->y2 >= TRACK_NEAR_BOTTOM && height > TRACK_TALL_PX)
    {
        err_y = TRACK_TALL_PX - height;
    }
    *ex = (int16_t)err_x;
    *ey = (int16_t)err_y;
}

static void track_pid_clear(track_pid_t *pid)
{
    pid->integ_px_ms = 0;
    pid->prev_err = 0;
    pid->has_prev = 0;
}

static void track_pid_load_gains(void)
{
    /* 转向：Kp=4，Ki=0.8/s，Kd=0.05s，死区 10px */
    s_pid_x.kp_num = 4;
    s_pid_x.kp_den = 1;
    s_pid_x.ki_num = 4;
    s_pid_x.ki_den = 5000;
    s_pid_x.kd_num = 50;
    s_pid_x.deadzone = 10;
    s_pid_x.limit = TRACK_OUT_LIMIT;

    /* 前进：Kp=3，Ki=0.4/s，Kd=0.02s，死区 12px */
    s_pid_y.kp_num = 3;
    s_pid_y.kp_den = 1;
    s_pid_y.ki_num = 2;
    s_pid_y.ki_den = 5000;
    s_pid_y.kd_num = 20;
    s_pid_y.deadzone = 12;
    s_pid_y.limit = TRACK_OUT_LIMIT;
}

static int16_t track_pid_step(track_pid_t *pid, int16_t err, uint32_t dt_ms)
{
    int32_t p;
    int32_t i;
    int32_t d;
    int32_t u;

    if (err > -pid->deadzone && err < pid->deadzone)
    {
        err = 0;
    }
    if (err == 0)
    {
        pid->prev_err = 0;
        pid->has_prev = 1U;
        return 0;
    }

    p = pid->kp_num * (int32_t)err / pid->kp_den;
    i = pid->ki_num * pid->integ_px_ms / pid->ki_den;
    if (pid->has_prev)
    {
        d = pid->kd_num * ((int32_t)err - (int32_t)pid->prev_err) / (int32_t)dt_ms;
    }
    else
    {
        d = 0;
    }

    u = p + i + d;
    if (u > pid->limit)
    {
        u = pid->limit;
    }
    else if (u < -pid->limit)
    {
        u = -pid->limit;
    }

    if ((u < pid->limit && u > -pid->limit)
        || (u >= pid->limit && err < 0)
        || (u <= -pid->limit && err > 0))
    {
        pid->integ_px_ms += (int32_t)err * (int32_t)dt_ms;
        if (pid->integ_px_ms > TRACK_INTEG_LIMIT)
        {
            pid->integ_px_ms = TRACK_INTEG_LIMIT;
        }
        else if (pid->integ_px_ms < -TRACK_INTEG_LIMIT)
        {
            pid->integ_px_ms = -TRACK_INTEG_LIMIT;
        }
    }

    pid->prev_err = err;
    pid->has_prev = 1U;
    return (int16_t)u;
}

static int16_t track_clamp(int32_t value, int32_t limit)
{
    if (value > limit)
    {
        return (int16_t)limit;
    }
    if (value < -limit)
    {
        return (int16_t)(-limit);
    }
    return (int16_t)value;
}

static void track_log(uint32_t now, int16_t ex, int16_t ey, int16_t v, int16_t w)
{
    int cx = 0;
    int y2 = 0;

    if (s_state == s_logged_state && (now - s_log_ms) < TRACK_LOG_MS)
    {
        return;
    }
    if (s_state == TRACK_SEARCH && s_logged_state == TRACK_SEARCH)
    {
        return;
    }

    if (s_state != TRACK_SEARCH)
    {
        cx = (int)(((int32_t)s_lock.x1 + (int32_t)s_lock.x2) / 2);
        y2 = (int)s_lock.y2;
    }
    DEBUG_PRINTF("track st=%u cx=%d y2=%d ex=%d ey=%d v=%d w=%d\r\n",
                 (unsigned)s_state,
                 cx,
                 y2,
                 (int)ex,
                 (int)ey,
                 (int)v,
                 (int)w);
    s_log_ms = now;
    s_logged_state = s_state;
}

void app_track_reset(void)
{
    memset(&s_goal, 0, sizeof(s_goal));
    memset(&s_lock, 0, sizeof(s_lock));
    memset(&s_pending, 0, sizeof(s_pending));
    s_state = TRACK_SEARCH;
    s_pending_count = 0;
    s_last_match_ms = 0;
    s_seen_seq = 0;
    s_log_ms = 0;
    s_logged_state = TRACK_SEARCH;
    s_ctrl_ms = HAL_GetTick();
    track_pid_clear(&s_pid_x);
    track_pid_clear(&s_pid_y);
    track_pid_load_gains();
}

void app_track_run(int16_t *speed_left, int16_t *speed_right)
{
    app_det_result_t result;
    uint32_t now;
    uint32_t dt;
    int16_t ex = 0;
    int16_t ey = 0;
    int16_t v = 0;
    int16_t w = 0;

    if (speed_left == NULL || speed_right == NULL)
    {
        return;
    }

    now = HAL_GetTick();
    dt = now - s_ctrl_ms;
    s_ctrl_ms = now;
    if (dt < TRACK_DT_MIN_MS)
    {
        dt = TRACK_DT_MIN_MS;
    }
    else if (dt > TRACK_DT_MAX_MS)
    {
        dt = TRACK_DT_MAX_MS;
    }

    app_det_person_copy_result(&result);
    if (result.seq != 0U && result.seq != s_seen_seq)
    {
        if ((now - result.tick_ms) <= TRACK_STALE_MS)
        {
            track_consume_frame(&result, now);
        }
        s_seen_seq = result.seq;
    }

    if (s_state != TRACK_SEARCH)
    {
        if ((now - s_last_match_ms) > TRACK_COAST_MS
            || (result.seq != 0U && (now - result.tick_ms) > TRACK_STALE_MS))
        {
            track_enter_search();
        }
    }

    if (s_state == TRACK_SEARCH)
    {
        track_pid_clear(&s_pid_x);
        track_pid_clear(&s_pid_y);
    }
    else
    {
        track_errors(&s_lock, &ex, &ey);
        w = track_pid_step(&s_pid_x, ex, dt);
        v = track_pid_step(&s_pid_y, ey, dt);
    }

    /* 与遥控一致：右转时右轮更慢，左轮相对更快 */
    *speed_left = track_clamp((int32_t)v - (int32_t)w, TRACK_OUT_LIMIT);
    *speed_right = track_clamp((int32_t)v + (int32_t)w, TRACK_OUT_LIMIT);
    track_log(now, ex, ey, v, w);
}
