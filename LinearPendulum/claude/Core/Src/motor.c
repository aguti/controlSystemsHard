#include "motor.h"
#include "board.h"

#define LIM_DEB_PRESS    3u    /* consecutive ms at 1 to consider the switch pressed */
#define LIM_DEB_RELEASE 20u    /* consecutive ms at 0 to consider it released */

static volatile bool enabled;
static volatile float applied;

static const uint16_t lim_pin[2] = { LIM1_PIN, LIM2_PIN };
static volatile bool lim_state[2];
/* Directions verified on the bench (2026-12-14): duty < 0 drives to LIM1 (PA6), duty > 0 to LIM2 (PA7). */
static volatile int8_t lim_dir[2] = { -1, +1 };
static volatile uint32_t lim_cnt[2], lim_ev[2];

static int32_t pend_acc;
static uint16_t pend_last;

static void bridge_write(float u)
{
    uint32_t ccr = (uint32_t)((u >= 0.0f ? u : -u) * (float)(PWM_ARR + 1u) + 0.5f);
    if (ccr > PWM_ARR + 1u) ccr = PWM_ARR + 1u;
    /* Sign-magnitude: one IN gets the PWM and the other stays at 0; with both at 0 the L6206 brakes. */
    if (u >= 0.0f) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);
    } else {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, ccr);
    }
}

void motor_enable(bool en)
{
    enabled = en;
    applied = 0.0f;
    bridge_write(0.0f);
    HAL_GPIO_WritePin(ENA_PORT, ENA_PIN, en ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool limit_raw(int i) { return HAL_GPIO_ReadPin(LIM_PORT, lim_pin[i]) == GPIO_PIN_SET; }
bool limit_pressed(int i) { return lim_state[i]; }
int8_t limit_dir(int i) { return lim_dir[i]; }
void limit_set_dir(int i, int8_t d) { lim_dir[i] = d; }
uint32_t limit_events(int i) { return lim_ev[i]; }

/* Is a duty of sign s allowed while limit switch i is active? */
static bool blocked(int i, int8_t s)
{
    if (s == 0) return false;
    if (lim_dir[i] == 0) return true;
    return s == lim_dir[i];
}

float motor_set(float u)
{
    if (!enabled) { applied = 0.0f; bridge_write(0.0f); return 0.0f; }
    if (u > 1.0f) u = 1.0f;
    if (u < -1.0f) u = -1.0f;
    int8_t s = (u > 0.0f) ? 1 : (u < 0.0f ? -1 : 0);
    for (int i = 0; i < 2; i++)
        if ((lim_state[i] || limit_raw(i)) && blocked(i, s)) u = 0.0f, s = 0;
    applied = u;
    bridge_write(u);
    return u;
}

void limits_init(void)
{
    for (int i = 0; i < 2; i++) {
        lim_state[i] = limit_raw(i);
        lim_cnt[i] = 0;
    }
}

void limits_update(void)
{
    for (int i = 0; i < 2; i++) {
        bool r = limit_raw(i);
        if (r != lim_state[i]) {
            lim_cnt[i]++;
            if (lim_cnt[i] >= (r ? LIM_DEB_PRESS : LIM_DEB_RELEASE)) {
                lim_state[i] = r;
                lim_cnt[i] = 0;
                if (r) {
                    lim_ev[i]++;
                    /* learn the direction that leads to this switch, only if the motor is pushing right now
                     * (a switch that trips with the motor stopped is a loose wire, not an end stop) */
                    int8_t s = (applied > 0.0f) ? 1 : (applied < 0.0f ? -1 : 0);
                    if (lim_dir[i] == 0 && s != 0 && s != lim_dir[1 - i]) lim_dir[i] = s;
                }
            }
        } else {
            lim_cnt[i] = 0;
        }
    }
}

/* EXTI (rising edge = switch pressed): brake immediately if the current duty drives into it. */
void limit_exti(int i)
{
    if (htim3.Instance == NULL) return;   /* PWM not initialised yet */
    int8_t s = (applied > 0.0f) ? 1 : (applied < 0.0f ? -1 : 0);
    if (blocked(i, s)) { applied = 0.0f; bridge_write(0.0f); }
}

/* The encoder counts down with duty > 0: inverted so that x > 0 is towards LIM2 (duty > 0). */
int32_t enc_motor(void) { return -(int32_t)__HAL_TIM_GET_COUNTER(&htim2); }
void enc_motor_set(int32_t v) { __HAL_TIM_SET_COUNTER(&htim2, (uint32_t)(-v)); }

void enc_pend_update(void)
{
    uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    pend_acc += (int16_t)(c - pend_last);
    pend_last = c;
}
int32_t enc_pend(void) { return pend_acc; }
void enc_pend_zero(void) { pend_last = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1); pend_acc = 0; }
