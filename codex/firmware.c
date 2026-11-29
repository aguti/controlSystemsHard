#include <stdint.h>

#define REG(address) (*(volatile uint32_t *)(address))
#define GPIOA 0x40020000u
#define GPIOB 0x40020400u
#define GPIOC 0x40020800u
#define TIM2  0x40000000u
#define TIM3  0x40000400u
#define PWM_PERIOD 800

enum { STOP, PROBE_FORWARD, PROBE_REVERSE, RUN, HALT = 255 };
enum { DONE = 4, STALLED = 5, BRIDGE_FAULT = 6, WRONG_DIRECTION = 7 };

/* SWD interface at 0x20000000. Write command last. Duty is in permille. */
struct telemetry {
    uint32_t magic, command, status, millis;
    int32_t position, reference, drive, probe_delta;
    uint32_t probe_duty;
    int32_t encoder_sign;
};
__attribute__((section(".mailbox"))) static volatile struct telemetry io;

static void pin_mode(uint32_t port, unsigned pin, unsigned mode)
{
    REG(port) = (REG(port) & ~(3u << (2 * pin))) | (mode << (2 * pin));
}

static void pin_af(uint32_t port, unsigned pin, unsigned af)
{
    unsigned shift = 4 * (pin % 8);
    uint32_t reg = port + 0x20 + 4 * (pin / 8);
    REG(reg) = (REG(reg) & ~(15u << shift)) | (af << shift);
    pin_mode(port, pin, 2);
}

static void stop_bridge(void)
{
    REG(GPIOA + 0x18) = 1u << (10 + 16);
    REG(TIM3 + 0x34) = 0;
    REG(TIM3 + 0x38) = 0;
}

static void drive_bridge(int32_t duty)
{
    REG(TIM3 + 0x34) = duty > 0 ? duty * PWM_PERIOD / 1000 : 0;
    REG(TIM3 + 0x38) = duty < 0 ? -duty * PWM_PERIOD / 1000 : 0;
    REG(GPIOA + 0x18) = 1u << 10;
}

static int32_t clamp(int32_t value, int32_t limit)
{
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

void reset(void)
{
    REG(0x40023830) |= 7u;
    REG(0x40023840) |= 3u;
    (void)REG(0x40023840);
    /* Hold both enables low before configuring their inputs. */
    REG(GPIOA + 0x18) = 1u << (10 + 16);
    REG(GPIOC + 0x18) = 1u << (1 + 16);
    pin_mode(GPIOA, 10, 1);
    pin_mode(GPIOC, 1, 1);

    /* TIM2 encoder mode 3 counts both edges of both channels. */
    pin_af(GPIOA, 0, 1);
    pin_af(GPIOA, 1, 1);
    REG(TIM2 + 0x18) = 0x3131;
    REG(TIM2 + 0x20) = 0x11;
    REG(TIM2 + 0x08) = 3;
    REG(TIM2 + 0x2c) = UINT32_MAX;
    REG(TIM2) = 1;

    /* TIM3 PWM at 20 kHz from the reset clock of 16 MHz. */
    REG(TIM3 + 0x2c) = PWM_PERIOD - 1;
    REG(TIM3 + 0x18) = 0x6868;
    REG(TIM3 + 0x20) = 0x11;
    REG(TIM3 + 0x14) = 1;
    REG(TIM3) = 1;
    pin_af(GPIOB, 4, 2);
    pin_af(GPIOB, 5, 2);

    io.command = io.status = io.millis = 0;
    io.position = io.reference = io.drive = io.probe_delta = 0;
    io.probe_duty = 200;
    io.encoder_sign = 1;
    io.magic = 0x50494431;
    REG(0xe000e014) = 15999;
    REG(0xe000e018) = 0;
    REG(0xe000e010) = 5;

    uint32_t active = STOP, start = 0, origin = 0;
    uint32_t stationary = 0;
    int32_t sign = 1, demand = 0, last_position = 0;
    int32_t integral = 0, velocity = 0;

    for (;;) {
        if (!(REG(0xe000e010) & (1u << 16)))
            continue;
        uint32_t now = ++io.millis;
        uint32_t count = REG(TIM2 + 0x24);
        io.position = (int32_t)(count - origin) * sign;

        uint32_t command = io.command;
        if (command != STOP) {
            io.command = STOP;
            if (command == HALT) {
                stop_bridge();
                io.drive = 0;
                io.status = active = STOP;
                continue;
            }
            if (active == STOP && command <= RUN) {
                active = command;
                io.status = command;
                start = now;
                origin = count;
                sign = command == RUN && io.encoder_sign < 0 ? -1 : 1;
                last_position = 0;
                integral = velocity = 0;
                stationary = 0;
                io.position = io.reference = io.probe_delta = 0;
                if (command != RUN) {
                    demand = clamp((int32_t)io.probe_duty, 350);
                    if (command == PROBE_REVERSE)
                        demand = -demand;
                }
            }
        }

        if (active == STOP)
            continue;
        uint32_t elapsed = now - start;
        uint32_t fault = STOP;
        if (elapsed > 10 && !(REG(GPIOA + 0x10) & (1u << 10)))
            fault = BRIDGE_FAULT;

        if (active == RUN) {
            /* 48 encoder edges/rev, 9.68:1 ratio. Round cumulative targets. */
            io.reference = (int32_t)(((uint64_t)(elapsed / 2000) * 5808 + 12) / 25);
            int32_t error = clamp(io.reference - io.position, 500);
            int32_t movement = io.position - last_position;
            last_position = io.position;
            velocity += (clamp(movement, 100) * 256 - velocity) / 6;
            /* Fixed-point position PID. Conditional integration avoids windup. */
            if (error > 16 || error < -16 || (error > 0 && integral < 0) ||
                (error < 0 && integral > 0))
                integral = 0;
            int32_t candidate = clamp(integral + error, 1800);
            int32_t proportional_derivative = error * 18 - velocity * 235 / 256;
            int32_t output = proportional_derivative + candidate / 25;
            if (output == clamp(output, 650) || (output > 650 && error < 0) ||
                (output < -650 && error > 0))
                integral = candidate;
            demand = clamp(proportional_derivative + integral / 25, 650);
            stationary = movement == 0 && (demand > 280 || demand < -280)
                ? stationary + 1 : 0;
            if (stationary >= 250)
                fault = STALLED;
            if (io.position < -20 && io.reference > 0)
                fault = WRONG_DIRECTION;
        } else if (elapsed >= 140 || io.position >= 40 || io.position <= -40) {
            io.probe_delta = io.position;
            if (fault == STOP)
                fault = DONE;
        }

        if (fault != STOP) {
            stop_bridge();
            io.drive = 0;
            io.status = fault;
            active = STOP;
        } else {
            drive_bridge(demand);
            io.drive = demand;
        }
    }
}

static void fault_handler(void)
{
    stop_bridge();
    for (;;)
        ;
}

__attribute__((section(".vectors"))) const uintptr_t vectors[16] = {
    0x20020000, (uintptr_t)reset,
    [2 ... 15] = (uintptr_t)fault_handler,
};
