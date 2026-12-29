
/* Simulation-only UART replay; no physical motor output. */
#include "stm32f407.h"
#include "pendubot_control.h"

#define SYST_CSR REG(0xE000E010u)
#define SYST_RVR REG(0xE000E014u)
#define SYST_CVR REG(0xE000E018u)

static pendubot_state state;
static volatile uint32_t frame[7];
static volatile uint32_t pending, ready, ticks;
static volatile uint32_t started, elapsed, result, mode;

void motor_off(void) {}

static void emit(uint32_t v)
{
    for (int i = 28; i >= 0; i -= 4)
        USART2->DR = "0123456789abcdef"[(v >> i) & 15];
    USART2->DR = '\n';
}

static void step(void)
{
    union { uint32_t u; float f; } c;
    pb_real x[4];

    if (frame[1]) {
        pendubot_init(&state, (pendubot_kind)frame[0]);
        state.mode = (int)frame[2];
    }

    for (int i = 0; i < 4; i++) {
        c.u = frame[3+i];
        x[i] = c.f;
    }

    started = ticks;
    uint32_t before = DWT_CYCCNT;
    c.f = pendubot_step(x, &state);
    elapsed = DWT_CYCCNT - before;

    result = c.u;
    mode = (uint32_t)state.mode;
    ready = 1;
}

void SysTick_Handler(void)
{
    ++ticks;
#ifdef PB_TIMER_REPLAY
    if (pending) {
        pending = 0;
        step();
    }
#endif
}

int main(void)
{
    USART2->CR1 = BIT(13) | BIT(3) | BIT(2);
    DEMCR |= BIT(24);
    DWT_CTRL |= 1;

    pendubot_init(&state, PB_LQR);

#ifdef PB_TIMER_REPLAY
    SYST_RVR = 168000 - 1;
    SYST_CVR = 0;
    SYST_CSR = 7;
#endif

    for (;;) {
        for (int i = 0; i < 7; i++) {
            uint32_t word = 0;

            for (int j = 0; j < 4; j++) {
                while (!(USART2->SR & BIT(5))) {}
                word |= (USART2->DR & 255u) << (8*j);
            }

            frame[i] = word;
        }

        if (frame[0] > 3 || frame[1] > 1 || frame[2] > 1) {
            USART2->DR = 'X';
            for (;;) {}
        }

#ifdef PB_TIMER_REPLAY
        if (frame[0] == PB_NMPC) {
            USART2->DR = 'X';
            for (;;) {}
        }

        pending = 1;
        while (!ready) {}
#else
        step();
#endif

        emit(result);
        emit(mode);
        emit(started);
        emit(elapsed);
        ready = 0;
    }
}
