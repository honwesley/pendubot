/* Vector table and reset code for the STM32F407. */
#include "stm32f407.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void Reset_Handler(void);
void motor_off(void);

/* Any crash turns the motor off and stops. */
void Default_Handler(void) { motor_off();  for (;;) { } }

void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void ADC_IRQHandler(void)    __attribute__((weak, alias("Default_Handler")));
void USART2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void TIM6_IRQHandler(void)   __attribute__((weak, alias("Default_Handler")));

typedef void (*handler)(void);
__attribute__((section(".vectors"), used)) static const handler vectors[16 + 82] = {
    (handler)&_estack, Reset_Handler,
    [2 ... 97] = Default_Handler,
    [15] = SysTick_Handler,
    [16 + IRQ_ADC]    = ADC_IRQHandler,
    [16 + IRQ_USART2] = USART2_IRQHandler,
    [16 + IRQ_TIM6]   = TIM6_IRQHandler,
};

void Reset_Handler(void)
{
    uint32_t *d, *s;
    SCB_CPACR |= 0xFu << 20;                 /* turn on the floating-point unit */
    __asm volatile ("dsb\n isb");
    for (d = &_sdata, s = &_sidata; d < &_edata; ) *d++ = *s++;
    for (d = &_sbss; d < &_ebss; ) *d++ = 0;
    main();
    Default_Handler();
}
