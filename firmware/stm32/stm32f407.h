/* The STM32F407 registers this firmware uses, and nothing else. Names and bit positions follow
 * ST reference manual RM0090. Core registers follow the Arm Cortex-M4 manuals. */
#ifndef STM32F407_H
#define STM32F407_H
#include <stdint.h>

#define REG(a)      (*(volatile uint32_t *)(a))
#define BIT(n)      (1u << (n))

typedef volatile uint32_t reg;
typedef struct { reg MODER, OTYPER, OSPEEDR, PUPDR, IDR, ODR, BSRR, LCKR, AFR[2]; } gpio_t;
typedef struct { reg SR, DR, BRR, CR1, CR2, CR3, GTPR; } usart_t;
typedef struct { reg CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR,
                 CCR1, CCR2, CCR3, CCR4, BDTR; } tim_t;
typedef struct { reg CR1, CR2, SR, DR; } spi_t;
typedef struct { reg SR, CR1, CR2, SMPR1, SMPR2, JOFR[4], HTR, LTR, SQR1, SQR2, SQR3, JSQR,
                 JDR[4], DR; } adc_t;

#define GPIOA       ((gpio_t  *)0x40020000u)
#define GPIOB       ((gpio_t  *)0x40020400u)
#define GPIOC       ((gpio_t  *)0x40020800u)
#define GPIOD       ((gpio_t  *)0x40020C00u)
#define USART2      ((usart_t *)0x40004400u)
#define TIM1        ((tim_t   *)0x40010000u)
#define TIM3        ((tim_t   *)0x40000400u)
#define TIM4        ((tim_t   *)0x40000800u)
#define TIM6        ((tim_t   *)0x40001000u)
#define SPI2        ((spi_t   *)0x40003800u)
#define ADC1        ((adc_t   *)0x40012000u)
#define ADC_CCR     REG(0x40012304u)

#define FLASH_ACR   REG(0x40023C00u)
#define RCC_CR      REG(0x40023800u)
#define RCC_PLLCFGR REG(0x40023804u)
#define RCC_CFGR    REG(0x40023808u)
#define RCC_AHB1ENR REG(0x40023830u)
#define RCC_APB1ENR REG(0x40023840u)
#define RCC_APB2ENR REG(0x40023844u)

#define SCB_CPACR   REG(0xE000ED88u)
#define DEMCR       REG(0xE000EDFCu)
#define DWT_CTRL    REG(0xE0001000u)
#define DWT_CYCCNT  REG(0xE0001004u)

/* Interrupt numbers */
enum { IRQ_ADC = 18, IRQ_USART2 = 38, IRQ_TIM6 = 54 };

static inline void irq_enable(int n, uint8_t priority)     /* 0 is the most urgent, 15 the least */
{
    *(volatile uint8_t *)(0xE000E400u + (uint32_t)n) = (uint8_t)(priority << 4);
    REG(0xE000E100u + 4*((uint32_t)n/32)) = BIT(n % 32);
}
static inline uint32_t irq_save(void)
{
    uint32_t m;
    __asm volatile ("mrs %0, primask\n cpsid i" : "=r" (m) :: "memory");
    return m;
}
static inline void irq_restore(uint32_t m) { __asm volatile ("msr primask, %0" :: "r" (m) : "memory"); }
static inline void wait_for_interrupt(void) { __asm volatile ("wfi"); }

#endif
