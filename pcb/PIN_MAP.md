# Pin map: STM32F407VGT6 (LQFP100)

For whoever writes the firmware. Taken from the schematic. The timer and SPI functions were checked against KiCad's STM32F407V symbol.

| Pin | Package pin | Signal | Function | Direction | Meaning |
|---|---|---|---|---|---|
| PA8 | 67 | PWM_AH | TIM1_CH1 | out | Motor PWM, phase A high side |
| PA9 | 68 | PWM_BH | TIM1_CH2 | out | Motor PWM, phase B high side |
| PA10 | 69 | PWM_CH | TIM1_CH3 | out | Motor PWM, phase C high side |
| PB13 | 52 | PWM_AL | TIM1_CH1N | out | Motor PWM, phase A low side |
| PB14 | 53 | PWM_BL | TIM1_CH2N | out | Motor PWM, phase B low side |
| PB15 | 54 | PWM_CL | TIM1_CH3N | out | Motor PWM, phase C low side |
| PB12 | 51 | ESTOP_OK | TIM1_BKIN | in | Emergency stop. High = run, low = stop |
| PC8 | 65 | DRV_EN | GPIO | out | Driver enable. High = on, but only if the emergency stop is also OK |
| PC9 | 66 | DRV_nFAULT | GPIO | in | Driver fault. Low = fault |
| PA6 | 31 | ENC1_A | TIM3_CH1 | in | Encoder 1 (shoulder) A |
| PA7 | 32 | ENC1_B | TIM3_CH2 | in | Encoder 1 (shoulder) B |
| PC4 | 33 | ENC1_Z | EXTI4 | in | Encoder 1 index |
| PB6 | 92 | ENC2_A | TIM4_CH1 | in | Encoder 2 (elbow) A |
| PB7 | 93 | ENC2_B | TIM4_CH2 | in | Encoder 2 (elbow) B |
| PB5 | 91 | ENC2_Z | EXTI5 | in | Encoder 2 index |
| PA0 | 23 | I_SENSE_A | ADC1_IN0 | analog | Phase A current |
| PC0 | 15 | I_SENSE_B | ADC1_IN10 | analog | Phase B current |
| PC1 | 16 | I_SENSE_C | ADC1_IN11 | analog | Phase C current |
| PA1 | 24 | VM_SENSE | ADC1_IN1 | analog | Supply voltage |
| PC5 | 34 | TEMP | ADC1_IN15 | analog | Board temperature (10k NTC to ground, 10k to 3.3 V) |
| PB10 | 47 | DRV_SCK | SPI2_SCK | out | Driver settings, clock |
| PC2 | 17 | DRV_MISO | SPI2_MISO | in | Driver settings, data in |
| PC3 | 18 | DRV_MOSI | SPI2_MOSI | out | Driver settings, data out |
| PB11 | 48 | DRV_nCS | GPIO | out | Driver chip select, active low |
| PD13 | 60 | HALL_A | GPIO | in | Motor Hall sensor A |
| PD14 | 61 | HALL_B | GPIO | in | Motor Hall sensor B |
| PD15 | 62 | HALL_C | GPIO | in | Motor Hall sensor C |
| PA2 | 25 | UART_TX | USART2_TX | out | Serial to PC |
| PA3 | 26 | UART_RX | USART2_RX | in | Serial from PC |
| PA11 | 70 | USB_DM | USB_OTG_FS_DM | both | USB data - |
| PA12 | 71 | USB_DP | USB_OTG_FS_DP | both | USB data + |
| PD0 | 81 | USB_PRESENT | GPIO | in | High when a USB cable is powered |
| PA13 | 72 | SWDIO | SWDIO | both | Debug |
| PA14 | 76 | SWCLK | SWCLK | in | Debug |
| PB3 | 89 | SWO | SWO | out | Debug trace |
| PC10 | 78 | BUTTON | GPIO | in | Start button. Low = pressed |
| PC11 | 79 | LED_RUN | GPIO | out | Green light, high = on |
| PC12 | 80 | LED_FAULT | GPIO | out | Red light, high = on |
| PB2 | 37 | BOOT1 | BOOT1 | in | Held low |
| PH0 | 12 | HSE_IN | RCC_OSC_IN | in | 8 MHz crystal |
| PH1 | 13 | HSE_OUT | RCC_OSC_OUT | out | 8 MHz crystal |

## Numbers the code needs
| Item | Value | Source |
|---|---|---|
| Encoder counts | 8000 per turn after x4. Incremental, so zero them with the arm hanging at rest | Omron E6B2-CWZ1X, 2000 P/R |
| Phase current | I = (1.65 V - V) / 0.1 V/A, linear to about 14 A | 5 mohm shunt x gain 20. DRV8323 datasheet for the formula |
| Supply voltage | VM = V x 105.1 / 5.1 | R2 and R3 |
| Motor | 0.320 N m/A, 0.42 ohm and 1.03 mH line to line, 8 poles | Anaheim BLY343D-48V-1000, sheet L010350 |
| Supply | 24 V | Design choice |

- The driver needs six complementary PWM inputs with dead time.
- Set gain 20 over SPI at start, and write every driver register. The power-up values were not confirmed.
- After a stop, the driver loses its settings, because its enable pin goes low. Write them again before restarting.
- The emergency stop turns the driver off through a logic gate (U4) without any firmware. It also reaches the TIM1 break input.
