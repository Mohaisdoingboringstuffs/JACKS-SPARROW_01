/*
 * system_stm32f4xx.c - the one CMSIS variable every STM32 program has.
 * The clocks themselves are set up in main.c (clock_init), because that code is
 * short and easier to follow than the usual SystemInit().
 */
#include "stm32f4xx.h"

/* the processor clock after clock_init(): update this if the clock setup changes */
uint32_t SystemCoreClock = 96000000u;
