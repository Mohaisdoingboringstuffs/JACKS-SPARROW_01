/*
 * startup_stm32f411xe.s - the first code the STM32F411 runs after reset
 *
 * The vector table at the top is what the chip loads from flash address 0:
 * the initial stack pointer, then the address of the handler for every
 * exception and interrupt.  The table must sit at the very start of flash,
 * which the linker script arranges (section .isr_vector).
 */
  .syntax unified
  .cpu cortex-m4
  .fpu fpv4-sp-d16
  .thumb

  .global g_pfnVectors
  .global Reset_Handler

  .section .isr_vector, "a", %progbits
  .type g_pfnVectors, %object
  .size g_pfnVectors, .-g_pfnVectors
g_pfnVectors:
  .word _estack                 /* 0: initial stack pointer (top of RAM)    */
  .word Reset_Handler           /* 1: reset                                 */
  .word NMI_Handler             /* 2: non maskable interrupt                */
  .word HardFault_Handler       /* 3: hard fault                            */
  .word MemManage_Handler       /* 4: memory management fault               */
  .word BusFault_Handler        /* 5: bus fault                             */
  .word UsageFault_Handler      /* 6: usage fault                           */
  .word 0                       /* 7: reserved                              */
  .word 0                       /* 8: reserved                              */
  .word 0                       /* 9: reserved                              */
  .word 0                       /* 10: reserved                             */
  .word SVC_Handler             /* 11: supervisor call                      */
  .word DebugMon_Handler        /* 12: debug monitor                        */
  .word 0                       /* 13: reserved                             */
  .word PendSV_Handler          /* 14: pendable supervisor call             */
  .word SysTick_Handler         /* 15: system tick, every millisecond       */

  /* STM32F411 interrupts, in the order of the chip's interrupt list (see CMSIS/Device/stm32f411xe.h) */
  .word WWDG_IRQHandler         /* 0  window watchdog                       */
  .word PVD_IRQHandler          /* 1  power voltage detect                  */
  .word TAMP_STAMP_IRQHandler   /* 2  tamper and time stamp                 */
  .word RTC_WKUP_IRQHandler     /* 3  real time clock wake-up               */
  .word FLASH_IRQHandler        /* 4  flash                                 */
  .word RCC_IRQHandler          /* 5  reset and clock control               */
  .word EXTI0_IRQHandler        /* 6  external interrupt line 0             */
  .word EXTI1_IRQHandler        /* 7  external interrupt line 1             */
  .word EXTI2_IRQHandler        /* 8  external interrupt line 2             */
  .word EXTI3_IRQHandler        /* 9  external interrupt line 3             */
  .word EXTI4_IRQHandler        /* 10 external interrupt line 4             */
  .word DMA1_Stream0_IRQHandler /* 11 DMA 1 stream 0                        */
  .word DMA1_Stream1_IRQHandler /* 12 DMA 1 stream 1                        */
  .word DMA1_Stream2_IRQHandler /* 13 DMA 1 stream 2                        */
  .word DMA1_Stream3_IRQHandler /* 14 DMA 1 stream 3                        */
  .word DMA1_Stream4_IRQHandler /* 15 DMA 1 stream 4                        */
  .word DMA1_Stream5_IRQHandler /* 16 DMA 1 stream 5                        */
  .word DMA1_Stream6_IRQHandler /* 17 DMA 1 stream 6                        */
  .word ADC_IRQHandler          /* 18 ADC 1, 2 and 3                        */
  .word EXTI9_5_IRQHandler      /* 19 external interrupt lines 9 to 5       */
  .word TIM1_BRK_TIM9_IRQHandler  /* 20 timer 1 break, timer 9              */
  .word TIM1_UP_TIM10_IRQHandler  /* 21 timer 1 update, timer 10           */
  .word TIM1_TRG_COM_TIM11_IRQHandler /* 22 timer 1 trigger, timer 11      */
  .word TIM1_CC_IRQHandler      /* 23 timer 1 capture and compare           */
  .word TIM2_IRQHandler         /* 24 timer 2                               */
  .word TIM3_IRQHandler         /* 25 timer 3                               */
  .word TIM4_IRQHandler         /* 26 timer 4                               */
  .word I2C1_EV_IRQHandler      /* 27 I2C 1 event                           */
  .word I2C1_ER_IRQHandler      /* 28 I2C 1 error                           */
  .word I2C2_EV_IRQHandler      /* 29 I2C 2 event                           */
  .word I2C2_ER_IRQHandler      /* 30 I2C 2 error                           */
  .word SPI1_IRQHandler         /* 31 SPI 1                                 */
  .word SPI2_IRQHandler         /* 32 SPI 2                                 */
  .word USART1_IRQHandler       /* 33 USART 1                               */
  .word USART2_IRQHandler       /* 34 USART 2                               */
  .word EXTI15_10_IRQHandler    /* 35 external interrupt lines 15 to 10     */
  .word RTC_Alarm_IRQHandler    /* 36 real time clock alarm                 */
  .word OTG_FS_WKUP_IRQHandler  /* 37 USB wake-up                           */
  .word DMA1_Stream7_IRQHandler /* 38 DMA 1 stream 7                        */
  .word SDIO_IRQHandler         /* 39 SD card interface                     */
  .word TIM5_IRQHandler         /* 40 timer 5                               */
  .word SPI3_IRQHandler         /* 41 SPI 3                                 */
  .word DMA2_Stream0_IRQHandler /* 42 DMA 2 stream 0                        */
  .word DMA2_Stream1_IRQHandler /* 43 DMA 2 stream 1                        */
  .word DMA2_Stream2_IRQHandler /* 44 DMA 2 stream 2                        */
  .word DMA2_Stream3_IRQHandler /* 45 DMA 2 stream 3                        */
  .word DMA2_Stream4_IRQHandler /* 46 DMA 2 stream 4                        */
  .word OTG_FS_IRQHandler       /* 47 USB on the go, full speed             */
  .word DMA2_Stream5_IRQHandler /* 48 DMA 2 stream 5                        */
  .word DMA2_Stream6_IRQHandler /* 49 DMA 2 stream 6                        */
  .word DMA2_Stream7_IRQHandler /* 50 DMA 2 stream 7                        */
  .word USART6_IRQHandler       /* 51 USART 6                               */
  .word I2C3_EV_IRQHandler      /* 52 I2C 3 event                           */
  .word I2C3_ER_IRQHandler      /* 53 I2C 3 error                           */
  .word FPU_IRQHandler          /* 54 floating point unit                   */
  .word SPI4_IRQHandler         /* 55 SPI 4                                 */
  .word SPI5_IRQHandler         /* 56 SPI 5                                 */

  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  /* switch the floating point unit on before any floating point instruction runs */
  ldr r0, =0xE000ED88           /* CPACR: coprocessor access control         */
  ldr r1, [r0]
  orr r1, r1, #(0xF << 20)      /* full access to coprocessors 10 and 11 (the FPU) */
  str r1, [r0]
  dsb
  isb

  /* copy the initial values of the global variables from flash to RAM */
  ldr r0, =_sidata              /* where they are stored in flash             */
  ldr r1, =_sdata               /* where they live in RAM                     */
  ldr r2, =_edata
  movs r3, #0
  b LoopCopyDataInit
CopyDataInit:
  ldr r4, [r0, r3]
  str r4, [r1, r3]
  adds r3, r3, #4
LoopCopyDataInit:
  adds r4, r1, r3
  cmp r4, r2
  bcc CopyDataInit

  /* fill the zero-initialised variables (bss) with zeros */
  ldr r2, =_ebss
  ldr r1, =_sbss
  movs r3, #0
  b LoopFillZerobss
FillZerobss:
  str r3, [r1], #4
LoopFillZerobss:
  cmp r1, r2
  bcc FillZerobss

  bl main                       /* never returns                              */
LoopForever:
  b LoopForever
  .size Reset_Handler, .-Reset_Handler

  /* every interrupt that the program does not use lands here: a tight loop, so
   * that a debugger can see where it stopped */
  .section .text.Default_Handler, "ax", %progbits
  .type Default_Handler, %function
Default_Handler:
  b Default_Handler
  .size Default_Handler, .-Default_Handler

  .macro def_handler name
  .weak \name
  .thumb_set \name, Default_Handler
  .endm

  def_handler NMI_Handler
  def_handler HardFault_Handler
  def_handler MemManage_Handler
  def_handler BusFault_Handler
  def_handler UsageFault_Handler
  def_handler SVC_Handler
  def_handler DebugMon_Handler
  def_handler PendSV_Handler
  def_handler SysTick_Handler
  def_handler WWDG_IRQHandler
  def_handler PVD_IRQHandler
  def_handler TAMP_STAMP_IRQHandler
  def_handler RTC_WKUP_IRQHandler
  def_handler FLASH_IRQHandler
  def_handler RCC_IRQHandler
  def_handler EXTI0_IRQHandler
  def_handler EXTI1_IRQHandler
  def_handler EXTI2_IRQHandler
  def_handler EXTI3_IRQHandler
  def_handler EXTI4_IRQHandler
  def_handler DMA1_Stream0_IRQHandler
  def_handler DMA1_Stream1_IRQHandler
  def_handler DMA1_Stream2_IRQHandler
  def_handler DMA1_Stream3_IRQHandler
  def_handler DMA1_Stream4_IRQHandler
  def_handler DMA1_Stream5_IRQHandler
  def_handler DMA1_Stream6_IRQHandler
  def_handler ADC_IRQHandler
  def_handler EXTI9_5_IRQHandler
  def_handler TIM1_BRK_TIM9_IRQHandler
  def_handler TIM1_UP_TIM10_IRQHandler
  def_handler TIM1_TRG_COM_TIM11_IRQHandler
  def_handler TIM1_CC_IRQHandler
  def_handler TIM2_IRQHandler
  def_handler TIM3_IRQHandler
  def_handler TIM4_IRQHandler
  def_handler I2C1_EV_IRQHandler
  def_handler I2C1_ER_IRQHandler
  def_handler I2C2_EV_IRQHandler
  def_handler I2C2_ER_IRQHandler
  def_handler SPI1_IRQHandler
  def_handler SPI2_IRQHandler
  def_handler USART1_IRQHandler
  def_handler USART2_IRQHandler
  def_handler EXTI15_10_IRQHandler
  def_handler RTC_Alarm_IRQHandler
  def_handler OTG_FS_WKUP_IRQHandler
  def_handler DMA1_Stream7_IRQHandler
  def_handler SDIO_IRQHandler
  def_handler TIM5_IRQHandler
  def_handler SPI3_IRQHandler
  def_handler DMA2_Stream0_IRQHandler
  def_handler DMA2_Stream1_IRQHandler
  def_handler DMA2_Stream2_IRQHandler
  def_handler DMA2_Stream3_IRQHandler
  def_handler DMA2_Stream4_IRQHandler
  def_handler OTG_FS_IRQHandler
  def_handler DMA2_Stream5_IRQHandler
  def_handler DMA2_Stream6_IRQHandler
  def_handler DMA2_Stream7_IRQHandler
  def_handler USART6_IRQHandler
  def_handler I2C3_EV_IRQHandler
  def_handler I2C3_ER_IRQHandler
  def_handler FPU_IRQHandler
  def_handler SPI4_IRQHandler
  def_handler SPI5_IRQHandler
