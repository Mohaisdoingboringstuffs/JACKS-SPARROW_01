/*
 * main.c - the hardware layer for the STM32F411CE "Black Pill" board
 *
 * This file knows the chip; src/control.c knows the robot.  main.c sets the
 * clocks, the pins, the timers and the ADC, then hands every millisecond the
 * sensor readings and the encoder counts to lfr_step() and writes the motor
 * power it gets back to the driver.  Everything that decides where the robot
 * goes is in control.c, so it can be tested on a PC (see tools/).
 *
 * Wiring (from the electrical design):
 *   line sensors   Pololu QTR-8A, S1..S8   -> PA0..PA7   (ADC1 channels 0..7)
 *   motor driver   TB6612FNG
 *                    PWMA -> PB0  (timer 3 channel 3)   AIN1 -> PB12   AIN2 -> PB13
 *                    PWMB -> PB1  (timer 3 channel 4)   BIN1 -> PB14   BIN2 -> PB15
 *                    STBY is tied high on the board
 *   encoders       right A/B -> PB6/PB7 (timer 4 channel 1/2)
 *                  left  A/B -> PA8/PA9 (timer 1 channel 1/2)
 *   LED            PC13 (on when the pin is low)
 *
 * The loop runs in the SysTick interrupt, once every millisecond, so nothing
 * in the main program can delay it.
 */
#include "stm32f4xx.h"
#include "control.h"

/* ---- what this robot is like: the two numbers most worth checking ---- */
#define FULL_SPEED 9.0f       /* encoder counts per tick (1 ms) that a wheel makes at full power.
                               * Roughly: counts per wheel turn x wheel turns per second at full power / 1000. */
#define HSE_HZ 25000000u      /* the crystal on the board: 25 MHz on the Black Pill */

/* ---- pins ---- */
#define PIN_PWMA 0u
#define PIN_PWMB 1u
#define PIN_AIN1 12u
#define PIN_AIN2 13u
#define PIN_BIN1 14u
#define PIN_BIN2 15u
#define PIN_ENC_L_A 8u
#define PIN_ENC_L_B 9u
#define PIN_ENC_R_A 6u
#define PIN_ENC_R_B 7u
#define PIN_LED 13u

#define PWM_ARR 4800u         /* timer 3 counts 0..4800 -> 96 MHz / 4800 = 20 kHz motor PWM */

#define PULL_NONE 0u
#define PULL_UP 1u

static uint16_t adc_buf[9];   /* filled by DMA without the program's help:
                               * adc_buf[0..7] = sensors 1..8, adc_buf[8] = internal reference */
static lfr_cfg_t cfg;         /* the settings */
static lfr_ctrl_t ctrl;       /* everything the controller remembers between ticks */

/* ------------------------------------------------------------------ pins */

static void pin_mode(GPIO_TypeDef *port, uint32_t pin, uint32_t mode, uint32_t pull)
{
    /* mode: 0 input, 1 output, 2 alternate function, 3 analog */
    port->MODER = (port->MODER & ~(3u << (2u * pin))) | (mode << (2u * pin));
    port->PUPDR = (port->PUPDR & ~(3u << (2u * pin))) | (pull << (2u * pin));
}

static void pin_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pull)
{
    pin_mode(port, pin, 2u, pull);
    if (pin < 8u) {
        port->AFR[0] = (port->AFR[0] & ~(0xFu << (4u * pin))) | (af << (4u * pin));
    } else {
        port->AFR[1] = (port->AFR[1] & ~(0xFu << (4u * (pin - 8u)))) | (af << (4u * (pin - 8u)));
    }
    port->OSPEEDR |= 3u << (2u * pin);      /* fast edges */
}

/* ---------------------------------------------------------------- clocks */

/* 96 MHz from the 25 MHz crystal (or from the internal oscillator if the crystal
 * does not start), flash wait states and bus prescalers. */
static void clock_init(void)
{
    uint32_t n;
    uint32_t pll_src;
    uint32_t pll_m;

    RCC->APB1ENR |= RCC_APB1ENR_PWREN;      /* clock for the power controller */

    /* flash: 3 wait states for 96 MHz, instruction and data cache on, prefetch on */
    FLASH->ACR = FLASH_ACR_LATENCY_3WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    /* try the crystal: wait up to about half a second for it */
    RCC->CR |= RCC_CR_HSEON;
    for (n = 0; n < 1000000u && (RCC->CR & RCC_CR_HSERDY) == 0u; n++) {
    }
    if ((RCC->CR & RCC_CR_HSERDY) != 0u) {
        pll_src = RCC_PLLCFGR_PLLSRC_HSE;
        pll_m = HSE_HZ / 1000000u;          /* 25 MHz / 25 = 1 MHz into the PLL */
    } else {
        RCC->CR &= ~RCC_CR_HSEON;           /* no crystal: use the 16 MHz internal oscillator */
        pll_src = RCC_PLLCFGR_PLLSRC_HSI;
        pll_m = 16u;
    }

    /* buses: AHB (processor, DMA, GPIO) = 96 MHz, APB1 = 48 MHz (its timers get 96),
     * APB2 = 96 MHz.  The system clock is still the internal oscillator at this point. */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

    /* PLL: 1 MHz x 192 / 2 = 96 MHz, and 48 MHz for USB (unused) */
    RCC->PLLCFGR = pll_src
                 | (pll_m << RCC_PLLCFGR_PLLM_Pos)
                 | (192u << RCC_PLLCFGR_PLLN_Pos)
                 | (0u << RCC_PLLCFGR_PLLP_Pos)        /* 00: divide by 2 */
                 | (4u << RCC_PLLCFGR_PLLQ_Pos);

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0u) {
    }
    RCC->CFGR |= RCC_CFGR_SW_PLL;           /* run from the PLL */
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL) {
    }
}

/* ------------------------------------------------------------- digital IO */

static void gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;

    /* sensors: analog inputs, digital input buffer off */
    GPIOA->MODER |= 0x0000FFFFu;            /* PA0..PA7 -> analog */

    /* motor PWM outputs: alternate function 2 = timer 3 channels 3 and 4 */
    pin_af(GPIOB, PIN_PWMA, 2u, PULL_NONE);
    pin_af(GPIOB, PIN_PWMB, 2u, PULL_NONE);

    /* motor direction pins: ordinary outputs, low (both low = wheel free) */
    pin_mode(GPIOB, PIN_AIN1, 1u, PULL_NONE);
    pin_mode(GPIOB, PIN_AIN2, 1u, PULL_NONE);
    pin_mode(GPIOB, PIN_BIN1, 1u, PULL_NONE);
    pin_mode(GPIOB, PIN_BIN2, 1u, PULL_NONE);
    GPIOB->BSRR = ((1u << PIN_AIN1) | (1u << PIN_AIN2) | (1u << PIN_BIN1) | (1u << PIN_BIN2)) << 16;

    /* encoder inputs: timer inputs, pulled up (hall sensors often have open outputs) */
    pin_af(GPIOA, PIN_ENC_L_A, 1u, PULL_UP);   /* timer 1 channel 1 */
    pin_af(GPIOA, PIN_ENC_L_B, 1u, PULL_UP);   /* timer 1 channel 2 */
    pin_af(GPIOB, PIN_ENC_R_A, 2u, PULL_UP);   /* timer 4 channel 1 */
    pin_af(GPIOB, PIN_ENC_R_B, 2u, PULL_UP);   /* timer 4 channel 2 */

    /* LED: output, off (the LED is lit by a low pin, so off = high) */
    pin_mode(GPIOC, PIN_LED, 1u, PULL_NONE);
    GPIOC->BSRR = 1u << PIN_LED;
}

/* -------------------------------------------------------------- motor PWM */

static void pwm_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;

    TIM3->PSC = 0;                          /* counter clock = 96 MHz */
    TIM3->ARR = PWM_ARR;                    /* one PWM period = 4800 counts = 20 kHz */
    TIM3->CCR3 = 0;
    TIM3->CCR4 = 0;
    /* channels 3 and 4: PWM mode 1 (pin high while the counter is below the compare value) */
    TIM3->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE
                | TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE;
    TIM3->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->CR1 = TIM_CR1_ARPE;               /* new compare values are taken at the next period */
    TIM3->EGR = TIM_EGR_UG;                 /* load the presets now */
    TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* Write motor power: -1000 (full backwards) .. +1000 (full forwards), 0 = wheel free.
 * PWMA is the left motor, PWMB the right one. */
static void motors(int16_t left, int16_t right)
{
    uint32_t set = 0, reset = 0;

    TIM3->CCR3 = ((uint32_t)(left < 0 ? -left : left) * PWM_ARR) / 1000u;
    TIM3->CCR4 = ((uint32_t)(right < 0 ? -right : right) * PWM_ARR) / 1000u;

    /* TB6612FNG: IN1 high, IN2 low -> turn forwards; IN1 low, IN2 high -> backwards;
     * both low -> the wheel is not driven (free). */
    if (left > 0) {
        set |= 1u << PIN_AIN1;
        reset |= 1u << PIN_AIN2;
    } else if (left < 0) {
        reset |= 1u << PIN_AIN1;
        set |= 1u << PIN_AIN2;
    } else {
        reset |= (1u << PIN_AIN1) | (1u << PIN_AIN2);
    }
    if (right > 0) {
        set |= 1u << PIN_BIN1;
        reset |= 1u << PIN_BIN2;
    } else if (right < 0) {
        reset |= 1u << PIN_BIN1;
        set |= 1u << PIN_BIN2;
    } else {
        reset |= (1u << PIN_BIN1) | (1u << PIN_BIN2);
    }
    GPIOB->BSRR = set | (reset << 16);      /* one write: bits 0..15 set, bits 16..31 reset */
}

/* -------------------------------------------------------------- encoders */

/* A timer in encoder mode counts the edges of its two inputs by itself; the
 * program only reads the counter.  Counting on every edge of both signals gives
 * four counts per encoder line.  The input filter throws away pulses shorter
 * than about 2.7 microseconds. */
static void encoder_init(TIM_TypeDef *tim)
{
    tim->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0     /* IC1 listens to TI1, IC2 to TI2 */
               | TIM_CCMR1_IC1F | TIM_CCMR1_IC2F;        /* filter: sample at 96 MHz / 32, 8 samples agree */
    tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;           /* both inputs on, no polarity change */
    tim->SMCR = TIM_SMCR_SMS_1 | TIM_SMCR_SMS_0;         /* encoder mode 3: count on TI1 and TI2 edges */
    tim->ARR = 0xFFFFu;                                  /* the counter wraps around at 65535 */
    tim->CNT = 0;
    tim->CR1 = TIM_CR1_CEN;
}

/* ------------------------------------------------------------------- ADC */

/* ADC1 converts the 8 sensors and the internal reference over and over, and a
 * DMA stream copies each result into adc_buf without the program's help. */
static void adc_init(void)
{
    uint32_t n;

    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;

    /* ADCPRE=01 selects PCLK2 / 4 (24 MHz at 96 MHz); clear both bits first. */
    ADC->CCR = (ADC->CCR & ~(3u << 16)) | (1u << 16) | ADC_CCR_TSVREFE;

    ADC1->CR1 = ADC_CR1_SCAN;                /* 12 bit results, convert the whole list each time */
    /* sample time 480 clock cycles = 20 microseconds for every channel: slow, but
     * the sensor outputs have a high source impedance and this filters noise */
    ADC1->SMPR1 = ADC_SMPR1_SMP17;
    ADC1->SMPR2 = 0x00FFFFFFu;               /* channels 0 to 7: 111 = 480 cycles each */
    /* the list: S1..S8 = channels 0..7, then channel 17 = internal reference */
    ADC1->SQR1 = 8u << ADC_SQR1_L_Pos;        /* 9 conversions in the list */
    ADC1->SQR2 = (6u << ADC_SQR2_SQ7_Pos) | (7u << ADC_SQR2_SQ8_Pos) | (17u << ADC_SQR2_SQ9_Pos);
    ADC1->SQR3 = (0u << 0) | (1u << 5) | (2u << 10) | (3u << 15) | (4u << 20) | (5u << 25);
    ADC1->CR2 = ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_DDS;   /* continuous, DMA request after every value, forever */

    /* DMA 2 stream 0 channel 0 is wired to ADC1 */
    DMA2_Stream0->CR = 0;
    while (DMA2_Stream0->CR & DMA_SxCR_EN) {
    }
    DMA2_Stream0->PAR = (uint32_t)&ADC1->DR;
    DMA2_Stream0->M0AR = (uint32_t)adc_buf;
    DMA2_Stream0->NDTR = 9;
    DMA2_Stream0->CR = (0u << DMA_SxCR_CHSEL_Pos)         /* channel 0 = ADC1 */
                     | DMA_SxCR_PL                         /* high priority */
                     | DMA_SxCR_MSIZE_0 | DMA_SxCR_PSIZE_0 /* 16 bit memory and peripheral */
                     | DMA_SxCR_MINC                       /* advance through adc_buf */
                     | DMA_SxCR_CIRC;                      /* start again at adc_buf[0] when done */
    DMA2_Stream0->CR |= DMA_SxCR_EN;

    ADC1->CR2 |= ADC_CR2_ADON;                /* switch the converter on */
    for (n = 0; n < 1000u; n++) {             /* and give it a few microseconds to settle */
    }
    ADC1->CR2 |= ADC_CR2_SWSTART;             /* start; continuous mode keeps it going */
}

/* ------------------------------------------------------------------- LED */

static void led(uint8_t on)
{
    /* the LED on the Black Pill is connected between 3.3 V and PC13: a low pin lights it */
    GPIOC->BSRR = on ? (1u << (PIN_LED + 16u)) : (1u << PIN_LED);
}

/* ----------------------------------------------------------- the 1 ms loop */

void SysTick_Handler(void)
{
    lfr_out_t out;

    lfr_step(&ctrl, adc_buf, (uint16_t)TIM1->CNT, (uint16_t)TIM4->CNT, adc_buf[8], &out);
    motors(out.pwm[LFR_L], out.pwm[LFR_R]);
    led(out.led);
}

int main(void)
{
    uint32_t n;

    clock_init();
    gpio_init();
    pwm_init();
    encoder_init(TIM1);                      /* left encoder */
    encoder_init(TIM4);                      /* right encoder */
    adc_init();
    motors(0, 0);
    led(0);

    lfr_cfg_defaults(&cfg, FULL_SPEED);

    /* Settings for this robot.  These are the ones most likely to need a change:
     * see README.md, section "Tuning". */
    cfg.invert[LFR_L] = 1;                   /* -1 if the left wheel turns backwards for forward power */
    cfg.invert[LFR_R] = 1;                   /* -1 if the right wheel turns backwards for forward power */
    cfg.line_sign = 1;                       /* -1 if sensor 1 (PA0) is the one on the robot's right */
    cfg.track_width = 0.10f;                 /* metres between the two wheels */
    cfg.counts_per_m = 880.0f / (3.1415926f * 0.030f);   /* encoder counts per metre of travel */
    lfr_init(&ctrl, &cfg);

    /* wait until the ADC has filled the buffer once, so the first tick sees real readings */
    while ((DMA2->LISR & DMA_LISR_TCIF0) == 0u) {
    }
    DMA2->LIFCR = DMA_LIFCR_CTCIF0;

    /* the system timer runs at 1 ms.  First it only sets a flag (no interrupt):
     * wait for it 1000 times = one second of rest, so the robot can be put down. */
    SysTick->LOAD = 96000u - 1u;             /* 96 MHz / 96000 = one count every millisecond */
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    for (n = 0; n < 1000u; n++) {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0u) {
        }
    }
    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;   /* from now on every count calls SysTick_Handler */

    for (;;) {
        __WFI();                             /* sleep until the next interrupt */
    }
}
