#include "power.h"

#include "board.h"
#include "buck_config.h"

#define AF_HRTIM 13u
#define TRIGGER_HRTIM_2 19u
#define SAMPLE_6_5_CYCLES 1u
#define VOUT_CHANNEL 1u
#define IL_CHANNEL 2u
#define VIN_CHANNEL 6u
#define COMPARE_GUARD 0x60

_Static_assert(BUCK_PWM_TICKS <= 0xFFDF, "period exceeds the timer range");
_Static_assert((int64_t)BUCK_PWM_TICKS * BUCK_SWITCHING_FREQUENCY == 32LL * BUCK_SYS_CLOCK,
               "period does not match the timer clock");
_Static_assert(BUCK_SAMPLE_COMPARE <= BUCK_PWM_TICKS - COMPARE_GUARD, "sample point too late");
_Static_assert(BUCK_DEAD_TIME_STEPS <= 511, "dead time exceeds the timer range");

static void comparators_init(void)
{
    const uint32_t internal_unbuffered = 3u;
    const uint32_t settings = COMP_CSR_INMSEL_2 | COMP_CSR_HYST_1;

    RCC->AHB2ENR |= RCC_AHB2ENR_DAC3EN;
    (void)RCC->AHB2ENR;
    DAC3->MCR = DAC_MCR_HFSEL_1 | (internal_unbuffered << DAC_MCR_MODE1_Pos)
              | (internal_unbuffered << DAC_MCR_MODE2_Pos);
    DAC3->DHR12R1 = BUCK_IL_TRIP_DAC;
    DAC3->DHR12R2 = BUCK_VOUT_TRIP_DAC;
    DAC3->CR = DAC_CR_EN1 | DAC_CR_EN2;
    board_delay_us(20);

    COMP1->CSR = settings | COMP_CSR_EN;
    COMP4->CSR = settings | COMP_CSR_EN;
    board_delay_us(20);
    COMP1->CSR |= COMP_CSR_LOCK;
    COMP4->CSR |= COMP_CSR_LOCK;
}

static void pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_HRTIM1EN;
    (void)RCC->APB2ENR;
    POWER_COMMON.DLLCR |= HRTIM_DLLCR_CALEN;
    POWER_COMMON.DLLCR |= HRTIM_DLLCR_CALRTE;
    POWER_COMMON.DLLCR |= HRTIM_DLLCR_CAL;
    while (!(POWER_COMMON.ISR & HRTIM_ISR_DLLRDY)) {
    }

    POWER_TIMER.TIMxCR = HRTIM_TIMCR_CONT;
    POWER_TIMER.PERxR = BUCK_PWM_TICKS;
    POWER_TIMER.CMP1xR = COMPARE_GUARD;
    POWER_TIMER.CMP4xR = BUCK_SAMPLE_COMPARE;
    POWER_TIMER.DTxR = ((uint32_t)BUCK_DEAD_TIME_STEPS << HRTIM_DTR_DTR_Pos)
                     | ((uint32_t)BUCK_DEAD_TIME_STEPS << HRTIM_DTR_DTF_Pos);
    POWER_TIMER.SETx1R = HRTIM_SET1R_PER;
    POWER_TIMER.RSTx1R = HRTIM_RST1R_CMP1;
    POWER_TIMER.OUTxR = HRTIM_OUTR_DTEN | HRTIM_OUTR_FAULT1_1 | HRTIM_OUTR_FAULT2_1;

    POWER_COMMON.FLTINR1 = HRTIM_FLTINR1_FLT2SRC_0 | HRTIM_FLTINR1_FLT2P
                         | HRTIM_FLTINR1_FLT4SRC_0 | HRTIM_FLTINR1_FLT4P;
    POWER_COMMON.FLTINR1 |= HRTIM_FLTINR1_FLT2E | HRTIM_FLTINR1_FLT4E;
    POWER_TIMER.FLTxR = HRTIM_FLTR_FLT2EN | HRTIM_FLTR_FLT4EN;

    POWER_COMMON.CR1 = HRTIM_CR1_ADC2USRC_0;
    POWER_COMMON.ADC2R = HRTIM_ADC2R_AD2TAC4;
    POWER_TIMER.TIMxCR |= HRTIM_TIMCR_PREEN | HRTIM_TIMCR_TRSTU;
    POWER_COMMON.CR2 = HRTIM_CR2_TASWU;
    POWER_COMMON.ICR = POWER_TRIPS;

    GPIOA->PUPDR |= GPIO_PUPDR_PUPD8_1 | GPIO_PUPDR_PUPD9_1;
    GPIOA->AFR[1] |= (AF_HRTIM << GPIO_AFRH_AFSEL8_Pos) | (AF_HRTIM << GPIO_AFRH_AFSEL9_Pos);
    GPIOA->MODER &= ~(GPIO_MODER_MODE8_0 | GPIO_MODER_MODE9_0);
}

static void adc_init(ADC_TypeDef *adc, uint32_t first, uint32_t second)
{
    adc->CR = 0u;
    adc->CR = ADC_CR_ADVREGEN;
    board_delay_us(20);
    adc->CR |= ADC_CR_ADCAL;
    while (adc->CR & ADC_CR_ADCAL) {
    }
    board_delay_us(1);
    adc->ISR = ADC_ISR_ADRDY;
    adc->CR |= ADC_CR_ADEN;
    while (!(adc->ISR & ADC_ISR_ADRDY)) {
    }

    adc->SMPR1 = (SAMPLE_6_5_CYCLES << (3u * first)) | (SAMPLE_6_5_CYCLES << (3u * second));
    adc->JSQR = (1u << ADC_JSQR_JL_Pos) | (TRIGGER_HRTIM_2 << ADC_JSQR_JEXTSEL_Pos)
              | ADC_JSQR_JEXTEN_0 | (first << ADC_JSQR_JSQ1_Pos) | (second << ADC_JSQR_JSQ2_Pos);
}

void power_init(void)
{
    comparators_init();
    pwm_init();

    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    ADC12_COMMON->CCR = ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0;
    adc_init(ADC1, VIN_CHANNEL, VOUT_CHANNEL);
    adc_init(ADC2, IL_CHANNEL, IL_CHANNEL);
}

void power_start(void)
{
    ADC1->IER = ADC_IER_JEOSIE;
    NVIC_SetPriority(ADC1_2_IRQn, 0u);
    NVIC_EnableIRQ(ADC1_2_IRQn);
    ADC2->CR |= ADC_CR_JADSTART;
    ADC1->CR |= ADC_CR_JADSTART;
    HRTIM1->sMasterRegs.MCR |= HRTIM_MCR_TACEN;
}
