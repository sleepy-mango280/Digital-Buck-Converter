#include "board.h"

#include "buck_config.h"
#include "stm32g4xx.h"

#define CYCLES_PER_US (BUCK_SYS_CLOCK / 1000000)
#define PLL_INPUT_DIVIDER 4u
#define PLL_MULTIPLIER 85u
#define HSI_CLOCK 16000000u
#define AF_LPUART1 12u
#define WATCHDOG_RELOAD 159u

_Static_assert(HSI_CLOCK / PLL_INPUT_DIVIDER * PLL_MULTIPLIER / 2u == BUCK_SYS_CLOCK,
               "PLL settings do not give the system clock");

extern uint32_t _sfast_code, _efast_code, _sifast_code;

uint32_t SystemCoreClock = HSI_CLOCK;

void SystemInit(void)
{
    const uint32_t *from = &_sifast_code;

    SCB->CPACR |= (3u << 20) | (3u << 22);
    for (uint32_t *to = &_sfast_code; to < &_efast_code; to++) {
        *to = *from++;
    }
    __DSB();
    __ISB();
}

void _init(void);
void _init(void)
{
}

static void clock_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR5 &= ~PWR_CR5_R1MODE;
    FLASH->ACR = FLASH_ACR_LATENCY_4WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) {
    }

    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | ((PLL_INPUT_DIVIDER - 1u) << RCC_PLLCFGR_PLLM_Pos)
                 | (PLL_MULTIPLIER << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
    }
    RCC->CFGR = RCC_CFGR_HPRE_DIV2 | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
    board_delay_us(1);
    RCC->CFGR = RCC_CFGR_SW_PLL;
    SystemCoreClock = BUCK_SYS_CLOCK;
}

static void uart_init(void)
{
    RCC->APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;
    (void)RCC->APB1ENR2;
    GPIOA->AFR[0] |= (AF_LPUART1 << GPIO_AFRL_AFSEL2_Pos) | (AF_LPUART1 << GPIO_AFRL_AFSEL3_Pos);
    GPIOA->MODER &= ~(GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0);
    LPUART1->BRR = (uint32_t)(256ull * BUCK_SYS_CLOCK / BUCK_UART_BAUD);
    LPUART1->CR1 = USART_CR1_TE | USART_CR1_UE;
}

void board_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    clock_init();

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    SYSCFG->CFGR2 |= SYSCFG_CFGR2_CLL;
    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_HRTIM1_STOP;
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;

    GPIOC->PUPDR |= GPIO_PUPDR_PUPD13_1;
    GPIOC->MODER &= ~GPIO_MODER_MODE13;
    uart_init();
}

void board_delay_us(uint32_t microseconds)
{
    const uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < microseconds * CYCLES_PER_US) {
    }
}

bool board_button_pressed(void)
{
    return (GPIOC->IDR & GPIO_IDR_ID13) != 0u;
}

void board_uart_send(const char *data, size_t length)
{
    for (size_t n = 0; n < length; n++) {
        while (!(LPUART1->ISR & USART_ISR_TXE)) {
        }
        LPUART1->TDR = (uint8_t)data[n];
    }
}

void board_watchdog_start(void)
{
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0x5555u;
    IWDG->PR = 0u;
    IWDG->RLR = WATCHDOG_RELOAD;
    while (IWDG->SR != 0u) {
    }
    board_watchdog_refresh();
}

void board_watchdog_refresh(void)
{
    IWDG->KR = 0xAAAAu;
}
