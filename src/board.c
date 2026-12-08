#include "board.h"
#include "stm32f405.h"

static void gpio_set_mode(GPIO_TypeDef *port, uint8_t pin, uint8_t mode, uint8_t speed, uint8_t pupd, uint8_t af) {
    uint32_t s2 = pin * 2U;
    port->MODER   = (port->MODER   & ~(3UL << s2)) | ((uint32_t)mode  << s2);
    port->OSPEEDR = (port->OSPEEDR & ~(3UL << s2)) | ((uint32_t)speed << s2);
    port->PUPDR   = (port->PUPDR   & ~(3UL << s2)) | ((uint32_t)pupd  << s2);
    if (mode == 2U) {
        uint8_t idx = pin >> 3;
        uint32_t s4 = (pin & 7U) * 4U;
        port->AFR[idx] = (port->AFR[idx] & ~(0xFUL << s4)) | ((uint32_t)af << s4);
    }
}

__attribute__((cold)) void board_init(void) {
    /* 168 MHz PLL from 16 MHz HSE (matches stock clock tree) */
    RCC->APB1ENR |= (1UL << 28);   /* PWREN */
    PWR->CR = 0x0000C000UL;        /* Regulator Voltage Scale 1 (168 MHz) */

    /* Ensure HSI is on and selected as SYSCLK before reconfiguring PLL */
    RCC->CR |= (1UL << 0);         /* HSION */
    while (!(RCC->CR & (1UL << 1))) {} /* HSIRDY */
    RCC->CFGR &= ~3UL;             /* SW = HSI */
    while ((RCC->CFGR & 0xCUL) != 0UL) {}

    /* Turn off PLL before changing PLLCFGR */
    RCC->CR &= ~(1UL << 24);       /* PLLON = 0 */
    while (RCC->CR & (1UL << 25)) {}

    /* Enable 16 MHz HSE */
    RCC->CR |= (1UL << 16);        /* HSEON */
    while (!(RCC->CR & (1UL << 17))) {} /* HSERDY */

    /* PLL: M=16, N=336, P=2, Q=7, PLLSRC=HSE -> 168 MHz SYSCLK, 48 MHz USB */
    RCC->PLLCFGR = 0x07405410UL;
    RCC->CR |= (1UL << 24);        /* PLLON */
    while (!(RCC->CR & (1UL << 25))) {} /* PLLRDY */

    /* Flash 5 wait states + prefetch + ICache + DCache */
    FLASH->ACR = 0x00000705UL;
    while ((FLASH->ACR & 0xFUL) != 5UL) {}

    /* Bus prescalers: HPRE=1 (168MHz), PPRE1=DIV4 (42MHz), PPRE2=DIV2 (84MHz) */
    RCC->CFGR = 0x00009400UL;

    /* Switch SYSCLK to PLL */
    RCC->CFGR |= 2UL;
    while ((RCC->CFGR & 0xCUL) != 8UL) {}

    /* Enable SYSCFG clock */
    RCC->APB2ENR |= (1UL << 14);

    /* DWT cycle counter */
    COREDEBUG_DEMCR |= (1UL << 24); /* TRCENA */
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1UL;

    /* 3. Enable GPIOA, GPIOB, GPIOC, GPIOD clocks */
    RCC->AHB1ENR |= (1UL << 0) | (1UL << 1) | (1UL << 2) | (1UL << 3);
    (void)RCC->AHB1ENR;

    /* USB OTG HS pins: PB14 (DM), PB15 (DP) -> AF12, Very High Speed */
    gpio_set_mode(GPIOB, 14, 2, 3, 0, 12);
    gpio_set_mode(GPIOB, 15, 2, 3, 0, 12);

    /* 5 Hall-effect analog row inputs: PA0, PA1, PA2, PA3, PA7 -> Analog (mode=3) */
    gpio_set_mode(GPIOA, 0, 3, 0, 0, 0);
    gpio_set_mode(GPIOA, 1, 3, 0, 0, 0);
    gpio_set_mode(GPIOA, 2, 3, 0, 0, 0);
    gpio_set_mode(GPIOA, 3, 3, 0, 0, 0);
    gpio_set_mode(GPIOA, 7, 3, 0, 0, 0);

    /* 14 active-low Hall column outputs: idle HIGH before switching to output */
    GPIOA->BSRR = (1UL<<8)|(1UL<<9)|(1UL<<10)|(1UL<<11)|(1UL<<12)|(1UL<<15);
    GPIOC->BSRR = (1UL<<10)|(1UL<<11)|(1UL<<12);
    GPIOD->BSRR = (1UL<<2);
    GPIOB->BSRR = (1UL<<3)|(1UL<<4)|(1UL<<5)|(1UL<<6);

    /* Medium drive (25 MHz) cuts switching coupling into PA0..PA3/PA7 */
    const uint8_t pa_cols[] = {8, 9, 10, 11, 12, 15};
    for (unsigned i = 0; i < sizeof(pa_cols); i++)
        gpio_set_mode(GPIOA, pa_cols[i], 1, 1, 0, 0);
    const uint8_t pc_cols[] = {10, 11, 12};
    for (unsigned i = 0; i < sizeof(pc_cols); i++)
        gpio_set_mode(GPIOC, pc_cols[i], 1, 1, 0, 0);
    gpio_set_mode(GPIOD, 2, 1, 1, 0, 0);
    const uint8_t pb_cols[] = {3, 4, 5, 6};
    for (unsigned i = 0; i < sizeof(pb_cols); i++)
        gpio_set_mode(GPIOB, pb_cols[i], 1, 1, 0, 0);
}

void delay_cycles(uint32_t cycles) {
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) {}
}

void delay_us(uint32_t us) {
    delay_cycles(us * CYCLES_US);
}

void delay_ms(uint32_t ms) {
    while (ms--) {
        delay_us(1000U);
    }
}

uint32_t micros(void) {
    return DWT_CYCCNT / CYCLES_US;
}

/* Bootloader jump sequence matching stock FUN_080266e4 */
__attribute__((cold)) void bootloader_jump(void) {
    /* Soft-disconnect USB if already clocked so host sees clean detach */
    if (RCC->AHB1ENR & (1UL << 29)) {
        USB_OTG_D->DCTL |= (1UL << 1); /* SDIS */
        delay_ms(20);
    }

    /* Write DuckBread bootloader magic at top of 128 KB SRAM */
    *(__IO uint32_t *)0x2001FFFCUL = 0x96969696UL;

    __asm volatile("cpsid i");

    /* Reset all peripherals */
    RCC->APB1RSTR = 0xFFFFFFFFUL; RCC->APB1RSTR = 0;
    RCC->APB2RSTR = 0xFFFFFFFFUL; RCC->APB2RSTR = 0;
    RCC->AHB1RSTR = 0xFFFFFFFFUL; RCC->AHB1RSTR = 0;
    RCC->AHB2RSTR = 0xFFFFFFFFUL; RCC->AHB2RSTR = 0;

    /* Reset clocks back to HSI */
    RCC->CR |= 1UL;
    RCC->CFGR = 0;
    RCC->CR &= 0xEAF6FFFFUL;
    RCC->PLLCFGR = 0x24003010UL;
    RCC->CR &= 0xFFFBFFFFUL;
    RCC->CIR = 0;

    /* Stop SysTick and clear all NVIC enables & pending IRQs */
    SYST_CSR = 0;
    SYST_RVR = 0;
    SYST_CVR = 0;
    for (int i = 0; i < 8; i++) {
        NVIC_ICER[i] = 0xFFFFFFFFUL;
        NVIC_ICPR[i] = 0xFFFFFFFFUL;
    }

    __asm volatile("dsb\n isb\n cpsie i");

    /* Relocate VTOR to resident bootloader (0x08000000) and jump */
    SCB_VTOR = 0x08000000UL;
    uint32_t boot_msp   = *(const uint32_t *)0x08000000UL;
    uint32_t boot_reset = *(const uint32_t *)0x08000004UL;
    __asm volatile("msr msp, %0" :: "r"(boot_msp));
    ((void (*)(void))boot_reset)();
    while (1) {}
}
