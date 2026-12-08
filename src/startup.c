#include "stm32f405.h"

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss, _sccm, _eccm;
extern int main(void);

void Default_Handler(void) {
    while (1) {
        __asm volatile("nop");
    }
}

/* Reset MCU on unhandled fault */
void Fault_Handler(void) {
    __asm volatile("dsb");
    SCB_AIRCR = 0x05FA0004UL;
    while (1) {
        __asm volatile("nop");
    }
}

void Reset_Handler(void) {
    /* Set VTOR to app base 0x08020000 */
    SCB_VTOR = 0x08020000UL;

    /* Enable FPU (CP10 and CP11 full access) */
    SCB_CPACR |= (0xFUL << 20);
    __asm volatile("dsb\n isb");

    /* Copy .data from FLASH to RAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* Zero .bss */
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0;
    }

    /* Enable 64 KB CCM RAM clock (RCC_AHB1ENR bit 20) and zero .ccm_bss */
    RCC->AHB1ENR |= (1UL << 20);
    (void)RCC->AHB1ENR;
    dst = &_sccm;
    while (dst < &_eccm) {
        *dst++ = 0;
    }

    __asm volatile("dsb\n isb");

    main();
    Fault_Handler();
}

void OTG_HS_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

/* Cortex-M4 vector table: 16 core exceptions + 82 STM32F405 IRQs (IRQ 77 = OTG_HS) */
__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 82] = {
    (uint32_t)&_estack,             /*  0: Initial MSP */
    (uint32_t)Reset_Handler,        /*  1: Reset */
    (uint32_t)Fault_Handler,        /*  2: NMI */
    (uint32_t)Fault_Handler,        /*  3: HardFault */
    (uint32_t)Fault_Handler,        /*  4: MemManage */
    (uint32_t)Fault_Handler,        /*  5: BusFault */
    (uint32_t)Fault_Handler,        /*  6: UsageFault */
    0, 0, 0, 0,                     /*  7..10: Reserved */
    (uint32_t)Default_Handler,      /* 11: SVCall */
    (uint32_t)Default_Handler,      /* 12: DebugMon */
    0,                              /* 13: Reserved */
    (uint32_t)Default_Handler,      /* 14: PendSV */
    (uint32_t)Default_Handler,      /* 15: SysTick */

    /* External IRQs 0..76 */
    [16 ... 16 + 76] = (uint32_t)Default_Handler,
    /* IRQ 77: OTG_HS global interrupt */
    [16 + OTG_HS_IRQn] = (uint32_t)OTG_HS_IRQHandler,
    /* External IRQs 78..81 */
    [16 + 78 ... 16 + 81] = (uint32_t)Default_Handler,
};
