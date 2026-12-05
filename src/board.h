#pragma once
#include <stdint.h>

#define SYSCLK_HZ   168000000UL
#define CYCLES_US   168UL

void board_init(void);
void delay_cycles(uint32_t cycles);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);
uint32_t micros(void);
void bootloader_jump(void) __attribute__((noreturn));
