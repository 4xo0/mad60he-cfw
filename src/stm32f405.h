#pragma once
#include <stdint.h>

#define __IO volatile

/* ---- Core Cortex-M4F (SCB, NVIC, SysTick, DWT) ---- */
#define SCB_VTOR        (*(__IO uint32_t *)0xE000ED08UL)
#define SCB_CPACR       (*(__IO uint32_t *)0xE000ED88UL)
#define SCB_AIRCR       (*(__IO uint32_t *)0xE000ED0CUL)

#define SYST_CSR        (*(__IO uint32_t *)0xE000E010UL)
#define SYST_RVR        (*(__IO uint32_t *)0xE000E014UL)
#define SYST_CVR        (*(__IO uint32_t *)0xE000E018UL)

#define COREDEBUG_DEMCR (*(__IO uint32_t *)0xE000EDFCUL)
#define DWT_CTRL        (*(__IO uint32_t *)0xE0001000UL)
#define DWT_CYCCNT      (*(__IO uint32_t *)0xE0001004UL)

#define NVIC_ISER       ((__IO uint32_t *)0xE000E100UL)
#define NVIC_ICER       ((__IO uint32_t *)0xE000E180UL)
#define NVIC_ICPR       ((__IO uint32_t *)0xE000E280UL)
#define NVIC_IPR        ((__IO uint8_t  *)0xE000E400UL)

static inline void nvic_enable_irq(uint32_t irqn, uint8_t prio) {
    NVIC_IPR[irqn] = (uint8_t)(prio << 4);
    NVIC_ISER[irqn >> 5] = (1UL << (irqn & 31));
}

#define OTG_HS_IRQn     77U

/* ---- Flash size register (KB) ---- */
#define STM32_FLASH_SIZE_KB (*(__IO uint16_t *)0x1FFF7A22UL)

/* ---- RCC (0x40023800) ---- */
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t PLLCFGR;
    __IO uint32_t CFGR;
    __IO uint32_t CIR;
    __IO uint32_t AHB1RSTR;
    __IO uint32_t AHB2RSTR;
    __IO uint32_t AHB3RSTR;
    uint32_t RESERVED0;
    __IO uint32_t APB1RSTR;
    __IO uint32_t APB2RSTR;
    uint32_t RESERVED1[2];
    __IO uint32_t AHB1ENR;
    __IO uint32_t AHB2ENR;
    __IO uint32_t AHB3ENR;
    uint32_t RESERVED2;
    __IO uint32_t APB1ENR;
    __IO uint32_t APB2ENR;
    uint32_t RESERVED3[2];
    __IO uint32_t AHB1LPENR;
    __IO uint32_t AHB2LPENR;
    __IO uint32_t AHB3LPENR;
    uint32_t RESERVED4;
    __IO uint32_t APB1LPENR;
    __IO uint32_t APB2LPENR;
    uint32_t RESERVED5[2];
    __IO uint32_t BDCR;
    __IO uint32_t CSR;
} RCC_TypeDef;

#define RCC ((RCC_TypeDef *)0x40023800UL)

/* ---- PWR (0x40007000) ---- */
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t CSR;
} PWR_TypeDef;

#define PWR ((PWR_TypeDef *)0x40007000UL)

/* ---- FLASH (0x40023C00) ---- */
typedef struct {
    __IO uint32_t ACR;
    __IO uint32_t KEYR;
    __IO uint32_t OPTKEYR;
    __IO uint32_t SR;
    __IO uint32_t CR;
    __IO uint32_t OPTCR;
} FLASH_TypeDef;

#define FLASH ((FLASH_TypeDef *)0x40023C00UL)

/* ---- GPIO (0x40020000 + 0x400*n) ---- */
typedef struct {
    __IO uint32_t MODER;
    __IO uint32_t OTYPER;
    __IO uint32_t OSPEEDR;
    __IO uint32_t PUPDR;
    __IO uint32_t IDR;
    __IO uint32_t ODR;
    __IO uint32_t BSRR;
    __IO uint32_t LCKR;
    __IO uint32_t AFR[2];
} GPIO_TypeDef;

#define GPIOA ((GPIO_TypeDef *)0x40020000UL)
#define GPIOB ((GPIO_TypeDef *)0x40020400UL)
#define GPIOC ((GPIO_TypeDef *)0x40020800UL)
#define GPIOD ((GPIO_TypeDef *)0x40020C00UL)

/* ---- ADC1 (0x40012000) & ADC Common (0x40012300) ---- */
typedef struct {
    __IO uint32_t SR;
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMPR1;
    __IO uint32_t SMPR2;
    __IO uint32_t JOFR[4];
    __IO uint32_t HTR;
    __IO uint32_t LTR;
    __IO uint32_t SQR1;
    __IO uint32_t SQR2;
    __IO uint32_t SQR3;
    __IO uint32_t JSQR;
    __IO uint32_t JDR[4];
    __IO uint32_t DR;
} ADC_TypeDef;

typedef struct {
    __IO uint32_t CSR;
    __IO uint32_t CCR;
    __IO uint32_t CDR;
} ADC_Common_TypeDef;

#define ADC1        ((ADC_TypeDef *)0x40012000UL)
#define ADC2        ((ADC_TypeDef *)0x40012100UL)
#define ADC3        ((ADC_TypeDef *)0x40012200UL)
#define ADC_COMMON  ((ADC_Common_TypeDef *)0x40012300UL)

/* ---- DMA2 (0x40026400) ---- */
typedef struct {
    __IO uint32_t CR;
    __IO uint32_t NDTR;
    __IO uint32_t PAR;
    __IO uint32_t M0AR;
    __IO uint32_t M1AR;
    __IO uint32_t FCR;
} DMA_Stream_TypeDef;

typedef struct {
    __IO uint32_t LISR;
    __IO uint32_t HISR;
    __IO uint32_t LIFCR;
    __IO uint32_t HIFCR;
    DMA_Stream_TypeDef S[8];
} DMA_TypeDef;

#define DMA2 ((DMA_TypeDef *)0x40026400UL)

/* ---- TIM1 (0x40010000, APB2 168 MHz timer clock) ---- */
typedef struct {
    __IO uint32_t CR1;   /* 0x00 */
    __IO uint32_t CR2;   /* 0x04 */
    __IO uint32_t SMCR;  /* 0x08 */
    __IO uint32_t DIER;  /* 0x0C */
    __IO uint32_t SR;    /* 0x10 */
    __IO uint32_t EGR;   /* 0x14 */
    __IO uint32_t CCMR1; /* 0x18 */
    __IO uint32_t CCMR2; /* 0x1C */
    __IO uint32_t CCER;  /* 0x20 */
    __IO uint32_t CNT;   /* 0x24 */
    __IO uint32_t PSC;   /* 0x28 */
    __IO uint32_t ARR;   /* 0x2C */
    __IO uint32_t RCR;   /* 0x30 */
    __IO uint32_t CCR1;  /* 0x34 */
    __IO uint32_t CCR2;  /* 0x38 */
    __IO uint32_t CCR3;  /* 0x3C */
    __IO uint32_t CCR4;  /* 0x40 */
    __IO uint32_t BDTR;  /* 0x44 */
} TIM1_TypeDef;

#define TIM1 ((TIM1_TypeDef *)0x40010000UL)

/* ---- USB OTG HS (0x40040000) + Integrated HS PHY (0x40040200) ---- */
#define USB_HS_BASE     0x40040000UL
#define USB_HS_PHY_BASE 0x40040200UL

typedef struct {
    __IO uint32_t GOTGCTL;      /* 0x000 */
    __IO uint32_t GOTGINT;      /* 0x004 */
    __IO uint32_t GAHBCFG;      /* 0x008 */
    __IO uint32_t GUSBCFG;      /* 0x00C */
    __IO uint32_t GRSTCTL;      /* 0x010 */
    __IO uint32_t GINTSTS;      /* 0x014 */
    __IO uint32_t GINTMSK;      /* 0x018 */
    __IO uint32_t GRXSTSR;      /* 0x01C */
    __IO uint32_t GRXSTSP;      /* 0x020 */
    __IO uint32_t GRXFSIZ;      /* 0x024 */
    __IO uint32_t DIEPTXF0;     /* 0x028 */
    __IO uint32_t HNPTXSTS;     /* 0x02C */
    uint32_t RESERVED0[2];      /* 0x030..0x034 */
    __IO uint32_t GCCFG;        /* 0x038 */
    __IO uint32_t CID;          /* 0x03C */
    uint32_t RESERVED1[48];     /* 0x040..0x0FC */
    __IO uint32_t HPTXFSIZ;     /* 0x100 */
    __IO uint32_t DIEPTXF[8];   /* 0x104..0x120 */
} USB_OTG_Global_TypeDef;

typedef struct {
    __IO uint32_t DCFG;         /* 0x800 */
    __IO uint32_t DCTL;         /* 0x804 */
    __IO uint32_t DSTS;         /* 0x808 */
    uint32_t RESERVED0;         /* 0x80C */
    __IO uint32_t DIEPMSK;      /* 0x810 */
    __IO uint32_t DOEPMSK;      /* 0x814 */
    __IO uint32_t DAINT;        /* 0x818 */
    __IO uint32_t DAINTMSK;     /* 0x81C */
} USB_OTG_Device_TypeDef;

typedef struct {
    __IO uint32_t CTL;
    uint32_t RESERVED0;
    __IO uint32_t INT;
    uint32_t RESERVED1;
    __IO uint32_t TSIZ;
    __IO uint32_t DMA;
    __IO uint32_t TXFSTS;
    uint32_t RESERVED2;
} USB_OTG_INEndpoint_TypeDef;

typedef struct {
    __IO uint32_t CTL;
    uint32_t RESERVED0;
    __IO uint32_t INT;
    uint32_t RESERVED1;
    __IO uint32_t TSIZ;
    __IO uint32_t DMA;
    uint32_t RESERVED2[2];
} USB_OTG_OUTEndpoint_TypeDef;

#define USB_OTG_G       ((USB_OTG_Global_TypeDef *)(USB_HS_BASE + 0x000UL))
#define USB_OTG_D       ((USB_OTG_Device_TypeDef *)(USB_HS_BASE + 0x800UL))
#define USB_OTG_IN(n)   ((USB_OTG_INEndpoint_TypeDef *)(USB_HS_BASE + 0x900UL + (n) * 0x20UL))
#define USB_OTG_OUT(n)  ((USB_OTG_OUTEndpoint_TypeDef *)(USB_HS_BASE + 0xB00UL + (n) * 0x20UL))
#define USB_OTG_PCGCCTL (*(__IO uint32_t *)(USB_HS_BASE + 0xE00UL))
#define USB_OTG_FIFO(n) ((__IO uint32_t *)(USB_HS_BASE + 0x1000UL + (n) * 0x1000UL))
