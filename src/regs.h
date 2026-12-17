/*
 * Minimal register definitions for STM32F411RE (no CMSIS/HAL).
 * Addresses: RM0383 Reference Manual.
 */
#ifndef REGS_H
#define REGS_H

#include <stdint.h>

#define __IO volatile

/* ---------------- RCC ---------------- */
typedef struct {
    __IO uint32_t CR;          /* 0x00 */
    __IO uint32_t PLLCFGR;     /* 0x04 */
    __IO uint32_t CFGR;        /* 0x08 */
    __IO uint32_t CIR;         /* 0x0C */
    __IO uint32_t AHB1RSTR;    /* 0x10 */
    __IO uint32_t AHB2RSTR;    /* 0x14 */
    uint32_t      RES0[2];     /* 0x18 */
    __IO uint32_t APB1RSTR;    /* 0x20 */
    __IO uint32_t APB2RSTR;    /* 0x24 */
    uint32_t      RES1[2];     /* 0x28 */
    __IO uint32_t AHB1ENR;     /* 0x30 */
    __IO uint32_t AHB2ENR;     /* 0x34 */
    uint32_t      RES2[2];     /* 0x38 */
    __IO uint32_t APB1ENR;     /* 0x40 */
    __IO uint32_t APB2ENR;     /* 0x44 */
} RCC_t;
#define RCC ((RCC_t *)0x40023800UL)

#define RCC_CR_HSION        (1U << 0)
#define RCC_CR_HSIRDY       (1U << 1)
#define RCC_CR_PLLON        (1U << 24)
#define RCC_CR_PLLRDY       (1U << 25)

#define RCC_AHB1ENR_GPIOAEN (1U << 0)
#define RCC_AHB1ENR_GPIOBEN (1U << 1)
#define RCC_AHB1ENR_GPIOCEN (1U << 2)
#define RCC_APB1ENR_TIM2EN  (1U << 0)
#define RCC_APB1ENR_TIM3EN  (1U << 1)
#define RCC_APB1ENR_TIM4EN  (1U << 2)
#define RCC_APB1ENR_USART2EN (1U << 17)
#define RCC_AHB1ENR_DMA2EN  (1U << 22)
#define RCC_APB2ENR_ADC1EN  (1U << 8)

/* ---------------- FLASH ---------------- */
typedef struct {
    __IO uint32_t ACR;
} FLASH_t;
#define FLASH ((FLASH_t *)0x40023C00UL)

#define FLASH_ACR_PRFTEN    (1U << 8)
#define FLASH_ACR_ICEN      (1U << 9)
#define FLASH_ACR_DCEN      (1U << 10)

/* ---------------- GPIO ---------------- */
typedef struct {
    __IO uint32_t MODER;    /* 0x00 */
    __IO uint32_t OTYPER;   /* 0x04 */
    __IO uint32_t OSPEEDR;  /* 0x08 */
    __IO uint32_t PUPDR;    /* 0x0C */
    __IO uint32_t IDR;      /* 0x10 */
    __IO uint32_t ODR;      /* 0x14 */
    __IO uint32_t BSRR;     /* 0x18 */
    __IO uint32_t LCKR;     /* 0x1C */
    __IO uint32_t AFR[2];   /* 0x20 */
} GPIO_t;
#define GPIOA ((GPIO_t *)0x40020000UL)
#define GPIOB ((GPIO_t *)0x40020400UL)
#define GPIOC ((GPIO_t *)0x40020800UL)

#define GPIO_MODE_IN   0U
#define GPIO_MODE_OUT  1U
#define GPIO_MODE_AF   2U
#define GPIO_MODE_AN   3U
#define GPIO_PULL_NONE 0U
#define GPIO_PULL_UP   1U

/* ---------------- TIM2..TIM5 (general purpose) ---------------- */
typedef struct {
    __IO uint32_t CR1;    /* 0x00 */
    __IO uint32_t CR2;    /* 0x04 */
    __IO uint32_t SMCR;   /* 0x08 */
    __IO uint32_t DIER;   /* 0x0C */
    __IO uint32_t SR;     /* 0x10 */
    __IO uint32_t EGR;    /* 0x14 */
    __IO uint32_t CCMR1;  /* 0x18 */
    __IO uint32_t CCMR2;  /* 0x1C */
    __IO uint32_t CCER;   /* 0x20 */
    __IO uint32_t CNT;    /* 0x24 */
    __IO uint32_t PSC;    /* 0x28 */
    __IO uint32_t ARR;    /* 0x2C */
    uint32_t      RES0;   /* 0x30 */
    __IO uint32_t CCR1;   /* 0x34 */
    __IO uint32_t CCR2;   /* 0x38 */
    __IO uint32_t CCR3;   /* 0x3C */
    __IO uint32_t CCR4;   /* 0x40 */
} TIM_t;
#define TIM2 ((TIM_t *)0x40000000UL)
#define TIM3 ((TIM_t *)0x40000400UL)
#define TIM4 ((TIM_t *)0x40000800UL)

#define TIM_CR1_CEN    (1U << 0)
#define TIM_CR1_URS    (1U << 2)
#define TIM_CR1_ARPE   (1U << 7)
#define TIM_DIER_UIE   (1U << 0)
#define TIM_SR_UIF     (1U << 0)
#define TIM_EGR_UG     (1U << 0)
#define TIM_CCMR1_OC1PE (1U << 3)
#define TIM_CCMR1_OC1M_PWM2 (7U << 4)
#define TIM_CCER_CC1E  (1U << 0)

/* ---------------- USART ---------------- */
typedef struct {
    __IO uint32_t SR;    /* 0x00 */
    __IO uint32_t DR;    /* 0x04 */
    __IO uint32_t BRR;   /* 0x08 */
    __IO uint32_t CR1;   /* 0x0C */
    __IO uint32_t CR2;   /* 0x10 */
    __IO uint32_t CR3;   /* 0x14 */
    __IO uint32_t GTPR;  /* 0x18 */
} USART_t;
#define USART2 ((USART_t *)0x40004400UL)

#define USART_SR_ORE   (1U << 3)
#define USART_SR_RXNE  (1U << 5)
#define USART_SR_TXE   (1U << 7)
#define USART_CR1_RE   (1U << 2)
#define USART_CR1_TE   (1U << 3)
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_UE   (1U << 13)

/* ---------------- ADC1 ---------------- */
typedef struct {
    __IO uint32_t SR;      /* 0x00 */
    __IO uint32_t CR1;     /* 0x04 */
    __IO uint32_t CR2;     /* 0x08 */
    __IO uint32_t SMPR1;   /* 0x0C */
    __IO uint32_t SMPR2;   /* 0x10 */
    __IO uint32_t JOFR[4]; /* 0x14 */
    __IO uint32_t HTR;     /* 0x24 */
    __IO uint32_t LTR;     /* 0x28 */
    __IO uint32_t SQR1;    /* 0x2C */
    __IO uint32_t SQR2;    /* 0x30 */
    __IO uint32_t SQR3;    /* 0x34 */
    __IO uint32_t JSQR;    /* 0x38 */
    __IO uint32_t JDR[4];  /* 0x3C */
    __IO uint32_t DR;      /* 0x4C */
} ADC_t;
#define ADC1    ((ADC_t *)0x40012000UL)
#define ADC_CCR (*(__IO uint32_t *)0x40012304UL)

#define ADC_CR2_ADON    (1U << 0)
#define ADC_CR2_CONT    (1U << 1)
#define ADC_CR2_DMA     (1U << 8)
#define ADC_CR2_SWSTART (1U << 30)
#define ADC_CCR_ADCPRE_DIV4 (1U << 16)

/* ---------------- DMA2 ---------------- */
typedef struct {
    __IO uint32_t LISR;    /* 0x00 */
    __IO uint32_t HISR;    /* 0x04 */
    __IO uint32_t LIFCR;   /* 0x08 */
    __IO uint32_t HIFCR;   /* 0x0C */
} DMA_t;
typedef struct {
    __IO uint32_t CR;      /* 0x00 */
    __IO uint32_t NDTR;    /* 0x04 */
    __IO uint32_t PAR;     /* 0x08 */
    __IO uint32_t M0AR;    /* 0x0C */
    __IO uint32_t M1AR;    /* 0x10 */
    __IO uint32_t FCR;     /* 0x14 */
} DMA_Stream_t;
#define DMA2     ((DMA_t *)0x40026400UL)
#define DMA2_S0  ((DMA_Stream_t *)0x40026410UL)   /* ADC1 = Stream0 / Channel0 */

#define DMA_SxCR_EN      (1U << 0)
#define DMA_SxCR_MINC    (1U << 10)
#define DMA_SxCR_PSIZE16 (1U << 11)
#define DMA_SxCR_MSIZE16 (1U << 13)
#define DMA_LISR_TCIF0   (1U << 5)
#define DMA_LISR_TEIF0   (1U << 3)
#define DMA_LIFCR_ALL0   0x3DU

/* ---------------- Cortex-M4 core ---------------- */
typedef struct {
    __IO uint32_t CTRL;
    __IO uint32_t LOAD;
    __IO uint32_t VAL;
    __IO uint32_t CALIB;
} SysTick_t;
#define SYSTICK ((SysTick_t *)0xE000E010UL)

#define NVIC_ISER ((__IO uint32_t *)0xE000E100UL)
#define SCB_CPACR (*(__IO uint32_t *)0xE000ED88UL)

/* IRQ numbers */
#define TIM2_IRQn   28
#define TIM3_IRQn   29
#define USART2_IRQn 38

static inline void nvic_enable_irq(uint32_t irqn)
{
    NVIC_ISER[irqn >> 5] = 1U << (irqn & 31U);
}

static inline void irq_disable(void) { __asm volatile ("cpsid i" ::: "memory"); }
static inline void irq_enable(void)  { __asm volatile ("cpsie i" ::: "memory"); }

#endif /* REGS_H */
