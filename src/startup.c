/*
 * STM32F411RE startup code: vector table + Reset_Handler.
 */
#include <stdint.h>
#include "regs.h"

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);

void Reset_Handler(void);
void Default_Handler(void);

#define WEAK_ALIAS __attribute__((weak, alias("Default_Handler")))
void NMI_Handler(void)        WEAK_ALIAS;
void HardFault_Handler(void)  WEAK_ALIAS;
void MemManage_Handler(void)  WEAK_ALIAS;
void BusFault_Handler(void)   WEAK_ALIAS;
void UsageFault_Handler(void) WEAK_ALIAS;
void SVC_Handler(void)        WEAK_ALIAS;
void DebugMon_Handler(void)   WEAK_ALIAS;
void PendSV_Handler(void)     WEAK_ALIAS;
void SysTick_Handler(void)    WEAK_ALIAS;
void TIM2_IRQHandler(void)    WEAK_ALIAS;
void TIM3_IRQHandler(void)    WEAK_ALIAS;
void USART2_IRQHandler(void)  WEAK_ALIAS;

#define IRQ(n) [16 + (n)]

__attribute__((section(".isr_vector"), used))
void (*const vector_table[16 + 86])(void) = {
    [0]  = (void (*)(void))&_estack,
    [1]  = Reset_Handler,
    [2]  = NMI_Handler,
    [3]  = HardFault_Handler,
    [4]  = MemManage_Handler,
    [5]  = BusFault_Handler,
    [6]  = UsageFault_Handler,
    [11] = SVC_Handler,
    [12] = DebugMon_Handler,
    [14] = PendSV_Handler,
    [15] = SysTick_Handler,
    IRQ(TIM2_IRQn)   = TIM2_IRQHandler,
    IRQ(TIM3_IRQn)   = TIM3_IRQHandler,
    IRQ(USART2_IRQn) = USART2_IRQHandler,
};

void Reset_Handler(void)
{
    /* Enable FPU (CP10, CP11 full access): stepper velocity profile uses float */
    SCB_CPACR |= (0xFU << 20);
    __asm volatile ("dsb\n isb");

    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata)
        *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; )
        *dst++ = 0;

    main();
    for (;;) { }
}

void Default_Handler(void)
{
    for (;;) { }
}
