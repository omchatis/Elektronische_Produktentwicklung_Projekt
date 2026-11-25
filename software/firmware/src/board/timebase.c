#include "board/timebase.h"

#include "stm32g4xx.h"

enum
{
    SYSTICK_RATE_HZ = 1000
};

/* SysTick is the only writer. Readers take a single aligned 32-bit sample. */
static volatile uint32_t tick_ms;

void SysTick_Handler(void)
{
    ++tick_ms;
}

bool timebase_initialize(void)
{
    /* The CMSIS startup leaves the G431 on its HSI16 reset clock. */
    SystemCoreClockUpdate();
    uint32_t ticks_per_millisecond = SystemCoreClock / SYSTICK_RATE_HZ;
    uint32_t result = SysTick_Config(ticks_per_millisecond);
    if (result != 0U)
    {
        return false;
    }

    /* SysTick_Config uses the lowest priority by default. Give the clock
     * priority over FG so a burst of edges cannot stall bus deadlines. */
    uint32_t tick_priority = (1U << __NVIC_PRIO_BITS) - 2U;
    NVIC_SetPriority(SysTick_IRQn, tick_priority);
    return true;
}

uint32_t timebase_millis(void)
{
    return tick_ms;
}

bool timebase_elapsed(uint32_t started_ms, uint32_t duration_ms)
{
    /* Unsigned subtraction handles rollover of the millisecond counter. */
    uint32_t elapsed_ms = timebase_millis() - started_ms;
    return elapsed_ms >= duration_ms;
}

void timebase_idle(void)
{
    /* Background SWD reads on this setup returned repeated RAM words while
     * the core entered and left WFI sleep. Keep it awake during debugging
     * so Live Watch can read SRAM reliably. This increases debug-session power. */
    bool debugger_attached = (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U;
    if (debugger_attached)
    {
        return;
    }
    __WFI();
}
