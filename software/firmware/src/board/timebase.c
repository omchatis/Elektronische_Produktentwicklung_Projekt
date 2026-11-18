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
    return result == 0U;
}

uint32_t timebase_millis(void)
{
    return tick_ms;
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
