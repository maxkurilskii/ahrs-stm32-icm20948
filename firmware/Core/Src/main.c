#include "app.h"
#include "system_clock_init.h" 

#define APP_PROCESS     0
#define TEST_RB_PERF    1
#define CURRENT_MAIN_ROUTINE    APP_PROCESS

volatile uint32_t usCounter = 0;

void SysTick_Handler(void)
{
    usCounter++; // ~90 us for one period
}

void delay_ms(uint16_t millis)
{
    uint32_t start_delay_us = usCounter;
    while ((usCounter - start_delay_us) * SYS_TICK_PERIOD_US < millis * 1000)
    {
        __NOP();
    }
}


int main(void)
{
    SysClockInit();
    SysTickInit();
    
    #if (CURRENT_MAIN_ROUTINE == APP_PROCESS)
        app_routine();
    #elif (CURRENT_MAIN_ROUTINE == TEST_RB_PERF)
        test_ring_buffer();
    #endif

    return 0;
}

