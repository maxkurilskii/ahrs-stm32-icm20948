#ifndef COMMON_H
#define COMMON_H

#include "stm32f767xx.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define SYS_TICK_PERIOD_US     90

extern volatile uint32_t usCounter;
void delay_ms(uint16_t millis);

#endif

