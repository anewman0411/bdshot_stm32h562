#ifndef TIMER_H_
#define TIMER_H_

#include <stdint.h>

void setup_TIM5(void);
uint64_t get_global_time(void);
void delay_micro(uint16_t delay_time);

#endif /* TIMER_H_ */