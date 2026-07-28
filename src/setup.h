#ifndef SETUP_H_
#define SETUP_H_

#include <stdint.h>

void setup();
void setup_NVIC();
void setup_USART3(void);
void setup_SysTick(void);

// Debug serial helpers (USART3 on PB10/PB11)
void USART3_SendChar(char c);
void USART3_SendString(const char* str);

uint32_t HAL_GetTick(void);

#endif /* SETUP_H_ */