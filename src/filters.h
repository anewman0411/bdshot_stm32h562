//## File: bdshot/src/filters.h
#ifndef FILTERS_H_
#define FILTERS_H_

#include <stdint.h>

uint32_t abs_diff(uint32_t a, uint32_t b);
void sort_array(uint32_t arr[], uint8_t n);
uint32_t get_median(uint32_t arr[], uint8_t n);
uint32_t get_mad(uint32_t arr[], uint8_t n, uint32_t median);
float kalman_update(float *state, float *P, float measurement);
float ema_update(float *state, float measurement, float alpha);
void sort_float_array(float arr[], uint8_t n);
float get_float_median(float arr[], uint8_t n);

#endif /* FILTERS_H_ */