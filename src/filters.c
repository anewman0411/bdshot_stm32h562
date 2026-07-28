//## File: bdshot/src/filters.c
#include "filters.h"
#include "global_constants.h"
#include <string.h> // For memcpy in get_median
#include <math.h>   // For fabs and sqrt in adaptive Kalman

uint32_t abs_diff(uint32_t a, uint32_t b) {
    return (a > b) ? (a - b) : (b - a);
}

void sort_array(uint32_t arr[], uint8_t n) {
    for (uint8_t i = 0; i < n - 1; i++) {
        for (uint8_t j = 0; j < n - i - 1; j++) {
            if (arr[j] > arr[j + 1]) {
                uint32_t temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
            }
        }
    }
}

uint32_t get_median(uint32_t arr[], uint8_t n) {
    uint32_t temp[ERPM_WINDOW_SIZE];
    memcpy(temp, arr, n * sizeof(uint32_t));
    sort_array(temp, n);
    return temp[n / 2];
}

uint32_t get_mad(uint32_t arr[], uint8_t n, uint32_t median) {
    uint32_t devs[ERPM_WINDOW_SIZE];
    for (uint8_t i = 0; i < n; i++) {
        devs[i] = abs_diff(arr[i], median);
    }
    sort_array(devs, n);
    return devs[n / 2];
}

float kalman_update(float *state, float *P, float measurement) {
    // Predict (constant model: state unchanged, add process noise to covariance)
    *P += KALMAN_PROCESS_NOISE;

    // NEW: Adaptive boost for large innovations (sudden true changes)
    float innovation = measurement - *state;
    float sigma = sqrtf(KALMAN_MEASUREMENT_NOISE);
    if (fabsf(innovation) > 5.0f * sigma) {  // If >5 sigma, likely a true change/spike - boost uncertainty
        *P += 100.0f * KALMAN_PROCESS_NOISE;  // Temporarily increase P to raise gain K for faster tracking
    }

    // Update
    float K = *P / (*P + KALMAN_MEASUREMENT_NOISE);
    *state += K * (measurement - *state);
    *P = (1.0f - K) * *P;

    return *state;
}

float ema_update(float *state, float measurement, float alpha) {
    *state = alpha * measurement + (1.0f - alpha) * (*state);
    return *state;
}

void sort_float_array(float arr[], uint8_t n) {
    for (uint8_t i = 0; i < n - 1; i++) {
        for (uint8_t j = 0; j < n - i - 1; j++) {
            if (arr[j] > arr[j + 1]) {
                float temp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = temp;
            }
        }
    }
}

float get_float_median(float arr[], uint8_t n) {
    float temp[MAX_CALIB_SAMPLES];
    memcpy(temp, arr, n * sizeof(float));
    sort_float_array(temp, n);
    return temp[n / 2];
}