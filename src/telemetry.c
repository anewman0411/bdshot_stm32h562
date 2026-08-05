#include "telemetry.h"
#include "stm32h5xx.h"
#include "global_constants.h"
#include "global_variables.h"
#include "filters.h" // For filter functions

// Frame-type counters - see telemetry.h.
uint32_t erpm_frames_total = 0;
uint32_t edt_frames_total = 0;
uint32_t edt_frames_by_type[8] = {0};
uint32_t bdshot_crc_fail_total = 0;

static uint32_t get_BDshot_response(uint32_t raw_buffer[], const uint8_t motor_shift);
static void read_BDshot_response(uint32_t value, uint8_t motor);
static bool BDshot_check_checksum(uint16_t value);
static uint16_t encode_period(uint32_t period);

void process_telemetry()
{
    // BDshot bit banging reads whole GPIO register.
    // Now it's time to create BDshot responses from all motors (made of individual bits).
    uint32_t motor_1_response = get_BDshot_response(dshot_bb_buffer_1_4_r, MOTOR_1);
    uint32_t motor_2_response = get_BDshot_response(dshot_bb_buffer_2_3_r, MOTOR_2);
    uint32_t motor_3_response = get_BDshot_response(dshot_bb_buffer_2_3_r, MOTOR_3);
    uint32_t motor_4_response = get_BDshot_response(dshot_bb_buffer_1_4_r, MOTOR_4);

    read_BDshot_response(motor_1_response, 1);
    read_BDshot_response(motor_2_response, 2);
    read_BDshot_response(motor_3_response, 3);
    read_BDshot_response(motor_4_response, 4);
}

static uint32_t get_BDshot_response(uint32_t raw_buffer[], const uint8_t motor_shift)
{
    // Reception starts just after transmission, so there is a lot of HIGH samples. Find first LOW bit:

    uint16_t i = 0;
    uint16_t previous_i = 0;
    uint16_t end_i = 0;
    uint32_t previous_value = 1;
    uint32_t motor_response = 0;
    uint8_t bits = 0;

    while (i < (33 * BDSHOT_RESPONSE_BITRATE / 1000 * BDSHOT_RESPONSE_OVERSAMPLING))
    {
        if (!(raw_buffer[i] & (1 << motor_shift)))
        {
            previous_value = 0;
            previous_i = i;
            end_i = i + BDSHOT_RESPONSE_LENGTH * BDSHOT_RESPONSE_OVERSAMPLING;
            break;
        }
        i++;
    }
    // if LOW edge was detected:
    if (previous_value == 0)
    {
        while (i < end_i)
        {
            // then look for changes in bits values and compute BDSHOT bits:
            if ((raw_buffer[i] & (1 << motor_shift)) != previous_value)
            {
                const uint8_t len = (i - previous_i) / BDSHOT_RESPONSE_OVERSAMPLING > 1 ? (i - previous_i) / BDSHOT_RESPONSE_OVERSAMPLING : 1; // how many bits had the same value
                bits += len;
                motor_response <<= len;
                if (previous_value != 0)
                {
                    motor_response |= (0x1FFFFF >> (21 - len)); // 21 ones right-shifted by 20 or less
                }
                previous_value = raw_buffer[i] & (1 << motor_shift);
                previous_i = i;
            }
            i++;
        }
        // if last bits were 1 they were not added so far
        motor_response <<= (BDSHOT_RESPONSE_LENGTH - bits);
        motor_response |= 0x1FFFFF >> bits; // 21 ones right-shifted

        return motor_response;
    }
    else
    { // if LOW edge was not found return incorrect motor response:
        return 0xFFFFFFFF;
    }
}

static void read_BDshot_response(uint32_t value, uint8_t motor)
{
    // BDshot frame contain 21 bytes but first is always 0 (used only for detection).
    // Next 20 bits are 4 sets of 5-bits which are mapped with 4-bits real value.
    // After all, value is 16-bit long with 12-bit eRPM value (actually it is a period of eRPM) and 4-bit CRC.
    // 12-bit eRPM value has 3 first bits od left shifting and 9-bit mantisa.

    // put nibbles in the array in places of mapped values (to reduce empty elements smallest mapped value will always be subtracted)
    // now it is easy to create real value - mapped value indicate array element which contain nibble value:
#define iv 0xFFFFFFFF
    static const uint32_t GCR_table[32] = {
        iv, iv, iv, iv, iv, iv, iv, iv, iv, 9, 10, 11, iv, 13, 14, 15,
        iv, iv, 2, 3, iv, 5, 6, 7, iv, 0, 8, 1, iv, 4, 12, iv};

    value = (value ^ (value >> 1)); // now we have GCR value

    uint32_t decoded_value = GCR_table[(value & 0x1F)];
    decoded_value |= GCR_table[((value >> 5) & 0x1F)] << 4;
    decoded_value |= GCR_table[((value >> 10) & 0x1F)] << 8;
    decoded_value |= GCR_table[((value >> 15) & 0x1F)] << 12;

    // if wrongly decoded decoded_value will be bigger than uint16_t:
    if (decoded_value < 0xFFFF && BDshot_check_checksum(decoded_value))
    {
        uint16_t data = (decoded_value >> 4) & 0xFFF; // 12-bit telemetry data
        uint8_t exp = (data >> 9) & 0x07;
        uint16_t mant = data & 0x1FF;
        bool is_erpm = (exp == 0) || (mant & 0x100); // exp == 0 or mant MSB (bit 8) set

        // Always store raw 12-bit telemetry (overwritten below if filtered eRPM)
        motors_tele[motor - 1] = data;

        if (is_erpm) {
            erpm_frames_total++;
            // eRPM frame: decode period, eRPM, RPM
            uint32_t period = mant << exp;
            uint32_t raw_erpm = (period != 0) ? 60000000UL / period : 0;
            uint32_t raw_rpm = raw_erpm * 2 / MOTOR_POLES_NUMBER;

            uint32_t processed_erpm = raw_erpm;

#if USE_MAD_FILTER
            if (erpm_count[motor - 1] < ERPM_WINDOW_SIZE) {
                // Fill history until window is full
                erpm_history[motor - 1][erpm_count[motor - 1]] = raw_erpm;
                erpm_count[motor - 1]++;
                processed_erpm = raw_erpm;
            } else {
                // Window full: apply MAD filter
                uint32_t median = get_median(erpm_history[motor - 1], ERPM_WINDOW_SIZE);
                uint32_t mad = get_mad(erpm_history[motor - 1], ERPM_WINDOW_SIZE, median);
                uint32_t deviation = abs_diff(raw_erpm, median);

                if (mad == 0 || deviation <= MAD_K * mad) {
                    // Accept raw
                    processed_erpm = raw_erpm;
                } else {
                    // Reject outlier, use median
                    processed_erpm = median;
                }

                // Add RAW to history (circular buffer) - FIXED: Always add raw to prevent sticking
                erpm_history[motor - 1][erpm_index[motor - 1]] = raw_erpm;
                erpm_index[motor - 1] = (erpm_index[motor - 1] + 1) % ERPM_WINDOW_SIZE;
            }
#endif

#if USE_EMA_FILTER
            processed_erpm = (uint32_t)ema_update(&ema_state[motor - 1], (float)processed_erpm, EMA_ALPHA);
#endif

#if USE_KALMAN_FILTER
            float filtered = kalman_update(&kalman_state[motor - 1], &kalman_P[motor - 1], (float)processed_erpm);
            processed_erpm = (uint32_t)filtered;
#endif

            motors_erpm[motor - 1] = processed_erpm;
            motors_rpm[motor - 1] = processed_erpm * 2 / MOTOR_POLES_NUMBER;

            // If any filter enabled, re-encode filtered eRPM for serial send
#if USE_MAD_FILTER || USE_EMA_FILTER || USE_KALMAN_FILTER
            uint32_t filtered_erpm = motors_erpm[motor - 1];
            uint32_t filtered_period = (filtered_erpm != 0) ? 60000000UL / filtered_erpm : 0;
            motors_tele[motor - 1] = encode_period(filtered_period);
#endif

        } else {
            edt_frames_total++;
            edt_frames_by_type[exp & 0x07]++;
            // EDT frame: update specific buffer based on exp (prefix)
            uint8_t edt_value = mant & 0xFF; // 8-bit value (doc range 0-255)
            switch (exp) {
                case 1: motors_temp[motor - 1] = edt_value; break;
                case 2: motors_volt[motor - 1] = edt_value * 0.25f; break;
                case 3: motors_curr[motor - 1] = edt_value; break;
                case 4: motors_debug1[motor - 1] = edt_value; break;
                case 5: motors_debug2[motor - 1] = edt_value; break;
                case 6: motors_stress[motor - 1] = edt_value; break;
                case 7: motors_status[motor - 1] = edt_value; break;
            }
            // motors_tele already set to raw data (no filtering for EDT)
        }

        motors_error[motor - 1] = 0.9 * motors_error[motor - 1]; // reduce motor error
    }
    else
    {
        bdshot_crc_fail_total++;
        motors_error[motor - 1] = 0.9 * motors_error[motor - 1] + 10; // increase motor error
    }
}

static bool BDshot_check_checksum(uint16_t value)
{
    // BDshot frame has 4 last bits CRC:
    if (((value ^ (value >> 4) ^ (value >> 8) ^ (value >> 12)) & 0x0F) == 0x0F)
    {
        return true;
    }
    else
    {
        return false;
    }
}

static uint16_t encode_period(uint32_t period)
{
    // Encode period back to normalized 12-bit (3 exp + 9 mant) with rounding
    if (period == 0) return 0;

    uint8_t exp = 0;
    uint32_t mant = period;

    while (mant > 511 && exp < 7) {
        mant = (mant + 1) >> 1; // Rounding shift
        exp++;
    }

    if (mant > 511) mant = 511; // Clamp

    return ((uint16_t)exp << 9) | (mant & 0x1FF);
}