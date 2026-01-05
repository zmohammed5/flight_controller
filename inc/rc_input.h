/**
 * @file rc_input.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief RC receiver input decoding
 */

#ifndef RC_INPUT_H
#define RC_INPUT_H

#include "system_config.h"
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint16_t channels[RC_NUM_CHANNELS];  // Pulse widths in microseconds
    bool signal_valid;
    uint32_t last_update_ms;
} rc_data_t;

void rc_input_init(void);
void rc_read_channels(rc_data_t *data);
bool rc_is_signal_valid(void);

#endif // RC_INPUT_H
