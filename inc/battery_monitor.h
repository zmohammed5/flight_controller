/**
 * @file battery_monitor.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Battery voltage monitoring via ADC
 */

#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H

#include <stdint.h>
#include <stdbool.h>

void battery_monitor_init(void);
float battery_get_voltage(void);
uint8_t battery_get_cell_count(void);
bool battery_is_low(void);
bool battery_is_critical(void);

#endif // BATTERY_MONITOR_H
