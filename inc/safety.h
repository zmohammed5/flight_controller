/**
 * @file safety.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Safety checks and arming logic
 */

#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>

bool safety_arm_check(void);
bool safety_is_level(void);
bool safety_is_throttle_low(void);
void safety_update(void);

#endif // SAFETY_H
