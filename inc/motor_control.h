/**
 * @file motor_control.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Motor mixing and PWM output control
 */

#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

#define NUM_MOTORS 4

void motor_control_init(void);
void motor_set_commands(float commands[NUM_MOTORS]);
void motor_update(void);
void motor_emergency_stop(void);
void motor_test(uint8_t motor_num, uint16_t throttle_us);

#endif // MOTOR_CONTROL_H
