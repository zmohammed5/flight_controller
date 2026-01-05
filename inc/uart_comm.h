/**
 * @file uart_comm.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief UART communication for telemetry and configuration
 */

#ifndef UART_COMM_H
#define UART_COMM_H

#include <stdint.h>
#include <stdarg.h>

void uart_init(uint32_t baudrate);
void uart_send_byte(uint8_t byte);
void uart_send_string(const char *str);
void uart_printf(const char *format, ...);
uint8_t uart_receive_byte(void);
uint16_t uart_bytes_available(void);

#endif // UART_COMM_H
