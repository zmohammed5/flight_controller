/**
 * @file flash_storage.h
 * @author Zeke Mohammed
 * @date March 2024
 * @brief Non-volatile configuration storage in STM32 flash
 */

#ifndef FLASH_STORAGE_H
#define FLASH_STORAGE_H

#include <stdint.h>

typedef enum {
    FLASH_OK = 0,
    FLASH_ERROR,
    FLASH_ERROR_INVALID_DATA
} flash_status_t;

flash_status_t flash_save_config(void);
flash_status_t flash_load_config(void);
flash_status_t flash_erase_config(void);

#endif // FLASH_STORAGE_H
