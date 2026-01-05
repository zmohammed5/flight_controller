# ==============================================================================
# Flight Controller Makefile
# Author: Zeke Mohammed
# ==============================================================================

# Project name
PROJECT = flight_controller

# Target MCU
MCU = STM32F405RG

# Toolchain
PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
AS = $(PREFIX)as
LD = $(PREFIX)ld
OBJCOPY = $(PREFIX)objcopy
OBJDUMP = $(PREFIX)objdump
SIZE = $(PREFIX)size

# Directories
SRC_DIR = src
INC_DIR = inc
LIB_DIR = lib
BUILD_DIR = build
OBJ_DIR = $(BUILD_DIR)/obj

# Source files
C_SOURCES = $(wildcard $(SRC_DIR)/*.c)
ASM_SOURCES = $(wildcard $(SRC_DIR)/*.s)

# Object files
C_OBJECTS = $(patsubst $(SRC_DIR)/%.c, $(OBJ_DIR)/%.o, $(C_SOURCES))
ASM_OBJECTS = $(patsubst $(SRC_DIR)/%.s, $(OBJ_DIR)/%.o, $(ASM_SOURCES))
OBJECTS = $(C_OBJECTS) $(ASM_OBJECTS)

# Include paths
INC_PATHS = -I$(INC_DIR) \
            -I$(LIB_DIR)/CMSIS \
            -I$(LIB_DIR)/STM32F4xx_HAL_Driver

# Compiler flags
CFLAGS = -mcpu=cortex-m4 \
         -mthumb \
         -mfloat-abi=hard \
         -mfpu=fpv4-sp-d16 \
         -O2 \
         -g3 \
         -Wall \
         -Wextra \
         -Werror \
         -ffunction-sections \
         -fdata-sections \
         $(INC_PATHS) \
         -DSTM32F405xx \
         -DUSE_HAL_DRIVER

# Linker flags
LDFLAGS = -T linker_script.ld \
          -mcpu=cortex-m4 \
          -mthumb \
          -mfloat-abi=hard \
          -mfpu=fpv4-sp-d16 \
          -specs=nosys.specs \
          -Wl,--gc-sections \
          -Wl,-Map=$(BUILD_DIR)/$(PROJECT).map

# Output files
ELF = $(BUILD_DIR)/$(PROJECT).elf
BIN = $(BUILD_DIR)/$(PROJECT).bin
HEX = $(BUILD_DIR)/$(PROJECT).hex

# ==============================================================================
# Targets
# ==============================================================================

.PHONY: all clean flash debug size help

# Default target
all: $(BIN) $(HEX) size

# Link
$(ELF): $(OBJECTS)
	@echo "Linking $@..."
	@mkdir -p $(BUILD_DIR)
	$(CC) $(LDFLAGS) $(OBJECTS) -o $@

# Generate binary
$(BIN): $(ELF)
	@echo "Generating binary $@..."
	$(OBJCOPY) -O binary $< $@

# Generate hex
$(HEX): $(ELF)
	@echo "Generating hex $@..."
	$(OBJCOPY) -O ihex $< $@

# Compile C sources
$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c
	@echo "Compiling $<..."
	@mkdir -p $(OBJ_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

# Compile assembly sources
$(OBJ_DIR)/%.o: $(SRC_DIR)/%.s
	@echo "Assembling $<..."
	@mkdir -p $(OBJ_DIR)
	$(AS) -mcpu=cortex-m4 -mthumb -o $@ $<

# Clean build artifacts
clean:
	@echo "Cleaning..."
	rm -rf $(BUILD_DIR)

# Flash to target (using st-flash)
flash: $(BIN)
	@echo "Flashing $(BIN) to STM32..."
	st-flash write $(BIN) 0x8000000

# Flash using DFU (if bootloader present)
flash-dfu: $(BIN)
	@echo "Flashing via DFU..."
	dfu-util -a 0 -s 0x08000000:leave -D $(BIN)

# Start GDB debug session
debug: $(ELF)
	@echo "Starting GDB debug session..."
	arm-none-eabi-gdb $(ELF) -ex "target remote localhost:3333"

# Display memory usage
size: $(ELF)
	@echo ""
	@echo "===== Memory Usage ====="
	@$(SIZE) $(ELF)
	@echo "========================"
	@echo "Flash: 512KB (STM32F405)"
	@echo "RAM:   192KB"
	@echo "========================"

# Help
help:
	@echo "Flight Controller Build System"
	@echo "=============================="
	@echo "Targets:"
	@echo "  all        - Build project (default)"
	@echo "  clean      - Remove build artifacts"
	@echo "  flash      - Flash firmware using st-link"
	@echo "  flash-dfu  - Flash firmware using DFU bootloader"
	@echo "  debug      - Start GDB debug session"
	@echo "  size       - Display memory usage"
	@echo "  help       - Show this message"
