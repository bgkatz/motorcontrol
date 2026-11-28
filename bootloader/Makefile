######################################
# CAN bootloader.  Normally built from the top-level Makefile.
#   make [PORT=stm32f446]   -> build/bootloader.elf/.bin
#   make sim                -> build/libbootsim.so, the shared code built for
#                              the PC against a simulated flash (tools/test_bootloader.py)
######################################
PORT ?= stm32f446
BUILD_DIR = build
ROOT = ..

PREFIX = arm-none-eabi-
ifdef GCC_PATH
PREFIX := $(GCC_PATH)/$(PREFIX)
endif
CC = $(PREFIX)gcc
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

COMMON_SOURCES = $(wildcard common/*.c)
C_SOURCES = $(COMMON_SOURCES) $(wildcard port/$(PORT)/*.c)
ASM_SOURCES = $(ROOT)/Core/Startup/startup_stm32f446retx.s

# Soft float: the FPU is never enabled here (SystemInit is empty), so no FP instructions may be emitted
MCU = -mcpu=cortex-m4 -mthumb -mfloat-abi=soft
INCLUDES = -Icommon -Iport/$(PORT) \
	-I$(ROOT)/Drivers/CMSIS/Device/ST/STM32F4xx/Include -I$(ROOT)/Drivers/CMSIS/Include
CFLAGS = $(MCU) -DSTM32F446xx $(INCLUDES) -Os -Wall -Wextra -fdata-sections -ffunction-sections -std=gnu11 \
	-MMD -MP -MF"$(@:%.o=%.d)"
LDFLAGS = $(MCU) -nostartfiles -specs=nano.specs -specs=nosys.specs -Tport/$(PORT)/bootloader.ld \
	-Wl,-Map=$(BUILD_DIR)/bootloader.map,--gc-sections

OBJECTS = $(addprefix $(BUILD_DIR)/,$(notdir $(C_SOURCES:.c=.o))) $(BUILD_DIR)/startup.o
vpath %.c common port/$(PORT)

all: $(BUILD_DIR)/bootloader.bin

$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/startup.o: $(ASM_SOURCES) Makefile | $(BUILD_DIR)
	$(CC) -x assembler-with-cpp -c $(MCU) $< -o $@

$(BUILD_DIR)/bootloader.elf: $(OBJECTS) port/$(PORT)/bootloader.ld
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/bootloader.bin: $(BUILD_DIR)/bootloader.elf
	$(CP) -O binary -S $< $@

# PC build of the shared code, for tools/test_bootloader.py
sim: $(BUILD_DIR)/libbootsim.so
$(BUILD_DIR)/libbootsim.so: $(COMMON_SOURCES) sim/sim_port.c $(wildcard common/*.h) port/$(PORT)/port_map.h Makefile | $(BUILD_DIR)
	cc -shared -fPIC -O1 -g -Wall -Wextra -DBOOT_SIM -Icommon -Iport/$(PORT) $(COMMON_SOURCES) sim/sim_port.c -o $@

$(BUILD_DIR):
	mkdir -p $@

clean:
	rm -rf $(BUILD_DIR)

-include $(wildcard $(BUILD_DIR)/*.d)
.PHONY: all sim clean
