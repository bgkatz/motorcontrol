######################################
# Makefile for motorcontrol firmware
# Mirrors the STM32CubeIDE build settings, but works standalone with
# the GNU Arm Embedded Toolchain (arm-none-eabi-gcc) and make.
#
# Targets:
#   make [all]    - build the application and the CAN bootloader:
#                     build/motorcontrol.bin   application image, size/CRC stamped: the file
#                                              to send over CAN (tools/can_flash.py)
#                     build/motorcontrol.hex   bootloader + application, for a first flash over ST-Link
#                     build/motorcontrol.elf   application only (debugging)
#   make flash    - flash bootloader + application over ST-Link (STM32_Programmer_CLI or st-flash on PATH)
#   make test     - run the PC tests (needs a host C compiler): the bootloader's fault-injection
#                   tests, and the control firmware against its recorded reference (sim/)
#   make sim      - build the control firmware for the PC: build/sim/control_sim
#   make clean    - remove the build directories
#
#   make BOARD=kart_inverter   - the same targets for the kart inverter (STM32G473RC), built into
#                   build/kart_inverter.  Default BOARD is f446_3phase
#
# Needs python3 (image stamping); override with e.g. `make PYTHON=python` where python3 isn't the right command (Windows).  The flash map is in bootloader/port/stm32f446/port_map.h
######################################

TARGET = motorcontrol

# Set DEBUG=1 for a -Og/-g3 build (default is optimized)
DEBUG ?= 0
OPT = -O2
ifeq ($(DEBUG), 1)
OPT = -Og -g3
endif

BUILD_DIR = build

######################################
# toolchain
######################################
PREFIX = arm-none-eabi-
# Override with e.g. `make GCC_PATH=/path/to/toolchain/bin` if not on PATH
ifdef GCC_PATH
CC = $(GCC_PATH)/$(PREFIX)gcc
AS = $(GCC_PATH)/$(PREFIX)gcc -x assembler-with-cpp
CP = $(GCC_PATH)/$(PREFIX)objcopy
SZ = $(GCC_PATH)/$(PREFIX)size
OD = $(GCC_PATH)/$(PREFIX)objdump
else
CC = $(PREFIX)gcc
AS = $(PREFIX)gcc -x assembler-with-cpp
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size
OD = $(PREFIX)objdump
endif

######################################
# sources
######################################
# control/ and drivers/ are hardware-independent; mcu/ implements the
# platform/ interfaces on one MCU family; boards/$(BOARD)/board.h maps them
# onto one board.  Core/ and Drivers/ are the F446 board's CubeMX project
BOARD ?= f446_3phase

ifeq ($(BOARD), f446_3phase)
# The F446 3-phase integrated controller: ST HAL, CubeMX project in Core/,
# behind the CAN bootloader in bootloader/
OUT_DIR = $(BUILD_DIR)
C_SOURCES = \
$(wildcard control/*.c) \
$(wildcard drivers/*.c) \
$(wildcard mcu/stm32f4/*.c) \
$(wildcard Core/Src/*.c) \
$(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c)

ASM_SOURCES = \
Core/Startup/startup_stm32f446retx.s

C_DEFS = \
-DUSE_HAL_DRIVER \
-DSTM32F446xx

BOARD_INCLUDES = \
-Idrivers \
-ICore/Inc \
-IDrivers/STM32F4xx_HAL_Driver/Inc \
-IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
-IDrivers/CMSIS/Device/ST/STM32F4xx/Include

LDSCRIPT = STM32F446RETX_FLASH.ld
APP_ADDR = 0x08020000
# what sits at the start of flash, in front of the application
FRONT = bootloader/build/bootloader.bin

else ifeq ($(BOARD), kart_inverter)
# The kart inverter's logic board (STM32G473RC): register level, no HAL, no
# bootloader yet.  Built into build/kart_inverter
OUT_DIR = $(BUILD_DIR)/$(BOARD)
C_SOURCES = \
$(wildcard control/*.c) \
$(wildcard mcu/stm32g4/*.c) \
$(wildcard boards/$(BOARD)/*.c) \
Core/Src/syscalls.c \
Core/Src/sysmem.c

ASM_SOURCES = \
Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g473xx.s

C_DEFS = \
-DSTM32G473xx

BOARD_INCLUDES = \
-Imcu/stm32g4 \
-IDrivers/CMSIS/Device/ST/STM32G4xx/Include

LDSCRIPT = boards/$(BOARD)/STM32G473RC_FLASH.ld
APP_ADDR = 0x08006000
# the 8-byte stub that starts the application, cut out of the linked program
FRONT = $(OUT_DIR)/boot_stub.bin
BIN_FLAGS = -R .boot_stub

else
$(error BOARD=$(BOARD): no such board.  f446_3phase or kart_inverter)
endif

######################################
# flags
######################################
CPU = -mcpu=cortex-m4
FPU = -mfpu=fpv4-sp-d16
FLOAT-ABI = -mfloat-abi=hard
MCU = $(CPU) -mthumb $(FPU) $(FLOAT-ABI)

C_INCLUDES = \
-I. \
-Icontrol \
-Iboards/$(BOARD) \
$(BOARD_INCLUDES) \
-IDrivers/CMSIS/Include

ASFLAGS = $(MCU) $(OPT) -Wall -fdata-sections -ffunction-sections
# make DQ_TABLE=<header> compiles a d/q current table in (control/dq_table.h).
# It is used only once it is also switched on in the setup menu ('u1')
ifdef DQ_TABLE
C_DEFS += '-DDQ_TABLE_HEADER="$(abspath $(DQ_TABLE))"'
endif

CFLAGS  = $(MCU) $(C_DEFS) $(EXTRA_DEFS) $(C_INCLUDES) $(OPT) -Wall -fdata-sections -ffunction-sections -std=gnu11
# sqrtf as the FPU instruction, not the library call that also sets errno
CFLAGS += -fno-math-errno

# generate dependency information
CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

######################################
# linker
######################################
LIBS = -lc -lm -lnosys
LDFLAGS = $(MCU) -specs=nano.specs -u _printf_float -T$(LDSCRIPT) $(LIBS) \
          -Wl,-Map=$(OUT_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

######################################
# build rules
######################################
PYTHON ?= python3
BOOTLOADER = bootloader/build/bootloader.bin
BOOTLOADER_ADDR = 0x08000000

all: $(OUT_DIR)/$(TARGET).elf $(OUT_DIR)/$(TARGET).hex $(OUT_DIR)/$(TARGET).bin

# list of objects (flattened into build dir; source basenames are unique)
OBJECTS = $(addprefix $(OUT_DIR)/,$(notdir $(C_SOURCES:.c=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
OBJECTS += $(addprefix $(OUT_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

$(OUT_DIR)/%.o: %.c Makefile | $(OUT_DIR)
	$(CC) -c $(CFLAGS) $< -o $@

$(OUT_DIR)/%.o: %.s Makefile | $(OUT_DIR)
	$(AS) -c $(ASFLAGS) $< -o $@

$(OUT_DIR)/$(TARGET).elf: $(OBJECTS) Makefile $(LDSCRIPT)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

# Application image: raw binary out of the linker, then size and CRC filled
# into its header so the bootloader can verify it
$(OUT_DIR)/$(TARGET).bin: $(OUT_DIR)/$(TARGET).elf tools/fw_image.py
	$(CP) -O binary -S $(BIN_FLAGS) $< $(OUT_DIR)/$(TARGET).unstamped.bin
	$(PYTHON) tools/fw_image.py stamp $(OUT_DIR)/$(TARGET).unstamped.bin $@

# What goes at the start of flash + application in one file, for flashing a
# board over ST-Link.  Only the sectors or pages these two occupy are
# touched, so stored config survives
$(OUT_DIR)/$(TARGET).hex: $(OUT_DIR)/$(TARGET).bin $(FRONT)
	$(PYTHON) tools/fw_image.py hex $@ $(BOOTLOADER_ADDR)=$(FRONT) $(APP_ADDR)=$(OUT_DIR)/$(TARGET).bin

$(BOOTLOADER): FORCE
	$(MAKE) -C bootloader $(if $(GCC_PATH),GCC_PATH=$(GCC_PATH))

$(OUT_DIR)/boot_stub.bin: $(OUT_DIR)/$(TARGET).elf
	$(CP) -O binary -j .boot_stub $< $@

$(OUT_DIR)/%.list: $(OUT_DIR)/%.elf
	$(OD) -h -S $< > $@

$(OUT_DIR):
	mkdir -p $@

######################################
# flash (pick whichever tool you have)
######################################
flash: all
	@STM32_Programmer_CLI -c port=SWD -w $(OUT_DIR)/$(TARGET).hex -v -rst 2>/dev/null || \
	(st-flash write $(FRONT) $(BOOTLOADER_ADDR) && st-flash --reset write $(OUT_DIR)/$(TARGET).bin $(APP_ADDR))

######################################
# PC tests
######################################
# control/ built for the PC and linked with sim/control_sim.c, which
# implements the platform/ interfaces around a motor model.  It uses the F446
# board's constants.  -ffp-contract=off keeps the compiler from fusing
# multiply-adds, so every host computes the same bits
HOST_CC ?= cc
SIM_SOURCES = $(wildcard control/*.c) sim/control_sim.c
SIM_CFLAGS = -O1 -g -ffp-contract=off -Wall -include sim/sim_prelude.h -I. -Icontrol -Iboards/f446_3phase

sim: $(BUILD_DIR)/sim/control_sim
$(BUILD_DIR)/sim/control_sim: $(SIM_SOURCES) $(wildcard control/*.h platform/*.h sim/*.h sim/tables/*.h boards/f446_3phase/*.h boards/kart_inverter/*.h bootloader/common/*.h bootloader/port/stm32f446/*.h) Makefile
	mkdir -p $(BUILD_DIR)/sim
	$(HOST_CC) $(SIM_CFLAGS) $(SIM_SOURCES) -lm -o $@
# The same program at other loop rates, for the loop-rate check in tools/test_control.py
	$(HOST_CC) $(SIM_CFLAGS) -DDT=.00005f $(SIM_SOURCES) -lm -o $@_20k
	$(HOST_CC) $(SIM_CFLAGS) -DDT=.0001f $(SIM_SOURCES) -lm -o $@_10k
# at 10 kHz with an encoder reading that is 20 us old, and the firmware told so (a board's ENC_AGE)
	$(HOST_CC) $(SIM_CFLAGS) -DDT=.0001f -DENC_AGE=.00002f -DSIM_ENC_AGE=.00002 $(SIM_SOURCES) -lm -o $@_age
# every other board's constants must at least compile with control/ on the PC
	$(HOST_CC) -fsyntax-only -ffp-contract=off -Wall -I. -Icontrol -Iboards/kart_inverter $(wildcard control/*.c)
# and with the simulation motor's d/q table compiled in
	$(HOST_CC) $(SIM_CFLAGS) '-DDQ_TABLE_HEADER="sim/tables/dq_psi_sim.h"' $(SIM_SOURCES) -lm -o $@_table

test: sim
	$(MAKE) -C bootloader sim
	$(PYTHON) tools/test_bootloader.py
	$(PYTHON) tools/test_control.py

clean:
	rm -rf $(BUILD_DIR)
	$(MAKE) -C bootloader clean

-include $(wildcard $(OUT_DIR)/*.d)

FORCE:
.PHONY: all clean flash test sim FORCE
