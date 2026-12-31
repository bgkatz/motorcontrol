# motorcontrol
Written specifically for these motor controllers
https://github.com/bgkatz/3phase_integrated
but intended to be easy to port.
 
To build from the command line, install the GNU Arm Embedded Toolchain (arm-none-eabi-gcc) and make, then:

    make            # builds the application and the CAN bootloader
    make DEBUG=1    # -Og/-g3 debug build
    make flash      # flash bootloader + application over ST-Link (STM32_Programmer_CLI or st-flash)
    make test       # PC tests: bootloader, and the control firmware against its recorded reference
    make clean

The build also needs python3.  Firmware can be updated over the CAN bus once
the bootloader is installed - see [docs/can_bootloader.md](docs/can_bootloader.md):

    python3 tools/can_flash.py --channel /dev/ttyACM0 flash --id 1 build/motorcontrol.bin

**Upgrading a board from firmware older than 2.1:** flash `build/motorcontrol.hex`
(bootloader + application) once, over ST-Link: `make flash`, or drag and drop the
`.hex` onto the ST-Link drive with current ST-Link firmware.  Stored calibration
and settings are kept.  Flashing only the application (e.g. from Cube IDE) is not
enough on such a board: the application now runs at 0x08020000 behind the
bootloader, and the old firmware at the start of flash would keep running.
Downgrading to pre-2.1 firmware is not supported.

Also still builds with ST's Cube IDE:
https://www.st.com/en/development-tools/stm32cubeide.html

Most hardware configuration can be done through boards/f446_3phase/board.h
