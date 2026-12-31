# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Firmware for an STM32F446-based 3-phase motor controller (FOC / field-oriented control) driving a DRV8323 gate driver, written for the hardware at https://github.com/bgkatz/3phase_integrated. Bare-metal C with the ST HAL, no RTOS.

## Build

```
make            # application + CAN bootloader (arm-none-eabi-gcc, make and python3 on PATH)
                #   build/motorcontrol.bin  stamped application image (send this over CAN)
                #   build/motorcontrol.hex  bootloader + application (first flash over ST-Link)
                #   build/motorcontrol.elf  application only (debugging)
make DEBUG=1    # -Og/-g3 debug build
make flash      # flash bootloader + application over ST-Link (STM32_Programmer_CLI or st-flash)
make test       # PC tests (host cc + python3): bootloader fault injection, control firmware regression
make sim        # just build the control firmware for the PC (build/sim/control_sim)
make clean
```

The STM32CubeIDE project (`.cproject`) lists the same application sources and include paths (`Core/`, `Drivers/`, `control/`, `drivers/`, `mcu/stm32f4/`; not `bootloader/`). Its entries for the new folders were written by hand and have NOT been opened in CubeIDE yet: the Makefile is the build that is checked.

**Control firmware regression test** (`sim/`, `tools/test_control.py`, part of `make test`): everything in `control/` is compiled for the PC and linked with `sim/control_sim.c`, which implements the `platform/` interfaces (standing in for the F446 board, down to how a duty cycle becomes a compare value) around a simple dq motor model, and calls the real `control_isr` every cycle and `app_slow_loop` every millisecond. It runs fixed scenarios (math functions, encoder wraps, calibration with either encoder direction, position/velocity/torque control over CAN, field weakening, CAN clamping and rejection, faults, the serial setup menu, config save and reload) and prints records with floats as float32 bit patterns; every control cycle also feeds a running hash that each record ends with. The output must equal `sim/control_reference.txt` bit for bit. That is the contract for a refactor: no intended behaviour change means no change to the reference (the hardware/control split reproduced the reference recorded before it). For an intended change, read the differences, then `python3 tools/test_control.py --record` and commit the new reference with the change. The script also checks a few results against float64 math, independent of the reference. Rules that keep the output identical on every host: the build uses `-ffp-contract=off`, and the simulation outside the firmware uses only `+ - * /` and `floor` (its own `det_sincos`, never libm `sin`/`cos`). A new `platform/` function needs an implementation in `sim/control_sim.c` as well as in each `mcu/` port. Not covered: the platform implementations (`mcu/`), `drivers/`, the CubeMX setup and `main()` in `Core/`, timing. Those still need a clean target build plus bench testing by the maintainer. The motor model is self-consistent, not a prediction of the bench.

**CubeMX caveat:** `adc.c` and `tim.c` contain hand edits *outside* the `USER CODE` blocks (triple injected simultaneous ADC mode, TIM1 TRGO on update). Regenerating from `motorcontrol.ioc` will silently revert them. Don't regenerate.

## Real-time architecture (the most important thing to understand)

Everything is organized around a hard control interrupt (40 kHz on the F446 board: `DT` = 25 µs, from `board.h`) and a slow main loop:

- **`TIM1_UP_TIM10_IRQHandler`** (`stm32f4xx_it.c`, priority 0) calls `control_isr()` (`control/app.c`) every PWM cycle: kick IWDG → `analog_sample` → `ps_sample` → `run_fsm` → `can_tx_rx`. TIM1's update event also hardware-triggers the ADCs (triple injected simultaneous mode), so `analog_sample` just polls JEOC and reads fresh, PWM-synchronized samples.
- **Main loop** (`main.c` calling `app_slow_loop` in `control/app.c`, which runs `run_fsm_slow` in `fsm.c`; ~1 ms cadence) does everything slow: all `printf`, all flash writes, DRV8323 fault polling. The ISR hands work over via the `volatile` `*_pending` flags on `FSMStruct`.

Invariants to preserve:

- **Never `printf`, write flash, or do blocking SPI transactions in the ISR path** (`run_fsm` and below). The only exceptions are the encoder SPI read in `ps_sample`, the DRV gate enable/disable on state transitions, and short calibration milestone prints that occur at zero-current moments.
- **Flash writes stall the whole CPU** (up to ~0.5 s for a 16 KB config sector erase, single-bank part). They must go through `save_preferences()` (`fsm.c`), which kicks the watchdog first, and only run in states where the gate drive is off. The one exception is the config migration save in `main()`, before the control loop starts.
- **The IWDG (~4 s timeout) is kicked by the control ISR.** Don't add anything that stalls longer than the flash erase. The bootloader uses the same timeout and needs it: its 128 KB slot erase stalls for up to ~2 s, and LSI tolerance (17–47 kHz) eats the rest of the margin.
- **SPI1 (DRV8323) is shared** between the ISR (gate enable/disable on state transitions) and the main loop (fault register reads). Main-loop access must mask `PWM_ISR` around the SPI transaction, print afterwards.
- **Fault handlers call `fault_shutdown()`** — gate drive off by GPIO (never SPI; the bus may be wedged) plus TIM1 MOE clear. Keep it register-writes-only.

## Structure

- **Layers.** `control/` is the portable firmware (FOC, FSM, encoder math, calibration, CAN protocol, config storage format, `app.c`): it includes no ST header and touches hardware only through the interfaces in `platform/` (`pwm.h adc.h encoder.h gate_driver.h can_bus.h nvm.h system.h`) and the constants in the board's `board.h`. `mcu/stm32f4/platform_f4.c` implements `platform/` for the F4 with the HAL; `drivers/` holds chip drivers (DRV8323, which reaches its SPI bus through `drv_spi_transfer`); `boards/<board>/` holds `board.h` (pins, peripherals, hardware constants - most porting happens here) and `bootloader_if.h`; `Core/` and `Drivers/` are the F446 board's CubeMX project (start-up, clock and peripheral init, interrupt vectors, `main()`). `make BOARD=<name>` picks the board (only `f446_3phase` exists). **Never include a HAL / CMSIS header or name a register in `control/`**: add a function to `platform/` and implement it in each `mcu/` port and in `sim/control_sim.c`.
- Global singleton structs (`controller`, `comm_encoder`, `state`, `comm_encoder_cal`, `can_tx/rx`, `prefs`) are defined in `control/app.c` and extern'd everywhere via `structs.h`. `app_load_config()` and `app_start()` are the start-up sequence `main()` calls after the CubeMX init.
- The ADC interface returns raw counts per physical terminal; offsets, scaling and the `PHASE_ORDER` swap stay in `foc.c`. Likewise `pwm_set_duty` takes physical terminals and `set_dtc` does the swap.
- `user_config.h` — user parameters as macros aliasing `__float_reg[]`/`__int_reg[]`, persisted by `preference_writer` as CRC-checked, sequence-numbered blocks ping-ponged between flash sectors 2 and 3 (a save never destroys the previous config). Configs from older firmware - sectors 6/7, CRC or legacy pre-CRC format - are imported on first boot and re-saved to the new sectors. The bootloader parses the same block format read-only to find its node ID (`bootloader/common/boot_config.c`): keep the two in step. The block CRC is the STM32F4 CRC unit's algorithm computed in SOFTWARE (`block_crc`): the hardware unit drops a word written in the instruction straight after its reset, which made the first split build reject the newest config block on the bench (master only worked because a flash read happened to sit between the two). Boot-time sanitization in `app_load_config()` supplies defaults on an erased chip. `ENCODER_LUT` is `__int_reg[6..133]`.
- FSM (`fsm.c`): modes MENU/CALIBRATION/MOTOR/SETUP/ENCODER/FAULT. Transitions execute in the ISR (`run_fsm`); `fsm_enter_state`/`fsm_exit_state` enable/disable the gate drive. Serial input arrives via `HAL_UART_RxCpltCallback` → `update_fsm`.
- Latched faults: `check_faults` (`foc.c`, called every ISR cycle) latches overvoltage (`V_BUS_FAULT`) and gross overcurrent bits into `controller.fault`; any nonzero fault forces FAULT_MODE (gates off) until the user explicitly exits to the menu, which is what clears it. Faults are RAM-only (cleared by power cycle). `V_BUS_MAX` remains a soft torque cut below the hard fault threshold.
- FOC (`foc.c`): `commutate` is the current loop (dq0 → PI with anti-windup → SVM → `set_dtc`); `torque_control` is the outer position/velocity/torque law; `field_weaken` runs between them. `PHASE_ORDER` (set by calibration) swaps both the PWM channel and current-sense assignment.
- Modulator (`svm` in `foc.c`): `v_d`/`v_q` are phase volts, and a duty difference times the bus voltage is the line-to-line voltage asked for. At the limit `v_max = v_bus·(DTC_MAX−DTC_MIN)/√3` the duty cycles span `DTC_MIN..DTC_MAX`. (Until 2026-12 the scale was `0.5/v_max`: the voltage applied was 0.92 of the command, the duty cycles stopped at 0.037 and 0.903, and every reported voltage read 8.6 % high.)
- Trig (`math_ops.c` + `lookup.h`): `sincos_lut` does multiply-based range reduction + linear interpolation. `sin_tab` has 513 entries on the 2π/512 grid — the indexing and the table grid must match; the table header comment documents this.
- Position sensing (`position_sensor.c`): velocity is computed from **integer count** differences (`count_buff`), not the float multi-turn angle, to keep resolution independent of position magnitude. Multi-turn counts are exact to ±32768 turns.

## CAN bootloader

Full description: `docs/can_bootloader.md`. The essentials:

- Flash map (`bootloader/port/stm32f446/port_map.h`): bootloader in sectors 0-1, config in 2/3, application in sector 5 (`0x08020000`, the "main slot"), downloads staged in sector 6, sectors 4 and 7 reserved. **These addresses are baked into the bootloader**; changing them means re-flashing every board over ST-Link. The application is limited to 128 KB.
- The application runs behind the bootloader: `main()` points `SCB->VTOR` at its own vector table, and the first 16 bytes of RAM are reserved for the request word passed across a reset. `image_header` (`main.c`, placed at offset 0x200 by the linker script) is what the bootloader validates; `tools/fw_image.py` stamps its size and CRC at build time.
- `bootloader/common/` is MCU-independent and is what `make test` exercises on the PC; `bootloader/port/stm32f446/` is register-level, no HAL, no interrupts. The bootloader can only write the main and staging slots - keep it that way.
- An update never touches the config sectors, and the old firmware stays installed until a complete, CRC-checked image has been staged.
- Application side: `can_boot_cmd` (`can.c`) answers GET_INFO and ENTER in the ISR; ENTER is accepted only in MENU_MODE and the restart is done by the main loop (`bootloader_pending`).

## CAN protocol

The spec-of-record is the comment table in `control/can_protocol.h`. Frames reach it as `CanFrame`s through `platform/can_bus.h`; the bxCAN filter and mailbox code is in the platform. Summary: 11-bit ID = `(opcode << 7) | node_id` (node ID 0–127). Opcode 0 is the legacy packed 8-byte protocol (replies to `CAN_MASTER`), so plain-ID masters work unchanged. Float opcodes: SET_PV / SET_GAINS / SET_TFF (clamped, NaN-rejected, reset the command timeout), SET_REPLY_FORMAT (RAM only), READ_VARS and telemetry replies on `(0xF<<7)|CAN_ID`. Opcodes 0xD/0xE are the firmware update protocol (see above). Reads deliberately do **not** reset the CAN command timeout. Readable variables are the `CAN_VAR_*` IDs; add new ones in `can_read_variable()`. IDs 0–13 are live measurements; 14–23 are read-only config and status (setup values, `VERSION_NUM`, and the FSM state), which a host has no other way to see — the setup parameters otherwise exist only on the serial setup screen. Adding IDs is safe for older masters: unknown IDs read back NaN, so a host can feature-detect by reading one and testing for NaN.

## Conventions

- Positions/velocities on the CAN bus and in `torque_control` are output-shaft quantities (divided by gear ratio `GR`); `controller` d/q quantities are motor-side.
- All wire-format floats are float32 little-endian.
- New float inputs from outside (CAN, serial) must be clamped and NaN-checked before touching the control loop.
- **Nothing in `control/` may assume the loop rate.** `DT` comes from the board's `board.h` (the F446 board: 25 µs). Durations are written in seconds and multiplied or divided by `DT`; a per-cycle gain or filter coefficient tuned at 40 kHz goes in `control/tuning.h` as `PER_CYCLE(value at 40 kHz)`, which scales it by `DT/DT_TUNED` (exactly 1 at 40 kHz, so the F446 output is bit-identical). The velocity window is a time (`VEL_WINDOW`, 475 µs), and `CAN_TIMEOUT` stays in units of 25 µs whatever the loop rate, because stored configs and CAN masters hold numbers in that unit. `make test` builds the simulation at 20 and 10 kHz as well (`-DDT=...`) and runs `control_sim rate`, a scenario written in milliseconds, requiring calibration, position, velocity and torque control, the command timeout and the bus-voltage filter to agree with the 40 kHz results within the tolerances in `tools/test_control.py`. Only the simulation has run at another rate: no board has.
- Current loop gains: with `R_PHASE`, `L_D` and `L_Q` all set in the config (setup screen `r`, `n`, `o`; inductances entered in µH, stored in H), `k = 2π·I_BW·L` and `ki = (R/L)·DT`; with any of them zero, the defaults `K_SCALE`/`KI_D`/`KI_Q` in `tuning.h` (what every board had before the settings existed, equivalent to about 19 µH and 34 mΩ). The derived gains are checked in the simulation only, not on a bench.
- Indentation is tabs; code style follows the existing files (compact, comment only where hardware behavior isn't obvious).
