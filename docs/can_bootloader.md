# Firmware update over CAN

A small bootloader lives at the start of flash and can replace the application over the CAN bus, one node at a time, addressed by the node's normal CAN ID. Stored parameters are not touched by an update.

**Status: bench-tested on one board (STM32F446, CANable/slcan on Windows), [Bench testing](#bench-testing) steps 1–11, with two nodes on the bus.** For step 1 the migration was confirmed from flash dumps, not the serial message. Step 12 was covered by flashing the unstamped image over SWD; a debug session launched from CubeIDE itself hasn't been tried. Updating one node didn't reset the other, and didn't disturb it while it ran its motor. The only visible effect was about 2% of the running node's telemetry replies being dropped: the application sends without automatic retransmission, so a reply that loses arbitration to the update traffic is lost, while its commands still arrive. Interruptions were tested with SWD resets at chosen points and with real supply cuts. A real cut during a download came back on the old firmware. A real cut timed to land during the install came back on the new firmware, though the timing data can't prove the cut fell inside the ~1.4 s install rather than just after it. After a supply cut the board kept running for 1.9–3 s on its bus capacitance.

## Using it

```
pip install python-can

python3 tools/can_flash.py --channel /dev/ttyACM0 scan
python3 tools/can_flash.py --channel /dev/ttyACM0 info  --id 1
python3 tools/can_flash.py --channel /dev/ttyACM0 flash --id 1 build/motorcontrol.bin
```

- Defaults are for a CANable with slcan firmware at 1 Mbit/s. `--interface` selects any other python-can interface.
- The target must be in menu mode. `--force-menu` sends it there first.
- `flash` first scans the bus and refuses to start if any node has its motor drive enabled (`--allow-running` overrides).
- Send `build/motorcontrol.bin` (the stamped image). The tool rejects images without a valid CRC or built for a different board, and skips a node that already runs the image.
- If the update is interrupted at any point, run the same command again.
- A node whose firmware no longer talks on CAN: start `flash`, then power-cycle the node. The bootloader listens for 100 ms on every power-up and the tool keeps knocking.

### First-time flashing (ST-Link)

`make flash` writes `build/motorcontrol.hex`, which holds the bootloader and the application. That is the whole procedure for a new board; it then starts with default parameters (CAN ID 1), as before.

Boards already in service take the same single flash. Their stored parameters are kept, provided the programmer erases only the sectors it writes (the default for both `STM32_Programmer_CLI -w` and `st-flash write`) — **do not mass-erase**. On its first boot the new firmware copies the parameters to their new location and prints `Stored config moved to its new flash location` on the serial console.

**Drag-and-drop flashing (the ST-Link's mass-storage drive):** copy `build/motorcontrol.hex` onto the drive. With current ST-Link firmware (tested with V2J46M33) this programs only the sectors the `.hex` covers, and the config survived. Older ST-Link firmware (e.g. V2J22) only accepts a `.bin` written from `0x08000000`. A combined `.bin` would have to fill sectors 2–4 in between, overwriting a migrated board's config, so update the ST-Link first (ST's ST-LinkUpgrade utility) rather than dropping a `.bin`.

Alternatively flash only `bootloader/build/bootloader.bin` at `0x08000000`. With no application the node waits in update mode at ID 1 (LED blinking at 5 Hz) and the application can be sent over CAN. Fresh boards all answer at ID 1, so do this with one fresh board on the bus at a time.

### Debugging the application

The application is linked to run at `0x08020000` and needs the bootloader in place. Flashing `motorcontrol.elf` from CubeIDE or a debugger works: an image without a size/CRC stamp is run without a CRC check and reported as "flashed by debugger" by `can_flash.py info`. Expect one extra reset on start-up (bootloader, then application).

## Flash map

STM32F446RE. Defined in `bootloader/port/stm32f446/port_map.h`; these addresses are baked into the bootloader.

| Sector | Address | Size | Use |
|---|---|---|---|
| 0–1 | `0x08000000` | 32 KB | bootloader (4.7 KB used) |
| 2 | `0x08008000` | 16 KB | config A |
| 3 | `0x0800C000` | 16 KB | config B |
| 4 | `0x08010000` | 64 KB | reserved (future table storage) |
| 5 | `0x08020000` | 128 KB | main slot: the application runs here |
| 6 | `0x08040000` | 128 KB | staging slot: downloads land here |
| 7 | `0x08060000` | 128 KB | reserved (future table storage) |

The bootloader can only erase or program the main and staging slots. That is enforced twice, in `boot_flash_erase/program` (shared code) and again in the STM32 flash routines. The config sectors are written only by the application.

Before the bootloader existed, parameters were stored in sectors 6 and 7. The application imports them from there once (`preference_writer_load`), and the bootloader looks there for its node ID on a board that hasn't booted the new firmware yet.

## How an update works

1. The host asks the application to restart into the bootloader (`ENTER`). The application only agrees in menu mode.
2. The bootloader erases the staging slot and receives the image into it in blocks. Each block is buffered in RAM, checked (byte count and CRC-32), programmed, and read back.
3. `FINALIZE` checks the whole staged image: header, board ID, vectors, CRC.
4. `BOOT` resets the node. On the way back up the bootloader sees a valid staged image that differs from the main slot, erases the main slot, copies the image across, verifies it, and then invalidates the staged copy.
5. The application starts.

Until step 4 the old firmware is untouched, so a failed or abandoned download leaves the node running what it had. Step 4 can be interrupted at any point: the staged image is still valid, so the next boot repeats it.

What is not covered: a new image that is intact but misbehaves is not rolled back automatically. Recover it by flashing a good image, using the power-up listen window if its CAN no longer works.

### Boot sequence

```
reset
  request word says "run the application"?  -> jump to it (nothing else has been touched)
  gate driver ENABLE low, clocks, CAN, watchdog
  staged image valid and different from main? -> install it
  application asked for update mode, or no valid application? -> update mode
  otherwise listen 100 ms for ENTER; none -> set "run the application", reset
```

- The application is always entered straight from a reset, so it sees the hardware exactly as it did before the bootloader existed.
- "Valid" means: header present, built for this board, vectors point into the main slot, and CRC-32 over the image matches. An unstamped (debugger-flashed) image skips the CRC.
- Update mode ends after 30 s without commands if there is an application to run. With no valid application the bootloader waits indefinitely.
- The request word is two words at `0x20000000`, kept out of both linker scripts' RAM.
- LED: on during the listen window, 5 Hz blink in update mode.

## Protocol

IDs follow the control protocol: `(opcode << 7) | node_id`.

| op | dir | ID |
|---|---|---|
| 0xD | host → node | `(0xD << 7) \| node_id` |
| 0xE | node → host | `(0xE << 7) \| node_id` |

Byte 0 is the command. Every reply is `[command, status, ...]`. Multi-byte fields are little-endian. Definitions of record: `bootloader/common/boot_shared.h`.

| cmd | name | request | reply payload | notes |
|---|---|---|---|---|
| 0x01 | GET_INFO | `[index]` | `[index][value u32][extra u8]` | also answered by the application |
| 0x02 | ENTER | `[key u32]` | — | application: restart into the bootloader (menu mode only). Bootloader: stay in update mode |
| 0x03 | ERASE | `[image_len u32]` | — | erases the staging slot; reply comes when done (up to ~2 s) |
| 0x04 | BLOCK_BEGIN | `[offset u32][len u16]` | — | len ≤ 448, offset and len multiples of 8 |
| 0x80+seq | DATA | up to 7 bytes | no reply | seq counts from 0 in each block |
| 0x05 | BLOCK_END | `[crc32 u32]` | `[next_offset u32]` | checks, programs, reads back |
| 0x06 | FINALIZE | — | `[image crc u32]` | validates the staged image |
| 0x07 | BOOT | `[key u32]` | — | resets; a staged image is installed on the way up |

Key: `0xB007C0DE`. CRCs are standard CRC-32 (zlib).

GET_INFO indices: 0 mode (value = protocol version, max frame payload, max block size; extra = 0 application / 1 listen window / 2 update mode), 1 board ID (extra = flags: 1 main valid, 2 main CRC-stamped, 4 image staged), 2 slot size, 3 firmware version (float32 bits), 4 firmware CRC, 5 firmware size, 6–8 chip UID, 9 bootloader version.

Status: 0 ok, 1 bad command, 2 bad argument, 3 wrong state, 4 bad key, 5 block incomplete, 6 CRC mismatch, 7 flash error, 8 not erased, 9 no image, 10 wrong board, 11 bad image.

Rules that make it tolerant of bus errors:

- The host sends one thing and waits for the reply, so nothing arrives while the node is erasing or programming (which stalls its CPU; the CAN receive FIFO is three frames deep).
- Every command can be repeated. A block that already landed is acknowledged without reprogramming; an erase of already-blank flash returns immediately.
- A lost data frame fails the block's byte count; nothing has been written, and the host resends the block. A duplicated frame (CAN can deliver one twice) is ignored.
- If the node resets mid-download it answers "wrong state" and the host starts the download again.
- `can_flash.py` shortens its blocks (448 → 56 bytes) and spaces out frames when blocks keep failing.
- The bootloader's CAN controller has automatic retransmission and bus-off recovery enabled.

There is no authentication: anything on the bus that can command a motor can also reflash a node.

## Code layout

| Path | What |
|---|---|
| `bootloader/common/` | MCU-independent: boot decision, image checks, install, protocol, CRC, node-ID lookup |
| `bootloader/port/stm32f446/` | clock, CAN, flash, watchdog (register-level, no HAL, no interrupts), linker script, flash map |
| `bootloader/sim/` | PC stand-in for a port: simulated flash, CAN FIFO, reset, power cuts |
| `tools/can_flash.py` | host tool |
| `tools/fw_image.py` | stamps size/CRC into an image; merges binaries into a `.hex` |
| `tools/test_bootloader.py` | fault-injection tests (`make test`) |
| `boards/f446_3phase/bootloader_if.h` | the application's include of the shared definitions |

Application side: `can_boot_cmd` (`can.c`) answers GET_INFO and ENTER from the control interrupt; the restart itself happens in `run_fsm_slow` (`fsm.c`) via `bootloader_pending`. The image header is defined in `main.c`.

Porting to another MCU (e.g. STM32G4 / CAN-FD) means a new `port/<mcu>/` directory implementing `boot_port.h` and `port_map.h`. The protocol already takes frame payload size and block size from GET_INFO, and keeps lengths to multiples of 8 bytes for 64-bit flash programming.

## Tests

`make test` builds the shared bootloader code for the PC and drives it with the real `can_flash.py` over a simulated bus. It covers:

- a normal update, a fresh board, and the real images produced by `make`;
- 3 % frame loss and 3 % duplication in both directions;
- power cuts at ~70 points through an update, during download and during install, with and without the host carrying on;
- corrupt firmware, firmware that never answers on CAN (recovered through the listen window), wrong-board / unstamped / wrong-address / truncated images;
- out-of-range and malformed requests, and direct calls to the flash routines outside the slots;
- node-ID lookup from the new, old and legacy config locations.

In every case it checks that the bootloader never starts anything but a complete image, and that flash outside the two image slots is byte-for-byte unchanged.

Not covered by the simulation: the STM32 register code in `bootloader/port/stm32f446/port.c`, the application's handling of the commands (emulated in Python in the tests), and the application's config migration.

## Bench testing

In rough order, with a serial console attached:

1. **First flash of an in-service board.** Note its CAN ID and that it is calibrated. `make flash`. Expect `Stored config moved to its new flash location` once, the same CAN ID, and the motor running without recalibration. Power-cycle: the message must not appear again.
2. **Start-up.** LED on briefly, then the application as normal. Time from power to the menu should be about 0.1 s longer than before.
3. **`scan` and `info`.** The node shows as application, menu mode, with bootloader 1.0.
4. **Update.** Change `VERSION_NUM`, `make`, `flash --id N build/motorcontrol.bin`. Serial shows the restart message, then the new version number. Parameters unchanged.
5. **Refusal.** Enter motor mode, try `flash`: refused. Motor keeps running.
6. **Second node on the bus.** Update one while the other sits in menu mode; the other must be unaffected. Then with the other running a motor and `--allow-running`.
7. **Interrupted download.** Pull the CAN cable or kill the tool mid-write. After about 30 s (or a power cycle) the old firmware runs. Rerun the tool.
8. **Power cut during download**, then **during "installing"** (the ~2 s after the write reaches 100 %). The first must come back on the old firmware; the second on the new one, possibly a couple of seconds late.
9. **Recovery through the listen window.** Start `flash`, then power-cycle the node while the tool is waiting.
10. **Bare board.** Erase a chip, flash only the bootloader, confirm 5 Hz LED blink and that `flash --id 1` installs the application.
11. **Gate drive.** With a scope or DMM on the DRV8323 ENABLE pin, confirm it stays low throughout bootloader operation.
12. **Debugger.** Flash and run `motorcontrol.elf` from CubeIDE.

On Windows, where `python3` is usually the Microsoft Store placeholder, build with `make PYTHON=python`.

Things that were open before the bench test, now confirmed on hardware: CAN bit timing against the adapter (the bootloader runs the CAN clock from a 168 MHz PLL setting, the application from 180 MHz; both give 1 Mbit/s nominal), flash erase/program on the real part, and the watchdog not tripping during the main-slot erase.
