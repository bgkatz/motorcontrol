# Firmware update over CAN — feasibility and plan

Status: **plan only, nothing implemented.** Nothing here has been built or bench-tested.

## Verdict

Feasible, and the existing design makes it fairly clean:

- The application is ~58 KB (`Release/motorcontrol.bin`; 67 KB at `-Og`). The chip has 256 KB of flash below the config sectors, so there is room for a resident bootloader plus ~4x firmware growth.
- Config already lives in its own sectors (6 and 7), CRC-checked and self-describing. A bootloader that never touches those sectors preserves params with **no save/restore step at all**.
- The CAN ID scheme has free opcodes (0x7–0xE), and the app's hardware filter already passes every opcode for its node ID, so new frames reach `can_tx_rx` with no filter changes. Firmware without the feature silently ignores them, so mixed buses are fine.
- The ST ROM bootloader is **not** an option: on the F446 its CAN interface is CAN2 on PB5/PB13 at 125 kbit/s (per AN2606 — worth a re-check, but I'm fairly sure), this board uses CAN1 on PB8/PB9, and the ROM protocol has no node addressing anyway. So this needs a custom bootloader.

Recommended approach: a small **resident CAN bootloader** in the first 32 KB of flash, with a single application slot that is updated in place. The bootloader is never rewritten over CAN, which is what makes an interrupted update recoverable.

## Flash layout

STM32F446RE sectors, current use, and proposed use:

| Sector | Address | Size | Today | Proposed |
|---|---|---|---|---|
| 0–1 | `0x08000000` | 2 × 16 KB | app | **bootloader** (target < 16 KB, 32 KB reserved) |
| 2–3 | `0x08008000` | 2 × 16 KB | app | **app** (vector table + image header at the start) |
| 4 | `0x08010000` | 64 KB | app | app |
| 5 | `0x08020000` | 128 KB | unused | app (growth room; 224 KB total) |
| 6 | `0x08040000` | 128 KB | config A | config A — unchanged |
| 7 | `0x08060000` | 128 KB | config B | config B — unchanged |

Alternatives considered and rejected:

- **A/B dual app slots with rollback.** The uneven sector sizes make two equal slots awkward (112 KB + 128 KB), and each image would have to be linked per slot or built position-independent. A resident bootloader that can always speak CAN gives the same "can't brick it" property for far less complexity. The cost is that a failed update leaves the node in the bootloader (no motor function) until the update is retried, rather than running the old firmware.
- **App updates itself, no bootloader.** Any interruption bricks the node until someone attaches an ST-Link.

## Preserving params

- The bootloader has a hard-coded writable range `[0x08008000, 0x08040000)`. Erase/program requests outside it are refused in the lowest-level flash wrapper, not just in the protocol layer. It contains no code path that can erase sectors 6/7 or 0/1.
- The bootloader **reads** the config (read-only) to learn its node ID: same magic/version/CRC/sequence selection as `preference_writer_load`, plus the legacy raw-register fallback. If nothing valid is found it uses ID 1, the same default the app applies.
- The remaining risk is a new firmware that changes the register layout. That is already covered by `CONFIG_VERSION`; the rule to keep is "new firmware must be able to import every older config version", as the legacy import does today.
- Side benefit: the app's linker script currently declares `FLASH LENGTH = 512K`, so an oversized build would silently link over the config sectors. Shrinking it to 224 K turns that into a link error.

## Boot flow

```
reset
  └─ bootloader, before touching any clock or peripheral:
       RAM flag == BOOT_APP and app image valid?  ── yes ──► clear flag, jump to app
       │ no
       init: ENABLE pin low (gate drive off), HSE+PLL, CAN1 @ 1 Mbit, node ID from config
       RAM flag == STAY (app asked for update)  ──► update mode
       app image invalid                        ──► update mode (stays forever, LED blinks)
       otherwise: listen ~100 ms for an ENTER frame addressed to this node
             got one ──► update mode
             none    ──► set RAM flag = BOOT_APP, system reset
```

Points worth calling out:

- **Jumping via a reset.** The app is only ever entered from a pristine reset state, with the bootloader having touched nothing. This avoids the classic problem of the app's `SystemClock_Config` failing because the PLL is already the system clock, and means the app needs no awareness of what the bootloader configured.
- **The RAM flag** is a magic word (plus its complement) at a fixed address excluded from `.data`/`.bss` in both linker scripts. RAM survives `NVIC_SystemReset`. Random power-on contents matching is a ~2⁻⁶⁴ event, and the worst outcome is an extra timeout in the bootloader.
- **The 100 ms listen window** is the recovery path for an app that passes its CRC but has broken CAN, or that crash-loops on the watchdog: power-cycle (or let it reset) while the host repeats ENTER. It costs ~100 ms of boot time. This is a judgement call — see open questions.
- **Image validity** is decided on every boot from an image header at a fixed offset after the vector table: magic, board ID, version, length, CRC-32 over the image. A partially written image fails the CRC and the node stays in update mode. There is no separate "commit" marker to get out of sync.
- **Reset-cause flags**: the bootloader must not clear `RCC->CSR`, so the app's "last reset was the watchdog" message keeps working.
- **Watchdog**: the IWDG is off after reset. The bootloader starts it in update mode and kicks it from its loop, erasing one sector at a time with a kick between each (worst single stall ~2 s for sector 5, within the 4 s timeout).
- **Idle timeout**: in update mode with a valid app and no valid frames for ~30 s, boot the app. With an invalid app, stay forever.

### Entering from the running app

A new CAN command, accepted **only in `MENU_MODE`** (gate drive off) and carrying a 4-byte key so a stray frame can't trigger it. Following the existing ISR/main-loop split: `can_tx_rx` sets a `bootloader_pending` flag on `FSMStruct`; `run_fsm_slow` masks `PWM_ISR`, calls `fault_shutdown()`, writes the RAM flag, and resets. In any other mode the node replies with a "wrong state" status and does nothing.

## CAN protocol

Two of the free opcodes, same ID scheme as today, so targeting a node works exactly as it does for control frames and other nodes' hardware filters drop everything:

| op | name | dir | ID |
|---|---|---|---|
| 0xD | BOOT_CMD | host → node | `(0xD<<7) \| node_id` |
| 0xE | BOOT_REPLY | node → host | `(0xE<<7) \| node_id` |

High opcodes lose arbitration to control traffic, so an update yields to other nodes' commands on a live bus.

Commands (byte 0 = command; bit 7 set = data frame). Every reply echoes the command and carries a status byte.

| cmd | name | payload | behaviour |
|---|---|---|---|
| 0x01 | GET_INFO | `[index]` | mode (app / bootloader), protocol version, bootloader version, app version + CRC, app region size, max block size, 96-bit chip UID. **Answered by the app too**, so the host can always tell which side it is talking to. |
| 0x02 | ENTER | `[key u32]` | app: reset into the bootloader. Bootloader: stay in update mode. |
| 0x03 | ERASE | `[image_len u32]` | erase only the sectors the image needs, skipping any that are already blank. Replies when done. |
| 0x04 | BLOCK_BEGIN | `[offset u32][len u16]` | start a block (≤ 448 bytes) into a RAM buffer |
| 0x80+seq | DATA | `[7 bytes]` | block payload; `seq` counts from 0 within the block |
| 0x05 | BLOCK_END | `[crc32]` | check byte count + CRC of the RAM buffer, program, read back, reply with next expected offset |
| 0x06 | FINALIZE | — | verify the whole image against its header; reply pass/fail |
| 0x07 | BOOT | — | reset into the app (refused if the image is invalid) |

Throughput: at 1 Mbit a 58 KB image is ~8500 frames, about 1.5 s of bus time; in practice 5–20 s end to end, dominated by the erase (~2 s) and the USB-CAN adapter's per-block turnaround.

### Error tolerance

The design principle is that the **host drives, every step is acknowledged, and every command is idempotent**, so the answer to any error is "send it again".

| Failure | Handling |
|---|---|
| Corrupted frame | CAN's own CRC drops it; appears as a lost frame. |
| Lost data frame | Sequence gap or short byte count → block NAK → host resends the block. Nothing was written to flash yet. |
| Duplicated frame (CAN retransmit after a late error) | Same `seq` as the previous frame → ignored. |
| Lost reply | Host times out and repeats the command. A repeated block whose contents already match flash is ACKed without reprogramming; a repeated ERASE finds the sectors blank and returns immediately. |
| Frames arriving during a flash stall | Can't happen within the protocol: the host never sends while waiting for an ACK, and a block is only programmed after its last frame. (The bxCAN RX FIFO is only 3 deep and the CPU stalls during flash operations, which is why data is buffered in RAM per block rather than written as it arrives.) |
| Flash program failure | Read-back verify after each block → error status; whole-image CRC at FINALIZE and again at every boot. |
| Host crash / cable pulled / power loss mid-update | Image CRC fails at next boot → node waits in update mode at its usual ID. Rerun the tool. |
| Bus-off | Bootloader enables automatic bus-off recovery and automatic retransmission (the app currently has both off). |
| Wrong firmware for the board | Board ID in the image header is checked on the first block and at FINALIZE. |
| Update sent to a node that is driving a motor | ENTER refused outside `MENU_MODE`. |

Not covered: authentication. Anyone on the bus can reflash a node, as anyone on the bus can already command torque. The CRC protects against corruption, not malice.

## Work breakdown

1. **Bootloader** — new `bootloader/` directory with its own Makefile and linker script (`0x08000000`, 32 KB), built `-Os`, no `printf`. Split into:
   - `boot_proto.c` — the protocol state machine, hardware-independent (frames in, frames out, flash through a small interface);
   - `boot_hw.c` — clock, CAN1, flash, IWDG, LED, config read;
   - shared headers for the image header, RAM flag, and opcodes, included by both app and bootloader.
2. **Application changes**
   - `STM32F446RETX_FLASH.ld`: `FLASH ORIGIN = 0x08008000, LENGTH = 224K`; an `.image_header` section after `.isr_vector`; reserve the RAM flag word.
   - `system_stm32f4xx.c`: `VECT_TAB_OFFSET = 0x8000`.
   - `can.h` / `stm32f4xx_it.c`: BOOT_CMD handling (GET_INFO, ENTER) and the protocol table entry.
   - `fsm.h` / `fsm.c`: `bootloader_pending` and its main-loop handler.
3. **Build** — a post-build script stamps length + CRC into the header; `make` produces the app image for CAN update and a combined bootloader+app `.hex` for first-time ST-Link flashing; `make flash` writes both.
4. **Host tool** — `tools/can_flash.py` on `python-can` (so SocketCAN, slcan, PCAN, etc. all work): `info`, `scan` (GET_INFO to IDs 0–127), `flash --id N image.bin` with retries and progress.
5. **Docs** — `can.h` table, `CLAUDE.md`, README.

### Verification before any hardware

In keeping with how math changes are verified here: compile `boot_proto.c` natively against a simulated flash (bits can only be cleared without an erase; writes outside the app range trap) and drive it with the real `can_flash.py` over a virtual bus, with fault injection — dropped, duplicated and delayed frames, lost replies, and a simulated reset at every point in an update. Pass criteria: the image either ends up bit-exact and valid, or invalid-and-recoverable; the config sectors are never touched. Then bench: update with a second node on the bus, pull power mid-erase and mid-write, confirm calibration and CAN ID survive.

## Migration and caveats

- **One ST-Link flash per board** is unavoidable to install the bootloader and the relocated app. Use a sector-erase write (the current `make flash` tools do this), not a mass erase, and existing configs carry over.
- **Bootloader updates** remain ST-Link only, by design. Optionally write-protect sectors 0–1 in the option bytes.
- **CubeIDE / debugger flashing**: an image that hasn't been through the stamping script has no valid CRC. Proposal: the header's length field is `0xFFFFFFFF` until stamped, and the bootloader boots such an image without a CRC check, reporting it as "unstamped" in GET_INFO. Unstamped images can only arrive over ST-Link, never over CAN, so this doesn't weaken update safety.
- **Two nodes with the same ID** (e.g. two fresh boards both defaulting to 1) can't be updated separately; GET_INFO replies would collide. The chip UID is reported so a later "select by UID" command could fix this; not planned for v1.
- The checked-in `Debug/` and `Release/` CubeIDE outputs will be stale after the relocation.

## Decisions so far

- Boot listen window: ~100 ms, accepted.
- Host adapter: CANable over slcan; the tool defaults to `python-can`'s `slcan` interface.
- Updates happen with no motors running: the tool checks every node it can see is in menu mode before starting.
- Bootloader reservation: 32 KB.
- Fallback to the old firmware is wanted if it isn't a big lift — see below. Layout choice is pending one question.

## Keeping the old firmware on a failed update (staging slot)

Proposed instead of true A/B: the bootloader downloads into a **staging slot**, and only after the staged image passes its CRC does it erase the main slot and copy it across. The app always runs from the main slot, so there is one link address and one image.

- Download fails or is interrupted: main slot untouched, old firmware boots as normal.
- Power lost during the copy: staging is still valid, so the bootloader repeats the copy on the next boot. The rule is simply "staging valid and different from main → copy", so there is no marker to get out of sync.
- Not covered: automatic rollback from a new image that is intact but misbehaves. That case is recovered by re-flashing over CAN through the boot listen window. Covering it needs true A/B (two link addresses, boot-confirmation counter), which is the larger lift.

Extra work over the single-slot design: a copy routine and a slightly longer boot decision. Small.

### Flash budget with two slots

The limit is sector granularity, not total flash. The config is ~1.3 KB but occupies two 128 KB sectors.

| | Layout 1: config stays put | Layout 2: config moves to small sectors |
|---|---|---|
| Sectors 0–1 (32 KB) | bootloader | bootloader |
| Sectors 2–3 (2 × 16 KB) | main slot | config A / config B |
| Sector 4 (64 KB) | main slot | main slot |
| Sector 5 (128 KB) | staging | main slot |
| Sectors 6–7 (2 × 128 KB) | config A / config B | staging |
| **Max firmware size** | **96 KB** | **192 KB** |
| Headroom over today's 58 KB | 38 KB | 134 KB |
| Max config size | 128 KB | 16 KB (12x today's) |
| Migration | none | new firmware imports the old config from sector 6/7 on first boot and re-saves it to the small sectors, as the legacy import does today |
| Side effect | — | config saves stall the CPU ~0.25-0.5 s instead of 1-2 s |

For scale: a pair of 32 × 32 float tables is 8 KB; a pair of 64 × 64 is 32 KB (half that as int16).

## Initial flashing

Fresh MCU:

1. `make` builds the bootloader, the stamped app, and a combined `.hex`.
2. `make flash` writes the combined image over ST-Link — one step, as today.
3. The app boots with default config (CAN ID 1); set the ID and calibrate over serial as today.

Alternative: ST-Link only the bootloader. With no valid app the node sits in update mode at ID 1, and the app is loaded with `can_flash.py`. Fresh boards all default to ID 1, so this works one board on the bus at a time.

Boards already in service: the same single ST-Link flash, using a sector-erase write rather than a mass erase so the stored config survives. No option-byte changes are needed.

## Proposed layout (pending confirmation)

The d/q tables are compile-time constants today (two 41 x 41 float tables, 13.4 KB) and may become updateable parameters later. This layout handles both without the bootloader ever needing to change:

| Sector | Address | Size | Use |
|---|---|---|---|
| 0-1 | `0x08000000` | 32 KB | bootloader |
| 2 / 3 | `0x08008000` / `0x0800C000` | 16 KB each | config A / config B |
| 4 | `0x08010000` | 64 KB | reserved: future table storage |
| 5 | `0x08020000` | 128 KB | main slot (app runs here) |
| 6 | `0x08040000` | 128 KB | staging slot |
| 7 | `0x08060000` | 128 KB | reserved: future table storage |

- Firmware limit 128 KB: about 71 KB with the tables compiled in, leaving 57 KB.
- If the tables become parameters they go in sectors 4 and 7 as a second ping-pong pair (64 KB capacity), separate from the small config so changing a setup value doesn't rewrite the tables. That is an app-only change; the bootloader knows only the main slot, the staging slot, and where to read the node ID.
- The alternative of giving the firmware sectors 4-5 (192 KB) leaves only the 16 KB config sectors for future tables: two 41 x 41 float tables plus today's config is 14.7 KB, which fits with ~1.6 KB spare.
- Existing boards: the new firmware imports the old config from sector 6/7 on first boot and re-saves it to sectors 2/3, before sector 6 is ever used for staging.

## Portability (STM32G4 / CAN-FD)

One bootloader source tree with a thin per-MCU port, producing one binary per board. The host tool and wire protocol are shared.

- `bootloader/common/`: protocol state machine, boot decision, image check, staging copy, software CRC.
- `bootloader/port/<mcu>/`: clock, CAN send/receive, flash erase/program, watchdog, gate-drive-off pin, memory map. Only `stm32f446` is written and tested in this work.

Rules that keep the protocol MCU-neutral:

- The host never sees sectors or pages: it addresses by image offset, and learns slot size, max block size and max frame payload from GET_INFO.
- Data frames are `[seq][payload]` with the payload length taken from the frame, so 8-byte classic and 64-byte FD frames use the same code. Classic frames are always supported; FD is an optional speed-up negotiated via GET_INFO.
- Block and image lengths are multiples of 8 bytes (G4 flash programs 64-bit words).
- The image header carries a board ID, checked by the tool and the bootloader.
- The image header sits at a fixed offset (0x200) that clears the vector table on both families.
