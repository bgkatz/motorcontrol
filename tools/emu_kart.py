#!/usr/bin/env python3
"""Run the kart inverter build in a processor emulator.

  make BOARD=kart_inverter && python3 tools/emu_kart.py

The linked program (build/kart_inverter) runs on an emulated Cortex-M4
(needs `pip install unicorn` and arm-none-eabi-nm) against simple models of
the STM32G473 peripherals it touches.  It checks the logic of the start-up
code and of mcu/stm32g4/platform_g4.c: that the firmware boots to its menu,
that the control interrupt and the background encoder read run, that a
setting is saved to flash and loaded again after a reset, that entering motor
mode enables the outputs, that a hardware trip becomes a latched fault, and
that a CAN frame is answered.

It does NOT check the analog side, any timing, or the real silicon: every
register model here was written from the reference manual by the same hand
as the firmware.  The board itself is the test for those.
"""
import os
import struct
import subprocess
import sys

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import *

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "build", "kart_inverter")
FLASH_BASE, FLASH_SIZE = 0x08000000, 0x60000
APP_BASE = 0x08006000
RAM_BASE, RAM_SIZE = 0x20000000, 0x18000
RETURN = 0x08003000                 # where an injected interrupt handler returns to

RCC, PWR, FLASH, IWDG, USART2 = 0x40021000, 0x40007000, 0x40022000, 0x40003000, 0x40004400
TIM8, SPI1, FDCAN1, CAN_RAM, EXTI = 0x40013400, 0x40013000, 0x40006400, 0x4000A400, 0x40010400
GPIOA, GPIOB, GPIOC, GPIOD = 0x48000000, 0x48000400, 0x48000800, 0x48000C00
ADC1, ADC2, ADC3 = 0x50000000, 0x50000100, 0x50000400
DWT_CYCCNT, NVIC_ISER, AIRCR = 0xE0001004, 0xE000E100, 0xE000ED0C

REGS = [UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6,
        UC_ARM_REG_R7, UC_ARM_REG_R8, UC_ARM_REG_R9, UC_ARM_REG_R10, UC_ARM_REG_R11, UC_ARM_REG_R12, UC_ARM_REG_SP,
        UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_CPSR, UC_ARM_REG_FPSCR] + [UC_ARM_REG_D0 + i for i in range(16)]


def symbols():
    out = subprocess.run(["arm-none-eabi-nm", os.path.join(OUT, "motorcontrol.elf")], stdout=subprocess.PIPE, check=True).stdout.decode()
    return {l.split()[2]: int(l.split()[0], 16) for l in out.splitlines() if len(l.split()) == 3}


class Board:
    def __init__(self, sym, flash=None):
        self.sym = sym
        self.console = ""
        self.cyc = 0
        self.ms_reads = 0
        self.rcc_cr = 0
        self.adc_cr = {ADC1: 0, ADC2: 0, ADC3: 0}
        self.adc_done = True            # polled: a conversion is always ready
        self.i_counts = (2069, 2069)    # zero current
        self.vbus_counts = 1861         # 300 V
        self.tim_sr = 0
        self.tim_dir = 1                # counting down after the update: the update is at the top
        self.bdtr = 0
        self.break_active = False
        self.spi_full = False
        self.angle = 1000
        self.rx_char = None
        self.odr = {GPIOA: 0, GPIOB: 0, GPIOC: 0, GPIOD: 0}
        self.flash_cr = 0x80000000
        self.flash_errors = []
        self.can_rx = []                # frames waiting: (id, bytes)
        self.can_tx = []
        self.reset_requested = False
        self.irq_enabled = 0

        uc = self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.mem_map(FLASH_BASE, FLASH_SIZE)
        uc.mem_map(RAM_BASE, RAM_SIZE)
        uc.mem_map(0x40000000, 0x30000)
        uc.mem_map(0x48000000, 0x2000)
        uc.mem_map(0x50000000, 0x2000)
        uc.mem_map(0x1FFF7000, 0x1000)
        uc.mem_map(0xE0000000, 0x100000)
        if flash is None:
            flash = bytearray(b"\xFF" * FLASH_SIZE)
            stub = open(os.path.join(OUT, "boot_stub.bin"), "rb").read()
            app = open(os.path.join(OUT, "motorcontrol.bin"), "rb").read()
            flash[0:len(stub)] = stub
            flash[APP_BASE - FLASH_BASE:APP_BASE - FLASH_BASE + len(app)] = app
            flash[RETURN - FLASH_BASE:RETURN - FLASH_BASE + 2] = b"\xFE\xE7"     # b .
        uc.mem_write(FLASH_BASE, bytes(flash))
        uc.mem_write(FLASH + 0x20, struct.pack("<I", 0xFFEFF8AA))               # option bytes as delivered: two banks
        uc.mem_write(0x1FFF7590, struct.pack("<3I", 0x11112222, 0x33334444, 0x55556666))
        uc.reg_write(UC_ARM_REG_C1_C0_2, 0xF << 20)                             # FPU usable
        uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
        for base, size in ((0x40000000, 0x30000), (0x48000000, 0x2000), (0x50000000, 0x2000), (0xE0000000, 0x100000)):
            uc.hook_add(UC_HOOK_MEM_READ, self.on_read, begin=base, end=base + size - 1)
            uc.hook_add(UC_HOOK_MEM_WRITE, self.on_write, begin=base, end=base + size - 1)
        uc.hook_add(UC_HOOK_MEM_READ, self.on_ms_read, begin=sym["g4_ms"], end=sym["g4_ms"] + 3)
        uc.hook_add(UC_HOOK_MEM_WRITE, self.on_flash_write, begin=FLASH_BASE, end=FLASH_BASE + FLASH_SIZE - 1)
        sp, pc = struct.unpack("<2I", uc.mem_read(FLASH_BASE, 8))               # what the processor does at reset
        uc.reg_write(UC_ARM_REG_SP, sp)
        self.pc = pc

    # ---- memory ----
    def u32(self, addr):
        return struct.unpack("<I", self.uc.mem_read(addr, 4))[0]

    def put(self, addr, value):
        self.uc.mem_write(addr, struct.pack("<I", value & 0xFFFFFFFF))

    def flash(self):
        return bytearray(self.uc.mem_read(FLASH_BASE, FLASH_SIZE))

    def on_ms_read(self, uc, access, addr, size, value, user):
        self.ms_reads += 1
        if self.ms_reads % 8 == 0:              # time passes as the firmware looks at the clock
            self.put(self.sym["g4_ms"], self.u32(self.sym["g4_ms"]) + 1)

    def on_read(self, uc, access, addr, size, value, user):
        a = addr & ~3
        if a == RCC:
            self.put(a, self.rcc_cr | (0x00020000 if self.rcc_cr & 0x00010000 else 0) | (0x02000000 if self.rcc_cr & 0x01000000 else 0))
        elif a == RCC + 0x08:
            v = self.u32(a)
            self.put(a, (v & ~0xC) | ((v & 3) << 2))
        elif a in (ADC1 + 8, ADC2 + 8, ADC3 + 8):
            self.put(a, self.adc_cr[a - 8] & 0x7FFFFFFF)                        # calibration is instant
        elif a in (ADC1, ADC2, ADC3):
            self.put(a, (1 if self.adc_cr[a] & 1 else 0) | (0x60 if self.adc_done else 0))
        elif a in (ADC1 + 0x80, ADC2 + 0x80):
            self.put(a, self.i_counts[0 if a < ADC2 else 1])
        elif a == ADC2 + 0x84:
            self.put(a, self.vbus_counts)
        elif a == TIM8 + 0x10:
            if self.break_active:
                self.tim_sr |= 0x80                                             # break flag, set again for as long as the input is active
            self.put(a, self.tim_sr | 1)
        elif a == TIM8:
            self.put(a, (self.u32(a) & ~0x10) | (0x10 if self.tim_dir else 0))
        elif a == TIM8 + 0x44:
            if self.break_active:
                self.bdtr &= ~0x8000
            self.put(a, self.bdtr)
        elif a == SPI1 + 0x08:
            self.put(a, 2 | (1 if self.spi_full else 0))
        elif a == SPI1 + 0x0C:
            self.spi_full = False
            self.angle = (self.angle + 3) & 0xFFFF
            self.put(a, self.angle)
        elif a == USART2 + 0x1C:
            self.put(a, 0xC0 | (0x20 if self.rx_char is not None else 0))
        elif a == USART2 + 0x24:
            self.put(a, self.rx_char or 0)
            self.rx_char = None
        elif a in (0x40010204, 0x4001020C, 0x40010218):
            self.put(a, self.u32(a) | (1 << 30))                                # COMP2, 4, 7: raw output high = inside the negative level
        elif a == GPIOB + 0x10:
            self.put(a, 1 << 10)                                                # RDY
        elif a == GPIOD + 0x10:
            self.put(a, 0 if self.break_active else 1 << 2)                     # nFLT
        elif a == GPIOC + 0x10:
            self.put(a, 1 << 9)                                                 # nOCD
        elif a == FLASH + 0x10:
            self.put(a, 0)
        elif a == FLASH + 0x14:
            self.put(a, self.flash_cr)
        elif a == FDCAN1 + 0x90:
            self.put(a, 1 if self.can_rx else 0)                                # one frame, at index 0
        elif a == FDCAN1 + 0xC4:
            self.put(a, 0)
        elif a == DWT_CYCCNT:
            self.cyc += 40
            self.put(a, self.cyc)

    def on_write(self, uc, access, addr, size, value, user):
        a = addr & ~3
        if a == RCC:
            self.rcc_cr = value
        elif a in (ADC1 + 8, ADC2 + 8, ADC3 + 8):
            self.adc_cr[a - 8] = value
        elif a in (ADC1, ADC2, ADC3):
            if (value & 0x40) and self.irq_enabled:
                self.adc_done = False
        elif a == TIM8 + 0x10:
            self.tim_sr &= value
        elif a == TIM8 + 0x44:
            self.bdtr = value
            if self.break_active:
                self.bdtr &= ~0x8000
                self.tim_sr |= 0x80
        elif a == SPI1 + 0x0C:
            if self.odr[GPIOA] & (1 << 4):
                self.flash_errors.append("encoder word clocked with chip select high")
            self.spi_full = True
        elif a == USART2 + 0x28:
            self.console += chr(value & 0xFF)
        elif a in (GPIOA + 0x18, GPIOB + 0x18, GPIOC + 0x18, GPIOD + 0x18):
            port = a - 0x18
            self.odr[port] = (self.odr[port] | (value & 0xFFFF)) & ~(value >> 16)
        elif a == FLASH + 0x14:
            self.flash_cr = value & ~0x10000
            if (value & 0x10002) == 0x10002:                                    # page erase, start
                if value & 0x80000000:
                    self.flash_errors.append("erase with the flash locked")
                page = (value >> 3) & 0xFF
                if not 0x4000 <= page * 0x800 < 0x6000:
                    self.flash_errors.append("erase of page %d, outside the config slots" % page)
                uc.mem_write(FLASH_BASE + page * 0x800, b"\xFF" * 0x800)
        elif a == FLASH + 0x08:
            if value == 0xCDEF89AB:
                self.flash_cr &= ~0x80000000
        elif a == FDCAN1 + 0x94:
            self.can_rx.pop(0)
            self.load_rx()
        elif a == FDCAN1 + 0xCC:
            e = CAN_RAM + 4 * 158
            self.can_tx.append(((self.u32(e) >> 18) & 0x7FF, bytes(uc.mem_read(e + 8, (self.u32(e + 4) >> 16) & 15))))
        elif a == NVIC_ISER:
            self.irq_enabled |= value
        elif a == AIRCR and (value & 4):
            self.reset_requested = True
            uc.emu_stop()

    def on_flash_write(self, uc, access, addr, size, value, user):
        if not (self.flash_cr & 1) or (self.flash_cr & 0x80000000):
            self.flash_errors.append("write to flash at %08X without programming enabled" % addr)
        elif self.u32(addr & ~3) != 0xFFFFFFFF:
            self.flash_errors.append("write to flash at %08X, which is not erased" % addr)
        elif not 0x08004000 <= addr < 0x08006000:
            self.flash_errors.append("write to flash at %08X, outside the config slots" % addr)

    def load_rx(self):
        if self.can_rx:
            ident, data = self.can_rx[0]
            e = CAN_RAM + 4 * 44
            self.put(e, ident << 18)
            self.put(e + 4, len(data) << 16)
            self.uc.mem_write(e + 8, data + bytes(8 - len(data)))

    # ---- running ----
    def run(self, count):
        try:
            self.uc.emu_start(self.pc | 1, 0xFFFFFFFF, count=count)
        except Exception as exc:
            raise RuntimeError("%s at pc %08X\nconsole so far:\n%s" % (exc, self.uc.reg_read(UC_ARM_REG_PC), self.console))
        self.pc = self.uc.reg_read(UC_ARM_REG_PC)

    def interrupt(self, name):
        saved = [self.uc.reg_read(r) for r in REGS]
        self.uc.reg_write(UC_ARM_REG_SP, (saved[13] - 64) & ~7)
        self.uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
        try:
            self.uc.emu_start(self.sym[name] | 1, RETURN, count=2000000)
        except Exception as exc:
            raise RuntimeError("%s in %s at pc %08X" % (exc, name, self.uc.reg_read(UC_ARM_REG_PC)))
        if self.uc.reg_read(UC_ARM_REG_PC) != RETURN:
            raise RuntimeError("%s did not return" % name)
        for r, v in zip(REGS, saved):
            self.uc.reg_write(r, v)

    def cycles(self, n, main=400):
        """n control periods: encoder start, control interrupt, a slice of the main loop."""
        for _ in range(n):
            if self.irq_enabled:
                self.tim_dir = 0
                self.tim_sr |= 0x10
                self.interrupt("TIM8_CC_IRQHandler")
                self.adc_done = True
                self.interrupt("ADC1_2_IRQHandler")
            self.run(main)

    def type(self, text):
        for ch in text:
            self.rx_char = ord(ch)
            self.interrupt("USART2_IRQHandler")
            self.cycles(20)

    def until(self, text, limit=4000, what=None):
        for _ in range(limit):
            if text in self.console:
                return True
            self.cycles(10)
        return False

    def stat(self, name, index=0):
        return self.u32(self.sym[name] + 4 * index)


def check(ok, what):
    print("  %s  %s" % ("ok  " if ok else "FAIL", what))
    return bool(ok)


def main():
    sym = symbols()
    ok = True

    b = Board(sym)
    for _ in range(400):
        b.run(20000)
        if b.irq_enabled and "Calibrate" in b.console:
            break
    ok &= check("Firmware Version Number" in b.console and "Calibrate" in b.console, "boots to the menu")
    ok &= check("Gate drivers: RDY 1  nFLT 1  nOCD 1   current comparators past their level: none" in b.console, "reports the gate driver lines at start-up")
    ok &= check(b.irq_enabled, "enables its interrupts")
    ok &= check(not (b.odr[GPIOC] & (1 << 5)) and not (b.bdtr & 0x8000), "gate drivers in reset and outputs off in the menu")
    ok &= check(not (b.odr[GPIOC] & (1 << 4)), "CAN transceiver out of standby")
    if "-v" in sys.argv:
        print(b.console)

    b.cycles(500)
    ok &= check(b.stat("enc_stats", 0) == 0 and b.stat("enc_stats", 1) == 0,
                "500 control cycles: every encoder read was started ahead of time and finished")
    ok &= check(b.odr[GPIOA] & (1 << 4), "encoder chip select back high after a read")
    arr = b.u32(TIM8 + 0x2C)
    ok &= check(arr == 8000 and b.u32(TIM8 + 0x30) == 1 and b.u32(TIM8 + 0x40) == 8000 - 640,
                "timer: 10 kHz, one update per period, encoder started 4 us before it (reload %d)" % arr)

    # a setting saved from the setup screen, then a reset
    b.type("s")
    ok &= check(b.until("Current Bandwidth"), "setup screen")
    b.type("b1500\r")
    b.cycles(3000)
    block = [struct.unpack_from("<I", b.flash(), 0x4000 + 0x1000 * s)[0] for s in (0, 1)]
    ok &= check(any(w != 0xFFFFFFFF for w in block), "the save wrote a config slot")
    ok &= check(not b.flash_errors, "flash was only erased and written as the part allows, inside the config slots" +
                ("".join("\n        " + e for e in b.flash_errors[:5])))
    b.type("\x1b")
    b2 = Board(sym, b.flash())
    for _ in range(400):
        b2.run(20000)
        if b2.irq_enabled and "Calibrate" in b2.console:
            break
    b2.type("s")
    b2.until("Current Bandwidth")
    b2.cycles(2000)
    line = [l for l in b2.console.splitlines() if "Current Bandwidth" in l]
    ok &= check(line and "1500" in line[-1], "after a reset the saved value is loaded: %s" % (line[-1].strip() if line else "no line"))
    b2.type("\x1b")
    b = b2

    # motor mode: drivers out of reset, then the outputs
    b.console = ""
    b.type("m")
    b.cycles(50)
    ok &= check((b.odr[GPIOC] & (1 << 5)) and (b.bdtr & 0x8000), "motor mode: gate drivers enabled and timer outputs on")
    duty = [b.u32(TIM8 + 0x34 + 4 * i) / arr for i in range(3)]
    ok &= check(all(0.4 < d < 0.6 for d in duty), "zero command: duty cycles at mid-scale (%.3f %.3f %.3f)" % tuple(duty))

    # the drivers' fault line breaks the timer
    b.break_active = True
    b.cycles(300)
    ok &= check("FAULT" in b.console and "Power stage protection tripped (code 1)" in b.console
                and "Power stage trip 1: gate driver fault line" in b.console, "a hardware trip becomes a latched fault and is named")
    if "-v" in sys.argv:
        print(b.console)
    ok &= check(not (b.odr[GPIOC] & (1 << 5)), "gate drivers back in reset after the trip")
    b.break_active = False
    b.type("\x1b")
    b.cycles(100)
    b.type("m")
    b.cycles(50)
    ok &= check(b.bdtr & 0x8000, "cleared with esc, and motor mode can be entered again")
    b.type("\x1b")
    b.cycles(50)
    ok &= check(not (b.bdtr & 0x8000) and not (b.odr[GPIOC] & (1 << 5)), "esc: outputs off")

    # CAN: firmware update protocol, GET_INFO board
    b.can_rx.append(((0xD << 7) | 1, bytes([0x01, 0x01])))
    b.load_rx()
    b.cycles(20)
    reply = [d for i, d in b.can_tx if i == ((0xE << 7) | 1)]
    ok &= check(reply and len(reply[0]) == 8 and struct.unpack_from("<I", reply[0], 3)[0] == 0x47343701,
                "CAN GET_INFO answered with the board ID")
    ok &= check(b.u32(CAN_RAM) == (2 << 30) | (1 << 27) | (1 << 16) | 0x7F, "CAN filter: node ID 1, any opcode")

    print("kart inverter build in the emulator: %s" % ("all checks passed" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
