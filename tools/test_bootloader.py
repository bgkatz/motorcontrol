#!/usr/bin/env python3
"""Fault-injection tests for the CAN bootloader, run on the PC.

The bootloader's shared code (bootloader/common) is compiled into a shared
library against a simulated flash (bootloader/sim/sim_port.c) and driven by
the real host tool (can_flash.py) over a simulated bus that can drop and
duplicate frames and cut the power in the middle of flash operations.

What this does NOT cover: the STM32 register-level code (bootloader/port)
and the application's side of the protocol, which is emulated here in
Python.  Those need the bench.

Run:  make test      (or: make -C bootloader sim && python3 tools/test_bootloader.py)
"""
import ctypes
import os
import random
import struct
import sys
import zlib

import can_flash
import fw_image

HERE = os.path.dirname(os.path.abspath(__file__))
lib = ctypes.CDLL(os.path.join(HERE, "..", "bootloader", "build", "libbootsim.so"))
lib.sim_flash_ptr.restype = ctypes.POINTER(ctypes.c_uint8)
lib.sim_get_req.restype = ctypes.c_uint32
lib.sim_now.restype = ctypes.c_uint32

# Memory map: mirrors bootloader/port/stm32f446/port_map.h
FLASH_BASE, FLASH_SIZE = 0x08000000, 0x80000
CONFIG_A, CONFIG_B = 0x08008000, 0x0800C000
OLD_CONFIG_A, OLD_CONFIG_B = 0x08040000, 0x08060000
MAIN, STAGING, SLOT = 0x08020000, 0x08040000, 0x20000
BOARD_ID = 0x46343401
REQ_STAY = 0x57A7B007
RUNNING, RESET, APP, POWER_CUT = range(4)

FLASH = (ctypes.c_uint8 * FLASH_SIZE).from_address(ctypes.addressof(lib.sim_flash_ptr().contents))


def rd(addr, n):
    return bytes(FLASH[addr - FLASH_BASE:addr - FLASH_BASE + n])


def wr(addr, data):
    FLASH[addr - FLASH_BASE:addr - FLASH_BASE + len(data)] = data


def make_image(seed, size=60000, board_id=BOARD_ID, stamped=True, pc=MAIN + 0x401):
    rng = random.Random(seed)
    data = bytearray(rng.getrandbits(8) for _ in range(size))
    struct.pack_into("<II", data, 0, 0x20020000, pc)
    struct.pack_into("<5I", data, 0x200, fw_image.HDR_MAGIC, 0xFFFFFFFF, 0xFFFFFFFF, board_id, seed)
    return fw_image.stamp(bytes(data)) if stamped else bytes(data)


def crc_stm32(words):
    """The STM32 CRC unit, as used by the application's preference_writer."""
    crc = 0xFFFFFFFF
    for w in words:
        crc ^= w
        for _ in range(32):
            crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def config_block(can_id, sequence):
    payload = [0] * 320
    payload[1] = can_id
    return struct.pack("<324I", 0x434F4E46, 1, sequence, crc_stm32([sequence] + payload), *payload)


class Node:
    """One board: the simulated bootloader plus a Python stand-in for the application."""

    def __init__(self):
        lib.sim_flash_clear()
        self.out = []               # frames the node has sent: (id, bytes)
        self.state = "off"
        self.app_mode = 0           # FSM state the emulated application reports (0 = menu)
        self.dead_image = None      # this firmware boots but never answers on CAN
        self.app_starts = []        # CRC of the image each time the application was started
        self.power_cuts = 0
        self.allowed_images = []    # the only things the bootloader may ever start

    @property
    def node_id(self):
        return lib.sim_node_id()

    def power_on(self):
        lib.sim_scramble_ram()
        self._boot()

    def _boot(self):
        while True:
            r = lib.sim_boot()
            if r == RUNNING:
                self.state = "boot"
            elif r == RESET:
                continue
            elif r == APP:
                self._app_started()
            else:
                self._power_cut()
            return

    def _power_cut(self):
        self.power_cuts += 1
        self.power_on()             # power comes straight back

    def _app_started(self):
        # The bootloader must never start anything but a complete, known image
        size = struct.unpack_from("<I", rd(MAIN + 0x204, 4))[0]
        image = rd(MAIN, size) if size <= SLOT else rd(MAIN, 60000)
        assert any(image == a or rd(MAIN, len(a)) == a for a in self.allowed_images), "bootloader started a corrupt image"
        self.state = "app"
        self.app_starts.append(zlib.crc32(rd(MAIN, 60000)))

    def advance(self, ms):
        while ms > 0 and self.state == "boot":
            step = min(ms, 5)
            ms -= step
            self._handle(lib.sim_poll(step))
        self._drain()

    def _handle(self, r):
        self._drain()
        if r == RESET:
            self._boot()
        elif r == APP:
            self._app_started()
        elif r == POWER_CUT:
            self._power_cut()

    def _drain(self):
        buf = (ctypes.c_uint8 * 8)()
        while True:
            n = lib.sim_can_tx(buf)
            if n < 0:
                break
            self.out.append(((0xE << 7) | self.node_id, bytes(buf[:n])))

    def frame_in(self, can_id, data):
        node_id = self.node_id
        if (can_id & 0x7F) != node_id:
            return                  # hardware filter
        op = can_id >> 7
        if self.state == "boot":
            if op == 0xD:
                lib.sim_can_rx(bytes(data), len(data))
                self._handle(lib.sim_poll(0))
        elif self.state == "app" and not (self.dead_image and rd(MAIN, len(self.dead_image)) == self.dead_image):
            self._app_frame(op, data)

    def _app_frame(self, op, data):
        """What control/can_protocol.c does with these frames."""
        reply_id = (0xE << 7) | self.node_id
        if op == 0x5 and len(data) >= 1 and data[0] == 23:
            self.out.append(((0xF << 7) | self.node_id, struct.pack("<ff", float(self.app_mode), float("nan"))))
        elif op == 0x6 and data == bytes([2]):
            self.app_mode = 0
        elif op == 0xD and data[0] == can_flash.CMD_GET_INFO and len(data) == 2:
            magic, size, crc, board, version = struct.unpack("<5I", rd(MAIN + 0x200, 20))
            stamped = not (size == 0xFFFFFFFF and crc == 0xFFFFFFFF)
            value, extra = {
                0: (1 | (8 << 8) | (448 << 16), 0), 1: (board, 1 | (2 if stamped else 0)), 2: (SLOT, 0),
                3: (version, 0), 4: (crc, 0), 5: (size, 0), 6: (1, 0), 7: (2, 0), 8: (3, 0), 9: (0x10000, 0),
            }[data[1]]
            self.out.append((reply_id, bytes([data[0], 0, data[1]]) + struct.pack("<IB", value, extra)))
        elif op == 0xD and data[0] == can_flash.CMD_ENTER and self.app_mode == 0 and data[1:] == struct.pack("<I", can_flash.KEY):
            self.out.append((reply_id, bytes([data[0], 0])))
            lib.sim_set_req(REQ_STAY)
            self._boot()
        elif op == 0xD and not (data[0] & 0x80):
            self.out.append((reply_id, bytes([data[0], can_flash.ST_WRONG_STATE])))


class HostGone(Exception):
    pass


class Bus:
    """Simulated CAN bus between the host tool and one node, with fault injection."""

    def __init__(self, node, seed=0, drop=0.0, dup=0.0):
        self.node = node
        self.rng = random.Random(seed)
        self.drop = drop
        self.dup = dup
        self.power_cycle_at = None      # virtual ms at which someone pulls the plug
        self.host_dies_on_cut = False   # the PC goes away at the same moment as the node's power
        self.t = 0

    def send(self, can_id, data):
        if self.host_dies_on_cut and self.node.power_cuts:
            raise HostGone()
        if self.rng.random() < self.drop:
            return
        self.node.frame_in(can_id, data)
        if self.rng.random() < self.dup:
            self.node.frame_in(can_id, data)

    def recv(self, timeout):
        while True:
            if self.host_dies_on_cut and self.node.power_cuts:
                raise HostGone()
            while self.node.out:
                frame = self.node.out.pop(0)
                if self.rng.random() >= self.drop:
                    return frame
            if timeout <= 0:
                return None
            step = min(timeout, 0.005)
            timeout -= step
            self.sleep(step)

    def sleep(self, seconds):
        ms = max(1, int(round(seconds * 1000)))
        self.t += ms
        self.node.advance(ms)
        if self.power_cycle_at is not None and self.t >= self.power_cycle_at:
            self.power_cycle_at = None
            self.node.power_on()


def quiet(*_):
    pass


def snapshot_protected():
    """Everything the bootloader must never modify: itself, config, and the reserved sectors."""
    return rd(FLASH_BASE, MAIN - FLASH_BASE) + rd(STAGING + SLOT, FLASH_BASE + FLASH_SIZE - STAGING - SLOT)


def setup(old=None, can_id=3):
    """A board with a bootloader-era config and (optionally) firmware installed, powered on."""
    node = Node()
    wr(FLASH_BASE, bytes(random.Random(99).getrandbits(8) for _ in range(0x8000)))    # "bootloader"
    wr(0x08010000, b"reserved sector 4")
    wr(0x08060000 + 0x100, b"reserved sector 7")
    wr(STAGING + 0x3000, b"left over from an earlier update")
    if can_id is not None:
        wr(CONFIG_A, config_block(can_id, 4))
        wr(CONFIG_B, config_block(99, 3))       # older block: must lose
    if old is not None:
        wr(MAIN, old)
        node.allowed_images.append(old)
    node.protected = snapshot_protected()
    node.power_on()
    return node


def check(node):
    assert lib.sim_violations() == node_violations_base, "flash misuse: %d" % (lib.sim_violations() - node_violations_base)
    assert snapshot_protected() == node.protected, "bootloader/config/reserved flash was modified"


node_violations_base = 0
OLD, NEW = make_image(1), make_image(2, size=70001)

# ---------------------------------------------------------------- tests


def test_clean_update():
    node = setup(OLD)
    node.advance(200)
    assert node.state == "app", "valid firmware must start after the listen window"
    node.allowed_images.append(NEW)
    assert can_flash.Flasher(Bus(node), 3, quiet).flash(NEW) is True
    assert node.state == "app" and rd(MAIN, len(NEW)) == NEW
    assert rd(STAGING + 0x200, 8) == bytes(8), "staging must be invalidated after install"
    check(node)
    # Same image again: nothing to do
    assert can_flash.Flasher(Bus(node), 3, quiet).flash(NEW) is False
    check(node)


def test_listen_window_and_idle():
    node = setup(OLD)
    assert node.state == "boot" and lib.sim_mode() == can_flash.MODE_WINDOW
    node.advance(90)
    assert node.state == "boot"
    node.advance(20)
    assert node.state == "app"
    # ENTER inside the window holds it in update mode; 30 s of silence releases it
    node.power_on()
    bus = Bus(node)
    f = can_flash.Flasher(bus, 3, quiet)
    assert f.command(bytes([can_flash.CMD_ERASE]) + struct.pack("<I", 100))[1] == can_flash.ST_WRONG_STATE
    f.enter_bootloader()
    assert lib.sim_mode() == can_flash.MODE_UPDATE
    node.advance(29000)
    assert node.state == "boot"
    node.advance(2000)
    assert node.state == "app"
    check(node)


def test_fresh_board():
    node = setup(None, can_id=None)
    assert node.node_id == 1 and lib.sim_mode() == can_flash.MODE_UPDATE
    node.advance(60000)
    assert node.state == "boot", "nothing to run: must stay in the bootloader"
    node.allowed_images.append(NEW)
    assert can_flash.Flasher(Bus(node), 1, quiet).flash(NEW) is True
    assert node.state == "app"
    check(node)


def test_node_id_sources():
    # Config still where pre-bootloader firmware kept it (staging slot / sector 7)
    node = Node()
    wr(OLD_CONFIG_A, config_block(9, 1))
    wr(OLD_CONFIG_B, config_block(10, 2))
    node.power_on()
    assert node.node_id == 10
    # New location wins over old
    wr(CONFIG_B, config_block(5, 1))
    node.power_on()
    assert node.node_id == 5
    # Corrupt block is ignored
    node = Node()
    block = bytearray(config_block(7, 5)); block[40] ^= 1
    wr(CONFIG_A, bytes(block)); wr(CONFIG_B, config_block(6, 2))
    node.power_on()
    assert node.node_id == 6
    # Legacy raw registers (pre-CRC firmware)
    node = Node()
    wr(OLD_CONFIG_A, struct.pack("<3I", 0, 12, 0))
    node.power_on()
    assert node.node_id == 12
    # Firmware sitting in the staging slot is not a config
    node = Node()
    wr(STAGING, NEW)
    node.power_on()
    assert node.node_id == 1
    wr(STAGING + 0x200, bytes(8))       # ...also once invalidated
    node.power_on()
    assert node.node_id == 1
    # Out-of-range ID falls back to the default
    node = Node()
    wr(CONFIG_A, config_block(500, 1))
    node.power_on()
    assert node.node_id == 1


def test_crc_reference():
    # CRC-32/MPEG-2 check value: the STM32 unit fed big-endian words of "12345678"
    lib.boot_crc_stm32.restype = ctypes.c_uint32
    lib.boot_crc_stm32.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
    lib.boot_crc32.restype = ctypes.c_uint32
    lib.boot_crc32.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
    # Independent bytewise CRC-32/MPEG-2 against the word-wise C implementation
    def mpeg2(data):
        crc = 0xFFFFFFFF
        for b in data:
            crc ^= b << 24
            for _ in range(8):
                crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
        return crc
    assert mpeg2(b"123456789") == 0x0376E6E7, "reference implementation is wrong"
    c = lib.boot_crc_stm32(lib.boot_crc_stm32(0xFFFFFFFF, 0x31323334), 0x35363738)
    assert c == mpeg2(b"12345678") == crc_stm32([0x31323334, 0x35363738])
    data = bytes(range(256)) * 3 + b"xyz"
    assert lib.boot_crc32(0, data, len(data)) == zlib.crc32(data)
    assert lib.boot_crc32(lib.boot_crc32(0, data[:100], 100), data[100:], len(data) - 100) == zlib.crc32(data)


def test_lossy_bus():
    for seed in range(12):
        node = setup(OLD)
        node.advance(200)
        node.allowed_images.append(NEW)
        bus = Bus(node, seed=seed, drop=0.03, dup=0.03)
        assert can_flash.Flasher(bus, 3, quiet).flash(NEW) is True, "seed %d" % seed
        assert node.state == "app" and rd(MAIN, len(NEW)) == NEW
        check(node)


def test_power_cuts():
    # Count the flash operations in a clean update, then cut the power at points spread through it
    node = setup(OLD)
    node.advance(200)
    node.allowed_images.append(NEW)
    ops0 = lib.sim_flash_ops()
    can_flash.Flasher(Bus(node), 3, quiet).flash(NEW)
    total = lib.sim_flash_ops() - ops0
    download_ops = 1 + len(NEW) // 4            # staging erase + one op per word
    rng = random.Random(5)
    points = sorted(set([0, 1, 2, download_ops - 1, download_ops, download_ops + 1, download_ops + 2, total - 3, total - 2, total - 1]
                        + [rng.randrange(total) for _ in range(60)]))
    for cut in points:
        node = setup(OLD)
        node.advance(200)
        node.allowed_images.append(NEW)
        bus = Bus(node)
        bus.host_dies_on_cut = cut < download_ops
        lib.sim_cut_after(cut)
        try:
            can_flash.Flasher(bus, 3, quiet).flash(NEW)
        except (can_flash.FlashError, HostGone):
            pass
        lib.sim_cut_after(-1)
        assert node.power_cuts == 1, "cut %d never happened" % cut
        node.advance(5000)
        if cut == download_ops - 1:
            # The last word of this image is 0xFF padding, so losing it still leaves a complete image
            # in staging - which the bootloader rightly installs.  Either outcome is correct here
            assert node.state == "app" and (rd(MAIN, len(OLD)) == OLD or rd(MAIN, len(NEW)) == NEW)
        elif cut < download_ops:
            # Power failed while downloading and nobody retried: the old firmware must be running, untouched
            assert node.state == "app" and rd(MAIN, len(OLD)) == OLD, "cut %d: old firmware did not survive" % cut
        else:
            # Power failed while installing: the bootloader must finish the job by itself
            assert node.state == "app" and rd(MAIN, len(NEW)) == NEW, "cut %d: install not completed" % cut
        # Whatever happened, running the tool again ends with the new firmware
        can_flash.Flasher(Bus(node), 3, quiet).flash(NEW)
        assert node.state == "app" and rd(MAIN, len(NEW)) == NEW, "cut %d: retry failed" % cut
        check(node)
    # Same again with the host carrying on through the outage: the tool must recover by itself
    for cut in points[::4]:
        node = setup(OLD)
        node.advance(200)
        node.allowed_images.append(NEW)
        lib.sim_cut_after(cut)
        assert can_flash.Flasher(Bus(node), 3, quiet).flash(NEW) is True, "cut %d: tool did not recover" % cut
        lib.sim_cut_after(-1)
        assert node.power_cuts == 1 and node.state == "app" and rd(MAIN, len(NEW)) == NEW
        check(node)


def test_corrupt_main():
    bad = bytearray(OLD); bad[30000] ^= 0x10
    node = setup(None)
    wr(MAIN, bytes(bad))
    node.power_on()
    node.advance(60000)
    assert node.state == "boot" and lib.sim_mode() == can_flash.MODE_UPDATE, "corrupt firmware must not be started"
    node.allowed_images.append(NEW)
    assert can_flash.Flasher(Bus(node), 3, quiet).flash(NEW) is True
    check(node)


def test_dead_app_recovery():
    # Firmware passes its CRC but never answers on CAN: recover through the power-up listen window
    node = setup(OLD)
    node.advance(200)
    node.dead_image = OLD
    node.allowed_images.append(NEW)
    bus = Bus(node)
    bus.power_cycle_at = 4000
    assert can_flash.Flasher(bus, 3, quiet).flash(NEW) is True
    assert rd(MAIN, len(NEW)) == NEW
    check(node)


def test_not_in_menu_mode():
    node = setup(OLD)
    node.advance(200)
    node.app_mode = 2
    node.allowed_images.append(NEW)
    try:
        can_flash.Flasher(Bus(node), 3, quiet).flash(NEW)
        assert False, "must refuse while the motor is enabled"
    except can_flash.FlashError as e:
        assert "menu mode" in str(e)
    assert node.state == "app" and rd(MAIN, len(OLD)) == OLD
    nodes = can_flash.scan(Bus(node))
    assert nodes == {3: {"mode": 2, "boot": can_flash.MODE_APP}}, nodes
    assert can_flash.Flasher(Bus(node), 3, quiet).flash(NEW, force_menu=True) is True
    check(node)


def raw(node):
    f = can_flash.Flasher(Bus(node), 3, quiet)
    f.enter_bootloader()
    return f


def send_image(f, image, erase_len=None):
    assert f.command(bytes([can_flash.CMD_ERASE]) + struct.pack("<I", erase_len or len(image)), timeout=10)[1] == 0
    f.payload = 7
    padded = image + b"\xFF" * (-len(image) % 8)
    for off in range(0, len(padded), 448):
        assert f._send_block(off, padded[off:off + 448])
    return f.command(bytes([can_flash.CMD_FINALIZE]))[1]


def test_bad_images_rejected():
    for image, expect in ((make_image(3, board_id=0x1234), 10),         # wrong board
                          (make_image(4, stamped=False), 11),           # no CRC
                          (make_image(5, pc=0x08000401), 11),           # linked for the wrong address
                          (NEW[:-8], can_flash.ST_CRC)):                # truncated
        node = setup(OLD)
        node.advance(200)
        f = raw(node)
        assert send_image(f, image) == expect, "expected status %d" % expect
        assert f.get_info(can_flash.INFO_BOARD)[1] & can_flash.FLAG_STAGED == 0
        assert f.command(bytes([can_flash.CMD_BOOT]) + struct.pack("<I", can_flash.KEY))[1] == 0
        node.advance(5000)
        assert node.state == "app" and rd(MAIN, len(OLD)) == OLD, "old firmware must still be installed"
        check(node)
    # A corrupted download fails the image CRC
    node = setup(OLD)
    node.advance(200)
    f = raw(node)
    bad = bytearray(NEW); bad[5000] ^= 1
    assert send_image(f, bytes(bad)) == can_flash.ST_CRC
    check(node)


def test_out_of_range_requests():
    node = setup(OLD)
    node.advance(200)
    f = raw(node)
    cmd = lambda c, fmt, *a: f.command(bytes([c]) + struct.pack(fmt, *a), timeout=10)[1]
    assert cmd(can_flash.CMD_BLOCK_BEGIN, "<IH", 0, 448) == can_flash.ST_WRONG_STATE     # no erase yet
    assert cmd(can_flash.CMD_ERASE, "<I", SLOT + 8) == 2
    assert cmd(can_flash.CMD_ERASE, "<I", 0) == 2
    assert cmd(can_flash.CMD_ERASE, "<I", 0xFFFFFFFF) == 2
    assert cmd(can_flash.CMD_ERASE, "<I", 4096) == 0
    for offset, n in ((4096, 8), (4000, 448), (0, 456), (0, 0), (0, 12), (4, 8), (0xFFFFFFF8, 16), (SLOT, 8), (0x20000000, 8)):
        assert cmd(can_flash.CMD_BLOCK_BEGIN, "<IH", offset, n) == 2, (offset, n)
    assert cmd(can_flash.CMD_ENTER, "<I", 1) == 4
    assert cmd(can_flash.CMD_BOOT, "<I", 1) == 4
    assert f.command(bytes([0x33]))[1] == 1
    assert f.command(bytes([can_flash.CMD_FINALIZE, 0]))[1] == 1
    # Data with no block open, and a block end with no block, change nothing
    f._send(bytes([0x80, 1, 2, 3]))
    assert cmd(can_flash.CMD_BLOCK_END, "<I", 0) == can_flash.ST_BLOCK
    # Overlong block: more data than announced
    assert cmd(can_flash.CMD_BLOCK_BEGIN, "<IH", 0, 8) == 0
    f._send(bytes([0x80]) + bytes(7)); f._send(bytes([0x81]) + bytes(7))
    assert cmd(can_flash.CMD_BLOCK_END, "<I", zlib.crc32(bytes(8))) == can_flash.ST_BLOCK
    # Writing different data over a programmed block needs an erase first
    f.payload = 7
    assert f._send_block(0, b"A" * 8)
    try:
        f._send_block(0, b"B" * 8)
        assert False
    except can_flash._Restart:
        pass
    assert rd(STAGING, 8) == b"A" * 8
    check(node)


def test_flash_guard():
    # The low-level flash wrappers refuse anything outside the two image slots, whatever calls them
    lib.boot_flash_erase.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
    lib.boot_flash_program.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
    node = setup(OLD)
    before = rd(FLASH_BASE, FLASH_SIZE)
    for addr, n in ((FLASH_BASE, 8), (CONFIG_A, 8), (CONFIG_B, 0x4000), (0x08010000, 8), (MAIN - 8, 16), (MAIN + SLOT - 8, 16),
                    (STAGING + SLOT - 8, 16), (STAGING + SLOT, 8), (0x08060000, 8), (MAIN, SLOT + 8), (MAIN, 2 * SLOT),
                    (STAGING, 0xFFFFFFF8), (0xFFFFFFF8, 16), (0, 8), (MAIN, 0), (0x20000000, 8)):
        assert lib.boot_flash_erase(addr, n) == -1, "erase %08X+%X allowed" % (addr, n)
        assert lib.boot_flash_program(addr, bytes(16), n) == -1, "program %08X+%X allowed" % (addr, n)
    assert lib.boot_flash_program(STAGING + 4, bytes(8), 8) == -1 and lib.boot_flash_program(STAGING, bytes(8), 4) == -1
    assert rd(FLASH_BASE, FLASH_SIZE) == before
    check(node)


def test_debugger_flashed_image_survives():
    # After an update, an unstamped image written by a debugger must not be replaced by the stale staged one
    node = setup(OLD)
    node.advance(200)
    node.allowed_images.append(NEW)
    can_flash.Flasher(Bus(node), 3, quiet).flash(NEW)
    dev = make_image(8, stamped=False)
    wr(MAIN, b"\xFF" * SLOT); wr(MAIN, dev)
    node.allowed_images.append(dev)
    node.power_on()
    node.advance(200)
    assert node.state == "app" and rd(MAIN, len(dev)) == dev
    info = can_flash.Flasher(Bus(node), 3, quiet).info()
    assert info["flags"] == can_flash.FLAG_MAIN_VALID
    check(node)


def test_real_build():
    # The images `make` actually produced: the bootloader must accept the real application,
    # stamped (as sent over CAN) and unstamped (as a debugger would flash the .elf)
    build = os.path.join(HERE, "..", "build")
    try:
        with open(os.path.join(build, "motorcontrol.bin"), "rb") as f:
            app = f.read()
        with open(os.path.join(build, "motorcontrol.unstamped.bin"), "rb") as f:
            unstamped = f.read()
        with open(os.path.join(HERE, "..", "bootloader", "build", "bootloader.bin"), "rb") as f:
            bootloader = f.read()
    except OSError:
        print("      (skipped: run `make` first)")
        return
    assert len(bootloader) <= 0x8000 and len(app) <= SLOT
    assert struct.unpack_from("<I", app, 0x200 + 12)[0] == BOARD_ID, "BOOT_BOARD_ID differs between app and test"
    node = setup(None)
    wr(FLASH_BASE, bootloader)
    wr(MAIN, unstamped)
    node.protected = snapshot_protected()
    node.allowed_images += [unstamped, app]
    node.power_on()
    node.advance(200)
    assert node.state == "app", "bootloader refused the real (unstamped) application image"
    assert can_flash.Flasher(Bus(node, seed=1, drop=0.01), 3, quiet).flash(app) is True
    assert node.state == "app" and rd(MAIN, len(app)) == app
    check(node)


def main():
    global node_violations_base
    tests = [(name, fn) for name, fn in sorted(globals().items()) if name.startswith("test_")]
    failed = 0
    for name, fn in tests:
        node_violations_base = lib.sim_violations()
        try:
            fn()
            print("PASS  %s" % name)
        except Exception as e:      # noqa: BLE001 - report and carry on
            failed += 1
            import traceback
            print("FAIL  %s: %r" % (name, e))
            traceback.print_exc()
    print("%d/%d passed" % (len(tests) - failed, len(tests)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
