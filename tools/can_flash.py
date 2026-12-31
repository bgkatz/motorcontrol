#!/usr/bin/env python3
"""Firmware update over CAN for the motor controller.

  can_flash.py scan                        list the nodes on the bus
  can_flash.py info  --id N                details for one node
  can_flash.py flash --id N image.bin      update one node (build/motorcontrol.bin)

Defaults suit a CANable running slcan firmware; use --channel to pick the
serial port (e.g. /dev/ttyACM0, COM5).  Any python-can interface works via
--interface.  Requires python-can:  pip install python-can

The node must be in menu mode (gate drive off) to accept an update, and by
default the tool refuses to start while any node on the bus is running a
motor.  A node whose firmware no longer responds can still be recovered:
start `flash`, then power-cycle the node - the bootloader listens briefly
on every power-up.

The protocol is described in docs/can_bootloader.md.
"""
import argparse
import struct
import sys
import time
import zlib

import fw_image

# --- protocol constants: mirror bootloader/common/boot_shared.h and control/can_protocol.h ---
OP_CMD, OP_REPLY = 0xD, 0xE
OP_READ_VARS, OP_CONTROL, OP_TELEMETRY = 0x5, 0x6, 0xF
CAN_VAR_MODE = 23
CAN_CTRL_MENU_MODE = 2
MODE_NAMES = {0: "menu", 1: "calibration", 2: "motor", 4: "setup", 5: "encoder", 7: "fault"}
RUNNING_MODES = (1, 2)          # gate drive on

CMD_GET_INFO, CMD_ENTER, CMD_ERASE, CMD_BLOCK_BEGIN, CMD_BLOCK_END, CMD_FINALIZE, CMD_BOOT = range(1, 8)
CMD_DATA = 0x80
KEY = 0xB007C0DE
MIN_BLOCK = 56          # smallest block the tool falls back to on a lossy bus

INFO_MODE, INFO_BOARD, INFO_SLOT_SIZE, INFO_APP_VERSION, INFO_APP_CRC, INFO_APP_SIZE = range(6)
INFO_UID0, INFO_BL_VERSION = 6, 9
MODE_APP, MODE_WINDOW, MODE_UPDATE = 0, 1, 2
FLAG_MAIN_VALID, FLAG_MAIN_STAMPED, FLAG_STAGED = 1, 2, 4

ST_OK, ST_WRONG_STATE, ST_BLOCK, ST_CRC, ST_NOT_ERASED = 0, 3, 5, 6, 8
STATUS_NAMES = {
    0: "ok", 1: "bad command", 2: "bad argument", 3: "wrong state", 4: "bad key",
    5: "block incomplete", 6: "CRC mismatch", 7: "flash error", 8: "not erased",
    9: "no image", 10: "image is for a different board", 11: "bad image",
}


class FlashError(Exception):
    pass


class _Restart(Exception):
    """The node lost its place (it reset, or flash isn't as expected): start the download again."""


class PythonCanBus:
    """Adapter from python-can to the three calls Flasher needs."""

    def __init__(self, interface, channel, bitrate):
        import can
        self._can = can
        self._bus = can.Bus(interface=interface, channel=channel, bitrate=bitrate)

    def send(self, can_id, data):
        self._bus.send(self._can.Message(arbitration_id=can_id, data=bytes(data), is_extended_id=False))

    def recv(self, timeout):
        """Next standard data frame as (id, bytes), or None after `timeout` seconds."""
        deadline = time.monotonic() + timeout
        while True:
            msg = self._bus.recv(max(0.0, deadline - time.monotonic()))
            if msg is None:
                return None
            if not (msg.is_extended_id or msg.is_remote_frame or msg.is_error_frame):
                return msg.arbitration_id, bytes(msg.data)

    def sleep(self, seconds):
        time.sleep(seconds)

    def close(self):
        self._bus.shutdown()


class Flasher:
    def __init__(self, bus, node_id, log=print):
        self.bus = bus
        self.node_id = node_id
        self.log = log
        self.frame_gap = 0.0        # pause between data frames; raised automatically if blocks get lost

    # ---- transport ----

    def _send(self, payload):
        self.bus.send((OP_CMD << 7) | self.node_id, payload)

    def _reply(self, cmd, timeout, index=None):
        """Wait for this node's reply to `cmd`.  Stale replies to earlier commands are skipped."""
        want = (OP_REPLY << 7) | self.node_id
        waited = 0.0
        while waited < timeout:
            t0 = time.monotonic()
            frame = self.bus.recv(min(0.05, timeout - waited))
            # Count at least the requested wait, so a simulated bus (no real time passing) still times out
            waited += max(time.monotonic() - t0, 0.0 if frame else min(0.05, timeout - waited))
            if frame is None:
                continue
            can_id, data = frame
            if can_id == want and len(data) >= 2 and data[0] == cmd and (index is None or (len(data) == 8 and data[2] == index)):
                return data
        return None

    def command(self, payload, timeout=0.2, retries=5, index=None):
        """Send a command and return its reply.  Every command is safe to repeat, so timeouts just resend."""
        for _ in range(retries):
            self._send(payload)
            data = self._reply(payload[0], timeout, index)
            if data is not None:
                return data
        raise FlashError("no reply from node %d (command 0x%02X)" % (self.node_id, payload[0]))

    def try_command(self, payload, timeout=0.2, retries=1, index=None):
        try:
            return self.command(payload, timeout, retries, index)
        except FlashError:
            return None

    # ---- commands ----

    def get_info(self, index, retries=5):
        data = self.command(bytes([CMD_GET_INFO, index]), retries=retries, index=index)
        if data[1] != ST_OK:
            raise FlashError("GET_INFO %d: %s" % (index, STATUS_NAMES.get(data[1], data[1])))
        return struct.unpack_from("<I", data, 3)[0], data[7]

    def info(self):
        value, mode = self.get_info(INFO_MODE)
        board, flags = self.get_info(INFO_BOARD)
        uid = b"".join(struct.pack("<I", self.get_info(INFO_UID0 + i)[0]) for i in range(3))
        version = self.get_info(INFO_APP_VERSION)[0]
        return {
            "mode": mode, "protocol": value & 0xFF, "max_frame": (value >> 8) & 0xFF, "max_block": value >> 16,
            "board_id": board, "flags": flags,
            "slot_size": self.get_info(INFO_SLOT_SIZE)[0],
            "app_version": struct.unpack("<f", struct.pack("<I", version))[0],
            "app_crc": self.get_info(INFO_APP_CRC)[0],
            "app_size": self.get_info(INFO_APP_SIZE)[0],
            "bl_version": self.get_info(INFO_BL_VERSION)[0],
            "uid": uid.hex(),
        }

    def enter_bootloader(self, timeout=30.0, force_menu=False):
        """Get the node into update mode, whichever state it starts in.

        ENTER is repeated every 30 ms: a running application takes it and
        resets into the bootloader; a node that is powering up catches it
        in the bootloader's 100 ms listen window."""
        enter = bytes([CMD_ENTER]) + struct.pack("<I", KEY)
        waited, told = 0.0, False
        while waited < timeout:
            self._send(enter)
            data = self._reply(CMD_ENTER, 0.03)
            waited += 0.03
            if data is None:
                if waited > 1.0 and not told:
                    self.log("  no response yet - power-cycle the node if its firmware isn't running")
                    told = True
                continue
            if data[1] == ST_WRONG_STATE:
                if not force_menu:
                    raise FlashError("node %d is not in menu mode - exit to the menu first, or use --force-menu" % self.node_id)
                self.bus.send((OP_CONTROL << 7) | self.node_id, bytes([CAN_CTRL_MENU_MODE]))
                self.bus.sleep(0.05)
                waited += 0.05
                continue
            if data[1] != ST_OK:
                raise FlashError("ENTER refused: %s" % STATUS_NAMES.get(data[1], data[1]))
            # Accepted - by the application (now resetting) or by the bootloader itself?
            mode = self.try_command(bytes([CMD_GET_INFO, INFO_MODE]), index=INFO_MODE)
            waited += 0.2
            if mode is not None and mode[7] == MODE_UPDATE:
                return
        raise FlashError("node %d did not enter the bootloader" % self.node_id)

    def _send_block(self, offset, chunk):
        """One block: announce it, send the data, have the node check and program it.  False if it didn't get through."""
        begin = bytes([CMD_BLOCK_BEGIN]) + struct.pack("<IH", offset, len(chunk))
        end = bytes([CMD_BLOCK_END]) + struct.pack("<I", zlib.crc32(chunk) & 0xFFFFFFFF)
        data = self.try_command(begin, retries=3)
        if data is None:
            return False
        if data[1] == ST_WRONG_STATE:
            raise _Restart()
        if data[1] != ST_OK:
            raise FlashError("block at 0x%X refused: %s" % (offset, STATUS_NAMES.get(data[1], data[1])))
        for seq, i in enumerate(range(0, len(chunk), self.payload)):
            self._send(bytes([CMD_DATA | seq]) + chunk[i:i + self.payload])
            if self.frame_gap:
                self.bus.sleep(self.frame_gap)
        data = self.try_command(end, timeout=0.5)
        if data is None or data[1] in (ST_BLOCK, ST_CRC):
            return False                # frames went missing; nothing was written
        if data[1] in (ST_NOT_ERASED, ST_WRONG_STATE):
            raise _Restart()
        if data[1] != ST_OK:
            raise FlashError("block at 0x%X failed: %s" % (offset, STATUS_NAMES.get(data[1], data[1])))
        return True

    def _download(self, image, force_menu):
        self.enter_bootloader(force_menu=force_menu)
        value, _ = self.get_info(INFO_MODE)
        self.payload = ((value >> 8) & 0xFF) - 1
        block = value >> 16
        self.log("  erasing")
        data = self.command(bytes([CMD_ERASE]) + struct.pack("<I", len(image)), timeout=10.0, retries=3)
        if data[1] == ST_WRONG_STATE:
            raise _Restart()
        if data[1] != ST_OK:
            raise FlashError("erase failed: %s" % STATUS_NAMES.get(data[1], data[1]))
        offset, failures, shown = 0, 0, -1
        while offset < len(image):
            n = min(block, len(image) - offset)
            if self._send_block(offset, image[offset:offset + n]):
                offset += n
                failures = 0
                percent = 100 * offset // len(image)
                if percent // 10 != shown:
                    shown = percent // 10
                    self.log("  writing %3d%%" % percent)
                continue
            # A lossy bus (or an adapter dropping frames) gets shorter blocks and a gap between frames
            failures += 1
            if failures >= 2:
                self.frame_gap = max(self.frame_gap, 0.001)
                block = max(MIN_BLOCK, (block // 2) & ~7)
            if failures > 20:
                raise FlashError("block at 0x%X failed repeatedly - check the bus" % offset)
        data = self.command(bytes([CMD_FINALIZE]), timeout=1.0)
        if data[1] == ST_WRONG_STATE:
            raise _Restart()
        if data[1] != ST_OK:
            raise FlashError("node rejected the image: %s" % STATUS_NAMES.get(data[1], data[1]))

    def flash(self, image, force=False, force_menu=False):
        """Install `image` (stamped .bin contents).  Returns True if it was written, False if already installed."""
        header = fw_image.parse(image)
        if not header["valid"]:
            raise FlashError("image has no valid size/CRC stamp - use the .bin produced by `make`")
        try:
            info = self.info()
        except FlashError:
            # Nothing answering: firmware missing or broken.  Catch the bootloader instead
            self.log("  node %d is not responding - waiting for its bootloader" % self.node_id)
            self.enter_bootloader(force_menu=force_menu)
            info = self.info()
        if header["board_id"] != info["board_id"]:
            raise FlashError("image is for board %08X, node %d is board %08X" % (header["board_id"], self.node_id, info["board_id"]))
        if len(image) > info["slot_size"]:
            raise FlashError("image is %d bytes, the node has room for %d" % (len(image), info["slot_size"]))
        if (info["flags"] & FLAG_MAIN_STAMPED) and info["app_crc"] == header["crc"] and info["app_size"] == header["size"] and not force:
            self.log("  node %d already runs this image (CRC %08X)" % (self.node_id, header["crc"]))
            if info["mode"] != MODE_APP:
                self.command(bytes([CMD_BOOT]) + struct.pack("<I", KEY))
            return False

        for attempt in range(3):
            try:
                self._download(image, force_menu)
                break
            except _Restart:
                self.log("  node lost its place - starting the download again")
        else:
            raise FlashError("download kept restarting - giving up")

        # The node installs the staged image on its way back up (erase + copy, a few seconds),
        # then starts it.  Until that reset the old firmware is untouched.
        self.log("  installing")
        self.try_command(bytes([CMD_BOOT]) + struct.pack("<I", KEY), retries=3)
        waited = 0.0
        while waited < 30.0:
            self.bus.sleep(0.25)
            waited += 0.25
            mode = self.try_command(bytes([CMD_GET_INFO, INFO_MODE]), timeout=0.1, index=INFO_MODE)
            waited += 0.1
            if mode is None:
                continue
            if mode[7] == MODE_APP:
                crc, _ = self.get_info(INFO_APP_CRC)
                if crc != header["crc"]:
                    raise FlashError("node is running a different image (CRC %08X) - the update was not installed" % crc)
                return True
            if mode[7] == MODE_UPDATE:
                _, flags = self.get_info(INFO_BOARD)
                if flags & FLAG_MAIN_VALID:
                    self.try_command(bytes([CMD_BOOT]) + struct.pack("<I", KEY))    # still waiting in the bootloader
                else:
                    raise FlashError("node is in the bootloader with no valid firmware - run the update again")
        raise FlashError("node %d did not come back after the update" % self.node_id)


def scan(bus, ids=range(128)):
    """Find nodes.  Returns {node_id: {"mode": FSM state or None, "boot": bootloader info or None}}.

    Asks every ID for its FSM state (READ_VARS, answered by application
    firmware 2.0 and later) and for bootloader info (answered by the
    bootloader and by bootloader-aware applications)."""
    nodes = {}
    for node_id in ids:
        bus.send((OP_READ_VARS << 7) | node_id, bytes([CAN_VAR_MODE]))
        bus.send((OP_CMD << 7) | node_id, bytes([CMD_GET_INFO, INFO_MODE]))
        if node_id % 8 == 7:
            _collect(bus, nodes, 0.02)
    _collect(bus, nodes, 0.3)
    return nodes


def _collect(bus, nodes, duration):
    waited = 0.0
    while waited < duration:
        t0 = time.monotonic()
        frame = bus.recv(min(0.02, duration - waited))
        waited += max(time.monotonic() - t0, 0.0 if frame else min(0.02, duration - waited))
        if frame is None:
            continue
        can_id, data = frame
        node = nodes.setdefault(can_id & 0x7F, {"mode": None, "boot": None})
        if (can_id >> 7) == OP_TELEMETRY and len(data) == 8:
            mode = struct.unpack_from("<f", data)[0]
            if mode == mode:        # NaN: firmware too old to report its state
                node["mode"] = int(mode)
        elif (can_id >> 7) == OP_REPLY and len(data) == 8 and data[0] == CMD_GET_INFO and data[2] == INFO_MODE:
            node["boot"] = data[7]


def describe(node):
    if node["boot"] in (MODE_WINDOW, MODE_UPDATE):
        return "bootloader"
    state = MODE_NAMES.get(node["mode"], "unknown state") if node["mode"] is not None else "state unknown"
    return "application, %s%s" % (state, "" if node["boot"] == MODE_APP else " (no CAN update support)")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--interface", default="slcan", help="python-can interface (default: slcan)")
    parser.add_argument("--channel", default="/dev/ttyACM0", help="adapter port/channel (default: /dev/ttyACM0)")
    parser.add_argument("--bitrate", type=int, default=1000000)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("scan", help="list the nodes on the bus")
    p_info = sub.add_parser("info", help="show one node's bootloader and firmware details")
    p_info.add_argument("--id", type=int, required=True)
    p_flash = sub.add_parser("flash", help="update one node")
    p_flash.add_argument("--id", type=int, required=True)
    p_flash.add_argument("image", help="stamped firmware image (build/motorcontrol.bin)")
    p_flash.add_argument("--force", action="store_true", help="write even if the node already runs this image")
    p_flash.add_argument("--force-menu", action="store_true", help="send the target to menu mode first if it is in another state")
    p_flash.add_argument("--allow-running", action="store_true", help="don't refuse when other nodes are running motors")
    args = parser.parse_args()

    bus = PythonCanBus(args.interface, args.channel, args.bitrate)
    try:
        if args.action == "scan":
            nodes = scan(bus)
            for node_id in sorted(nodes):
                print("node %3d: %s" % (node_id, describe(nodes[node_id])))
            if not nodes:
                print("no nodes found")
        elif args.action == "info":
            info = Flasher(bus, args.id).info()
            print("node %d: %s" % (args.id, {MODE_APP: "application", MODE_WINDOW: "bootloader (listen window)", MODE_UPDATE: "bootloader (update mode)"}.get(info["mode"])))
            print("  board %08X   bootloader %d.%d   chip UID %s" % (info["board_id"], info["bl_version"] >> 16, info["bl_version"] & 0xFFFF, info["uid"]))
            if not info["flags"] & FLAG_MAIN_VALID:
                print("  no valid firmware installed")
            elif info["flags"] & FLAG_MAIN_STAMPED:
                print("  firmware %.2f, %d bytes, CRC %08X" % (info["app_version"], info["app_size"], info["app_crc"]))
            else:
                print("  firmware %.2f (flashed by debugger, no CRC)" % info["app_version"])
        elif args.action == "flash":
            with open(args.image, "rb") as f:
                image = f.read()
            if not args.allow_running:
                nodes = scan(bus)
                running = [n for n in sorted(nodes) if nodes[n]["mode"] in RUNNING_MODES]
                if running:
                    raise FlashError("node(s) %s have their motor drive enabled - put every node in menu mode first, "
                                     "or use --allow-running" % ", ".join(map(str, running)))
            print("updating node %d" % args.id)
            written = Flasher(bus, args.id).flash(image, force=args.force, force_menu=args.force_menu)
            print("done" if written else "nothing to do")
    except (FlashError, fw_image.ImageError, OSError) as e:
        sys.exit("error: %s" % e)
    finally:
        bus.close()


if __name__ == "__main__":
    main()
