#!/usr/bin/env python3
"""Firmware image helper for the CAN bootloader.

  fw_image.py stamp  in.bin out.bin          fill in the size and CRC in the image header
  fw_image.py info   image.bin               print the header
  fw_image.py hex    out.hex ADDR=file.bin [ADDR=file.bin ...]
                                             merge binaries into one Intel HEX file

The header layout and constants mirror bootloader/common/boot_shared.h.
"""
import struct
import sys
import zlib

HDR_OFFSET = 0x200
HDR_MAGIC = 0x4D434657          # 'MCFW'
HDR_FORMAT = "<5I"              # magic, size, crc, board_id, version
HDR_SIZE = 32
UNSTAMPED = 0xFFFFFFFF
CRC_OFFSET = HDR_OFFSET + 8


class ImageError(Exception):
    pass


def image_crc(data):
    """CRC-32 of the image, skipping the header's CRC word."""
    return zlib.crc32(data[CRC_OFFSET + 4:], zlib.crc32(data[:CRC_OFFSET])) & 0xFFFFFFFF


def parse(data):
    """Return the header as a dict.  Raises ImageError if there isn't one."""
    if len(data) < HDR_OFFSET + HDR_SIZE:
        raise ImageError("file is too short to be a firmware image")
    magic, size, crc, board_id, version = struct.unpack_from(HDR_FORMAT, data, HDR_OFFSET)
    if magic != HDR_MAGIC:
        raise ImageError("no image header at offset 0x%X - not built for the bootloader?" % HDR_OFFSET)
    stamped = not (size == UNSTAMPED and crc == UNSTAMPED)
    return {
        "size": size, "crc": crc, "board_id": board_id, "version": version,
        "version_float": struct.unpack("<f", struct.pack("<I", version))[0],
        "stamped": stamped,
        "valid": stamped and size == len(data) and size % 8 == 0 and image_crc(data) == crc,
    }


def stamp(data):
    """Pad to a multiple of 8 bytes and fill in size and CRC."""
    parse(data)
    data = bytearray(data)
    data += b"\xFF" * (-len(data) % 8)
    struct.pack_into("<I", data, HDR_OFFSET + 4, len(data))
    struct.pack_into("<I", data, CRC_OFFSET, image_crc(bytes(data)))
    return bytes(data)


def intel_hex(segments):
    """segments: list of (address, bytes).  Returns Intel HEX text."""
    def record(rtype, addr, payload):
        body = bytes([len(payload), (addr >> 8) & 0xFF, addr & 0xFF, rtype]) + payload
        return ":" + body.hex().upper() + "%02X" % (-sum(body) & 0xFF)
    lines = []
    for base, data in sorted(segments):
        upper = None
        for off in range(0, len(data), 16):
            addr = base + off
            if (addr >> 16) != upper:
                upper = addr >> 16
                lines.append(record(4, 0, struct.pack(">H", upper)))
            lines.append(record(0, addr & 0xFFFF, data[off:off + 16]))
    lines.append(record(1, 0, b""))
    return "\n".join(lines) + "\n"


def main(argv):
    if len(argv) == 4 and argv[1] == "stamp":
        with open(argv[2], "rb") as f:
            out = stamp(f.read())
        with open(argv[3], "wb") as f:
            f.write(out)
        h = parse(out)
        print("%s: %d bytes, CRC %08X, board %08X, version %.2f" % (argv[3], h["size"], h["crc"], h["board_id"], h["version_float"]))
    elif len(argv) == 3 and argv[1] == "info":
        with open(argv[2], "rb") as f:
            h = parse(f.read())
        print("board %08X  version %.2f  size %s  crc %s  %s" % (
            h["board_id"], h["version_float"],
            h["size"] if h["stamped"] else "-", ("%08X" % h["crc"]) if h["stamped"] else "-",
            "valid" if h["valid"] else ("CORRUPT" if h["stamped"] else "unstamped")))
    elif len(argv) >= 4 and argv[1] == "hex":
        segments = []
        for arg in argv[3:]:
            addr, path = arg.split("=", 1)
            with open(path, "rb") as f:
                segments.append((int(addr, 0), f.read()))
        with open(argv[2], "w") as f:
            f.write(intel_hex(segments))
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except (ImageError, OSError) as e:
        sys.exit("error: %s" % e)
