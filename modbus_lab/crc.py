"""CRC-16/Modbus checksum.

The Modbus serial-line specification uses CRC-16/Modbus: a reflected
CRC-16 with polynomial 0x8005 (reflected form 0xA001), initial value
0xFFFF, no final XOR.  The well-known check value is the CRC of the
ASCII string ``"123456789"``, which is ``0x4B37``.

In an RTU frame the two CRC bytes are appended *low byte first* --
the opposite byte order from every other 16-bit field in Modbus,
which is big-endian.
"""

from __future__ import annotations

_POLY_REFLECTED = 0xA001
_INIT = 0xFFFF


def _build_table() -> tuple[int, ...]:
    """Build the 256-entry lookup table for the reflected polynomial."""
    table = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ _POLY_REFLECTED
            else:
                crc >>= 1
        table.append(crc & 0xFFFF)
    return tuple(table)


_TABLE = _build_table()


def crc16_modbus(data: bytes) -> int:
    """Return the CRC-16/Modbus of *data* as an int in ``0..0xFFFF``.

    >>> hex(crc16_modbus(b"123456789"))
    '0x4b37'
    """
    crc = _INIT
    for byte in data:
        crc = (crc >> 8) ^ _TABLE[(crc ^ byte) & 0xFF]
    return crc & 0xFFFF


def crc_bytes(data: bytes) -> bytes:
    """Return the two CRC bytes for *data*, low byte first (RTU order)."""
    crc = crc16_modbus(data)
    return bytes((crc & 0xFF, (crc >> 8) & 0xFF))


def append_crc(data: bytes) -> bytes:
    """Return *data* with its Modbus CRC appended (low byte first)."""
    return bytes(data) + crc_bytes(data)


def check_crc(frame: bytes) -> bool:
    """Return True if *frame* ends with a valid Modbus CRC.

    A frame needs at least the two CRC bytes themselves; anything
    shorter is invalid.  (A known property of this CRC: running it
    over a complete frame including its CRC bytes yields 0.)
    """
    if len(frame) < 2:
        return False
    expected = crc16_modbus(frame[:-2])
    actual = frame[-2] | (frame[-1] << 8)  # low byte first
    return expected == actual
