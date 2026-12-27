"""Modbus PDU/RTU frame construction, parsing, and value codecs.

Wire layouts implemented here (Modbus Application Protocol spec):

* RTU frame: ``[unit id][function code][data ...][CRC lo][CRC hi]``
* Read request (FC 01/02/03/04):
  ``[fc][start address hi][lo][quantity hi][lo]``
* Read bits response: ``[fc][byte count][packed bits, LSB first]``
* Read registers response: ``[fc][byte count][reg hi][lo] ...``
* Write Single Coil (FC 05): ``[fc][address][0xFF00 on | 0x0000 off]``
* Write Single Register (FC 06): ``[fc][address][value]`` (echoed back)
* Write Multiple Coils (FC 15/0x0F):
  ``[fc][address][quantity][byte count][packed bits]``
* Write Multiple Registers (FC 16/0x10):
  ``[fc][address][quantity][byte count][values ...]``
* Exception response: ``[fc | 0x80][exception code]``

All 16-bit fields are big-endian except the RTU CRC (low byte first).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

from .crc import append_crc, check_crc, crc16_modbus

# --- Function codes -------------------------------------------------------
FC_READ_COILS = 0x01
FC_READ_DISCRETE_INPUTS = 0x02
FC_READ_HOLDING_REGISTERS = 0x03
FC_READ_INPUT_REGISTERS = 0x04
FC_WRITE_SINGLE_COIL = 0x05
FC_WRITE_SINGLE_REGISTER = 0x06
FC_WRITE_MULTIPLE_COILS = 0x0F  # 15
FC_WRITE_MULTIPLE_REGISTERS = 0x10  # 16

FUNCTION_NAMES = {
    FC_READ_COILS: "Read Coils",
    FC_READ_DISCRETE_INPUTS: "Read Discrete Inputs",
    FC_READ_HOLDING_REGISTERS: "Read Holding Registers",
    FC_READ_INPUT_REGISTERS: "Read Input Registers",
    FC_WRITE_SINGLE_COIL: "Write Single Coil",
    FC_WRITE_SINGLE_REGISTER: "Write Single Register",
    FC_WRITE_MULTIPLE_COILS: "Write Multiple Coils",
    FC_WRITE_MULTIPLE_REGISTERS: "Write Multiple Registers",
}

# --- Exception codes ------------------------------------------------------
EXC_ILLEGAL_FUNCTION = 0x01
EXC_ILLEGAL_DATA_ADDRESS = 0x02
EXC_ILLEGAL_DATA_VALUE = 0x03
EXC_SERVER_FAILURE = 0x04

EXCEPTION_NAMES = {
    EXC_ILLEGAL_FUNCTION: "Illegal Function",
    EXC_ILLEGAL_DATA_ADDRESS: "Illegal Data Address",
    EXC_ILLEGAL_DATA_VALUE: "Illegal Data Value",
    EXC_SERVER_FAILURE: "Server Failure",
}

# --- Quantity limits from the specification -------------------------------
MAX_READ_BITS = 2000
MAX_READ_REGISTERS = 125
MAX_WRITE_COILS = 1968
MAX_WRITE_REGISTERS = 123

COIL_ON = 0xFF00
COIL_OFF = 0x0000

BROADCAST_UNIT_ID = 0


class FrameError(ValueError):
    """A frame/PDU is malformed (short, bad CRC, bad byte count, ...)."""


class ModbusException(Exception):
    """An exception response returned by a Modbus server."""

    def __init__(self, function_code: int, exception_code: int):
        self.function_code = function_code
        self.exception_code = exception_code
        name = EXCEPTION_NAMES.get(exception_code, "Unknown")
        super().__init__(
            f"Modbus exception {exception_code:02d} ({name}) "
            f"for function {function_code:02d}"
        )


def _u16(value: int, what: str = "value") -> bytes:
    if not 0 <= value <= 0xFFFF:
        raise ValueError(f"{what} out of uint16 range: {value}")
    return struct.pack(">H", value)


def _read_u16(data: bytes, offset: int) -> int:
    return struct.unpack_from(">H", data, offset)[0]


# --- Bit packing (LSB first) ----------------------------------------------
def pack_bits(bits: list[bool] | tuple[bool, ...]) -> bytes:
    """Pack bits LSB-first: bit *i* goes to bit ``i % 8`` of byte ``i // 8``."""
    out = bytearray((len(bits) + 7) // 8)
    for i, bit in enumerate(bits):
        if bit:
            out[i // 8] |= 1 << (i % 8)
    return bytes(out)


def unpack_bits(data: bytes, quantity: int) -> list[bool]:
    """Unpack the first *quantity* LSB-first bits from *data*."""
    if quantity < 0 or quantity > len(data) * 8:
        raise FrameError(
            f"cannot unpack {quantity} bits from {len(data)} byte(s)"
        )
    return [bool(data[i // 8] >> (i % 8) & 1) for i in range(quantity)]


# --- Register value codecs --------------------------------------------------
def encode_registers(values: list[int]) -> bytes:
    """Encode uint16 register values big-endian."""
    return b"".join(_u16(v, "register value") for v in values)


def decode_registers(data: bytes) -> list[int]:
    """Decode big-endian uint16 register values."""
    if len(data) % 2:
        raise FrameError("register data must have an even byte count")
    return [struct.unpack_from(">H", data, i)[0] for i in range(0, len(data), 2)]


def int16_to_register(value: int) -> int:
    """Encode a signed int16 as its two's-complement uint16 register."""
    if not -0x8000 <= value <= 0x7FFF:
        raise ValueError(f"int16 out of range: {value}")
    return value & 0xFFFF


def register_to_int16(register: int) -> int:
    """Decode a uint16 register as a signed int16."""
    _u16(register, "register value")
    return register - 0x10000 if register & 0x8000 else register


def float32_to_registers(value: float, word_order: str = "ABCD") -> list[int]:
    """Split an IEEE-754 float32 into two registers.

    ``ABCD`` is the plain big-endian byte order (most significant word
    first); ``CDAB`` swaps the two 16-bit words, as many PLCs do.
    """
    raw = struct.pack(">f", value)  # bytes A B C D
    hi, lo = struct.unpack(">HH", raw)
    if word_order == "ABCD":
        return [hi, lo]
    if word_order == "CDAB":
        return [lo, hi]
    raise ValueError(f"unknown word order: {word_order!r} (use ABCD or CDAB)")


def registers_to_float32(registers: list[int], word_order: str = "ABCD") -> float:
    """Reassemble a float32 from two registers (see :func:`float32_to_registers`)."""
    if len(registers) != 2:
        raise ValueError("float32 needs exactly two registers")
    first, second = registers
    hi, lo = (first, second) if word_order == "ABCD" else (second, first)
    if word_order not in ("ABCD", "CDAB"):
        raise ValueError(f"unknown word order: {word_order!r} (use ABCD or CDAB)")
    return struct.unpack(">f", struct.pack(">HH", hi, lo))[0]


# --- PDU builders -----------------------------------------------------------
def build_read_request(function_code: int, address: int, quantity: int) -> bytes:
    """Build a read PDU (FC 01/02/03/04)."""
    if function_code not in (
        FC_READ_COILS,
        FC_READ_DISCRETE_INPUTS,
        FC_READ_HOLDING_REGISTERS,
        FC_READ_INPUT_REGISTERS,
    ):
        raise ValueError(f"not a read function code: {function_code}")
    return bytes([function_code]) + _u16(address, "address") + _u16(quantity, "quantity")


def build_write_single_coil(address: int, value: bool) -> bytes:
    """Build an FC 05 PDU (0xFF00 = ON, 0x0000 = OFF)."""
    return (
        bytes([FC_WRITE_SINGLE_COIL])
        + _u16(address, "address")
        + _u16(COIL_ON if value else COIL_OFF)
    )


def build_write_single_register(address: int, value: int) -> bytes:
    """Build an FC 06 PDU."""
    return (
        bytes([FC_WRITE_SINGLE_REGISTER])
        + _u16(address, "address")
        + _u16(value, "register value")
    )


def build_write_multiple_coils(address: int, values: list[bool]) -> bytes:
    """Build an FC 15 (0x0F) PDU with LSB-first packed bits."""
    packed = pack_bits(values)
    return (
        bytes([FC_WRITE_MULTIPLE_COILS])
        + _u16(address, "address")
        + _u16(len(values), "quantity")
        + bytes([len(packed)])
        + packed
    )


def build_write_multiple_registers(address: int, values: list[int]) -> bytes:
    """Build an FC 16 (0x10) PDU."""
    data = encode_registers(values)
    return (
        bytes([FC_WRITE_MULTIPLE_REGISTERS])
        + _u16(address, "address")
        + _u16(len(values), "quantity")
        + bytes([len(data)])
        + data
    )


def build_exception_pdu(function_code: int, exception_code: int) -> bytes:
    """Build an exception-response PDU: ``[fc | 0x80][exception code]``."""
    return bytes([function_code | 0x80, exception_code])


# --- PDU response parsing ---------------------------------------------------
def check_exception(pdu: bytes, expected_fc: int) -> None:
    """Raise :class:`ModbusException` if *pdu* is an exception response.

    Also raises :class:`FrameError` for an empty PDU or a function-code
    mismatch with the request.
    """
    if not pdu:
        raise FrameError("empty PDU")
    if pdu[0] == (expected_fc | 0x80):
        if len(pdu) != 2:
            raise FrameError("exception PDU must be exactly 2 bytes")
        raise ModbusException(expected_fc, pdu[1])
    if pdu[0] != expected_fc:
        raise FrameError(
            f"function code mismatch: expected {expected_fc:02d}, got {pdu[0]:02d}"
        )


def parse_read_bits_response(pdu: bytes, quantity: int) -> list[bool]:
    """Parse an FC 01/02 response PDU into *quantity* booleans."""
    if len(pdu) < 2:
        raise FrameError("read-bits response too short")
    byte_count = pdu[1]
    if byte_count != (quantity + 7) // 8 or len(pdu) != 2 + byte_count:
        raise FrameError(
            f"read-bits byte count {byte_count} does not match "
            f"quantity {quantity} / PDU length {len(pdu)}"
        )
    return unpack_bits(pdu[2:], quantity)


def parse_read_registers_response(pdu: bytes, quantity: int) -> list[int]:
    """Parse an FC 03/04 response PDU into *quantity* uint16 values."""
    if len(pdu) < 2:
        raise FrameError("read-registers response too short")
    byte_count = pdu[1]
    if byte_count != quantity * 2 or len(pdu) != 2 + byte_count:
        raise FrameError(
            f"read-registers byte count {byte_count} does not match "
            f"quantity {quantity} / PDU length {len(pdu)}"
        )
    return decode_registers(pdu[2:])


def parse_write_echo(pdu: bytes) -> tuple[int, int]:
    """Parse an FC 05/06 echo, or FC 15/16 ack, as ``(address, value/qty)``."""
    if len(pdu) != 5:
        raise FrameError(f"write response must be 5 bytes, got {len(pdu)}")
    return _read_u16(pdu, 1), _read_u16(pdu, 3)


# --- RTU framing --------------------------------------------------------------
@dataclass(frozen=True)
class RtuFrame:
    """A decoded RTU frame: unit id plus PDU (function code + data)."""

    unit_id: int
    pdu: bytes

    @property
    def function_code(self) -> int:
        return self.pdu[0] if self.pdu else -1

    @property
    def data(self) -> bytes:
        """PDU bytes after the function code."""
        return self.pdu[1:]


def encode_rtu(unit_id: int, pdu: bytes) -> bytes:
    """Encode an RTU frame: unit id + PDU + CRC (low byte first)."""
    if not 0 <= unit_id <= 247:
        raise ValueError(f"unit id out of range 0..247: {unit_id}")
    if not pdu:
        raise ValueError("PDU must not be empty")
    return append_crc(bytes([unit_id]) + bytes(pdu))


def decode_rtu(frame: bytes) -> RtuFrame:
    """Decode and CRC-check an RTU frame.

    Raises :class:`FrameError` for frames shorter than 4 bytes
    (unit + function + 2 CRC) or with a bad CRC.
    """
    if len(frame) < 4:
        raise FrameError(f"RTU frame too short: {len(frame)} byte(s), minimum 4")
    if not check_crc(frame):
        raise FrameError(
            f"RTU CRC mismatch: computed 0x{crc16_modbus(frame[:-2]):04X}, "
            f"frame carries 0x{frame[-2] | (frame[-1] << 8):04X}"
        )
    return RtuFrame(unit_id=frame[0], pdu=bytes(frame[1:-2]))


# --- Serial timing ------------------------------------------------------------
BITS_PER_CHAR = 11  # start + 8 data + parity + stop


def char_time_seconds(baud: int) -> float:
    """Time to transmit one 11-bit character at *baud*."""
    if baud <= 0:
        raise ValueError("baud rate must be positive")
    return BITS_PER_CHAR / baud


def inter_frame_delay_seconds(baud: int) -> float:
    """Minimum silent interval between RTU frames (3.5 character times).

    Per the serial-line spec, above 19200 baud the fixed values
    1.75 ms (3.5 chars) are used instead of the computed time.
    """
    if baud <= 0:
        raise ValueError("baud rate must be positive")
    if baud > 19200:
        return 0.00175
    return 3.5 * char_time_seconds(baud)


def inter_char_timeout_seconds(baud: int) -> float:
    """Maximum gap between characters inside a frame (1.5 character times).

    Above 19200 baud the fixed value 0.75 ms is used.
    """
    if baud <= 0:
        raise ValueError("baud rate must be positive")
    if baud > 19200:
        return 0.00075
    return 1.5 * char_time_seconds(baud)


def frame_time_seconds(baud: int, frame_length: int) -> float:
    """Time to transmit *frame_length* characters at *baud*."""
    if frame_length < 0:
        raise ValueError("frame length must not be negative")
    return frame_length * char_time_seconds(baud)
