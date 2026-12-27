"""Simulated Modbus server device with the classic four data tables.

The Modbus data model has four tables:

===================  ==========  ============  =====================
Table                Access      Element       Read / write FCs
===================  ==========  ============  =====================
Coils                read/write  1 bit         01 / 05, 15
Discrete inputs      read-only   1 bit         02
Holding registers    read/write  16-bit word   03 / 06, 16
Input registers      read-only   16-bit word   04
===================  ==========  ============  =====================

Addresses on the wire are 0-based offsets into each table.
"""

from __future__ import annotations

import struct

from .frames import (
    BROADCAST_UNIT_ID,
    COIL_OFF,
    COIL_ON,
    EXC_ILLEGAL_DATA_ADDRESS,
    EXC_ILLEGAL_DATA_VALUE,
    EXC_ILLEGAL_FUNCTION,
    FC_READ_COILS,
    FC_READ_DISCRETE_INPUTS,
    FC_READ_HOLDING_REGISTERS,
    FC_READ_INPUT_REGISTERS,
    FC_WRITE_MULTIPLE_COILS,
    FC_WRITE_MULTIPLE_REGISTERS,
    FC_WRITE_SINGLE_COIL,
    FC_WRITE_SINGLE_REGISTER,
    MAX_READ_BITS,
    MAX_READ_REGISTERS,
    MAX_WRITE_COILS,
    MAX_WRITE_REGISTERS,
    FrameError,
    build_exception_pdu,
    decode_rtu,
    encode_registers,
    encode_rtu,
    pack_bits,
    unpack_bits,
)


class _RequestError(Exception):
    """Internal: carries the exception code to return to the client."""

    def __init__(self, exception_code: int):
        self.exception_code = exception_code
        super().__init__(f"exception {exception_code}")


class ModbusDevice:
    """An in-process simulated Modbus server.

    Parameters let tests size each table; out-of-range accesses then
    produce exception 02 (Illegal Data Address) exactly as a real
    device would.
    """

    def __init__(
        self,
        unit_id: int = 1,
        coils: int = 1024,
        discrete_inputs: int = 1024,
        holding_registers: int = 1024,
        input_registers: int = 1024,
    ):
        if not 1 <= unit_id <= 247:
            raise ValueError(f"server unit id must be 1..247, got {unit_id}")
        self.unit_id = unit_id
        self.coils: list[bool] = [False] * coils
        self.discrete_inputs: list[bool] = [False] * discrete_inputs
        self.holding_registers: list[int] = [0] * holding_registers
        self.input_registers: list[int] = [0] * input_registers

    # -- direct table access (for test/demo setup, bypasses the wire) -------
    def _check_span(self, table: list, address: int, quantity: int) -> None:
        if address < 0 or quantity < 0 or address + quantity > len(table):
            raise _RequestError(EXC_ILLEGAL_DATA_ADDRESS)

    # -- PDU handling ---------------------------------------------------------
    def handle_pdu(self, pdu: bytes) -> bytes:
        """Process one request PDU and return the response PDU.

        Always returns a PDU (normal or exception); unit-id filtering
        and broadcast suppression happen at the RTU/TCP layer.
        """
        if not pdu:
            raise FrameError("empty PDU")
        fc = pdu[0]
        try:
            handler = self._HANDLERS.get(fc)
            if handler is None:
                raise _RequestError(EXC_ILLEGAL_FUNCTION)
            return handler(self, pdu)
        except _RequestError as exc:
            return build_exception_pdu(fc, exc.exception_code)

    def handle_rtu(self, frame: bytes) -> bytes | None:
        """Process one RTU frame; return the response frame or ``None``.

        Returns ``None`` (silence, as on a real bus) when the frame is
        addressed to another unit, when it is a broadcast (unit 0)
        write -- broadcast writes are executed but never answered --
        or when the CRC is bad.  Broadcast reads are ignored entirely.
        """
        try:
            decoded = decode_rtu(frame)
        except FrameError:
            return None  # a real device silently drops bad-CRC frames
        if decoded.unit_id == BROADCAST_UNIT_ID:
            if decoded.function_code in (
                FC_WRITE_SINGLE_COIL,
                FC_WRITE_SINGLE_REGISTER,
                FC_WRITE_MULTIPLE_COILS,
                FC_WRITE_MULTIPLE_REGISTERS,
            ):
                self.handle_pdu(decoded.pdu)  # execute, do not answer
            return None
        if decoded.unit_id != self.unit_id:
            return None
        return encode_rtu(self.unit_id, self.handle_pdu(decoded.pdu))

    # -- helpers ---------------------------------------------------------------
    @staticmethod
    def _address_quantity(pdu: bytes) -> tuple[int, int]:
        if len(pdu) != 5:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        address, quantity = struct.unpack_from(">HH", pdu, 1)
        return address, quantity

    def _read_bits(self, pdu: bytes, table: list[bool]) -> bytes:
        address, quantity = self._address_quantity(pdu)
        if not 1 <= quantity <= MAX_READ_BITS:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        self._check_span(table, address, quantity)
        packed = pack_bits(table[address : address + quantity])
        return bytes([pdu[0], len(packed)]) + packed

    def _read_registers(self, pdu: bytes, table: list[int]) -> bytes:
        address, quantity = self._address_quantity(pdu)
        if not 1 <= quantity <= MAX_READ_REGISTERS:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        self._check_span(table, address, quantity)
        data = encode_registers(table[address : address + quantity])
        return bytes([pdu[0], len(data)]) + data

    # -- function-code handlers --------------------------------------------------
    def _fc_read_coils(self, pdu: bytes) -> bytes:
        return self._read_bits(pdu, self.coils)

    def _fc_read_discrete_inputs(self, pdu: bytes) -> bytes:
        return self._read_bits(pdu, self.discrete_inputs)

    def _fc_read_holding_registers(self, pdu: bytes) -> bytes:
        return self._read_registers(pdu, self.holding_registers)

    def _fc_read_input_registers(self, pdu: bytes) -> bytes:
        return self._read_registers(pdu, self.input_registers)

    def _fc_write_single_coil(self, pdu: bytes) -> bytes:
        if len(pdu) != 5:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        address, value = struct.unpack_from(">HH", pdu, 1)
        if value not in (COIL_ON, COIL_OFF):
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        self._check_span(self.coils, address, 1)
        self.coils[address] = value == COIL_ON
        return pdu  # echo request verbatim

    def _fc_write_single_register(self, pdu: bytes) -> bytes:
        if len(pdu) != 5:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        address, value = struct.unpack_from(">HH", pdu, 1)
        self._check_span(self.holding_registers, address, 1)
        self.holding_registers[address] = value
        return pdu  # echo request verbatim

    def _fc_write_multiple_coils(self, pdu: bytes) -> bytes:
        if len(pdu) < 6:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        address, quantity = struct.unpack_from(">HH", pdu, 1)
        byte_count = pdu[5]
        if not 1 <= quantity <= MAX_WRITE_COILS:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        if byte_count != (quantity + 7) // 8 or len(pdu) != 6 + byte_count:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        self._check_span(self.coils, address, quantity)
        values = unpack_bits(pdu[6:], quantity)
        self.coils[address : address + quantity] = values
        return pdu[:5]  # fc + address + quantity

    def _fc_write_multiple_registers(self, pdu: bytes) -> bytes:
        if len(pdu) < 6:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        address, quantity = struct.unpack_from(">HH", pdu, 1)
        byte_count = pdu[5]
        if not 1 <= quantity <= MAX_WRITE_REGISTERS:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        if byte_count != quantity * 2 or len(pdu) != 6 + byte_count:
            raise _RequestError(EXC_ILLEGAL_DATA_VALUE)
        self._check_span(self.holding_registers, address, quantity)
        values = [
            struct.unpack_from(">H", pdu, 6 + 2 * i)[0] for i in range(quantity)
        ]
        self.holding_registers[address : address + quantity] = values
        return pdu[:5]  # fc + address + quantity

    _HANDLERS = {
        FC_READ_COILS: _fc_read_coils,
        FC_READ_DISCRETE_INPUTS: _fc_read_discrete_inputs,
        FC_READ_HOLDING_REGISTERS: _fc_read_holding_registers,
        FC_READ_INPUT_REGISTERS: _fc_read_input_registers,
        FC_WRITE_SINGLE_COIL: _fc_write_single_coil,
        FC_WRITE_SINGLE_REGISTER: _fc_write_single_register,
        FC_WRITE_MULTIPLE_COILS: _fc_write_multiple_coils,
        FC_WRITE_MULTIPLE_REGISTERS: _fc_write_multiple_registers,
    }
