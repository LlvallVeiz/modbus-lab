"""Modbus client API over an in-process RTU transport.

The transport is any callable taking an RTU request frame and
returning the RTU response frame (or ``None`` for silence -- timeout,
wrong unit, broadcast).  The default transport wires the client
straight to a :class:`~modbus_lab.device.ModbusDevice`, which makes
the whole stack testable without serial hardware.
"""

from __future__ import annotations

from typing import Callable

from .device import ModbusDevice
from .frames import (
    FC_READ_COILS,
    FC_READ_DISCRETE_INPUTS,
    FC_READ_HOLDING_REGISTERS,
    FC_READ_INPUT_REGISTERS,
    FrameError,
    ModbusException,
    build_read_request,
    build_write_multiple_coils,
    build_write_multiple_registers,
    build_write_single_coil,
    build_write_single_register,
    check_exception,
    decode_rtu,
    encode_rtu,
    float32_to_registers,
    parse_read_bits_response,
    parse_read_registers_response,
    parse_write_echo,
    registers_to_float32,
)

Transport = Callable[[bytes], "bytes | None"]


class NoResponseError(TimeoutError):
    """The server did not answer (wrong unit id, broadcast, dropped)."""


class ModbusClient:
    """Client speaking RTU frames through a transport callable."""

    def __init__(self, device: ModbusDevice | None = None,
                 transport: Transport | None = None, unit_id: int = 1):
        if (device is None) == (transport is None):
            raise ValueError("pass exactly one of device= or transport=")
        self.unit_id = unit_id
        self._transport: Transport = (
            device.handle_rtu if device is not None else transport  # type: ignore[assignment]
        )

    # -- raw exchange ---------------------------------------------------------
    def execute(self, pdu: bytes, unit_id: int | None = None) -> bytes:
        """Send one PDU, return the response PDU.

        Raises :class:`ModbusException` on an exception response and
        :class:`NoResponseError` when the bus stays silent.
        """
        unit = self.unit_id if unit_id is None else unit_id
        response = self._transport(encode_rtu(unit, pdu))
        if response is None:
            raise NoResponseError(f"no response from unit {unit}")
        frame = decode_rtu(response)  # CRC-checked
        if frame.unit_id != unit:
            raise FrameError(
                f"response from unit {frame.unit_id}, expected {unit}"
            )
        check_exception(frame.pdu, pdu[0])
        return frame.pdu

    def broadcast(self, pdu: bytes) -> None:
        """Send a broadcast (unit 0) write; by design there is no reply."""
        self._transport(encode_rtu(0, pdu))

    # -- reads ------------------------------------------------------------------
    def read_coils(self, address: int, quantity: int) -> list[bool]:
        pdu = build_read_request(FC_READ_COILS, address, quantity)
        return parse_read_bits_response(self.execute(pdu), quantity)

    def read_discrete_inputs(self, address: int, quantity: int) -> list[bool]:
        pdu = build_read_request(FC_READ_DISCRETE_INPUTS, address, quantity)
        return parse_read_bits_response(self.execute(pdu), quantity)

    def read_holding_registers(self, address: int, quantity: int) -> list[int]:
        pdu = build_read_request(FC_READ_HOLDING_REGISTERS, address, quantity)
        return parse_read_registers_response(self.execute(pdu), quantity)

    def read_input_registers(self, address: int, quantity: int) -> list[int]:
        pdu = build_read_request(FC_READ_INPUT_REGISTERS, address, quantity)
        return parse_read_registers_response(self.execute(pdu), quantity)

    def read_float32(self, address: int, word_order: str = "ABCD") -> float:
        """Read a float32 from two holding registers."""
        return registers_to_float32(
            self.read_holding_registers(address, 2), word_order
        )

    # -- writes -------------------------------------------------------------------
    def write_single_coil(self, address: int, value: bool) -> None:
        pdu = build_write_single_coil(address, value)
        echoed_address, echoed_value = parse_write_echo(self.execute(pdu))
        if echoed_address != address or bool(echoed_value) != value:
            raise FrameError("write-single-coil echo does not match request")

    def write_single_register(self, address: int, value: int) -> None:
        pdu = build_write_single_register(address, value)
        echoed_address, echoed_value = parse_write_echo(self.execute(pdu))
        if (echoed_address, echoed_value) != (address, value):
            raise FrameError("write-single-register echo does not match request")

    def write_multiple_coils(self, address: int, values: list[bool]) -> None:
        pdu = build_write_multiple_coils(address, values)
        ack_address, ack_quantity = parse_write_echo(self.execute(pdu))
        if (ack_address, ack_quantity) != (address, len(values)):
            raise FrameError("write-multiple-coils ack does not match request")

    def write_multiple_registers(self, address: int, values: list[int]) -> None:
        pdu = build_write_multiple_registers(address, values)
        ack_address, ack_quantity = parse_write_echo(self.execute(pdu))
        if (ack_address, ack_quantity) != (address, len(values)):
            raise FrameError("write-multiple-registers ack does not match request")

    def write_float32(self, address: int, value: float,
                      word_order: str = "ABCD") -> None:
        """Write a float32 into two holding registers."""
        self.write_multiple_registers(
            address, float32_to_registers(value, word_order)
        )
