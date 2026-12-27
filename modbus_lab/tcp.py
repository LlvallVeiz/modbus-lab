"""Modbus TCP: MBAP framing plus a threaded loopback server/client.

Modbus TCP replaces the RTU unit-id + CRC wrapper with a 7-byte MBAP
header; the PDU inside is identical:

    [transaction id:2][protocol id:2 = 0][length:2][unit id:1][PDU]

``length`` counts every byte after itself, i.e. unit id + PDU.
The standard port is 502; the server here defaults to an ephemeral
port (0) so tests and demos never collide or need privileges.
"""

from __future__ import annotations

import socket
import struct
import threading
from dataclasses import dataclass

from .device import ModbusDevice
from .frames import (
    BROADCAST_UNIT_ID,
    FC_WRITE_MULTIPLE_COILS,
    FC_WRITE_MULTIPLE_REGISTERS,
    FC_WRITE_SINGLE_COIL,
    FC_WRITE_SINGLE_REGISTER,
    FrameError,
    check_exception,
    parse_read_bits_response,
    parse_read_registers_response,
    parse_write_echo,
    build_read_request,
    build_write_multiple_coils,
    build_write_multiple_registers,
    build_write_single_coil,
    build_write_single_register,
    FC_READ_COILS,
    FC_READ_DISCRETE_INPUTS,
    FC_READ_HOLDING_REGISTERS,
    FC_READ_INPUT_REGISTERS,
)

MBAP_HEADER_SIZE = 7
DEFAULT_TCP_PORT = 502


@dataclass(frozen=True)
class MbapFrame:
    transaction_id: int
    unit_id: int
    pdu: bytes


def encode_mbap(transaction_id: int, unit_id: int, pdu: bytes) -> bytes:
    """Encode one Modbus TCP frame (MBAP header + PDU)."""
    if not 0 <= transaction_id <= 0xFFFF:
        raise ValueError(f"transaction id out of range: {transaction_id}")
    if not 0 <= unit_id <= 247:
        raise ValueError(f"unit id out of range 0..247: {unit_id}")
    if not pdu:
        raise ValueError("PDU must not be empty")
    length = 1 + len(pdu)  # unit id + PDU
    return struct.pack(">HHHB", transaction_id, 0, length, unit_id) + bytes(pdu)


def decode_mbap(frame: bytes) -> MbapFrame:
    """Decode one Modbus TCP frame, validating protocol id and length."""
    if len(frame) < MBAP_HEADER_SIZE + 1:
        raise FrameError(f"MBAP frame too short: {len(frame)} byte(s)")
    transaction_id, protocol_id, length, unit_id = struct.unpack_from(
        ">HHHB", frame
    )
    if protocol_id != 0:
        raise FrameError(f"MBAP protocol id must be 0, got {protocol_id}")
    if length != len(frame) - 6:
        raise FrameError(
            f"MBAP length {length} does not match frame size {len(frame)}"
        )
    if length < 2:
        raise FrameError("MBAP length must cover unit id + at least 1 PDU byte")
    return MbapFrame(transaction_id, unit_id, bytes(frame[MBAP_HEADER_SIZE:]))


def _recv_exactly(conn: socket.socket, count: int) -> bytes | None:
    chunks = []
    remaining = count
    while remaining:
        chunk = conn.recv(remaining)
        if not chunk:
            return None
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


class ModbusTcpServer:
    """Threaded Modbus TCP server wrapping a :class:`ModbusDevice`."""

    def __init__(self, device: ModbusDevice, host: str = "127.0.0.1", port: int = 0):
        self.device = device
        self.host = host
        self._requested_port = port
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._stopping = threading.Event()

    @property
    def port(self) -> int:
        """Actual bound port (useful when constructed with port 0)."""
        if self._sock is None:
            raise RuntimeError("server not started")
        return self._sock.getsockname()[1]

    def start(self) -> "ModbusTcpServer":
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self._requested_port))
        self._sock.listen(5)
        self._sock.settimeout(0.2)
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stopping.set()
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None

    def __enter__(self) -> "ModbusTcpServer":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    def _serve(self) -> None:
        assert self._sock is not None
        while not self._stopping.is_set():
            try:
                conn, _ = self._sock.accept()
            except (socket.timeout, OSError):
                continue
            threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn: socket.socket) -> None:
        with conn:
            while not self._stopping.is_set():
                header = _recv_exactly(conn, MBAP_HEADER_SIZE)
                if header is None:
                    return
                transaction_id, protocol_id, length, unit_id = struct.unpack(
                    ">HHHB", header
                )
                if protocol_id != 0 or length < 2:
                    return  # malformed: drop the connection
                pdu = _recv_exactly(conn, length - 1)
                if pdu is None:
                    return
                response = self._dispatch(unit_id, pdu)
                if response is not None:
                    conn.sendall(encode_mbap(transaction_id, unit_id, response))

    def _dispatch(self, unit_id: int, pdu: bytes) -> bytes | None:
        if unit_id == BROADCAST_UNIT_ID:
            if pdu[0] in (
                FC_WRITE_SINGLE_COIL,
                FC_WRITE_SINGLE_REGISTER,
                FC_WRITE_MULTIPLE_COILS,
                FC_WRITE_MULTIPLE_REGISTERS,
            ):
                self.device.handle_pdu(pdu)
            return None
        if unit_id != self.device.unit_id:
            return None
        return self.device.handle_pdu(pdu)


class ModbusTcpClient:
    """Small Modbus TCP client with the same verbs as the RTU client."""

    def __init__(self, host: str = "127.0.0.1", port: int = DEFAULT_TCP_PORT,
                 unit_id: int = 1, timeout: float = 5.0):
        self.unit_id = unit_id
        self._transaction_id = 0
        self._sock = socket.create_connection((host, port), timeout=timeout)

    def close(self) -> None:
        self._sock.close()

    def __enter__(self) -> "ModbusTcpClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def execute(self, pdu: bytes) -> bytes:
        """Send one PDU, return the response PDU (exceptions raise)."""
        self._transaction_id = (self._transaction_id + 1) & 0xFFFF
        tid = self._transaction_id
        self._sock.sendall(encode_mbap(tid, self.unit_id, pdu))
        header = _recv_exactly(self._sock, MBAP_HEADER_SIZE)
        if header is None:
            raise ConnectionError("server closed the connection")
        resp_tid, protocol_id, length, unit_id = struct.unpack(">HHHB", header)
        if protocol_id != 0:
            raise FrameError(f"MBAP protocol id must be 0, got {protocol_id}")
        body = _recv_exactly(self._sock, length - 1)
        if body is None:
            raise ConnectionError("server closed the connection mid-frame")
        if resp_tid != tid:
            raise FrameError(f"transaction id mismatch: sent {tid}, got {resp_tid}")
        if unit_id != self.unit_id:
            raise FrameError(f"response from unit {unit_id}, expected {self.unit_id}")
        check_exception(body, pdu[0])
        return body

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

    def write_single_coil(self, address: int, value: bool) -> None:
        parse_write_echo(self.execute(build_write_single_coil(address, value)))

    def write_single_register(self, address: int, value: int) -> None:
        parse_write_echo(self.execute(build_write_single_register(address, value)))

    def write_multiple_coils(self, address: int, values: list[bool]) -> None:
        parse_write_echo(self.execute(build_write_multiple_coils(address, values)))

    def write_multiple_registers(self, address: int, values: list[int]) -> None:
        parse_write_echo(
            self.execute(build_write_multiple_registers(address, values))
        )
