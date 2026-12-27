"""modbus-lab: a Modbus RTU/TCP protocol toolkit built from scratch."""

from .client import ModbusClient, NoResponseError
from .crc import append_crc, check_crc, crc16_modbus, crc_bytes
from .device import ModbusDevice
from .frames import (
    FrameError,
    ModbusException,
    RtuFrame,
    decode_rtu,
    encode_rtu,
    float32_to_registers,
    inter_frame_delay_seconds,
    pack_bits,
    registers_to_float32,
    unpack_bits,
)
from .tcp import MbapFrame, ModbusTcpClient, ModbusTcpServer, decode_mbap, encode_mbap

__version__ = "0.1.0"

__all__ = [
    "FrameError",
    "MbapFrame",
    "ModbusClient",
    "ModbusDevice",
    "ModbusException",
    "ModbusTcpClient",
    "ModbusTcpServer",
    "NoResponseError",
    "RtuFrame",
    "append_crc",
    "check_crc",
    "crc16_modbus",
    "crc_bytes",
    "decode_mbap",
    "decode_rtu",
    "encode_mbap",
    "encode_rtu",
    "float32_to_registers",
    "inter_frame_delay_seconds",
    "pack_bits",
    "registers_to_float32",
    "unpack_bits",
]
