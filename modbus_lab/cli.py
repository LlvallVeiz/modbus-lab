"""Command-line interface: ``python -m modbus_lab <command>``.

Commands: ``crc``, ``encode``, ``decode``, ``demo``, ``serve``.
"""

from __future__ import annotations

import argparse
import sys

from .client import ModbusClient
from .crc import crc16_modbus, crc_bytes
from .device import ModbusDevice
from .frames import (
    FUNCTION_NAMES,
    FrameError,
    ModbusException,
    build_read_request,
    build_write_multiple_coils,
    build_write_multiple_registers,
    build_write_single_coil,
    build_write_single_register,
    decode_rtu,
    encode_rtu,
    inter_frame_delay_seconds,
)
from .tcp import ModbusTcpServer


def _parse_hex(text: str) -> bytes:
    cleaned = text.replace(" ", "").replace(":", "").replace("-", "")
    if cleaned.lower().startswith("0x"):
        cleaned = cleaned[2:]
    if len(cleaned) % 2:
        raise ValueError("hex input must have an even number of digits")
    return bytes.fromhex(cleaned)


def _hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def cmd_crc(args: argparse.Namespace) -> int:
    data = args.ascii.encode() if args.ascii is not None else _parse_hex(args.data)
    crc = crc16_modbus(data)
    print(f"data : {_hex(data) if data else '(empty)'}")
    print(f"CRC  : 0x{crc:04X}")
    print(f"bytes: {_hex(crc_bytes(data))}  (low byte first, as appended in RTU)")
    return 0


def cmd_encode(args: argparse.Namespace) -> int:
    fc = args.fc
    if fc in (1, 2, 3, 4):
        pdu = build_read_request(fc, args.address, args.quantity)
    elif fc == 5:
        pdu = build_write_single_coil(args.address, bool(args.value))
    elif fc == 6:
        pdu = build_write_single_register(args.address, args.value)
    elif fc == 15:
        bits = [c == "1" for c in args.bits.replace(",", "").replace(" ", "")]
        if not bits:
            raise ValueError("--bits required for FC 15, e.g. --bits 10110001")
        pdu = build_write_multiple_coils(args.address, bits)
    elif fc == 16:
        values = [int(v, 0) for v in args.values.split(",") if v.strip()]
        if not values:
            raise ValueError("--values required for FC 16, e.g. --values 1,2,3")
        pdu = build_write_multiple_registers(args.address, values)
    else:
        raise ValueError(f"unsupported function code: {fc}")
    frame = encode_rtu(args.unit, pdu)
    print(f"FC {fc:02d} {FUNCTION_NAMES[fc]}")
    print(f"PDU  : {_hex(pdu)}")
    print(f"RTU  : {_hex(frame)}")
    return 0


def cmd_decode(args: argparse.Namespace) -> int:
    frame_bytes = _parse_hex(args.frame)
    frame = decode_rtu(frame_bytes)  # raises FrameError on bad CRC
    name = FUNCTION_NAMES.get(frame.function_code, "unknown / exception")
    print(f"unit : {frame.unit_id}")
    print(f"FC   : {frame.function_code:02d} ({name})")
    print(f"data : {_hex(frame.data)}")
    print(f"CRC  : OK ({_hex(frame_bytes[-2:])}, low byte first)")
    return 0


def cmd_demo(args: argparse.Namespace) -> int:
    device = ModbusDevice(unit_id=1, coils=64, discrete_inputs=64,
                          holding_registers=64, input_registers=64)
    # Pretend sensors wired to the read-only tables.
    device.discrete_inputs[0] = True
    device.input_registers[0] = 2300  # e.g. 23.00 degC x100
    client = ModbusClient(device=device, unit_id=1)

    print("== modbus-lab demo (simulated device, unit 1) ==")
    client.write_multiple_registers(0, [100, 200, 300])
    print("write holding[0..2] = [100, 200, 300]")
    print("read  holding[0..2] =", client.read_holding_registers(0, 3))

    client.write_multiple_coils(0, [True, False, True, True, False, False, False, True])
    print("write coils[0..7]   = 1 0 1 1 0 0 0 1 (packed byte 0x8D, LSB first)")
    print("read  coils[0..7]   =", [int(b) for b in client.read_coils(0, 8)])

    client.write_single_coil(8, True)
    print("write coil[8] ON (FC05 value 0xFF00); read back:", client.read_coils(8, 1))

    print("read  discrete[0]   =", client.read_discrete_inputs(0, 1))
    print("read  input[0]      =", client.read_input_registers(0, 1), "(23.00 degC x100)")

    client.write_float32(10, 3.14159, "ABCD")
    print("float32 ABCD @10    =", client.read_holding_registers(10, 2),
          "->", round(client.read_float32(10, "ABCD"), 5))
    client.write_float32(12, 3.14159, "CDAB")
    print("float32 CDAB @12    =", client.read_holding_registers(12, 2),
          "->", round(client.read_float32(12, "CDAB"), 5))

    request = encode_rtu(1, build_read_request(3, 0, 3))
    response = device.handle_rtu(request)
    print("RTU request         :", _hex(request))
    print("RTU response        :", _hex(response or b""))

    try:
        client.read_holding_registers(60, 10)  # table only has 64
    except ModbusException as exc:
        print("exception demo      :", exc)

    print(f"inter-frame delay @9600 baud: "
          f"{inter_frame_delay_seconds(9600) * 1000:.2f} ms (3.5 chars x 11 bits)")
    print(f"inter-frame delay @115200 baud: "
          f"{inter_frame_delay_seconds(115200) * 1000:.2f} ms (fixed >19200 baud)")
    return 0


def cmd_serve(args: argparse.Namespace) -> int:
    device = ModbusDevice(unit_id=args.unit)
    with ModbusTcpServer(device, host=args.host, port=args.port) as server:
        print(f"Modbus TCP server on {args.host}:{server.port} "
              f"(unit {args.unit}); Ctrl-C to stop")
        try:
            while True:
                import time
                time.sleep(3600)
        except KeyboardInterrupt:
            print("\nstopped")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="modbus-lab",
        description="Modbus RTU/TCP toolkit built from scratch (simulation).",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("crc", help="CRC-16/Modbus of hex data (or --ascii text)")
    p.add_argument("data", nargs="?", default="", help="hex bytes, e.g. 010300000002")
    p.add_argument("--ascii", help="compute CRC of this ASCII text instead")
    p.set_defaults(func=cmd_crc)

    p = sub.add_parser("encode", help="build an RTU request frame")
    p.add_argument("--unit", type=int, default=1)
    p.add_argument("--fc", type=int, required=True, help="function code 1,2,3,4,5,6,15,16")
    p.add_argument("--address", type=int, default=0)
    p.add_argument("--quantity", type=int, default=1, help="for read FCs")
    p.add_argument("--value", type=lambda v: int(v, 0), default=0,
                   help="for FC05 (0/1) and FC06")
    p.add_argument("--bits", default="", help="for FC15, e.g. 10110001")
    p.add_argument("--values", default="", help="for FC16, e.g. 100,200,300")
    p.set_defaults(func=cmd_encode)

    p = sub.add_parser("decode", help="decode + CRC-check an RTU frame (hex)")
    p.add_argument("frame", help="hex frame, e.g. '01 03 00 00 00 02 C4 0B'")
    p.set_defaults(func=cmd_decode)

    p = sub.add_parser("demo", help="run the simulated-device demo")
    p.set_defaults(func=cmd_demo)

    p = sub.add_parser("serve", help="serve Modbus TCP (default 127.0.0.1:5020)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5020)
    p.add_argument("--unit", type=int, default=1)
    p.set_defaults(func=cmd_serve)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return args.func(args)
    except (ValueError, FrameError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
