# modbus-lab

A Modbus protocol toolkit built from scratch in pure Python 3.12
(standard library only). It implements the wire protocol itself —
CRC, RTU framing, PDUs, exception responses, the four-table data
model, and Modbus TCP (MBAP) — plus a simulated device and client so
everything runs and is testable in-process, with no serial hardware
or network needed. An optional loopback TCP server/client pair is
included.

## Quick start

```bash
python3 -m modbus_lab demo
python3 -m unittest discover -s tests -v
```

```python
from modbus_lab import ModbusClient, ModbusDevice

device = ModbusDevice(unit_id=1)          # simulated server
client = ModbusClient(device=device)      # in-process RTU transport

client.write_multiple_registers(0, [100, 200, 300])
print(client.read_holding_registers(0, 3))   # [100, 200, 300]

client.write_float32(10, 3.14159, "ABCD")    # or "CDAB" word order
print(client.read_float32(10, "ABCD"))       # 3.141590118408203
```

## CLI

```bash
python3 -m modbus_lab crc --ascii 123456789        # CRC 0x4B37 (check value)
python3 -m modbus_lab crc 010300000002             # hex input
python3 -m modbus_lab encode --unit 1 --fc 3 --address 0 --quantity 2
#   RTU  : 01 03 00 00 00 02 C4 0B
python3 -m modbus_lab encode --fc 16 --address 1 --values 10,258
python3 -m modbus_lab encode --fc 15 --address 0 --bits 10110001
python3 -m modbus_lab decode "01 03 00 00 00 02 C4 0B"
python3 -m modbus_lab demo
python3 -m modbus_lab serve --port 5020            # Modbus TCP server
```

## Protocol notes

### Data model

Modbus exposes four tables; wire addresses are 0-based offsets.

| Table             | Access     | Element     | Function codes |
|-------------------|------------|-------------|----------------|
| Coils             | read/write | 1 bit       | 01 / 05, 15    |
| Discrete inputs   | read-only  | 1 bit       | 02             |
| Holding registers | read/write | 16-bit word | 03 / 06, 16    |
| Input registers   | read-only  | 16-bit word | 04             |

### Function codes

| FC | Name                     | Request PDU                                   | Quantity limit |
|----|--------------------------|-----------------------------------------------|----------------|
| 01 | Read Coils               | fc, address, quantity                         | 1–2000 bits    |
| 02 | Read Discrete Inputs     | fc, address, quantity                         | 1–2000 bits    |
| 03 | Read Holding Registers   | fc, address, quantity                         | 1–125 regs     |
| 04 | Read Input Registers     | fc, address, quantity                         | 1–125 regs     |
| 05 | Write Single Coil        | fc, address, `0xFF00` on / `0x0000` off       | —              |
| 06 | Write Single Register    | fc, address, value                            | —              |
| 15 | Write Multiple Coils     | fc, address, quantity, byte count, packed bits| 1–1968 bits    |
| 16 | Write Multiple Registers | fc, address, quantity, byte count, values     | 1–123 regs     |

All 16-bit fields are big-endian. Bits are packed **LSB first**:
coil *i* is bit `i % 8` of byte `i // 8`, so coils
`1 0 1 1 0 0 0 1` pack to the single byte `0x8D`.

Register values are unsigned 16-bit; helpers convert signed int16
(two's complement) and IEEE-754 float32 across two registers in both
common word orders: `ABCD` (most significant word first, e.g. `1.0`
→ `[0x3F80, 0x0000]`) and `CDAB` (words swapped → `[0x0000, 0x3F80]`).

### RTU framing and CRC

```
[unit id][function code][data ...][CRC low][CRC high]
```

The checksum is CRC-16/Modbus: reflected polynomial `0xA001`
(poly `0x8005`), initial value `0xFFFF`, no final XOR. Its check
value — CRC of ASCII `"123456789"` — is `0x4B37`. Unusually, the CRC
is appended **low byte first**, opposite to every other field.
Example: read 2 holding registers from unit 1 at address 0 is the
frame `01 03 00 00 00 02 C4 0B`.

Frames for another unit id are ignored (silence on the bus), as are
bad-CRC frames. Broadcast writes (unit id 0) are executed but never
answered; broadcast reads are ignored.

### Serial timing

RTU frames are delimited by silence: at least **3.5 character
times** between frames, at most 1.5 character times between
characters inside a frame. One character is 11 bits (start + 8 data
+ parity + stop), so at 9600 baud the inter-frame delay is
3.5 × 11 / 9600 ≈ **4.01 ms**. Above 19200 baud the spec fixes the
values at 1.75 ms / 0.75 ms instead of computing them.
`inter_frame_delay_seconds(baud)` implements both rules.

### Exception responses

Errors return `[function | 0x80][exception code]`:

| Code | Meaning              | Raised here when…                          |
|------|----------------------|--------------------------------------------|
| 01   | Illegal Function     | function code not implemented              |
| 02   | Illegal Data Address | address + quantity beyond the table size   |
| 03   | Illegal Data Value   | quantity 0 or over the limit, bad FC05 value, bad byte count |
| 04   | Server Failure       | (defined; not generated by the simulator)  |

The client raises `ModbusException` carrying the function and
exception codes.

### Modbus TCP

TCP replaces unit-id + CRC with a 7-byte MBAP header; the PDU is
identical:

```
[transaction id:2][protocol id:2 = 0][length:2][unit id:1][PDU]
```

`length` counts unit id + PDU. Example: the read above as TCP is
`00 01 00 00 00 06 01 03 00 00 00 02`. The standard port is 502;
`ModbusTcpServer` defaults to an ephemeral port (0) and
`ModbusTcpClient` mirrors the RTU client's verbs.

## Project layout

```
modbus_lab/
  crc.py      CRC-16/Modbus (table-driven)
  frames.py   PDU builders/parsers, bit & register codecs, RTU, timing
  device.py   simulated server: 4 tables, exceptions, broadcast rules
  client.py   client API over an in-process RTU transport
  tcp.py      MBAP encode/decode, threaded TCP server + client
  cli.py      crc / encode / decode / demo / serve
tests/        unittest suite (CRC check value, per-FC round-trips,
              exceptions, broadcast, MBAP, TCP loopback, CLI smoke)
```

## Tests

```bash
python3 -m unittest discover -s tests -v
```
