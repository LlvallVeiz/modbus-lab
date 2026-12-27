"""Tests for MBAP framing, TCP loopback round-trip, and the CLI."""

import io
import unittest
from contextlib import redirect_stderr, redirect_stdout

from modbus_lab.cli import main
from modbus_lab.device import ModbusDevice
from modbus_lab.frames import FrameError, ModbusException, build_read_request
from modbus_lab.tcp import (
    ModbusTcpClient,
    ModbusTcpServer,
    decode_mbap,
    encode_mbap,
)


class TestMbap(unittest.TestCase):
    def test_encode_layout(self):
        frame = encode_mbap(0x0001, 1, build_read_request(3, 0, 2))
        # tid=0001, pid=0000, length=0006 (unit+5-byte PDU), unit=01, PDU
        self.assertEqual(frame, bytes.fromhex("000100000006010300000002"))

    def test_round_trip(self):
        pdu = build_read_request(4, 8, 1)
        decoded = decode_mbap(encode_mbap(0xABCD, 17, pdu))
        self.assertEqual(decoded.transaction_id, 0xABCD)
        self.assertEqual(decoded.unit_id, 17)
        self.assertEqual(decoded.pdu, pdu)

    def test_length_validation(self):
        frame = bytearray(encode_mbap(1, 1, build_read_request(3, 0, 2)))
        frame[5] = 0x09  # lie about the length
        with self.assertRaises(FrameError):
            decode_mbap(bytes(frame))

    def test_protocol_id_must_be_zero(self):
        frame = bytearray(encode_mbap(1, 1, build_read_request(3, 0, 2)))
        frame[3] = 0x01
        with self.assertRaises(FrameError):
            decode_mbap(bytes(frame))

    def test_truncated_frame(self):
        with self.assertRaises(FrameError):
            decode_mbap(b"\x00\x01\x00")


class TestTcpLoopback(unittest.TestCase):
    def setUp(self):
        self.device = ModbusDevice(
            unit_id=1, coils=64, discrete_inputs=64,
            holding_registers=64, input_registers=64,
        )
        self.server = ModbusTcpServer(self.device, port=0).start()
        self.client = ModbusTcpClient(port=self.server.port, unit_id=1)

    def tearDown(self):
        self.client.close()
        self.server.stop()

    def test_ephemeral_port_assigned(self):
        self.assertGreater(self.server.port, 0)

    def test_register_round_trip(self):
        self.client.write_multiple_registers(0, [100, 200, 300])
        self.assertEqual(self.client.read_holding_registers(0, 3),
                         [100, 200, 300])
        self.client.write_single_register(5, 999)
        self.assertEqual(self.device.holding_registers[5], 999)

    def test_coil_round_trip(self):
        self.client.write_multiple_coils(0, [True, False, True])
        self.assertEqual(self.client.read_coils(0, 3), [True, False, True])
        self.client.write_single_coil(9, True)
        self.assertTrue(self.device.coils[9])

    def test_read_only_tables(self):
        self.device.input_registers[0] = 2300
        self.device.discrete_inputs[0] = True
        self.assertEqual(self.client.read_input_registers(0, 1), [2300])
        self.assertEqual(self.client.read_discrete_inputs(0, 1), [True])

    def test_exception_over_tcp(self):
        with self.assertRaises(ModbusException) as ctx:
            self.client.read_holding_registers(60, 10)
        self.assertEqual(ctx.exception.exception_code, 2)

    def test_many_sequential_requests(self):
        for i in range(20):
            self.client.write_single_register(0, i)
            self.assertEqual(self.client.read_holding_registers(0, 1), [i])


def run_cli(argv):
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        code = main(argv)
    return code, out.getvalue(), err.getvalue()


class TestCli(unittest.TestCase):
    def test_crc_ascii_check_value(self):
        code, out, _ = run_cli(["crc", "--ascii", "123456789"])
        self.assertEqual(code, 0)
        self.assertIn("0x4B37", out)

    def test_crc_hex(self):
        code, out, _ = run_cli(["crc", "010300000002"])
        self.assertEqual(code, 0)
        self.assertIn("C4 0B", out)

    def test_encode(self):
        code, out, _ = run_cli(
            ["encode", "--unit", "1", "--fc", "3",
             "--address", "0", "--quantity", "2"])
        self.assertEqual(code, 0)
        self.assertIn("01 03 00 00 00 02 C4 0B", out)

    def test_encode_write_multiple_registers(self):
        code, out, _ = run_cli(
            ["encode", "--fc", "16", "--address", "1", "--values", "10,258"])
        self.assertEqual(code, 0)
        self.assertIn("10 00 01 00 02 04 00 0A 01 02", out)

    def test_decode(self):
        code, out, _ = run_cli(["decode", "01 03 00 00 00 02 C4 0B"])
        self.assertEqual(code, 0)
        self.assertIn("Read Holding Registers", out)
        self.assertIn("CRC  : OK", out)

    def test_decode_bad_crc_exits_nonzero(self):
        code, _, err = run_cli(["decode", "01 03 00 00 00 02 C4 0C"])
        self.assertEqual(code, 1)
        self.assertIn("CRC mismatch", err)

    def test_demo(self):
        code, out, _ = run_cli(["demo"])
        self.assertEqual(code, 0)
        self.assertIn("read  holding[0..2] = [100, 200, 300]", out)
        self.assertIn("exception demo", out)
        self.assertIn("4.01 ms", out)


if __name__ == "__main__":
    unittest.main()
