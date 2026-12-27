"""Tests for the simulated device, client API, exceptions, broadcast."""

import unittest

from modbus_lab.client import ModbusClient, NoResponseError
from modbus_lab.device import ModbusDevice
from modbus_lab.frames import (
    ModbusException,
    build_read_request,
    build_write_multiple_coils,
    build_write_single_coil,
    build_write_single_register,
    decode_rtu,
    encode_rtu,
)


def make_client(**sizes):
    device = ModbusDevice(unit_id=1, **sizes)
    return device, ModbusClient(device=device, unit_id=1)


class TestRoundTripsPerFunctionCode(unittest.TestCase):
    def setUp(self):
        self.device, self.client = make_client(
            coils=64, discrete_inputs=64,
            holding_registers=64, input_registers=64,
        )

    def test_fc01_read_coils(self):
        self.device.coils[0:4] = [True, False, True, True]
        self.assertEqual(self.client.read_coils(0, 4),
                         [True, False, True, True])

    def test_fc02_read_discrete_inputs(self):
        self.device.discrete_inputs[5] = True
        self.assertEqual(self.client.read_discrete_inputs(4, 3),
                         [False, True, False])

    def test_fc03_read_holding_registers(self):
        self.device.holding_registers[10:13] = [0x1234, 0, 65535]
        self.assertEqual(self.client.read_holding_registers(10, 3),
                         [0x1234, 0, 65535])

    def test_fc04_read_input_registers(self):
        self.device.input_registers[0] = 2300
        self.assertEqual(self.client.read_input_registers(0, 1), [2300])

    def test_fc05_write_single_coil(self):
        self.client.write_single_coil(7, True)
        self.assertTrue(self.device.coils[7])
        self.client.write_single_coil(7, False)
        self.assertFalse(self.device.coils[7])

    def test_fc06_write_single_register(self):
        self.client.write_single_register(3, 0xBEEF)
        self.assertEqual(self.device.holding_registers[3], 0xBEEF)

    def test_fc15_write_multiple_coils(self):
        values = [True, False] * 6  # 12 coils, crosses a byte boundary
        self.client.write_multiple_coils(4, values)
        self.assertEqual(self.device.coils[4:16], values)
        self.assertEqual(self.client.read_coils(4, 12), values)

    def test_fc16_write_multiple_registers(self):
        self.client.write_multiple_registers(20, [1, 2, 3, 4000])
        self.assertEqual(self.client.read_holding_registers(20, 4),
                         [1, 2, 3, 4000])

    def test_float32_over_the_wire_both_orders(self):
        for order, addr in (("ABCD", 30), ("CDAB", 32)):
            self.client.write_float32(addr, -12.5, order)
            self.assertAlmostEqual(self.client.read_float32(addr, order), -12.5)


class TestExceptions(unittest.TestCase):
    def setUp(self):
        self.device, self.client = make_client(
            coils=16, discrete_inputs=16,
            holding_registers=16, input_registers=16,
        )

    def assert_exception(self, code, fn, *args):
        with self.assertRaises(ModbusException) as ctx:
            fn(*args)
        self.assertEqual(ctx.exception.exception_code, code)

    def test_illegal_data_address_read_past_end(self):
        self.assert_exception(2, self.client.read_holding_registers, 14, 4)

    def test_illegal_data_address_write_past_end(self):
        self.assert_exception(2, self.client.write_single_register, 16, 1)
        self.assert_exception(2, self.client.write_multiple_coils, 15,
                              [True, True])

    def test_illegal_data_value_quantity_zero(self):
        self.assert_exception(3, self.client.read_coils, 0, 0)
        self.assert_exception(3, self.client.read_holding_registers, 0, 0)

    def test_illegal_data_value_read_bits_over_2000(self):
        self.assert_exception(3, self.client.read_coils, 0, 2001)

    def test_illegal_data_value_read_registers_over_125(self):
        self.assert_exception(3, self.client.read_holding_registers, 0, 126)

    def test_illegal_data_value_write_coils_over_1968(self):
        self.assert_exception(3, self.client.write_multiple_coils, 0,
                              [False] * 1969)

    def test_illegal_data_value_write_registers_over_123(self):
        self.assert_exception(3, self.client.write_multiple_registers, 0,
                              [0] * 124)

    def test_illegal_function(self):
        # FC 07 (Read Exception Status) is not implemented by the device.
        with self.assertRaises(ModbusException) as ctx:
            self.client.execute(bytes([0x07]))
        self.assertEqual(ctx.exception.exception_code, 1)
        self.assertEqual(ctx.exception.function_code, 0x07)

    def test_exception_pdu_wire_format(self):
        response = self.device.handle_pdu(build_read_request(3, 100, 1))
        self.assertEqual(response, bytes([0x83, 0x02]))  # fc|0x80, code 02

    def test_fc05_bad_value_is_illegal_data_value(self):
        # Only 0xFF00 / 0x0000 are legal for Write Single Coil.
        pdu = bytes.fromhex("0500011234")
        self.assertEqual(self.device.handle_pdu(pdu), bytes([0x85, 0x03]))

    def test_quantity_limits_at_boundary_are_legal(self):
        big = ModbusDevice(unit_id=1, coils=2000, holding_registers=200)
        client = ModbusClient(device=big, unit_id=1)
        self.assertEqual(len(client.read_coils(0, 2000)), 2000)
        self.assertEqual(len(client.read_holding_registers(0, 125)), 125)
        client.write_multiple_coils(0, [True] * 1968)
        client.write_multiple_registers(0, [7] * 123)


class TestUnitFilteringAndBroadcast(unittest.TestCase):
    def setUp(self):
        self.device, self.client = make_client(coils=16, holding_registers=16)

    def test_wrong_unit_id_ignored(self):
        frame = encode_rtu(9, build_read_request(3, 0, 1))
        self.assertIsNone(self.device.handle_rtu(frame))

    def test_wrong_unit_client_times_out(self):
        client = ModbusClient(device=self.device, unit_id=9)
        with self.assertRaises(NoResponseError):
            client.read_holding_registers(0, 1)

    def test_broadcast_write_executed_no_response(self):
        frame = encode_rtu(0, build_write_single_register(2, 4242))
        self.assertIsNone(self.device.handle_rtu(frame))
        self.assertEqual(self.device.holding_registers[2], 4242)

    def test_broadcast_coils_via_client(self):
        self.client.broadcast(build_write_multiple_coils(0, [True, True]))
        self.assertEqual(self.device.coils[0:2], [True, True])

    def test_broadcast_read_ignored(self):
        frame = encode_rtu(0, build_read_request(3, 0, 1))
        self.assertIsNone(self.device.handle_rtu(frame))

    def test_bad_crc_frame_silently_dropped(self):
        frame = bytearray(encode_rtu(1, build_write_single_coil(0, True)))
        frame[-1] ^= 0xFF
        self.assertIsNone(self.device.handle_rtu(bytes(frame)))
        self.assertFalse(self.device.coils[0])  # not executed

    def test_response_carries_unit_and_valid_crc(self):
        response = self.device.handle_rtu(
            encode_rtu(1, build_read_request(3, 0, 2)))
        decoded = decode_rtu(response)  # raises if CRC bad
        self.assertEqual(decoded.unit_id, 1)
        self.assertEqual(decoded.pdu, bytes.fromhex("030400000000"))


if __name__ == "__main__":
    unittest.main()
