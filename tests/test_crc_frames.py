"""Tests for CRC, bit/register codecs, RTU framing, and timing."""

import unittest

from modbus_lab.crc import append_crc, check_crc, crc16_modbus, crc_bytes
from modbus_lab.frames import (
    COIL_OFF,
    COIL_ON,
    FrameError,
    build_read_request,
    build_write_multiple_coils,
    build_write_multiple_registers,
    build_write_single_coil,
    build_write_single_register,
    char_time_seconds,
    decode_registers,
    decode_rtu,
    encode_registers,
    encode_rtu,
    float32_to_registers,
    frame_time_seconds,
    int16_to_register,
    inter_char_timeout_seconds,
    inter_frame_delay_seconds,
    pack_bits,
    register_to_int16,
    registers_to_float32,
    unpack_bits,
)


class TestCrc(unittest.TestCase):
    def test_check_value_123456789(self):
        # The canonical CRC-16/Modbus check value.
        self.assertEqual(crc16_modbus(b"123456789"), 0x4B37)

    def test_crc_bytes_low_first(self):
        self.assertEqual(crc_bytes(b"123456789"), bytes([0x37, 0x4B]))

    def test_append_and_check(self):
        frame = append_crc(bytes.fromhex("010300000002"))
        # Well-known example frame from Modbus documentation.
        self.assertEqual(frame, bytes.fromhex("010300000002C40B"))
        self.assertTrue(check_crc(frame))

    def test_check_crc_rejects_corruption(self):
        frame = bytearray(append_crc(b"\x01\x03\x00\x00"))
        frame[2] ^= 0xFF
        self.assertFalse(check_crc(bytes(frame)))

    def test_check_crc_short(self):
        self.assertFalse(check_crc(b""))
        self.assertFalse(check_crc(b"\x01"))

    def test_crc_of_complete_frame_is_zero(self):
        self.assertEqual(crc16_modbus(append_crc(b"\x01\x03\x00\x00\x00\x02")), 0)


class TestBitPacking(unittest.TestCase):
    def test_lsb_first_known_byte(self):
        # Coil 0 is the LSB: 1,0,1,1,0,0,0,1 -> 0b10001101 = 0x8D.
        bits = [True, False, True, True, False, False, False, True]
        self.assertEqual(pack_bits(bits), bytes([0x8D]))

    def test_first_coil_is_lsb_not_msb(self):
        self.assertEqual(pack_bits([True] + [False] * 7), bytes([0x01]))
        self.assertEqual(pack_bits([False] * 7 + [True]), bytes([0x80]))

    def test_nine_bits_two_bytes(self):
        bits = [True] * 9
        self.assertEqual(pack_bits(bits), bytes([0xFF, 0x01]))

    def test_round_trip(self):
        bits = [i % 3 == 0 for i in range(37)]
        self.assertEqual(unpack_bits(pack_bits(bits), len(bits)), bits)

    def test_unpack_too_many(self):
        with self.assertRaises(FrameError):
            unpack_bits(b"\xFF", 9)


class TestRegisterCodecs(unittest.TestCase):
    def test_big_endian(self):
        self.assertEqual(encode_registers([0x1234, 0x00FF]), bytes.fromhex("123400FF"))
        self.assertEqual(decode_registers(bytes.fromhex("123400FF")), [0x1234, 0x00FF])

    def test_odd_length_rejected(self):
        with self.assertRaises(FrameError):
            decode_registers(b"\x00")

    def test_int16(self):
        self.assertEqual(int16_to_register(-1), 0xFFFF)
        self.assertEqual(int16_to_register(-32768), 0x8000)
        self.assertEqual(register_to_int16(0xFFFF), -1)
        self.assertEqual(register_to_int16(0x7FFF), 32767)
        with self.assertRaises(ValueError):
            int16_to_register(32768)

    def test_float32_abcd_known_registers(self):
        # 1.0f = 0x3F800000 -> registers [0x3F80, 0x0000] in ABCD order.
        self.assertEqual(float32_to_registers(1.0, "ABCD"), [0x3F80, 0x0000])
        self.assertEqual(registers_to_float32([0x3F80, 0x0000], "ABCD"), 1.0)

    def test_float32_cdab_swaps_words(self):
        self.assertEqual(float32_to_registers(1.0, "CDAB"), [0x0000, 0x3F80])
        self.assertEqual(registers_to_float32([0x0000, 0x3F80], "CDAB"), 1.0)

    def test_float32_round_trips(self):
        for order in ("ABCD", "CDAB"):
            for value in (3.14159, -273.15, 0.0, 123456.0):
                regs = float32_to_registers(value, order)
                self.assertAlmostEqual(
                    registers_to_float32(regs, order), value, places=3
                )

    def test_float32_bad_order(self):
        with self.assertRaises(ValueError):
            float32_to_registers(1.0, "BADC")


class TestPduBuilders(unittest.TestCase):
    def test_read_request_layout(self):
        self.assertEqual(build_read_request(3, 0x006B, 3),
                         bytes.fromhex("03006B0003"))

    def test_write_single_coil_on_off_values(self):
        self.assertEqual(COIL_ON, 0xFF00)
        self.assertEqual(COIL_OFF, 0x0000)
        self.assertEqual(build_write_single_coil(0x00AC, True),
                         bytes.fromhex("0500ACFF00"))
        self.assertEqual(build_write_single_coil(0x00AC, False),
                         bytes.fromhex("0500AC0000"))

    def test_write_single_register(self):
        self.assertEqual(build_write_single_register(1, 0x0003),
                         bytes.fromhex("0600010003"))

    def test_write_multiple_coils_layout(self):
        pdu = build_write_multiple_coils(0x0013, [True] * 10)
        # fc, addr, qty=10, byte count=2, packed FF 03
        self.assertEqual(pdu, bytes.fromhex("0F0013000A02FF03"))

    def test_write_multiple_registers_layout(self):
        pdu = build_write_multiple_registers(1, [0x000A, 0x0102])
        self.assertEqual(pdu, bytes.fromhex("100001000204000A0102"))


class TestRtuFraming(unittest.TestCase):
    def test_round_trip(self):
        frame = encode_rtu(17, build_read_request(4, 8, 1))
        decoded = decode_rtu(frame)
        self.assertEqual(decoded.unit_id, 17)
        self.assertEqual(decoded.function_code, 4)
        self.assertEqual(decoded.data, bytes.fromhex("00080001"))

    def test_crc_low_byte_first_in_frame(self):
        frame = encode_rtu(1, build_read_request(3, 0, 2))
        self.assertEqual(frame, bytes.fromhex("010300000002C40B"))
        crc = crc16_modbus(frame[:-2])
        self.assertEqual(frame[-2], crc & 0xFF)
        self.assertEqual(frame[-1], crc >> 8)

    def test_bad_crc_rejected(self):
        frame = bytearray(encode_rtu(1, build_read_request(3, 0, 2)))
        frame[-1] ^= 0x01
        with self.assertRaises(FrameError):
            decode_rtu(bytes(frame))

    def test_short_frame_rejected(self):
        for bad in (b"", b"\x01", b"\x01\x03\x00"):
            with self.assertRaises(FrameError):
                decode_rtu(bad)

    def test_unit_id_range(self):
        with self.assertRaises(ValueError):
            encode_rtu(248, b"\x03\x00\x00\x00\x01")


class TestTiming(unittest.TestCase):
    def test_char_time_11_bits(self):
        self.assertAlmostEqual(char_time_seconds(9600), 11 / 9600)

    def test_inter_frame_9600(self):
        # 3.5 chars x 11 bits / 9600 baud = 4.0104... ms
        self.assertAlmostEqual(inter_frame_delay_seconds(9600),
                               3.5 * 11 / 9600, places=9)
        self.assertAlmostEqual(inter_frame_delay_seconds(9600) * 1000,
                               4.01, places=2)

    def test_inter_frame_19200_boundary_computed(self):
        self.assertAlmostEqual(inter_frame_delay_seconds(19200),
                               3.5 * 11 / 19200, places=9)

    def test_inter_frame_above_19200_fixed_1_75ms(self):
        self.assertEqual(inter_frame_delay_seconds(38400), 0.00175)
        self.assertEqual(inter_frame_delay_seconds(115200), 0.00175)

    def test_inter_char_timeout(self):
        self.assertAlmostEqual(inter_char_timeout_seconds(9600),
                               1.5 * 11 / 9600, places=9)
        self.assertEqual(inter_char_timeout_seconds(115200), 0.00075)

    def test_frame_time(self):
        self.assertAlmostEqual(frame_time_seconds(9600, 8), 8 * 11 / 9600)

    def test_bad_baud(self):
        with self.assertRaises(ValueError):
            inter_frame_delay_seconds(0)


if __name__ == "__main__":
    unittest.main()
