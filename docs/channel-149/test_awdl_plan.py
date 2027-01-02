#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Tests of awdl_plan.py on frames made up here. Run: python3 docs/channel-149/test_awdl_plan.py"""
import os
import struct
import subprocess
import sys
import tempfile
import unittest

import awdl_plan as plan

PHONE, MAC = bytes.fromhex('020000000001'), bytes.fromhex('020000000002')
IDLE = [44, 44, 149, 0, 0, 0, 0, 0, 6, 44, 44, 0, 0, 0, 0, 0]
MOVED = [149, 149, 149, 149, 0, 0, 0, 0, 6, 149, 149, 0, 0, 0, 0, 0]


def tlv(tag, value):
    return struct.pack('<BH', tag, len(value)) + value


def sequence(channels):
    return tlv(18, bytes([15, 3, 0, 3, 255, 255]) + b''.join(bytes([c, 128 if c else 0]) for c in channels) + bytes(3))


def state(flags=0x0301, country=b'DE\0', social=7, infra=104):
    return tlv(12, struct.pack('<H', flags) + country + struct.pack('<H', social) + bytes(6) + struct.pack('<H', infra))


def tap(frame, mhz, flags=0):
    return struct.pack('<BBHIBBHH', 0, 0, 14, 0b1010, flags, 0, mhz, 0) + frame


def action(source, *fields):
    return b'\xd0\0\0\0' + b'\xff' * 6 + source + plan.AWDL_BSSID + bytes(2) + \
        b'\x7f\x00\x17\xf2\x08\x10\x00\x00' + bytes(8) + b''.join(fields)


def data(source, to, size=100):
    return b'\x88\0\0\0' + to + source + plan.AWDL_BSSID + bytes(4) + bytes(size)


def pcap(records):
    out = struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 127)
    for when, packet in records:
        out += struct.pack('<IIII', int(when), round(when % 1 * 1e6), len(packet), len(packet)) + packet
    return out


def pcapng(records):
    def block(kind, body):
        body += bytes(-len(body) % 4)
        return struct.pack('<II', kind, len(body) + 12) + body + struct.pack('<I', len(body) + 12)
    out = block(0x0a0d0d0a, struct.pack('<IHHq', 0x1a2b3c4d, 1, 0, -1)) + block(1, struct.pack('<HHI', 127, 0, 0))
    for when, packet in records:
        ticks = round(when * 1e6)
        out += block(6, struct.pack('<IIIII', 0, ticks >> 32, ticks & 0xffffffff, len(packet), len(packet)) + packet)
    return out


class Fields(unittest.TestCase):
    def test_sequence_encodings(self):
        with_class = sequence(IDLE)[3:]
        self.assertEqual(plan.slots(with_class), tuple(IDLE))
        older = {44: b'\x1d\x2e', 149: b'\x1d\x97', 6: b'\x2b\x06', 0: b'\0\0'}
        self.assertEqual(plan.slots(bytes([15, 1, 0, 3, 255, 255]) + b''.join(older[c] for c in IDLE)), tuple(IDLE))
        self.assertEqual(plan.slots(bytes([15, 0, 0, 3, 255, 255]) + bytes(IDLE)), tuple(IDLE))
        self.assertIsNone(plan.slots(with_class[:20]))

    def test_state(self):
        self.assertEqual(plan.data_path(state()[3:]), (0x0301, 'DE', (6, 44, 149), 104))
        self.assertEqual(plan.data_path(state(social=5)[3:])[2], (6, 149))
        self.assertEqual(plan.data_path(state(social=44)[3:])[2], (44,))
        self.assertEqual(plan.data_path(struct.pack('<H', 0x2000)), (0x2000, None, None, None))

    def test_preferred(self):
        value = bytes.fromhex('0100000068800195800000000000')
        self.assertEqual(plan.preferred(value), (104, (149,)))
        self.assertIsNone(plan.preferred(value[:8]))

    def test_radiotap(self):
        frame = data(PHONE, MAC)
        self.assertEqual(plan.radiotap(tap(frame, 5745)), (frame, 149))
        self.assertEqual(plan.radiotap(tap(frame + b'crc!', 2437, 0x10)), (frame, 6))
        self.assertIsNone(plan.radiotap(tap(frame, 5745, 0x40)))
        # A time stamp before the channel, and a second word of present bits.
        head = struct.pack('<BBHIII', 0, 0, 30, 0x8000000b, 0, 0) + bytes(8) + struct.pack('<BBHH', 0, 0, 5220, 0)
        self.assertEqual(plan.radiotap(head + frame), (frame, 44))


class Report(unittest.TestCase):
    def run_tool(self, write, *more):
        records = [(1000 + i, tap(action(PHONE, state(), sequence(IDLE)), 2437)) for i in range(4)]
        records += [(1010 + i, tap(action(PHONE, state(flags=0x2301), sequence(MOVED)), 2437)) for i in range(4)]
        on149 = [(1012, tap(data(PHONE, MAC), 5745)), (1013, tap(data(MAC, PHONE), 5745))]
        with tempfile.TemporaryDirectory() as folder:
            paths = []
            for name, rows in (('6', records), ('149', on149)):
                paths.append(os.path.join(folder, name))
                with open(paths[-1], 'wb') as f:
                    f.write(write(rows))
            marks = os.path.join(folder, 'marks')
            with open(marks, 'w') as f:
                f.write('1000 control\n1010.0 alias on\n')
            tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'awdl_plan.py')
            return subprocess.run([sys.executable, tool, *(['--marks', marks] if not more else more), *paths],
                                  capture_output=True, text=True, check=True).stdout

    def test_both_formats_and_marks(self):
        text = self.run_tool(pcap)
        self.assertEqual(text, self.run_tool(pcapng))
        self.assertRegex(text, r'control +4 +1\.0 +4\.0 +1\.0 +0\.0  2 ')
        self.assertRegex(text, r'alias on +4 +6\.0 +0\.0 +1\.0 +0\.0  0,1,2,3,9,10 ')
        self.assertRegex(text, r'alias on +D1 -> D2 +on 149 +1 frames')
        self.assertIn('REAL-TIME', text)

    def test_no_address(self):
        text = self.run_tool(pcap, '--bin', '10').lower()
        self.assertRegex(text, r'0-10 s +4 ')
        for address in (PHONE, MAC):
            self.assertNotIn(address.hex(), text)
            self.assertNotIn(address.hex(':'), text)


if __name__ == '__main__':
    unittest.main()
