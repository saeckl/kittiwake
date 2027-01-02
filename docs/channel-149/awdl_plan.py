#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""What AWDL devices announce about their channels, from monitor-mode captures.

Usage: awdl_plan.py [--marks FILE] [--bin SECONDS] CAPTURE [CAPTURE ...]

Give all captures of one run together (for example the sniffers on 6, 44 and 149): a
device then has the same label in all of them. Reads pcap and pcapng with radiotap
headers. FILE holds one mark per line: seconds since 1970, a space, a name. Without
marks the run is cut into pieces of SECONDS (default 30).

Prints, per device: what its Data Path State (TLV 12) and Preferred Channels (TLV 33)
say; in how many of its 16 slots it names each channel; and how many direct data frames
were seen on which channel. Devices are D1, D2, ... in the order they were first heard.
No address, device name, network name or payload is printed.
"""
import argparse
import collections
import struct
import sys

AWDL_ACTION = b'\x7f\x00\x17\xf2\x08'
AWDL_BSSID = bytes.fromhex('002500ff9473')
RADIOTAP = 127
SEQUENCE, DATA_PATH, EXTENDED, PREFERRED = 18, 12, 32, 33

# Names of the flag bits as in Wireshark's AWDL dissector. What a receiver does with a
# bit is not documented anywhere; that is what the trials are for.
FLAGS = {0x0001: 'infra', 0x0002: 'infra-addr', 0x0004: 'awdl-addr', 0x0008: 'rsdb',
         0x0010: 'umi', 0x0020: 'dual-band', 0x0040: 'airplay-sink',
         0x0080: 'FOLLOW-SEQUENCE', 0x0100: 'country', 0x0200: 'social-map',
         0x0400: 'airplay-solo', 0x0800: 'umi-support', 0x1000: 'unicast-options',
         0x2000: 'REAL-TIME', 0x4000: 'rangeable', 0x8000: 'extended'}
SOCIAL = ((1, 6), (2, 44), (4, 149))
# The second octet of an entry in the older encoding, where it is not the primary channel.
OLDER = {0x2e: 44, 0x97: 149}


def u16(b, at):
    return struct.unpack_from('<H', b, at)[0]


def read_pcap(data):
    magic = data[:4]
    forms = {b'\xd4\xc3\xb2\xa1': ('<', 1e6), b'\xa1\xb2\xc3\xd4': ('>', 1e6),
             b'\x4d\x3c\xb2\xa1': ('<', 1e9), b'\xa1\xb2\x3c\x4d': ('>', 1e9)}
    order, unit = forms[magic]
    if struct.unpack_from(order + 'I', data, 20)[0] & 0xffff != RADIOTAP:
        raise ValueError('no radiotap headers; capture in monitor mode')
    at = 24
    while at + 16 <= len(data):
        sec, sub, size, _ = struct.unpack_from(order + 'IIII', data, at)
        at += 16
        if at + size > len(data):
            return  # cut off while it was written
        yield sec + sub / unit, data[at:at + size]
        at += size


def read_pcapng(data):
    at, order, links = 0, '<', []
    while at + 12 <= len(data):
        if data[at:at + 4] == b'\x0a\x0d\x0d\x0a':
            order = '<' if data[at + 8:at + 12] == b'\x4d\x3c\x2b\x1a' else '>'
            links = []
        kind, size = struct.unpack_from(order + 'II', data, at)
        if size < 12 or at + size > len(data):
            return
        body = data[at + 8:at + size - 4]
        if kind == 1:
            unit, option = 1e6, 8
            while option + 4 <= len(body):
                code, length = struct.unpack_from(order + 'HH', body, option)
                if code == 0:
                    break
                if code == 9 and length == 1:
                    value = body[option + 4]
                    unit = 2.0 ** (value & 127) if value & 128 else 10.0 ** value
                option += 4 + (length + 3 & ~3)
            links.append((struct.unpack_from(order + 'H', body)[0], unit))
        elif kind == 6:
            interface, high, low, length = struct.unpack_from(order + 'IIII', body)
            link, unit = links[interface]
            if link == RADIOTAP:
                yield (high << 32 | low) / unit, body[20:20 + length]
        at += size


def read_capture(path):
    with open(path, 'rb') as f:
        data = f.read()
    if data[:4] == b'\x0a\x0d\x0d\x0a':
        return read_pcapng(data)
    if data[:4] in (b'\xd4\xc3\xb2\xa1', b'\xa1\xb2\xc3\xd4', b'\x4d\x3c\xb2\xa1', b'\xa1\xb2\x3c\x4d'):
        return read_pcap(data)
    raise ValueError('neither pcap nor pcapng')


def radiotap(packet):
    """(802.11 frame without its check sequence, channel it was heard on or 0), or None."""
    if len(packet) < 8 or packet[0]:
        return None
    size = u16(packet, 2)
    if size < 8 or size > len(packet):
        return None
    present = struct.unpack_from('<I', packet, 4)[0]
    at, word = 8, present
    while word >> 31 and at + 4 <= size:
        word = struct.unpack_from('<I', packet, at)[0]
        at += 4
    flags = channel = 0
    if present & 1:
        at = (at + 7 & ~7) + 8
    if present & 2 and at < size:
        flags = packet[at]
        at += 1
    if present & 4:
        at += 1
    if present & 8:
        at = at + 1 & ~1
        if at + 2 <= size:
            mhz = u16(packet, at)
            channel = 14 if mhz == 2484 else (mhz - 2407) // 5 if 2400 < mhz < 2500 else \
                (mhz - 5000) // 5 if 5000 < mhz < 5950 else 0
    if flags & 0x40:
        return None  # the sniffer marked it as damaged
    frame = packet[size:]
    return (frame[:-4] if flags & 0x10 else frame), channel


def tlvs(body):
    at = 0
    while at + 3 <= len(body):
        size = u16(body, at + 1)
        if at + 3 + size > len(body):
            return
        yield body[at], body[at + 3:at + 3 + size]
        at += 3 + size


def slots(value):
    """The 16 channels of a Channel Sequence (TLV 18), 0 where the device is not listening."""
    if len(value) < 6 or value[0] != 15:
        return None
    encoding, wide = value[1], 1 if value[1] == 0 else 2
    if encoding not in (0, 1, 3) or len(value) < 6 + 16 * wide:
        return None
    entries = [value[6 + wide * i:6 + wide * (i + 1)] for i in range(16)]
    if encoding == 1:
        return tuple(OLDER.get(e[1], e[1]) for e in entries)
    return tuple(e[0] for e in entries)


def data_path(value):
    """What a Data Path State says about channels: flags, country, social channels, infra channel."""
    if len(value) < 2:
        return None
    flags, at = u16(value, 0), 2
    country = social = infra = None
    if flags & 0x0100:
        raw = value[at:at + 2]
        country = raw.decode('ascii') if raw.isalnum() and raw.isascii() else '??'
        at += 3
    if flags & 0x0200 and at + 2 <= len(value):
        word = u16(value, at)
        # Bit 0 set: a map of channels. Otherwise one channel number (as Wireshark reads it).
        social = tuple(ch for bit, ch in SOCIAL if word & bit) if word & 1 else (word,)
        at += 2
    if flags & 0x0001 and at + 8 <= len(value):
        infra = u16(value, at + 6)
    return flags, country, social, infra


def preferred(value):
    """(infrastructure channel, preferred channels) of a TLV 33, or None."""
    if len(value) < 7 or len(value) < 7 + 3 * value[6]:
        return None
    return value[4], tuple(value[7 + 3 * i] for i in range(value[6]))


class Device:
    def __init__(self, label):
        self.label = label
        self.facts = collections.Counter()
        self.preferred = collections.Counter()
        self.tags = collections.Counter()
        self.frames = 0
        self.plans = collections.defaultdict(collections.Counter)  # interval -> plan -> frames


class Run:
    def __init__(self, marks, width):
        self.marks, self.width = sorted(marks), width
        self.devices, self.data = {}, collections.defaultdict(lambda: [0, 0, 0])
        self.start = None

    def interval(self, when):
        if self.marks:
            names = [(i, n) for i, (t, n) in enumerate(self.marks) if t <= when]
            return names[-1] if names else (-1, 'before the first mark')
        n = int((when - self.start) // self.width)
        return n, '%d-%d s' % (n * self.width, (n + 1) * self.width)

    def device(self, address):
        if address not in self.devices:
            self.devices[address] = Device('D%d' % (len(self.devices) + 1))
        return self.devices[address]

    def add(self, when, packet):
        opened = radiotap(packet)
        if not opened or len(opened[0]) < 24:
            return
        f, channel = opened
        kind, subtype = f[0] >> 2 & 3, f[0] >> 4
        if kind == 0 and subtype == 13 and f[24:29] == AWDL_ACTION and len(f) >= 40:
            d = self.device(f[10:16])
            d.frames += 1
            for tag, value in tlvs(f[40:]):
                d.tags[tag] += 1
                if tag == SEQUENCE and slots(value):
                    d.plans[self.interval(when)][slots(value)] += 1
                elif tag == DATA_PATH and data_path(value):
                    d.facts[data_path(value)] += 1
                elif tag == PREFERRED and preferred(value):
                    d.preferred[preferred(value)] += 1
        elif kind == 2 and not subtype & 4 and not f[1] & 3 and f[16:22] == AWDL_BSSID:
            to = 'group' if f[4] & 1 else self.device(f[4:10]).label
            row = self.data[self.interval(when), self.device(f[10:16]).label, to, channel]
            row[0] += 1
            row[1] += len(f)
            row[2] += f[1] >> 3 & 1


def named(plan, channel):
    return ','.join(str(i) for i, c in enumerate(plan) if c == channel) or '-'


def report(run, out):
    for d in run.devices.values():
        if not d.frames:
            continue
        out('\n%s: %d AWDL action frames; fields seen: %s' %
            (d.label, d.frames, ' '.join(str(t) for t in sorted(d.tags))))
        for (flags, country, social, infra), n in d.facts.most_common(6):
            words = ' '.join(name for bit, name in FLAGS.items() if flags & bit)
            out('  state 0x%04x x%d: country %s, social channels %s, own network on %s' %
                (flags, n, country or '-', '/'.join(map(str, social)) if social else '-', infra or '-'))
            out('    flags: %s' % words)
        for (infra, channels), n in d.preferred.most_common(4):
            out('  preferred channels x%d: own network %s, prefers %s' %
                (n, infra or '-', '/'.join(map(str, channels)) or '-'))
        out('  %-24s %6s %6s %6s %6s %6s  %s' %
            ('interval', 'frames', '149', '44', '6', 'other', 'slots on 149 in the most frequent plan'))
        for key in sorted(d.plans):
            plans = d.plans[key]
            n = sum(plans.values())
            mean = lambda test: sum(c * sum(map(test, p)) for p, c in plans.items()) / n
            top = plans.most_common(1)[0][0]
            out('  %-24s %6d %6.1f %6.1f %6.1f %6.1f  %s   [%s]' %
                (key[1][:24], n, mean(lambda c: c == 149), mean(lambda c: c == 44), mean(lambda c: c == 6),
                 mean(lambda c: c not in (0, 6, 44, 149)), named(top, 149), ' '.join(map(str, top))))
    out('\nDirect data frames (AWDL network, by the channel they were heard on)')
    if not run.data:
        out('  none')
    for (key, source, to, channel), (n, size, again) in sorted(run.data.items(), key=lambda r: (r[0][0], r[0][1:])):
        out('  %-24s %s -> %-5s on %-3s %7d frames %10d bytes, %d repeated' %
            (key[1][:24], source, to, channel or '?', n, size, again))


def read_marks(path):
    marks = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            words = line.split(None, 1)
            if words:
                marks.append((float(words[0]), words[1].strip() if len(words) > 1 else 'mark'))
    return marks


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--marks')
    parser.add_argument('--bin', type=float, default=30)
    parser.add_argument('captures', nargs='+')
    args = parser.parse_args()
    if args.bin <= 0:
        parser.error('--bin needs more than 0 seconds')
    run, records = Run(read_marks(args.marks) if args.marks else [], args.bin), []
    for path in args.captures:
        try:
            records.extend(read_capture(path))
        except (ValueError, IndexError, struct.error) as error:
            sys.exit('%s: %s' % (path, error))
    records.sort(key=lambda r: r[0])
    if not records:
        sys.exit('no frames')
    run.start = records[0][0]
    for when, packet in records:
        run.add(when, packet)
    report(run, print)


if __name__ == '__main__':
    main()
