#!/usr/bin/env python3
# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
# Count Vendor-Specific Action frames (ta-link OI 32:22:E5 / ESP-NOW OI 18:FE:34)
# seen on a monitor interface.  usage: sudo python3 cap.py wlan1 5
import socket, struct, sys, time, collections

ifname = sys.argv[1]
dur = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
s.bind((ifname, 0))
s.settimeout(0.2)

def mac(b):
    return ":".join("%02x" % x for x in b)

cnt = collections.Counter()
rssi = collections.defaultdict(list)
types = collections.Counter()
total = 0
t_end = time.time() + dur
while time.time() < t_end:
    try:
        p = s.recv(4096)
    except socket.timeout:
        continue
    total += 1
    if len(p) < 4:
        continue
    rt_len = struct.unpack_from("<H", p, 2)[0]
    # radiotap: dBm antenna signal, if present, found by a simple walk
    present = struct.unpack_from("<I", p, 4)[0]
    sig = None
    off = 8
    pr = present
    while pr & 0x80000000:
        pr = struct.unpack_from("<I", p, off)[0]
        off += 4
    fields = [(0, 8, 8), (1, 1, 1), (2, 1, 1), (3, 4, 2), (4, 2, 2), (5, 1, 1)]
    for bit, size, align in fields:
        if present & (1 << bit):
            off = (off + align - 1) // align * align
            if bit == 5:
                sig = struct.unpack_from("b", p, off)[0]
            off += size
    f = p[rt_len:]
    if len(f) < 28:
        continue
    fc = f[0]
    if fc != 0xD0:  # management / action
        continue
    a1, a2 = f[4:10], f[10:16]
    body = f[24:]
    if body[0] != 0x7F:
        continue
    oi = bytes(body[1:4])
    if oi == b"\x32\x22\xe5":
        kind = "ta-link"
        if len(body) > 9 and body[4] == 1:  # Protocol Number 1 = ta-link
            types[(body[5], body[6], body[8] | body[9] << 8)] += 1  # version, type, net
    elif oi == b"\x18\xfe\x34":
        kind = "esp-now"
    else:
        kind = "vendor:" + oi.hex()
    key = (kind, mac(a2), mac(a1))
    cnt[key] += 1
    if sig is not None:
        rssi[key].append(sig)

print("all frames: %d in %.1f s" % (total, dur))
for (kind, src, dst), n in sorted(cnt.items(), key=lambda x: -x[1]):
    r = rssi[(kind, src, dst)]
    rs = ("rssi median %d dBm" % sorted(r)[len(r) // 2]) if r else ""
    print("%-8s %s -> %s  %6d  %s" % (kind, src, dst, n, rs))
for (v, t, net), n in types.items():
    print("ta-link ver=%02x type=%02x net=%04x : %d" % (v, t, net, n))
