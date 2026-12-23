#!/usr/bin/env python3
# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
# List every transmitter (Address 2) heard on a monitor interface, with frame kinds and RSSI,
# plus Ack/CTS control frames per receiver.  usage: sudo python3 who.py wlan1 5
import socket, struct, sys, time, collections

IF = sys.argv[1]
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 5
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
s.bind((IF, 0))
s.settimeout(0.2)

def mac(b):
    return ":".join("%02x" % x for x in b)

def rssi_of(p):
    present = struct.unpack_from("<I", p, 4)[0]
    off = 8
    pr = present
    while pr & 0x80000000:
        pr = struct.unpack_from("<I", p, off)[0]
        off += 4
    for bit, size, align in [(0, 8, 8), (1, 1, 1), (2, 1, 1), (3, 4, 2), (4, 2, 2), (5, 1, 1)]:
        if present & (1 << bit):
            off = (off + align - 1) // align * align
            if bit == 5:
                return struct.unpack_from("b", p, off)[0]
            off += size
    return None

tx = collections.defaultdict(collections.Counter)
rs = collections.defaultdict(list)
ctl = collections.Counter()
t_end = time.time() + DUR
while time.time() < t_end:
    try:
        p = s.recv(4096)
    except socket.timeout:
        continue
    rl = struct.unpack_from("<H", p, 2)[0]
    f = p[rl:]
    if len(f) < 10:
        continue
    fc0, fc1 = f[0], f[1]
    ftype = (fc0 >> 2) & 3
    if ftype == 1:  # control: Ack (0xD4) / CTS (0xC4) have only RA
        name = {0xD4: "ack", 0xC4: "cts", 0xB4: "rts", 0x94: "ba", 0x84: "bar"}.get(fc0, "ctl%02x" % fc0)
        ctl[(name, mac(f[4:10]))] += 1
        continue
    if len(f) < 24:
        continue
    a2 = mac(f[10:16])
    kind = "mgmt%02x" % fc0 if ftype == 0 else ("data" if ftype == 2 else "other")
    if fc0 == 0xD0 and len(f) > 28 and f[24] == 0x7F:
        kind = "vs-action:" + f[25:28].hex() + ("(retry)" if fc1 & 8 else "")
    if fc0 == 0x80:
        kind = "beacon"
    tx[a2][kind] += 1
    r = rssi_of(p)
    if r is not None:
        rs[a2].append(r)

for a2, c in sorted(tx.items(), key=lambda x: -sum(x[1].values())):
    r = sorted(rs[a2])
    print("%s rssi~%s %s" % (a2, r[len(r) // 2] if r else "?", dict(c)))
print("control frames by RA:")
for (n, ra), k in sorted(ctl.items(), key=lambda x: -x[1])[:15]:
    print("  %-4s -> %s  %d" % (n, ra, k))
