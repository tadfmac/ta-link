#!/usr/bin/env python3
# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
# L-ACK test in both directions with an ESP32 ta-link node.
#  Linux -> ESP32: inject a ta-link DATA (AR|EP, 1-byte payload) and read the
#                  802.11 ACK status from SO_WIFI_STATUS (if the driver reports it).
#  ESP32 -> Linux: the ESP32 answers with a T-ACK to our MAC.  If we return an
#                  802.11 Ack it is sent once; if not, the ESP32 MAC retries
#                  (same Sequence Control, Retry bit set).
# usage: sudo python3 acktest.py wlan1 <dst-mac> <net-id-hex> [count] [interval-ms] [rate-500k]
import socket, struct, sys, time, threading, select, collections

IF = sys.argv[1]
DST = bytes.fromhex(sys.argv[2].replace(":", ""))
NET = int(sys.argv[3], 16)
COUNT = int(sys.argv[4]) if len(sys.argv) > 4 else 20
IVL = (int(sys.argv[5]) if len(sys.argv) > 5 else 100) / 1000.0
RATE = int(sys.argv[6]) if len(sys.argv) > 6 else 0  # in 500 kbps units, 0 = driver default
import os
ME = bytes.fromhex((os.environ.get("SRC") or open("/sys/class/net/%s/address" % IF).read()).strip().replace(":", ""))
SO_WIFI_STATUS = 41

def mac(b):
    return ":".join("%02x" % x for x in b)

rx = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
rx.bind((IF, 0))
tx = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
tx.bind((IF, 0))
tx.setsockopt(socket.SOL_SOCKET, SO_WIFI_STATUS, 1)

events = []  # (time, kind, info)
stop = False

def rx_loop():
    while not stop:
        r, _, _ = select.select([rx], [], [], 0.1)
        if not r:
            continue
        p = rx.recv(4096)
        t = time.monotonic()
        rt_len = struct.unpack_from("<H", p, 2)[0]
        f = p[rt_len:]
        if len(f) < 10:
            continue
        fc0, fc1 = f[0], f[1]
        if fc0 == 0xD4 and f[4:10] == ME:  # 802.11 Ack to us
            events.append((t, "l-ack-to-me", ""))
            continue
        if fc0 != 0xD0 or len(f) < 36:
            continue
        a1, a2 = f[4:10], f[10:16]
        body = f[24:]
        if body[0] != 0x7F or bytes(body[1:5]) != b"\x32\x22\xe5\x01":
            continue
        if a1 == ME and a2 == DST:
            sc = struct.unpack_from("<H", f, 22)[0]
            events.append((t, "tack", "sc=%d retry=%d type=%02x len=%d" % (sc >> 4, (fc1 >> 3) & 1, body[6], len(body))))

th = threading.Thread(target=rx_loop, daemon=True)
th.start()

def radiotap():
    if RATE:
        # present: FLAGS(bit1) | RATE(bit2); flags=0, rate
        return struct.pack("<BBHIBB", 0, 0, 10, 0x06, 0, RATE)
    return struct.pack("<BBHI", 0, 0, 8, 0)

status = collections.Counter()
sent = 0
seq0 = int(time.time()) & 0xFFFF
for i in range(COUNT):
    seq = (seq0 + i) & 0xFFFF
    hdr = bytes([0xD0, 0x00, 0x00, 0x00]) + DST + ME + ME + b"\x00\x00"
    tl = bytes.fromhex(os.environ.get("PREFIX", "7f3222e501")) + bytes([0x01, 0x01, 0x01]) + struct.pack("<HH", NET, seq) + bytes([0xA5, 0x00])
    t_send = time.monotonic()
    tx.send(radiotap() + hdr + tl)
    events.append((t_send, "sent", "seq=%d" % seq))
    sent += 1
    # read the tx status (error queue)
    got = None
    t_end = time.monotonic() + 0.05
    while time.monotonic() < t_end:
        try:
            data, anc, flags, addr = tx.recvmsg(4096, 1024, socket.MSG_ERRQUEUE | socket.MSG_DONTWAIT)
        except BlockingIOError:
            time.sleep(0.0005)
            continue
        for lvl, typ, val in anc:
            if lvl == socket.SOL_SOCKET and typ == SO_WIFI_STATUS:
                got = struct.unpack("i", val[:4])[0]
        if got is not None:
            break
    status["acked" if got == 1 else ("not-acked" if got == 0 else "no-status")] += 1
    time.sleep(IVL)

time.sleep(0.2)
stop = True
th.join()

print("me=%s dst=%s net=%04x sent=%d rate=%s" % (mac(ME), mac(DST), NET, sent, RATE or "default"))
print("Linux->ESP32 tx status (SO_WIFI_STATUS):", dict(status))
tacks = [e for e in events if e[1] == "tack"]
print("T-ACK frames from ESP32 seen: %d" % len(tacks))
by_sc = collections.Counter(e[2].split()[0] for e in tacks)
retr = sum(1 for e in tacks if "retry=1" in e[2])
print("  distinct seq-ctrl: %d, frames with Retry bit: %d, max copies of one: %d" % (len(by_sc), retr, max(by_sc.values()) if by_sc else 0))
print("802.11 Acks to me seen in capture: %d" % sum(1 for e in events if e[1] == "l-ack-to-me"))
# round trip: sent -> first T-ACK
rtts = []
last_sent = None
for t, k, info in events:
    if k == "sent":
        last_sent = t
    elif k == "tack" and last_sent is not None:
        rtts.append((t - last_sent) * 1e3)
        last_sent = None
if rtts:
    rtts.sort()
    print("sent->T-ACK seen (ms): n=%d min %.3f p50 %.3f max %.3f" % (len(rtts), rtts[0], rtts[len(rtts) // 2], rtts[-1]))
for e in tacks[:6]:
    print("  ", e[2])
