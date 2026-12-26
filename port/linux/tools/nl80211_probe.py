#!/usr/bin/env python3
# Programmed by Claude Code
# Copyright 2026 D.F.Mac. @TripArts Music
# SPDX-License-Identifier: Apache-2.0
#
# nl80211_probe.py: check whether a radio without monitor mode (e.g. brcmfmac, the built-in Wi-Fi
# of a Raspberry Pi) can send and receive ta-link frames using nl80211 management frame TX/RX
# (NL80211_CMD_FRAME and REGISTER_FRAME). Speaks generic netlink directly, without libnl.
#
#   sudo python3 nl80211_probe.py <if> <freq> listen <seconds>
#       Register for reception of ta-link frames (Action, 7F 32 22 E5 01) and count what is received.
#       Meanwhile, stay on freq with remain-on-channel (disable with --no-roc).
#   sudo python3 nl80211_probe.py <if> <freq> ping <dst-mac> <net-hex> <count> <interval-ms>
#       Send ta-link DATA frames that request an ACK (1 byte, 0x00), and measure the transmit status
#       (802.11 Ack) and the time until the peer's T-ACK arrives.
#   Options: --public (use Public Action vendor-specific 04 09 instead of category 127), --wdev 0xN (use a wdev instead of an interface, e.g. a P2P device; pass our own MAC with --mac), --mac MAC, --no-roc, --wait MS (time to stay on channel after sending, to receive; default 20), --offchan (set OFFCHANNEL_TX_OK)
import os, socket, struct, sys, time, select, collections

NETLINK_GENERIC = 16
GENL_ID_CTRL = 0x10
CTRL_CMD_GETFAMILY, CTRL_ATTR_FAMILY_ID, CTRL_ATTR_FAMILY_NAME = 3, 1, 2
NLM_F_REQUEST, NLM_F_ACK = 1, 4
NLMSG_ERROR = 2
CMD_ROC, CMD_CANCEL_ROC, CMD_REGISTER_FRAME, CMD_FRAME, CMD_FRAME_TX_STATUS = 55, 56, 58, 59, 60
A_IFINDEX, A_WIPHY_FREQ, A_FRAME, A_FRAME_MATCH, A_ACK, A_COOKIE = 3, 38, 51, 91, 92, 88
A_FRAME_TYPE, A_DURATION, A_OFFCHANNEL_TX_OK, A_RX_SIGNAL_DBM = 101, 87, 108, 151
A_DONT_WAIT_FOR_ACK = 142
A_WDEV = 153

def attr(t, data):
    l = 4 + len(data)
    return struct.pack("<HH", l, t) + data + b"\0" * ((4 - l % 4) % 4)

def parse_attrs(b):
    out = {}
    i = 0
    while i + 4 <= len(b):
        l, t = struct.unpack_from("<HH", b, i)
        if l < 4:
            break
        out[t & 0x3FFF] = b[i + 4:i + l]
        i += (l + 3) & ~3
    return out

class NL:
    def __init__(self):
        self.s = socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_GENERIC)
        self.s.bind((0, 0))
        self.seq = int(time.time())
        self.fam = self.family("nl80211")

    def send(self, typ, cmd, attrs, flags=NLM_F_REQUEST | NLM_F_ACK):
        self.seq += 1
        body = struct.pack("<BBH", cmd, 1, 0) + b"".join(attrs)
        self.s.send(struct.pack("<IHHII", 16 + len(body), typ, flags, self.seq, 0) + body)
        return self.seq

    def recv_msgs(self, timeout):
        r, _, _ = select.select([self.s], [], [], timeout)
        if not r:
            return []
        b = self.s.recv(65536)
        msgs, i = [], 0
        while i + 16 <= len(b):
            l, typ, fl, seq, pid = struct.unpack_from("<IHHII", b, i)
            msgs.append((typ, seq, b[i + 16:i + l]))
            i += (l + 3) & ~3
        return msgs

    def request(self, typ, cmd, attrs, timeout=1.0):
        """send and wait for the reply / ack. returns (error, reply-attrs or None). events that arrive meanwhile are kept"""
        seq = self.send(typ, cmd, attrs)
        reply = None
        t_end = time.time() + timeout
        while time.time() < t_end:
            for mt, ms, p in self.recv_msgs(0.05):
                if ms != seq:
                    self.pending.append((mt, p))
                    continue
                if mt == NLMSG_ERROR:
                    err = struct.unpack_from("<i", p, 0)[0]
                    return err, reply
                reply = parse_attrs(p[4:])
        return -110, reply

    pending = []

    def family(self, name):
        self.pending = []
        e, r = self.request(GENL_ID_CTRL, CTRL_CMD_GETFAMILY, [attr(CTRL_ATTR_FAMILY_NAME, name.encode() + b"\0")])
        return struct.unpack("<H", r[CTRL_ATTR_FAMILY_ID][:2])[0]

def mac(b):
    return ":".join("%02x" % x for x in b)

def main():
    a = sys.argv[1:]
    opts = [x for x in a if x.startswith("--")]
    a = [x for x in a if not x.startswith("--")]
    wait_ms = 20
    wdev = None
    me = None
    for i, o in enumerate(sys.argv):
        if o in ("--wait", "--wdev", "--mac"):
            v = sys.argv[i + 1]
            a = [x for x in a if x != v]
            if o == "--wait":
                wait_ms = int(v)
            elif o == "--wdev":
                wdev = int(v, 0)
            else:
                me = bytes.fromhex(v.replace(":", ""))
    ifn, freq, mode = a[0], int(a[1]), a[2]
    if wdev is None:
        ifindex = socket.if_nametoindex(ifn)
        me = me or bytes.fromhex(open("/sys/class/net/%s/address" % ifn).read().strip().replace(":", ""))
        dev_attr = attr(A_IFINDEX, struct.pack("<I", ifindex))
    else:
        dev_attr = attr(A_WDEV, struct.pack("<Q", wdev))
    nl = NL()
    fam = nl.fam
    for match in (bytes([0x7F, 0x32, 0x22, 0xE5, 0x01]), bytes([0x04, 0x09, 0x32, 0x22, 0xE5, 0x01])):
        e, _ = nl.request(fam, CMD_REGISTER_FRAME, [dev_attr, attr(A_FRAME_TYPE, struct.pack("<H", 0x00D0)), attr(A_FRAME_MATCH, match)])
        print("register frame %s: %s" % (match.hex(), "OK" if e == 0 else "error %d (%s)" % (e, os.strerror(-e))))
    PUB = "--public" in opts
    PFX = bytes([0x04, 0x09, 0x32, 0x22, 0xE5, 0x01]) if PUB else bytes([0x7F, 0x32, 0x22, 0xE5, 0x01])
    roc_ms = 1000
    t_roc = 0

    def roc():
        if "--no-roc" in opts:
            return
        er, _ = nl.request(fam, CMD_ROC, [dev_attr, attr(A_WIPHY_FREQ, struct.pack("<I", freq)),
                                          attr(A_DURATION, struct.pack("<I", roc_ms))])
        if er:
            print("remain-on-channel: error %d (%s)" % (er, os.strerror(-er)))

    rx = collections.Counter()
    rx_rssi = []
    events = []  # (t, kind, info)

    def handle(mt, p):
        if mt != fam:
            return
        cmd = p[0]
        at = parse_attrs(p[4:])
        t = time.monotonic()
        if cmd == CMD_FRAME and A_FRAME in at:
            f = at[A_FRAME]
            off = 29 if f[24:29] == b"\x7f\x32\x22\xe5\x01" else (30 if f[24:30] == b"\x04\x09\x32\x22\xe5\x01" else 0)
            if off and len(f) >= off + 7:
                kind = ("cat127" if off == 29 else "pub0409") + " type%02x" % f[off + 1]
                rx[(mac(f[10:16]), mac(f[4:10]), kind)] += 1
                if A_RX_SIGNAL_DBM in at:
                    rx_rssi.append(struct.unpack("<i", at[A_RX_SIGNAL_DBM][:4])[0])
                events.append((t, "rx", f))
        elif cmd == CMD_FRAME_TX_STATUS:
            cookie = struct.unpack("<Q", at[A_COOKIE][:8])[0] if A_COOKIE in at else 0
            events.append((t, "txs", (cookie, A_ACK in at)))

    if mode == "listen":
        sec = float(a[3])
        t_end = time.time() + sec
        while time.time() < t_end:
            if time.monotonic() - t_roc > roc_ms / 1000.0 * 0.9:
                roc()
                t_roc = time.monotonic()
            for mt, p in nl.pending:
                handle(mt, p)
            nl.pending = []
            for mt, ms, p in nl.recv_msgs(0.05):
                handle(mt, p)
        print("received ta-link frames in %.0f s:" % sec)
        for (src, dst, k), n in rx.most_common():
            print("  %s -> %s %s : %d" % (src, dst, k, n))
        if rx_rssi:
            print("  rssi median %d" % sorted(rx_rssi)[len(rx_rssi) // 2])
        return

    if mode == "ping":
        dst = bytes.fromhex(a[3].replace(":", ""))
        net = int(a[4], 16)
        count, ivl = int(a[5]), int(a[6]) / 1000.0
        seq0 = int(time.time()) & 0xFFFF
        res = []
        for i in range(count):
            if time.monotonic() - t_roc > roc_ms / 1000.0 * 0.9:
                roc()
                t_roc = time.monotonic()
            seq = (seq0 + i) & 0xFFFF
            fr = bytes([0xD0, 0, 0, 0]) + dst + me + me + b"\0\0" + PFX + bytes([0x01, 0x01, 0x01]) + struct.pack(
                "<HH", net, seq) + bytes([0xA5, 0x00])
            attrs = [dev_attr, attr(A_WIPHY_FREQ, struct.pack("<I", freq)), attr(A_FRAME, fr)]
            if wait_ms:
                attrs.append(attr(A_DURATION, struct.pack("<I", wait_ms)))
            if "--offchan" in opts:
                attrs.append(attr(A_OFFCHANNEL_TX_OK, b""))
            events.clear()
            t0 = time.monotonic()
            e, r = nl.request(fam, CMD_FRAME, attrs, timeout=0.5)
            t_req = time.monotonic()
            cookie = struct.unpack("<Q", r[A_COOKIE][:8])[0] if r and A_COOKIE in r else None
            ack = None
            t_txs = t_tack = None
            t_end = time.monotonic() + 0.1
            while time.monotonic() < t_end and (t_tack is None or ack is None):
                for mt, p in nl.pending:
                    handle(mt, p)
                nl.pending = []
                for mt, ms, p in nl.recv_msgs(0.01):
                    handle(mt, p)
                for t, k, info in events:
                    if k == "txs" and info[0] == cookie and ack is None:
                        ack, t_txs = info[1], t
                    if k == "rx" and t_tack is None and info[10:16] == dst and info[31 if PUB else 30] == 0x02:
                        t_tack = t
            res.append((e, t_req - t0, ack, (t_txs - t0) if t_txs else None, (t_tack - t0) if t_tack else None))
            time.sleep(ivl)
        errs = collections.Counter(x[0] for x in res)
        acks = collections.Counter(x[2] for x in res)
        print("send result codes:", dict(errs))
        print("tx status ACK:", dict(acks))
        def dist(name, v):
            v = sorted(x * 1000 for x in v if x is not None)
            if v:
                print("%s n=%d min %.3f p50 %.3f p95 %.3f max %.3f ms" % (name, len(v), v[0], v[len(v) // 2], v[int((len(v) - 1) * 0.95)], v[-1]))
            else:
                print("%s n=0" % name)
        dist("request (send -> nl80211 reply)", [x[1] for x in res])
        dist("send -> tx status", [x[3] for x in res])
        dist("send -> T-ACK received", [x[4] for x in res])
        for (src, dst_, k), n in rx.most_common(5):
            print("  rx %s -> %s %s : %d" % (src, dst_, k, n))

main()
