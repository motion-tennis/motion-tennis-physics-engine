# SPDX-License-Identifier: MIT
"""Passive packet capture: Linux AF_PACKET, kernel timestamps, in-kernel BPF.

Receive-only. The socket is an unbound AF_PACKET/SOCK_DGRAM socket for
ETH_P_ALL (all interfaces; only ETH_P_ALL taps see outgoing packets), so every
datagram starts at the network header on Ethernet, Wi-Fi and loopback alike. A classic BPF program attached with
SO_ATTACH_FILTER passes only
  - unfragmented UDP with source or destination port in the watched set, and
  - ICMP destination-unreachable (to diagnose "nothing listening" / firewall),
so the kernel drops everything else before it reaches Python.

Duplicates: a datagram the Pi sends to itself (loopback) is seen twice on lo
(PACKET_OUTGOING and PACKET_HOST); the outgoing copy is skipped. Every other
datagram is seen once: incoming as PACKET_HOST, Pi-sent as PACKET_OUTGOING.

Timestamps: SO_TIMESTAMPNS (CLOCK_REALTIME, ns), taken by the kernel at
driver receive (incoming) or at the transmit tap (outgoing).
Needs root or CAP_NET_RAW.
"""

import ctypes
import socket
import struct
import time

ETH_P_ALL = 0x0003
ETH_P_IP = 0x0800
SKF_AD_PROTOCOL = 0xFFFFF000   # SKF_AD_OFF + SKF_AD_PROTOCOL: skb->protocol (host order)
SKF_AD_PKTTYPE = 0xFFFFF004    # skb->pkt_type
SKF_AD_HATYPE = 0xFFFFF01C     # skb->dev->type
SOL_PACKET = 263
PACKET_STATISTICS = 6
PACKET_OUTGOING = 4
ARPHRD_LOOPBACK = 772
SO_ATTACH_FILTER = 26
SO_TIMESTAMPNS = 35
SO_RCVBUFFORCE = 33
MSG_TRUNC = int(socket.MSG_TRUNC)   # plain int: IntFlag arithmetic is slow per packet
SOL_SOCKET = int(socket.SOL_SOCKET)

# Classic BPF opcodes.
LD_B_ABS = 0x30
LD_H_ABS = 0x28
LD_H_IND = 0x48
LD_B_IND = 0x50
LDX_B_MSH = 0xB1
JEQ_K = 0x15
JSET_K = 0x45
RET_K = 0x06


def build_filter(ports):
    """Assembles the BPF program (data starts at the IPv4 header)."""
    ports = sorted(set(int(p) for p in ports))
    prog = []   # (code, jt_label, jf_label, k) - labels resolved below
    labels = {}

    def emit(code, k=0, jt=None, jf=None):
        prog.append([code, jt, jf, k])

    def label(name):
        labels[name] = len(prog)

    emit(LD_B_ABS, SKF_AD_PKTTYPE)                     # skip the loopback TX copy:
    emit(JEQ_K, PACKET_OUTGOING, "out", "proto")       # lo shows each datagram twice
    label("out")
    emit(LD_H_ABS, SKF_AD_HATYPE)
    emit(JEQ_K, ARPHRD_LOOPBACK, "reject", "proto")
    label("proto")
    emit(LD_H_ABS, SKF_AD_PROTOCOL)                    # link-layer protocol
    emit(JEQ_K, ETH_P_IP, "ipv4", "reject")
    label("ipv4")
    emit(LD_B_ABS, 9)                                  # IP protocol
    emit(JEQ_K, 17, "udp", "not_udp")
    label("not_udp")
    emit(JEQ_K, 1, "icmp", "reject")
    label("udp")
    emit(LD_H_ABS, 6)                                  # flags + fragment offset
    emit(JSET_K, 0x3FFF, "reject", "udp_ok")           # MF or offset: fragment
    label("udp_ok")
    emit(LDX_B_MSH, 0)                                 # X = IP header length
    emit(LD_H_IND, 0)                                  # source port
    for i, port in enumerate(ports):
        emit(JEQ_K, port, "accept", f"sp{i + 1}")
        label(f"sp{i + 1}")
    emit(LD_H_IND, 2)                                  # destination port
    for i, port in enumerate(ports):
        emit(JEQ_K, port, "accept", f"dp{i + 1}")
        label(f"dp{i + 1}")
    emit(RET_K, 0)
    label("icmp")
    emit(LDX_B_MSH, 0)
    emit(LD_B_IND, 0)                                  # ICMP type
    emit(JEQ_K, 3, "accept", "reject")                 # destination unreachable
    label("accept")
    emit(RET_K, 0x40000)
    label("reject")
    emit(RET_K, 0)

    out = []
    for index, (code, jt, jf, k) in enumerate(prog):
        def rel(lbl):
            if lbl is None:
                return 0
            off = labels[lbl] - index - 1
            if not 0 <= off <= 255:
                raise ValueError("BPF jump out of range")
            return off
        out.append(struct.pack("HBBI", code, rel(jt), rel(jf), k))
    return b"".join(out), len(out)


def attach_filter(sock, ports):
    code, count = build_filter(ports)
    buf = ctypes.create_string_buffer(code)
    fprog = struct.pack("HL", count, ctypes.addressof(buf))
    sock.setsockopt(socket.SOL_SOCKET, SO_ATTACH_FILTER, fprog)
    return buf  # keep alive (the kernel copies it, but be safe)


# TPACKET_V3 memory-mapped receive ring.
PACKET_VERSION = 10
PACKET_RX_RING = 5
TPACKET_V3 = 2
TP_STATUS_USER = 1
BLOCK_HDR = struct.Struct("=IIIIIIQ")         # version, priv, status, num_pkts, first, len, seq
PKT_HDR = struct.Struct("=IIIIIIHH")          # next, sec, nsec, snaplen, len, status, mac, net
SLL = struct.Struct("=HHiHBB")                # family, protocol, ifindex, hatype, pkttype, halen
IPV4_UDP = struct.Struct("!BxH4xxB2x4s4sHHH")  # ver/ihl, total, proto, src, dst, ports, len
TPACKET3_HDRLEN = 48                          # TPACKET_ALIGN(sizeof(struct tpacket3_hdr))


class Capture:
    """Receive-only capture. Uses a TPACKET_V3 ring (batched, no syscall per
    packet) and falls back to recvmsg() with SO_TIMESTAMPNS if the ring is
    unavailable."""

    def __init__(self, ports, rcvbuf=4 << 20, use_ring=True, block_size=1 << 16, block_nr=32):
        self.ports = frozenset(ports)
        # ETH_P_ALL: only "all protocols" taps see the Pi's own outgoing
        # datagrams (racket_input, feedback_result); the BPF program then keeps
        # IPv4 only.
        self.sock = socket.socket(socket.AF_PACKET, socket.SOCK_DGRAM, socket.htons(ETH_P_ALL))
        self._filter = attach_filter(self.sock, self.ports)
        self.packets = 0
        self.drops = 0
        self.kernel_packets = 0
        self.skipped_loopback_out = 0
        self.truncated = 0
        self.ts_fallback = 0
        self.malformed = 0
        self.ifaces = {}
        self._ifnames = {}
        self._ip_cache = {}
        self._cmsg = socket.CMSG_SPACE(16)
        self.ring = None
        # Not bound: an unbound packet socket receives from all interfaces
        # (ifindex 0, including loopback). It never transmits.
        if use_ring:
            try:
                self._setup_ring(block_size, block_nr)
            except OSError as error:
                print(f"capture: TPACKET_V3 ring unavailable ({error}), using recvmsg",
                      flush=True)
                self.ring = None
        if self.ring is None:
            try:
                self.sock.setsockopt(socket.SOL_SOCKET, SO_RCVBUFFORCE, rcvbuf)
            except OSError:
                self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
            self.sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            # Drain anything queued before the filter was attached.
            self.sock.setblocking(False)
            try:
                while True:
                    self.sock.recv(65535)
            except BlockingIOError:
                pass
            # Blocking with a kernel receive timeout (SO_RCVTIMEO, 50 ms): one
            # syscall per packet instead of Python's poll() + recvmsg().
            self.sock.setblocking(True)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVTIMEO,
                                 struct.pack("ll", 0, 50000))
        self.mode = "tpacket_v3" if self.ring is not None else "recvmsg"

    def _setup_ring(self, block_size, block_nr):
        import mmap
        import select
        self.sock.setsockopt(SOL_PACKET, PACKET_VERSION, TPACKET_V3)
        frame_size = 2048
        req = struct.pack("IIIIIII", block_size, block_nr, frame_size,
                          block_size * block_nr // frame_size,
                          10,      # retire a partly filled block after 10 ms
                          0, 0)
        self.sock.setsockopt(SOL_PACKET, PACKET_RX_RING, req)
        self.ring = mmap.mmap(self.sock.fileno(), block_size * block_nr,
                              mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        self.view = memoryview(self.ring)
        self.block_size = block_size
        self.block_nr = block_nr
        self.block = 0
        self.poller = select.poll()
        self.poller.register(self.sock.fileno(), select.POLLIN | select.POLLERR)
        # Release whatever arrived before the filter (same as the recv drain).
        for i in range(block_nr):
            off = i * block_size
            if struct.unpack_from("=I", self.ring, off + 8)[0] & TP_STATUS_USER:
                struct.pack_into("=I", self.ring, off + 8, 0)

    def stats(self):
        """Kernel PACKET_STATISTICS (resets on read: accumulated here)."""
        try:
            raw = self.sock.getsockopt(SOL_PACKET, PACKET_STATISTICS, 12 if self.ring else 8)
            packets, drops = struct.unpack_from("II", raw)
            self.kernel_packets += packets
            self.drops += drops
        except OSError:
            pass
        return {"mode": self.mode, "packets": self.packets,
                "kernel_packets": self.kernel_packets, "drops": self.drops,
                "skipped_loopback_out": self.skipped_loopback_out,
                "truncated": self.truncated, "ts_fallback": self.ts_fallback,
                "malformed": self.malformed,
                "ifaces": {self._ifname(k) if isinstance(k, int) else k: v
                           for k, v in list(self.ifaces.items())}}

    def _ip(self, raw):
        s = self._ip_cache.get(raw)
        if s is None:
            if len(self._ip_cache) > 4096:
                self._ip_cache.clear()
            s = self._ip_cache[raw] = socket.inet_ntoa(raw)
        return s

    def _ifname(self, ifindex):
        name = self._ifnames.get(ifindex)
        if name is None:
            try:
                name = socket.if_indextoname(ifindex)
            except OSError:
                name = f"if{ifindex}"
            self._ifnames[ifindex] = name
        return name

    def poll(self, on_udp, on_icmp):
        """Processes what is available (blocks up to 50 ms). False on timeout."""
        if self.ring is not None:
            return self._poll_ring(on_udp, on_icmp)
        try:
            data, ancdata, flags, addr = self.sock.recvmsg(2048, self._cmsg)
        except (socket.timeout, BlockingIOError, InterruptedError):
            return False
        ifname, _proto, pkttype, hatype = addr[0], addr[1], addr[2], addr[3]
        if pkttype == PACKET_OUTGOING and hatype == ARPHRD_LOOPBACK:
            self.skipped_loopback_out += 1
            return True
        if flags & MSG_TRUNC:
            self.truncated += 1
            return True
        ts_ns = 0
        for level, ctype, cdata in ancdata:
            if level == SOL_SOCKET and ctype == SO_TIMESTAMPNS and len(cdata) >= 16:
                sec, nsec = struct.unpack_from("qq", cdata)
                ts_ns = sec * 1_000_000_000 + nsec
        if ts_ns == 0:
            ts_ns = time.time_ns()
            self.ts_fallback += 1
        self.packets += 1
        self.ifaces[ifname] = self.ifaces.get(ifname, 0) + 1
        self._ip_packet(data, ts_ns, on_udp, on_icmp)
        return True

    def _poll_ring(self, on_udp, on_icmp):
        ring, view = self.ring, self.view
        off = self.block * self.block_size
        if not ring[off + 8] & TP_STATUS_USER:          # block_status, low byte
            if not self.poller.poll(50):
                return False
            if not ring[off + 8] & TP_STATUS_USER:
                return False
        _v, _p, _status, num, pkt, _blen, _seq = BLOCK_HDR.unpack_from(ring, off)
        pos = off + pkt
        unpack_pkt = PKT_HDR.unpack_from
        unpack_sll = SLL.unpack_from
        ifaces = self.ifaces
        unpack_ipudp = IPV4_UDP.unpack_from
        ports = self.ports
        ip = self._ip
        for _ in range(num):
            nxt, sec, nsec, snaplen, length, _st, _mac, net = unpack_pkt(ring, pos)
            _fam, _proto, ifindex, hatype, pkttype, _hl = unpack_sll(ring, pos + TPACKET3_HDRLEN)
            if pkttype == PACKET_OUTGOING and hatype == ARPHRD_LOOPBACK:
                self.skipped_loopback_out += 1
            elif snaplen < length:
                self.truncated += 1
            else:
                self.packets += 1
                ifaces[ifindex] = ifaces.get(ifindex, 0) + 1
                base = pos + net
                ts_ns = sec * 1_000_000_000 + nsec
                if snaplen >= 28:
                    vi, tot, proto, src, dst, sport, dport, ulen = unpack_ipudp(ring, base)
                    if vi == 0x45 and proto == 17 and tot <= snaplen and 8 <= ulen <= tot - 20:
                        # Fast path: IPv4 without options, UDP (the normal case).
                        if sport in ports or dport in ports:
                            on_udp(ts_ns, ip(src), sport, ip(dst), dport,
                                   ring[base + 28:base + 20 + ulen])
                        pos += nxt
                        continue
                self._ip_packet(bytes(view[base:base + snaplen]), ts_ns, on_udp, on_icmp)
            pos += nxt
        struct.pack_into("=I", ring, off + 8, 0)             # back to the kernel
        self.block = (self.block + 1) % self.block_nr
        return True

    def _ip_packet(self, data, ts_ns, on_udp, on_icmp):
        n = len(data)
        if n < 20 or data[0] >> 4 != 4:
            self.malformed += 1
            return
        ihl = (data[0] & 0x0F) * 4
        total = (data[2] << 8) | data[3]
        if total > n or ihl < 20 or total < ihl + 8:
            self.malformed += 1
            return
        proto = data[9]
        if proto == 17:
            sport, dport, ulen = struct.unpack_from("!HHH", data, ihl)
            if ulen < 8 or ihl + ulen > total:
                self.malformed += 1
                return
            if sport in self.ports or dport in self.ports:
                on_udp(ts_ns, self._ip(data[12:16]), sport, self._ip(data[16:20]), dport,
                       data[ihl + 8:ihl + ulen])
        elif proto == 1:
            # ICMP: type, code, checksum, unused(4), then the original IP header + 8 bytes.
            if total < ihl + 8 + 28:
                return
            icmp_type, code = data[ihl], data[ihl + 1]
            o = ihl + 8
            oihl = (data[o] & 0x0F) * 4
            if data[o + 9] != 17 or total < o + oihl + 4:
                return
            osport, odport = struct.unpack_from("!HH", data, o + oihl)
            if osport in self.ports or odport in self.ports:
                on_icmp(ts_ns, self._ip(data[12:16]), self._ip(data[16:20]), icmp_type, code,
                        self._ip(data[o + 12:o + 16]), self._ip(data[o + 16:o + 20]),
                        osport, odport)

    def close(self):
        self.sock.close()
