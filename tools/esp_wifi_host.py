#!/usr/bin/env python3
"""
Host side test tool for the esp_wifi serial-to-WiFi bridge.

One-shot commands:
  esp_wifi_host.py -p /dev/ttyUSB0 info
  esp_wifi_host.py -p /dev/ttyUSB0 scan
  esp_wifi_host.py -p /dev/ttyUSB0 connect MySSID MyPassword [--save]
  esp_wifi_host.py -p /dev/ttyUSB0 status
  esp_wifi_host.py -p /dev/ttyUSB0 disconnect [--forget]
  esp_wifi_host.py -p /dev/ttyUSB0 setmac 02:11:22:33:44:55
  esp_wifi_host.py -p /dev/ttyUSB0 stats

Network interface mode (Linux, needs root / CAP_NET_ADMIN):
  sudo esp_wifi_host.py -p /dev/ttyUSB0 tap [--ifname espwifi0]
then e.g. "sudo dhclient espwifi0" or "sudo dhcpcd espwifi0". The TAP
interface gets the ESP32's MAC address and its carrier follows the WiFi
link state, so it behaves much like a USB WiFi adapter. While running,
commands (scan, status, connect SSID [PASS] [save], disconnect, stats,
quit) can be typed on stdin.

Requires pyserial (apt install python3-serial / pip install pyserial).
"""
import argparse
import fcntl
import os
import queue
import socket
import struct
import sys
import threading

import serial

# ---- protocol constants, keep in sync with main/proto.h ----
SLIP_END, SLIP_ESC, SLIP_ESC_END, SLIP_ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD

FT_ETH, FT_CMD, FT_RSP, FT_EVT = 0x00, 0x01, 0x02, 0x03

CMD_GET_INFO, CMD_GET_STATUS, CMD_SCAN, CMD_CONNECT = 0x01, 0x02, 0x03, 0x04
CMD_DISCONNECT, CMD_SET_MAC, CMD_GET_STATS = 0x05, 0x06, 0x07

EVT_BOOT, EVT_LINK_UP, EVT_LINK_DOWN = 0x01, 0x02, 0x03

STATUS_NAMES = {0: "ok", 1: "invalid argument", 2: "busy", 3: "failed", 4: "unknown command"}
STATE_NAMES = {0: "idle", 1: "connecting", 2: "connected"}
AUTH_NAMES = ["open", "WEP", "WPA", "WPA2", "WPA/WPA2", "WPA2-ENT", "WPA3", "WPA2/WPA3",
              "WAPI", "OWE", "WPA3-ENT-192", "WPA3-EXT", "WPA3-EXT-MIXED", "DPP",
              "WPA3-ENT", "WPA2/WPA3-ENT"]
REASON_NAMES = {1: "unspecified", 2: "auth expired", 3: "deauth: AP leaving", 4: "inactivity",
                8: "assoc leave", 14: "MIC failure", 15: "4-way handshake timeout (wrong password?)",
                23: "802.1X auth failed", 200: "beacon timeout", 201: "no AP found",
                202: "auth failed", 203: "assoc failed", 204: "handshake timeout (wrong password?)",
                205: "connection failed", 210: "no AP found with compatible security",
                211: "no AP found in authmode threshold", 212: "no AP found in RSSI threshold"}
STATS_NAMES = ["eth_to_wifi", "wifi_to_eth", "drop_to_wifi", "drop_to_host",
               "rx_crc_err", "rx_slip_err", "rx_uart_ovf"]


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def slip_encode(frame):
    frame = frame + struct.pack(">H", crc16(frame))
    out = bytearray([SLIP_END])
    for b in frame:
        if b == SLIP_END:
            out += bytes([SLIP_ESC, SLIP_ESC_END])
        elif b == SLIP_ESC:
            out += bytes([SLIP_ESC, SLIP_ESC_ESC])
        else:
            out.append(b)
    out.append(SLIP_END)
    return bytes(out)


def mac_str(b):
    return ":".join("%02x" % x for x in b)


def auth_str(a):
    return AUTH_NAMES[a] if a < len(AUTH_NAMES) else str(a)


class CmdError(Exception):
    pass


class Bridge:
    def __init__(self, port, baud):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.1
        # Linux asserts DTR and RTS on open. pyserial would then release DTR
        # first, leaving RTS asserted alone for a moment, which pulls EN low
        # on the usual ESP32 auto-reset circuit and resets the chip. Keeping
        # both asserted changes nothing on the wire (both asserted means EN
        # and IO0 stay high).
        self.ser.dtr = True
        self.ser.rts = True
        self.ser.open()
        self.wlock = threading.Lock()
        self.tag = 0
        self.pending = {}            # tag -> Queue for the response
        self.on_eth = None
        self.on_event = self.print_event
        self.crc_errors = 0
        threading.Thread(target=self._reader, daemon=True).start()

    # -- low level --
    def send_frame(self, frame):
        data = slip_encode(frame)
        with self.wlock:
            self.ser.write(data)

    def send_eth(self, frame):
        self.send_frame(bytes([FT_ETH]) + frame)

    def _reader(self):
        buf = bytearray()
        esc = bad = False
        while True:
            # block for the first byte only, then take whatever else is
            # buffered: read(n) would wait for n bytes or the timeout
            data = self.ser.read(1)
            if data and self.ser.in_waiting:
                data += self.ser.read(self.ser.in_waiting)
            for b in data:
                if b == SLIP_END:
                    if not bad and len(buf) >= 3:
                        self._frame(bytes(buf))
                    buf.clear()
                    esc = bad = False
                elif bad:
                    continue
                elif b == SLIP_ESC:
                    esc = True
                else:
                    if esc:
                        esc = False
                        if b == SLIP_ESC_END:
                            b = SLIP_END
                        elif b == SLIP_ESC_ESC:
                            b = SLIP_ESC
                        else:
                            bad = True
                            continue
                    buf.append(b)
                    if len(buf) > 1600:
                        bad = True

    def _frame(self, f):
        body, crc = f[:-2], struct.unpack(">H", f[-2:])[0]
        if crc16(body) != crc:
            self.crc_errors += 1    # also boot ROM text etc.
            return
        t, p = body[0], body[1:]
        if t == FT_ETH:
            if self.on_eth:
                self.on_eth(p)
        elif t == FT_RSP and len(p) >= 3:
            q = self.pending.pop(p[1], None)
            if q:
                q.put((p[0], p[2], p[3:]))
        elif t == FT_EVT and len(p) >= 1:
            if self.on_event:
                self.on_event(p[0], p[1:])

    # -- commands --
    def command(self, cmd, args=b"", timeout=2.0):
        self.tag = (self.tag + 1) & 0xFF
        tag = self.tag
        q = queue.Queue()
        self.pending[tag] = q
        self.send_frame(bytes([FT_CMD, cmd, tag]) + args)
        try:
            rcmd, status, data = q.get(timeout=timeout)
        except queue.Empty:
            self.pending.pop(tag, None)
            raise CmdError("timeout waiting for response")
        if status != 0:
            raise CmdError(STATUS_NAMES.get(status, "error %d" % status))
        return data

    def get_info(self):
        for _ in range(3):
            try:
                d = self.command(CMD_GET_INFO, timeout=1.0)
                return {"proto": d[0], "mac": d[1:7],
                        "max_eth": struct.unpack("<H", d[7:9])[0],
                        "fw": d[9:].decode(errors="replace")}
            except CmdError:
                pass
        raise CmdError("no response from bridge (port/baudrate?)")

    def get_status(self):
        d = self.command(CMD_GET_STATUS)
        st = {"state": d[0]}
        if d[0] == 2:
            st.update(bssid=d[1:7], channel=d[7], rssi=struct.unpack("b", d[8:9])[0],
                      auth=d[9], ssid=d[11:11 + d[10]].decode(errors="replace"))
        if len(d) > 11 + d[10]:
            st["last_reason"] = d[11 + d[10]]
        return st

    def scan(self):
        d = self.command(CMD_SCAN, timeout=15.0)
        aps, n = [], 1
        for _ in range(d[0]):
            slen = d[n + 9]
            aps.append({"bssid": d[n:n + 6], "channel": d[n + 6],
                        "rssi": struct.unpack("b", d[n + 7:n + 8])[0], "auth": d[n + 8],
                        "ssid": d[n + 10:n + 10 + slen].decode(errors="replace")})
            n += 10 + slen
        return aps

    def connect(self, ssid, password="", save=False):
        s, p = ssid.encode(), password.encode()
        self.command(CMD_CONNECT, bytes([1 if save else 0, len(s)]) + s + bytes([len(p)]) + p)

    def disconnect(self, forget=False):
        self.command(CMD_DISCONNECT, bytes([1 if forget else 0]))

    def set_mac(self, mac):
        self.command(CMD_SET_MAC, mac, timeout=5.0)

    def stats(self):
        d = self.command(CMD_GET_STATS)
        v = struct.unpack("<8I", d[:32])
        return dict(zip(STATS_NAMES, v))

    @staticmethod
    def print_event(evt, d):
        if evt == EVT_BOOT:
            print("[event] bridge booted, protocol %d, mac %s" % (d[0], mac_str(d[1:7])))
        elif evt == EVT_LINK_UP:
            print("[event] link up: '%s' bssid %s channel %d" %
                  (d[8:8 + d[7]].decode(errors="replace"), mac_str(d[0:6]), d[6]))
        elif evt == EVT_LINK_DOWN:
            print("[event] link down, reason %d" % d[0])
        else:
            print("[event] 0x%02x %s" % (evt, d.hex()))
        sys.stdout.flush()


# ---- pretty printing ----
def print_scan(aps):
    print("%-32s %-17s %3s %5s  %s" % ("SSID", "BSSID", "CH", "RSSI", "SECURITY"))
    for ap in sorted(aps, key=lambda a: -a["rssi"]):
        print("%-32s %-17s %3d %5d  %s" % (ap["ssid"] or "<hidden>", mac_str(ap["bssid"]),
                                           ap["channel"], ap["rssi"], auth_str(ap["auth"])))


def print_status(st):
    print("state: %s" % STATE_NAMES.get(st["state"], st["state"]))
    if st.get("last_reason"):
        r = st["last_reason"]
        print("last disconnect reason: %d (%s)" % (r, REASON_NAMES.get(r, "see wifi_err_reason_t")))
    if st["state"] == 2:
        print("ssid: %s\nbssid: %s\nchannel: %d\nrssi: %d dBm\nsecurity: %s" %
              (st["ssid"], mac_str(st["bssid"]), st["channel"], st["rssi"], auth_str(st["auth"])))


def print_stats(s):
    for k, v in s.items():
        print("%-14s %d" % (k, v))


# ---- Linux TAP interface ----
TUNSETIFF = 0x400454CA
TUNSETCARRIER = 0x400454E2
IFF_TAP, IFF_NO_PI, IFF_UP = 0x0002, 0x1000, 0x1
SIOCGIFFLAGS, SIOCSIFFLAGS, SIOCSIFHWADDR, SIOCSIFMTU = 0x8913, 0x8914, 0x8924, 0x8922


def tap_open(ifname, mac):
    fd = os.open("/dev/net/tun", os.O_RDWR)
    ifr = fcntl.ioctl(fd, TUNSETIFF, struct.pack("16sH", ifname.encode(), IFF_TAP | IFF_NO_PI))
    ifname = ifr[:16].rstrip(b"\0").decode()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    name = ifname.encode()
    fcntl.ioctl(s, SIOCSIFHWADDR, struct.pack("16sH6s8x", name, 1, mac))   # ARPHRD_ETHER
    fcntl.ioctl(s, SIOCSIFMTU, struct.pack("16si", name, 1500))
    flags = struct.unpack("16sH", fcntl.ioctl(s, SIOCGIFFLAGS, struct.pack("16sH", name, 0))[:18])[1]
    fcntl.ioctl(s, SIOCSIFFLAGS, struct.pack("16sH", name, flags | IFF_UP))
    s.close()
    return fd, ifname


def tap_carrier(fd, on):
    try:
        fcntl.ioctl(fd, TUNSETCARRIER, struct.pack("i", 1 if on else 0))
    except OSError:
        pass   # kernel < 4.18


def run_tap(br, args):
    info = br.get_info()
    fd, ifname = tap_open(args.ifname, info["mac"])
    print("interface %s up, mac %s" % (ifname, mac_str(info["mac"])))

    st = br.get_status()
    tap_carrier(fd, st["state"] == 2)

    br.on_eth = lambda frame: os.write(fd, frame)

    def on_event(evt, d):
        if evt == EVT_LINK_UP:
            tap_carrier(fd, True)
        elif evt in (EVT_LINK_DOWN, EVT_BOOT):
            tap_carrier(fd, False)
        Bridge.print_event(evt, d)
    br.on_event = on_event

    if args.connect:
        br.connect(args.connect[0], args.connect[1] if len(args.connect) > 1 else "", args.save)

    def tap_reader():
        while True:
            frame = os.read(fd, 2048)
            if 14 <= len(frame) <= 1514:
                br.send_eth(frame)
    threading.Thread(target=tap_reader, daemon=True).start()

    print("commands: scan, status, connect SSID [PASS] [save], disconnect [forget], stats, quit")
    for line in sys.stdin:
        w = line.split()
        if not w:
            continue
        try:
            if w[0] == "scan":
                print_scan(br.scan())
            elif w[0] == "status":
                print_status(br.get_status())
            elif w[0] == "connect" and len(w) >= 2:
                save = w[-1] == "save" and len(w) >= 3
                if save:
                    w = w[:-1]
                br.connect(w[1], w[2] if len(w) > 2 else "", save)
            elif w[0] == "disconnect":
                br.disconnect(len(w) > 1 and w[1] == "forget")
            elif w[0] == "stats":
                print_stats(br.stats())
            elif w[0] in ("quit", "exit"):
                return
            else:
                print("?")
        except CmdError as e:
            print("error: %s" % e)
        sys.stdout.flush()
    # stdin closed (e.g. running in the background): keep bridging until killed
    threading.Event().wait()


def main():
    ap = argparse.ArgumentParser(description="esp_wifi serial bridge host tool")
    ap.add_argument("-p", "--port", default="/dev/ttyUSB0")
    ap.add_argument("-b", "--baud", type=int, default=921600)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info")
    sub.add_parser("status")
    sub.add_parser("scan")
    sub.add_parser("stats")
    p = sub.add_parser("connect")
    p.add_argument("ssid")
    p.add_argument("password", nargs="?", default="")
    p.add_argument("--save", action="store_true", help="store in flash, auto-connect on boot")
    p = sub.add_parser("disconnect")
    p.add_argument("--forget", action="store_true", help="erase stored credentials")
    p = sub.add_parser("setmac")
    p.add_argument("mac")
    p = sub.add_parser("tap")
    p.add_argument("--ifname", default="espwifi0")
    p.add_argument("--connect", nargs="+", metavar=("SSID", "PASS"))
    p.add_argument("--save", action="store_true")
    args = ap.parse_args()

    br = Bridge(args.port, args.baud)
    try:
        if args.cmd == "tap":
            run_tap(br, args)
            return
        # quiet during one-shot commands, except for the commands that care
        br.on_event = None
        info = br.get_info()
        if args.cmd == "info":
            print("protocol: %d\nfirmware: %s\nmac: %s\nmax frame: %d" %
                  (info["proto"], info["fw"], mac_str(info["mac"]), info["max_eth"]))
        elif args.cmd == "status":
            print_status(br.get_status())
        elif args.cmd == "scan":
            print_scan(br.scan())
        elif args.cmd == "stats":
            print_stats(br.stats())
        elif args.cmd == "connect":
            done = threading.Event()

            def on_event(evt, d):
                Bridge.print_event(evt, d)
                if evt == EVT_LINK_UP:
                    done.set()
            br.on_event = on_event
            br.connect(args.ssid, args.password, args.save)
            if not done.wait(20):
                print("not connected yet, bridge keeps trying in the background")
        elif args.cmd == "disconnect":
            br.disconnect(args.forget)
        elif args.cmd == "setmac":
            br.set_mac(bytes(int(x, 16) for x in args.mac.split(":")))
    except CmdError as e:
        sys.exit("error: %s" % e)


if __name__ == "__main__":
    main()
