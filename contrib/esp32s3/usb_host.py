"""USB host for the QEMU ESP32-S3 USB OTG model (hw/usb/esp32s3_usb_otg.c).

It does what a PC does with the UNO R4 WiFi's USB-C port: bus reset, enumeration,
CDC-ACM (line coding, DTR) and HID (feature reports, IN reports), over the model's
link of USB transactions on a TCP chardev.

    usb_host.py PORT [--seconds S] [--touch1200 T] [--download]

prints the descriptors, the bridge version (HID GET_FEATURE), the ESP32-S3 log
(HID IN reports) and what arrives on the CDC (the RA4M1's Serial), sends a test
line on the CDC, sets 1200 bps at T seconds (and 115200 one second later), and
with --download ends with HID SET_FEATURE [0xAA].
"""

import argparse
import socket
import struct
import sys
import time

NAK_RETRY_S = 0.001
TIMEOUT_S = 5.0


class Link:
    """One USB transaction per call, as frames of type, endpoint, length, data."""

    def __init__(self, port):
        deadline = time.time() + 30
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", port))
                break
            except OSError:
                if time.time() > deadline:
                    raise
                time.sleep(0.2)

    def _recv(self, n):
        buf = b""
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("QEMU closed the USB link")
            buf += chunk
        return buf

    def transact(self, kind, ep, data=b"", want=0):
        length = want if kind == "I" else len(data)
        self.sock.sendall(struct.pack("<cBH", kind.encode(), ep, length) + data)
        rtype, _rep, rlen = struct.unpack("<cBH", self._recv(4))
        payload = self._recv(rlen) if rlen else b""
        return rtype.decode(), payload

    def until_ack(self, kind, ep, data=b"", want=0, timeout=TIMEOUT_S):
        """Repeat a transaction while the device NAKs it, as a host does."""
        deadline = time.time() + timeout
        while True:
            rtype, payload = self.transact(kind, ep, data, want)
            if rtype == "A":
                return payload
            if rtype == "T":
                raise RuntimeError(f"EP{ep} {kind}: STALL")
            if time.time() > deadline:
                raise TimeoutError(f"EP{ep} {kind}: NAK for {timeout} s")
            time.sleep(NAK_RETRY_S)


class Host:
    def __init__(self, link):
        self.link = link

    def control(self, bm, req, value, index, length=0, data=b""):
        """A control transfer: SETUP, data stage, status stage."""
        setup = struct.pack("<BBHHH", bm, req, value, index, length if bm & 0x80 else len(data))
        self.link.until_ack("S", 0, setup)
        if bm & 0x80:
            got = b""
            while len(got) < length:
                pkt = self.link.until_ack("I", 0, want=64)
                got += pkt
                if len(pkt) < 64:
                    break
            self.link.until_ack("O", 0, b"")          # status
            return got
        for i in range(0, len(data), 64):
            self.link.until_ack("O", 0, data[i:i + 64])
        self.link.until_ack("I", 0, want=0)          # status
        return b""

    def enumerate(self):
        self.link.until_ack("R", 0, timeout=30)      # NAK while the device keeps D+ off
        dev = self.control(0x80, 6, 0x0100, 0, 18)
        self.control(0x00, 5, 1, 0)                  # SET_ADDRESS
        head = self.control(0x80, 6, 0x0200, 0, 9)
        total = struct.unpack_from("<H", head, 2)[0]
        config = self.control(0x80, 6, 0x0200, 0, total)
        strings = {}
        for idx in (dev[14], dev[15], dev[16]):
            if idx:
                raw = self.control(0x80, 6, 0x0300 | idx, 0x0409, 255)
                strings[idx] = raw[2:raw[0]].decode("utf-16-le")
        self.control(0x00, 9, 1, 0)                  # SET_CONFIGURATION 1
        vid, pid, bcd = struct.unpack_from("<HHH", dev, 8)
        return vid, pid, bcd, strings, dev, config


def interfaces(config):
    """(number, class) of each interface descriptor, and the endpoint addresses."""
    itfs, eps, i = [], [], 0
    while i < len(config):
        length, dtype = config[i], config[i + 1]
        if dtype == 4:
            itfs.append((config[i + 2], config[i + 5]))
        elif dtype == 5:
            eps.append(config[i + 2])
        i += length
    return itfs, eps


def set_line_coding(host, itf, baud):
    host.control(0x21, 0x20, 0, itf, data=struct.pack("<IBBB", baud, 0, 0, 8))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", type=int)
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--touch1200", type=float, default=None)
    ap.add_argument("--download", action="store_true")
    args = ap.parse_args()

    host = Host(Link(args.port))
    vid, pid, bcd, strings, _dev, config = host.enumerate()
    itfs, eps = interfaces(config)
    print(f"usb: {vid:04x}:{pid:04x} bcdDevice {bcd:04x} {strings}", flush=True)
    print(f"usb: interfaces {itfs}, endpoints {[hex(e) for e in eps]}", flush=True)

    cdc = next(n for n, cls in itfs if cls == 0x02)
    hid = next(n for n, cls in itfs if cls == 0x03)
    set_line_coding(host, cdc, 115200)
    host.control(0x21, 0x22, 0x0003, cdc)            # SET_CONTROL_LINE_STATE: DTR, RTS
    version = host.control(0xA1, 0x01, 0x0300, hid, 64)   # HID GET_REPORT, feature
    print(f"usb: bridge version (HID GET_FEATURE) {'.'.join(str(b) for b in version)}",
          flush=True)

    start = time.time()
    replies = {}
    log, serial, sent_test, touched, restored = b"", b"", False, False, False
    while time.time() - start < args.seconds:
        now = time.time() - start
        rtype, pkt = host.link.transact("I", 3, want=64)     # HID IN: the ESP32-S3 log
        replies[("hid", rtype)] = replies.get(("hid", rtype), 0) + 1
        if rtype == "A":
            log += pkt.rstrip(b"\0")
            while b"\n" in log:
                line, log = log.split(b"\n", 1)
                print("esp32s3| " + line.decode(errors="replace").rstrip("\r"), flush=True)
        rtype, pkt = host.link.transact("I", 2, want=64)     # CDC IN: the RA4M1 Serial
        replies[("cdc", rtype)] = replies.get(("cdc", rtype), 0) + 1
        if rtype == "A" and pkt:
            serial += pkt
            while b"\n" in serial:
                line, serial = serial.split(b"\n", 1)
                print("cdc   | " + line.decode(errors="replace").rstrip("\r"), flush=True)
        if not sent_test and now > 3:
            host.link.until_ack("O", 2, b"hello RA4M1 from the USB host\n")
            print("usb: sent a line on the CDC", flush=True)
            sent_test = True
        if args.touch1200 is not None and not touched and now > args.touch1200:
            set_line_coding(host, cdc, 1200)
            print("usb: CDC line coding 1200 bps", flush=True)
            touched = True
        if touched and not restored and now > args.touch1200 + 1:
            set_line_coding(host, cdc, 115200)
            print("usb: CDC line coding 115200 bps", flush=True)
            restored = True
        time.sleep(0.002)

    print(f"usb: IN replies {replies}", flush=True)
    if args.download:
        print("usb: HID SET_FEATURE [0xAA]", flush=True)
        # TinyUSB ACKs the status stage and then runs the callback, which restarts.
        host.control(0x21, 0x09, 0x0300, hid, data=bytes([0xAA]) + bytes(63))
        print("usb: SET_FEATURE acknowledged", flush=True)
        deadline = time.time() + 2
        while time.time() < deadline:
            rtype, pkt = host.link.transact("I", 3, want=64)
            if rtype == "A":
                log += pkt.rstrip(b"\0")
                while b"\n" in log:
                    line, log = log.split(b"\n", 1)
                    print("esp32s3| " + line.decode(errors="replace").rstrip("\r"), flush=True)
            time.sleep(0.002)
        rtype, _ = host.link.transact("R", 0)
        print(f"usb: bus reset after 2 s: {'device attached' if rtype == 'A' else 'no device'}",
              flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
