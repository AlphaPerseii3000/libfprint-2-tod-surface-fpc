#!/usr/bin/env python3
"""
Probe & raw image capture tool for Microsoft Surface Type Cover Fingerprint Sensor
(VID 0x045e, PID 0x09c2 / 0x07e4 / 0x07e5 / 0x09c3, Interface 1: "FPC TSD TX").

Protocol recovered from Microsoft/FPC SurfaceFingerprintDriver.dll (v2.2.11.0):
  - Interface 1, Bulk OUT EP 0x04, Bulk IN EP 0x83 (64-byte packets)
  - 0x0001 (01 00): Identify sensor -> 6 bytes (hdr, status, hw_id)
  - 0x0005 (05 00): Query status    -> 4 bytes (hdr, status_word)
  - 0x0007 (07 00): Capture image   -> 64B packet 0 (hdr, err, img_size, 58px)
                                       + N packets (2B hdr, up to 62px)
  - 0x0008 (08 00): Cancel / reset  -> 4 bytes (08 10 00 00)
"""

import argparse
import ctypes
import struct
import sys
import time

VID = 0x045E
PIDS = (0x09C2, 0x09C3, 0x07E4, 0x07E5)
IFACE = 1
EP_IN = 0x83
EP_OUT = 0x04

SENSOR_MODELS = {
    0x0200: ("FPC1020", 192, 192),
    0x0210: ("FPC1021", 160, 160),
    0x1500: ("FPC1150", 80, 208),
    0x1400: ("FPC1140", 56, 192),
}


def decode_sensor(hw_id: int):
    if (hw_id & 0xFFF0) in SENSOR_MODELS:
        return SENSOR_MODELS[hw_id & 0xFFF0]
    if (hw_id & 0xFF0F) == 0x0101:
        return ("FPC1022", 112, 88)
    return (f"Unknown(0x{hw_id:04x})", 160, 160)


class LibUSB:
    def __init__(self):
        self.lib = ctypes.CDLL("libusb-1.0.so.0")
        self.lib.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.libusb_init.restype = ctypes.c_int
        self.lib.libusb_exit.argtypes = [ctypes.c_void_p]
        self.lib.libusb_open_device_with_vid_pid.argtypes = [
            ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint16
        ]
        self.lib.libusb_open_device_with_vid_pid.restype = ctypes.c_void_p
        self.lib.libusb_close.argtypes = [ctypes.c_void_p]
        self.lib.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_claim_interface.restype = ctypes.c_int
        self.lib.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_release_interface.restype = ctypes.c_int
        self.lib.libusb_bulk_transfer.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint8,
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_int),
            ctypes.c_uint,
        ]
        self.lib.libusb_bulk_transfer.restype = ctypes.c_int
        self.lib.libusb_strerror.argtypes = [ctypes.c_int]
        self.lib.libusb_strerror.restype = ctypes.c_char_p

        self.ctx = ctypes.c_void_p()
        rc = self.lib.libusb_init(ctypes.byref(self.ctx))
        if rc != 0:
            raise RuntimeError(f"libusb_init failed: {self.err(rc)}")
        self.handle = None

    def err(self, rc: int) -> str:
        return self.lib.libusb_strerror(rc).decode("utf-8", errors="replace")

    def open(self):
        for pid in PIDS:
            h = self.lib.libusb_open_device_with_vid_pid(self.ctx, VID, pid)
            if h:
                self.handle = h
                print(f"[+] Opened USB device {VID:04x}:{pid:04x}")
                break
        if not self.handle:
            raise PermissionError(
                "Could not open 045e:09c2 (device missing or permission denied on /dev/bus/usb). "
                "Try running with sudo or adding a udev rule."
            )
        rc = self.lib.libusb_claim_interface(self.handle, IFACE)
        if rc != 0:
            raise RuntimeError(f"claim_interface({IFACE}) failed: {self.err(rc)}")
        print(f"[+] Claimed Interface {IFACE} (FPC TSD TX)")

    def close(self):
        if self.handle:
            self.lib.libusb_release_interface(self.handle, IFACE)
            self.lib.libusb_close(self.handle)
            self.handle = None
        if self.ctx:
            self.lib.libusb_exit(self.ctx)
            self.ctx = None

    def write(self, data: bytes, timeout_ms: int = 2000) -> int:
        buf = (ctypes.c_uint8 * len(data))(*data)
        transferred = ctypes.c_int(0)
        rc = self.lib.libusb_bulk_transfer(
            self.handle, EP_OUT, buf, len(data), ctypes.byref(transferred), timeout_ms
        )
        if rc != 0:
            raise RuntimeError(f"bulk OUT failed: {self.err(rc)} (rc={rc})")
        return transferred.value

    def read(self, length: int, timeout_ms: int = 2000) -> bytes:
        buf = (ctypes.c_uint8 * length)()
        transferred = ctypes.c_int(0)
        rc = self.lib.libusb_bulk_transfer(
            self.handle, EP_IN, buf, length, ctypes.byref(transferred), timeout_ms
        )
        if rc != 0:
            raise RuntimeError(f"bulk IN failed: {self.err(rc)} (rc={rc})")
        return bytes(buf[: transferred.value])

    def flush(self):
        for _ in range(16):
            try:
                pkt = self.read(64, timeout_ms=200)
                if len(pkt) < 64:
                    break
            except RuntimeError:
                break

    def cancel(self):
        self.write(struct.pack("<H", 0x0008))
        time.sleep(0.015)
        try:
            resp = self.read(4, timeout_ms=500)
            print(f"[+] Cancel response: {resp.hex(' ')}")
            if resp != b"\x08\x10\x00\x00":
                self.flush()
        except RuntimeError as e:
            print(f"[!] Cancel read note: {e}")
            self.flush()

    def identify(self):
        self.write(struct.pack("<H", 0x0001))
        time.sleep(0.015)
        resp = self.read(6, timeout_ms=2000)
        w0, w1, hw_id = struct.unpack("<HHH", resp)
        name, w, h = decode_sensor(hw_id)
        print(
            f"[+] Identify (01 00) -> {resp.hex(' ')} | "
            f"hdr=0x{w0:04x} status=0x{w1:04x} hw_id=0x{hw_id:04x} => {name} ({w}x{h})"
        )
        return name, w, h, hw_id

    def get_status(self):
        self.write(struct.pack("<H", 0x0005))
        resp = self.read(4, timeout_ms=2000)
        w0, w1 = struct.unpack("<HH", resp)
        print(f"[+] Status   (05 00) -> {resp.hex(' ')} | hdr=0x{w0:04x} val=0x{w1:04x}")
        return w1

    def capture(self, width: int, height: int, wait_timeout_ms: int = 15000) -> bytes:
        expected = width * height
        self.cancel()
        time.sleep(0.015)
        print("[*] Waiting for finger on Type Cover sensor...")
        self.write(struct.pack("<H", 0x0007))
        time.sleep(0.010)

        pkt0 = self.read(64, timeout_ms=wait_timeout_ms)
        if len(pkt0) < 6:
            raise RuntimeError(f"Short initial packet: {pkt0.hex(' ')}")
        hdr, err, img_size = struct.unpack("<HHH", pkt0[:6])
        print(
            f"[+] First packet: hdr=0x{hdr:04x} err=0x{err:04x} "
            f"img_size={img_size} (expected {expected})"
        )
        if hdr == 0x1008 or err != 0:
            raise RuntimeError(f"Capture aborted/error: hdr=0x{hdr:04x} err=0x{err:04x}")

        total = min(img_size, expected)
        img = bytearray(pkt0[6 : 6 + min(58, total)])
        remaining = total - len(img)

        while remaining > 0:
            chunk = min(remaining + 2, 64)
            pkt = self.read(chunk, timeout_ms=10000)
            if len(pkt) <= 2:
                break
            if struct.unpack("<H", pkt[:2])[0] == 0x1008:
                raise RuntimeError("Capture cancelled mid-transfer")
            img.extend(pkt[2:])
            remaining = total - len(img)

        print(f"[+] Captured {len(img)} bytes of raw 8-bit grayscale image!")
        return bytes(img)


def fix_fpc_columns(img: bytes, width: int, height: int) -> bytes:
    """Reproduces the 8-column edge-stripe compensation from 0x1800089c0."""
    buf = bytearray(img)
    edge_sum = edge_cnt = norm_sum = norm_cnt = 0
    for y in range(height):
        row = y * width
        for x in range(width):
            v = buf[row + x]
            if x > 1 and x < width - 4 and (x % 8 == 0 or x % 8 == 7):
                edge_sum += v
                edge_cnt += 1
            else:
                norm_sum += v
                norm_cnt += 1
    if edge_cnt and norm_cnt:
        delta = (norm_sum // norm_cnt) - (edge_sum // edge_cnt)
        if 1 <= delta <= 28:
            for y in range(height):
                row = y * width
                for x in range(2, width - 4):
                    if x % 8 == 0 or x % 8 == 7:
                        v = buf[row + x]
                        if v < 255 - delta:
                            buf[row + x] = v + delta
    return bytes(buf)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture", metavar="OUT.pgm", help="Wait for finger and save raw PGM image")
    ap.add_argument("--no-fix", action="store_true", help="Skip 8-column stripe compensation")
    ap.add_argument("--timeout", type=int, default=15000, help="Finger wait timeout in ms")
    args = ap.parse_args()

    dev = LibUSB()
    try:
        dev.open()
        name, w, h, _ = dev.identify()
        dev.get_status()
        if args.capture:
            raw = dev.capture(w, h, wait_timeout_ms=args.timeout)
            if not args.no_fix and name in ("FPC1020", "FPC1021"):
                raw = fix_fpc_columns(raw, w, h)
            with open(args.capture, "wb") as f:
                f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
                f.write(raw)
            print(f"[+] Saved fingerprint image to {args.capture} ({w}x{h})")
    finally:
        dev.close()


if __name__ == "__main__":
    main()
