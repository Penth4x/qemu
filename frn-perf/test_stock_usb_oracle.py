#!/usr/bin/env python3
"""Unmodified Pentax K10D 1.31 stock firmware USB 2.0 + MSC Bulk-Only DMA oracle.

Exercises the MB86S02 HDC model (hw/frn/k10d_usb.c) against unmodified stock 1.31
(FWDC162B.BIN) with zero host wall-clock sleeps:
  1. CONNECT (High-Speed 0x02) via FRN_GPIO107=0x00 (port7.7 USB VBUS detect)
  2. BUS_RESET (model-side TRSTRCY recovery holdoff, 0 ms host sleep)
  3. GET_DESCRIPTOR(device) -> VID=0x0a17 PID=0x006e bcdDevice=0x0131
  4. GET_DESCRIPTOR(config) -> 9B header + full 39B MSC BOT config
  5. GET_DESCRIPTOR(string 0, 1, 2) -> 0x0409, 'PENTAX Corporation', 'K10D'
  6. SET_ADDRESS(5) + SET_CONFIGURATION(1) + GET_CONFIGURATION -> 0x01
  7. MSC class request GET_MAX_LUN (0xA1 0xFE) -> 0x00
  8. MSC Bulk SCSI INQUIRY (EP2 OUT PIO -> EP1 IN DMAC ch1) -> PENTAX DIGITAL_CAMERA 1.31
  9. MSC Bulk SCSI TEST UNIT READY, READ CAPACITY(10), READ(10) LBA 0 == card.img[:512]

Usage:
  test_stock_usb_oracle.py <qemu-system-frn> <FWDC162B.BIN> <card.img> [--repeats N] [--jit-too]
"""
import argparse
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time

MSG_BUS_RESET = 0x01
MSG_SETUP     = 0x02
MSG_BULK_OUT  = 0x03
MSG_EP0_OUT   = 0x04

MSG_CONNECT   = 0x81
MSG_EP0_IN    = 0x82
MSG_BULK_IN   = 0x83
MSG_INT_IN    = 0x84
MSG_STALL     = 0x85


class UsbHost:
    def __init__(self, sock_path, connect_timeout=15.0):
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        deadline = time.monotonic() + connect_timeout
        while True:
            try:
                self.s.connect(sock_path)
                break
            except (FileNotFoundError, ConnectionRefusedError):
                if time.monotonic() > deadline:
                    raise TimeoutError(f"Could not connect to {sock_path}")
                time.sleep(0.05)

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def send_msg(self, mtype, ep=0, payload=b""):
        hdr = struct.pack("<BBH", mtype, ep, len(payload))
        self.s.sendall(hdr + payload)

    def _recv_exact(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.s.recv(n - len(buf))
            if not chunk:
                raise EOFError("USB socket closed by QEMU")
            buf.extend(chunk)
        return bytes(buf)

    def recv_msg(self):
        hdr = self._recv_exact(4)
        mtype, ep, length = struct.unpack("<BBH", hdr)
        payload = self._recv_exact(length) if length else b""
        return mtype, ep, payload

    def recv_expect(self, expected_type):
        mtype, ep, pay = self.recv_msg()
        if mtype != expected_type:
            raise AssertionError(f"Expected msg 0x{expected_type:02x}, got 0x{mtype:02x} ep={ep} len={len(pay)}")
        return pay

    def bus_reset(self):
        self.send_msg(MSG_BUS_RESET, 0, b"")

    def ctrl_in(self, bm, req, val, idx, length):
        setup = struct.pack("<BBHHH", bm, req, val, idx, length)
        self.send_msg(MSG_SETUP, 0, setup)
        data = bytearray()
        while len(data) < length:
            pkt = self.recv_expect(MSG_EP0_IN)
            data.extend(pkt)
            if len(pkt) < 64:
                break
        return bytes(data)

    def ctrl_out(self, bm, req, val, idx, data=b""):
        setup = struct.pack("<BBHHH", bm, req, val, idx, len(data))
        self.send_msg(MSG_SETUP, 0, setup)
        if data:
            self.send_msg(MSG_EP0_OUT, 0, data)
        zlp = self.recv_expect(MSG_EP0_IN)
        if zlp != b"":
            raise AssertionError(f"Expected ZLP on ctrl_out, got {len(zlp)} bytes")

    def bulk_out(self, data):
        self.send_msg(MSG_BULK_OUT, 2, data)


def run_once(qemu, fw, card_src, work_base, tag, extra_env):
    work = tempfile.mkdtemp(prefix=f"k10d_usb_oracle_{tag}_", dir=work_base)
    sock = os.path.join(work, "usb.sock")
    card = os.path.join(work, "card.img")
    shutil.copyfile(card_src, card)
    env = dict(os.environ, FRN_USB_SOCK=sock, FRN_COMPANION="1", FRN_CAP_MODEL="1",
               FRN_GPIO107="0x00", FRN_SD=card, FRN_CARD_SLOT="1", **extra_env)
    log_path = os.path.join(work, "qemu.log")
    log = open(log_path, "wb")
    p = subprocess.Popen(
        [qemu, "-M", "k10d", "-display", "none", "-audio", "none", "-bios", fw],
        env=env, stdout=log, stderr=subprocess.STDOUT,
    )
    h = None
    try:
        h = UsbHost(sock)
        h.s.settimeout(60.0)
        ty, _, pay = h.recv_msg()
        assert ty == MSG_CONNECT and pay == b"\x02", f"CONNECT mismatch: 0x{ty:02x} {pay.hex()}"
        h.s.settimeout(15.0)

        # Back-to-back BUS_RESET + SETUP with zero wall-clock sleep
        h.bus_reset()

        dev = h.ctrl_in(0x80, 0x06, 0x0100, 0, 18)
        assert len(dev) == 18, f"DEVICE len={len(dev)}"
        vid, pid, bcd = struct.unpack_from("<HHH", dev, 8)
        assert (vid, pid, bcd) == (0x0A17, 0x006E, 0x0131), f"DEVICE IDs: {vid:04x}:{pid:04x}:{bcd:04x}"

        cfg_hdr = h.ctrl_in(0x80, 0x06, 0x0200, 0, 9)
        tot = struct.unpack_from("<H", cfg_hdr, 2)[0]
        cfg = h.ctrl_in(0x80, 0x06, 0x0200, 0, tot)
        assert len(cfg) == 39, f"CONFIG len={len(cfg)}"

        langs = h.ctrl_in(0x80, 0x06, 0x0300, 0, 4)
        langid = struct.unpack_from("<H", langs, 2)[0]
        s1 = h.ctrl_in(0x80, 0x06, 0x0301, langid, 64)[2:].decode("utf-16-le")
        s2 = h.ctrl_in(0x80, 0x06, 0x0302, langid, 64)[2:].decode("utf-16-le")
        assert s1 == "PENTAX Corporation" and s2 == "K10D", (s1, s2)

        h.ctrl_out(0x00, 0x05, 5, 0)
        h.ctrl_out(0x00, 0x09, 1, 0)
        assert h.ctrl_in(0x80, 0x08, 0, 0, 1) == b"\x01"

        lun = h.ctrl_in(0xA1, 0xFE, 0, 0, 1)
        assert lun == b"\x00", f"GET_MAX_LUN={lun.hex()}"

        # Bulk SCSI INQUIRY (EP2 PIO -> EP1 DMAC ch1)
        cbw1 = struct.pack("<IIIBBB", 0x43425355, 1, 36, 0x80, 0, 6) + bytes([0x12, 0, 0, 0, 36, 0]) + bytes(10)
        h.bulk_out(cbw1)
        inq = h.recv_expect(MSG_BULK_IN)
        csw1 = h.recv_expect(MSG_BULK_IN)
        assert len(inq) == 36 and inq[8:14] == b"PENTAX" and inq[16:30] == b"DIGITAL_CAMERA" and inq[32:36] == b"1.31"
        assert struct.unpack("<IIIB", csw1[:13]) == (0x53425355, 1, 0, 0)

        # Bulk SCSI TEST UNIT READY
        cbw2 = struct.pack("<IIIBBB", 0x43425355, 2, 0, 0x00, 0, 6) + bytes(16)
        h.bulk_out(cbw2)
        csw2 = h.recv_expect(MSG_BULK_IN)
        assert struct.unpack("<IIIB", csw2[:13]) == (0x53425355, 2, 0, 0)

        # Bulk SCSI READ CAPACITY(10)
        cbw3 = struct.pack("<IIIBBB", 0x43425355, 3, 8, 0x80, 0, 10) + bytes([0x25]) + bytes(15)
        h.bulk_out(cbw3)
        cap = h.recv_expect(MSG_BULK_IN)
        csw3 = h.recv_expect(MSG_BULK_IN)
        last_lba, blk_sz = struct.unpack(">II", cap[:8])
        assert blk_sz == 512 and last_lba > 0
        assert struct.unpack("<IIIB", csw3[:13]) == (0x53425355, 3, 0, 0)

        # Bulk SCSI READ(10) LBA 0 (512 bytes)
        cdb4 = struct.pack(">BBIBHB", 0x28, 0, 0, 0, 1, 0)
        cbw4 = struct.pack("<IIIBBB", 0x43425355, 4, 512, 0x80, 0, 10) + cdb4 + bytes(6)
        h.bulk_out(cbw4)
        sec0 = h.recv_expect(MSG_BULK_IN)
        csw4 = h.recv_expect(MSG_BULK_IN)
        with open(card_src, "rb") as cf:
            exp_sec0 = cf.read(512)
        assert sec0 == exp_sec0, f"READ(10) LBA 0 mismatch (len={len(sec0)})"
        assert struct.unpack("<IIIB", csw4[:13]) == (0x53425355, 4, 0, 0)

        return (dev.hex(), cfg.hex(), s1, s2, lun.hex(), inq.hex(), (last_lba, blk_sz), sec0.hex())
    finally:
        if h is not None:
            h.close()
        p.kill()
        p.wait()
        log.close()
        shutil.rmtree(work, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("qemu")
    ap.add_argument("fw")
    ap.add_argument("card")
    ap.add_argument("--repeats", type=int, default=2)
    ap.add_argument("--jit-too", action="store_true")
    args = ap.parse_args()

    work_base = os.environ.get("TMPDIR", "/home/memorai/.cache")
    modes = [("def", {})] + ([("jit", {"FRN_JIT": "1"})] if args.jit_too else [])
    baseline = None
    for mode, extra in modes:
        for i in range(1, args.repeats + 1):
            t0 = time.monotonic()
            res = run_once(args.qemu, args.fw, args.card, work_base, f"{mode}{i}", extra)
            dt = time.monotonic() - t0
            print(f"PASS {mode}{i} ({dt:.2f}s): VID:PID=0a17:006e s1={res[2]!r} s2={res[3]!r} "
                  f"lun={res[4]} cap={res[6]} sec0=512B_MATCH")
            if baseline is None:
                baseline = res
            else:
                assert res == baseline, f"Non-deterministic output on {mode}{i}!"
    print(f"ALL {len(modes) * args.repeats} RUNS BIT-IDENTICAL & PASS!")


if __name__ == "__main__":
    main()
