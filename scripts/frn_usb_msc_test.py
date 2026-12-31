#!/usr/bin/env python3
"""USB 2.0 Mass Storage (MSC BOT) host-side verification script for qemu-frn.

Exercises the FRN_USB_SOCK wire protocol against Pentax K10D (-M k10d, MB86S02 at
0x68000000) and Pentax K100D (-M k100d, compact MB86S02-family HDC at 0x73000000):
  1. High-Speed CONNECT (0x81, speed=0x02)
  2. BUS_RESET + GET_DESCRIPTOR (device, full config, strings 0/1/2)
  3. SET_ADDRESS(5), SET_CONFIGURATION(1), GET_CONFIGURATION == 1
  4. MSC class request GET_MAX_LUN (0xA1 0xFE) == 0
  5. SCSI INQUIRY, TEST UNIT READY, READ CAPACITY(10)
  6. SCSI READ(10) LBA 0 (512 B) and LBA 63..66 (2048 B), byte-verified vs card
  7. SCSI WRITE(10) + READ(10) roundtrip (single-sector and multi-sector),
     verified both over USB and directly in the SD card image file
  8. Optional --hotplug (K100D): verifies no-host boot reaches Initial Settings
     before hot-plugging the USB host socket

SPDX-License-Identifier: LGPL-2.0-or-later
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

MSG_NAMES = {
    MSG_BUS_RESET: "BUS_RESET",
    MSG_SETUP:     "SETUP",
    MSG_BULK_OUT:  "BULK_OUT",
    MSG_EP0_OUT:   "EP0_OUT",
    MSG_CONNECT:   "CONNECT",
    MSG_EP0_IN:    "EP0_IN",
    MSG_BULK_IN:   "BULK_IN",
    MSG_INT_IN:    "INT_IN",
    MSG_STALL:     "STALL",
}


def _fmt_msg(mtype, ep, pay, max_bytes=32):
    name = MSG_NAMES.get(mtype, "UNKNOWN")
    head = pay[:max_bytes].hex()
    if len(pay) > max_bytes:
        head += f"... (+{len(pay) - max_bytes}B)"
    return f"0x{mtype:02x}({name}) ep={ep} len={len(pay)} payload={head or '<empty>'}"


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
        self.s.sendall(struct.pack("<BBH", mtype, ep, len(payload)) + payload)

    def _recv_exact(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.s.recv(n - len(buf))
            if not chunk:
                raise EOFError("USB socket closed by QEMU")
            buf.extend(chunk)
        return bytes(buf)

    def recv_msg(self):
        mtype, ep, length = struct.unpack("<BBH", self._recv_exact(4))
        payload = self._recv_exact(length) if length else b""
        return mtype, ep, payload

    def recv_expect(self, expected_type):
        mtype, ep, pay = self.recv_msg()
        if mtype != expected_type:
            exp_name = MSG_NAMES.get(expected_type, "UNKNOWN")
            raise AssertionError(
                f"Expected msg 0x{expected_type:02x}({exp_name}), got {_fmt_msg(mtype, ep, pay)}"
            )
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
            raise AssertionError(
                f"Expected ZLP on ctrl_out, got len={len(zlp)} payload={zlp[:32].hex()}"
            )

    def bulk_out(self, ep, data):
        self.send_msg(MSG_BULK_OUT, ep, data)

    def recv_bulk_in(self, total_len):
        out = bytearray()
        while len(out) < total_len:
            out.extend(self.recv_expect(MSG_BULK_IN))
        return bytes(out)


def parse_msc_endpoints(cfg):
    bulk_in = bulk_out = None
    found_msc = False
    off = 0
    while off + 2 <= len(cfg):
        dlen, dtype = cfg[off], cfg[off + 1]
        if dlen < 2 or off + dlen > len(cfg):
            break
        if dtype == 4 and dlen >= 9:
            if (cfg[off + 5], cfg[off + 6], cfg[off + 7]) == (0x08, 0x06, 0x50):
                found_msc = True
        elif dtype == 5 and dlen >= 7 and (cfg[off + 3] & 0x03) == 2:
            addr = cfg[off + 2]
            if addr & 0x80:
                bulk_in = addr & 0x0f
            else:
                bulk_out = addr & 0x0f
        off += dlen
    assert found_msc, f"No MSC BOT interface in config descriptor ({cfg.hex()})"
    assert bulk_in is not None and bulk_out is not None, "Missing Bulk IN/OUT endpoints"
    return bulk_out, bulk_in


def scsi_csw_check(csw, tag, allow_check_cond=False):
    assert len(csw) >= 13, f"Short CSW len={len(csw)}"
    sig, rtag, resid, status = struct.unpack("<IIIB", csw[:13])
    assert sig == 0x53425355 and rtag == tag, f"Bad CSW header: {(hex(sig), rtag, resid, status)}"
    if allow_check_cond:
        assert status in (0, 1), f"Unexpected CSW status={status}"
    else:
        assert status == 0 and resid == 0, f"CSW failed: resid={resid} status={status}"
    return status


def run_suite(qemu, machine, fw, card_src, do_write=True, hotplug=False, slow_host=0.0):
    work = tempfile.mkdtemp(prefix=f"frn_usb_{machine}_")
    sock = os.path.join(work, "usb.sock")
    card = os.path.join(work, "card.img")
    shutil.copyfile(card_src, card)

    env = dict(os.environ, FRN_USB_SOCK=sock, FRN_SD=card)
    cmd = [qemu, "-M", machine, "-display", "none", "-bios", fw]
    if machine == "k10d":
        env.update(FRN_COMPANION="1", FRN_CAP_MODEL="1", FRN_GPIO107="0x00", FRN_CARD_SLOT="1")
        cmd.extend(["-audio", "none"])
    frames_dir = os.path.join(work, "frames")
    if hotplug:
        assert machine == "k100d", "--hotplug is supported on -M k100d"
        env["FRN_FRAMES"] = frames_dir

    log_path = os.path.join(work, "qemu.log")
    log = open(log_path, "wb")
    proc = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
    host = None
    try:
        if hotplug:
            deadline = time.monotonic() + 25.0
            f1 = os.path.join(frames_dir, "frame_0001.ppm")
            while not os.path.exists(f1):
                assert proc.poll() is None, "QEMU exited before Initial Settings painted"
                assert time.monotonic() < deadline, "Timed out waiting for no-host Initial Settings"
                time.sleep(0.1)
            print(f"[{machine}] hotplug: booted into Initial Settings with no host connected")

        host = UsbHost(sock)
        host.s.settimeout(60.0)
        ty, ep, pay = host.recv_msg()
        assert ty == MSG_CONNECT and pay == b"\x02", f"CONNECT mismatch: {_fmt_msg(ty, ep, pay)}"
        host.s.settimeout(15.0)

        host.bus_reset()

        dev = host.ctrl_in(0x80, 0x06, 0x0100, 0, 18)
        assert len(dev) == 18, f"DEVICE len={len(dev)}"
        vid, pid, bcd = struct.unpack_from("<HHH", dev, 8)
        exp_pid = 0x006E if machine == "k10d" else 0x0070
        assert vid == 0x0A17 and pid == exp_pid, f"Unexpected IDs {vid:04x}:{pid:04x}:{bcd:04x}"

        cfg_hdr = host.ctrl_in(0x80, 0x06, 0x0200, 0, 9)
        tot = struct.unpack_from("<H", cfg_hdr, 2)[0]
        cfg = host.ctrl_in(0x80, 0x06, 0x0200, 0, tot)
        ep_out, ep_in = parse_msc_endpoints(cfg)

        langs = host.ctrl_in(0x80, 0x06, 0x0300, 0, 4)
        langid = struct.unpack_from("<H", langs, 2)[0]
        s1 = host.ctrl_in(0x80, 0x06, 0x0301, langid, 64)[2:].decode("utf-16-le")
        s2 = host.ctrl_in(0x80, 0x06, 0x0302, langid, 64)[2:].decode("utf-16-le")
        assert s1 == "PENTAX Corporation", f"Unexpected manufacturer: {s1!r}"

        host.ctrl_out(0x00, 0x05, 5, 0)
        host.ctrl_out(0x00, 0x09, 1, 0)
        assert host.ctrl_in(0x80, 0x08, 0, 0, 1) == b"\x01"
        assert host.ctrl_in(0xA1, 0xFE, 0, 0, 1) == b"\x00"

        # SCSI INQUIRY
        cbw = struct.pack("<IIIBBB", 0x43425355, 1, 36, 0x80, 0, 6) + bytes([0x12, 0, 0, 0, 36, 0]) + bytes(10)
        host.bulk_out(ep_out, cbw)
        inq = host.recv_bulk_in(36)
        scsi_csw_check(host.recv_expect(MSG_BULK_IN), 1)
        assert inq[8:14] == b"PENTAX" and inq[16:30] == b"DIGITAL_CAMERA", f"Bad INQUIRY: {inq[8:36]!r}"

        # SCSI TEST UNIT READY: clear any initial Unit Attention (K100D returns
        # SK=06 ASC=29 on first TUR) via REQUEST SENSE and retry until ready (status=0)
        tur_ready = False
        for attempt in range(5):
            ttag = 20 + attempt * 2
            cbw = struct.pack("<IIIBBB", 0x43425355, ttag, 0, 0x00, 0, 6) + bytes(16)
            host.bulk_out(ep_out, cbw)
            st = scsi_csw_check(host.recv_expect(MSG_BULK_IN), ttag, allow_check_cond=True)
            if st == 0:
                tur_ready = True
                break
            stag = ttag + 1
            cbw = struct.pack("<IIIBBB", 0x43425355, stag, 18, 0x80, 0, 6) + bytes([0x03, 0, 0, 0, 18, 0]) + bytes(10)
            host.bulk_out(ep_out, cbw)
            host.recv_bulk_in(18)
            scsi_csw_check(host.recv_expect(MSG_BULK_IN), stag)
        assert tur_ready, "TEST UNIT READY did not return status=0 after 5 attempts"

        # SCSI READ CAPACITY(10)
        cbw = struct.pack("<IIIBBB", 0x43425355, 3, 8, 0x80, 0, 10) + bytes([0x25]) + bytes(15)
        host.bulk_out(ep_out, cbw)
        cap = host.recv_bulk_in(8)
        scsi_csw_check(host.recv_expect(MSG_BULK_IN), 3)
        last_lba, blk_sz = struct.unpack(">II", cap[:8])
        assert blk_sz == 512 and last_lba > 1000, f"Bad capacity: {(last_lba, blk_sz)}"

        # SCSI READ(10) LBA 0 (512 B) + LBA 63..66 (2048 B)
        for tag, lba, cnt in [(4, 0, 1), (5, 63, 4)]:
            nbytes = cnt * 512
            cdb = struct.pack(">BBIBHB", 0x28, 0, lba, 0, cnt, 0)
            cbw = struct.pack("<IIIBBB", 0x43425355, tag, nbytes, 0x80, 0, 10) + cdb + bytes(6)
            host.bulk_out(ep_out, cbw)
            got = host.recv_bulk_in(nbytes)
            scsi_csw_check(host.recv_expect(MSG_BULK_IN), tag)
            with open(card, "rb") as cf:
                cf.seek(lba * 512)
                exp = cf.read(nbytes)
            assert got == exp, f"READ(10) LBA {lba}x{cnt} mismatch"

        wr_summary = "skipped"
        if do_write:
            # SCSI WRITE(10) + READ(10) roundtrip (1 sector at LBA 1000, 4 sectors at LBA 2000)
            for idx, (lba, cnt) in enumerate([(1000, 1), (2000, 4)]):
                nbytes = cnt * 512
                pat = bytes(((i * 73 + (i >> 8) * 19 + lba + 7) & 0xff) for i in range(nbytes))
                wtag = 10 + idx * 2
                cdb = struct.pack(">BBIBHB", 0x2A, 0, lba, 0, cnt, 0)
                cbw = struct.pack("<IIIBBB", 0x43425355, wtag, nbytes, 0x00, 0, 10) + cdb + bytes(6)
                host.bulk_out(ep_out, cbw)
                for off in range(0, nbytes, 512):
                    if slow_host > 0.0 and cnt > 1 and off == 512:
                        time.sleep(slow_host)
                    host.bulk_out(ep_out, pat[off:off + 512])
                scsi_csw_check(host.recv_expect(MSG_BULK_IN), wtag)

                rtag = wtag + 1
                cdb = struct.pack(">BBIBHB", 0x28, 0, lba, 0, cnt, 0)
                cbw = struct.pack("<IIIBBB", 0x43425355, rtag, nbytes, 0x80, 0, 10) + cdb + bytes(6)
                host.bulk_out(ep_out, cbw)
                got = host.recv_bulk_in(nbytes)
                scsi_csw_check(host.recv_expect(MSG_BULK_IN), rtag)
                assert got == pat, f"WRITE/READ roundtrip mismatch at LBA {lba}x{cnt}"
                with open(card, "rb") as cf:
                    cf.seek(lba * 512)
                    assert cf.read(nbytes) == pat, f"Card image mismatch after WRITE(10) LBA {lba}x{cnt}"
            wr_summary = "1x512B + 4x512B OK" + (f" (slow_host={slow_host:.1f}s)" if slow_host > 0.0 else "")

        print(
            f"PASS [{machine}] {vid:04x}:{pid:04x} bcd={bcd:04x} {s2!r} "
            f"ep_out={ep_out} ep_in={ep_in} cap={last_lba + 1}x{blk_sz} "
            f"READ(10)=OK WRITE(10)={wr_summary}"
        )
    except Exception:
        log.flush()
        with open(log_path, "rb") as lf:
            tail = lf.read()[-2000:].decode("utf-8", errors="replace")
        print(f"--- qemu.log tail ({machine}) ---\n{tail}", file=sys.stderr)
        raise
    finally:
        if host is not None:
            host.close()
        proc.kill()
        proc.wait()
        log.close()
        shutil.rmtree(work, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description="Verify USB 2.0 MSC BOT on qemu-system-frn (-M k10d / -M k100d)")
    ap.add_argument("--qemu", required=True, help="Path to qemu-system-frn")
    ap.add_argument("--machine", required=True, choices=["k10d", "k100d"])
    ap.add_argument("--fw", required=True, help="Path to firmware binary (FWDC162B.BIN or FWDC156B.BIN)")
    ap.add_argument("--card", required=True, help="Path to FAT SD card image")
    ap.add_argument("--skip-write", action="store_true", help="Skip SCSI WRITE(10) roundtrip test")
    ap.add_argument("--hotplug", action="store_true", help="Test no-host boot + live hot-plug (k100d)")
    ap.add_argument("--slow-host", type=float, default=0.0,
                    help="Pause N seconds mid-multi-sector WRITE(10) before sending packet 2+")
    args = ap.parse_args()
    run_suite(args.qemu, args.machine, args.fw, args.card,
              do_write=not args.skip_write, hotplug=args.hotplug, slow_host=args.slow_host)


if __name__ == "__main__":
    main()
