#!/usr/bin/env python3
"""
juliet.py - JULIET without the buttons: the same telecommands and decoding,
from a script or the command line. For the radiation test it is used by
radtest.py (DUT C); it also works on its own.

Protocol (copied from JULIET-main: Build_UART_msg.py, SPP.py, PUS.py,
Command_Data.py, Juliet_App.py):
    frame = COBS( SPP header (6) + PUS TC header (5) + data + CRC-16 ) + 0x00
    SPP:  version 0, TC, secondary header, APID 22, sequence flags 3, count 0
    PUS:  version 2, ack flags 0xF, service, subtype, source ID 100
    CRC:  CRC-16/IBM-3740 (CCITT-FALSE), over SPP+PUS+data, big endian
    UART: 115200 8N1

Received frames are split at 0x00, COBS-decoded and sorted as JULIET does:
    PUS 1   acknowledgements (accepted / started / executed / finished, ok or fail)
    PUS 3   housekeeping report (subtype 25): SID 1 ACC, 2 MAG, 3 GYRO, 4 PRES,
            5 ERR, 6 TIMESTAMP
    PUS 17  are-you-alive / connection test reports
    no PUS header, first data byte 0x09: constant-bias science data
            (counter, then per point: gain(2 bit) + value(22 bit signed) per probe,
            volts = value * 10 / 131072)
    no PUS header, other first byte: reply to a function (PUS 8), logged raw

Logs (in --logdir): frames.log (every frame in and out, hex + meaning),
cb_data.csv (science points), hk_data.csv (housekeeping).

Command line:
    python3 juliet.py --port /dev/ttyUSB0 alive
    python3 juliet.py --port /dev/ttyUSB0 "cb on" "wait 60s" "cb off"
    python3 juliet.py --port /dev/ttyUSB0 --script test.txt      # one command per line
    python3 juliet.py --port /dev/ttyUSB0 listen                  # only log what comes in

Commands (one per line in a script; also usable as "juliet ..." steps in radtest.py):
    alive                          PUS 17,1 are-you-alive
    conn_test                      PUS 17,3 on-board connection test
    hk <id>                        PUS 3,27 one-shot housekeeping report
                                   (id: 1 ACC, 2 MAG, 3 GYRO, 5 ERR, 6 TIMESTAMP)
    hk_period <id> <count> <unit>  PUS 3,31 periodic HK every count x unit,
                                   unit = 1/256s, 1/4s, 1s or 64s, count 0..63
                                   (or hk_period <id> <raw code>)
    hk_get_period <id>             PUS 3,33
    cb on | cb off                 constant-bias mode on/off            (fn 0x08 / 0x10)
    cb_voltage <probe1> <probe2>   constant-bias DAC codes, 16 bit each (fn 0x1C)
    cb_get_voltage                                                      (fn 0x20)
    sweep <n_sweeps> <period>      activate sweep                       (fn 0x54)
    steps <n>                      sweep: number of steps               (fn 0x61)
    samples_per_step <cb> <sweep>  for constant-bias mode and sweep mode, 16 bit each (fn 0x74)
    skip <cb> <sweep>              skipped samples, same layout         (fn 0x84)
    samples_per_point <cb> <sweep>                                      (fn 0x94)
    points <cb> <sweep>            points per step                      (fn 0xA4)
        (these five also take one raw 32-bit value, as JULIET: high 16 = first, low 16 = second)
    get_steps | get_samples_per_step | get_skip | get_samples_per_point | get_points
                                   read back the sweep settings  (fn 0x68 0x78 0x88 0x98 0xA8)
    sweep_count                    sweep activation counter             (fn 0x58)
    table_voltage <table> <step> <value>   one sweep-table value        (fn 0xB4)
                                   (the FPGA takes table 1 or 2 = probe 1 or 2)
    table_get <table> <step>                                            (fn 0xBA)
    copy_table <table>             sweep table FRAM -> FPGA (uC)        (fn 0xE0)
    gain <g>                       preamplifier gain (uC)               (fn 0x41)
    calibration <c>                probe calibration (uC)               (fn 0x31)
    macro <subop>                  macro sweep / bias configuration     (fn 0xD1)
    reboot                         reboot the uC                        (fn 0xF3)
    fm <byte> <byte> ...           any PUS 8,1 function: raw data bytes (hex or decimal)
    raw <service> <subtype> <byte> ...   any telecommand
    wait <time>                    10, 10s, 5m, 1h (only in scripts / command line)

Checked against the System A FPGA (LP-Software-FPGA, General_Controller.vhd):
  * every function ID is the FPGA command byte (command << 3 | payload
    length), e.g. 0x1C = command 3 with 4 payload bytes; the uC forwards it
    as B5 43 <fn> <payload> 0A. Match for 0x08 0x10 0x1C 0x20 0x54 0x58 0x61
    0x68 0x74 0x78 0x84 0x88 0x94 0x98 0xA4 0xA8 0xB4 0xBA 0xE9 0xF2 0xF9.
  * 0x31/0x38 (calibration), 0x41/0x48 (gain), 0xE0 (copy table) and
    0xF3..0xF5 (reboot / images) have no command in this FPGA (it would count
    them as "unknown command"): they must be handled by the uC firmware.
    0xF3 would even read as "set HK period" (command 30) if it reached the FPGA.
  * science data: the FPGA sends B5 43 09 + counter(16) + G1(2) + probe1(22)
    + G2(2) + probe2(22) + 0A per point; the uC groups the points into one
    packet (0x09, counter, 6 bytes per point), decoded below.

Differences from JULIET (on purpose):
  * "gain" sends function 0x41 (SET_GAIN). JULIET's get_FM_SET_GAIN() sends
    0x61 (SET_SWT_STEPS) by mistake.
  * the second probe value of the science data is sign-corrected like the
    first (JULIET writes Sc_val1 - 4194304 for probe 2, a typo).

Needs pyserial only (sudo apt install python3-serial).
"""

import argparse
import csv
import datetime as dt
import os
import sys
import threading
import time
from typing import Optional

#import juliet as j
#j.cmd_listen 

APID = 22
SOURCE_ID = 100
ACK_FLAGS = 0x0F
BAUD = 115200

# function IDs (Command_Data.py, Function_ID)
FN = dict(
    EN_CB_MODE=0x08, DIS_CB_MODE=0x10, SET_CB_VOL_LVL=0x1C, GET_CB_VOL_LVL=0x20,
    SET_CALIBRATION=0x31, GET_CALIBRATION=0x38, SET_GAIN=0x41, GET_GAIN=0x48,
    SWT_ACTIVATE_SWEEP=0x54, GET_SWT_SWEEP_CNT=0x58,
    SET_SWT_VOL_LVL=0xB4, SET_SWT_STEPS=0x61, SET_SWT_SAMPLES_PER_STEP=0x74,
    SET_SWT_SAMPLE_SKIP=0x84, SET_SWT_SAMPLES_PER_POINT=0x94, SET_SWT_NPOINTS=0xA4,
    GET_SWT_VOL_LVL=0xBA, GET_SWT_STEPS=0x68, GET_SWT_SAMPLES_PER_STEP=0x78,
    GET_SWT_SAMPLE_SKIP=0x88, GET_SWT_SAMPLES_PER_POINT=0x98, GET_SWT_NPOINTS=0xA8,
    COPY_SWT_FRAM_TO_FPGA=0xE0, GET_PERIOD_HK=0xE9, SET_PERIOD_HK=0xF2,
    REBOOT_DEVICE=0xF3, JUMP_TO_IMAGE=0xF4, LOAD_TO_IMAGE=0xF5, GET_SENSOR_DATA=0xF9,
    MACRO_SWEEP_BIAS_CONFIG=0xD1,
)
FN_NAME = {v: k for k, v in FN.items()}
SCIENCE_CB = 0x09  # first data byte of a constant-bias science packet

# argument IDs (Command_Data.py, Argument_ID)
ARG = dict(TABLE_ID=0x01, STEP_ID=0x02, SW_VOL_LVL=0x03, N_STEPS=0x04, N_SKIP=0x05,
           N_F=0x06, N_POINTS=0x07, N_SAMPLES_PER_STEP=0x08, CB_VOL_LVL=0x09,
           SW_N_SWEEPS=0x0A, MACRO_SUBOP=0x0B, SW_PERIOD=0x0C, PREAMPLIFIER_GAIN=0x0D,
           PROBE_CALIBRATION=0x0E)

# PUS services / subtypes (PUS.py)
S_VERIFY, S_HK, S_FM, S_TEST = 1, 3, 8, 17
ACK_NAMES = {1: "ACK ACCEPT OK", 2: "ACK ACCEPT FAIL", 3: "ACK START OK",
             5: "ACK EXE OK", 7: "ACK FINISH OK", 8: "ACK FINISH FAIL"}
HK_SID = {1: "ACC", 2: "MAG", 3: "GYRO", 4: "PRES", 5: "ERR", 6: "TIMESTAMP"} # no 4 in the FPGA

# framing - using crc16 and cobs as in Juliet's Build_UART_msg.py
def crc16(data: bytes) -> int:
    """CRC-16/IBM-3740 (CCITT-FALSE): poly 0x1021, init 0xFFFF."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray()
    block = bytearray()
    for b in data:
        if b == 0:
            out.append(len(block) + 1)
            out += block
            block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:
                out.append(255)
                out += block
                block = bytearray()
    out.append(len(block) + 1)
    out += block
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0:
            raise ValueError("zero byte inside COBS data")
        i += 1
        out += data[i:i + code - 1]
        if len(data[i:i + code - 1]) != code - 1:
            raise ValueError("COBS block runs past the end")
        i += code - 1
        if code < 255 and i < len(data):
            out.append(0)
    return bytes(out)


def build_tc(service: int, subtype: int, data=b"") -> bytes:
    """Complete UART frame of a telecommand, as JULIET's build_msg_SPP_PUS_Data_CRC()."""
    data = bytes(data)
    dl = 5 + len(data) + 1
    spp = bytes([(0 << 5) | (1 << 4) | (1 << 3) | ((APID >> 8) & 0x03), APID & 0xFF,
                 (3 << 6), 0x00, (dl >> 8) & 0xFF, dl & 0xFF])
    pus = bytes([(2 << 4) | ACK_FLAGS, service, subtype, (SOURCE_ID >> 8) & 0xFF, SOURCE_ID & 0xFF])
    msg = spp + pus + data
    return cobs_encode(msg + crc16(msg).to_bytes(2, "big")) + b"\x00"


def u32(v: int) -> list:
    v = int(v) & 0xFFFFFFFF
    return [(v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF]


def num(s: str) -> int:
    return int(s, 0)


def pair(a: list) -> int:
    """'<hi> <lo>' -> hi<<16 | lo (two 16-bit values), or '<raw32>' as JULIET."""
    if len(a) >= 2:
        return ((num(a[0]) & 0xFFFF) << 16) | (num(a[1]) & 0xFFFF)
    return num(a[0])


# HK period code (System A FPGA General_Controller): bits 7..6 = unit, 5..0 = count
HK_UNITS = {"1/256s": 0, "1/4s": 1, "1s": 2, "64s": 3}


def parse_duration(s: str) -> float:
    s = s.strip().lower()
    mult = {"s": 1, "m": 60, "h": 3600}.get(s[-1:])
    return float(s[:-1]) * mult if mult else float(s)


# commands: text -> (service, subtype, data, label)
def fm(*data):
    return (S_FM, 1, list(data))


def command(line: str):
    """Translate one command line (see the docstring) into (service, subtype, data)."""
    w = line.split()
    c, a = w[0].lower(), w[1:]
    n = lambda i: num(a[i]) 
    if c == "alive":
        return (S_TEST, 1, [])
    if c == "conn_test":
        return (S_TEST, 3, [])
    if c == "hk":
        return (S_HK, 27, [0x01, n(0) & 0xFF])
    if c == "hk_period":
        if len(a) == 3:  # hk_period <id> <count> <unit>
            unit = HK_UNITS[a[2].lower()]
            code = (unit << 6) | (n(1) & 0x3F)
        else:  # hk_period <id> <raw code>
            code = n(1) & 0xFF
        return (S_HK, 31, [0x01, n(0) & 0xFF, code])
    if c == "hk_get_period":
        return (S_HK, 33, [0x01, n(0) & 0xFF])
    if c == "cb":
        on = a[0].lower() == "on"
        return fm(FN["EN_CB_MODE"] if on else FN["DIS_CB_MODE"], 0x00)
    if c == "cb_voltage":    # probe 1 in the high 16 bits, probe 2 in the low
        return fm(FN["SET_CB_VOL_LVL"], 0x01, ARG["CB_VOL_LVL"], *u32(pair(a)))
    if c == "cb_get_voltage":
        return fm(FN["GET_CB_VOL_LVL"], 0x00)
    if c == "sweep":
        return fm(FN["SWT_ACTIVATE_SWEEP"], 0x02, ARG["SW_N_SWEEPS"], n(0) & 0xFF,
                  ARG["SW_PERIOD"], n(1) & 0xFF)
    if c == "steps":
        return fm(FN["SET_SWT_STEPS"], 0x01, ARG["N_STEPS"], n(0) & 0xFF)
    # these four carry two 16-bit values: constant-bias mode (high) and sweep mode (low)
    if c == "samples_per_step":
        return fm(FN["SET_SWT_SAMPLES_PER_STEP"], 0x01, ARG["N_SAMPLES_PER_STEP"], *u32(pair(a)))
    if c == "skip":
        return fm(FN["SET_SWT_SAMPLE_SKIP"], 0x01, ARG["N_SKIP"], *u32(pair(a)))
    if c == "samples_per_point":
        return fm(FN["SET_SWT_SAMPLES_PER_POINT"], 0x01, ARG["N_F"], *u32(pair(a)))
    if c == "points":
        return fm(FN["SET_SWT_NPOINTS"], 0x01, ARG["N_POINTS"], *u32(pair(a)))
    gets = {"get_steps": "GET_SWT_STEPS", "get_samples_per_step": "GET_SWT_SAMPLES_PER_STEP",
            "get_skip": "GET_SWT_SAMPLE_SKIP", "get_samples_per_point": "GET_SWT_SAMPLES_PER_POINT",
            "get_points": "GET_SWT_NPOINTS", "sweep_count": "GET_SWT_SWEEP_CNT"}
    if c in gets:
        return fm(FN[gets[c]], 0x00)
    if c == "table_voltage":
        v = n(2)
        return fm(FN["SET_SWT_VOL_LVL"], 0x03, ARG["TABLE_ID"], n(0) & 0xFF,
                  ARG["STEP_ID"], n(1) & 0xFF, ARG["SW_VOL_LVL"], (v >> 8) & 0xFF, v & 0xFF)
    if c == "table_get":
        return fm(FN["GET_SWT_VOL_LVL"], 0x02, ARG["TABLE_ID"], n(0) & 0xFF,
                  ARG["STEP_ID"], n(1) & 0xFF)
    if c == "copy_table":
        return fm(FN["COPY_SWT_FRAM_TO_FPGA"], 0x01, ARG["TABLE_ID"], n(0) & 0xFF)
    if c == "gain":
        return fm(FN["SET_GAIN"], 0x01, ARG["PREAMPLIFIER_GAIN"], n(0) & 0xFF)
    if c == "calibration":
        return fm(FN["SET_CALIBRATION"], 0x01, ARG["PROBE_CALIBRATION"], n(0) & 0xFF)
    if c == "macro":
        return fm(FN["MACRO_SWEEP_BIAS_CONFIG"], 0x01, ARG["MACRO_SUBOP"], n(0) & 0xFF)
    if c == "reboot":
        return fm(FN["REBOOT_DEVICE"], 0x00)
    if c == "fm":
        return fm(*[num(x) & 0xFF for x in a])
    if c == "raw":
        return (n(0), n(1), [num(x) & 0xFF for x in a[2:]])
    raise ValueError(f"unknown JULIET command '{line}'")

# the link
class Juliet:
    """One UART to the DUT. Sends commands; a thread receives, decodes and logs."""

    def __init__(self, port: str, logdir: Optional[str], baud: int = BAUD, event=None,
                 on_frame=None):
        """on_frame(direction, frame_bytes, label) is called for every frame in
        and out (from the reader thread for RX). logdir=None writes no files
        (no frames.log, cb_data.csv or hk_data.csv): the caller logs via on_frame."""
        import serial
        self.event = event or (lambda msg: print(msg, flush=True))
        self.on_frame = on_frame
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.frames = self.cb_f = self.cb = self.hk_f = self.hk = None
        if logdir:
            os.makedirs(logdir, exist_ok=True)
            self.frames = open(os.path.join(logdir, "frames.log"), "a")
            self.cb_f, self.cb = self._csv(logdir, "cb_data.csv",
                                           ["pc_time", "counter", "g1", "probe1_V", "g2", "probe2_V"])
            self.hk_f, self.hk = self._csv(logdir, "hk_data.csv", ["pc_time", "hk_type", "sid", "data"])
        self.lock = threading.Lock()
        self.last_rx = 0.0                     # time.time() of the last good frame
        self.counts = dict(tx=0, rx=0, bad=0, ack_ok=0, ack_fail=0, hk=0, cb_points=0)
        self.stop = threading.Event()
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()
        self.event(f"JULIET link open on {port} @ {baud}"
                   + (f", logs in {logdir}" if logdir else ""))

    @staticmethod
    def _csv(logdir, name, header):
        path = os.path.join(logdir, name)
        new = not os.path.exists(path)
        f = open(path, "a", newline="")
        w = csv.writer(f)
        if new:
            w.writerow(header)
        return f, w

    def _log_frame(self, direction: str, frame: bytes, label: str):
        if self.frames:
            stamp = dt.datetime.now().isoformat(timespec="milliseconds")
            with self.lock:
                self.frames.write(f"{stamp} {direction} {label:28s} {frame.hex(' ')}\n")
                self.frames.flush()
        if self.on_frame:
            try:
                self.on_frame(direction, frame, label)
            except Exception as exc:  # a logging problem must not stop the link
                self.event(f"JULIET on_frame error: {exc}")

    # sending
    def send(self, service: int, subtype: int, data=(), label: str = ""):
        frame = build_tc(service, subtype, bytes(data))
        self.ser.write(frame)
        self.counts["tx"] += 1
        self._log_frame("TX", frame, label or f"TC({service},{subtype})")

    def do(self, line: str):
        """Send one command line (see the docstring)."""
        service, subtype, data = command(line)
        self.send(service, subtype, data, line.strip())

    # receiving
    def _reader(self):
        buf = bytearray()
        while not self.stop.is_set():
            try:
                chunk = self.ser.read(256)
            except Exception as exc: # adapter unplugged, ...
                self.event(f"JULIET UART error: {exc}")
                return
            for b in chunk:
                if b == 0:
                    if buf:
                        self._frame(bytes(buf))
                    buf = bytearray()
                else:
                    buf.append(b)
                    if len(buf) > 4096:  # garbage, resync
                        buf = bytearray()

    def _frame(self, raw: bytes):
        try:
            d = cobs_decode(raw)
            if len(d) < 7:
                raise ValueError("too short")
            label = self._decode(d)
            self.counts["rx"] += 1
            self.last_rx = time.time()
        except Exception as exc: 
            self.counts["bad"] += 1
            label = f"BAD ({exc})"
        self._log_frame("RX", raw + b"\x00", label)

    def _decode(self, d: bytes) -> str:
        ptype = (d[0] >> 4) & 1
        shf = (d[0] >> 3) & 1
        data_len = (d[4] << 8) | d[5]
        now = dt.datetime.now().isoformat(timespec="milliseconds")
        if ptype == 0 and shf == 1 and len(d) >= 15: # TM with PUS header
            service, subtype = d[7], d[8]
            if service == S_VERIFY:
                name = ACK_NAMES.get(subtype, f"ACK subtype {subtype}")
                self.counts["ack_fail" if "FAIL" in name else "ack_ok"] += 1
                return name
            if service == S_HK and subtype == 25 and len(d) >= 16:
                sid = d[15]
                kind = HK_SID.get(sid, "UNKNOWN")
                self.counts["hk"] += 1
                if self.hk:
                    with self.lock:
                        self.hk.writerow([now, kind, sid, d[15:23].hex(" ")])
                        self.hk_f.flush()
                return f"HK {kind}"
            if service == S_TEST:
                return {2: "ALIVE REPORT", 4: "CONN TEST REPORT"}.get(subtype, f"TEST {subtype}")
            return f"TM({service},{subtype})"
        if ptype == 0 and shf == 0 and len(d) > 6:  # TM without PUS header
            fid = d[6]
            if fid == SCIENCE_CB and len(d) >= 9:
                counter = int.from_bytes(d[7:9], "big")
                n_pts = min((data_len - 2) // 6, (len(d) - 9) // 6)
                rows = []
                for i in range(max(n_pts, 0)):
                    p = d[9 + 6 * i: 15 + 6 * i]
                    g1, v1 = p[0] >> 6, ((p[0] & 0x3F) << 16) | (p[1] << 8) | p[2]
                    g2, v2 = p[3] >> 6, ((p[3] & 0x3F) << 16) | (p[4] << 8) | p[5]
                    v1 = v1 - 4194304 if v1 > 2097151 else v1
                    v2 = v2 - 4194304 if v2 > 2097151 else v2
                    rows.append([now, counter + i, g1, f"{v1 * 10 / 131072:.6f}",
                                 g2, f"{v2 * 10 / 131072:.6f}"])
                if self.cb:
                    with self.lock:
                        self.cb.writerows(rows)
                        self.cb_f.flush()
                self.counts["cb_points"] += len(rows)
                return f"SCIENCE CB {len(rows)} pts"
            return f"REPLY {FN_NAME.get(fid, hex(fid))}"
        return f"TC/other type={ptype} shf={shf}"

    def silent_for(self) -> float:
        return time.time() - self.last_rx if self.last_rx else float("inf")

    def close(self):
        self.stop.set()
        self.t.join(1)
        self.ser.close()
        for f in (self.frames, self.cb_f, self.hk_f):
            if f:
                f.close()


def main():
    ap = argparse.ArgumentParser(description="JULIET from the command line (see the file header)")
    ap.add_argument("--port", required=True, help="DUT UART, e.g. /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--logdir", default=os.path.expanduser(
        "~/juliet_logs/" + dt.datetime.now().strftime("%Y%m%dT%H%M%S")))
    ap.add_argument("--script", help="file with one command per line")
    ap.add_argument("commands", nargs="*", help='e.g. alive "cb on" "wait 60s" "cb off"  or  listen')
    a = ap.parse_args()

    lines = list(a.commands)
    if a.script:
        with open(a.script) as f:
            lines += [ln.split("#")[0].strip() for ln in f]
    lines = [ln for ln in lines if ln]
    listen = lines == ["listen"]

    j = Juliet(a.port, a.logdir, a.baud)
    try:
        if not listen:
            for ln in lines:
                if ln.lower().startswith("wait"):
                    time.sleep(parse_duration(ln.split(None, 1)[1]))
                else:
                    j.do(ln)
                    time.sleep(0.05)  # as JULIET's table loops
            time.sleep(2)  # collect the answers
        else:
            while True:
                time.sleep(10)
                print(f"rx {j.counts['rx']}  hk {j.counts['hk']}  cb points {j.counts['cb_points']}",
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        print(f"counts: {j.counts}", flush=True)
        j.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
