#!/usr/bin/env python3
"""
radsequence.py - radiation test sequence for DUT A, DUT B and DUT C: drives
the EGSE DataHub (egse.py) and talks to System A on DUT C the way JULIET
does (juliet.py). Based on egse_juliet.py; the relays are switched one by one
in the sequence (relay on / relay off) instead of with "connect <rail>".

    python3 radsequence.py
    python3 radsequence.py --egse-port /dev/serial0 --juliet-port /dev/ttyUSB0
    python3 radsequence.py --check      # check the sequence only, no hardware
    python3 radsequence.py --sequence bench_sysA_sequence.txt   # other steps, same syntax

WHAT IT DOES
The SEQUENCE below is run from top to bottom, then
again from the top, for ever, until you stop it (Ctrl+C, or systemctl stop
if it runs as a service). When stopped, everything is switched off.
The whole sequence is checked before anything is switched on, so a typo
stops the script at once instead of in the middle of the test. The check
also plays the relay steps through (two rounds, since the sequence repeats)
and refuses a sequence that would break the load interlock (two outputs on
one load, e.g. RL9 and RL10 on together) or put DUT B and DUT C on together.

The terminal shows, for each step (each line with a time stamp):
    (30-Nov-2026 14:02:11) start <step> function
    (30-Nov-2026 14:02:11) error: <step>: <what went wrong>   (the sequence goes on with the next step)
    (30-Nov-2026 14:02:11) <step> function done

LOGS (on the Pi, one pair per run, open until the script stops)
    <LOGDIR>/<dd-Mon-yyyy HH.MM.SS> EGSE.log     the DataHub link (EGSE_PORT)
    <LOGDIR>/<dd-Mon-yyyy HH.MM.SS> JULIET.log   the System A UART (JULIET_PORT)
Only a time stamp and the raw bytes in hex, nothing converted (the ADC values
are the 12-bit codes in the EGSE status frame, 3 hex digits each):
    (30-Nov-2026 14:02:11) -> 53                         get status
    (30-Nov-2026 14:02:11) <- EB 05 03 53 00 00 00 ...   35-byte status frame (ICD-1)
    (30-Nov-2026 14:02:11) -> 52 00 10 00 00 00 00       set outputs: R, relays, loads
The DataHub also keeps its own record on its SD card (decode_sd.py).

The DataHub SD card state is shown at the start and whenever it changes
("DataHub SD card: recording ..." or "error: DataHub SD card: ...").

BACKUP: at the start (a test), every BACKUP_EVERY_S (1 day) and when the
script stops, both logs are
copied with rclone into the Google Drive folder BACKUP_FOLDER_ID (each copy
replaces the previous one of the same run). One-time setup on the Pi:
    sudo apt install rclone
    rclone config
        n (new remote), name: drive, storage: drive (Google Drive),
        client_id / client_secret: empty, scope: 1 (full access),
        everything else: default; "Use web browser to automatically
        authenticate?" (or "Use auto config?"): y, run in a terminal ON THE
        PI DESKTOP (not over ssh): the Pi browser opens, log in with the
        Google account that can EDIT the folder, allow. Over ssh only: n,
        run the "rclone authorize ..." it prints on a PC with rclone and
        paste the answer back. Being logged in to Drive in the browser is
        not enough: rclone keeps its own token in ~/.config/rclone/.
    Run the script as the same user that ran rclone config (no sudo).
    rclone lsd drive: --drive-root-folder-id <BACKUP_FOLDER_ID>   # test: must not fail
Set BACKUP_REMOTE = None to switch the backup off.

Do not run radtest.py, egse_juliet.py or egse_server.py at the same time: only one program
may own the DataHub serial port.
"""

import argparse
import datetime as dt
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

import egse
import juliet

# =========================================================================
# THE TEST SEQUENCE - edit here
#
# One step per line, run from top to bottom, then again from the top.
# Anything after # is a comment. Steps:
#
#   on A                 switch DUT A on (DUTs already on stay on)
#   on A B               switch DUT A and DUT B on
#   off B                switch DUT B off (the others stay on)
#   off all              everything off: all relays, all loads 0
#   relay on RL19 RL22   switch these relays on (the others stay as they are)
#   relay off RL19       switch these relays off
#   load 1 128           adjustable load 1 = 128 (PWM 0..255; 0 = off)
#   wait 30s             wait 30 s (also 15m, 2h), reading the status every second
#   juliet alive         send a command to System A on DUT C and wait for its
#                        answer (all commands: see the top of juliet.py)
#   connect 3V7          shortcut, still accepted: the relays of RAILS below
#   disconnect 3V7       (the sequence below switches each relay itself)
#
# DUTs:  A = Power/switching PCB      (PSU1 28 V)
#        B = System B motherboard v.0 + DataHub+ (PSU2 5V5 + PSU3 3V3)
#        C = System B mb v.1 + System A DataHub, JULIET (PSU2 5V5 + PSU3 3V3)
# B and C share PSU2 and PSU3, so their currents cannot be told apart:
# "on B C" is refused unless B_AND_C_TOGETHER = True below.
#
# RELAYS (EGSE board Remote_messure_PCB_final; egse.py RELAY_INFO)
#   power     RL1  DUT A: PSU1 28 V -> J8
#             RL8  DUT B: PSU2 5V5 -> J6-24, PSU3 3V3 -> J6-25
#             RL13 DUT C: PSU2 5V5 + PSU3 3V3 -> J5
#   routing   LOAD_1: RL17 A OUT1 | RL3 A OUT2 | RL9 B OUT1 | RL10 B OUT3 | RL14 C OUT1
#   (one per  LOAD_2: RL4  A OUT3 | RL5 A OUT4 | RL9 B OUT2 | RL10 B OUT4 | RL15 C OUT2
#    load)    LOAD_3: RL6  A OUT5 | RL7 A OUT6 | RL11 B OUT5 | RL12 B OUT6 | RL16 C OUT3
#             RL9 and RL10 are one relay each for TWO outputs (K8, K10):
#             RL9 = B OUT1 -> LOAD_1 and B OUT2 -> LOAD_2 together.
#   load      LOAD_1: RL2  negative rail (-15 V; off for positive rails)
#                     RL19 connect
#             LOAD_2: RL20 PWM current sink (off: 100k to GND)
#                     RL22 connect
#             LOAD_3: RL23 PWM current sink (off: 100k to GND)
#                     RL25 connect
# Order used below: load mode (RL2/RL20/RL23), then routing, then connect;
# loads back to 0 before a routing relay opens or changes.
# =========================================================================
SEQUENCE = """
# ===== DUT A: voltage stability of the 4 rails, at switch on and under load =====
# The EGSE has 3 loads for 4 rails, and 5V5 and 15V share LOAD_3: two phases.
# Harness H1: DUT A -15V -> OUT1, +3V7 -> OUT3, +5V5 -> OUT5, +15V -> OUT6

off all
wait 10s            # DUT A off long enough: a short off/on moves its outputs to System B
# rails connected before switch on: the start-up is measured
#   (the DataHub SD card has it at 50 Hz, the Pi log every 1 s)
relay on RL2        # LOAD_1 negative mode (-15V), before the rail reaches it
relay on RL17       # DUT A OUT1 (-15V) -> LOAD_1
relay on RL19       # LOAD_1 connect
relay on RL20       # LOAD_2 PWM sink
relay on RL4        # DUT A OUT3 (3V7) -> LOAD_2
relay on RL22       # LOAD_2 connect
relay on RL23       # LOAD_3 PWM sink
relay on RL6        # DUT A OUT5 (5V5) -> LOAD_3
relay on RL25       # LOAD_3 connect
on A
wait 30s            # switch on, no load

# Load values are PWM settings 0..255
# --- phase 1: -15V, 3V7 and 5V5 loaded (low, then high load) ---
load 1 128            # -15V
load 2 128            # 3V7
load 3 128            # 5V5
wait 1m
load 1 160
load 2 160
load 3 160
wait 1m

# --- phase 2: 5V5 off LOAD_3, 15V on it; -15V and 3V7 stay loaded ---
load 3 0
relay off RL6       # 5V5 off LOAD_3 (RL6 and RL7 never together)
relay on RL7        # DUT A OUT6 (15V) -> LOAD_3
load 1 128            # -15V
load 2 128            # 3V7
load 3 128            # 15V
wait 1m
load 1 160
load 2 160
load 3 160
wait 1m

# --- DUT A off before DUT B ---
off all
wait 10s

# ===== DUT B: System B motherboard v.0 + DataHub+ (Angelo's board) =====
# EGSE power -> motherboard inputs: 5V5 (PSU2) -> J1 5V in, 3V3 (PSU3) -> J2.
# Motherboard rails -> EGSE loads (test terminals, harness H2):
#   OUT1 +1V7 (J8, buck)  LOAD_1  RL9  (one relay for OUT1 and OUT2)
#   OUT2 +3V6 (J7, buck)  LOAD_2  RL9
#   OUT3 +3V3 (J5)        LOAD_1  RL10 (one relay for OUT3 and OUT4;
#   OUT4 +5V  (J6)        LOAD_2  RL10  same nodes as the PSU3 / PSU2 inputs)
# DataHub+ rails -> LOAD_3 (harness H2 / open point 7: rails TBD):
#   OUT5 DH+ rail A       LOAD_3  RL11
#   OUT6 DH+ rail B       LOAD_3  RL12
# PSU3 must be 3.3 V for DUT B (open point 3).
# Load values TBD: the bucks are rated 1V7 ~1 A, 3V6 ~1.5 A.

off all
wait 10s
# --- phase 1: the two bucks (1V7, 3V6) and DH+ rail A, connected before switch on ---
                    # RL2 stays off: LOAD_1 positive mode
relay on RL9        # DUT B OUT1 (1V7) -> LOAD_1 and OUT2 (3V6) -> LOAD_2
relay on RL19       # LOAD_1 connect
relay on RL20       # LOAD_2 PWM sink
relay on RL22       # LOAD_2 connect
relay on RL23       # LOAD_3 PWM sink
relay on RL11       # DUT B OUT5 (DH+ rail A) -> LOAD_3
relay on RL25       # LOAD_3 connect
on B
wait 30s            # switch on, no load: buck start-up

load 1 128            # 1V7
load 2 128            # 3V6
load 3 128            # DH+ rail A
wait 1m
load 1 160
load 2 160
load 3 160
wait 1m

# --- phase 2: the pass-through rails (3V3, 5V) and DH+ rail B ---
load 1 0
load 2 0
load 3 0
relay off RL9       # 1V7 / 3V6 off LOAD_1 / LOAD_2 (RL9 and RL10 never together)
relay on RL10       # DUT B OUT3 (3V3) -> LOAD_1 and OUT4 (5V) -> LOAD_2
relay off RL11      # DH+ rail A off LOAD_3
relay on RL12       # DUT B OUT6 (DH+ rail B) -> LOAD_3
wait 10s            # rails connected, no load
load 1 128            # 3V3
load 2 128            # 5V
load 3 128            # DH+ rail B
wait 1m
load 1 160
load 2 160
load 3 160
wait 1m

# --- DUT B off before DUT C ---
off all
wait 10s

# ===== DUT C: System A full functional test (Wolf thesis, Fig. 15) =====
# Same commands, in the same order, as Fig. 15, but in System A's own
# encoding (Fig. 15 is written for System B: 6 of its set commands use other
# function IDs / data on System A, see juliet.py). Fig. 15 sends 0 for every
# parameter (placeholders, "not the final configuration"); the values below
# are from the thesis Sec. 5.2.5 / Table 7 / App. A (TBD).
# Pairs "a b" = (constant-bias mode, sweep mode).
on C
wait 20s                          # System A boots
juliet alive                      # PUS 17 - Test / Are you alive
juliet hk 1                       # HK - One-shot report (Fig. 15: SID 0; System A SIDs: 1 ACC, 2 MAG, 3 GYRO, 5 ERR, 6 TIMESTAMP)
juliet hk_period 1 0              # HK - Set period (raw code 0, as Fig. 15)
juliet hk_get_period 1            # HK - Get period
juliet steps 0                    # PUS 8 - Set sweep steps (0x00, as Fig. 15; 256 steps in Table 7 = 0 in one byte)
juliet get_steps                  # PUS 8 - Get sweep steps
juliet samples_per_step 49 40     # PUS 8 - Set samples per step (CB 49: App. A; sweep 40: Table 7)
juliet get_samples_per_step       # PUS 8 - Get samples per step
juliet skip 6 6                   # PUS 8 - Set skipped samples (Table 7: 6)
juliet get_skip                   # PUS 8 - Get skipped samples
juliet samples_per_point 12 12    # PUS 8 - Set samples per point (Table 7: 12)
juliet get_samples_per_point      # PUS 8 - Get samples per point
juliet points 1 19                # PUS 8 - Set points per step (CB 1: App. A; sweep 19: Table 7)
juliet get_points                 # PUS 8 - Get points per step
juliet table_voltage 1 0 0        # PUS 8 - Set sweep-table voltage (table 1 = probe 1, step 0, value 0)
juliet table_get 1 0              # PUS 8 - Get sweep-table voltage
juliet cb_voltage 0 0             # PUS 8 - Set CB voltage (probe 1, probe 2 DAC codes; 0 as Fig. 15)
juliet cb_get_voltage             # PUS 8 - Get CB voltage
juliet cb on                      # PUS 8 - Enable constant bias
wait 10s                          #   constant-bias science data (not in Fig. 15)
juliet hk 1                       # HK - One-shot report
juliet cb off                     # PUS 8 - Disable constant bias
juliet sweep 1 10                 # PUS 8 - Activate sweep (System A needs n_sweeps, period: 1, 10 TBD)
wait 15s                          #   sweep running (not in Fig. 15)
juliet sweep_count                # PUS 8 - Get sweep activation counter
juliet copy_table 1               # PUS 8 - Copy FRAM table to FPGA

# --- all off before the next round ---
off all
wait 10s
"""

# SETTINGS
EGSE_PORT = "/dev/serial0"       # DataHub UART
JULIET_PORT = "/dev/ttyUSB0"     # System A UART (USB adapter); "none" = no JULIET
LOGDIR = os.path.expanduser("~/radsequence_logs")
DUT_POWER = {"A": "RL1", "B": "RL8", "C": "RL13"}  # power relay of each DUT
B_AND_C_TOGETHER = False         # allow DUT B and DUT C on at the same time

# DUT rails on the EGSE loads, for the connect / disconnect shortcut steps
# (the SEQUENCE above switches the same relays one by one instead).
# Harness: DUT A connector A (DE15) -> EGSE DUT_A connector J8:
#   DUT A pin 3 (-15V)  -> OUT1    DUT A pin 1 (+3V7) -> OUT3
#   DUT A pin 6 (+5V5)  -> OUT5    DUT A pin 2 (+15V) -> OUT6
#   DUT A pins 4, 14 (GND) -> J8 GND
#   name: (load, relays switched on by "connect")
# LOAD_1 is the only load that can take a negative rail (RL2 = negative).
RAILS = {
    "-15V": (1, "RL17 RL2 RL19"),    # OUT1 -> LOAD_1, negative sink, connect
    "3V7":  (2, "RL4 RL20 RL22"),    # OUT3 -> LOAD_2, sink, connect
    "5V5":  (3, "RL6 RL23 RL25"),    # OUT5 -> LOAD_3, sink, connect
    "15V":  (3, "RL7 RL23 RL25"),    # OUT6 -> LOAD_3, sink, connect
}
STATUS_PERIOD_S = 1.0            # status read period during "wait"
JULIET_TIMEOUT_S = 2.0           # wait this long for System A to answer
BACKUP_REMOTE = "drive:"          # rclone remote (see the file header); None = no backup
# Google Drive folder for the backups: the ID at the end of its link
# https://drive.google.com/drive/folders/<ID>; None = use BACKUP_REMOTE as it is
BACKUP_FOLDER_ID = "1w59525NKNxmufA6rzaql-KMOlgCm5Hqn"
BACKUP_EVERY_S = 24 * 3600         # backup interval (1 day)

E = None         # LoggedEGSE
J = None         # juliet.Juliet
LOG_EGSE = None  # LogFile for the DataHub link
LOG_JUL = None   # LogFile for the System A UART
ANSWERS = []     # names of System A's answers (not science data), for "juliet"


# actions
def dut_on(duts):
    """Switch these DUTs' power relays on; the ones already on stay on."""
    st = E.get_status()
    mask = st.relays | egse.relay_mask(" ".join(DUT_POWER[d] for d in duts))
    b_and_c = egse.relay_mask(DUT_POWER["B"] + " " + DUT_POWER["C"])
    if not B_AND_C_TOGETHER and mask & b_and_c == b_and_c:
        raise RuntimeError("DUT B and DUT C on together (they share PSU2/PSU3); "
                           "set B_AND_C_TOGETHER = True to allow it")
    E.set_and_verify(mask)

def dut_off(duts):
    st = E.get_status()
    E.set_and_verify(st.relays & ~egse.relay_mask(" ".join(DUT_POWER[d] for d in duts)))


def relays_on(names):
    st = E.get_status()
    E.set_and_verify(st.relays | egse.relay_mask(names))


def relays_off(names):
    st = E.get_status()
    E.set_and_verify(st.relays & ~egse.relay_mask(names))


def load(n, value):
    """Load n (1..3) PWM setting 0..255."""
    st = E.get_status()
    loads = list(st.loads)
    loads[n - 1] = value
    E.set_and_verify(st.relays, loads)


def safe_off():
    E.set_and_verify(0, (0,) * egse.N_LOADS)


def connect(rail):
    n, relays = RAILS[rail]
    st = E.get_status()
    loads = list(st.loads)
    loads[n - 1] = 0
    E.set_and_verify(st.relays | egse.relay_mask(relays), loads)


def disconnect(rail):
    n, relays = RAILS[rail]
    load(n, 0)
    relays_off(relays)


def watch(seconds, period=STATUS_PERIOD_S):
    """Wait, reading the status every period seconds (all logged raw)."""
    end = time.time() + seconds
    while True:
        st = E.get_status()
        if st.uc_status & egse.UC_FPGA_SILENT:
            raise egse.EGSEError("FPGA did not answer")
        left = end - time.time()
        if left <= 0:
            return
        time.sleep(min(period, left))


def jul(line, timeout=JULIET_TIMEOUT_S, settle=0.3):
    """Send one JULIET command and wait for System A's answer.
    Raises if nothing comes back or an acknowledgement says FAIL."""
    if J is None:
        raise RuntimeError("no JULIET link (JULIET_PORT is 'none')")
    n0 = len(ANSWERS)
    J.do(line)
    end = time.time() + timeout
    while len(ANSWERS) == n0:
        if time.time() > end:
            raise RuntimeError(f"no answer from System A to '{line}'")
        time.sleep(0.02)
    time.sleep(settle)  # the other acknowledgements of the same command
    fails = [a for a in ANSWERS[n0:] if "FAIL" in a]
    if fails:
        raise RuntimeError(f"'{line}': {', '.join(fails)}")


# treating the sequence
def parse_duration(s: str) -> float:
    s = s.strip().lower()
    mult = {"s": 1, "m": 60, "h": 3600}.get(s[-1:])
    return float(s[:-1]) * mult if mult else float(s)


def make_step(line: str):
    """One sequence line -> a function that runs it. Raises ValueError if wrong."""
    w = line.split()
    cmd, args = w[0].lower(), w[1:]

    def duts(allow_all=False):
        names = [a.upper() for a in args]
        if allow_all and names == ["ALL"]:
            return names
        bad = [n for n in names if n not in DUT_POWER]
        if not names or bad:
            raise ValueError(f"DUT must be {', '.join(DUT_POWER)}"
                             + (" or all" if allow_all else ""))
        return names

    if cmd == "on":
        d = duts()
        if not B_AND_C_TOGETHER and {"B", "C"} <= set(d):
            raise ValueError("DUT B and DUT C together (set B_AND_C_TOGETHER = True)")
        return lambda: dut_on(d)
    if cmd == "off":
        d = duts(allow_all=True)
        return safe_off if d == ["ALL"] else (lambda: dut_off(d))
    if cmd == "relay" and len(args) >= 2 and args[0].lower() in ("on", "off"):
        names = " ".join(args[1:])
        egse.relay_mask(names)  # checks the relay names
        return (lambda: relays_on(names)) if args[0].lower() == "on" else (lambda: relays_off(names))
    if cmd == "load" and len(args) == 2:
        n, v = int(args[0]), int(args[1])
        if not 1 <= n <= egse.N_LOADS or not 0 <= v <= 255:
            raise ValueError(f"load 1..{egse.N_LOADS}, value 0..255")
        return lambda: load(n, v)
    if cmd in ("connect", "disconnect") and len(args) == 1:
        rail = args[0].upper()
        if rail not in RAILS:
            raise ValueError(f"rail must be one of {', '.join(RAILS)}")
        egse.relay_mask(RAILS[rail][1])  # checks the relay names
        return (lambda: connect(rail)) if cmd == "connect" else (lambda: disconnect(rail))
    if cmd == "wait" and len(args) == 1:
        sec = parse_duration(args[0])
        return lambda: watch(sec)
    if cmd == "juliet" and args:
        text = " ".join(args)
        juliet.command(text)  # checks the command
        return lambda: jul(text)
    raise ValueError("unknown step (see the list above SEQUENCE)")


def sim_step(line: str, mask: int, loads: list) -> int:
    """What a (valid) sequence line does to the relays and loads, without
    hardware: returns the new relay mask, changes loads in place, raises if
    the result breaks the interlock or puts DUT B and DUT C on together."""
    w = line.split()
    cmd, args = w[0].lower(), w[1:]
    if cmd == "on":
        mask |= egse.relay_mask(" ".join(DUT_POWER[a.upper()] for a in args))
    elif cmd == "off" and [a.upper() for a in args] == ["ALL"]:
        mask = 0
        loads[:] = [0] * egse.N_LOADS
    elif cmd == "off":
        mask &= ~egse.relay_mask(" ".join(DUT_POWER[a.upper()] for a in args))
    elif cmd == "relay":
        m = egse.relay_mask(" ".join(args[1:]))
        mask = mask | m if args[0].lower() == "on" else mask & ~m
    elif cmd == "load":
        loads[int(args[0]) - 1] = int(args[1])
    elif cmd in ("connect", "disconnect"):
        n, relays = RAILS[args[0].upper()]
        loads[n - 1] = 0
        m = egse.relay_mask(relays)
        mask = mask | m if cmd == "connect" else mask & ~m
    egse.check_interlock(mask)
    b_and_c = egse.relay_mask(DUT_POWER["B"] + " " + DUT_POWER["C"])
    if not B_AND_C_TOGETHER and mask & b_and_c == b_and_c:
        raise ValueError("DUT B and DUT C on together (they share PSU2/PSU3)")
    return mask


def parse_sequence(text: str):
    """[(line text, function)], or exit with every wrong line listed."""
    steps, errors, numbers = [], [], []
    for n, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#")[0].strip()
        if not line:
            continue
        try:
            steps.append((line, make_step(line)))
            numbers.append(n)
        except Exception as exc:
            errors.append(f"  SEQUENCE line {n}: '{line}': {exc}")
    if not errors:
        # play the relays through: the run starts all off, then the sequence
        # repeats, so a second round starts from wherever the first one ended
        mask, loads, bad = 0, [0] * egse.N_LOADS, set()
        for rnd in (1, 2):
            for n, (line, _) in zip(numbers, steps):
                try:
                    mask = sim_step(line, mask, loads)
                except Exception as exc:
                    if n not in bad:
                        bad.add(n)
                        errors.append(f"  SEQUENCE line {n}: '{line}': {exc}"
                                      + (" (when the sequence starts again)" if rnd == 2 else ""))
    if errors:
        sys.exit("errors in SEQUENCE, nothing was switched on:\n" + "\n".join(errors))
    if not steps:
        sys.exit("SEQUENCE is empty")
    return steps


# logging
class LogFile:
    def __init__(self, path):
        self.path = path
        self.f = open(path, "a")
        self.lock = threading.Lock()
        self.last_sync = time.time()

    def raw(self, arrow, data):
        """arrow '->' (sent) or '<-' (received)."""
        s = (f"({dt.datetime.now().strftime('%d-%b-%Y %H:%M:%S')}) {arrow} "
             f"{data.hex(' ').upper() if data else '(nothing)'}\n")
        with self.lock:
            self.f.write(s)
            self.f.flush()
            if time.time() - self.last_sync > 1.0:  # on the card even after a power cut
                os.fsync(self.f.fileno())
                self.last_sync = time.time()

    def snapshot(self, dest):
        """Copy the log as it is now to dest (nothing is written meanwhile)."""
        with self.lock:
            self.f.flush()
            shutil.copyfile(self.path, dest)

    def close(self):
        with self.lock:
            self.f.flush()
            os.fsync(self.f.fileno())
            self.f.close()


def logs():
    return [lg for lg in (LOG_EGSE, LOG_JUL) if lg]


def msg(text):
    """Terminal only: the log files hold nothing but time stamps and bytes."""
    print(f"({dt.datetime.now().strftime('%d-%b-%Y %H:%M:%S')}) {text}", flush=True)


def jul_frame(direction, frame, label):
    """juliet.Juliet on_frame hook: log the frame bytes, remember answers."""
    LOG_JUL.raw("->" if direction == "TX" else "<-", frame)
    if direction == "RX" and not label.startswith("SCIENCE"):
        ANSWERS.append(label)


class Backup:
    """Copy a snapshot of the logs to an rclone remote every `every` seconds."""
    def __init__(self, remote, every):
        self.remote, self.every = remote, every
        self.stop = threading.Event()
        self.t = threading.Thread(target=self._loop, daemon=True)
        self.t.start()

    def _loop(self):
        # one copy at once, so a broken rclone setup shows up at the start
        # of the run instead of a day later
        while True:
            run("backup", self.backup)
            if self.stop.wait(self.every):
                return

    def backup(self):
        errors = []
        for lg in logs():
            name = os.path.basename(lg.path)
            snap = os.path.join(os.path.dirname(lg.path), ".backup_" + name)
            lg.snapshot(snap)
            dest = self.remote + ("" if self.remote.endswith(":") else "/") + name
            cmd = ["rclone", "copyto", snap, dest]
            if BACKUP_FOLDER_ID:
                cmd[1:1] = ["--drive-root-folder-id", BACKUP_FOLDER_ID]
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=3600)
            except FileNotFoundError:
                raise RuntimeError("rclone is not installed (sudo apt install rclone)")
            finally:
                if os.path.exists(snap):
                    os.remove(snap)
            if r.returncode:
                errors.append(f"{name}: {(r.stderr.strip().splitlines() or ['?'])[-1]}")
            else:
                msg(f"backup: {name} -> {dest}"
                    + (f" (folder {BACKUP_FOLDER_ID})" if BACKUP_FOLDER_ID else ""))
        if errors:
            raise RuntimeError(f"rclone to {self.remote}: {'; '.join(errors)}")

    def close(self):
        """Stop the timer and make one last backup."""
        self.stop.set()
        self.t.join(5)
        run("backup", self.backup)


SD_BITS = egse.UC_SD_PRESENT | egse.UC_SD_FILE_OPEN | egse.UC_SD_ERROR


def sd_state(uc):
    """(ok, text) for the DataHub SD card bits of the uC status byte."""
    if not uc & egse.UC_SD_PRESENT:
        return False, ("no card seen by the DataHub (it only looks at power-on: "
                       "put the card in, then power-cycle / reset the DataHub)")
    if uc & egse.UC_SD_ERROR:
        return False, ("card present but mount, file open or write FAILED "
                       "(FAT32 card? not full? write-protect? reset the DataHub)")
    if uc & egse.UC_SD_FILE_OPEN:
        return True, ("recording to EGSE_FPGA_F_<n>.bin "
                      "(written in 64 kB blocks, about every 35 s)")
    return False, "card present but no file open"


class LoggedEGSE(egse.EGSE):
    """egse.EGSE that logs every command and every status frame as raw bytes,
    and reports on the terminal when the DataHub SD card state changes."""
    sd_last = None

    def check_sd(self, uc):
        sd = uc & SD_BITS
        if sd != self.sd_last:
            self.sd_last = sd
            ok, text = sd_state(sd)
            msg(("" if ok else "error: ") + "DataHub SD card: " + text)
            if not ok and sd & egse.UC_SD_PRESENT:
                self.last_frame = b""
                try:
                    for line in egse.sd_diag_text(self.sd_diag()).splitlines():
                        msg("  " + line.strip())
                except egse.EGSEError as exc:
                    msg(f"  (no SD diagnosis: {exc})")
                finally:
                    LOG_EGSE.raw("->", b"D")
                    LOG_EGSE.raw("<-", self.last_frame)

    def set_outputs(self, *args, **kw):
        result = super().set_outputs(*args, **kw)
        LOG_EGSE.raw("->", self.last_tx)
        return result

    def get_status(self):
        self.last_frame = b""
        try:
            st = super().get_status()
        finally:  # logged even if the frame is short or bad
            LOG_EGSE.raw("->", b"S")
            LOG_EGSE.raw("<-", self.last_frame)
        self.check_sd(st.uc_status)
        return st


# runner
def run(name, fn) -> bool:
    msg(f"start {name} function")
    try:
        fn()
    except KeyboardInterrupt:
        msg(f"error: {name}: stopped by the operator")
        raise
    except Exception as exc:
        msg(f"error: {name}: {exc}")
        return False
    msg(f"{name} function done")
    return True


def main():
    global E, J, LOG_EGSE, LOG_JUL
    ap = argparse.ArgumentParser(description="Radiation test sequence, DUT A, B, C (EGSE + JULIET)")
    ap.add_argument("--egse-port", default=EGSE_PORT)
    ap.add_argument("--juliet-port", default=JULIET_PORT, help="'none' for no JULIET link")
    ap.add_argument("--logdir", default=LOGDIR)
    ap.add_argument("--check", action="store_true",
                    help="only check the sequence (and its relays), no hardware")
    ap.add_argument("--sequence", metavar="FILE",
                    help="run the steps in FILE (same syntax) instead of SEQUENCE, e.g. a bench test")
    a = ap.parse_args()
    use_juliet = a.juliet_port.lower() != "none"

    text = SEQUENCE
    if a.sequence:
        with open(a.sequence) as f:
            text = f.read()
    steps = parse_sequence(text)  # before anything is switched on
    if a.check:
        total = sum(parse_duration(line.split()[1]) for line, _ in steps
                    if line.split()[0].lower() == "wait")
        print(f"SEQUENCE ok: {len(steps)} steps, waits {total / 60:.1f} min per round")
        return 0

    os.makedirs(a.logdir, exist_ok=True)
    base = os.path.join(a.logdir, dt.datetime.now().strftime("%d-%b-%Y %H.%M.%S"))
    LOG_EGSE = LogFile(base + " EGSE.log")
    if use_juliet:
        LOG_JUL = LogFile(base + " JULIET.log")
    for lg in logs():
        msg(f"log: {lg.path}")
    backup = Backup(BACKUP_REMOTE, BACKUP_EVERY_S) if BACKUP_REMOTE else None

    E = LoggedEGSE(a.egse_port)

    def juliet_event(m):
        msg(f"error: {m}" if "error" in m.lower() else m)

    if use_juliet:
        J = juliet.Juliet(a.juliet_port, None, event=juliet_event, on_frame=jul_frame)

    def stop(signum, frame):  # systemctl stop / kill: stop like Ctrl+C
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)

    cycle = errors = 0
    try:
        run("off all", safe_off)  # start from a known state
        while True:
            cycle += 1
            msg(f"=== cycle {cycle} ===")
            for name, fn in steps:
                errors += not run(name, fn)
    except KeyboardInterrupt:
        pass
    finally:
        run("off all", safe_off)
        if J:
            J.close()
        msg(f"stopped in cycle {cycle}, {errors} error(s) in total")
        if backup:
            backup.close()  # last copy, with the whole run
        for lg in logs():
            lg.close()
        E.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
