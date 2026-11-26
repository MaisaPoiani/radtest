#!/usr/bin/env python3
"""
radtest.py - radiation test runner for the Raspberry Pi.

Start it once and leave it (it runs until stopped):

    python3 radtest.py                 # real DataHub on /dev/serial0
    python3 radtest.py --simulate      # no hardware, to try it out

or install it as a service (radtest.service) so it also starts after a
power cut or a reboot; see the README.

It powers the DUTs one after the other, for ever:

    all off -> DUT A on -> its steps -> off -> DUT B on -> ... -> DUT C ... -> repeat

While a DUT is on, it reads the DataHub status every PERIOD_S seconds and
logs it. If a supply current stays above its limit (latch-up, SEL) the DUT is
switched off for a while and on again; after too many SELs in one run the DUT
is skipped until the next cycle. If the DataHub link fails, it reconnects,
switches everything off and continues with the next DUT.

For a DUT with juliet_port (DUT C) it also talks to the DUT the way JULIET
does (juliet.py): after boot it sends juliet_init (e.g. constant-bias mode
on), sends "alive" every juliet_alive_s, logs every frame, science point and
housekeeping report, and power cycles the DUT if it stops answering
(a functional interrupt that a current limit cannot see).

Logs (one folder per start, in LOGDIR):
    events.log              what happened, one line per event (also on screen)
    status_YYYYMMDD.csv     one row per status read, a new file every day
    dut_X_uart.log          what the DUT sent, if the Pi owns its UART
    juliet_X/               frames.log, cb_data.csv, hk_data.csv (JULIET link)

All settings are in the SETTINGS block below.

Do not run egse_server.py at the same time: only one program may own the
DataHub serial port.
"""

import argparse
import csv
import datetime as dt
import os
import random
import signal
import sys
import threading
import time

import egse
import juliet

# SETTINGS - edit here
PORT = "/dev/serial0"                       # DataHub UART
PERIOD_S = 1.0                              # status read period while a DUT is on
LOGDIR = os.path.expanduser("~/radtest_logs")
ORDER = ["A", "B", "C"]                     # DUTs, in this order, then repeat

# Steps (one string each):
#   on RL4 RL5        relays on, keep the others
#   off RL4           relays off, keep the others (the power relays stay on)
#   set RL9           exactly these relays (+ the power relays)
#   load 2 128        adjustable load 2 = 128 (0..255)
#   wait 10m          wait (s, m, h) while logging and watching for SEL
#   dut text          send 'text' + CR LF to the DUT UART (if uart_port is set)
#   juliet cmd        send a JULIET telecommand (if juliet_port is set), e.g.
#                     "juliet alive", "juliet cb on", "juliet sweep 10 5";
#                     all commands are listed at the top of juliet.py
#   log text          write a line in events.log
#
# Current channels (A): PSU1_I, PSU2_I, PSU3_I, LOAD1_I, LOAD2_I, LOAD3_I.
# EGSE board: PSU1 (28 V) feeds only DUT A; PSU2 (5V5) and PSU3 (3V3) are
# shared by DUT B and DUT C, so B and C are never on together.
# Values marked TBD are first guesses.
DUTS = {
    "A": dict(
        name="Power/switching PCB (Power_Prototype_1)",
        power_relays="RL1",                   # PSU1 28 V -> J2 (DE9)
        current_limits={"PSU1_I": 1.0},       # TBD
        uart_port=None,                       # e.g. "/dev/ttyUSB0" (USB-RS422 on J2)
        uart_baud=115200,
        steps=[                               # sequence TBD
            "wait 30m",
        ],
    ),
    "B": dict(
        name="System B motherboard v.0 + DataHub+ power",
        power_relays="RL8",                   # PSU2 5V5 -> J1, PSU3 3V3 -> J2
        current_limits={"PSU2_I": 1.5, "PSU3_I": 1.0},   # TBD
        uart_port=None,                       # no UART on this board
        steps=[                               # harness TBD: rail terminals -> OUT1..4
            "log rails OUT1/OUT2 -> LOAD_1/LOAD_2",
            "on RL9", "load 1 128", "load 2 128",
            "wait 15m",
            "load 1 0", "load 2 0", "off RL9",
            "log rails OUT3/OUT4 -> LOAD_1/LOAD_2",
            "on RL10", "load 1 128", "load 2 128",
            "wait 15m",
            "load 1 0", "load 2 0", "off RL10",
        ],
    ),
    "C": dict(
        name="System B motherboard v.1 + System A DataHub (JULIET)",
        # OPEN POINT: this board also needs +3V7 and +/-15 V, which the EGSE
        # DUT_C connector does not give.
        power_relays="RL13",                  # PSU2 5V5 + PSU3 3V3 -> J5 (DE15)
        current_limits={"PSU2_I": 1.5, "PSU3_I": 1.0},   # TBD
        uart_port=None,
        # JULIET link (juliet.py): System A UART, TX_System_A / RX_system_A on
        # the EGSE board's J7 "UARTs" connector -> 3.3 V USB-serial adapter.
        juliet_port="/dev/ttyUSB0",
        juliet_init=[                         # sent juliet_boot_s after every power on
            "alive",
            "cb on",                          # constant-bias mode: science data flows
        ],
        steps=[                               # sequence TBD
            "wait 15m",
            "juliet cb off",
            "juliet sweep 10 5",              # 10 sweeps, period 5 (JULIET units)
            "wait 15m",
        ],
    ),
}

# common to all DUTs (a DUT may override any of them in its dict)
DEFAULTS = dict(
    loads=[0, 0, 0],     # load settings at power on
    settle_s=5,          # after power on, before the steps (SEL watch already on)
    off_s=10,            # after power off, before the next DUT
    sel_samples=3,       # this many reads in a row above the limit = SEL
    sel_off_s=10,        # off time after a SEL
    sel_max=5,           # more SELs than this in one run: skip the DUT
    # JULIET link (only for a DUT with juliet_port):
    juliet_baud=115200,
    juliet_init=[],      # commands sent juliet_boot_s after every power on
    juliet_boot_s=20,    # time the DUT needs to boot before it can answer
    juliet_alive_s=10,   # send "alive" this often
    juliet_silent_s=60,  # no frame for this long = DUT not answering -> power cycle
    silent_max=5,        # more no-answer power cycles than this in one run: skip
)
LINK_FAILS_MAX = 10      # status reads failing in a row = link lost, reconnect


class LinkLost(Exception):
    pass


class Abort(Exception):
    """Too many SELs: give up on this DUT for this cycle."""


def parse_duration(s: str) -> float:
    s = s.strip().lower()
    mult = {"s": 1, "m": 60, "h": 3600}.get(s[-1:])
    return float(s[:-1]) * mult if mult else float(s)


def channel_index(name: str) -> int:
    for i, c in enumerate(egse.CHANNELS):
        if c[0] == name:
            return i
    raise SystemExit(f"settings: no ADC channel '{name}' (see egse.CHANNELS)")


def check_settings():
    for key in ORDER:
        d = {**DEFAULTS, **DUTS[key]}
        egse.check_interlock(egse.relay_mask(d["power_relays"]))
        egse.check_loads(d["loads"])
        for ch in d["current_limits"]:
            channel_index(ch)
        for line in d["steps"]:
            word, _, arg = line.strip().partition(" ")
            word = word.lower()
            if word in ("on", "off", "set"):
                egse.relay_mask(arg) if arg.strip() else None
            elif word == "wait":
                parse_duration(arg)
            elif word == "load":
                n, v = arg.split()
                assert 1 <= int(n) <= egse.N_LOADS and 0 <= int(v) <= 255, line
            elif word == "juliet":
                juliet.command(arg)
            elif word not in ("dut", "log"):
                raise SystemExit(f"settings DUT {key}: unknown step '{line}'")
        for line in d["juliet_init"]:
            juliet.command(line)


# logging
class Logs:
    HEADER = (["pc_time", "dut", "phase", "fpga_ms", "sweep", "flags", "relays", "uc_status"]
              + [f"load{i + 1}" for i in range(egse.N_LOADS)]
              + [f"{c[0]}_{c[1]}" for c in egse.CHANNELS])

    def __init__(self, logdir: str):
        stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
        self.dir = os.path.join(logdir, f"radtest_{stamp}")
        os.makedirs(self.dir, exist_ok=True)
        self.events = open(os.path.join(self.dir, "events.log"), "a")
        self.day = None
        self.csv_f = None
        self.rows = 0

    def event(self, msg: str) -> None:
        line = f"{dt.datetime.now().isoformat(timespec='milliseconds')} {msg}"
        print(line, flush=True)
        self.events.write(line + "\n")
        self.events.flush()

    def status(self, dut: str, phase: str, s: egse.Status) -> None:
        now = dt.datetime.fromtimestamp(s.t_pc)
        day = now.strftime("%Y%m%d")
        if day != self.day:                       # new file every day
            if self.csv_f:
                self.csv_f.close()
            path = os.path.join(self.dir, f"status_{day}.csv")
            new = not os.path.exists(path)
            self.csv_f = open(path, "a", newline="")
            self.csv = csv.writer(self.csv_f)
            if new:
                self.csv.writerow(self.HEADER)
            self.day = day
        self.csv.writerow([now.isoformat(timespec="milliseconds"), dut, phase, s.fpga_ms,
                           s.sweep_cnt, s.flags, f"0x{s.relays:06X}", s.uc_status]
                          + list(s.loads) + [f"{v:.4f}" for v in s.eng])
        self.rows += 1
        if self.rows % 20 == 0:
            self.flush()

    def flush(self):
        if self.csv_f:
            self.csv_f.flush()
            os.fsync(self.csv_f.fileno())         # survive a power cut


# DUT UART: log everything the DUT sends (only when the Pi owns the port)
class DutUart:
    def __init__(self, port: str, baud: int, path: str, logs: Logs):
        import serial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.f = open(path, "ab")
        self.logs = logs
        self.stop = threading.Event()
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()
        logs.event(f"DUT UART open on {port} @ {baud}")

    def _reader(self):
        while not self.stop.is_set():
            try:
                data = self.ser.read(256)
            except Exception as exc:                  # adapter unplugged, ...
                self.logs.event(f"DUT UART error: {exc}")
                return
            if data:
                stamp = dt.datetime.now().isoformat(timespec="milliseconds").encode()
                self.f.write(b"[" + stamp + b"] " + data + b"\n")
                self.f.flush()

    def send(self, text: str):
        self.ser.write(text.encode() + b"\r\n")
        self.logs.event(f"DUT TX {text}")

    def close(self):
        self.stop.set()
        self.t.join(1)
        self.ser.close()
        self.f.close()


# simulated DataHub (--simulate)
class FakeEGSE:
    def __init__(self, sel_chance: float = 0.0):
        self.relays, self.loads = 0, (0,) * egse.N_LOADS
        self.sel_chance = sel_chance
        self.latched = None
        self.t0 = time.time()
        self.sweep = 0

    def set_and_verify(self, relays, loads=None, retries=2):
        mask = egse.relay_mask(relays)
        egse.check_interlock(mask)
        self.relays = mask
        self.loads = egse.check_loads(loads if loads is not None else self.loads)
        if mask == 0:
            self.latched = None
        return self.get_status()

    def get_status(self):
        self.sweep = (self.sweep + 1) & 0xFF
        raw = [0] * 12
        for ch in range(0, 12, 2):
            raw[ch] = 1000 if self.relays else 0
            raw[ch + 1] = 300 if self.relays else 0
        if self.relays and self.latched is None and random.random() < self.sel_chance:
            self.latched = random.choice([1, 3, 5])
        if self.latched is not None:
            raw[self.latched] = 2500               # ~2 A
        volts = [r * egse.VREF / 4096 for r in raw]
        eng = [v * c[2] + c[3] for v, c in zip(volts, egse.CHANNELS)]
        return egse.Status(time.time(), egse.FLAG_ADC_VALID, 0, 0, self.relays, self.loads,
                           int((time.time() - self.t0) * 1000) & 0xFFFFFF, self.sweep, raw,
                           egse.UC_SD_FILE_OPEN, volts, eng)

    def close(self):
        pass


class FakeJuliet:
    """--simulate: a DUT that answers every command at once."""

    def __init__(self, event):
        self.last_rx = 0.0
        self.counts = dict(tx=0, rx=0)
        event("JULIET link SIMULATED")

    def do(self, line):
        juliet.command(line)
        self.counts["tx"] += 1
        self.counts["rx"] += 1
        self.last_rx = time.time()

    def close(self):
        pass


def get_juliet(key, cfg, logs, simulate, cache):
    """One JULIET link per DUT, opened on first use and kept; reopened if it died."""
    j = cache.get(key)
    if j is not None and (simulate or j.t.is_alive()):
        return j
    if j is not None:
        j.close()
    try:
        j = FakeJuliet(logs.event) if simulate else juliet.Juliet(
            cfg["juliet_port"], os.path.join(logs.dir, f"juliet_{key}"),
            cfg["juliet_baud"], event=logs.event)
    except Exception as exc:                               
        logs.event(f"DUT {key}: cannot open JULIET link {cfg['juliet_port']}: {exc}")
        j = None
    cache[key] = j
    return j


# one DUT, one run
class DutRun:
    def __init__(self, key: str, link, logs: Logs, simulate: bool, juliets: dict):
        self.key, self.link, self.logs = key, link, logs
        self.cfg = {**DEFAULTS, **DUTS[key]}
        self.name = f"DUT {key}"
        self.power = egse.relay_mask(self.cfg["power_relays"])
        self.mask = 0
        self.loads = tuple(self.cfg["loads"])
        self.limits = [(channel_index(ch), float(lim))
                       for ch, lim in self.cfg["current_limits"].items()]
        self.sel_count = 0
        self.over = 0
        self.fails = 0
        self.phase = "off"
        self.uart = None
        port = self.cfg.get("uart_port")
        if port and not simulate:
            try:
                path = os.path.join(logs.dir, f"dut_{key}_uart.log")
                self.uart = DutUart(port, int(self.cfg.get("uart_baud", 115200)), path, logs)
            except Exception as exc:
                logs.event(f"{self.name}: cannot open DUT UART {port}: {exc}")
        self.jul = (get_juliet(key, self.cfg, logs, simulate, juliets)
                    if self.cfg.get("juliet_port") else None)
        self.silent_count = 0
        self.t_on = 0.0
        self.t_alive = 0.0
        self.init_sent = False

    def apply(self, mask: int, loads=None):
        loads = tuple(loads) if loads is not None else self.loads
        self.link.set_and_verify(mask, loads)
        self.mask, self.loads = mask, loads
        self.logs.event(f"{self.name}: relays 0x{mask:06X} "
                        f"{' '.join(egse.relay_names(mask)) or '(off)'} loads {list(loads)}")

    def power_on(self):
        self.phase = "on"
        self.logs.event(f"{self.name}: POWER ON")
        self.apply(self.power, self.cfg["loads"])
        self.powered()

    def powered(self):
        """Start of an on period: restart SEL and JULIET bookkeeping."""
        self.over = 0
        self.t_on = time.time()
        self.init_sent = False

    def power_off(self):
        self.phase = "off"
        self.apply(0, (0,) * egse.N_LOADS)
        self.logs.event(f"{self.name}: POWER OFF")

    def sample(self):
        try:
            s = self.link.get_status()
        except egse.EGSEError as exc:
            self.fails += 1
            self.logs.event(f"{self.name}: status read failed ({self.fails}): {exc}")
            if self.fails >= LINK_FAILS_MAX:
                raise LinkLost(f"{self.fails} status reads failed in a row")
            return
        self.fails = 0
        self.logs.status(self.key, self.phase, s)
        if self.phase == "on" and s.adc_ok:
            tripped = [(egse.CHANNELS[i][0], s.eng[i], lim)
                       for i, lim in self.limits if s.eng[i] > lim]
            self.over = self.over + 1 if tripped else 0
            if self.over >= self.cfg["sel_samples"]:
                self.sel_count += 1
                what = ", ".join(f"{n}={v:.3f} A > {lim} A" for n, v, lim in tripped)
                self.power_cycle(f"SEL #{self.sel_count} ({what})")
                if self.sel_count > self.cfg["sel_max"]:
                    raise Abort(f"more than {self.cfg['sel_max']} SELs")
                return
        if self.phase == "on":
            self.check_juliet()

    def jsend(self, line: str):
        try:
            self.jul.do(line)
        except OSError as exc:                     # adapter unplugged: reopened next run
            self.logs.event(f"{self.name}: JULIET send failed ({line}): {exc}")

    def check_juliet(self):
        """Keep the DUT talking: init after boot, 'alive' every few s, power cycle if silent."""
        if not self.jul:
            return
        now = time.time()
        if now - self.t_on < self.cfg["juliet_boot_s"]:
            return                                 # still booting
        if not self.init_sent:
            for line in self.cfg["juliet_init"]:
                self.jsend(line)
            self.init_sent = True
        if now - self.t_alive >= self.cfg["juliet_alive_s"]:
            self.jsend("alive")
            self.t_alive = now
        silent = now - max(self.jul.last_rx, self.t_on + self.cfg["juliet_boot_s"])
        if silent > self.cfg["juliet_silent_s"]:
            self.silent_count += 1
            self.power_cycle(f"NO ANSWER #{self.silent_count} (nothing received for {silent:.0f} s)")
            if self.silent_count > self.cfg["silent_max"]:
                raise Abort(f"more than {self.cfg['silent_max']} no-answer power cycles")

    def power_cycle(self, why: str):
        self.logs.event(f"{self.name}: {why} -> power cycle")
        keep_mask, keep_loads = self.mask, self.loads
        self.power_off()
        self.phase = "sel_off"
        self.monitor(self.cfg["sel_off_s"])
        self.phase = "on"
        self.logs.event(f"{self.name}: POWER ON after power cycle")
        self.apply(keep_mask, keep_loads)
        self.powered()

    def monitor(self, seconds: float):
        end = time.time() + seconds
        while True:
            t0 = time.time()
            self.sample()
            left = end - time.time()
            if left <= 0:
                return
            time.sleep(max(0.0, min(left, PERIOD_S - (time.time() - t0))))

    def run_step(self, line: str):
        word, _, arg = line.strip().partition(" ")
        word = word.lower()
        if word == "wait":
            self.monitor(parse_duration(arg))
        elif word in ("on", "off", "set"):
            m = egse.relay_mask(arg) if arg.strip() else 0
            if word == "on":
                mask = self.mask | m
            elif word == "off":
                mask = (self.mask & ~m) | self.power
            else:
                mask = m | self.power
            self.apply(mask)
        elif word == "load":
            n, val = arg.split()
            loads = list(self.loads)
            loads[int(n) - 1] = int(val)
            self.apply(self.mask, loads)
        elif word == "dut":
            if self.uart:
                self.uart.send(arg)
            else:
                self.logs.event(f"{self.name}: no DUT UART, not sent: {arg}")
        elif word == "juliet":
            if self.jul:
                self.jsend(arg)
            else:
                self.logs.event(f"{self.name}: no JULIET link, not sent: {arg}")
        elif word == "log":
            self.logs.event(f"{self.name}: {arg}")

    def run(self):
        self.logs.event(f"===== {self.name}: {self.cfg['name']} =====")
        try:
            self.power_on()
            self.monitor(self.cfg["settle_s"])
            for line in self.cfg["steps"]:
                self.run_step(line)
            self.logs.event(f"{self.name}: done, {self.sel_count} SEL(s), "
                            f"{self.silent_count} no-answer power cycle(s)"
                            + (f", JULIET {self.jul.counts}" if self.jul else ""))
        except Abort as exc:
            self.logs.event(f"{self.name}: ABORTED for this cycle: {exc}")
        finally:
            if self.uart:
                self.uart.close()
            self.power_off()       # if the link is dead this raises -> reconnect
        self.monitor(self.cfg["off_s"])
        return self.sel_count

def open_link(a, logs):
    """Open the DataHub and switch everything off; retry until it works."""
    while True:
        link = None
        try:
            link = FakeEGSE(a.sel_chance) if a.simulate else egse.EGSE(a.port)
            link.set_and_verify(0, (0,) * egse.N_LOADS)
            logs.event(f"DataHub link open on {a.port}{' (SIMULATED)' if a.simulate else ''}, "
                       f"all outputs off")
            return link
        except Exception as exc:                           
            logs.event(f"DataHub link not available ({exc}), retry in 10 s")
            if link:
                link.close()
            time.sleep(10)


def stop_on_sigterm(*_):
    raise KeyboardInterrupt        # systemctl stop -> same clean exit as Ctrl+C


def main():
    ap = argparse.ArgumentParser(description="Radiation test runner (settings at the top of the file)")
    ap.add_argument("--port", default=PORT, help="DataHub UART")
    ap.add_argument("--only", help="run only these DUTs, e.g. A or AC")
    ap.add_argument("--cycles", type=int, default=0, help="number of A-B-C cycles, 0 = for ever")
    ap.add_argument("--logdir", default=LOGDIR)
    ap.add_argument("--simulate", action="store_true", help="fake DataHub, no hardware")
    ap.add_argument("--sel-chance", type=float, default=0.0,
                    help="with --simulate: chance of a fake SEL per status read")
    a = ap.parse_args()

    check_settings()
    order = [k for k in ORDER if not a.only or k in a.only.upper()]
    signal.signal(signal.SIGTERM, stop_on_sigterm)

    logs = Logs(a.logdir)
    logs.event(f"radtest start, DUTs {' '.join(order)}, logs in {logs.dir}")
    link = open_link(a, logs)
    sel_total = {k: 0 for k in order}
    juliets = {}
    try:
        cycle = 0
        while a.cycles == 0 or cycle < a.cycles:
            cycle += 1
            logs.event(f"----- cycle {cycle}  (SELs so far: "
                       f"{', '.join(f'{k}={n}' for k, n in sel_total.items())}) -----")
            for key in order:
                try:
                    sel_total[key] += DutRun(key, link, logs, a.simulate, juliets).run()
                except (LinkLost, egse.EGSEError, OSError) as exc: # serial errors are OSError; EGSEError: no answer / not applied
                    logs.event(f"DUT {key}: LINK PROBLEM: {exc} -> reconnect")
                    link.close()
                    link = open_link(a, logs)
    except KeyboardInterrupt:
        logs.event("stopped (Ctrl+C or service stop)")
    finally:
        try:
            link.set_and_verify(0, (0,) * egse.N_LOADS)
            logs.event("all outputs off")
        except Exception as exc:       
            logs.event(f"!!! could not switch everything off: {exc}")
        link.close()
        for j in juliets.values():
            if j:
                j.close()
        logs.flush()
        logs.event(f"radtest end, {logs.rows} status rows in {logs.dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
