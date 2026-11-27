#!/usr/bin/env python3
"""
test_datahub.py - bench test of the EGSE DataHub (v2_EFI firmware).

    PC --USB-UART 115200 8N1--> STM32 UART8 --SPI4--> FPGA (A3P250)

Firmware under test:
    EGSE-DataHub-uC   Core/Src/egse_link.c   ('R' set outputs, 'S' status)
    EGSE-EFI-FPGA     hdl/EGSE_SPI_Slave.vhd, Relay_Controller.vhd, EGSE_Pkg.vhd

Bench setup: DataHub on its breakout board, powered from the bench supply,
nothing on the FPGA headers (no EGSE PCB, so no MAX11617 ADC). Connect a
3.3 V USB-UART adapter to UART8 (adapter TX -> uC RX, adapter RX -> uC TX,
GND -> GND).

Tests:
    link        sync 0xEB, version 0x05, FPGA frame ID 0x53, uC error flags
    alive       FPGA millisecond clock / ADC sweep counter (warn only: no ADC)
    relays      walking one over the 22 relay slots, read back each one
    loads       load settings L1 L2 L3 read back (several patterns)
    interlock   two relays of the same load group -> rejected, state unchanged
    unused      relay bits 22/23 (no relay) -> rejected
    resync      incomplete 'R' and garbage bytes are dropped, link recovers
    stress      many status reads back to back, error count and rate
    manual      (only with --manual) set one relay at a time and wait while
                you probe the FPGA pin on the breakout header with a meter

Usage:
    pip install pyserial
    python3 test_datahub.py                       # RPi: finds /dev/ttyUSB0 itself
    python test_datahub.py --list                 # show serial ports
    python test_datahub.py COM5                   # all automatic tests
    python test_datahub.py COM5 -t link relays    # selected tests
    python test_datahub.py COM5 --manual          # + pin-by-pin meter check
    python test_datahub.py --sim                  # dry run without hardware

Exit code 0 if every test passed, 1 otherwise.
"""

import argparse
import sys
import time

# ---------------------------------------------------------------- protocol --
BAUD = 115200
CMD_SET_OUTPUTS = 0x52  # 'R' + R2 R1 R0 L1 L2 L3
CMD_GET_STATUS = 0x53   # 'S' -> 35 bytes
FRAME_SYNC = 0xEB
FRAME_VERSION = 0x05
FRAME_LEN = 35
FPGA_FRAME_ID = 0x53
CMD_TIMEOUT_S = 0.050   # EGSE_CMD_TIMEOUT_MS in the uC

UC_STAT = {
    0x01: "SD_PRESENT",
    0x02: "SD_FILE_OPEN",
    0x04: "SD_ERROR",
    0x08: "SPI_ERROR",
    0x10: "UART_ERROR",
    0x20: "FPGA_SILENT",
}
UC_STAT_SPI_ERROR = 0x08
UC_STAT_UART_ERROR = 0x10
UC_STAT_FPGA_SILENT = 0x20

FLAG_ADC_ACK_ERR = 0x01
FLAG_CMD_REJECTED = 0x02
FLAG_SD_FIFO_FULL = 0x04
FLAG_ADC_VALID = 0x08

# Relay slots (EGSE_Pkg.vhd): slot i -> RL number, and the FPGA pin from
# constraint/EGSE_Toplevel.pdc (the numbers printed on the breakout headers).
RELAYS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 19, 20, 22, 23, 25)
SLOT_PIN = (82, 15, 61, 63, 69, 64, 62, 81, 76, 77, 60, 59, 80, 79, 71, 70, 78, 13, 16, 19, 72, 73)
PWM_PIN = (83, 22, 96)  # PWM_1..3 (load settings)
N_RELAYS = len(RELAYS)
RELAY_BIT = {rl: i for i, rl in enumerate(RELAYS)}

# Interlock groups as built in EGSE_Pkg.vhd (GROUP_LOAD_1..3)
GROUP_MASKS = {
    "LOAD_1": 0x00012304,  # RL3 RL9 RL10 RL14 RL17
    "LOAD_2": 0x00004318,  # RL4 RL5 RL9 RL10 RL15
    "LOAD_3": 0x00008C60,  # RL6 RL7 RL11 RL12 RL16
}
UNUSED_MASK = ~((1 << N_RELAYS) - 1) & 0xFFFFFF


def relay_mask(*rl_numbers):
    m = 0
    for n in rl_numbers:
        m |= 1 << RELAY_BIT[n]
    return m


def is_legal(mask):
    if mask & UNUSED_MASK:
        return False
    for g in GROUP_MASKS.values():
        v = mask & g
        if v & (v - 1):
            return False
    return True


class Status:
    """One decoded 35-byte 'S' answer."""

    def __init__(self, raw):
        self.raw = bytes(raw)
        f = self.raw[3:]
        self.sync = raw[0]
        self.version = raw[1]
        self.uc = raw[2]
        self.fpga_id = f[0]
        self.relays = int.from_bytes(f[1:4], "big")
        self.loads = tuple(f[4:7])
        self.flags = f[7]
        self.accepted = f[8]
        self.rejected = f[9]
        self.sweep_ms = int.from_bytes(f[10:13], "big")
        self.sweep_cnt = f[13]
        packed = int.from_bytes(f[14:32], "big")
        self.adc = [(packed >> (12 * (11 - i))) & 0xFFF for i in range(12)]

    def uc_flags(self):
        return [n for b, n in UC_STAT.items() if self.uc & b] or ["-"]

    def relays_on(self):
        return [RELAYS[i] for i in range(N_RELAYS) if self.relays >> i & 1]

    def __str__(self):
        fl = []
        if self.flags & FLAG_ADC_ACK_ERR:
            fl.append("ADC_ACK_ERR")
        if self.flags & FLAG_CMD_REJECTED:
            fl.append("REJECTED")
        if self.flags & FLAG_SD_FIFO_FULL:
            fl.append("SD_FIFO_FULL")
        if self.flags & FLAG_ADC_VALID:
            fl.append("ADC_VALID")
        return (
            f"sync={self.sync:02X} ver={self.version:02X} uC=[{','.join(self.uc_flags())}] "
            f"fpga_id={self.fpga_id:02X} relays=0x{self.relays:06X} {self.relays_on()} "
            f"loads={list(self.loads)} flags=[{','.join(fl) or '-'}] "
            f"acc={self.accepted} rej={self.rejected} sweep_ms={self.sweep_ms} "
            f"sweep_cnt={self.sweep_cnt}\n    AIN={self.adc}"
        )


# ------------------------------------------------------------------ link ---
class DataHub:
    def __init__(self, port):
        self.ser = port
        self.ser.reset_input_buffer()

    def set_outputs(self, relays, loads=(0, 0, 0)):
        cmd = bytes([CMD_SET_OUTPUTS]) + (relays & 0xFFFFFF).to_bytes(3, "big") + bytes(loads)
        self.ser.write(cmd)
        self.ser.flush()

    def status(self, timeout=0.5):
        self.ser.reset_input_buffer()
        self.ser.write(bytes([CMD_GET_STATUS]))
        self.ser.flush()
        raw = bytearray()
        t_end = time.monotonic() + timeout
        while len(raw) < FRAME_LEN and time.monotonic() < t_end:
            raw += self.ser.read(FRAME_LEN - len(raw))
        if len(raw) != FRAME_LEN:
            raise TimeoutError(f"status: got {len(raw)}/{FRAME_LEN} bytes: {raw.hex(' ')}")
        return Status(raw)

    def write_raw(self, data):
        self.ser.write(bytes(data))
        self.ser.flush()


# ------------------------------------------------------------- simulator ---
class SimPort:
    """Mimics egse_link.c + the FPGA, for --sim dry runs of this script."""

    def __init__(self):
        self.out = bytearray()
        self.relays, self.loads = 0, (0, 0, 0)
        self.acc = self.rej = 0
        self.rejected_flag = 0
        self.pending = None  # partial 'R'
        self.t0 = time.monotonic()

    def reset_input_buffer(self):
        self.out.clear()

    def flush(self):
        pass

    def close(self):
        pass

    def write(self, data):
        now = time.monotonic()
        for b in data:
            if self.pending is not None and now - self.pending[0] > CMD_TIMEOUT_S:
                self.pending = None
            if self.pending is not None:
                self.pending[1].append(b)
                if len(self.pending[1]) == 6:
                    d = self.pending[1]
                    self.pending = None
                    mask = int.from_bytes(d[:3], "big")
                    if is_legal(mask):
                        self.relays, self.loads = mask, tuple(d[3:6])
                        self.acc, self.rejected_flag = (self.acc + 1) & 0xFF, 0
                    else:
                        self.rej, self.rejected_flag = (self.rej + 1) & 0xFF, 1
            elif b == CMD_SET_OUTPUTS:
                self.pending = (now, bytearray())
            elif b == CMD_GET_STATUS:
                ms = int((now - self.t0) * 1000) & 0xFFFFFF
                f = bytes([FPGA_FRAME_ID]) + self.relays.to_bytes(3, "big") + bytes(self.loads)
                f += bytes([FLAG_ADC_ACK_ERR | self.rejected_flag << 1, self.acc, self.rej])
                f += ms.to_bytes(3, "big") + bytes([(ms // 100) & 0xFF]) + bytes(18)
                self.out += bytes([FRAME_SYNC, FRAME_VERSION, 0x00]) + f

    def read(self, n):
        r, self.out[:] = bytes(self.out[:n]), self.out[n:]
        return r


# ---------------------------------------------------------------- tests ----
class Tester:
    def __init__(self, hub, verbose=False):
        self.hub = hub
        self.verbose = verbose
        self.results = []  # (name, ok, note)

    def log(self, msg):
        print(msg, flush=True)

    def check(self, cond, msg):
        if not cond:
            raise AssertionError(msg)

    def run(self, name, fn):
        self.log(f"\n=== {name} ===")
        try:
            note = fn() or ""
            self.results.append((name, True, note))
            self.log(f"--> PASS {note}")
        except (AssertionError, TimeoutError) as e:
            self.results.append((name, False, str(e)))
            self.log(f"--> FAIL: {e}")
        finally:
            try:
                self.hub.set_outputs(0)  # always leave everything off
            except Exception:
                pass

    # helpers
    def apply(self, relays, loads=(0, 0, 0)):
        """Send 'R', read back, return (before, after)."""
        before = self.hub.status()
        self.hub.set_outputs(relays, loads)
        after = self.hub.status()
        if self.verbose:
            self.log(f"  R {relays:06X} {list(loads)} -> {after}")
        return before, after

    def expect_accepted(self, relays, loads, label):
        before, after = self.apply(relays, loads)
        self.check(after.accepted == (before.accepted + 1) & 0xFF,
                   f"{label}: accepted counter {before.accepted} -> {after.accepted}, expected +1")
        self.check(after.rejected == before.rejected,
                   f"{label}: rejected counter changed {before.rejected} -> {after.rejected}")
        self.check(not after.flags & FLAG_CMD_REJECTED, f"{label}: REJECTED flag set")
        self.check(after.relays == relays,
                   f"{label}: relays read back 0x{after.relays:06X}, sent 0x{relays:06X}")
        self.check(after.loads == tuple(loads),
                   f"{label}: loads read back {list(after.loads)}, sent {list(loads)}")

    def expect_rejected(self, relays, loads, label):
        # put a known legal state first, the reject must leave it alone
        ref_relays, ref_loads = relay_mask(1), (11, 22, 33)
        self.hub.set_outputs(ref_relays, ref_loads)
        before, after = self.apply(relays, loads)
        self.check(before.relays == ref_relays and before.loads == ref_loads,
                   f"{label}: could not set reference state")
        self.check(after.rejected == (before.rejected + 1) & 0xFF,
                   f"{label}: rejected counter {before.rejected} -> {after.rejected}, expected +1")
        self.check(after.accepted == before.accepted,
                   f"{label}: accepted counter changed {before.accepted} -> {after.accepted}")
        self.check(after.flags & FLAG_CMD_REJECTED, f"{label}: REJECTED flag not set")
        self.check(after.relays == ref_relays,
                   f"{label}: relays changed to 0x{after.relays:06X} on a rejected command")
        self.check(after.loads == ref_loads,
                   f"{label}: loads changed to {list(after.loads)} on a rejected command")

    # tests
    def t_link(self):
        s = self.hub.status()
        self.log(f"  {s}")
        self.check(s.sync == FRAME_SYNC, f"sync byte 0x{s.sync:02X}, expected 0xEB")
        self.check(s.version == FRAME_VERSION, f"version 0x{s.version:02X}, expected 0x05")
        self.check(not s.uc & UC_STAT_SPI_ERROR, "uC reports SPI_ERROR (HAL SPI transfer failed)")
        self.check(s.fpga_id == FPGA_FRAME_ID and not s.uc & UC_STAT_FPGA_SILENT,
                   f"FPGA frame ID 0x{s.fpga_id:02X}, expected 0x53 (FPGA not programmed / "
                   f"SPI wiring / CS / clock?)")
        notes = []
        if s.uc & UC_STAT_UART_ERROR:
            notes.append("UART_ERROR seen since boot (often a glitch at connect; ok if it does not grow)")
        if not s.uc & 0x01:
            notes.append("no SD card")
        elif s.uc & 0x04:
            notes.append("SD_ERROR")
        return "; ".join(notes)

    def t_alive(self):
        a = self.hub.status()
        time.sleep(1.5)
        b = self.hub.status()
        self.log(f"  t0: sweep_ms={a.sweep_ms} cnt={a.sweep_cnt} flags=0x{a.flags:02X}")
        self.log(f"  t1: sweep_ms={b.sweep_ms} cnt={b.sweep_cnt} flags=0x{b.flags:02X}")
        if b.sweep_cnt != a.sweep_cnt or b.sweep_ms != a.sweep_ms:
            dt = (b.sweep_ms - a.sweep_ms) & 0xFFFFFF
            return f"ADC sweeps running ({(b.sweep_cnt - a.sweep_cnt) & 0xFF} in ~1.5 s, dt {dt} ms)"
        why = "ADC ack error (expected: no MAX11617 without the EGSE PCB)" \
            if b.flags & FLAG_ADC_ACK_ERR else "no ack error flag either"
        return f"WARNING sweep counter/time frozen - {why}"

    def t_relays(self):
        for i, rl in enumerate(RELAYS):
            self.expect_accepted(1 << i, (0, 0, 0), f"RL{rl} (slot {i})")
            self.log(f"  RL{rl:<2} slot {i:<2} pin {SLOT_PIN[i]:<3} ok")
        legal_all = 0
        for i in range(N_RELAYS):
            if is_legal(legal_all | 1 << i):
                legal_all |= 1 << i
        self.expect_accepted(legal_all, (0, 0, 0), "many relays at once")
        self.log(f"  {bin(legal_all).count('1')} relays at once (0x{legal_all:06X}) ok")
        self.expect_accepted(0, (0, 0, 0), "all off")

    def t_loads(self):
        for loads in [(0, 0, 0), (255, 0, 0), (0, 255, 0), (0, 0, 255), (0x55, 0xAA, 0x0F),
                      (1, 128, 254), (255, 255, 255), (0, 0, 0)]:
            self.expect_accepted(0, loads, f"loads {list(loads)}")
            self.log(f"  loads {list(loads)} ok")

    def t_interlock(self):
        for name, g in GROUP_MASKS.items():
            members = [RELAYS[i] for i in range(N_RELAYS) if g >> i & 1]
            # every pair of the group must be rejected
            for a in range(len(members)):
                for b in range(a + 1, len(members)):
                    pair = (members[a], members[b])
                    self.expect_rejected(relay_mask(*pair), (99, 99, 99), f"{name} RL{pair[0]}+RL{pair[1]}")
            # each single member must be accepted
            for m in members:
                self.expect_accepted(relay_mask(m), (0, 0, 0), f"{name} RL{m} alone")
            self.log(f"  {name} {members}: pairs rejected, singles accepted")

    def t_unused(self):
        for bit in range(N_RELAYS, 24):
            self.expect_rejected(1 << bit, (0, 0, 0), f"unused bit {bit}")
            self.log(f"  bit {bit} rejected ok")

    def t_resync(self):
        s0 = self.hub.status()
        # incomplete 'R' (3 of 6 data bytes) then silence > 50 ms: must be dropped
        self.hub.write_raw([CMD_SET_OUTPUTS, 0x00, 0x00, 0x01])
        time.sleep(CMD_TIMEOUT_S * 3)
        s1 = self.hub.status()
        self.check(s1.accepted == s0.accepted and s1.rejected == s0.rejected,
                   "incomplete 'R' was executed")
        # garbage bytes that are not 'R'/'S' must be ignored
        self.hub.write_raw(bytes(range(0x00, 0x52)) + b"\xFF\xEB\x00")
        time.sleep(0.05)
        s2 = self.hub.status()
        self.check(s2.sync == FRAME_SYNC and s2.accepted == s0.accepted, "garbage disturbed the link")
        # and a normal command still works
        self.expect_accepted(relay_mask(1), (1, 2, 3), "after resync")

    def t_stress(self, n=500):
        errors, t0 = 0, time.monotonic()
        first = self.hub.status()
        for k in range(n):
            try:
                s = self.hub.status()
                if s.sync != FRAME_SYNC or s.fpga_id != FPGA_FRAME_ID or s.uc & (UC_STAT_SPI_ERROR | UC_STAT_FPGA_SILENT):
                    errors += 1
                    self.log(f"  bad frame #{k}: {s.raw.hex(' ')}")
            except TimeoutError as e:
                errors += 1
                self.log(f"  #{k}: {e}")
        dt = time.monotonic() - t0
        last = self.hub.status()
        self.check(errors == 0, f"{errors}/{n} bad status frames")
        self.check(last.accepted == first.accepted, "status reads changed the accepted counter")
        if last.uc & UC_STAT_UART_ERROR and not first.uc & UC_STAT_UART_ERROR:
            raise AssertionError("UART_ERROR appeared during the stress test")
        return f"{n} reads, {n / dt:.0f} reads/s, {1000 * dt / n:.1f} ms each"

    def t_manual(self):
        self.log("  Probe each FPGA pin on the breakout headers (vs GND): ON ~3.3 V, OFF ~0 V.")
        self.log("  Enter = next, r = repeat, q = stop.")
        bad = []
        steps = [(f"RL{rl}", SLOT_PIN[i], 1 << i, (0, 0, 0)) for i, rl in enumerate(RELAYS)]
        steps += [(f"PWM_{j + 1} (load {j + 1} = 128, ~50 % duty, meter ~1.65 V DC)", PWM_PIN[j], 0,
                   tuple(128 if k == j else 0 for k in range(3))) for j in range(3)]
        for name, pin, relays, loads in steps:
            while True:
                self.hub.set_outputs(relays, loads)
                ans = input(f"  {name:<50} -> pin {pin:<3} HIGH?  [Enter/y = ok, n = bad, r, q] ").strip().lower()
                if ans != "r":
                    break
            if ans == "q":
                break
            if ans == "n":
                bad.append(f"{name}/pin {pin}")
        self.check(not bad, "bad outputs: " + ", ".join(bad))


TESTS = ["link", "alive", "relays", "loads", "interlock", "unused", "resync", "stress"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", help="serial port of the USB-UART on UART8 (e.g. COM5)")
    ap.add_argument("-t", "--tests", nargs="+", choices=TESTS, default=TESTS)
    ap.add_argument("--manual", action="store_true", help="add the pin-by-pin meter check")
    ap.add_argument("--stress-n", type=int, default=500)
    ap.add_argument("--sim", action="store_true", help="run against a built-in simulator")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    if args.list:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(f"{p.device:10} {p.description}")
        return 0

    if args.sim:
        port = SimPort()
    else:
        import serial
        if not args.port:
            from serial.tools import list_ports
            usb = sorted(p.device for p in list_ports.comports()
                         if "USB" in p.device or "ACM" in p.device or p.vid is not None)
            if len(usb) != 1:
                ap.error(f"give a serial port, found {usb or 'none'} (see --list)")
            args.port = usb[0]
            print(f"using {args.port}")
        port = serial.Serial(args.port, BAUD, timeout=0.2, write_timeout=1)
        time.sleep(0.1)

    t = Tester(DataHub(port), args.verbose)
    tests = {
        "link": t.t_link, "alive": t.t_alive, "relays": t.t_relays, "loads": t.t_loads,
        "interlock": t.t_interlock, "unused": t.t_unused, "resync": t.t_resync,
        "stress": lambda: t.t_stress(args.stress_n),
    }
    print(f"EGSE DataHub test - {'SIMULATOR' if args.sim else args.port} - {time.strftime('%Y-%m-%d %H:%M:%S')}")
    try:
        for name in args.tests:
            t.run(name, tests[name])
            if name == "link" and not t.results[-1][1]:
                print("\nLink test failed - stopping (nothing else can work).")
                break
        if args.manual:
            t.run("manual", t.t_manual)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            t.hub.set_outputs(0)
        except Exception:
            pass
        port.close()

    print("\n=========== SUMMARY ===========")
    for name, ok, note in t.results:
        print(f"  {'PASS' if ok else 'FAIL'}  {name:<10} {note}")
    n_fail = sum(not ok for _, ok, _ in t.results)
    print(f"  {len(t.results) - n_fail} passed, {n_fail} failed")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
