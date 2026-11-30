#!/usr/bin/env python3
"""
egse.py - Raspberry Pi client for the EGSE DataHub v2.

Two commands, one fixed answer (REQUIREMENTS.md, ICD-1):

    set_outputs(relays, loads) -> b'R' + 3 relay bytes + 3 load bytes    no reply
    get_status()               -> b'S'                                   35-byte status frame

The 22 relays are one 24-bit number sent most significant byte first
(r2 r1 r0, bit 0 of r0 = RL1; see RELAYS below for the bit of each relay),
like every multi-byte number on the link;
the 3 load settings are three separate values, load 1 first.

Relays and load settings always travel together and are applied together
(or, if the relay word breaks the interlock, not at all).

The status frame is read from the FPGA at the moment the Pi asks: the uC
does one SPI transfer and forwards the FPGA's whole status vector (relays,
loads, flags, counters and the 12 ADC values of the latest sweep, all from
the same instant). A command is applied as soon as the uC forwards it, so
the next status already shows it; SETTLE_S only covers the UART and uC
latency.

Library use:
    from egse import EGSE
    with EGSE('/dev/serial0') as e:
        e.set_outputs(['RL1', 'RL17'], loads=(0, 128, 0))
        s = e.get_status()
        print(s.relays_on(), s.loads, s.eng)

Command line:
    python3 egse.py /dev/serial0 status
    python3 egse.py /dev/serial0 set RL1 RL17 RL4     # turn these on; relays already on stay on
    python3 egse.py /dev/serial0 set RL4 -RL17        # RL4 on, RL17 off, the rest unchanged
    python3 egse.py /dev/serial0 load 2 128           # load 2 PWM = 128/256; relays unchanged
    python3 egse.py /dev/serial0 off RL1 RL4          # turn these off; the rest and loads unchanged
    python3 egse.py /dev/serial0 off                  # all relays off, loads 0
    python3 egse.py /dev/serial0 walk                 # each relay alone for 1 s

Needs pyserial (sudo apt install python3-serial).
"""

import sys
import time
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Sequence, Union

try:
    import serial
except ImportError:  # decode_sd.py works without pyserial
    serial = None

BAUD = 115200
FRAME_LEN = 35   # EB 05 uc_status + the 32-byte FPGA status vector
SYNC = 0xEB
VERSION = 0x05
FPGA_FRAME_ID = 0x53  # byte 0 of the FPGA status vector ('S')
SETTLE_S = 0.02  # wait after a command before reading it back

N_RELAYS = 22
N_LOADS = 3
RELAY_BYTES = 3

# The board has 22 relays: RL_CTRL_1..17, 19, 20, 22, 23 and 25 (RL18, RL21
# and RL24 became the PWM load drivers). The code maps schematic names to bits.
RELAYS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 19, 20, 22, 23, 25)
RELAY_BIT = {n: i for i, n in enumerate(RELAYS)}  # RL number -> bit

RELAY_INFO = {
    1:  "DUT_A power on: PSU1 (28 V) -> DUT_A (K3)",
    2:  "LOAD_1 polarity: K17 PWM_1 to the negative sink, K20/K22 negative current sense (-15 V rails)",
    3:  "DUT_A OUT2 -> LOAD_1 (K4)",
    4:  "DUT_A OUT3 -> LOAD_2 (K6)",
    5:  "DUT_A OUT4 -> LOAD_2 (K2)",
    6:  "DUT_A OUT5 -> LOAD_3 (K5)",
    7:  "DUT_A OUT6 -> LOAD_3 (K7)",
    8:  "DUT_B power on: PSU3 (3V3) + PSU2 (5V5) -> DUT_B DB25 (K9)",
    9:  "DUT_B OUT1 -> LOAD_1, OUT2 -> LOAD_2 (K8)",
    10: "DUT_B OUT3 -> LOAD_1, OUT4 -> LOAD_2 (K10)",
    11: "DUT_B OUT5 -> LOAD_3 (K11)",
    12: "DUT_B OUT6 -> LOAD_3 (K12)",
    13: "DUT_C power on: PSU3 (3V3) + PSU2 (5V5) -> DUT_C DE15 (K14)",
    14: "DUT_C OUT1 -> LOAD_1 (K13)",
    15: "DUT_C OUT2 -> LOAD_2 (K15)",
    16: "DUT_C OUT3 -> LOAD_3 (K16)",
    17: "DUT_A OUT1 -> LOAD_1 (K1)",
    19: "LOAD_1 K19: load 1 connect",
    20: "LOAD_2 K23: PWM current sink / 100k",
    22: "LOAD_2 K24: load 2 connect",
    23: "LOAD_3 K26: PWM current sink / 100k",
    25: "LOAD_3 K27: load 3 connect",
}

RELAY_GROUPS = {
    "LOAD_1": (17, 3, 9, 10, 14),
    "LOAD_2": (4, 5, 9, 10, 15),
    "LOAD_3": (6, 7, 11, 12, 16),
}

# ADC channels (MAX11617, VDD = 3.3 V reference, 12 bit) and scaling to
# engineering units, from the EGSE schematic:
#   voltage dividers 45k/5k            -> V = Vadc * 10
#   LOAD_1 voltage 100k / 10k / 10k-to-3V3 network -> V = 21 * Vadc - 33
#   LT6105, 0.03 ohm shunt, gain 10k/300 -> I = Vadc / 1.0 V/A
# Adjust GAIN/OFFSET after calibrating against a meter.
VREF = 3.3 #used in the frame decoding
CHANNELS = [
    # name          unit  gain   offset
    ("PSU1_V",      "V",  10.0,   0.0),
    ("PSU1_I",      "A",   1.0,   0.0),
    ("PSU2_V",      "V",  10.0,   0.0),
    ("PSU2_I",      "A",   1.0,   0.0),
    ("PSU3_V",      "V",  10.0,   0.0),
    ("PSU3_I",      "A",   1.0,   0.0),
    ("LOAD1_V",     "V",  21.0, -33.0),
    ("LOAD1_I",     "A",   1.0,   0.0),
    ("LOAD2_V",     "V",  10.0,   0.0),
    ("LOAD2_I",     "A",   1.0,   0.0),
    ("LOAD3_V",     "V",  10.0,   0.0),
    ("LOAD3_I",     "A",   1.0,   0.0),
]

# flags byte (FPGA status vector byte 7)
FLAG_ADC_ERROR = 0x01
FLAG_CMD_REJECTED = 0x02
FLAG_FIFO_AFULL = 0x04
FLAG_ADC_VALID = 0x08
# uC status byte (frame byte 2)
UC_SD_PRESENT = 0x01
UC_SD_FILE_OPEN = 0x02
UC_SD_ERROR = 0x04
UC_SPI_ERROR = 0x08
UC_UART_ERROR = 0x10
UC_FPGA_SILENT = 0x20


class EGSEError(Exception):
    pass


RelaySpec = Union[int, str, Iterable[Union[int, str]]]


def relay_mask(spec: RelaySpec) -> int:
    """int mask (bits = slots), '0x...', 'RL19', 19, or an iterable of names/numbers."""
    if isinstance(spec, int):
        return spec
    if isinstance(spec, str):
        s = spec.strip()
        if s.lower().startswith("0x"):
            return int(s, 16)
        spec = [x for x in s.replace(",", " ").split() if x]
    mask = 0
    for r in spec:
        n = int(str(r).upper().replace("RL", ""))
        if n not in RELAY_BIT:
            raise EGSEError(f"no relay {r} (this board has "
                            f"{' '.join('RL%d' % k for k in RELAYS)})")
        mask |= 1 << RELAY_BIT[n]
    return mask


def relay_names(mask: int) -> List[str]:
    return [f"RL{n}" for n in RELAYS if mask >> RELAY_BIT[n] & 1]


def check_interlock(mask: int) -> None:
    """Raise EGSEError if mask would be rejected by the FPGA."""
    if mask & ~((1 << N_RELAYS) - 1):
        raise EGSEError(f"bits above RL{N_RELAYS} set: 0x{mask:08X}")
    for group, members in RELAY_GROUPS.items():
        on = [n for n in members if mask >> (n - 1) & 1]
        if len(on) > 1:
            raise EGSEError(f"{group}: only one of {', '.join('RL%d' % n for n in on)} may be on")


def check_loads(loads: Sequence[int]) -> tuple:
    loads = tuple(int(x) for x in loads)
    if len(loads) != N_LOADS or any(not 0 <= x <= 255 for x in loads):
        raise EGSEError(f"loads must be {N_LOADS} values 0..255, got {loads}")
    return loads


@dataclass
class Status:
    t_pc: float # time.time() when the frame arrived
    flags: int
    accepted: int # FPGA counters, wrap at 256
    rejected: int
    relays: int
    loads: tuple  # N_LOADS settings, 0..255
    fpga_ms: int # FPGA time of the ADC sweep, wraps at 2^24 ms
    sweep_cnt: int
    raw: List[int]  # 12 ADC codes, AIN0..AIN11
    uc_status: int
    volts: List[float] = field(default_factory=list) # at the ADC pin
    eng: List[float] = field(default_factory=list) # in V / A

    def relays_on(self) -> List[str]:
        return relay_names(self.relays)

    @property
    def adc_ok(self) -> bool:
        return bool(self.flags & FLAG_ADC_VALID) and not self.flags & FLAG_ADC_ERROR

    def as_dict(self) -> dict:
        return {
            "t_pc": self.t_pc,
            "flags": self.flags,
            "adc_ok": self.adc_ok, 
            "adc_error": bool(self.flags & FLAG_ADC_ERROR),
            "last_cmd_rejected": bool(self.flags & FLAG_CMD_REJECTED),
            "fifo_afull": bool(self.flags & FLAG_FIFO_AFULL),
            "accepted": self.accepted,
            "rejected": self.rejected,
            "relays": f"0x{self.relays:06X}",
            "relays_on": self.relays_on(),
            "loads": list(self.loads),
            "fpga_ms": self.fpga_ms,
            "sweep_cnt": self.sweep_cnt,
            "uc_status": self.uc_status,
            "sd_file_open": bool(self.uc_status & UC_SD_FILE_OPEN),
            "sd_error": bool(self.uc_status & UC_SD_ERROR),
            "channels": [
                {"name": c[0], "unit": c[1], "raw": r, "value": round(v, 4)}
                for c, r, v in zip(CHANNELS, self.raw, self.eng)
            ],
        }


def decode_frame(frame: bytes, t_pc: float = None) -> Status:
    """35 bytes: EB 05 uc_status, then the FPGA status vector (32 bytes):

        0      0x53            8      accepted        14..31 AIN0..AIN11,
        1..3   relays R2 R1 R0 9      rejected               12 bit each,
        4..6   loads L1 L2 L3  10..12 sweep time, ms         packed MSB first
        7      flags           13     sweep counter
    """
    if len(frame) != FRAME_LEN:
        raise EGSEError(f"short frame: {len(frame)} of {FRAME_LEN} bytes")
    if frame[0] != SYNC or frame[1] != VERSION:
        raise EGSEError(f"bad frame header {frame[0]:02X} {frame[1]:02X}")
    uc = frame[2]
    f = frame[3:]
    if f[0] != FPGA_FRAME_ID:
        raise EGSEError(f"no status from the FPGA (byte 0 = 0x{f[0]:02X})"
                        + (" (uC: SPI error)" if uc & UC_SPI_ERROR else ""))
    relays = int.from_bytes(f[1:4], "big")
    loads = tuple(f[4:4 + N_LOADS])
    flags = f[7]
    acc, rej = f[8], f[9]
    fpga_ms = int.from_bytes(f[10:13], "big")
    sweep = f[13]
    packed = int.from_bytes(f[14:32], "big")  # 12 x 12 bit, AIN0 in the top bits
    raw = [(packed >> (12 * (11 - k))) & 0xFFF for k in range(12)]
    volts = [r * VREF / 4096 for r in raw]
    eng = [v * ch[2] + ch[3] for v, ch in zip(volts, CHANNELS)]
    return Status(t_pc if t_pc is not None else time.time(), flags, acc, rej, relays, loads,
                  fpga_ms, sweep, raw, uc, volts, eng)


class EGSE:
    """One serial port, query/answer."""

    def __init__(self, port: str, timeout: float = 1.0):
        # 1 s: the uC may be busy for a few hundred ms writing to the SD card.
        self.ser = serial.Serial(port, BAUD, timeout=timeout)
        self.ser.reset_input_buffer()
        self.last: Optional[Status] = None
        self.last_tx = b""     # last command bytes sent, as on the wire
        self.last_frame = b""  # last status frame received, as on the wire

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def set_outputs(self, relays: RelaySpec, loads: Optional[Sequence[int]] = None,
                    check: bool = True) -> tuple:
        """Send relays + loads. loads=None keeps the settings last read back."""
        mask = relay_mask(relays)
        if loads is None:
            loads = self.last.loads if self.last else (0,) * N_LOADS
        loads = check_loads(loads)
        if check:
            check_interlock(mask)
        self.last_tx = b"R" + mask.to_bytes(RELAY_BYTES, "big") + bytes(loads)
        self.ser.write(self.last_tx)
        self.ser.flush()
        return mask, loads

    def set_relays(self, relays: RelaySpec, check: bool = True) -> int:
        """Relays only; the load settings stay as they are."""
        return self.set_outputs(relays, None, check)[0]

    def all_off(self) -> None:
        self.set_outputs(0, (0,) * N_LOADS)

    def get_status(self) -> Status:
        self.ser.reset_input_buffer()  # drop anything unused
        self.last_tx = b"S"
        self.ser.write(self.last_tx)
        self.ser.flush()
        self.last_frame = frame = self.ser.read(FRAME_LEN)
        self.last = decode_frame(frame)  # last_frame is kept even if this raises
        return self.last

    def set_and_verify(self, relays: RelaySpec, loads: Optional[Sequence[int]] = None,
                       retries: int = 2) -> Status:
        """Set outputs and confirm with a status read. Raises if not applied."""
        before = self.get_status()
        mask = relay_mask(relays)
        loads = check_loads(loads if loads is not None else before.loads)
        check_interlock(mask)
        st = before
        for _ in range(retries + 1):
            self.set_outputs(mask, loads, check=False)
            for _ in range(3):  # a few tries in case the uC was busy (SD card)
                time.sleep(SETTLE_S)
                st = self.get_status()
                if st.relays == mask and st.loads == loads:
                    return st
                if (st.rejected - before.rejected) & 0xFF:
                    raise EGSEError(f"FPGA rejected 0x{mask:06X} (interlock)")
        raise EGSEError(f"read back relays 0x{st.relays:06X} loads {st.loads}, "
                        f"wanted 0x{mask:06X} {loads}")


def print_status(s: Status) -> None:
    print(f"relays   0x{s.relays:06X}  {' '.join(s.relays_on()) or '(all off)'}")
    print(f"loads    {' '.join(str(x) for x in s.loads)}")
    print(f"commands accepted {s.accepted}  rejected {s.rejected}"
          f"{'  LAST REJECTED' if s.flags & FLAG_CMD_REJECTED else ''}")
    print(f"ADC      {'ok' if s.adc_ok else 'ERROR / not valid'}  sweep {s.sweep_cnt}  "
          f"fpga t={s.fpga_ms} ms")
    print(f"SD card  {'file open' if s.uc_status & UC_SD_FILE_OPEN else 'not recording'}"
          f"{'  ERROR' if s.uc_status & UC_SD_ERROR else ''}")
    for (name, unit, _, _), r, v in zip(CHANNELS, s.raw, s.eng):
        print(f"  {name:8s} {r:5d}  {v:9.3f} {unit}")


def split_on_off(args: Sequence[str]) -> tuple:
    """ '-RL3' means turn RL3 off."""
    on, off = [], []
    for tok in " ".join(args).replace(",", " ").split():
        (off if tok.startswith("-") else on).append(tok.lstrip("-"))
    return relay_mask(" ".join(on)), relay_mask(" ".join(off))


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 1
    port, cmd, args = argv[1], argv[2], argv[3:]
    with EGSE(port) as e:
        if cmd == "status":
            print_status(e.get_status())
        elif cmd == "set":
            on, off = split_on_off(args)
            st = e.get_status()
            print_status(e.set_and_verify((st.relays | on) & ~off))
        elif cmd == "load" and len(args) == 2:
            st = e.get_status()
            loads = list(st.loads)
            loads[int(args[0]) - 1] = int(args[1])
            print_status(e.set_and_verify(st.relays, loads))
        elif cmd == "off" and args:
            on, off = split_on_off(args)
            st = e.get_status()
            print_status(e.set_and_verify(st.relays & ~(on | off)))
        elif cmd == "off":
            print_status(e.set_and_verify(0, (0,) * N_LOADS))
        elif cmd == "walk":
            for n in RELAYS:
                st = e.set_and_verify(1 << RELAY_BIT[n])
                print(f"RL{n:<2d} on   ({RELAY_INFO.get(n, '')})   relays=0x{st.relays:06X}")
                time.sleep(1)
            e.set_and_verify(0)
            print("all off")
        else:
            print(__doc__)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
