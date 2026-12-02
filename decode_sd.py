#!/usr/bin/env python3
"""
decode_sd.py - turn an EGSE_FPGA_F_<n>.bin file from the DataHub SD card into CSV.

    python3 decode_sd.py EGSE_FPGA_F_0.bin            -> EGSE_FPGA_F_0_adc.csv
                                                         EGSE_FPGA_F_0_events.csv

The file is a stream of 12-byte packets written by the FPGA's Packet_Saver
(11 bytes + 0x0A), see EGSE_Packets.vhd:

    'V' 'W' 'X'  time(3) 4 x 12-bit ADC   sweep_cnt   (AIN0-3, AIN4-7, AIN8-11)
    'R'          time(3) command(4) flags acc rej     (every relay command)
    'S'          time(3) relays(4)  flags acc rej     (1 Hz)
    'L'          time(3) loads(3)   relays(4)         (every command and 1 Hz)

time is FPGA milliseconds and wraps every 2^24 ms (4.66 h); it is unwrapped
here, so the CSV time is milliseconds since the FPGA came out of reset.
If a byte is lost the decoder resynchronises on the next valid packet.
"""

import csv
import struct
import sys

import egse

PKT = 12
IDS = {0x56: 0, 0x57: 1, 0x58: 2}     # 'V','W','X' -> group of 4 channels
WRAP = 1 << 24


def packets(data: bytes):
    i, skipped = 0, 0
    while i + PKT <= len(data):
        p = data[i:i + PKT]
        if p[11] == 0x0A and (p[0] in IDS or p[0] in (0x52, 0x53, 0x4C)):
            yield p
            i += PKT
        else:
            i += 1
            skipped += 1
    if skipped:
        print(f"skipped {skipped} bytes while resynchronising", file=sys.stderr)


def main(path):
    data = open(path, "rb").read()
    base = path.rsplit(".", 1)[0]
    names = [c[0] for c in egse.CHANNELS]
    fa = open(base + "_adc.csv", "w", newline="")
    fe = open(base + "_events.csv", "w", newline="")
    wa, we = csv.writer(fa), csv.writer(fe)
    wa.writerow(["fpga_ms", "sweep"] + [f"{n}_raw" for n in names]
                + [f"{c[0]}_{c[1]}" for c in egse.CHANNELS])
    we.writerow(["fpga_ms", "type", "relays", "relays_on", "flags", "accepted", "rejected", "loads"])

    last_t, offset = None, 0
    cur = {}            # sweep being assembled: (time, sweep) -> [12 raw]
    n_sweeps = n_ev = 0
    for p in packets(data):
        t = int.from_bytes(p[1:4], "big")
        if last_t is not None and t + offset < last_t - WRAP // 2:
            offset += WRAP
        t += offset
        last_t = t
        if p[0] in IDS:
            bits = int.from_bytes(p[4:10], "big")
            vals = [(bits >> (12 * (3 - k))) & 0xFFF for k in range(4)]
            key = (t, p[10])
            raw = cur.setdefault(key, [None] * 12)
            raw[4 * IDS[p[0]]: 4 * IDS[p[0]] + 4] = vals
            if None not in raw:
                eng = [r * egse.VREF / 4096 * c[2] + c[3] for r, c in zip(raw, egse.CHANNELS)]
                wa.writerow([t, p[10]] + raw + [f"{v:.4f}" for v in eng])
                del cur[key]
                n_sweeps += 1
            if len(cur) > 4:                   # incomplete sweeps (lost packet)
                cur.pop(next(iter(cur)))
        elif p[0] == 0x4C:                     # L: loads(3) relays(4)
            loads = list(p[4:7])
            mask = struct.unpack(">I", p[7:11])[0]
            we.writerow([t, "loads", f"0x{mask:08X}", " ".join(egse.relay_names(mask)),
                         "", "", "", " ".join(str(x) for x in loads)])
            n_ev += 1
        else:
            mask = struct.unpack(">I", p[4:8])[0]
            kind = "command" if p[0] == 0x52 else "status"
            if kind == "command":
                kind += " accepted" if not p[8] & egse.FLAG_CMD_REJECTED else " REJECTED"
            we.writerow([t, kind, f"0x{mask:08X}", " ".join(egse.relay_names(mask)),
                         p[8], p[9], p[10], ""])
            n_ev += 1
    print(f"{n_sweeps} ADC sweeps -> {base}_adc.csv, {n_ev} events -> {base}_events.csv")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1])
