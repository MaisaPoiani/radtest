#!/usr/bin/env python3
"""
egse_server.py - the long-running program on the Raspberry Pi.

    python3 egse_server.py --port /dev/serial0 [--sequence seq.txt]
                           [--dut-port /dev/ttyUSB0 --dut-baud 115200]
                           [--http 8080] [--period 0.5] [--logdir logs]

What it does (REQUIREMENTS.md):
  * polls the DataHub every --period seconds and appends one CSV row per
    status frame to logs/egse_YYYYMMDD.csv                     (SYS-03)
  * runs a sequence file autonomously                           (SYS-05)
  * logs everything the DUT sends on its UART, and lets the
    sequence send text to it                                    (SYS-04)
  * serves a live page and a small JSON API on --http           (SYS-06/07)

Only one thread talks to the DataHub serial port (the poller); everybody else
puts output requests (relays + loads) in a queue. Writes over HTTP need the token given with
--token or in the EGSE_TOKEN environment variable.

Sequence file, one action per line, '#' starts a comment:
    set RL1 RL2         set exactly these relays (others off)
    on RL4              switch RL4 on, keep the others
    off RL2             switch RL2 off, keep the others
    alloff              all relays off and all loads to 0
    load 2 128          set adjustable load 2 to 128 (0..255), keep the rest
    wait 10             seconds (float); also 10s, 5m, 2h
    dut hello world     send 'hello world\\r\\n' to the DUT UART
    log some text       write a line to the event log
    repeat              go back to the top (an endless test)
"""

import argparse
import csv
import datetime as dt
import html
import json
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

import egse

# --------------------------------------------------------------------------
# shared state
# --------------------------------------------------------------------------
lock = threading.Lock()
latest = {"status": None, "error": "starting", "link_ok": False,
          "sequence": "none", "seq_line": None, "frames": 0, "frame_errors": 0}
requests: "queue.Queue[tuple]" = queue.Queue()   # ('set', mask, source)
stop = threading.Event()
events_file = None


def log_event(msg: str) -> None:
    line = f"{dt.datetime.now().isoformat(timespec='milliseconds')} {msg}"
    print(line, flush=True)
    if events_file:
        events_file.write(line + "\n")
        events_file.flush()


def wanted_outputs() -> tuple:
    """(relay mask, loads) the operator last asked for, or the last read back."""
    with lock:
        if latest.get("wanted") is not None:
            return latest["wanted"]
        st = latest["status"]
        return (st.relays, st.loads) if st else (0, (0,) * egse.N_LOADS)


# --------------------------------------------------------------------------
# DataHub poller: the only owner of the serial port
# --------------------------------------------------------------------------
class CsvLog:
    def __init__(self, logdir: str):
        self.logdir = logdir
        self.day = None
        self.f = None
        self.w = None
        self.rows = 0
        os.makedirs(logdir, exist_ok=True)

    def _open(self, day: str):
        if self.f:
            self.f.close()
        path = os.path.join(self.logdir, f"egse_{day}.csv")
        new = not os.path.exists(path)
        self.f = open(path, "a", newline="")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(["pc_time", "unix_time", "fpga_ms", "sweep", "flags",
                             "accepted", "rejected", "relays", "uc_status"]
                            + [f"load{i + 1}" for i in range(egse.N_LOADS)]
                            + [f"{c[0]}_raw" for c in egse.CHANNELS]
                            + [f"{c[0]}_{c[1]}" for c in egse.CHANNELS])
        self.day = day

    def write(self, s: egse.Status):
        now = dt.datetime.fromtimestamp(s.t_pc)
        day = now.strftime("%Y%m%d")
        if day != self.day:
            self._open(day)
        self.w.writerow([now.isoformat(timespec="milliseconds"), f"{s.t_pc:.3f}", s.fpga_ms,
                         s.sweep_cnt, s.flags, s.accepted, s.rejected, f"0x{s.relays:06X}",
                         s.uc_status] + list(s.loads) + s.raw + [f"{v:.4f}" for v in s.eng])
        self.f.flush()
        self.rows += 1
        if self.rows % 20 == 0:
            os.fsync(self.f.fileno())          # survive a power cut


def poller(port: str, period: float, logdir: str):
    csvlog = CsvLog(logdir)
    link = None
    pending = None           # (mask, loads, source, tries, rejected_before)
    while not stop.is_set():
        t0 = time.time()
        try:
            if link is None:
                link = egse.EGSE(port)
                log_event(f"DataHub link open on {port}")

            # 1) a relay request, if any (latest one wins)
            try:
                while True:
                    _, mask, loads, source = requests.get_nowait()
                    with lock:
                        st = latest["status"]
                    pending = (mask, loads, source, 0, st.rejected if st else None)
            except queue.Empty:
                pass
            if pending and pending[3] == 0:
                mask, loads, source, _, rej0 = pending
                link.set_outputs(mask, loads, check=False)
                log_event(f"SET 0x{mask:06X} {' '.join(egse.relay_names(mask)) or '(relays off)'}"
                          f"  loads {' '.join(str(x) for x in loads)}  [{source}]")
                pending = (mask, loads, source, 1, rej0)
                time.sleep(egse.SETTLE_S)    # let the uC forward the command to the FPGA

            # 2) status
            st = link.get_status()
            csvlog.write(st)
            with lock:
                latest.update(status=st, error=None, link_ok=True, frames=latest["frames"] + 1)

            # 3) did the request land?
            if pending:
                mask, loads, source, tries, rej0 = pending
                if st.relays == mask and st.loads == loads:
                    pending = None
                elif rej0 is not None and (st.rejected - rej0) & 0xFF:
                    log_event(f"REJECTED by FPGA interlock: 0x{mask:06X}  [{source}]")
                    pending = None
                elif tries >= 3:
                    log_event(f"NOT APPLIED after {tries} tries: 0x{mask:06X} "
                              f"(read 0x{st.relays:06X} loads {st.loads})  [{source}]")
                    pending = None
                else:
                    link.set_outputs(mask, loads, check=False)
                    pending = (mask, loads, source, tries + 1, rej0)

            if not st.adc_ok:
                with lock:
                    latest["error"] = "ADC error / no valid data"

        except (egse.EGSEError, serial.SerialException, OSError) as exc:
            with lock:
                latest.update(error=str(exc), link_ok=False,
                              frame_errors=latest["frame_errors"] + 1)
            log_event(f"link error: {exc}")
            if isinstance(exc, (serial.SerialException, OSError)) and link:
                try:
                    link.close()
                except Exception:
                    pass
                link = None
                time.sleep(2)
        stop.wait(max(0.0, period - (time.time() - t0)))
    if link:
        link.close()


def request_outputs(mask: int, loads, source: str):
    egse.check_interlock(mask)            # raises EGSEError before anything is sent
    loads = egse.check_loads(loads)
    with lock:
        latest["wanted"] = (mask, loads)
    requests.put(("set", mask, loads, source))


# --------------------------------------------------------------------------
# DUT UART
# --------------------------------------------------------------------------
dut = {"ser": None}


def dut_reader(port: str, baud: int, logdir: str):
    path = os.path.join(logdir, "dut_uart.log")
    while not stop.is_set():
        try:
            ser = serial.Serial(port, baud, timeout=0.5)
            dut["ser"] = ser
            log_event(f"DUT UART open on {port} @ {baud}")
            with open(path, "a") as f:
                buf = b""
                while not stop.is_set():
                    buf += ser.read(256)
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        ts = dt.datetime.now().isoformat(timespec="milliseconds")
                        text = line.rstrip(b"\r").decode(errors="replace")
                        f.write(f"{ts} RX {text}\n")
                        f.flush()
        except (serial.SerialException, OSError) as exc:
            dut["ser"] = None
            log_event(f"DUT UART error: {exc}")
            stop.wait(5)


def dut_send(text: str):
    ser = dut["ser"]
    if not ser:
        log_event(f"DUT UART not open, not sent: {text}")
        return
    ser.write(text.encode() + b"\r\n")
    log_event(f"DUT TX {text}")


# --------------------------------------------------------------------------
# sequence runner
# --------------------------------------------------------------------------
def parse_duration(s: str) -> float:
    s = s.strip().lower()
    mult = {"s": 1, "m": 60, "h": 3600}.get(s[-1:], None)
    return float(s[:-1]) * mult if mult else float(s)


def _parse_load(arg: str):
    """'2 128' -> (index 1, value 128); raises ValueError."""
    parts = arg.split()
    if len(parts) != 2:
        raise ValueError("load needs: <load number> <value 0..255>")
    i, v = int(parts[0]), int(parts[1])
    if not 1 <= i <= egse.N_LOADS or not 0 <= v <= 255:
        raise ValueError(f"load {i} {v}: load is 1..{egse.N_LOADS}, value 0..255")
    return i - 1, v


def load_sequence(path: str):
    steps = []
    with open(path) as f:
        for n, raw in enumerate(f, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            word, _, arg = line.partition(" ")
            word = word.lower()
            if word in ("set", "on", "off"):
                egse.relay_mask(arg)                      # validate names now
            elif word == "load":
                _parse_load(arg)
            elif word == "wait":
                parse_duration(arg)
            elif word not in ("alloff", "dut", "log", "repeat"):
                raise ValueError(f"{path}:{n}: unknown action '{word}'")
            steps.append((n, word, arg.strip()))
    return steps


def sequencer(path: str):
    steps = load_sequence(path)
    with lock:
        latest["sequence"] = os.path.basename(path)
    log_event(f"sequence {path}: {len(steps)} steps")
    i = 0
    while not stop.is_set() and i < len(steps):
        n, word, arg = steps[i]
        with lock:
            latest["seq_line"] = f"{n}: {word} {arg}"
        try:
            mask, loads = wanted_outputs()
            src = f"seq line {n}"
            if word == "set":
                request_outputs(egse.relay_mask(arg), loads, src)
            elif word == "on":
                request_outputs(mask | egse.relay_mask(arg), loads, src)
            elif word == "off":
                request_outputs(mask & ~egse.relay_mask(arg), loads, src)
            elif word == "alloff":
                request_outputs(0, (0,) * egse.N_LOADS, src)
            elif word == "load":
                i, v = _parse_load(arg)
                loads = list(loads)
                loads[i] = v
                request_outputs(mask, loads, src)
            elif word == "wait":
                stop.wait(parse_duration(arg))
            elif word == "dut":
                dut_send(arg)
            elif word == "log":
                log_event(f"SEQ {arg}")
            elif word == "repeat":
                log_event("sequence repeat")
                i = -1
        except egse.EGSEError as exc:
            log_event(f"sequence line {n} refused: {exc}")
        i += 1
    with lock:
        latest["sequence"] += " (finished)" if not stop.is_set() else " (stopped)"


# --------------------------------------------------------------------------
# HTTP
# --------------------------------------------------------------------------
PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>EGSE DataHub</title>
<style>
body{font-family:system-ui,sans-serif;margin:16px;background:#fafafa;color:#222}
table{border-collapse:collapse}td,th{padding:3px 10px;border-bottom:1px solid #ddd;text-align:right}
th:first-child,td:first-child{text-align:left}.bad{color:#b00;font-weight:600}.ok{color:#070}
.rl{display:inline-block;width:52px;margin:2px;padding:4px 0;text-align:center;border:1px solid #999;border-radius:4px;cursor:pointer}
.rl.on{background:#2a7;color:#fff}
</style></head><body>
<h2>EGSE DataHub</h2>
<div id="hdr">loading...</div>
<h3>Measurements</h3><table id="ch"></table>
<h3>Relays</h3><div id="rl"></div>
<h3>Adjustable loads</h3><div id="ld"></div>
<p>Token for changes: <input id="tok" type="password" size="12"> (click a relay to toggle; type a load value 0-255 and press Enter)</p>
<script>
let st=null;
async function poll(){
 try{const r=await fetch('api/status');const j=await r.json();st=j;draw(j);}catch(e){document.getElementById('hdr').innerHTML='<span class=bad>server unreachable</span>';}
}
function draw(j){
 const s=j.status;let h='Link: '+(j.link_ok?'<span class=ok>ok</span>':'<span class=bad>DOWN</span>');
 if(j.error)h+=' &nbsp;<span class=bad>'+j.error+'</span>';
 h+=' &nbsp;Sequence: '+j.sequence+(j.seq_line?' @ '+j.seq_line:'');
 if(s){h+='<br>Updated '+new Date(s.t_pc*1000).toLocaleTimeString()+' &nbsp;sweep '+s.sweep_cnt+
   ' &nbsp;commands ok/rejected '+s.accepted+'/'+s.rejected+' &nbsp;SD '+(s.sd_file_open?'recording':'<span class=bad>not recording</span>');}
 document.getElementById('hdr').innerHTML=h;
 if(!s)return;
 document.getElementById('ch').innerHTML='<tr><th>channel</th><th>value</th><th>raw</th></tr>'+
  s.channels.map(c=>'<tr><td>'+c.name+'</td><td>'+c.value.toFixed(3)+' '+c.unit+'</td><td>'+c.raw+'</td></tr>').join('');
 let rl='';for(let n=1;n<=j.n_relays;n++){const on=s.relays_on.includes('RL'+n);
  rl+='<span class="rl'+(on?' on':'')+'" title="'+(j.relay_info[n]||'')+'" onclick="tog('+n+')">RL'+n+'</span>';}
 document.getElementById('rl').innerHTML=rl;
 document.getElementById('ld').innerHTML=s.loads.map((v,i)=>'Load '+(i+1)+': <b>'+v+'</b> <input size=4 onkeydown="if(event.keyCode==13)setLoad('+i+',this.value)"> &nbsp;').join('');
}
async function post(body){
 const r=await fetch('api/outputs',{method:'POST',headers:{'Content-Type':'application/json','X-Token':document.getElementById('tok').value},body:JSON.stringify(body)});
 if(!r.ok)alert(await r.text());poll();
}
function setLoad(i,v){if(!st||!st.status)return;const l=st.status.loads.slice();l[i]=+v;post({loads:l});}
function tog(n){
 if(!st||!st.status)return;let on=st.status.relays_on.map(x=>+x.slice(2));
 on=on.includes(n)?on.filter(x=>x!=n):on.concat([n]);
 post({relays:on.map(x=>'RL'+x)});
}
poll();setInterval(poll,1000);
</script></body></html>"""


def make_handler(token: str):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype="application/json"):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self._send(200, PAGE, "text/html; charset=utf-8")
            if self.path == "/api/status":
                with lock:
                    st = latest["status"]
                    out = {k: latest[k] for k in ("error", "link_ok", "sequence", "seq_line",
                                                  "frames", "frame_errors")}
                    out["status"] = st.as_dict() if st else None
                out["relay_info"] = egse.RELAY_INFO
                out["n_relays"] = egse.N_RELAYS
                return self._send(200, json.dumps(out))
            self._send(404, '{"error":"not found"}')

        def do_POST(self):
            if not token or self.headers.get("X-Token") != token:
                return self._send(403, "bad or missing token", "text/plain")
            try:
                n = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(n) or b"{}")
                if self.path in ("/api/outputs", "/api/relays"):
                    # {"relays": ["RL1",...] | "mask": "0x..", "loads": [a,b,c]}; missing = unchanged
                    mask, loads = wanted_outputs()
                    if "mask" in body or "relays" in body:
                        mask = egse.relay_mask(body.get("mask", body.get("relays")))
                    if "loads" in body:
                        loads = body["loads"]
                    request_outputs(mask, loads, f"http {self.client_address[0]}")
                    return self._send(200, json.dumps({"requested": f"0x{mask:06X}", "loads": list(loads)}))
                if self.path == "/api/dut":
                    dut_send(str(body["text"]))
                    return self._send(200, '{"sent":true}')
            except (egse.EGSEError, ValueError, KeyError) as exc:
                return self._send(400, html.escape(str(exc)), "text/plain")
            self._send(404, '{"error":"not found"}')
    return Handler


# --------------------------------------------------------------------------
def main():
    global events_file
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/serial0", help="DataHub UART (uC UART8)")
    ap.add_argument("--period", type=float, default=0.5, help="status poll period, s")
    ap.add_argument("--logdir", default="logs")
    ap.add_argument("--sequence", help="sequence file to run")
    ap.add_argument("--dut-port", help="UART of the device under test")
    ap.add_argument("--dut-baud", type=int, default=115200)
    ap.add_argument("--http", type=int, default=8080, help="0 to disable")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--token", default=os.environ.get("EGSE_TOKEN", ""),
                    help="needed for any change over HTTP; empty = read-only web")
    a = ap.parse_args()

    os.makedirs(a.logdir, exist_ok=True)
    events_file = open(os.path.join(a.logdir, "events.log"), "a")
    log_event("egse_server start")

    if a.sequence:
        load_sequence(a.sequence)          # fail now, not in the middle of the night

    threads = [threading.Thread(target=poller, args=(a.port, a.period, a.logdir), daemon=True)]
    if a.dut_port:
        threads.append(threading.Thread(target=dut_reader, args=(a.dut_port, a.dut_baud, a.logdir), daemon=True))
    if a.sequence:
        threads.append(threading.Thread(target=sequencer, args=(a.sequence,), daemon=True))
    for t in threads:
        t.start()

    try:
        if a.http:
            srv = ThreadingHTTPServer((a.host, a.http), make_handler(a.token))
            log_event(f"web page on http://{a.host}:{a.http}/  ({'read/write' if a.token else 'read only'})")
            srv.serve_forever()
        else:
            while True:
                time.sleep(3600)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        log_event("egse_server stop")


if __name__ == "__main__":
    main()
