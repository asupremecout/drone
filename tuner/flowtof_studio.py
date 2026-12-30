#!/usr/bin/env python3
"""SafetyV2 Flow + ToF Live Visual Studio — ST-Link SWD live monitor & CSV recorder."""
import csv
import http.server
import json
import os
import re
import socketserver
import struct
import subprocess
import threading
import time
import urllib.parse
from collections import deque
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TUNER_DIR = Path(__file__).resolve().parent
MAP_FILE = ROOT / "Flight" / "Listings" / "Flight_Keil.map"
LOGS_DIR = ROOT / "flowtof_logs"
LOGS_DIR.mkdir(exist_ok=True)
INDEX_FILE = LOGS_DIR / "sessions_index.json"
HTML_FILE = TUNER_DIR / "flowtof_studio.html"

DEFAULT_CLI_CANDIDATES = [
    os.environ.get("STM32_PROGRAMMER_CLI", ""),
    r"E:\software\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107\tools\bin\STM32_Programmer_CLI.exe",
    r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
]


def find_cli() -> str:
    for c in DEFAULT_CLI_CANDIDATES:
        if c and Path(c).is_file():
            return c
    for base in [Path(r"E:\software"), Path(r"C:\ST"), Path(r"C:\Program Files\STMicroelectronics")]:
        if base.exists():
            hits = list(base.rglob("STM32_Programmer_CLI.exe"))
            if hits:
                return str(hits[0])
    raise FileNotFoundError("STM32_Programmer_CLI.exe not found.")


def parse_flight_map(map_path: Path) -> dict:
    syms = {}
    text = map_path.read_text(encoding="utf-8", errors="ignore")
    pat = re.compile(r"^\s*(\w+)\s+(0x2000[0-9a-fA-F]+)\s+Data\s+(\d+)\s+")
    for line in text.splitlines():
        m = pat.match(line)
        if m:
            syms[m.group(1)] = (int(m.group(2), 16), int(m.group(3)))
    return syms


CLI_PATH = find_cli()
SYMS = parse_flight_map(MAP_FILE)
WANTED = ["Pitch", "Roll", "Yaw", "flowTof", "gx", "gy", "gz"]
MISSING = [k for k in WANTED if k not in SYMS]
if MISSING:
    raise RuntimeError(f"Missing symbols in {MAP_FILE}: {MISSING}")

READ_BASE = min(SYMS[k][0] for k in WANTED)
READ_END = max(SYMS[k][0] + SYMS[k][1] for k in WANTED)
READ_LEN = ((READ_END - READ_BASE + 3) // 4) * 4

STATE_LOCK = threading.Lock()
PAUSED = False
LATEST = {"ok": False, "error": "Connecting to ST-Link..."}
HISTORY = deque(maxlen=240)
REC_ACTIVE = False
REC_LABEL = ""
REC_NOTE = ""
REC_START_T = 0.0
REC_ROWS = []
POLL_HZ = 0.0


def load_index() -> list:
    if INDEX_FILE.is_file():
        try:
            return json.loads(INDEX_FILE.read_text(encoding="utf-8"))
        except Exception:
            return []
    return []


def save_index(items: list):
    INDEX_FILE.write_text(json.dumps(items, ensure_ascii=False, indent=2), encoding="utf-8")


def read_flight_sample() -> dict:
    cf = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
    proc = subprocess.run(
        [CLI_PATH, "-c", "port=SWD", "mode=HOTPLUG", "-r32", f"0x{READ_BASE:08X}", str(READ_LEN)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=3.0,
        creationflags=cf,
    )
    if proc.returncode != 0:
        err_lines = [l.strip() for l in (proc.stdout + "\n" + proc.stderr).splitlines() if "Error" in l or "No ST-LINK" in l]
        return {"ok": False, "error": err_lines[-1] if err_lines else f"SWD exit {proc.returncode}"}

    words = []
    for line in proc.stdout.splitlines():
        if re.match(r"^0x2000[0-9a-fA-F]+\s*:", line):
            for p in line.split(":", 1)[1].strip().split():
                if re.fullmatch(r"[0-9a-fA-F]{8}", p):
                    words.append(int(p, 16))
    raw = struct.pack("<" + "I" * len(words), *words)
    if len(raw) < READ_LEN:
        return {"ok": False, "error": f"Short SWD read ({len(raw)}/{READ_LEN}B)"}

    def f32(name):
        return struct.unpack_from("<f", raw, SYMS[name][0] - READ_BASE)[0]

    ft_off = SYMS["flowTof"][0] - READ_BASE
    vals = struct.unpack_from("<IIIIIIBBB8sxHBBHHhhBBBB32sII", raw, ft_off)
    (
        magic, baud, rx, err, ff, tf, ftype, ttype, icnt, iaddrs,
        mid, bok, tst, dmm, strg, fx, fy, fq, fst, rlen, locked,
        uraw, lfm, ltm,
    ) = vals

    return {
        "ok": True,
        "ts": time.time(),
        "magic": f"0x{magic:08X}",
        "baud": baud,
        "locked": locked,
        "rx_bytes": rx,
        "uart_err": err,
        "flow_type": ftype,
        "tof_type": ttype,
        "i2c_addrs": [f"0x{b:02X}" for b in iaddrs[: min(icnt, 8)]],
        "tof_model": f"0x{mid:04X}",
        "tof_boot_ok": bok,
        "tof_frames": tf,
        "tof_status": tst,
        "dist_mm": dmm,
        "flow_frames": ff,
        "fx": fx,
        "fy": fy,
        "quality": fq,
        "flow_status": fst,
        "pitch": round(f32("Pitch"), 2),
        "roll": round(f32("Roll"), 2),
        "yaw": round(f32("Yaw"), 2),
        "gx": round(f32("gx"), 2),
        "gy": round(f32("gy"), 2),
        "gz": round(f32("gz"), 2),
    }


def poll_loop():
    global LATEST, POLL_HZ
    ts_win = deque(maxlen=25)
    while True:
        with STATE_LOCK:
            paused = PAUSED
        if paused:
            time.sleep(0.1)
            continue
        try:
            sample = read_flight_sample()
        except Exception as e:
            sample = {"ok": False, "error": str(e)}
        now = time.time()
        with STATE_LOCK:
            if sample.get("ok"):
                ts_win.append(now)
                if len(ts_win) >= 2:
                    dt = ts_win[-1] - ts_win[0]
                    POLL_HZ = round((len(ts_win) - 1) / dt, 1) if dt > 0 else 0.0
                sample["poll_hz"] = POLL_HZ
                LATEST = sample
                HISTORY.append(sample)
                if REC_ACTIVE:
                    row = dict(sample)
                    row["t_s"] = round(now - REC_START_T, 3)
                    REC_ROWS.append(row)
            else:
                LATEST = sample
                time.sleep(0.35)


def finalize_recording() -> dict:
    global REC_ACTIVE, REC_ROWS
    with STATE_LOCK:
        REC_ACTIVE = False
        rows = list(REC_ROWS)
        label = REC_LABEL or "test"
        note = REC_NOTE or ""
        REC_ROWS = []
    if not rows:
        return {"ok": False, "error": "No samples recorded"}

    safe_label = re.sub(r"[^\w\u4e00-\u9fff-]+", "_", label).strip("_") or "test"
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    fname = f"flowtof_{stamp}_{safe_label}.csv"
    fpath = LOGS_DIR / fname
    fields = [
        "t_s", "flow_frames", "tof_frames", "fx", "fy", "quality",
        "dist_mm", "tof_status", "pitch", "roll", "yaw", "gx", "gy", "gz",
    ]
    with fpath.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})

    n = len(rows)
    valid_rows = [r for r in rows if r["quality"] > 0]
    vn = max(1, len(valid_rows))
    summary = {
        "filename": fname,
        "created_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "label": label,
        "note": note,
        "samples": n,
        "valid_samples": len(valid_rows),
        "duration_s": round(rows[-1]["t_s"] - rows[0]["t_s"], 2) if n >= 2 else 0.0,
        "sum_fx": sum(r["fx"] for r in rows),
        "sum_fy": sum(r["fy"] for r in rows),
        "mean_fx": round(sum(r["fx"] for r in valid_rows) / vn, 1) if valid_rows else 0.0,
        "mean_fy": round(sum(r["fy"] for r in valid_rows) / vn, 1) if valid_rows else 0.0,
        "max_abs_fx": max(abs(r["fx"]) for r in rows),
        "max_abs_fy": max(abs(r["fy"]) for r in rows),
        "dist_min_mm": min(r["dist_mm"] for r in rows),
        "dist_max_mm": max(r["dist_mm"] for r in rows),
        "dist_mean_mm": round(sum(r["dist_mm"] for r in rows) / n, 1),
        "mean_pitch": round(sum(r["pitch"] for r in rows) / n, 2),
        "mean_roll": round(sum(r["roll"] for r in rows) / n, 2),
        "mean_gx": round(sum(r["gx"] for r in rows) / n, 2),
        "mean_gy": round(sum(r["gy"] for r in rows) / n, 2),
    }
    items = load_index()
    items.insert(0, summary)
    save_index(items)
    return {"ok": True, "summary": summary}


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, status=200):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _read_body(self) -> dict:
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0:
            return {}
        raw = self.rfile.read(length).decode("utf-8", errors="replace")
        try:
            return json.loads(raw)
        except Exception:
            return {}

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            html = HTML_FILE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
            return

        if parsed.path == "/api/state":
            with STATE_LOCK:
                rec_info = {
                    "active": REC_ACTIVE,
                    "label": REC_LABEL,
                    "note": REC_NOTE,
                    "count": len(REC_ROWS),
                    "elapsed_s": round(time.time() - REC_START_T, 1) if REC_ACTIVE else 0.0,
                    "sum_fx": sum(r["fx"] for r in REC_ROWS) if REC_ACTIVE else 0,
                    "sum_fy": sum(r["fy"] for r in REC_ROWS) if REC_ACTIVE else 0,
                }
                payload = {
                    "paused": PAUSED,
                    "latest": LATEST,
                    "history": list(HISTORY),
                    "recording": rec_info,
                }
            self._json(payload)
            return

        if parsed.path == "/api/sessions":
            self._json({"ok": True, "logs_dir": str(LOGS_DIR), "sessions": load_index()})
            return

        if parsed.path.startswith("/api/session/"):
            fname = urllib.parse.unquote(parsed.path.split("/api/session/", 1)[1])
            if "/" in fname or "\\" in fname or ".." in fname:
                self._json({"ok": False, "error": "Invalid filename"}, 400)
                return
            fpath = LOGS_DIR / fname
            if not fpath.is_file():
                self._json({"ok": False, "error": "Not found"}, 404)
                return
            rows = []
            with fpath.open("r", encoding="utf-8") as f:
                for r in csv.DictReader(f):
                    rows.append({
                        "t_s": float(r["t_s"]),
                        "fx": int(r["fx"]),
                        "fy": int(r["fy"]),
                        "quality": int(r["quality"]),
                        "dist_mm": int(r["dist_mm"]),
                        "tof_status": int(r["tof_status"]),
                        "pitch": float(r["pitch"]),
                        "roll": float(r["roll"]),
                        "gx": float(r["gx"]),
                        "gy": float(r["gy"]),
                    })
            self._json({"ok": True, "filename": fname, "rows": rows})
            return

        self._json({"ok": False, "error": "Not found"}, 404)

    def do_POST(self):
        global PAUSED, REC_ACTIVE, REC_LABEL, REC_NOTE, REC_START_T, REC_ROWS
        parsed = urllib.parse.urlparse(self.path)
        body = self._read_body()

        if parsed.path == "/api/pause":
            with STATE_LOCK:
                PAUSED = bool(body.get("paused", not PAUSED))
                st = PAUSED
            self._json({"ok": True, "paused": st})
            return

        if parsed.path == "/api/record/start":
            with STATE_LOCK:
                REC_LABEL = str(body.get("label", "测试")).strip() or "测试"
                REC_NOTE = str(body.get("note", "")).strip()
                REC_ROWS = []
                REC_START_T = time.time()
                REC_ACTIVE = True
            self._json({"ok": True})
            return

        if parsed.path == "/api/record/stop":
            res = finalize_recording()
            self._json(res)
            return

        if parsed.path == "/api/session/delete":
            fname = str(body.get("filename", ""))
            if "/" in fname or "\\" in fname or ".." in fname:
                self._json({"ok": False, "error": "Invalid filename"}, 400)
                return
            fpath = LOGS_DIR / fname
            if fpath.is_file():
                fpath.unlink()
            items = [x for x in load_index() if x.get("filename") != fname]
            save_index(items)
            self._json({"ok": True})
            return

        self._json({"ok": False, "error": "Not found"}, 404)


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    port = int(os.environ.get("FLOWTOF_PORT", "8766"))
    t = threading.Thread(target=poll_loop, daemon=True)
    t.start()
    srv = ThreadedHTTPServer(("127.0.0.1", port), Handler)
    print(f"FlowTof Visual Studio running at http://127.0.0.1:{port} (logs -> {LOGS_DIR})", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
