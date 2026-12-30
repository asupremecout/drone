#!/usr/bin/env python3
"""SafetyV2 Flight Recorder & Replay Studio — Live SWD Monitor, Manual/Auto CSV Recorder & Playback."""
import csv
import http.server
import json
import os
import re
import socket
import socketserver
import threading
import time
import urllib.parse
import webbrowser
from collections import deque
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TUNER_DIR = Path(__file__).resolve().parent
LOGS_DIR = ROOT / "flight_logs"
LOGS_DIR.mkdir(exist_ok=True)
NOTES_FILE = LOGS_DIR / "flight_notes.json"
HTML_FILE = TUNER_DIR / "flight_studio.html"

import sys
if str(TUNER_DIR) not in sys.path:
    sys.path.insert(0, str(TUNER_DIR))
import tuner_server as ts

FIELDS = [
    "t", "ticks", "paired", "lock", "state", "armed",
    "pitch", "roll", "yaw", "m1", "m2", "m3", "m4",
    "lx", "rx", "ry", "syaw", "hold_cur", "batt_mv",
    "tx", "valid", "err", "bad", "retries", "dr", "rr", "seq",
    "dist_mm", "vx_cmps", "vy_cmps", "pcorr_deg", "rcorr_deg", "alt_pwm", "ft_flags",
]

STATE_LOCK = threading.Lock()
POLL_ENABLED = True
LATEST = {"ok": False, "error": "等待连接遥控器 ST-Link..."}
HISTORY = deque(maxlen=260)
POLL_HZ = 0.0

# Recording state machine: "idle" | "waiting_arm" | "recording"
REC_MODE = "idle"
REC_AUTO = False
REC_START_T = 0.0
REC_ROWS = []
REC_NOTE = ""
REC_PARAMS = {}
REC_DISARM_SINCE = None
LAST_SAVED_FILE = ""


def load_notes() -> dict:
    if NOTES_FILE.is_file():
        try:
            data = json.loads(NOTES_FILE.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                return data
        except Exception:
            pass
    return {}


def save_notes(notes: dict):
    NOTES_FILE.write_text(json.dumps(notes, ensure_ascii=False, indent=2), encoding="utf-8")


def next_flight_filename() -> str:
    max_n = 0
    for p in LOGS_DIR.glob("flight_log_*.csv"):
        m = re.match(r"^flight_log_(\d+)\.csv$", p.name)
        if m:
            max_n = max(max_n, int(m.group(1)))
    return f"flight_log_{max_n + 1}.csv"


def snapshot_to_row(snap: dict, t_rel: float) -> dict:
    tel = snap.get("telem") or {}
    nav = tel.get("nav") or {}
    fl = tel.get("flags") or {}
    pwm = tel.get("pwm") or [0, 0, 0, 0]
    st = snap.get("sticks") or {}
    lk = snap.get("link") or {}
    hd = snap.get("hold") or {}
    armed = 1 if fl.get("armed") else 0
    return {
        "t": round(t_rel, 3),
        "ticks": snap.get("ticks", 0),
        "paired": snap.get("paired", 0),
        "lock": snap.get("lock", 1),
        "state": tel.get("state", 0),
        "armed": armed,
        "pitch": tel.get("pitch", 0.0),
        "roll": tel.get("roll", 0.0),
        "yaw": tel.get("yaw", 0.0),
        "m1": pwm[0], "m2": pwm[1], "m3": pwm[2], "m4": pwm[3],
        "lx": st.get("lx", 0), "rx": st.get("rx", 50), "ry": st.get("ry", 50),
        "syaw": st.get("yaw", 0), "hold_cur": hd.get("current", 0),
        "batt_mv": tel.get("batt_mv", 0),
        "tx": lk.get("txFrames", 0), "valid": lk.get("validFrames", 0),
        "err": lk.get("errors", 0), "bad": lk.get("badCRC", 0),
        "retries": tel.get("retries", 0),
        "dr": tel.get("disarm_reason", 0), "rr": tel.get("rem_reason", 0),
        "seq": tel.get("seq", 0),
        "dist_mm": nav.get("dist_mm", 0),
        "vx_cmps": nav.get("vx_cmps", 0),
        "vy_cmps": nav.get("vy_cmps", 0),
        "pcorr_deg": nav.get("pcorr_deg", 0.0),
        "rcorr_deg": nav.get("rcorr_deg", 0.0),
        "alt_pwm": nav.get("alt_pwm", 0),
        "ft_flags": nav.get("ft_flags", 0),
    }


def _to_float(v, default=0.0):
    try:
        return float(v)
    except Exception:
        return default


def _to_int(v, default=0):
    try:
        return int(float(v))
    except Exception:
        return default


def parse_csv_rows(path: Path) -> list:
    rows = []
    with path.open("r", encoding="utf-8", errors="ignore", newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            if not r or r.get("t") is None:
                continue
            rows.append({
                "t": _to_float(r.get("t")),
                "ticks": _to_int(r.get("ticks")),
                "paired": _to_int(r.get("paired")),
                "lock": _to_int(r.get("lock", 1)),
                "state": _to_int(r.get("state")),
                "armed": _to_int(r.get("armed")),
                "pitch": _to_float(r.get("pitch")),
                "roll": _to_float(r.get("roll")),
                "yaw": _to_float(r.get("yaw")),
                "m1": _to_int(r.get("m1")),
                "m2": _to_int(r.get("m2")),
                "m3": _to_int(r.get("m3")),
                "m4": _to_int(r.get("m4")),
                "lx": _to_int(r.get("lx")),
                "rx": _to_int(r.get("rx", 50)),
                "ry": _to_int(r.get("ry", 50)),
                "syaw": _to_int(r.get("syaw")),
                "hold_cur": _to_int(r.get("hold_cur")),
                "batt_mv": _to_int(r.get("batt_mv")),
                "dr": _to_int(r.get("dr")),
                "rr": _to_int(r.get("rr")),
                "dist_mm": _to_int(r.get("dist_mm")),
                "vx_cmps": _to_int(r.get("vx_cmps")),
                "vy_cmps": _to_int(r.get("vy_cmps")),
                "pcorr_deg": _to_float(r.get("pcorr_deg")),
                "rcorr_deg": _to_float(r.get("rcorr_deg")),
                "alt_pwm": _to_int(r.get("alt_pwm")),
                "ft_flags": _to_int(r.get("ft_flags")),
            })
    return rows


def summarize_rows(rows: list) -> dict:
    if not rows:
        return {
            "count": 0, "duration": 0.0, "max_dist_mm": 0, "max_lx": 0,
            "start_batt_mv": 0, "min_batt_mv": 0, "flow_active": False,
            "alt_locked": False, "air_start_idx": 0, "air_end_idx": 0,
            "has_nav": False, "disarm_reason": 0,
        }
    dur = max(0.0, rows[-1]["t"] - rows[0]["t"])
    max_dist = max(r["dist_mm"] for r in rows)
    max_lx = max(r["lx"] for r in rows)
    batts = [r["batt_mv"] for r in rows if r["batt_mv"] > 1000]
    start_batt = batts[0] if batts else 0
    min_batt = min(batts) if batts else 0
    flow_act = any(abs(r["pcorr_deg"]) > 0.01 or abs(r["rcorr_deg"]) > 0.01 for r in rows)
    alt_lock = any((r["ft_flags"] & 4) != 0 or r["alt_pwm"] != 0 for r in rows)
    has_nav = any(r["dist_mm"] > 0 or r["ft_flags"] > 0 for r in rows)
    drs = [r["dr"] for r in rows if r["dr"] > 0]
    air_indices = [i for i, r in enumerate(rows) if r["lx"] >= 40 or r["dist_mm"] >= 25 or max(r["m1"], r["m2"], r["m3"], r["m4"]) >= 40]
    if air_indices:
        air_start = max(0, air_indices[0] - 5)
        air_end = min(len(rows) - 1, air_indices[-1] + 5)
    else:
        air_start, air_end = 0, len(rows) - 1
    return {
        "count": len(rows),
        "duration": round(dur, 2),
        "max_dist_mm": max_dist,
        "max_lx": max_lx,
        "start_batt_mv": start_batt,
        "min_batt_mv": min_batt,
        "flow_active": flow_act,
        "alt_locked": alt_lock,
        "has_nav": has_nav,
        "air_start_idx": air_start,
        "air_end_idx": air_end,
        "disarm_reason": drs[0] if drs else 0,
    }


def save_recording_locked(note_override=None) -> dict:
    global REC_MODE, REC_AUTO, REC_ROWS, REC_NOTE, REC_PARAMS, REC_DISARM_SINCE, LAST_SAVED_FILE
    rows = list(REC_ROWS)
    note = note_override if note_override is not None else REC_NOTE
    params = dict(REC_PARAMS)
    REC_MODE = "idle"
    REC_AUTO = False
    REC_ROWS = []
    REC_DISARM_SINCE = None
    if not rows:
        return {"ok": False, "error": "本次录制数据为空（0 帧）"}
    fname = next_flight_filename()
    out_path = LOGS_DIR / fname
    with out_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    summary = summarize_rows(rows)
    notes = load_notes()
    notes[fname] = {
        "note": note,
        "saved_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "params": params,
        "summary": summary,
    }
    save_notes(notes)
    LAST_SAVED_FILE = fname
    return {"ok": True, "file": fname, "summary": summary}


def list_flight_logs() -> list:
    notes = load_notes()
    files = list(LOGS_DIR.glob("*.csv"))

    def sort_key(p: Path):
        m = re.match(r"^flight_log_(\d+)\.csv$", p.name)
        return (1, int(m.group(1))) if m else (0, p.stat().st_mtime)

    files.sort(key=sort_key, reverse=True)
    items = []
    changed = False
    for p in files:
        meta = notes.get(p.name)
        mtime_str = datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M:%S")
        if not meta or "summary" not in meta:
            try:
                rows = parse_csv_rows(p)
                summary = summarize_rows(rows)
            except Exception:
                summary = summarize_rows([])
            meta = {
                "note": (meta or {}).get("note", ""),
                "saved_at": (meta or {}).get("saved_at", mtime_str),
                "params": (meta or {}).get("params", {}),
                "summary": summary,
            }
            notes[p.name] = meta
            changed = True
        items.append({
            "file": p.name,
            "size": p.stat().st_size,
            "saved_at": meta.get("saved_at", mtime_str),
            "note": meta.get("note", ""),
            "params": meta.get("params", {}),
            "summary": meta.get("summary", {}),
        })
    if changed:
        try:
            save_notes(notes)
        except Exception:
            pass
    return items


def poll_loop():
    global LATEST, POLL_HZ, REC_MODE, REC_START_T, REC_DISARM_SINCE, REC_PARAMS
    t_times = deque(maxlen=15)
    while True:
        if not POLL_ENABLED:
            time.sleep(0.10)
            continue
        t0 = time.perf_counter()
        try:
            snap = ts.read_remote_snapshot()
        except Exception as e:
            snap = {"ok": False, "error": str(e), "ts": time.time()}
        now = time.time()
        t_times.append(now)
        hz = (len(t_times) - 1) / (t_times[-1] - t_times[0]) if len(t_times) >= 2 and (t_times[-1] - t_times[0]) > 0.01 else 0.0

        with STATE_LOCK:
            LATEST = snap
            POLL_HZ = round(hz, 1)
            if snap.get("ok"):
                row_live = snapshot_to_row(snap, now)
                HISTORY.append(row_live)
                tel = snap.get("telem") or {}
                fl = tel.get("flags") or {}
                pwm = tel.get("pwm") or [0, 0, 0, 0]
                armed = bool(fl.get("armed")) or any(m > 0 for m in pwm)

                if REC_MODE == "waiting_arm":
                    if armed:
                        REC_MODE = "recording"
                        REC_START_T = now
                        REC_ROWS.clear()
                        REC_DISARM_SINCE = None
                        REC_PARAMS = dict(snap.get("params") or {})
                        REC_ROWS.append(snapshot_to_row(snap, 0.0))
                elif REC_MODE == "recording":
                    if not REC_PARAMS and snap.get("params"):
                        REC_PARAMS = dict(snap.get("params") or {})
                    REC_ROWS.append(snapshot_to_row(snap, now - REC_START_T))
                    if REC_AUTO:
                        if not armed:
                            if REC_DISARM_SINCE is None:
                                REC_DISARM_SINCE = now
                            elif now - REC_DISARM_SINCE >= 2.2:
                                save_recording_locked()
                        else:
                            REC_DISARM_SINCE = None

        dt = time.perf_counter() - t0
        if dt < 0.07:
            time.sleep(0.07 - dt)


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        qs = urllib.parse.parse_qs(parsed.query)

        if parsed.path in ("/", "/index.html", "/flight_studio.html"):
            if not HTML_FILE.is_file():
                self.send_error(404, "flight_studio.html missing")
                return
            html = HTML_FILE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(html)
        elif parsed.path == "/api/live":
            with STATE_LOCK:
                rec_rows_cnt = len(REC_ROWS)
                rec_dur = round(time.time() - REC_START_T, 2) if REC_MODE == "recording" else 0.0
                rec_max_dist = max((r["dist_mm"] for r in REC_ROWS), default=0) if REC_MODE == "recording" else 0
                payload = {
                    "ok": True,
                    "poll_enabled": POLL_ENABLED,
                    "poll_hz": POLL_HZ,
                    "snap": LATEST,
                    "history": list(HISTORY)[-160:],
                    "rec": {
                        "mode": REC_MODE,
                        "auto": REC_AUTO,
                        "rows": rec_rows_cnt,
                        "duration": rec_dur,
                        "max_dist_mm": rec_max_dist,
                        "note": REC_NOTE,
                        "last_saved": LAST_SAVED_FILE,
                    },
                }
            self._json(payload)
        elif parsed.path == "/api/meta":
            self._json({
                "ok": True,
                "specs": [
                    {"key": k, "label": lbl, "min": lo, "max": hi, "step": st, "default": df}
                    for k, lbl, lo, hi, st, df in ts.PARAM_SPECS
                ],
                "logs_dir": str(LOGS_DIR),
                "map_file": ts.MAP_FILE.name,
            })
        elif parsed.path == "/api/logs":
            self._json({"ok": True, "logs": list_flight_logs()})
        elif parsed.path == "/api/log":
            fname = Path(qs.get("file", [""])[0]).name
            p = LOGS_DIR / fname
            if not fname or not p.is_file():
                self._json({"ok": False, "error": f"找不到文件: {fname}"}, 404)
                return
            rows = parse_csv_rows(p)
            notes = load_notes()
            meta = notes.get(fname) or {}
            summary = summarize_rows(rows)
            self._json({
                "ok": True,
                "file": fname,
                "note": meta.get("note", ""),
                "saved_at": meta.get("saved_at", datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M:%S")),
                "params": meta.get("params", {}),
                "summary": summary,
                "rows": rows,
            })
        else:
            self.send_error(404)

    def do_POST(self):
        global LATEST, POLL_ENABLED, REC_MODE, REC_AUTO, REC_START_T, REC_ROWS, REC_NOTE, REC_PARAMS, REC_DISARM_SINCE
        parsed = urllib.parse.urlparse(self.path)
        length = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}

        if parsed.path == "/api/poll":
            POLL_ENABLED = bool(body.get("enabled", True))
            self._json({"ok": True, "poll_enabled": POLL_ENABLED})
        elif parsed.path == "/api/rec/start":
            auto_arm = bool(body.get("auto_arm", False))
            note = str(body.get("note", "")).strip()
            with STATE_LOCK:
                if not POLL_ENABLED:
                    POLL_ENABLED = True
                REC_ROWS = []
                REC_NOTE = note
                REC_AUTO = auto_arm
                REC_DISARM_SINCE = None
                REC_PARAMS = dict((LATEST.get("params") or {}) if LATEST.get("ok") else {})
                if auto_arm:
                    REC_MODE = "waiting_arm"
                else:
                    REC_MODE = "recording"
                    REC_START_T = time.time()
            self._json({"ok": True, "mode": REC_MODE, "auto": REC_AUTO})
        elif parsed.path == "/api/rec/stop":
            note_override = body.get("note", None)
            with STATE_LOCK:
                if REC_MODE == "waiting_arm":
                    REC_MODE = "idle"
                    REC_AUTO = False
                    self._json({"ok": True, "cancelled": True, "message": "已取消等待解锁"})
                    return
                if REC_MODE != "recording":
                    self._json({"ok": False, "error": "当前未在录制"}, 400)
                    return
                res = save_recording_locked(note_override=note_override)
            self._json(res, 200 if res.get("ok") else 400)
        elif parsed.path == "/api/rec/cancel":
            with STATE_LOCK:
                REC_MODE = "idle"
                REC_AUTO = False
                REC_ROWS = []
                REC_DISARM_SINCE = None
            self._json({"ok": True})
        elif parsed.path == "/api/log/note":
            fname = Path(str(body.get("file", ""))).name
            note = str(body.get("note", ""))
            if not fname or not (LOGS_DIR / fname).is_file():
                self._json({"ok": False, "error": "文件不存在"}, 404)
                return
            notes = load_notes()
            entry = notes.get(fname) or {}
            entry["note"] = note
            notes[fname] = entry
            save_notes(notes)
            self._json({"ok": True, "file": fname, "note": note})
        elif parsed.path == "/api/log/delete":
            fname = Path(str(body.get("file", ""))).name
            p = LOGS_DIR / fname
            if not fname or not p.is_file():
                self._json({"ok": False, "error": "文件不存在"}, 404)
                return
            p.unlink()
            notes = load_notes()
            if fname in notes:
                del notes[fname]
                save_notes(notes)
            self._json({"ok": True, "deleted": fname})
        elif parsed.path == "/api/params/write":
            res = ts.write_remote_params(body.get("params", {}))
            if res.get("ok") and res.get("state"):
                with STATE_LOCK:
                    LATEST = res["state"]
            self._json(res, 200 if res.get("ok") else 400)
        elif parsed.path == "/api/yaw/reset":
            res = ts.trigger_yaw_reset()
            if res.get("ok") and res.get("state"):
                with STATE_LOCK:
                    LATEST = res["state"]
            self._json(res, 200 if res.get("ok") else 400)
        else:
            self.send_error(404)


class ReusableTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = (os.name != "nt")
    daemon_threads = True

    def server_bind(self):
        if os.name == "nt" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


if __name__ == "__main__":
    port = int(os.environ.get("FLIGHT_STUDIO_PORT", "8767"))
    url = f"http://127.0.0.1:{port}"
    with ReusableTCPServer(("127.0.0.1", port), Handler) as httpd:
        t = threading.Thread(target=poll_loop, daemon=True)
        t.start()
        print(f"[SafetyV2 Flight Studio] Running on {url} (logs={LOGS_DIR}, map={ts.MAP_FILE.name})", flush=True)
        if "--no-browser" not in sys.argv:
            threading.Timer(0.6, lambda: webbrowser.open(url)).start()
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
