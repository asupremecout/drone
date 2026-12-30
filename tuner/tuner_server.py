#!/usr/bin/env python3
"""SafetyV2 Bench Tuning Studio — Live ST-Link SWD backend for Remote + HC-12 Flight telemetry."""
import http.server
import json
import math
import os
import re
import socket
import socketserver
import struct
import subprocess
import tempfile
import threading
import time
import urllib.parse
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TUNER_DIR = Path(__file__).resolve().parent
PROFILES_DIR = TUNER_DIR / "profiles"
PROFILES_DIR.mkdir(exist_ok=True)
KEIL_MAP = ROOT / "Remote" / "Listings" / "Remote_Keil.map"
GCC_MAP  = ROOT / "Remote" / "Objects" / "Remote.map"
MAP_FILE = KEIL_MAP if KEIL_MAP.is_file() and (not GCC_MAP.is_file() or KEIL_MAP.stat().st_mtime >= GCC_MAP.stat().st_mtime) else GCC_MAP

DEFAULT_CLI_CANDIDATES = [
    os.environ.get("STM32_PROGRAMMER_CLI", ""),
    r"E:\software\STM32CubeIDE_1.19.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.200.202503041107\tools\bin\STM32_Programmer_CLI.exe",
    r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
]


def find_cli() -> str:
    for c in DEFAULT_CLI_CANDIDATES:
        if c and Path(c).is_file():
            return c
    # Fallback search under E:\software\STM32CubeIDE*
    for base in [Path(r"E:\software"), Path(r"C:\ST"), Path(r"C:\Program Files\STMicroelectronics")]:
        if base.exists():
            hits = list(base.rglob("STM32_Programmer_CLI.exe"))
            if hits:
                return str(hits[0])
    raise FileNotFoundError("STM32_Programmer_CLI.exe not found. Set STM32_PROGRAMMER_CLI env var.")


CLI_PATH = find_cli()

PARAM_SPECS = [
    ("fly_pitch_zero", "俯仰机械零点 (°)", -10.0, 10.0, 0.1, 3.8),
    ("fly_roll_zero",  "横滚机械零点 (°)", -10.0, 10.0, 0.1, -3.9),
    ("flow_en",        "光流定点开关 (0/1)", 0.0, 1.0, 1.0, 1.0),
    ("alt_en",         "激光定高开关 (0/1)", 0.0, 1.0, 1.0, 1.0),
    ("flow_kp",        "光流速度环 Kp", 0.0, 20.0, 0.5, 11.0),
    ("flow_ki",        "光流位置环 Ki", 0.0, 10.0, 0.2, 3.5),
    ("flow_max_deg",   "光流最大倾角 (°)", 0.0, 8.0, 0.5, 6.5),
    ("flow_min_cm",    "光流切入高度 (cm)", 4.0, 50.0, 1.0, 4.0),
    ("alt_min_cm",     "定高切入高度 (cm)", 6.0, 50.0, 1.0, 10.0),
    ("alt_kp",         "定高 P (PWM/m)", 0.0, 1000.0, 20.0, 280.0),
    ("alt_ki",         "定高 I (PWM/ms)", 0.0, 500.0, 20.0, 120.0),
    ("alt_kd",         "定高 D (PWM/mps)", 0.0, 500.0, 20.0, 160.0),
    ("alt_max_pwm",    "定高最大油门修正", 0.0, 400.0, 20.0, 240.0),
    ("pitch_angle_balance_Kp", "俯仰外环 P", 0.1, 10.0, 0.05, 1.60),
    ("pitch_angle_balance_Ki", "俯仰外环 I", 0.0, 0.05, 0.001, 0.012),
    ("pitch_angle_balance_Kd", "俯仰外环 D", 0.0, 0.5, 0.005, 0.040),
    ("roll_angle_balance_Kp",  "横滚外环 P", 0.1, 10.0, 0.05, 1.65),
    ("roll_angle_balance_Ki",  "横滚外环 I", 0.0, 0.05, 0.001, 0.008),
    ("roll_angle_balance_Kd",  "横滚外环 D", 0.0, 0.5, 0.005, 0.030),
    ("yaw_angle_balance_Kp",   "航向外环 P", 0.1, 10.0, 0.05, 2.85),
    ("yaw_angle_balance_Ki",   "航向外环 I", 0.0, 0.05, 0.001, 0.003),
    ("yaw_angle_balance_Kd",   "航向外环 D", 0.0, 0.5, 0.005, 0.0),
    ("pitch_gyro_balance_Kp",  "俯仰内环 P", 0.1, 10.0, 0.1, 1.80),
    ("pitch_gyro_balance_Ki",  "俯仰内环 I", 0.0, 0.05, 0.001, 0.0),
    ("pitch_gyro_balance_Kd",  "俯仰内环 D", 0.0, 0.5, 0.005, 0.025),
    ("roll_gyro_balance_Kp",   "横滚内环 P", 0.1, 10.0, 0.1, 2.20),
    ("roll_gyro_balance_Ki",   "横滚内环 I", 0.0, 0.05, 0.001, 0.0),
    ("roll_gyro_balance_Kd",   "横滚内环 D", 0.0, 0.5, 0.005, 0.025),
    ("yaw_gyro_balance_Kp",    "航向内环 P", 0.1, 10.0, 0.1, 4.0),
    ("yaw_gyro_balance_Ki",    "航向内环 I", 0.0, 0.05, 0.001, 0.0),
    ("yaw_gyro_balance_Kd",    "航向内环 D", 0.0, 0.5, 0.005, 0.025),
]
PARAM_MAP = {name: (label, lo, hi, step, default) for name, label, lo, hi, step, default in PARAM_SPECS}

HOLD_MAX = 60

EXTRA_SYMS = [
    "Lock", "LX", "LY", "RX", "RY", "Yaw_Control", "Battery_Value",
    "OLED_Choose_Page", "paired", "linkStats", "flightTelem", "flightNavTelem", "mot", "ticks",
    "holdEnable", "holdTarget", "holdCurrent", "holdEstop", "yawResetReq",
]


def parse_map(map_path: Path) -> dict:
    syms = {}
    text = map_path.read_text(encoding="utf-8", errors="ignore")
    pat_gcc  = re.compile(r"^\s*(0x2000[0-9a-fA-F]+)\s+(0x[0-9a-fA-F]+)\s+\S+\s+\S+\s+\d+\s+\.(?:data|bss)\.(\S+)")
    pat_keil = re.compile(r"^\s*(\w+)\s+(0x2000[0-9a-fA-F]+)\s+Data\s+(\d+)\s+")
    for line in text.splitlines():
        m = pat_gcc.match(line)
        if m:
            syms[m.group(3)] = (int(m.group(1), 16), int(m.group(2), 16))
            continue
        m = pat_keil.match(line)
        if m:
            syms[m.group(1)] = (int(m.group(2), 16), int(m.group(3)))
    return syms


SYMS = parse_map(MAP_FILE)
BASE_ADDR = 0x20000000
MAX_END = max(addr + size for name, (addr, size) in SYMS.items()
              if name in PARAM_MAP or name in EXTRA_SYMS)
DUMP_SIZE = ((MAX_END - BASE_ADDR + 63) // 64) * 64

SWD_LOCK = threading.Lock()
TMP_DUMP = Path(tempfile.gettempdir()) / f"safetyv2_remote_ram_{os.getpid()}.bin"
LAST_STATE = {"ok": False, "error": "等待首次读取..."}
POLL_ENABLED = True


def _run_cli(args: list, timeout: float = 5.0):
    cf = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
    return subprocess.run(
        [CLI_PATH] + args,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
        creationflags=cf,
    )


def read_remote_snapshot() -> dict:
    with SWD_LOCK:
        t0 = time.perf_counter()
        proc = _run_cli(["-c", "port=SWD", "mode=HOTPLUG", "-u", hex(BASE_ADDR), str(DUMP_SIZE), str(TMP_DUMP)])
        dt_ms = round((time.perf_counter() - t0) * 1000.0, 1)
        if proc.returncode != 0 or not TMP_DUMP.is_file():
            err = (proc.stdout + "\n" + proc.stderr).strip().splitlines()
            msg = err[-1] if err else "ST-Link 读取失败"
            return {"ok": False, "error": msg, "ts": time.time(), "swd_ms": dt_ms}
        raw = TMP_DUMP.read_bytes()

    if len(raw) < DUMP_SIZE:
        return {"ok": False, "error": f"SRAM dump incomplete ({len(raw)}/{DUMP_SIZE})", "ts": time.time()}

    def get_bytes(name: str, n: int) -> bytes:
        addr, _ = SYMS[name]
        off = addr - BASE_ADDR
        return raw[off:off + n]

    params = {}
    for name, *_ in PARAM_SPECS:
        val, = struct.unpack("<f", get_bytes(name, 4))
        params[name] = round(val, 4) if math.isfinite(val) else 0.0

    lock_val = get_bytes("Lock", 1)[0]
    paired_val = get_bytes("paired", 1)[0] if "paired" in SYMS else 0
    page_val = get_bytes("OLED_Choose_Page", 1)[0] if "OLED_Choose_Page" in SYMS else 0
    lx, = struct.unpack("<h", get_bytes("LX", 2))
    ly, = struct.unpack("<h", get_bytes("LY", 2))
    rx, = struct.unpack("<h", get_bytes("RX", 2))
    ry, = struct.unpack("<h", get_bytes("RY", 2))
    yaw_ctrl, = struct.unpack("<h", get_bytes("Yaw_Control", 2))
    rem_batt, = struct.unpack("<f", get_bytes("Battery_Value", 4))
    ticks_val, = struct.unpack("<I", get_bytes("ticks", 4)) if "ticks" in SYMS else (0,)

    ls_vals = struct.unpack("<12I", get_bytes("linkStats", 48))
    link_stats = {
        "baud": ls_vals[0], "rxBytes": ls_vals[1], "txFrames": ls_vals[2],
        "validFrames": ls_vals[3], "badCRC": ls_vals[4], "errors": ls_vals[5],
        "overflows": ls_vals[6], "lastRx": ls_vals[7], "lastTx": ls_vals[8],
        "roundTrip": ls_vals[9], "matched": ls_vals[10], "stale": ls_vals[11],
    }

    telem = None
    if "flightTelem" in SYMS:
        tseq, ttick, pc, rc, yc, mv, st, fl, p0, p1, p2, p3, rem_r, retry_n = struct.unpack("<IIhhhHBBBBBBBB", get_bytes("flightTelem", 24))
        flight_r = (fl >> 5) & 7
        telem = {
            "seq": tseq,
            "tick": ttick,
            "age_ms": (ticks_val - ttick) & 0xFFFFFFFF if tseq > 0 else 9999,
            "pitch": round(pc * 0.01, 2),
            "roll": round(rc * 0.01, 2),
            "yaw": round(yc * 0.01, 2),
            "batt_mv": mv,
            "state": st,
            "disarm_reason": flight_r,
            "rem_reason": rem_r,
            "retries": retry_n,
            "flags": {
                "armed": bool(fl & 1),
                "configured": bool(fl & 2),
                "powerOK": bool(fl & 4),
                "imuOK": bool(fl & 8),
                "linked": bool(fl & 16),
            },
            "pwm": [p0, p1, p2, p3],
        }
        if "flightNavTelem" in SYMS:
            dmm, vxc, vyc, pcc, rcc, aph, ftf = struct.unpack("<HhhhhbB", get_bytes("flightNavTelem", 12))
            telem["nav"] = {
                "dist_mm": dmm,
                "vx_cmps": vxc,
                "vy_cmps": vyc,
                "pcorr_deg": round(pcc * 0.01, 2),
                "rcorr_deg": round(rcc * 0.01, 2),
                "alt_pwm": int(aph) * 2,
                "ft_flags": ftf,
            }

    hold = {"enable": 0, "target": 0, "current": 0, "max": HOLD_MAX}
    if "holdEnable" in SYMS and "holdTarget" in SYMS and "holdCurrent" in SYMS:
        he, = struct.unpack("<I", get_bytes("holdEnable", 4))
        ht, = struct.unpack("<I", get_bytes("holdTarget", 4))
        hc, = struct.unpack("<I", get_bytes("holdCurrent", 4))
        hold = {"enable": int(bool(he)), "target": int(ht), "current": int(hc), "max": HOLD_MAX}

    return {
        "ok": True,
        "ts": time.time(),
        "swd_ms": dt_ms,
        "ticks": ticks_val,
        "lock": int(lock_val),
        "paired": int(paired_val),
        "page": int(page_val),
        "sticks": {"lx": lx, "ly": ly, "rx": rx, "ry": ry, "yaw": yaw_ctrl - 100},
        "remote_batt": round(rem_batt, 2) if math.isfinite(rem_batt) else 0.0,
        "link": link_stats,
        "telem": telem,
        "hold": hold,
        "params": params,
    }


def set_bench_hold(body: dict) -> dict:
    global LAST_STATE
    for s in ("holdEnable", "holdTarget", "holdCurrent", "holdEstop"):
        if s not in SYMS:
            return {"ok": False, "error": "当前遥控器固件不支持定油门，请重新烧录遥控器！"}

    snap = read_remote_snapshot()
    if not snap.get("ok"):
        return {"ok": False, "error": f"无法连接遥控器: {snap.get('error')}"}

    writes = []
    cur_en = snap["hold"]["enable"]
    if "enable" in body:
        en = 1 if body["enable"] else 0
        if en == 0:
            writes.append((SYMS["holdTarget"][0], 0))
            writes.append((SYMS["holdEnable"][0], 0))
            cur_en = 0
        else:
            writes.append((SYMS["holdTarget"][0], 0))
            writes.append((SYMS["holdEnable"][0], 1))
            cur_en = 1

    if "target" in body:
        try:
            tgt = int(round(float(body["target"])))
        except Exception:
            return {"ok": False, "error": "非法油门数值"}
        tgt = max(0, min(HOLD_MAX, tgt))
        if tgt > 0:
            if not cur_en:
                return {"ok": False, "error": "请先开启“调试架定油门模式”开关！"}
            if snap["lock"] != 0:
                return {"ok": False, "error": "安全拦截：当前处于上锁状态，请先长按遥控器 K8 解锁后再设置油门！"}
        writes.append((SYMS["holdTarget"][0], tgt))

    if not writes:
        return {"ok": False, "error": "没有需要修改的定油门项"}

    with SWD_LOCK:
        args = ["-c", "port=SWD", "mode=HOTPLUG"]
        for addr, val in writes:
            args += ["-w32", hex(addr), f"0x{val:08X}"]
        proc = _run_cli(args, timeout=5.0)
        if proc.returncode != 0:
            err = (proc.stdout + "\n" + proc.stderr).strip().splitlines()
            return {"ok": False, "error": err[-1] if err else "ST-Link 写入失败"}

    verify = read_remote_snapshot()
    if verify.get("ok"):
        LAST_STATE = verify
    return {"ok": True, "state": verify}


def trigger_yaw_reset() -> dict:
    global LAST_STATE
    if "yawResetReq" not in SYMS:
        return {"ok": False, "error": "当前遥控器固件缺少 yawResetReq 符号，请先烧录新版遥控器固件！"}
    snap = read_remote_snapshot()
    if not snap.get("ok"):
        return {"ok": False, "error": f"无法连接遥控器: {snap.get('error')}"}
    if snap.get("lock") != 1:
        return {"ok": False, "error": "安全拦截：请先上锁（Lock=1）再重置偏航角！"}
    with SWD_LOCK:
        args = [
            "-c", "port=SWD", "mode=HOTPLUG",
            "-w32", hex(SYMS["yawResetReq"][0]), "0x00000001",
        ]
        proc = _run_cli(args, timeout=5.0)
        if proc.returncode != 0:
            err = (proc.stdout + "\n" + proc.stderr).strip().splitlines()
            return {"ok": False, "error": err[-1] if err else "ST-Link 偏航重置写入失败"}
    time.sleep(0.18)
    verify = read_remote_snapshot()
    if verify.get("ok"):
        LAST_STATE = verify
    return {"ok": True, "state": verify}


def trigger_estop() -> dict:
    global LAST_STATE
    if "holdEstop" not in SYMS or "holdTarget" not in SYMS:
        return {"ok": False, "error": "当前固件缺少 holdEstop 符号"}
    with SWD_LOCK:
        args = [
            "-c", "port=SWD", "mode=HOTPLUG",
            "-w32", hex(SYMS["holdTarget"][0]), "0x00000000",
            "-w32", hex(SYMS["holdEstop"][0]), "0x00000001",
        ]
        proc = _run_cli(args, timeout=5.0)
        if proc.returncode != 0:
            err = (proc.stdout + "\n" + proc.stderr).strip().splitlines()
            return {"ok": False, "error": err[-1] if err else "ST-Link 急停写入失败"}
    verify = read_remote_snapshot()
    if verify.get("ok"):
        LAST_STATE = verify
    return {"ok": True, "state": verify}


def trigger_yaw_reset() -> dict:
    global LAST_STATE
    if "yawResetReq" not in SYMS:
        return {"ok": False, "error": "当前遥控器固件缺少 yawResetReq 符号，请先烧录新版遥控器固件！"}
    snap = read_remote_snapshot()
    if not snap.get("ok"):
        return {"ok": False, "error": f"无法连接遥控器: {snap.get('error')}"}
    if snap.get("lock") != 1:
        return {"ok": False, "error": "安全拦截：请先上锁（Lock=1）再重置偏航角！"}
    with SWD_LOCK:
        args = [
            "-c", "port=SWD", "mode=HOTPLUG",
            "-w32", hex(SYMS["yawResetReq"][0]), "0x00000001",
        ]
        proc = _run_cli(args, timeout=5.0)
        if proc.returncode != 0:
            err = (proc.stdout + "\n" + proc.stderr).strip().splitlines()
            return {"ok": False, "error": err[-1] if err else "ST-Link 偏航重置写入失败"}
    time.sleep(0.18)
    verify = read_remote_snapshot()
    if verify.get("ok"):
        LAST_STATE = verify
    return {"ok": True, "state": verify}


def write_remote_params(new_params: dict) -> dict:
    # Validate all keys and bounds strictly matching SafetyV2 validConfig()
    writes = []
    for k, v in new_params.items():
        if k not in PARAM_MAP:
            return {"ok": False, "error": f"未知参数: {k}"}
        try:
            fv = float(v)
        except Exception:
            return {"ok": False, "error": f"非法数值: {k}={v}"}
        if not math.isfinite(fv):
            return {"ok": False, "error": f"非法浮点: {k}"}
        label, lo, hi, _, _ = PARAM_MAP[k]
        if fv < lo - 1e-6 or fv > hi + 1e-6:
            return {"ok": False, "error": f"{label} ({k}) 超出安全范围 [{lo}, {hi}]"}
        fv = max(lo, min(hi, fv))
        addr, _ = SYMS[k]
        u32, = struct.unpack("<I", struct.pack("<f", fv))
        writes.append((k, addr, u32, fv))

    if not writes:
        return {"ok": False, "error": "没有需要写入的参数"}

    # Safety check: verify Remote is LOCKED before mutating PID in RAM!
    snap = read_remote_snapshot()
    if not snap.get("ok"):
        return {"ok": False, "error": f"无法连接遥控器: {snap.get('error')}"}
    if snap["lock"] != 1:
        return {"ok": False, "error": "安全拦截：遥控器当前处于解锁状态 (ARM REQ)，请先按 K7 锁定后再写入参数！"}

    with SWD_LOCK:
        args = ["-c", "port=SWD", "mode=HOTPLUG"]
        for _, addr, u32, _ in writes:
            args += ["-w32", hex(addr), f"0x{u32:08X}"]
        proc = _run_cli(args, timeout=8.0)
        if proc.returncode != 0:
            err = (proc.stdout + "\n" + proc.stderr).strip().splitlines()
            return {"ok": False, "error": err[-1] if err else "ST-Link 写入失败"}

    # Read back to verify
    verify = read_remote_snapshot()
    if not verify.get("ok"):
        return {"ok": False, "error": "写入完成但回读验证失败"}
    for k, _, _, fv in writes:
        if abs(verify["params"][k] - fv) > 0.0015:
            return {"ok": False, "error": f"参数回读不一致: {k} (写 {fv}, 读 {verify['params'][k]})"}
    return {"ok": True, "written": len(writes), "state": verify}


def export_c_snippet(params: dict) -> str:
    lines = ["/* 可直接复制到 SafetyV2/Remote/System/Variable.c 第 24-46 行永久保存 */", "/*角度外环*/"]
    for k in [
        "pitch_angle_balance_Kp", "pitch_angle_balance_Ki", "pitch_angle_balance_Kd",
        "roll_angle_balance_Kp", "roll_angle_balance_Ki", "roll_angle_balance_Kd",
        "yaw_angle_balance_Kp", "yaw_angle_balance_Ki", "yaw_angle_balance_Kd",
    ]:
        lines.append(f"float {k}={params.get(k, 0):.4f}f;")
    lines.append("/*角速度内环*/")
    for k in [
        "pitch_gyro_balance_Kp", "pitch_gyro_balance_Ki", "pitch_gyro_balance_Kd",
        "roll_gyro_balance_Kp", "roll_gyro_balance_Ki", "roll_gyro_balance_Kd",
        "yaw_gyro_balance_Kp", "yaw_gyro_balance_Ki", "yaw_gyro_balance_Kd",
    ]:
        lines.append(f"float {k}={params.get(k, 0):.4f}f;")
    lines.append("/*零点*/")
    lines.append(f"float fly_pitch_zero={params.get('fly_pitch_zero', 0):.3f}f;")
    lines.append(f"float fly_roll_zero={params.get('fly_roll_zero', 0):.3f}f;")
    return "\n".join(lines)


def poll_loop():
    global LAST_STATE
    while True:
        if POLL_ENABLED:
            try:
                LAST_STATE = read_remote_snapshot()
            except Exception as e:
                LAST_STATE = {"ok": False, "error": str(e), "ts": time.time()}
        time.sleep(0.08)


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
        global LAST_STATE
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            html = (TUNER_DIR / "index.html").read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
        elif parsed.path == "/api/meta":
            self._json({
                "ok": True,
                "specs": [
                    {"key": k, "label": lbl, "min": lo, "max": hi, "step": st, "default": df}
                    for k, lbl, lo, hi, st, df in PARAM_SPECS
                ],
                "poll_enabled": POLL_ENABLED,
                "dump_size": DUMP_SIZE,
            })
        elif parsed.path == "/api/state":
            self._json(LAST_STATE)
        elif parsed.path == "/api/read_now":
            LAST_STATE = read_remote_snapshot()
            self._json(LAST_STATE)
        elif parsed.path == "/api/profiles":
            profs = []
            for p in sorted(PROFILES_DIR.glob("*.json")):
                try:
                    d = json.loads(p.read_text(encoding="utf-8"))
                    profs.append({"name": p.stem, "saved_at": d.get("saved_at", ""), "params": d.get("params", {})})
                except Exception:
                    pass
            self._json({"ok": True, "profiles": profs})
        elif parsed.path == "/api/export_c":
            params = LAST_STATE.get("params", {k: df for k, _, _, _, _, df in PARAM_SPECS})
            self._json({"ok": True, "code": export_c_snippet(params)})
        else:
            self.send_error(404)

    def do_POST(self):
        global POLL_ENABLED
        parsed = urllib.parse.urlparse(self.path)
        length = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}

        if parsed.path == "/api/write":
            res = write_remote_params(body.get("params", {}))
            self._json(res, 200 if res.get("ok") else 400)
        elif parsed.path == "/api/hold":
            res = set_bench_hold(body)
            self._json(res, 200 if res.get("ok") else 400)
        elif parsed.path == "/api/estop":
            res = trigger_estop()
            self._json(res, 200 if res.get("ok") else 400)
        elif parsed.path == "/api/poll":
            POLL_ENABLED = bool(body.get("enabled", True))
            self._json({"ok": True, "poll_enabled": POLL_ENABLED})
        elif parsed.path == "/api/profiles":
            name = re.sub(r"[^\w\u4e00-\u9fa5\-]", "_", str(body.get("name", "")).strip())[:40]
            if not name:
                self._json({"ok": False, "error": "方案名称不能为空"}, 400)
                return
            p = PROFILES_DIR / f"{name}.json"
            p.write_text(json.dumps({
                "name": name,
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "params": body.get("params", {}),
            }, ensure_ascii=False, indent=2), encoding="utf-8")
            self._json({"ok": True, "name": name})
        elif parsed.path == "/api/profiles/delete":
            name = re.sub(r"[^\w\u4e00-\u9fa5\-]", "_", str(body.get("name", "")).strip())
            p = PROFILES_DIR / f"{name}.json"
            if p.is_file():
                p.unlink()
            self._json({"ok": True})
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
    port = int(os.environ.get("TUNER_PORT", "8765"))
    url = f"http://127.0.0.1:{port}"
    with ReusableTCPServer(("127.0.0.1", port), Handler) as httpd:
        t = threading.Thread(target=poll_loop, daemon=True)
        t.start()
        print(f"[SafetyV2 Tuner] Running on {url} (map={MAP_FILE.name}, dump={DUMP_SIZE}B)", flush=True)
        if "--no-browser" not in os.sys.argv:
            threading.Timer(0.6, lambda: webbrowser.open(url)).start()
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
