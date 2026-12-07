#!/usr/bin/env python3
"""L.A.D companion monitor — active users + machine load, outside the web app.

Run this in a terminal on the host to watch, at a glance:
  • how many users are online (read straight from the SQLite presence table)
  • how many IDE terminals are live  (counted from the docker-exec processes)
  • host CPU / memory / disk          (psutil)
  • the ROS container's resource use  (docker stats)

It is deliberately independent of the running app: it reads the DB file and the
host process table directly, so it still works (host + terminals + container)
even when Daphne is stopped. Online-user count needs the SQLite file to exist.

Usage:
    python3 scripts/monitor.py              # one-shot snapshot
    python3 scripts/monitor.py --watch 3    # refresh every 3 seconds
    python3 scripts/monitor.py --json       # machine-readable single snapshot
    python3 scripts/monitor.py --db /path/to/db.sqlite3 --container my-ros

Env (matches the backend so the cap shown here is the cap actually enforced):
    MAX_CONCURRENT_TERMINALS   terminal cap to compare against (default 10)
    DOCKER_CONTAINER           ROS container name (default qcar_docker-ros-1)
"""

import argparse
import json
import os
import shutil
import sqlite3
import subprocess
import sys
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_DB = REPO_ROOT / "LAD" / "lad" / "db.sqlite3"
DEFAULT_CONTAINER = os.environ.get("DOCKER_CONTAINER", "qcar_docker-ros-1")
ONLINE_WINDOW = timedelta(minutes=5)

try:
    DEFAULT_CAP = max(1, int(os.environ.get("MAX_CONCURRENT_TERMINALS", "10")))
except (TypeError, ValueError):
    DEFAULT_CAP = 10

# ── ANSI colours ──────────────────────────────────────────────────────────────
_USE_COLOR = sys.stdout.isatty()


def _c(code, text):
    return f"\x1b[{code}m{text}\x1b[0m" if _USE_COLOR else str(text)


GREEN, AMBER, RED, DIM, BOLD = "32", "33", "31", "90", "1"


def _level_color(pct):
    if pct is None:
        return DIM
    if pct >= 90:
        return RED
    if pct >= 70:
        return AMBER
    return GREEN


def _bar(pct, width=24):
    if pct is None:
        return "·" * width
    filled = int(round(min(100.0, max(0.0, pct)) / 100 * width))
    return _c(_level_color(pct), "█" * filled) + _c(DIM, "·" * (width - filled))


# ── Data collectors ─────────────────────────────────────────────────────────--
def online_users(db_path):
    """Count presence rows seen within the last 5 minutes. None if DB unreadable."""
    if not Path(db_path).exists():
        return None
    cutoff = datetime.now(timezone.utc) - ONLINE_WINDOW
    try:
        conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True, timeout=2)
    except sqlite3.Error:
        try:
            conn = sqlite3.connect(str(db_path), timeout=2)
        except sqlite3.Error:
            return None
    try:
        rows = conn.execute("SELECT last_seen FROM analytics_presence").fetchall()
    except sqlite3.Error:
        return None
    finally:
        conn.close()

    count = 0
    for (raw,) in rows:
        ts = _parse_dt(raw)
        if ts and ts >= cutoff:
            count += 1
    return count


def _parse_dt(raw):
    """Parse Django's SQLite datetime strings (UTC, 'YYYY-MM-DD HH:MM:SS[.ffffff]')."""
    if not raw:
        return None
    s = str(raw).replace("T", " ").split("+")[0].strip()
    for fmt in ("%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S"):
        try:
            return datetime.strptime(s[:26], fmt).replace(tzinfo=timezone.utc)
        except ValueError:
            continue
    return None


def active_terminals(container):
    """Count live IDE terminals = `docker exec ... <container>` processes on the host."""
    needle_exec, needle_ctr = "exec", container
    # Prefer psutil (cross-platform, exact cmdline); fall back to pgrep on Linux.
    try:
        import psutil

        n = 0
        for p in psutil.process_iter(["cmdline"]):
            cmd = p.info.get("cmdline") or []
            if not cmd:
                continue
            joined = " ".join(cmd)
            if "docker" in cmd[0] and needle_exec in cmd and needle_ctr in joined:
                n += 1
        return n
    except Exception:
        pass
    try:
        r = subprocess.run(
            ["pgrep", "-fc", f"docker exec.*{container}"],
            capture_output=True, text=True, timeout=4,
        )
        return int(r.stdout.strip() or "0")
    except Exception:
        return None


def host_stats():
    try:
        import psutil
    except Exception:
        return None
    vm = psutil.virtual_memory()
    du = psutil.disk_usage("/")
    try:
        load = list(psutil.getloadavg())
    except (AttributeError, OSError):
        load = None
    return {
        "cpu_percent": psutil.cpu_percent(interval=0.3),
        "cpu_count": psutil.cpu_count(),
        "load_avg": load,
        "mem_percent": vm.percent,
        "mem_used_gb": round(vm.used / 1e9, 2),
        "mem_total_gb": round(vm.total / 1e9, 2),
        "disk_percent": du.percent,
        "disk_used_gb": round(du.used / 1e9, 1),
        "disk_total_gb": round(du.total / 1e9, 1),
    }


def container_stats(container):
    if not shutil.which("docker"):
        return None
    fmt = "{{.CPUPerc}}|{{.MemUsage}}|{{.MemPerc}}|{{.PIDs}}"
    try:
        r = subprocess.run(
            ["docker", "stats", "--no-stream", "--format", fmt, container],
            capture_output=True, text=True, timeout=8,
        )
    except Exception:
        return None
    if r.returncode != 0 or not r.stdout.strip():
        return {"name": container, "running": False}
    parts = (r.stdout.strip().split("|") + ["", "", "", ""])[:4]
    return {
        "name": container, "running": True,
        "cpu_perc": parts[0], "mem_usage": parts[1],
        "mem_perc": parts[2], "pids": parts[3],
    }


def snapshot(db_path, container, cap):
    return {
        "ts": datetime.now(timezone.utc).isoformat(),
        "online_now": online_users(db_path),
        "terminals": {"active": active_terminals(container), "max": cap},
        "host": host_stats(),
        "container": container_stats(container),
    }


# ── Rendering ─────────────────────────────────────────────────────────────────
def render(snap):
    L = []
    L.append(_c(BOLD, "  L.A.D monitor") + _c(DIM, f"   {datetime.now().strftime('%H:%M:%S')}"))
    L.append("")

    online = snap["online_now"]
    online_str = "n/a (DB unreadable)" if online is None else str(online)
    L.append(f"  Users online (5 min)   {_c(BOLD, online_str)}")

    term = snap["terminals"]
    a, mx = term["active"], term["max"]
    if a is None:
        tcolor, note = DIM, "n/a"
    elif a >= mx:
        tcolor, note = RED, "AT CAPACITY — new terminals refused"
    elif a >= mx * 0.7:
        tcolor, note = AMBER, "approaching cap"
    else:
        tcolor, note = GREEN, ""
    tval = f"{a}/{mx}" if a is not None else f"?/{mx}"
    L.append(f"  Active terminals       {_c(tcolor, _c(BOLD, tval))}   {_c(DIM, note)}")
    L.append("")

    h = snap["host"]
    if h:
        for label, pct, detail in (
            ("CPU ", h["cpu_percent"], ""),
            ("Mem ", h["mem_percent"], f"{h['mem_used_gb']}/{h['mem_total_gb']} GB"),
            ("Disk", h["disk_percent"], f"{h['disk_used_gb']}/{h['disk_total_gb']} GB"),
        ):
            pct_str = _c(_level_color(pct), f"{pct:.0f}%".rjust(4))
            tail = f"   {_c(DIM, detail)}" if detail else ""
            L.append(f"  {label}  {_bar(pct)}  {pct_str}{tail}")
        if h.get("load_avg"):
            la = " · ".join("—" if n is None else f"{n:.2f}" for n in h["load_avg"])
            cores = h["cpu_count"]
            L.append("  " + _c(DIM, f"load {la} over {cores} cores"))
    else:
        L.append(_c(AMBER, "  host stats unavailable — pip install psutil"))
    L.append("")

    ctr = snap["container"]
    if ctr is None:
        L.append(_c(DIM, "  ROS container: docker not found"))
    elif not ctr.get("running"):
        L.append(f"  ROS container: {_c(RED, 'not running')}")
    else:
        L.append(_c(DIM, f"  ROS container: CPU {ctr['cpu_perc']} · mem {ctr['mem_usage']} · {ctr['pids']} pids"))
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser(description="L.A.D companion monitor (active users + machine load).")
    ap.add_argument("--watch", type=float, metavar="SECS", help="refresh every SECS seconds")
    ap.add_argument("--db", default=str(DEFAULT_DB), help="path to db.sqlite3")
    ap.add_argument("--container", default=DEFAULT_CONTAINER, help="ROS container name")
    ap.add_argument("--cap", type=int, default=DEFAULT_CAP, help="terminal cap to compare against")
    ap.add_argument("--json", action="store_true", help="print one JSON snapshot and exit")
    args = ap.parse_args()

    if args.json:
        print(json.dumps(snapshot(args.db, args.container, args.cap), indent=2))
        return

    if not args.watch:
        print(render(snapshot(args.db, args.container, args.cap)))
        return

    try:
        while True:
            snap = snapshot(args.db, args.container, args.cap)
            sys.stdout.write("\x1b[2J\x1b[H")  # clear + home
            sys.stdout.write(render(snap) + "\n")
            sys.stdout.write(_c(DIM, f"\n  refresh {args.watch}s · Ctrl-C to quit\n"))
            sys.stdout.flush()
            time.sleep(max(0.5, args.watch))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
