# Protecting the host while L.A.D is exposed

The app runs on a machine you also use day-to-day. A class hitting it through the
Cloudflare tunnel must never make *your* foreground work unusable. There are four
layers; apply them top-down — each is a hard ceiling that the layer above can't
breach. The first is the most important and the easiest.

> This deployment runs under **WSL2** (`microsoft-standard-WSL2`). That changes
> the best lever: cap the whole WSL2 VM from Windows, and everything inside —
> Docker, Daphne, Node — is bounded at once.

## Layer 1 — cap the whole WSL2 VM (`.wslconfig`) — do this first

A single file on the **Windows** side limits the entire Linux VM (Docker + backend
+ frontend together). Whatever you leave for Windows is guaranteed yours.

Create / edit `C:\Users\<you>\.wslconfig`:

```ini
[wsl2]
# Leave headroom for Windows. On a 24-core / 32 GB box, giving WSL ~half
# means a runaway class can never starve your desktop.
processors=12
memory=16GB
swap=8GB
```

Apply with `wsl --shutdown` (from PowerShell) then restart your WSL session.
Verify inside WSL: `nproc` and `free -h` should reflect the new caps. (The current
VM reports ~21 GB / 24 cores — set the numbers to leave Windows a comfortable slice.)

## Layer 2 — cap the ROS container (already in place, tune it)

`qcar_docker/docker-compose.yml` already sets a cgroup limit:

```yaml
deploy:
  resources:
    limits:
      cpus: "8.0"     # tune down to leave the VM headroom for the backend + you
      memory: 8G
```

This is a hard ceiling on the shared ROS container regardless of how many
students connect — load testing showed it barely touched 1/6th of this even under
the heaviest run. Lower `cpus`/`memory` if you tightened Layer 1. A pids cap
(`pids_limit: 512`) is also worth adding to bound fork bombs from terminal users.

## Layer 3 — cap the web tier (Daphne + Node) inside WSL

The container is capped but Daphne (spawning the PTYs) and the Node/React build
server are not. Two easy options:

```bash
# (a) cpulimit — throttle a process to a % of one core total.
sudo apt install cpulimit
cpulimit -e daphne -l 400 &      # cap Daphne at ~4 cores' worth

# (b) systemd slice (if systemd is enabled in WSL) — bound a group of processes.
sudo systemd-run --scope -p CPUQuota=600% -p MemoryMax=6G \
  daphne -b 0.0.0.0 -p 8000 core.asgi:application
```

A blunt fallback that always works: start the backend with `nice -n 15 daphne …`
so the kernel always prefers your foreground work when the CPU is contended.

## Layer 4 — cap concurrent terminals (app-level, the precise lever)

Each IDE terminal is a live `docker exec` shell — the heaviest per-user cost. The
backend now refuses new terminals past a configurable cap (close code `4004`,
friendly "server at capacity" message). Default **10**, verified safe against
`docs/LOAD_TESTING.md` (measured ceiling ~15–25 concurrent users; terminals
specifically had far more headroom).

Set it in `LAD/lad/.env` (or the process env):

```
MAX_CONCURRENT_TERMINALS=10
```

Raise it only after moving off `runserver` to multi-worker ASGI + Postgres (and
note the counter is per-process — multi-worker needs a shared store, same caveat
as the Channels layer). Lower it if Layer 1/2 leave the box tight.

## Watching it

Three views, increasing in scope:

- **In-app (admin), L.A.D only:** the Metrics dashboard (`/metrics`) shows a live
  "System resources" panel and an "Active terminals N/max" indicator (polls
  `/api/analytics/system/` every 5 s).
- **Terminal, L.A.D only:** `python3 scripts/monitor.py --watch 3` — a host-side
  printout (online users, active terminals, host CPU/RAM/disk, container stats)
  that works even when the backend is down. `--json` for scripting/alerts.

## Recommended baseline for a tunnel beta

1. `.wslconfig`: `processors` and `memory` at ~half the host.
2. Container: tune `cpus`/`memory` down, add `pids_limit: 512`.
3. Backend: `MAX_CONCURRENT_TERMINALS=10`; run Daphne `nice`/`cpulimit`-wrapped.
4. Keep `scripts/monitor.py --watch` open, or the admin dashboard, during class.
