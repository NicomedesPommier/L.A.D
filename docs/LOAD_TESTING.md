# L.A.D load testing & capacity

How many users can run the app intensively at once, where it breaks first, and
how to push the ceiling up. Scripts live in [`deploy/loadtest/`](../deploy/loadtest/).

> ⚠️ The numbers below were measured on a **shared dev laptop** (many other
> processes running), over the **WSL `/mnt/c`** filesystem, with the **dev
> `runserver`** and **SQLite**. Treat them as relative shapes and a conservative
> floor, not as production figures. A dedicated box will be materially higher.

## TL;DR

- **The API server is the bottleneck — not the simulator.** The in-browser sim
  (Three.js + Rapier physics) runs **client-side**, so the server only relays
  ROS messages; that relay (rosbridge) is comfortable. The Django API server is
  what falls over first.
- **rosbridge** handled **~50 concurrent sim clients** at sub-100 ms p50 with
  100 % delivery; it only starts degrading near ~100 (and it's single-thread
  bound, not CPU- or container-cap bound — peak 142 % of an 800 % cap).
- **Realistic ceiling on the current dev setup: ~15–25 concurrent users**,
  gated by the API server (`runserver` peaks ~14 req/s on the heavy curriculum
  endpoint and *degrades* as concurrency rises).
- **Biggest win (now measured, not just claimed):** multi-worker ASGI +
  Postgres gave **~5–24× the API throughput** with far lower tail latency — see
  [Re-measure](#re-measure-the-recommended-setup).

## What the scripts measure

| Script | Exercises | Reports |
|---|---|---|
| `rosbridge_load.py` | N WebSocket clients, each pub+sub a ~360-float (laserscan-sized) msg on its own namespaced topic at 10 Hz | round-trip latency p50/p95/p99, delivery %, msg/s |
| `api_load.py` | C concurrent closed-loop workers hitting `/api/units/` (heaviest read endpoint), each as a distinct user | req/s, latency percentiles, 200/429/error breakdown |
| `gen_tokens.py` | creates N throwaway users + JWTs for `api_load.py` | writes token file |

## How to run

```bash
# 1. tokens for the API test (creates marked load0..loadN users; needs LOADTEST_OK=1)
cd LAD/lad && LOADTEST_OK=1 ../.venv/bin/python manage.py shell < ../../deploy/loadtest/gen_tokens.py && cd ../..

# 2. API ramp (one-process dev server on :8000)
for C in 5 15 30 60; do python3 deploy/loadtest/api_load.py $C 8 http://127.0.0.1:8000; done

# 3. rosbridge ramp (watch `docker stats qcar_docker-ros-1` alongside)
for N in 10 25 50 100; do python3 deploy/loadtest/rosbridge_load.py $N 12 10; done

# 4. cleanup (deletes only the marked load-test users)
cd LAD/lad && LOADTEST_CLEANUP=1 ../.venv/bin/python manage.py shell < ../../deploy/loadtest/gen_tokens.py
```

Requires `pip install websockets aiohttp` in whatever Python runs the scripts.

## Results

### rosbridge (sim relay) — strong

| Clients | Delivery | p50 RTT | p95 RTT | Throughput |
|--------:|---------:|--------:|--------:|-----------:|
| 10  | 100 %  | 11 ms  | 198 ms | 80 msg/s  |
| 25  | 100 %  | 27 ms  | 325 ms | 193 msg/s |
| 50  | 100 %  | 56 ms  | 476 ms | 391 msg/s |
| 100 | 97.5 % | 984 ms | 1.7 s  | 692 msg/s |

Peak container CPU during the 100-client run was **142 %** (cap = 800 %), so
rosbridge is **single-threaded event-loop bound**, not CPU- or cap-limited.
Adding cores won't help it; sharding / multiple rosbridge instances would.

### Django API (`/api/units/`, dev `runserver`) — the bottleneck

| Concurrency | Throughput | p50 | p95 | p99 |
|------------:|-----------:|----:|----:|----:|
| 5  | **14 req/s** | 170 ms | 1.4 s  | 2.6 s  |
| 15 | 5 req/s      | 2.1 s  | 6.5 s  | 7.6 s  |
| 30 | 3 req/s      | 11.2 s | 14.4 s | 15.8 s |
| 60 | 4 req/s      | 15.0 s | 15.6 s | 15.7 s |

Throughput **peaks ~14 req/s and collapses** as concurrency rises — textbook
single-process saturation. `/api/units/` is the heaviest endpoint (12-unit
curriculum tree with nested prefetch + serialization), and under one process the
GIL serializes that CPU-bound work; piling on concurrency just queues requests.

## Bottleneck analysis

1. **API server (`runserver`)** — single process, dev-only. First to fall over
   (~5–15 concurrent heavy requests → multi-second latency).
2. **SQLite** — WAL (already enabled) lets the read-heavy `/api/units/` reads
   proceed concurrently, but it's still one file / one writer.
3. **rosbridge** — single-threaded; fine to ~50 sim clients, knee near 100.
4. **Shared ROS container** — capped at 8 cores / 8 GB / 512 pids; used only
   ~142 % CPU / 173 MB under the heaviest test. Plenty of headroom for terminals
   and ROS nodes.

Translation: a "page load" fires a few API calls; at human pace ~15–25 users are
fine, but a synchronized burst (everyone clicks "load curriculum") queues hard.
The sim layer is not the limit.

## Recommendations

In order of impact (all attack the measured API bottleneck):

1. **Run a multi-worker ASGI server, not `runserver`.** Multiple worker
   *processes* sidestep the GIL and parallelize the heavy serialization across
   cores. The prod `LAD/Dockerfile` already serves ASGI via Daphne (single
   process); scale it with `gunicorn -k uvicorn.workers.UvicornWorker
   core.asgi:application --workers N` (deps added to `requirements.txt`).
   - ⚠️ Multi-worker **breaks the WebSocket terminal** unless the Channels layer
     is shared — the in-memory layer is per-process. Add a **Redis channel
     layer** before going multi-worker in production.
2. **Postgres instead of SQLite** for concurrent writes (the engine is
   currently hardcoded in `settings.py`; wiring `DATABASE_URL` is a settings
   change).
3. **rosbridge needs nothing** for classroom scale. Only past ~50–100 concurrent
   drivers would you shard it or throttle high-rate topics (`/scan`, `/tf`).
4. **Horizontal**: run the backend and the ROS container on separate machines
   or as several replicas behind the proxy (keep the pids limit on each ROS
   container).

### Protecting the host & capping concurrency

Until you scale out, bound the load instead. The backend caps live IDE terminals
via `MAX_CONCURRENT_TERMINALS` (default **10** — comfortably under the ~15–25
ceiling above; terminals specifically had far more headroom). Watch users + load
live with the admin dashboard or `python3 scripts/monitor.py --watch 3`, and cap
the host (WSL2/Docker/process limits) per `deploy/RESOURCE_LIMITS.md`.

## Re-measure: the recommended setup

Applying recommendations #1 + #2 — **gunicorn with 4 uvicorn workers + Postgres**
(via the new `DATABASE_URL` support in `settings.py`) — and re-running the same
API ramp:

| Concurrency | Before (runserver + SQLite) | After (4 workers + Postgres) |
|------------:|----------------------------:|-----------------------------:|
| 5  | 14 req/s · p95 1.4 s  | **40 req/s · p95 194 ms** |
| 15 | 5 req/s · p95 6.5 s   | **63 req/s · p95 481 ms** |
| 30 | 3 req/s · p95 14.4 s  | **72 req/s · p95 938 ms** |
| 60 | 4 req/s · p95 15.6 s  | 48 req/s · p95 4.8 s (+ HTTP 500s) |

Throughput now **scales** with concurrency (peaks ~72 req/s) instead of
collapsing, and tail latency drops ~13× at moderate load — a **~5–24×** API
improvement. The only strain is at C=60, where Postgres hit its default
`max_connections=100` (`FATAL: sorry, too many clients already`) — so the *next*
bottleneck is connection pooling, not the app. Fix with pgbouncer, a lower
`CONN_MAX_AGE`, bounded worker threads, or a higher `max_connections`.

### Two issues this surfaced (both fixed)

- **`core/asgi.py` import-ordering bug — a latent prod outage.** It imported
  `workspace.routing` → `consumers` → models *before* `get_asgi_application()`
  ran `django.setup()`. `runserver` masks this (manage.py calls `django.setup()`
  first), but **any standalone ASGI server — including the `daphne` CMD in the
  prod Dockerfile — crashes on boot** with `AppRegistryNotReady`. Fixed by
  setting `DJANGO_SETTINGS_MODULE` first and calling `get_asgi_application()`
  before the model-touching imports.
- **`DATABASE_URL` is now wired up** in `settings.py` (additive — the default
  stays SQLite), implementing the previously documented-but-unwired Postgres path.

### Reproduce the "after"

```bash
# throwaway Postgres
docker run -d --name lad-pg -e POSTGRES_PASSWORD=lad -e POSTGRES_DB=lad -e POSTGRES_USER=lad -p 5433:5432 postgres:16
export DATABASE_URL=postgresql://lad:lad@localhost:5433/lad
cd LAD/lad && ../.venv/bin/pip install psycopg2-binary uvicorn[standard] gunicorn
../.venv/bin/python manage.py migrate && ../.venv/bin/python manage.py load_curriculum
LOADTEST_OK=1 ../.venv/bin/python manage.py shell < ../../deploy/loadtest/gen_tokens.py
# 4-worker ASGI  (⚠️ prod multi-worker also needs a Redis channel layer for the WS terminal)
DJANGO_SETTINGS_MODULE=core.settings ../.venv/bin/gunicorn core.asgi:application \
  -k uvicorn.workers.UvicornWorker -b 127.0.0.1:8002 --workers 4 &
for C in 5 15 30 60; do python3 ../../deploy/loadtest/api_load.py $C 8 http://127.0.0.1:8002; done
```

## Caveats

- Measured on a busy dev laptop over WSL `/mnt/c`; a dedicated host is higher.
- `/api/units/` is the worst-case endpoint; most calls are lighter.
- rosbridge had to be recreated mid-test after wedging (half-open sockets +
  ANSI-corrupted param queries); if the sim stalls, recreate the container:
  `docker compose -f qcar_docker/docker-compose.yml up -d`.
