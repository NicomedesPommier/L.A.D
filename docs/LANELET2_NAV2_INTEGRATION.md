# Lanelet2 + Nav2 + ONNX Integration — Step-by-Step

Living plan for moving L.A.D's maps to **Lanelet2**, adding map-based **routing**
and **Nav2 path planning**, and preparing **onnxruntime** for learned perception.
Written so a human or another agent can pick up any phase cold. Update the
status boxes and the *Log* at the bottom as work lands.

Started: 2026-10-28.

---

## 1. Decisions (agreed with the project owner, 2026-10-28)

| Topic | Decision |
|---|---|
| Map format | **Lanelet2** `.osm` is the single source of truth for road maps. |
| Editor | **Rework the browser road editor**: students keep drawing roads; road ends snap to **junction nodes**; the editor *generates* lanelets (incl. turning lanelets inside junctions) and saves `.osm`. The old PathPhalt-style editor is temporary. |
| First reference map | **Quanser SDCS city**, generated from `SDCSRoadMap` (matches the `sdcs_cityscape.png` floor and the SDCS Roadmap block). |
| Map storage | **Shared read-only library** at `/maps` in the ROS container **+ per-canvas maps** in `/workspaces/<user>/<canvas>/maps/`. |
| Nav2 | Install now; path-planning blocks come later on top of the existing mapless `nav2_browser_sim` stack. |
| ML runtime | **onnxruntime (CPU)** in the image now. PyTorch is for training only (not in the image yet). |
| Not doing | Full Autoware (too heavy for the shared classroom container) — only its map format. |

---

## 2. Architecture (target)

```
Road editor (browser) ──save──▶ <canvas>/maps/<name>.osm + .yaml      /maps/*.osm (shared, ro)
                                          │                                   │
                                          └──────────────┬────────────────────┘
                                         lanelet2_map_server  (lad_maps pkg, Python)
              ┌────────────────────────────┬─────────────┴─────────────┬──────────────────────────┐
              ▼                            ▼                           ▼                          ▼
 <ns>/lanelet_map/markers     route A→B (lanelet2.routing)     <ns>/map  OccupancyGrid     <ns>/route_info
 (MarkerArray, latched) →     → nav_msgs/Path on               (drivable = free)          (lanelet ids, length)
 sim + RViz draw the map        <ns>/planned_path                     │
                                     │                          Nav2 (Smac Hybrid-A*, RPP)
                       existing Pure Pursuit / Stanley          + costmap obstacles from /scan
                       follower blocks (unchanged)
```

Key point: **Lanelet2 and Nav2 don't connect natively.** Lanelet2 answers
"which lanes take me A→B"; Nav2 plans on an occupancy grid. The map server
bridges them by rasterising the drivable area into a grid for Nav2.

---

## 3. Conventions (read before writing any code)

### Frames & units
- Metres everywhere. **`map` == `odom` == sim world**: `x = sim_x`, `y = -sim_z`,
  yaw about +Z. This is what the browser sim publishes on `<ns>/odom`
  (`OdomPathPublisher.jsx`) and what `nav2_sim_bridge` assumes (identity `map→odom`).
- Lanelet2 stores lat/lon, so every map has a **projector + origin**, recorded in
  its sidecar YAML. Writer and loader **must** use the same ones.
  The SDCS map uses `LocalCartesianProjector` (falls back to `UtmProjector` if
  missing) with origin `lat 0, lon 0`.

### Map files
Each map is a pair:
```
sdcs_city.osm    # Lanelet2 map
sdcs_city.yaml   # metadata: osm, projector, origin{lat,lon}, frame_id, traffic, lane_width, source
```
- Shared library: repo `qcar_docker/maps/` → mounted read-only at **`/maps`**
  (`qcar_docker/docker-compose.yml`). Add/replace maps without rebuilding the image.
- Per-canvas: `/workspaces/<user>/<canvas-uuid>/maps/<name>.{osm,yaml}`.

### Lanelet conventions (generated maps)
- Right-hand traffic. One lanelet per driving direction; `subtype=road`,
  `location=urban`, `one_way=yes`, `participant:vehicle=yes`.
- **Connectivity = shared boundary Point objects.** Lanelet2 decides
  "B follows A" when A's left/right bound end points *are* B's start points
  (same Point ids, not just same coordinates). Generators must reuse one Point
  pair per junction/node. This is the #1 thing that silently breaks routing.
- Lane width: SDCS = **0.27 m** (Quanser inner/outer lane radius difference).
- Custom tags allowed: `sdcs_from`/`sdcs_to` on SDCS lanelets (roadmap node ids),
  `sdcs_node` on junction points — lets blocks accept "go to node 10".

### ROS topics (per workspace namespace `<ns>` = `/ws_<canvas_id_with_underscores>`)
| Topic | Type | QoS | Producer |
|---|---|---|---|
| `<ns>/odom` | `nav_msgs/Odometry` | default | browser sim |
| `<ns>/goal_pose` | `geometry_msgs/PoseStamped` | default | sim click / block |
| `<ns>/planned_path` | `nav_msgs/Path` | **TRANSIENT_LOCAL, RELIABLE** | map server / followers |
| `<ns>/lanelet_map/markers` | `visualization_msgs/MarkerArray` | **TRANSIENT_LOCAL** | map server |
| `<ns>/map` | `nav_msgs/OccupancyGrid` | **TRANSIENT_LOCAL** | map server (Phase 4) |

Latched (TRANSIENT_LOCAL) matters: rosbridge subscribes late; a VOLATILE
publisher gives "incompatible QoS / no messages" (see `path_follower.js`).
Generated student nodes use **workspace-prefixed absolute topics** via
`enforceWorkspace()` (`ros2-helpers/utils.js`); `ROS_NAMESPACE` is NOT honoured
by rclpy, so don't rely on it.

### Generated nodes
Every RosFlow code generator lives in its own file in
`AVEDU/avedu/src/components/blocks/ros2-helpers/` and must register the
**live-params hook** (`LIVE_PARAMS_HELPER_PY` + `liveParamsInitPy`, `utils.js`)
so the sim's Params widget can tune it while running. Declare float params with
`pyFloat()` (JS prints `1.0` as `1` → ROS types it INTEGER).

---

## 4. Phases

### Phase 0 — Image: Lanelet2, Nav2, onnxruntime  `[x] edited  [x] verified`
Verified 2026-10-28 in the rebuilt image: numpy 1.26.4 (pin held — onnxruntime
needed ≥1.21.6, so pip moved 1.21 → 1.26, still < 2), onnxruntime 1.23.2 (CPU),
cv2 4.5.4 + cv_bridge import OK, `LocalCartesianProjector` available, 30 `nav2_*`
packages incl. `nav2_smac_planner` and `nav2_regulated_pure_pursuit_controller`.
Files: `qcar_docker/Dockerfile`, `qcar_docker/docker-compose.yml`.

1. Dockerfile adds a layer after the base apt layer:
   `ros-humble-lanelet2`, `-lanelet2-python`, `-lanelet2-projection`,
   `-nav2-smac-planner`, `-nav2-regulated-pure-pursuit-controller`
   (`ros-humble-navigation2` + `nav2-bringup` were already listed but the old
   image predated them — it had **no Nav2 at all**).
2. `pip3 install "numpy<2" onnxruntime` — **keep the `numpy<2` pin**: Humble's
   `cv_bridge`/OpenCV 4.5 break on numpy 2, and onnxruntime pulls numpy 2 otherwise.
3. Compose mounts `./maps:/maps:ro`.
4. Rebuild + recreate (kills open terminals/nodes; `/workspaces` volume survives):
   ```bash
   cd qcar_docker
   docker compose build ros
   docker compose up -d ros          # recreates qcar_docker-ros-1
   ```
5. Verify:
   ```bash
   docker exec qcar_docker-ros-1 bash -lc '
     python3 -c "import lanelet2, onnxruntime, numpy, cv2; print(numpy.__version__, onnxruntime.__version__)"
     ls /opt/ros/humble/share | grep -E "nav2_(bringup|smac_planner|regulated_pure_pursuit_controller)"
     ls /maps'
   ```
   Expect numpy 1.x, onnxruntime 1.2x, the three nav2 packages, and the map files.

**TODO (deploy parity):** `docker-compose.server.yml` and `k8s/` don't mount
`/maps` yet and use their own image build — add the volume / bake maps in before
using Lanelet2 features there.

### Phase 1 — SDCS reference map  `[x] generator  [x] generated + validated`
Result (2026-10-28): `qcar_docker/maps/sdcs_city.osm` (+ `.yaml`) — 42 lanelets,
0 routing errors, 0 dead ends, 0 unreachable entries; Lanelet2 route lengths
match Quanser's A* to < 0.1 % (10→4 4.54 m, 4→20 6.38 m, 20→10 6.82 m,
0→23 10.07 m, 11→5 3.42 m). Easiest way to (re)generate without touching the
shared container — a throwaway container from the image:
```bash
MSYS_NO_PATHCONV=1 docker run --rm --entrypoint bash \
  -v "$PWD/qcar_docker/maps:/out" -v "$PWD/Quanser/libraries/python:/quanser:ro" \
  qcar_docker-ros -lc 'source /opt/ros/humble/setup.bash &&
    python3 /out/tools/sdcs_to_lanelet2.py --quanser /quanser --out /out/sdcs_city.osm'
```
Files: `qcar_docker/maps/tools/sdcs_to_lanelet2.py` → `qcar_docker/maps/sdcs_city.{osm,yaml}`.

How it works: imports Quanser's `SDCSRoadMap` (`Quanser/libraries/python/hal/products/mats.py`,
24 nodes / 42 directed edges, right-hand). Each edge → one lanelet whose bounds
are the SCSPath waypoints offset ±0.135 m; each roadmap node owns one shared
(left, right) Point pair → connectivity for free. Shifted by `ROADMAP_CENTER`
(0.135, 1.706) — **must match** `ROADMAP_CENTER_X/Y` in `sdcs_roadmap.js`.

Run (inside the container; the Quanser lib isn't in the image, so copy it):
```bash
docker cp Quanser/libraries/python qcar_docker-ros-1:/tmp/quanser
docker cp qcar_docker/maps/tools/sdcs_to_lanelet2.py qcar_docker-ros-1:/tmp/
docker exec qcar_docker-ros-1 bash -lc \
  'python3 /tmp/sdcs_to_lanelet2.py --quanser /tmp/quanser --out /tmp/sdcs_city.osm'
docker cp qcar_docker-ros-1:/tmp/sdcs_city.osm  qcar_docker/maps/
docker cp qcar_docker-ros-1:/tmp/sdcs_city.yaml qcar_docker/maps/
```
(`/maps` is read-only in the container — write to `/tmp`, copy out to the repo.)

Acceptance (printed by the script's `validate()`): 42 lanelets, 0 routing
errors, 0 dead ends, 0 unreachable entries, and Lanelet2 route lengths within
5 % of Quanser's own A* for the sample node pairs.

### Phase 2 — `lad_maps` package: open a map + route A→B  `[x] server  [x] blocks  [x] sim viz + click goal  [ ] map list API / picker  [ ] browser drive test`
The "node that opens maps and tells you where to go".

**Status (2026-10-28) — what exists now:**
- `qcar_docker/qcar/rosws/src/lad_maps/` — `map_io.py` (YAML → projector → load
  + routing graph), `routing.py` (pure functions: `match_lanelet`, `plan_route`,
  `route_polyline`, `lanelets_ending_at`), `lanelet2_map_server.py` (node),
  `launch/map_server.launch.py`. Baked into the image by the existing
  `COPY qcar/rosws/src/` + colcon step.
- Goal inputs: `<ns>/goal_pose` (PoseStamped), `<ns>/goal_node` (String, matched
  against lanelet tag `goal_tag`, default `sdcs_to`), service
  `~/plan_route` (`nav_msgs/GetPlan`, empty start = car pose).
- Lane matching: the **car's start** pose is strict (must face along the lane);
  **goals** use heading only as a preference and fall back to the nearest lane,
  because a ROS 2 `PoseStamped` defaults to the identity quaternion (= facing +x).
- Same-lanelet goal behind the car → routes around the block via successors.
- Blocks (palette **NAV**): **Lanelet2 Map** (`laneletMap`, generator
  `ros2-helpers/lanelet_map.js` — thin wrapper that runs
  `Lanelet2MapServer(defaults=…)` with the canvas namespace) and **Go To**
  (`routeGoal`, `ros2-helpers/route_goal.js` — sends node id or x/y/yaw, retries
  every 1 s until `<ns>/route_info` says ok; goal is a live param → re-route from
  the Params widget). `SignalNode` gained a `select` field type for it.
- Sim: `LaneletMapViz.jsx` draws `<ns>/lanelet_map/markers`; **🎯 Set Goal** pill
  in the MapRunner dock → `GoalPicker.jsx` publishes `<ns>/goal_pose` (no
  orientation) on click. Overlays live in `DebugLayer.jsx`, which `FrontCamera`
  hides during its off-screen render — **overlays never appear in the published
  camera images** (the orange planned path used to). Wrap any new overlay in it.
- Pure Pursuit / SDCS follower blocks already default to `/planned_path`
  (workspace-prefixed) → they drive the route with no changes.

**Integration test (throwaway container, fake car on the lane leaving SDCS node 10):**
markers 3808 bound pts / 168 chevron pts; Go To node 4 → 4.40 m, 90 poses;
live `goal_node=20` → re-route 10.78 m over 4 lanelets; identity-quaternion goal
→ 4.27 m; `plan_route` service 4.27 m; off-road goal → `ok:false` with reason,
no path published. Scripts: see Log.

**Remaining in Phase 2:**
- Backend `GET /api/workspace/maps/` (shared `/maps/*.yaml` + `<canvas>/maps/*.yaml`)
  and turn the block's map field into a dropdown.
- Browser end-to-end: SDCS Cityscape floor + Lanelet2 Map + Go To + Pure Pursuit
  → car drives the route; confirm markers align with the floor image.

Original design notes:

New ROS 2 Python package `qcar_docker/qcar/rosws/src/lad_maps/` (built into the
image by the existing `COPY qcar/rosws/src/` + colcon step). Dev loop without a
rebuild: `docker cp` the package into `/ros2_ws/src/` and `colcon build --packages-select lad_maps`.

`lanelet2_map_server` node:
1. Params: `map_yaml` (path to sidecar; resolves `/maps/<x>.yaml` or a canvas
   path), `sim_ns` (e.g. `/ws_<id>`), `lane_snap_heading_deg` (default 60).
2. Load: read YAML → projector + origin → `lanelet2.io.load(osm, projector)`;
   build `traffic_rules` (Germany/Vehicle) + `RoutingGraph`; log
   `graph.checkValidity()` errors.
3. Publish `<ns>/lanelet_map/markers` (latched): left/right bounds as LINE_LISTs,
   centerlines dashed, lanelet ids as TEXT (toggle).
4. Routing: subscribe `<ns>/odom` (start) and `<ns>/goal_pose` (goal).
   Match each pose to a lanelet: nearest lanelets (`lanelet2.geometry.findNearest`)
   filtered by heading alignment (pose yaw vs centerline tangent within
   `lane_snap_heading_deg`) — otherwise you snap to the opposite-direction lane.
   `graph.getRoute(start_ll, goal_ll).shortestPath()` → concatenate centerlines,
   trim before the start projection and after the goal projection, resample
   ~5 cm → publish `<ns>/planned_path` (latched, frame `map`) + `<ns>/route_info`.
5. Also expose a service `~/plan_route` (start/goal poses → Path) for blocks.
6. Live params via the same on-set-parameters pattern (`map_yaml` reload allowed).

Frontend:
- **"Open Map" block** (generator, own file `ros2-helpers/lanelet_map.js`):
  picks a map (shared list from `/maps` + canvas maps), launches the server.
- **"Route To" block**: goal as SDCS node id, x/y/yaw, or "click in sim".
- Sim: render `<ns>/lanelet_map/markers` (new `LaneletMapViz.jsx`, like
  `PlannedPathViz.jsx`); click-to-set-goal publishes `<ns>/goal_pose`.
- Backend: `GET /api/workspace/maps/` listing shared + canvas maps (new view;
  ownership via canvas queryset like the other workspace actions).

Acceptance: open `sdcs_city`, click a goal in the sim → orange path appears on
the correct lane → existing Pure Pursuit/Stanley follower drives it.

### Phase 3 — Lanelet2 Map Creator + sim actors  `[x] generator  [x] builder + API  [x] editor  [x] sim roads/lights/walkers/obstacles/NPCs  [ ] browser test  [ ] legacy-map converter`
Decisions (2026-10-28): **new editor** as the main "🛣 Map Creator" tab (old
PathPhalt editor kept as "Legacy Roads"); pedestrians **per-walker loop or
trigger**; traffic lights **timed + ROS ground truth**; v1 extras: stop signs +
stop lines, speed limits, obstacles, NPC cars.

**Pipeline** — one geometry source for editor, sim and .osm:
```
LaneletEditor (project *.ladmap.json) ──laneletGen.js──▶ { spec, render, graph }
   render → LaneletRoadsView (editor + sim)    graph → NPC cars, spawn snapping
   spec  → POST build_lanelet_map → lad_maps.build_map (Lanelet2 writer + validation)
          → <canvas>/maps/<name>.{ladmap.json, osm, yaml}
```
Files (all new unless noted), `AVEDU/avedu/src/components/sim/lanelet/`:
- `laneletModel.js` — project schema (map frame!), factories, `nextJunctionName`.
- `laneletGen.js` — roads/junctions → lanes, junction connectors, stop lines,
  light/sign poses, paint; `spec` for the builder; `roadCenterline`,
  `projectOnPolyline`, `nearestLanePose`.
- `LaneletRoadsView.jsx` — asphalt strips, junction patches, paint as real-width
  ribbons (dashes 18/14 cm), stop lines.
- `MapActors.jsx` — `TrafficLights` (+ ground truth), `StopSigns`, `Pedestrians`,
  `Obstacles`, `NpcCars`, `CarModel`, `ObstacleModel`.
- `trafficLogic.js` — pure light timing shared by lights + NPCs.
- `floors.js` — floor presets (`sdcs_cityscape`) referenced by name, not embedded.
- `LaneletEditor.jsx` — the editor UI.
- Wiring: `SimulationEnvironment.jsx` (tabs), `MapRunner.jsx` + `MapSidebar.jsx`
  ("Lanelet2 maps" group via the maps API), `RunnerSimScene.jsx` (ladmap branch).
- Backend: `CanvasViewSet.lanelet_maps` (GET) and `.build_lanelet_map` (POST) in
  `LAD/lad/workspace/views.py`; client `listLaneletMaps` / `buildLaneletMap`.
- Container: `lad_maps/build_map.py` (stdin spec → .osm/.yaml/.ladmap.json + report).

**Lane conventions** — a road a→b has `lanesAB` lanes right of its centreline
(driving a→b) and `lanesBA` on the left; lane `i=0` is next to the centre.
Boundary k (0…n) is shared by the lanes on either side (Lanelet2 adjacency:
dashed = lane change allowed, the centre line between directions is solid).
Opposite-direction lanes reference the shared linestring **inverted**.
Junction connectors join every incoming lane to every outgoing lane except
U-turns, reusing the exact end Points (→ routing); `turn_direction` tag set.
Degree-2 junctions keep painted bounds (a bend); degree ≥ 3 use `virtual`
bounds + an asphalt patch. Dead ends are warnings.

**Junction geometry rules (learned the hard way — Lanelet2 refused both):**
1. Roads meeting at angle φ must stop `(W/2)/tan(φ/2) + 5 cm` from the junction
   centre, else their end cross-sections overlap and a connector's inner bound
   folds back (90° corner with a 0.1 m radius failed). `radius()` in laneletGen.
2. Hermite tangent length **per bound** from that bound's own chord: the inner
   bound of a tight turn looped when it used the centre's tangent.
Both showed up as `successor_mismatches` in the builder report — keep that check.

**Regulatory elements**: light / stop sign attach to a road end (all lanes
driving into that junction). Stop line = across those lanes' ends. Light →
`TrafficLight(head linestring at 0.25 m, stop line)`; stop sign →
`TrafficSign('de206', ref line = stop line)`; referenced by every approach lanelet.
Speed limit (m/s in the editor) → lanelet `speed_limit "<x> km/h"` (Lanelet2
parses units; a bare number means km/h). Connectors take the lower limit.
Go-To ids: lanelets carry `lad_from/lad_to` = junction **names** (J1, J2…); the
yaml says `goal_tag: lad_to` and the map server now reads it from the yaml.

**Sim actors**
- Lights: per-junction cycle, 2 phase groups by approach direction (opposite
  approaches share). Lamps are unlit `meshBasicMaterial` in fully saturated
  colours (H≈0/24/67 in OpenCV) so the HSV traffic-light detector sees them;
  r = 2.2 cm. Ground truth: `<ns>/traffic_lights` std_msgs/String JSON at 4 Hz
  `{t, lights:[{id, junction, group, state, lanelets, x, y}]}`.
- **LIDAR proxy colliders**: the LIDAR scans at ≈ 0.28 m (body origin 0.10 +
  0.18). 1:10 people (0.18 m) / cars (0.15 m) would be invisible to `/scan`, so
  walkers, NPCs and obstacles carry a 0.4 m invisible collider column.
- Walkers: kinematic bodies; `loop` = back and forth with `pause`; `trigger` =
  wait at an end until the QCar is within `triggerDistance`, cross once, re-arm
  after the car leaves. NOTE: OpenCV HOG wants ≥ 128 px tall people; a 0.18 m
  walker is ~40 px at 1 m → expect the HOG pedestrian block to miss them (good
  motivation for the Phase 5 learned detector).
- NPC cars: follow `graph` centrelines at their speed, random successor at
  junctions (seeded LCG), brake for non-green lights and stop signs (full stop
  1 s) at their lane end, keep a gap to anything ahead incl. the QCar.

**Tests (2026-10-28)**: generator on a 2-T-junction loop → 14 lanes, 20
connectors (8L/8R/4S), 4 regs; builder → Lanelet2 34 lanelets, 0 routing errors,
0 dead ends, 0 mismatches; route A→E→F = [AE, left turn, EF] with EF's
0.4 m/s limit read back by Lanelet2 traffic rules; light timing never green on
both groups. Endpoint commands verified in the shared container.

**Remaining**: browser test of editor + sim; Lanelet2 Map block map dropdown
(the build report shows the yaml path to paste meanwhile); legacy roadModel →
ladmap converter; crosswalk lanelets (`subtype=crosswalk`) for walkers;
roundabout tool (ring of one-way roads works today by drawing it).

### Phase 3b — Lanelet2 tagging, areas, parking  `[x] SDCS parking  [x] editor tools  [x] builder/server  [ ] browser test`
Spec: lanelet2_core `doc/LaneletAndAreaTagging.md` (docs.ros.org copy is bot-walled;
use the GitHub raw file).
- **Roads** carry `subtype` (road · highway · play_street · exit · bus_lane ·
  bicycle_lane · emergency_lane), `location` (urban/nonurban), `road_name`, and an
  optional `participant:<p>=yes` override (setting any disables inference). No
  participant tag by default → Lanelet2 infers who may drive. `forCars` in the
  JS graph mirrors `rules.canPass` (NPCs never enter bus/bicycle lanes).
- **Crosswalk** = lanelet `subtype=crosswalk`, `one_way=no`, across a road (+
  zebra paint). **Walkway** = `subtype=walkway`. Both are outside the vehicle
  routing graph.
- **Areas** = `type=multipolygon` with subtype parking · freespace · vegetation ·
  keepout · building · traffic_island. Spec entry `{id, outline, ring, attrs}` —
  the editor allocates the outline linestring id. Buildings get 0.35 m walls with
  a trimesh collider (LIDAR sees them); islands a 2 cm curb; vegetation bushes.
- **Parking**: `subtype=parking` + `lad_parking` (name, Go-To target "P3"),
  `lad_kind` (perpendicular/angled/parallel/lot), `lad_center`, `lad_entry`
  (road-side edge middle), `lad_yaw` (parked heading), optional `lad_lot` (the
  stall lies inside that lot). Lots carry `lad_lot` + `lad_entry` (the gate).
  Go To "P3" routes to the lane spot beside the entry — or beside the **lot
  gate** for stalls with `lad_lot` (P1–P5 on SDCS: P2's own entry is 0.85 m from
  any lane, beyond the 0.6 m snap). Driving INTO the stall is the **Park** block
  (Phase 4b). The grid marks parking areas free. Stall rings are ordered
  entry-edge first — P4/P5 had theirs on the curb side and were re-ordered.
- **SDCS map**: 7 stalls P1–P7 (3 perpendicular bay, 2 angled, 2 parallel) +
  the parking lot of the left block (entrance = open west side), measured from
  the floor image (top-hat + Hough for stall lines, connected-component
  segmentation for the lot). `maps/tools/sdcs_to_lanelet2.py`.
- **SDCS floor size**: the real mat is **4.884 × 6.205 m**. Quanser's roadmap
  coordinates are pixels of its 2400×3049 print at 0.002035 m/px (`mats.py`), and
  the mat's centre is `ROADMAP_CENTER` to 1 mm. Our `sdcs_cityscape.png` is a
  QLabs top-down render, not that print, so it was registered onto Quanser's
  print (road-mask ECC; affine and homography agree within 0.34 cm) and cropped
  to the mat rectangle. It was first drawn at an eyeballed 5 × 6 m: road overlap
  went from 0.73 to 0.90, and features were up to 24 cm off (P6/P7 by 17 cm).
- **Map server**: areas in the markers (+ stall names), in the Nav2 grid
  (parking/freespace free; building/keepout/vegetation/island lethal; only
  car-passable lanelets free), `goal_node` accepts parking names; lane matching
  skips lanelets a car may not use.
- **Builder**: validation (dead ends, unreachable, successor mismatches) only
  over car-passable lanelets — a crosswalk is not a "dead end".
- **Lesson**: `cv2.fillPoly(img, [many polygons])` fills them as ONE even-odd
  shape — overlaps become holes (a stall inside its lot; junction connectors
  crossing each other). Fill each polygon separately.

### Phase 4 — Modular driving stack + Nav2  `[x] stack (5 blocks)  [x] route annotations  [x] Nav2 grid + launch  [x] Nav2 Planner block  [ ] browser test  [ ] per-canvas Nav2 namespacing`
Decisions (2026-10-28): controllers switch by a **live `algorithm` param**;
existing all-in-one followers (Pure Pursuit / Stanley / SDCS Roadmap) **kept as
they are**; Nav2 in **both roles** (planner for student controllers + full
driver to compare); speed obeys map rules with a **selectable light source**
(sim ground truth or the student's Traffic Light Detector).

**Architecture** — every box is one block = one ROS node, all in one launch file:
```
Lanelet2 Map ──/planned_path + /route_annotations──▶ Route Tracker ──/tracking (JSON)──┐
  (or Nav2 Planner)                                                                     │
      ┌─────────────────────────────────────────────────────────────────────────────────┤
      ▼                                                                                 ▼
Steering Controller ──/steer_cmd (rad)──┐                Speed Reference ──/speed_ref──▶ Speed Controller ──/speed_cmd──┐
 pure_pursuit | stanley | pid_cte       │                 fixed | topic | map                open_loop | pid               │
                                        └──────────────▶ Vehicle Interface (ω = v·tanδ/L, stop topics, watchdog) ◀──────┘
                                                              └──▶ /cmd_vel
```
Generators (`ros2-helpers/`): `route_tracker.js`, `steering_controller.js`,
`speed_reference.js`, `speed_controller.js`, `vehicle_interface.js`,
`nav2_planner.js`; UIs in `blocks/DrivingStackNodes.jsx` (palette **Driving**)
and `blocks/Nav2PlannerNode.jsx` (palette **NAV**).

**`/tracking` contract** (Route Tracker → controllers; std_msgs/String JSON, 20 Hz):
`s, length, remaining, x, y, yaw, v, cte (+ = car LEFT of path), cte_front,
heading_error (path − car), curvature (+ = left), lookahead{x, y, x_car, y_car,
distance} (ld = max(ld_min, gain·v)), speed_limit, limits_ahead[{distance,
value}], stop{kind, distance, lanelet} | null, goal_reached`. Also
`/tracking/cte` (Float32) for plots.

**Map server additions** (`lad_maps/lanelet2_map_server.py`):
- `<ns>/route_annotations` (latched JSON) with every route: per-lanelet `s0/s1`
  + `speed_limit` (m/s, explicit tags only — Lanelet2's defaults are city
  limits) and `stops[{s, kind, lanelet, x, y}]` from the regulatory elements'
  stop lines projected onto the path.
- `<ns>/map` OccupancyGrid (latched): lanes 0, a `grid_shoulder` (0.12 m) band
  70, rest 100. `route_goals:=false` serves only the map (use with Nav2 Planner
  so only one node publishes `/planned_path`).

**Nav2 on Lanelet2** — `ros2 launch qcar_bringup nav2_lanelet.launch.py sim_ns:=/ws_<id>`
wraps `nav2_browser_sim.launch.py` with `config/nav2_lanelet.yaml` (map_topic
rewritten to `<ns>/map` via `nav2_common RewrittenYaml`): static layer
(`trinary_costmap: false`), QCar footprint polygon 0.42×0.19, inflation 0.11,
**Smac Hybrid-A\* DUBIN, R_min 0.5 m**, RPP without rotate-in-place.

**Tests (2026-10-28, throwaway containers, fake kinematic car)**
- Driving stack on the 2-T-junction test map, route through a red light (red
  for 8 s), a left turn onto a 0.4 m/s street and a stop sign:

  | steering | goal | max cte | red light | stop sign | max v in 0.4 zone |
  |---|---|---|---|---|---|
  | pure_pursuit | 25.1 s | 1.0 cm | stopped 4.7 cm before, never crossed | 4.7 cm | 0.40 |
  | stanley | 25.3 s | 6.7 cm | 4.7 cm, never crossed | 4.8 cm | 0.40 |
  | pid_cte | 25.3 s | 5.0 cm | 4.7 cm, never crossed | 4.8 cm | 0.40 |
- Nav2: planner role 122 poses / 5.26 m ending 1 mm from the goal, all on
  lane/shoulder cells; driver role (NavigateToPose) **succeeded in 13.2 s**,
  13 cm from the goal, on the road.

**Lessons (each one was a failing test first)**
1. **Junctions must fit the car's turning radius.** Setback ≥
   `(R_min + W/4)·tan(θ/2)` per road pair (θ = deflection), R_min =
   `project.minTurnRadius` (default 0.6 m; editable in the Map Creator). Too-tight
   junctions → Smac "no path"; followers only made it by cutting corners.
2. **Hermite tangent = 2·tan(θ/4)/sin(θ/2) × chord** follows a circular arc;
   a flat 1.1× made right turns 0.46 m. Now ≥ 0.56 m on the test map.
3. **"Starting point in lethal space"**: road edges are not walls — the
   shoulder band + non-trinary static layer fixed it (a 0.19 m car in a 0.27 m
   lane has 4 cm per side).
4. **Nav2's default behaviour trees reference `spin`** — the plugin must stay
   registered or bt_navigator won't activate (the controller never spins).
5. **PID speed control on the ideal sim car overshoots** limits (measured speed
   lags): anti-windup + a `cap_at_ref` governor (default on) + braking *before*
   lower limits (`limits_ahead`).
6. **SIGTERM races rclpy** in Humble (RCLError / InvalidHandle instead of
   ExternalShutdownException): generated mains swallow exceptions only when
   `rclpy.ok()` is already False.

**Known limitations / next**
- Nav2's topics/actions are global (`/nav2_odom`, `/cmd_vel`,
  `/navigate_to_pose`…): **one Nav2 stack per container**. Namespacing Nav2 per
  canvas is the next step for classes.
- The occupancy grid has no direction: Nav2 may plan in the oncoming lane
  (Lanelet2 routes never do) — a good lesson, but say so.
- Nav2 recovery behaviours (backup) can move the car off-lane after failures.
- Browser test of the full stack still pending.

### Phase 4b — Parking manoeuvres + reverse driving  `[x] Nav2 Parking planner  [x] stack reverse  [x] Park block  [ ] browser test`
- **Nav2 `Parking` planner** (`nav2_lanelet.yaml`, next to `GridBased`):
  SmacPlannerHybrid with `motion_model_for_search: REEDS_SHEPP` (forward +
  reverse), min turning radius 0.5, `reverse_penalty` 1.3, tolerance 0.05.
- **Reverse convention** in `/planned_path`: a pose whose heading points
  *against* the path tangent is driven in reverse (what Smac emits). The Route
  Tracker splits the path at **cusps** (direction changes), never looks ahead
  past the next cusp, computes errors in the *travel* frame (yaw + π when
  reversing) and publishes `direction` (±1) and `cusp.distance` in `/tracking`.
  Steering mirrors δ when reversing; Speed Reference stops at each cusp, uses
  `reverse_speed` (0.15) and `creep_speed` (0.04) for the last centimetres and
  signs its output; Speed Controller (`allow_reverse`) resets the integrator on
  a sign change and never commands against the reference sign.
  Goal tolerance is now 0.05 m (was looser) — regenerate stack nodes.
- **Park block** (`parkCar`, `ros2-helpers/park.js`): Go To "P3" → (lane route
  to the stall/lot gate) → arrival (`goal_reached` and stopped) →
  `ComputePathToPose(planner_id=Parking)` to the stall centre → `/planned_path`
  (+ empty `/route_annotations` so lane speed limits/stop lines don't apply) →
  `/parking/status`. `/park "P3"` parks from where the car is.
  **Live params `spot` + `park`** (ROS Params widget / `ros2 param set /park …`):
  `spot:=P3` then `park:=true` → the node publishes the Go To itself (case-
  insensitive; waits for the map's spots if set at launch); changing `spot`
  while `park` is true re-parks in the new stall; `park:=false` cancels. Style (live):
  auto (perpendicular → back in, angled → nose in), nose_in, back_in.
  **Needs Nav2 running** — otherwise it says so on `/parking/status`.
  **Correction passes** (`max_passes` 3, `pos_tol` 0.05 m, `yaw_tol_deg` 12):
  off-centre → replan from where it stopped; centred but crooked in a
  perpendicular/angled stall → pull out `pull_out` (0.3 m) toward the entry
  with the parked heading, then straight back in (a bare replan gives Smac a
  9 cm path needing a 0.34 m radius — nothing a car can follow). Stale
  `/tracking` (old path length) is ignored when a new leg starts.
- **Route Tracker fixes found by parking**: (1) a passed cusp is a floor for
  the projection — the reverse stretch of a parallel manoeuvre lies on top of
  the forward one, and projecting back onto it made the car oscillate at the
  cusp forever; (2) near the end / a cusp the lookahead continues along the
  final tangent instead of stopping at the last point, so pure pursuit arrives
  aligned (it used to cut the last curve: 14° crooked).
- Tests (throwaway container, fake car with reverse, all 7 SDCS stalls, corrected
  floor): P1–P5 end ≤ 2.9 cm from the centre and ≤ 12° off (P1 is the 12°; the rest
  ≤ 5°) in 1–2 manoeuvres; parallel P6/P7 end ≈ 5 cm and ≤ 7° off in 3. No lethal
  cell crossed. Browser test still pending.
- Nav2 lifecycle bring-up can time out on a loaded machine
  (`change_state (timeout)`) → nothing plans; just relaunch.
- **`sim_ns`**: must be the browser's namespace, `/ws_<canvas id with
  underscores>`. A bare canvas id used to crash `nav2_sim_bridge`
  (`InvalidTopicNameException`, dashes): no TF → "frame odom does not exist" →
  Nav2 never activates → "Nav2 rejected". `qcar_bringup/sim_ns.py` now turns a
  bare id into the namespace, and the bridge warns while no odometry arrives.
- **rclpy logger gotcha**: one call site must keep one severity —
  `(log.warn if w else log.info)(text)` raises "Logger severity cannot be
  changed between calls" on the first warning. The Park node crashed exactly
  when Nav2 wasn't up yet. Use separate `warning(...)` / `info(...)` lines.

### Phase 5 — Learned perception (onnxruntime)  `[ ]`
1. Lane-detection block gains `method` values `birdseye` (classical, IPM + sliding
   window + poly fit) and `onnx` (model path param). Same outputs as today
   (`<ns>/lane_center` Float32 offset, `<ns>/lane_detection/image/compressed`).
2. Candidate pretrained models: TwinLiteNet (lightweight drivable + lane seg),
   YOLOP (adds object detection, heavier). Expect a sim-vs-real domain gap.
3. **Sim auto-labelling**: the sim knows lane geometry → render a lane mask next
   to every camera frame → dataset export → fine-tune in PyTorch → export ONNX →
   load in the `onnx` method. (AI unit material.)

---

## 5. Gotchas (learned the hard way)
- **Git Bash path mangling**: `docker exec … /tmp/x` from Git Bash becomes a
  Windows path. Prefix commands with `MSYS_NO_PATHCONV=1`.
- **Lanelet2 connectivity is by Point identity**, not coordinates.
- **numpy < 2** in the image (see Phase 0).
- **Latched QoS** for map/path topics (rosbridge late joiners).
- **Projector/origin must match** between writer and loader — always go through the YAML.
- The SDCS block (`sdcs_roadmap.js`) and the SDCS map generator share the
  `ROADMAP_CENTER` offset; change both or neither.
- Image rebuild restarts the **shared** container — schedule when no students are connected.
  Test new image work in a **throwaway container** (`docker run --rm --entrypoint bash qcar_docker-ros …`)
  instead; only `docker compose up -d ros` touches the shared one.
- **ROS 2 default quaternion is (0,0,0,1)** — a "pose without orientation" still
  says "facing +x". Treat goal headings as a preference (see `match_lanelet(strict=False)`).
- In a fresh throwaway container the **`ros2` CLI daemon** may not see nodes
  (`Node not found`, `echo` gets nothing) while rclpy nodes talk fine — test with
  rclpy scripts (or `--no-daemon`).
- Lanelet2 Python: `AttributeMap(other_attribute_map)` is not supported — build
  each from a plain dict.
- **Map paths**: `/maps` is only the shared read-only library; Map Creator maps
  live in `<canvas>/maps/`. `map_io.resolve_map_yaml` lets `map_yaml` be just a
  name (`my_city`) or even a wrong-folder path (`/maps/my_city.yaml`): it tries
  the path, then `/workspaces/*/<canvas id from sim_ns>/maps/`, `./maps/`, `/maps/`,
  and the error lists every place it looked (first real-use bug, 2026-10-28).
- rclpy message fields are type-checked: `ColorRGBA(r=1)` raises
  "must be of type 'float'" — cast with `float()` (bit the `show_lanelet_ids` path).
- `lad_maps` is installed by a plain (non-symlink) colcon build, so editing
  `/ros2_ws/src` in the container does nothing. Hot-fix = `docker cp` the file to
  `/ros2_ws/install/lad_maps/lib/python3.10/site-packages/lad_maps/`, and rebuild
  the image so the fix survives the next container recreate.
- Overlays in the sim must go inside `<DebugLayer>` or they show up in the car's
  camera feeds and confuse perception.

## 6. Open questions
- Junction turn rules in the editor: allow all turns by default, or let
  students mark forbidden turns (e.g. no U-turns)? *(proposed: all except U-turns)*
- Traffic lights / stop lines as Lanelet2 regulatory elements: Phase 3 or later?
- Should the sim floor image stay for SDCS, or be fully replaced by rendering
  lanelets?

## 7. Log
- 2026-10-28 — Plan agreed. Dockerfile + compose updated (Phase 0), image rebuild
  started. SDCS generator written (Phase 1).
- 2026-10-28 — Phase 0 verified. Phase 1 done (`sdcs_city.osm` validated).
  Phase 2: `lad_maps` package, Lanelet2 Map + Go To blocks, sim map overlay,
  🎯 Set Goal, DebugLayer (overlays hidden from car cameras). Integration-tested
  in a throwaway container. Image rebuilt with `lad_maps`; shared container
  recreated. Next: maps list API + map dropdown, browser drive test, then Phase 3
  (editor) or Phase 4 (Nav2 + Smac).
- 2026-10-28 — Phase 3 built: Lanelet2 Map Creator (new tab), laneletGen,
  lad_maps.build_map + maps API, sim roads/lights (+ground truth)/stop signs/
  walkers/obstacles/NPC cars. Found + fixed two junction-geometry bugs via the
  builder's successor check. lad_maps hot-patched; image rebuild pending.
- 2026-10-29 — Phase 3b: Lanelet2 tagging in the Map Creator (road subtypes,
  participants, crosswalks, walkways, areas, parking stalls), SDCS parking P1–P7
  + lot, map-server areas/parking goals, fillPoly overlap fix.
- 2026-10-29 — Phase 4b: "Nav2 planner_server not available" = Nav2 not
  launched (the Nav2 Planner/Park blocks only *call* Nav2). Parking manoeuvres:
  Reeds-Shepp `Parking` planner, reverse driving through the whole stack, Park
  block, lot-gate routing; P4/P5 stall rings re-ordered. Hot-patched + image
  rebuilt.
- 2026-10-30 — First real Park use: Nav2 launched with a bare canvas id, bridge
  crashed, Park got "rejected". sim_ns normalised, no-odometry warning, Park
  messages now print the exact launch command.
- 2026-10-30 — SDCS floor corrected to its real size (4.884 × 6.205 m) and
  registered to Quanser's print; stalls/lot re-derived, map regenerated.
- 2026-10-28 — Phase 4: modular driving stack (Route Tracker, Steering /
  Speed Reference / Speed Controller / Vehicle Interface blocks), route
  annotations, Nav2 on Lanelet2 (grid + shoulder, nav2_lanelet launch/yaml, Smac
  Hybrid, Nav2 Planner block). Closed-loop tests for all three steering laws
  and both Nav2 roles pass. Junction sizing now respects the car's turning radius.
- 2026-10-28 — First real use: the Lanelet2 Map block crashed with
  "Show lanelet ids" on (int colour → ColorRGBA). Fixed in `_publish_markers`,
  hot-patched into the running container, image rebuilt.
