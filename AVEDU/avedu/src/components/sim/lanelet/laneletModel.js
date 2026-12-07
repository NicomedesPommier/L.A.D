// =============================================================================
// FILE: src/components/sim/lanelet/laneletModel.js
// Data model of the Lanelet2 map editor ("LAD map project", *.ladmap.json).
//
// The project is what students edit. laneletGen.js turns it into lanelets
// (lanes + junction connectors + regulatory elements) — the same generated
// geometry is drawn by the editor and the simulator and written to the .osm
// (via the lad_maps builder in the ROS container), so all three always agree.
//
// FRAME: everything is stored in the MAP frame — metres, x = sim_x,
// y = -sim_z (same as /odom, Nav2 "map", and the Lanelet2 .osm).
// Use toSim()/fromSim() at the Three.js boundary only.
//
// Project shape (version 'lad-map/1'):
//   junctions:   [{ id, name, x, y, radius?: number|null }]      name "J3" = Go To target; radius null = auto
//   roads:       [{ id, a, b, via: [{x, y}], lanesAB, lanesBA,     a/b = junction ids
//                   laneWidth, speedLimit?: m/s|null, name? }]
//   lights:      [{ id, road, end: 'a'|'b' }]                    approach INTO junction `end`
//   lightTiming: { [junctionId]: { green, yellow, allRed } }      seconds
//   stopSigns:   [{ id, road, end: 'a'|'b' }]
//   pedestrians: [{ id, path: [{x, y}], speed, pause,
//                   mode: 'loop'|'trigger', triggerDistance }]
//   obstacles:   [{ id, kind: 'cone'|'box'|'parkedCar'|'wall', x, y, yaw }]
//   npcCars:     [{ id, x, y, speed }]        snapped to the nearest lane at load; speed m/s
//   crosswalks:  [{ id, road, t, width }]          t = 0…1 along the road; lanelet subtype=crosswalk
//   walkways:    [{ id, path: [{x, y}], width }]    lanelet subtype=walkway (pedestrians, both ways)
//   areas:       [{ id, subtype, points: [{x, y}], name?,     type=multipolygon (see AREA_SUBTYPES)
//                   stall?: { yaw, kind } }]                   parking stalls carry their parking pose
//   (roads also take: subtype, location, name, participants — see ROAD_SUBTYPES / PARTICIPANTS)
//   spawn:       { x, y, yaw } | null
//   minTurnRadius: m (optional, default DEFAULT_MIN_TURN_RADIUS) — junction sizing
//   floor:       { imageData?, width, height } | null             optional backdrop image
// =============================================================================

export const MAP_VERSION = 'lad-map/1';

// QCar-scale defaults (1:10). Lane width matches the SDCS map (Quanser lanes).
export const DEFAULT_LANE_WIDTH = 0.27;   // m
export const DEFAULT_SPEED = null;        // m/s, null = no limit tag
export const DEFAULT_LIGHT_TIMING = { green: 8, yellow: 2, allRed: 1 };   // s
// Junctions are sized so every turn has at least this radius (m) — see
// laneletGen radius(). QCar ≈ 0.48 m; SDCS inner lanes 0.62 m.
export const DEFAULT_MIN_TURN_RADIUS = 0.6;
export const OBSTACLE_KINDS = ['cone', 'box', 'parkedCar', 'wall'];

// ── Lanelet2 tagging (lanelet2_core LaneletAndAreaTagging.md) ────────────────
// Lanelet subtypes a ROAD can have. `cars` = the QCar (a car) may drive it under
// Lanelet2's default inference; NPC cars and the vehicle routing graph follow that.
export const ROAD_SUBTYPES = [
  { value: 'road',           label: 'Road',            cars: true,  hint: 'Vehicles and bikes (city / non-urban limit)' },
  { value: 'highway',        label: 'Highway',         cars: true,  hint: 'Vehicles only' },
  { value: 'play_street',    label: 'Play street',     cars: true,  hint: 'Vehicles, bikes and pedestrians' },
  { value: 'exit',           label: 'Exit / driveway', cars: true,  hint: 'Exit of a house or garage (urban)' },
  { value: 'bus_lane',       label: 'Bus lane',        cars: false, hint: 'Buses, taxis, emergency vehicles' },
  { value: 'bicycle_lane',   label: 'Bicycle lane',    cars: false, hint: 'Bikes only' },
  { value: 'emergency_lane', label: 'Emergency lane',  cars: false, hint: 'Emergency vehicles only' },
];
// Override who may use a road (`participant:<p>=yes`). Setting ANY of these turns
// Lanelet2's inference off: everyone not listed is forbidden.
export const PARTICIPANTS = [
  'vehicle', 'vehicle:car', 'vehicle:bus', 'vehicle:truck', 'vehicle:motorcycle',
  'vehicle:taxi', 'vehicle:emergency', 'pedestrian', 'bicycle',
];
// Area subtypes (type=multipolygon) and how they act in the sim / Nav2 grid.
export const AREA_SUBTYPES = [
  { value: 'parking',        label: 'Parking',        drivable: true,  hint: 'Parking lot / stalls' },
  { value: 'freespace',      label: 'Free space',     drivable: true,  hint: 'Road area without a purpose' },
  { value: 'vegetation',     label: 'Vegetation',     drivable: false, hint: 'Grass, bushes' },
  { value: 'keepout',        label: 'Keep out',       drivable: false, hint: 'No driving here' },
  { value: 'building',       label: 'Building',       drivable: false, hint: 'Solid — cameras and LIDAR see it' },
  { value: 'traffic_island', label: 'Traffic island', drivable: false, hint: 'Raised island between lanes' },
];
// A QCar-sized parking stall (car 0.42 × 0.19 m).
export const STALL_SIZE = { width: 0.3, depth: 0.5 };

let _seq = 1;
export const uid = (p) => `${p}_${Date.now().toString(36)}_${(_seq++).toString(36)}`;

export function emptyProject() {
  return {
    version: MAP_VERSION,
    junctions: [],
    roads: [],
    lights: [],
    lightTiming: {},
    stopSigns: [],
    pedestrians: [],
    obstacles: [],
    npcCars: [],
    crosswalks: [],
    walkways: [],
    areas: [],
    spawn: null,
    floor: null,
  };
}

/** `name` is what students type into the Go To block ("J3"); see nextJunctionName. */
export const makeJunction = (x, y, name) => ({ id: uid('j'), name, x, y, radius: null });

export function nextJunctionName(project) {
  const used = new Set((project.junctions || []).map((j) => j.name));
  let n = 1;
  while (used.has(`J${n}`)) n++;
  return `J${n}`;
}

export const makeRoad = (a, b, via = [], opts = {}) => ({
  id: uid('road'),
  a,
  b,
  via,
  lanesAB: opts.lanesAB ?? 1,
  lanesBA: opts.lanesBA ?? 1,
  laneWidth: opts.laneWidth ?? DEFAULT_LANE_WIDTH,
  speedLimit: opts.speedLimit ?? DEFAULT_SPEED,
});

export const makePedestrian = (path) => ({
  id: uid('ped'),
  path,
  speed: 0.12,          // m/s at 1:10 scale (≈ a brisk walk)
  pause: 2,             // s at each end
  mode: 'loop',         // 'loop' | 'trigger'
  triggerDistance: 1.0, // m — trigger mode: start crossing when the car is this close
});

export const makeObstacle = (kind, x, y, yaw = 0) => ({ id: uid('obs'), kind, x, y, yaw });

export const makeNpcCar = (x, y) => ({ id: uid('npc'), x, y, speed: 0.3 });

export const makeCrosswalk = (road, t) => ({ id: uid('cw'), road, t, width: 0.3 });
export const makeWalkway = (path) => ({ id: uid('walk'), path, width: 0.25 });
export const makeArea = (subtype, points, extra = {}) => ({ id: uid('area'), subtype, points, ...extra });

/** Next free parking name: P1, P2, … */
export function nextParkingName(project) {
  const used = new Set((project.areas || []).map((a) => a.name));
  let n = 1;
  while (used.has(`P${n}`)) n++;
  return `P${n}`;
}

/** Stall rectangle: entry edge centred at (ex, ey), extending `depth` along `yaw`. */
export function stallPoints(ex, ey, yaw, { width, depth } = STALL_SIZE) {
  const fx = Math.cos(yaw), fy = Math.sin(yaw), lx = -fy, ly = fx;
  const hw = width / 2;
  return [
    { x: ex + lx * hw, y: ey + ly * hw }, { x: ex - lx * hw, y: ey - ly * hw },          // entry edge
    { x: ex - lx * hw + fx * depth, y: ey - ly * hw + fy * depth },
    { x: ex + lx * hw + fx * depth, y: ey + ly * hw + fy * depth },
  ].map((p) => ({ x: +p.x.toFixed(3), y: +p.y.toFixed(3) }));
}

// Map frame ↔ Three.js sim frame (y-up): sim (x, h, z) = map (x, h, -y).
export const toSim = (x, y, h = 0) => [x, h, -y];
export const fromSim = (p) => ({ x: p.x, y: -p.z });

/** Normalise a loaded file (fills fields added after it was saved). */
export function normalizeProject(raw) {
  const p = { ...emptyProject(), ...(raw || {}) };
  for (const k of ['junctions', 'roads', 'lights', 'stopSigns', 'pedestrians', 'obstacles', 'npcCars',
    'crosswalks', 'walkways', 'areas']) {
    if (!Array.isArray(p[k])) p[k] = [];
  }
  if (!p.lightTiming || typeof p.lightTiming !== 'object') p.lightTiming = {};
  p.version = MAP_VERSION;
  return p;
}

export const isLadMap = (data) => data?.version === MAP_VERSION;
