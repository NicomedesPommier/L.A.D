// =============================================================
// FILE: src/config/sdcsMat.js
// The SDCS mat's size, in one place.
//
// Quanser's roadmap coordinates are pixels of its 2400×3049 cityscape print at
// 0.002035 m/px (hal/products/mats.py), i.e. 4.884 × 6.205 m. LAD's real mat
// measures 6.08048 m and 6.12974 m along its two long sides, so the whole map —
// floor, lanes, parking, spawn — is scaled uniformly by their mean / 6.205 m.
//
// Change SDCS_MAT_SCALE together with MAT_SCALE in
// qcar_docker/maps/tools/sdcs_to_lanelet2.py, then regenerate
// qcar_docker/maps/sdcs_city.osm (the Lanelet2 map the map server routes on).
// =============================================================

export const SDCS_MAT_SCALE = 0.983902;

export const SDCS_M_PER_PX = 0.002035 * SDCS_MAT_SCALE;

// Floor image size (m), centred on the sim origin.
export const SDCS_FLOOR = { width: 2400 * SDCS_M_PER_PX, height: 3049 * SDCS_M_PER_PX };

// Centre of Quanser's roadmap after scaling, subtracted so it sits on the floor.
export const SDCS_ROADMAP_CENTER = { x: 0.135 * SDCS_MAT_SCALE, y: 1.706 * SDCS_MAT_SCALE };

// One lane, marking to marking (Quanser's 0.27 m, scaled): 0.266 m.
export const SDCS_LANE_WIDTH = Math.round(0.27 * SDCS_MAT_SCALE * 1000) / 1000;

// Default start pose on roadmap node 10, map frame (x = sim x, y = −sim z).
export const SDCS_SPAWN = {
  x: Math.round(-1.42 * SDCS_MAT_SCALE * 1000) / 1000,
  y: Math.round(-2.17 * SDCS_MAT_SCALE * 1000) / 1000,
  yaw: -0.733,
};
