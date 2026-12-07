// =============================================================
// FILE: src/components/sim/baseMaps.js
// Built-in maps available to everyone (no workspace file needed).
// MapRunner offers these at the top of its map picker and loads their
// `data` object directly (same shape MapCreator saves).
// =============================================================
import cityscapeImg from "./assets/sdcs_cityscape.png";
import { SDCS_FLOOR, SDCS_SPAWN } from "../../config/sdcsMat";

export const BASE_MAPS = [
  {
    id: "__sdcs_cityscape__",
    name: "🏙 SDCS Cityscape (built-in)",
    data: {
      version: "1.0",
      imageOriginalName: "sdcs_cityscape.png",
      imageData: cityscapeImg,
      // The real SDCS mat, centred on the origin: Quanser's 2400×3049 print scaled
      // to LAD's measured mat (config/sdcsMat.js).
      imageSize: { width: SDCS_FLOOR.width, height: SDCS_FLOOR.height },
      // Spawn on node 10 of the centred roadmap (start of the default
      // sequence 10→4→20→10) so the SDCS Roadmap node drives straight onto the
      // path. sim (x, z) = (roadmap_x - centreX, -(roadmap_y - centreY)).
      spawnPoint: { x: SDCS_SPAWN.x, z: -SDCS_SPAWN.y, yaw: SDCS_SPAWN.yaw },
      assets: [],
    },
  },
];

export function getBaseMap(id) {
  return BASE_MAPS.find((m) => m.id === id) || null;
}
