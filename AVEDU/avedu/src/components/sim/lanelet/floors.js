// Floor backdrops a LAD map can use (project.floor). Presets are referenced by
// name instead of embedding the image, so saved maps stay small.
import cityscapeImg from '../assets/sdcs_cityscape.png';
import { SDCS_FLOOR } from '../../../config/sdcsMat';

export const FLOOR_PRESETS = {
  sdcs_cityscape: { label: 'SDCS Cityscape', url: cityscapeImg, width: SDCS_FLOOR.width, height: SDCS_FLOOR.height },
};

/** project.floor → { url, width, height } | null */
export function resolveFloor(floor) {
  if (!floor) return null;
  if (floor.preset && FLOOR_PRESETS[floor.preset]) return FLOOR_PRESETS[floor.preset];
  if (floor.imageData) return { url: floor.imageData, width: floor.width || 10, height: floor.height || 10 };
  return null;
}
