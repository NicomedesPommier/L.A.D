// =============================================================================
// FILE: src/components/sim/lanelet/trafficLogic.js
// Pure traffic-light timing, shared by the light models, the ground-truth
// publisher and the NPC cars (so NPCs obey exactly what the lights show).
//
// Each junction runs one cycle; its approaches are split into two phase groups
// by direction (laneletGen.phaseGroup: E–W-ish vs N–S-ish). Group 0 is green
// first; group 1 waits for group 0's green + yellow + all-red, then goes green.
//
//   |  g0 green  | g0 yellow | all red |  g1 green  | g1 yellow | all red |
// =============================================================================
import { DEFAULT_LIGHT_TIMING } from './laneletModel';

export function timingFor(project, junction) {
  return { ...DEFAULT_LIGHT_TIMING, ...(project?.lightTiming?.[junction] || {}) };
}

/** 'green' | 'yellow' | 'red' for a light in `group` at sim time t (s). */
export function lightState(timing, group, t) {
  const g = Math.max(0.5, +timing.green), y = Math.max(0, +timing.yellow), r = Math.max(0, +timing.allRed);
  const half = g + y + r;
  const phase = ((t % (2 * half)) + 2 * half) % (2 * half);
  const local = group === 0 ? phase : (phase + half) % (2 * half);
  if (local < g) return 'green';
  if (local < g + y) return 'yellow';
  return 'red';
}
