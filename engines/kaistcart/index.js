import { ReplaySimulation } from './simulation.js';
import { replayWorld } from './map-runtime.js';
import { startState } from './start-state.js';

// The caller authenticates the session, validates/bounds the batch and supplies
// the last committed server snapshot. No client positions or times enter here.
export function advanceReplay(previousState, runs) {
  const replay = new ReplaySimulation(replayWorld(), previousState ?? startState);
  for (const [duration, mask] of runs) {
    if (!Number.isSafeInteger(duration) || duration < 1 || !Number.isInteger(mask) || mask < 0 || mask > 31)
      throw new RangeError('Invalid input run');
    for (let i = 0; i < duration && replay.lap.valid && !replay.lap.completed; i++) replay.step(mask);
    if (replay.lap.completed || !replay.lap.valid) break;
  }
  const splitsMs = replay.lap.splitsMs;
  return {
    state: replay.snapshot(), ticks: replay.ticks, splitsMs,
    status: !replay.lap.valid ? 'invalid' : replay.lap.completed ? 'finished' : 'racing',
    timeMs: replay.lap.completed ? splitsMs.at(-1) : null,
  };
}
