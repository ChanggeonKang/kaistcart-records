import { gunzipSync } from 'node:zlib';
import { SEGMENT_TICKS, packState, applyState, stateDistance } from './replay-state.js';

export const COURSE = 'kaist-splits-v8';
export const GAMES = { kaistcart: 1, kaistcart2: 4 }; // replay version per game
const RATE = 240, GATES = 32, MIN_MS = 120_000, MAX_TICKS = RATE * 900;
// Rounding differences between browsers stay many orders of magnitude below
// this after half a second; as a gain it is worth a few centimetres per lap.
const TOLERANCE = 1e-4;

export class Rejected extends Error {}
const reject = reason => { throw new Rejected(reason); };

export function normalizeName(value) {
  if (typeof value !== 'string') reject('invalid_name');
  const name = value.normalize('NFC').trim().replace(/ +/g, ' ');
  if (!name || [...name].length > 20 || !/^[\p{Script=Hangul}A-Za-z0-9 _.-]+$/u.test(name)) reject('invalid_name');
  return name;
}

const engines = {};
async function engine(game) {
  return engines[game] ??= Promise.all(['simulation', 'map-runtime', 'start-state', 'race-sim']
    .map(f => import(`../engines/${game}/${f}.js`))).then(([a, b, c, d]) => ({ ...a, ...b, ...c, ...d }));
}

export function decodePayload(text) {
  let bytes = Buffer.from(text, 'base64');
  try {
    if (bytes[0] === 0x1f && bytes[1] === 0x8b) bytes = gunzipSync(bytes, { maxOutputLength: 8_000_000 });
    return JSON.parse(bytes.toString('utf8'));
  } catch { reject('unreadable_payload'); }
}

/** Re-drive a lap from its controls. Never trusts a time sent by the client. */
export async function verifyLap(game, lap, elapsedMs) {
  if (!Object.hasOwn(GAMES, game)) reject('unknown_game');
  if (lap?.replayVersion !== GAMES[game] || lap.course !== COURSE) reject('outdated_game');
  const name = normalizeName(lap.name);
  const device = lap.device === 'mobile' || lap.device === 'desktop' ? lap.device : undefined;
  if (!Array.isArray(lap.inputs) || !Array.isArray(lap.states)) reject('invalid_inputs');
  let total = 0;
  for (const run of lap.inputs) {
    if (!Array.isArray(run) || run.length !== 2) reject('invalid_inputs');
    const [n, mask] = run;
    if (!Number.isSafeInteger(n) || n < 1 || !Number.isInteger(mask) || mask < 0 || mask > 31) reject('invalid_inputs');
    if ((total += n) > MAX_TICKS) reject('lap_too_long');
  }
  if (total * 1000 / RATE < MIN_MS) reject('lap_too_short');
  if (total * 1000 / RATE > elapsedMs + 3000) reject('faster_than_real_time');
  if (lap.states.length !== Math.floor((total - 1) / SEGMENT_TICKS)) reject('invalid_states');

  const { ReplaySimulation, replayWorld, startState, syncRacer } = await engine(game);
  const sim = new ReplaySimulation(replayWorld(), startState);
  let drift = 0, last = 0;
  const step = mask => {
    if (sim.ticks && sim.ticks % SEGMENT_TICKS === 0 && sim.ticks < total) {
      const sent = lap.states[sim.ticks / SEGMENT_TICKS - 1];
      const distance = stateDistance(packState(sim.driver, sim.driver.reverseHold), sent);
      if (!(distance <= TOLERANCE)) reject('state_mismatch');
      drift = Math.max(drift, distance);
      if (distance) { applyState(sim.driver, sent); syncRacer(sim.driver); }
    }
    sim.step(last = mask);
    return sim.lap.completed || !sim.lap.valid;
  };
  let over = false;
  for (const [n, mask] of lap.inputs) { for (let i = 0; i < n && !over; i++) over = step(mask); if (over) break; }
  // The crossing may round into the next tick on another browser.
  for (let i = 0; i < 4 && !over; i++) over = step(last);
  if (!sim.lap.valid) reject('invalid_route');
  if (!sim.lap.completed) reject('course_incomplete');
  const splitsMs = [...sim.lap.splitsMs], timeMs = splitsMs.at(-1);
  if (splitsMs.length !== GATES || timeMs < MIN_MS) reject('invalid_splits');
  return { name, device, timeMs, splitsMs, drift };
}
