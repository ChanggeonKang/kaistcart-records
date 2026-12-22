// Shared by the game (js/replay-state.js) and the verifier. Flattens the motion
// state that carries over between physics ticks. The verifier recomputes it, so
// a browser whose Math functions round differently can be told apart from edits.
export const SEGMENT_TICKS = 120;
const BODY = ['x', 'y', 'z', 'vx', 'vy', 'vz', 'q', 'angularVelocity', 'contacts',
  'airT', 'roof', 'steer', 'wallGripDelay', 'driftActive'];
const DRIVER = ['steer', 'prog', 'flipT', 'recoveryRetry'];

export function packState(driver, reverseHold) {
  const body = driver.body;
  return [DRIVER.map(k => driver[k]), reverseHold, BODY.map(k => body[k]),
    body.wheels.map(w => w.omega), body.flight ? Object.keys(body.flight).sort().map(k => [k, body.flight[k]]) : null];
}

/** Apply a packed state that has already been compared with the simulation. */
export function applyState(driver, packed) {
  const [d, reverseHold, b, omega, flight] = structuredClone(packed), body = driver.body;
  DRIVER.forEach((k, i) => { driver[k] = d[i]; });
  BODY.forEach((k, i) => { body[k] = b[i]; });
  omega.forEach((v, i) => { body.wheels[i].omega = v; });
  if (flight) body.flight = Object.fromEntries(flight);
  driver.reverseHold = reverseHold;
}

/** Largest numeric difference; Infinity when the shape or a flag differs. */
export function stateDistance(a, b) {
  if (typeof a === 'number' && typeof b === 'number')
    return Number.isFinite(a) && Number.isFinite(b) ? Math.abs(a - b) : Infinity;
  if (Array.isArray(a) && Array.isArray(b) && a.length === b.length) {
    let most = 0;
    for (let i = 0; i < a.length; i++) most = Math.max(most, stateDistance(a[i], b[i]));
    return most;
  }
  return a === b ? 0 : Infinity;
}
