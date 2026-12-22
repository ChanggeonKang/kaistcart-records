import test from 'node:test'; import assert from 'node:assert/strict';
import { verifyLap } from '../verifier/verify-lap.mjs'; import { submission } from './helper.mjs';
test('kaistcart2: a full lap verifies to the exact splits, with another browser\'s rounding', async () => {
  const { lap, expected } = submission('kaistcart2');
  // Emulate different Math rounding: nudge every carried number slightly.
  const nudge = v => typeof v === 'number' && !Number.isInteger(v) ? v * (1 + 1e-13) + 1e-12 : Array.isArray(v) ? v.map(nudge) : v;
  lap.states = lap.states.map(nudge);
  const run = await verifyLap('kaistcart2', lap, expected.timeMs + 5000);
  assert.equal(run.name, '넙죽이'); assert.equal(run.device, 'mobile'); assert(run.drift > 0 && run.drift < 1e-6);
  assert(run.splitsMs.every((v, i) => Math.abs(v - expected.splitsMs[i]) <= 1), JSON.stringify(run.splitsMs));
});
