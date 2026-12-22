import test from 'node:test'; import assert from 'node:assert/strict';
import { verifyLap, decodePayload } from '../verifier/verify-lap.mjs'; import { submission, reason } from './helper.mjs';
import { buildBoard } from '../verifier/board.mjs';
const T = 500_000;
for (const game of ['kaistcart', 'kaistcart2']) test(game + ': altered laps are refused', async () => {
  const bad = async (edit, why, elapsed = T) => { const { lap } = submission(game); edit(lap); await assert.rejects(verifyLap(game, lap, elapsed), reason(why)); };
  await bad(l => { l.states[3][2][0] += .01; }, 'state_mismatch');              // moved 1 cm
  await bad(l => { l.states[3][2][3] *= 1.001; }, 'state_mismatch');            // slightly faster
  await bad(l => { l.states[0][0][1] += 50; }, 'state_mismatch');               // skipped ahead
  await bad(l => { l.states[2][2][6] = 'x'; }, 'state_mismatch');
  await bad(l => { l.states.pop(); }, 'invalid_states');
  await bad(l => { l.inputs[5][1] ^= 1; l.inputs[5][0] += 0; }, 'state_mismatch');
  await bad(() => {}, 'faster_than_real_time', 100_000);
  await bad(l => { l.inputs = [[1000, 1]]; }, 'lap_too_short');
  await bad(l => { l.inputs.push([240 * 900, 1]); }, 'lap_too_long');
  await bad(l => { l.inputs[0] = [10, 99]; }, 'invalid_inputs');
  await bad(l => { l.name = '<b>x'; }, 'invalid_name');
  await bad(l => { l.replayVersion = 99; }, 'outdated_game');
});
test('unreadable payloads are refused', () => { assert.throws(() => decodePayload('aGk='), reason('unreadable_payload')); });
test('board keeps each nickname once and compares checkpoints across laps', () => {
  const s = (end, first) => Array.from({ length: 32 }, (_, i) => i ? Math.round(first + (end - first) * i / 31) : first);
  const b = buildBoard('kaistcart', [
    { name: 'CG', timeMs: 200000, splitsMs: s(200000, 5000), finishedAt: 'b', verification: 'replay' },
    { name: 'cg', timeMs: 190000, splitsMs: s(190000, 6000), finishedAt: 'c', verification: 'replay' },
    { name: 'old', timeMs: 180000, finishedAt: 'a', verification: 'historical' }]);
  assert.deepEqual(b.entries.map(e => [e.rank, e.name, e.timeMs]), [[1, 'old', 180000], [2, 'cg', 190000]]);
  assert.equal(b.leader.name, 'cg'); assert.deepEqual(b.gates[0], [['CG', 5000]]); assert.equal(b.gates[31][0][1], 190000);
});
