// Turn a list of controls into what a browser submits, using the game's recorder.
import { readFile, writeFile } from 'node:fs/promises';
import { gzipSync } from 'node:zlib';
import { SEGMENT_TICKS, packState } from '../verifier/replay-state.js';
const game = process.argv[2];
const [{ ReplaySimulation }, { replayWorld }, { startState }] = await Promise.all(['simulation', 'map-runtime', 'start-state'].map(f => import(`../engines/${game}/${f}.js`)));
const { runs } = JSON.parse(await readFile(new URL(`lap-${game}.json`, import.meta.url), 'utf8'));
const sim = new ReplaySimulation(replayWorld(), startState), states = [];
for (const [n, mask] of runs) for (let i = 0; i < n; i++) {
  sim.step(mask);
  if (!sim.lap.completed && sim.ticks % SEGMENT_TICKS === 0) states.push(structuredClone(packState(sim.driver, sim.driver.reverseHold)));
}
const out = gzipSync(JSON.stringify(states));
await writeFile(new URL(`states-${game}.json.gz`, import.meta.url), out);
console.log(game, sim.lap.completed, sim.lap.splitsMs.at(-1), 'states', states.length, 'gz bytes', out.length);
