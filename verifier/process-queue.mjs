// Verify the oldest queued lap, record the outcome and rebuild the boards.
// Exits 0 after handling one lap and 3 when the queue is empty.
import { readFile, readdir, writeFile, rm } from 'node:fs/promises';
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { join } from 'node:path';
import { Rejected, decodePayload, verifyLap } from './verify-lap.mjs';
import { rebuildBoards } from './board.mjs';

const root = process.env.RECORDS_ROOT || fileURLToPath(new URL('..', import.meta.url));
const queue = join(root, 'queue');
if (process.argv.includes('--boards')) { await rebuildBoards(root); process.exit(0); }
const jobs = [];
for (const file of await readdir(queue)) {
  if (!/^[0-9a-f-]{36}~[^/]*\.json$/.test(file)) continue;
  const text = await readFile(join(queue, file), 'utf8');
  try { jobs.push({ file, ...JSON.parse(text) }); } catch { jobs.push({ file, receivedAt: 0 }); }
}
if (!jobs.length) process.exit(3);
const job = jobs.sort((a, b) => a.receivedAt - b.receivedAt)[0], runId = job.file.slice(0, 36), target = join(root, 'results', runId + '.json');
if (existsSync(target)) { await rm(join(queue, job.file)); process.exit(0); } // one outcome per run
let result;
try {
  const lap = decodePayload(String(job.payload));
  const { drift, ...run } = await verifyLap(job.game, lap, job.receivedAt - job.startedAt);
  result = { runId, game: job.game, status: 'finished', drift, run: { ...run, finishedAt: new Date(job.receivedAt).toISOString() } };
} catch (error) {
  if (!(error instanceof Rejected)) throw error;
  result = { runId, game: job.game, status: 'invalid', reason: error.message };
}
await writeFile(target, JSON.stringify(result) + '\n');
await rm(join(queue, job.file));
await rebuildBoards(root);
console.log(runId, result.status, result.reason ?? result.run.timeMs, result.drift ?? '');
