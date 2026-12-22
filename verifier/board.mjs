import { readFile, readdir, writeFile, mkdir } from 'node:fs/promises';
import { join } from 'node:path';
import { COURSE, GAMES } from './verify-lap.mjs';

const key = name => name.toLowerCase();
const publicRun = r => ({ name: r.name, timeMs: r.timeMs, finishedAt: r.finishedAt, verification: r.verification, device: r.device });

/** The board is derived data: it can always be rebuilt from results/ and legacy/. */
export function buildBoard(game, runs, now = new Date()) {
  runs = [...runs].sort((a, b) => a.timeMs - b.timeMs || (a.finishedAt < b.finishedAt ? -1 : a.finishedAt > b.finishedAt ? 1 : 0));
  const best = new Map();
  for (const run of runs) if (!best.has(key(run.name))) best.set(key(run.name), run);
  const ranked = [...best.values()], first = ranked.find(r => r.splitsMs);
  // A slower lap can still hold a driver's best time at an early checkpoint.
  const gates = Array.from({ length: 32 }, (_, i) => {
    const own = new Map();
    for (const run of runs) {
      const ms = run.splitsMs?.[i], old = own.get(key(run.name));
      if (ms && (!old || ms < old[1])) own.set(key(run.name), [run.name, ms]);
    }
    return [...own.values()].sort((a, b) => a[1] - b[1]);
  });
  return { game, course: COURSE, checkpointCount: 32, updatedAt: now.toISOString(),
    entries: ranked.slice(0, 30).map((r, i) => ({ rank: i + 1, ...publicRun(r) })),
    leader: first ? { ...publicRun(first), splitsMs: first.splitsMs } : null, gates };
}

export async function rebuildBoards(root) {
  const runs = Object.fromEntries(Object.keys(GAMES).map(g => [g, []]));
  for (const file of await readdir(join(root, 'results'))) {
    if (!file.endsWith('.json')) continue;
    const r = JSON.parse(await readFile(join(root, 'results', file), 'utf8'));
    if (r.status === 'finished') runs[r.game]?.push({ ...r.run, verification: 'replay' });
  }
  await mkdir(join(root, 'boards'), { recursive: true });
  for (const game of Object.keys(GAMES)) {
    let legacy = [];
    try { legacy = JSON.parse(await readFile(join(root, 'legacy', game + '.json'), 'utf8')); } catch (e) { if (e.code !== 'ENOENT') throw e; }
    const all = [...runs[game], ...legacy.map(r => ({ ...r, verification: 'historical' }))];
    await writeFile(join(root, 'boards', game + '.json'), JSON.stringify(buildBoard(game, all)) + '\n');
  }
}
