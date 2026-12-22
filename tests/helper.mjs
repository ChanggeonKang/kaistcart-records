import { readFileSync } from 'node:fs';
import { gunzipSync } from 'node:zlib';
import { GAMES, COURSE } from '../verifier/verify-lap.mjs';
const read = f => readFileSync(new URL(f, import.meta.url));
export function submission(game) {
  const { runs, expected } = JSON.parse(read(`lap-${game}.json`));
  return { expected, lap: { course: COURSE, replayVersion: GAMES[game], name: '넙죽이', device: 'mobile', inputs: runs, states: JSON.parse(gunzipSync(read(`states-${game}.json.gz`))) } };
}
export const reason = r => e => e.message === r;
