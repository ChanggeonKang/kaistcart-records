import test from 'node:test'; import assert from 'node:assert/strict';
import worker, { queueName, parseQueueName } from '../relay/worker.js';
const ORIGIN = 'https://changgeonkang.github.io';
function setup({ limited = false, failFirst = 0 } = {}) {
  const files = new Map([['boards/kaistcart.json', '{"entries":[]}'], ['boards/kaistcart2.json', '{"entries":[]}']]), calls = []; let clock = 1_800_000_000_000;
  const env = { REPO: 'o/r', GITHUB_TOKEN: 'secret-token', now: () => clock, LIMIT: { limit: async () => ({ success: !limited }) },
    fetch: async (url, init) => {
      const path = decodeURIComponent(new URL(url).pathname.split('/contents/')[1]); calls.push([init.method ?? 'GET', path]);
      assert.equal(init.headers.authorization, 'Bearer secret-token');
      if (init.method === 'PUT') { if (failFirst-- > 0) return new Response('{}', { status: 409 }); if (files.has(path)) return new Response('{}', { status: 422 });
        files.set(path, Buffer.from(JSON.parse(init.body).content, 'base64').toString()); return new Response('{}', { status: 201 }); }
      if (path === 'queue') return new Response(JSON.stringify([...files.keys()].filter(f => f.startsWith('queue/')).map(f => ({ name: f.slice(6) }))));
      return files.has(path) ? new Response(files.get(path)) : new Response('{}', { status: 404 }); } };
  const call = async (path, body, origin = ORIGIN) => { const r = await worker.fetch(new Request('https://relay.test' + path, { method: body ? 'POST' : 'GET', body: body && JSON.stringify(body), headers: origin ? { origin } : {} }), env); const text = await r.text(); assert(!text.includes('secret-token')); return { status: r.status, body: JSON.parse(text), cors: r.headers.get('access-control-allow-origin') }; };
  return { files, calls, call, env, tick: ms => { clock += ms; } };
}
test('a lap is queued once, even after conflicts and retries', async () => {
  const t = setup({ failFirst: 2 }), s = await t.call('/start', { game: 'kaistcart' });
  assert.equal(s.status, 201); assert.equal(s.cors, ORIGIN); t.tick(180_000);
  const lap = { token: s.body.token, payload: 'aGVsbG8=', name: '넙죽 이', timeMs: 170_000, device: 'mobile' };
  const queued = () => [...t.files.keys()].filter(f => f.startsWith('queue/'));
  assert.equal((await t.call('/submit', lap)).status, 202); assert.equal((await t.call('/submit', lap)).status, 202);
  assert.equal(queued().length, 1);
  assert.deepEqual((await t.call('/board/kaistcart')).body.pending, [{ runId: s.body.runId, name: '넙죽 이', timeMs: 170_000, device: 'mobile' }]);
  assert.deepEqual((await t.call('/board/kaistcart2')).body.pending, []);
  const q = JSON.parse(t.files.get(queued()[0])); assert.equal(q.receivedAt - q.startedAt, 180_000); assert.equal(q.game, 'kaistcart');
  assert.equal((await t.call('/result/' + s.body.runId)).body.status, 'pending');
  t.files.set(`results/${s.body.runId}.json`, '{"status":"finished"}'); t.files.delete(queued()[0]);
  assert.equal((await t.call('/result/' + s.body.runId)).body.status, 'finished');
  await t.call('/submit', lap); assert.equal(queued().length, 0, 'a finished lap is not queued again');
});
test('forged, early, expired and foreign requests are refused before touching GitHub', async () => {
  const t = setup(), s = (await t.call('/start', { game: 'kaistcart' })).body, p = 'aGVsbG8=';
  assert.equal((await t.call('/submit', { token: s.token, payload: p })).status, 400);
  t.tick(180_000); const part = s.token.split('.');
  assert.equal((await t.call('/submit', { token: [part[0], part[1] - 1e6, part[2], part[3]].join('.'), payload: p })).status, 403);
  assert.equal((await t.call('/submit', { token: [part[0], part[1], 'kaistcart2', part[3]].join('.'), payload: p })).status, 403);
  assert.equal((await t.call('/submit', { token: s.token, payload: '<x>' })).status, 400);
  assert.equal((await t.call('/submit', { token: s.token, payload: 'A'.repeat(700_000) })).status, 413);
  assert.equal((await t.call('/start', { game: '../x' })).status, 400);
  assert.equal((await t.call('/start', { game: 'kaistcart' }, 'https://evil.example')).status, 403);
  assert.equal((await t.call('/start', { game: 'kaistcart' }, null)).status, 403);
  assert.equal((await t.call('/result/..%2Fsecret')).status, 404);
  for (const bad of [{ name: '<b>' }, { name: 'a/../b~c' }, { timeMs: 90_000 }, { timeMs: 200_000 }]) assert.equal((await t.call('/submit', { token: s.token, payload: p, name: 'ok', timeMs: 170_000, ...bad })).status, 400);
  t.tick(7_200_000); assert.equal((await t.call('/submit', { token: s.token, payload: p })).status, 410);
  assert.equal(t.calls.length, 0);
  assert.equal((await setup({ limited: true }).call('/start', { game: 'kaistcart' })).status, 429);
});
test('queue file names round-trip and ignore other files', () => {
  const q = { runId: '11111111-1111-4111-8111-111111111111', startedAt: 5, game: 'kaistcart', timeMs: 150000, device: undefined, name: '가'.repeat(20) };
  assert.deepEqual(parseQueueName(queueName(q)), q); assert(queueName(q).length < 200); assert.equal(parseQueueName('.gitkeep'), null);
});
