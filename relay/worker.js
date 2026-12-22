// The only holder of the GitHub token. It hands out signed start times, drops
// submitted laps into queue/ and reads public results. It never decides an
// official time: laps still in queue/ are listed as claims being verified.
const GAMES = new Set(['kaistcart', 'kaistcart2']);
const ORIGINS = new Set(['https://changgeonkang.github.io', 'http://localhost:8123', 'http://127.0.0.1:8123']);
const TTL = 2 * 3600_000, MAX_BODY = 600_000;
const UUID = /^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$/;
class ApiError extends Error { constructor(status, message) { super(message); this.status = status; } }
const fail = (status, message) => { throw new ApiError(status, message); };
const enc = new TextEncoder();

async function sign(env, text) {
  const key = await crypto.subtle.importKey('raw', enc.encode('kaistcart-start:' + env.GITHUB_TOKEN), { name: 'HMAC', hash: 'SHA-256' }, false, ['sign']);
  return [...new Uint8Array(await crypto.subtle.sign('HMAC', key, enc.encode(text)))].map(b => b.toString(16).padStart(2, '0')).join('');
}
function same(a, b) {
  if (a.length !== b.length) return false;
  let d = 0; for (let i = 0; i < a.length; i++) d |= a.charCodeAt(i) ^ b.charCodeAt(i);
  return d === 0;
}
const github = (env, path, init = {}) => (env.fetch ?? fetch)(`https://api.github.com/repos/${env.REPO}/contents/${path}`, {
  ...init, headers: { authorization: 'Bearer ' + env.GITHUB_TOKEN, accept: 'application/vnd.github.raw+json', 'user-agent': 'kaistcart-relay', 'x-github-api-version': '2022-11-28', ...init.headers } });

async function readFile(env, path, seconds, accept) {
  const response = await github(env, path + '?ref=main', { ...(accept && { headers: { accept } }), cf: { cacheTtlByStatus: { '200': seconds, '300-599': 0 }, cacheEverything: true } });
  if (response.status === 404) return null;
  if (!response.ok) fail(502, 'The records are temporarily unavailable. Please try again shortly.');
  return response.json();
}

export function queueName(q) {
  const name = btoa(String.fromCharCode(...enc.encode(q.name))).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
  return [q.runId, q.startedAt, q.game, q.timeMs, q.device ?? 'unknown', name].join('~') + '.json';
}
export function parseQueueName(file) {
  const [runId, startedAt, game, timeMs, device, name] = file.replace(/\.json$/, '').split('~');
  if (!UUID.test(runId) || !name) return null;
  const bytes = Uint8Array.from(atob(name.replace(/-/g, '+').replace(/_/g, '/')), c => c.charCodeAt(0));
  return { runId, startedAt: Number(startedAt), game, timeMs: Number(timeMs), device: device === 'unknown' ? undefined : device, name: new TextDecoder().decode(bytes) };
}

async function pending(env, game, now) {
  let files;
  try { files = await readFile(env, 'queue', 5, 'application/vnd.github+json'); } catch { return []; }
  // If verification ever stalls, a claim must not stay on the board forever.
  return (Array.isArray(files) ? files : []).map(f => parseQueueName(f.name))
    .filter(q => q && q.game === game && now - q.startedAt < TTL + 3600_000)
    .map(({ runId, name, timeMs, device }) => ({ runId, name, timeMs, device }));
}

async function board(env, game, now) {
  const [data, waiting] = await Promise.all([readFile(env, `boards/${game}.json`, 15), pending(env, game, now)]);
  if (!data) fail(503, 'The leaderboard is not ready yet.');
  return { ...data, pending: waiting };
}

async function start(env, body, now) {
  if (!GAMES.has(body.game)) fail(400, 'Unknown game.');
  const runId = crypto.randomUUID(), text = `${runId}.${now}.${body.game}`;
  return { runId, token: `${text}.${await sign(env, text)}`, startedAt: new Date(now).toISOString() };
}

async function submit(env, body, now) {
  if (typeof body.token !== 'string' || typeof body.payload !== 'string' || !/^[A-Za-z0-9+/]+=*$/.test(body.payload)) fail(400, 'Invalid lap data.');
  const [runId, started, game, mac, extra] = body.token.split('.'), startedAt = Number(started);
  if (extra !== undefined || !UUID.test(runId) || !GAMES.has(game) || !mac || !same(mac, await sign(env, `${runId}.${started}.${game}`))) fail(403, 'Invalid run token.');
  if (now - startedAt > TTL) fail(410, 'This run has expired. Start a new run.');
  if (now - startedAt < 117_000) fail(400, 'The lap was submitted too early.');
  const { name, timeMs, device } = body;
  if (typeof name !== 'string' || !name.trim() || [...name].length > 20 || !/^[\p{Script=Hangul}A-Za-z0-9 _.-]+$/u.test(name)) fail(400, 'Invalid nickname.');
  if (!Number.isSafeInteger(timeMs) || timeMs < 120_000 || timeMs > now - startedAt + 3000) fail(400, 'Invalid lap time.');
  const file = queueName({ runId, startedAt, game, timeMs, name, device: device === 'mobile' || device === 'desktop' ? device : undefined });
  if (await readFile(env, `results/${runId}.json`, 0)) return { runId, status: 'pending' };
  const content = btoa(JSON.stringify({ game, startedAt, receivedAt: now, payload: body.payload }));
  for (let attempt = 0; attempt < 4; attempt++) {
    const response = await github(env, `queue/${encodeURIComponent(file)}`, { method: 'PUT', body: JSON.stringify({ message: 'Queue lap', content, branch: 'main' }) });
    // 422: the same run is already queued, which is what a retry should find.
    if (response.ok || response.status === 422) return { runId, status: 'pending' };
    if (response.status !== 409) break;
    await new Promise(r => setTimeout(r, 200 + Math.random() * 500 * (attempt + 1)));
  }
  fail(502, 'The lap could not be saved. Please retry.');
}

export default {
  async fetch(request, env) {
    const url = new URL(request.url), origin = request.headers.get('origin');
    const headers = { 'content-type': 'application/json; charset=utf-8', 'cache-control': 'no-store', vary: 'Origin' };
    if (ORIGINS.has(origin)) headers['access-control-allow-origin'] = origin;
    const respond = (body, status = 200) => new Response(JSON.stringify(body), { status, headers });
    try {
      if (origin && !ORIGINS.has(origin)) fail(403, 'This website is not allowed to use the records server.');
      if (request.method === 'OPTIONS') return new Response(null, { status: 204, headers: { ...headers, 'access-control-allow-methods': 'GET, POST', 'access-control-allow-headers': 'content-type', 'access-control-max-age': '86400' } });
      const now = env.now?.() ?? Date.now(), [, route, arg] = url.pathname.split('/');
      if (request.method === 'GET') {
        if (route === 'board' && GAMES.has(arg)) return respond(await board(env, arg, now));
        if (route === 'result' && UUID.test(arg)) return respond(await readFile(env, `results/${arg}.json`, 0) ?? { status: 'pending' });
      }
      if (request.method === 'POST' && (route === 'start' || route === 'submit')) {
        if (!origin) fail(403, 'Play from the game page.');
        const ip = request.headers.get('cf-connecting-ip') ?? '';
        if (env.LIMIT && !(await env.LIMIT.limit({ key: route + ip })).success) fail(429, 'Too many attempts. Please wait a minute.');
        if (Number(request.headers.get('content-length')) > MAX_BODY) fail(413, 'The lap data is too large.');
        const text = await request.text();
        if (text.length > MAX_BODY) fail(413, 'The lap data is too large.');
        let body; try { body = JSON.parse(text); } catch { fail(400, 'Invalid request.'); }
        if (!body || typeof body !== 'object') fail(400, 'Invalid request.');
        return respond(await (route === 'start' ? start : submit)(env, body, now), route === 'start' ? 201 : 202);
      }
      fail(404, 'Not found.');
    } catch (error) {
      if (error instanceof ApiError) return respond({ error: { message: error.message } }, error.status);
      console.error(error?.name, error?.message);
      return respond({ error: { message: 'A server error occurred. Please try again shortly.' } }, 500);
    }
  },
};
