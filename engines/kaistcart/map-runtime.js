import data from './map-data.js';
import { decodeBase64, decodeGrid } from './map-codec.js';
let W;
const VS = 1;          // preserve source elevation scale (source resolution remains limited)
const DS = 2;          // course sample spacing (m)
const HALF_W = 5;      // course half width (m)
const ROAD_LIFT = 0.3; // course surface above terrain
const CURB_H = 0.15;
const BUMP_L = 1.8, BUMP_H = 0.10; // unmeasured conventional hump defaults, not a site survey

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const mod = (a, n) => ((a % n) + n) % n;
const lerp = (a, b, t) => a + (b - a) * t;

function hAt(x, z) {
  const t = W.D.terrain;
  const natural = sampleHeight(t, x, z), R = W.roadElevation;
  if (!R) return natural;
  const candidates = R.cells.get(Math.floor(x / R.cellSize) * 8192 + Math.floor(z / R.cellSize));
  if (!candidates) return natural;
  const C = W.C;
  let nearestSquared = Infinity, weightSum = 0, weightedHeight = 0, weightedWidth = 0;
  for (const a of candidates) {
    const b = (a + 1) % C.n, dx = C.x[b] - C.x[a], dz = C.z[b] - C.z[a], len2 = dx * dx + dz * dz;
    const u = clamp(((x - C.x[a]) * dx + (z - C.z[a]) * dz) / len2, 0, 1);
    const ex = x - C.x[a] - dx * u, ez = z - C.z[a] - dz * u, distanceSquared = ex * ex + ez * ez;
    nearestSquared = Math.min(nearestSquared, distanceSquared);
    // A hard nearest-segment choice creates height steps on inside corners.
    // A short spatial kernel joins adjacent longitudinal profiles continuously.
    const weight = Math.exp(-distanceSquared / 18); // sigma 3 m
    weightSum += weight;
    weightedHeight += weight * lerp(R.heights[a], R.heights[b], u);
    weightedWidth += weight * lerp(C.halfWidth[a], C.halfWidth[b], u);
  }
  if (!weightSum || nearestSquared >= (HALF_W + 14) ** 2) return natural;
  const nearest = Math.sqrt(nearestSquared), width = weightedWidth / weightSum;
  const crowned = .015 * (Math.sqrt(nearestSquared + .16) - .4);
  const target = weightedHeight / weightSum - crowned;
  // A 30 m terrain model cannot measure road camber. Infer a gently crowned
  // cross-section and blend cut/fill back to the untouched surrounding DEM.
  const f = clamp((nearest - width - 4) / 10, 0, 1), blend = f * f * (3 - 2 * f);
  return lerp(target, natural, blend);
}
function sampleHeight(t, x, z) {
  const u = clamp((x - t.x0) / t.gs, 0, t.w - 1), v = clamp((z - t.z0) / t.gs, 0, t.h - 1);
  const i = Math.min(t.w - 2, Math.floor(u)), j = Math.min(t.h - 2, Math.floor(v)), fu = u - i, fv = v - j, d = t.d, o = j * t.w + i;
  return (d[o] * (1 - fu) * (1 - fv) + d[o + 1] * fu * (1 - fv) + d[o + t.w] * (1 - fu) * fv + d[o + t.w + 1] * fu * fv) * VS;
}
function inPoly(x, z, p) {
  let c = false;
  for (let i = 0, j = p.length - 1; i < p.length; j = i++) {
    const a = p[i], b = p[j];
    if ((a[1] > z) !== (b[1] > z) && x < (b[0] - a[0]) * (z - a[1]) / (b[1] - a[1]) + a[0]) c = !c;
  }
  return c;
}
// surface grid (1 m): 0 grass, 1 footpath/sidewalk, 2 road, 3 course, 8 water, 9 building
function surfAt(x, z) {
  const G = W.G, i = Math.floor(x) - G.x0, j = Math.floor(z) - G.z0;
  if (i < 0 || j < 0 || i >= G.w || j >= G.h) return 9;
  return G.d[j * G.w + i];
}
function liftAt(x, z) { // smooth (bilinear) road/curb height above terrain
  const G = W.G, fx = x - G.x0 - .5, fz = z - G.z0 - .5, i = Math.floor(fx), j = Math.floor(fz);
  if (i < 0 || j < 0 || i >= G.w - 1 || j >= G.h - 1) return 0;
  const u = fx - i, v = fz - j, o = j * G.w + i, L = G.lift;
  return (L[o] * (1 - u) * (1 - v) + L[o + 1] * u * (1 - v) + L[o + G.w] * (1 - u) * v + L[o + G.w + 1] * u * v) / 200;
}
const BCELL = 16;
let bumpGrid = new Map();
function bumpProfile(b, ex, ez) {
  const halfLength = (b.length || BUMP_L * 2) / 2, height = b.height ?? BUMP_H;
  const al = ex * b.dx + ez * b.dz;
  if (al > halfLength || al < -halfLength) return 0;
  const la = Math.abs(ex * b.dz - ez * b.dx);
  if (la > b.hw) return 0;
  const c = Math.cos(al / halfLength * Math.PI / 2), e = clamp((b.hw - la) / .8, 0, 1);
  return height * c * c * e * e * (3 - 2 * e);
}
function bumpH(x, z) {
  const list = bumpGrid.get(Math.floor(x / BCELL) * 4096 + Math.floor(z / BCELL));
  if (!list) return 0;
  let h = 0;
  for (let i = 0; i < list.length; i++) { const b = list[i], v = bumpProfile(b, x - b.x, z - b.z); if (v > h) h = v; }
  return h;
}
function bumpSurfaceVertex(b, ia, il, na, nl) {
  const al = -b.length / 2 + ia * b.length / na, la = -b.hw + il * 2 * b.hw / nl;
  const x = b.x + b.dx * al + b.dz * la, z = b.z + b.dz * al - b.dx * la;
  const y = b.surface && na === b.surface.na && nl === b.surface.nl ? b.surface.heights[ia * (nl + 1) + il] : gAt(x, z);
  return [x, y, z, la / 1.8, al / 1.8];
}
/** Ground height including road surfaces, curbs and speed bumps. */
const gAt = (x, z) => {
  const list = bumpGrid.get(Math.floor(x / BCELL) * 4096 + Math.floor(z / BCELL));
  let height = -Infinity;
  for (const b of list || []) {
    const ex = x - b.x, ez = z - b.z, al = ex * b.dx + ez * b.dz, la = ex * b.dz - ez * b.dx, s = b.surface;
    if (!s || Math.abs(al) > b.length / 2 + 1e-7 || Math.abs(la) > b.hw + 1e-7) continue;
    const u = clamp((al / b.length + .5) * s.na, 0, s.na), v = clamp((la / (b.hw * 2) + .5) * s.nl, 0, s.nl);
    const i = Math.min(s.na - 1, Math.floor(u)), j = Math.min(s.nl - 1, Math.floor(v)), fu = u - i, fv = v - j, o = i * (s.nl + 1) + j;
    const a = s.heights[o], c = s.heights[o + s.nl + 1], e = s.heights[o + s.nl + 2], d = s.heights[o + 1];
    // Same a-c-e / a-e-d triangles emitted by MB.quad below. Tyres query the
    // rendered surface itself, including its per-feature dimensions and terrain.
    const y = fu >= fv ? a * (1 - fu) + c * (fu - fv) + e * fv : a * (1 - fv) + e * fu + d * (fv - fu);
    height = Math.max(height, y);
  }
  return Number.isFinite(height) ? height : hAt(x, z) + liftAt(x, z) + bumpH(x, z);
};
/** Finite-difference ground normal. All dimensions and derivatives are in metres. */
function groundNormal(x, z, out = {}) {
  const e = .04, nx = -(gAt(x + e, z) - gAt(x - e, z)) / (2 * e), nz = -(gAt(x, z + e) - gAt(x, z - e)) / (2 * e);
  const L = Math.hypot(nx, 1, nz); out.x = nx / L; out.y = 1 / L; out.z = nz / L; return out;
}


function coursePos(prog, off, out) {
  const C = W.C, i0 = Math.floor(prog), f = prog - i0, a = mod(i0, C.n), b = mod(i0 + 1, C.n);
  const tx = C.tx[a] + (C.tx[b] - C.tx[a]) * f, tz = C.tz[a] + (C.tz[b] - C.tz[a]) * f;
  out.x = C.x[a] + (C.x[b] - C.x[a]) * f + tz * off;
  out.z = C.z[a] + (C.z[b] - C.z[a]) * f - tx * off;
  out.th = Math.atan2(tx, tz);
  return out;
}


export function replayWorld() {
    if (!W) {
      const C = {...data.course};
      for (const key of ['x', 'z', 'tx', 'tz', 'halfWidth', 'k']) C[key] = new Float32Array(decodeBase64(C[key]).buffer);
      C.slow = decodeBase64(C.slow);
      const G = {...data.grid};
      G.d = decodeGrid(G.d, G.w * G.h);
      G.lift = decodeGrid(G.lift, G.w * G.h);
      const roadElevation = {...data.elevation, heights:new Float64Array(decodeBase64(data.elevation.heights).buffer), cells:new Map(data.elevation.cells)};
      const bumps = data.bumps.map(b => ({...b, surface:{...b.surface, heights:new Float64Array(decodeBase64(b.surface.heights).buffer)}}));
      W = {D:{terrain:data.terrain}, C, G, bumps, roadElevation};
  bumpGrid = new Map();
  for (const b of W.bumps) {
    const r = b.hw + b.length / 2;
    for (let ix = Math.floor((b.x - r) / BCELL); ix <= Math.floor((b.x + r) / BCELL); ix++)
      for (let iz = Math.floor((b.z - r) / BCELL); iz <= Math.floor((b.z + r) / BCELL); iz++) {
        const k = ix * 4096 + iz;
        if (!bumpGrid.has(k)) bumpGrid.set(k, []);
        bumpGrid.get(k).push(b);
      }
  }

    } return {W, coursePos, gAt, surfAt};
}