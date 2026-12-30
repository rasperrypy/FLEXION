/**
 * Analytic test-range world shared by physics and rendering.
 *
 * Coordinates: +X forward/east along the runway, +Y up, +Z right/south (sea).
 * The airfield sits on a flat coastal plateau. The sea lies toward +Z and
 * mountains rise toward -Z.
 */
export const RUNWAY = {
  xMin: -260,
  xMax: 1140,
  halfWidth: 14,
  surfaceY: 0.035,
  centerX: 440,
  centerZ: 0,
};

export const AIRFIELD = {
  xMin: -420,
  xMax: 1280,
  zHalfWidth: 205,
};

export const SEA_LEVEL = -2.4;

export interface GroundSample {
  height: number;
  nx: number;
  ny: number;
  nz: number;
  runway: boolean;
  water: boolean;
}

export type GroundSampler = (x: number, z: number, out: GroundSample) => void;

function clamp(v: number, a: number, b: number): number {
  return v < a ? a : v > b ? b : v;
}

function smoothstep(a: number, b: number, x: number): number {
  if (a === b) return x < a ? 0 : 1;
  const t = clamp((x - a) / (b - a), 0, 1);
  return t * t * (3 - 2 * t);
}

function hash2(ix: number, iz: number): number {
  let h = Math.imul(ix, 374761393) ^ Math.imul(iz, 668265263);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967295;
}

function valueNoise(x: number, z: number): number {
  const ix = Math.floor(x);
  const iz = Math.floor(z);
  const fx = x - ix;
  const fz = z - iz;
  const ux = fx * fx * fx * (fx * (fx * 6 - 15) + 10);
  const uz = fz * fz * fz * (fz * (fz * 6 - 15) + 10);
  const a = hash2(ix, iz);
  const b = hash2(ix + 1, iz);
  const c = hash2(ix, iz + 1);
  const d = hash2(ix + 1, iz + 1);
  return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}

export function fbm(x: number, z: number, octaves = 4): number {
  let sum = 0;
  let amp = 0.5;
  let norm = 0;
  let fx = x;
  let fz = z;
  for (let i = 0; i < octaves; i++) {
    sum += amp * valueNoise(fx, fz);
    norm += amp;
    const nx = fx * 1.62 + fz * 1.18 + 13.7;
    const nz = -fx * 1.18 + fz * 1.62 + 7.1;
    fx = nx;
    fz = nz;
    amp *= 0.5;
  }
  return sum / norm;
}

function ridged(x: number, z: number, octaves = 5): number {
  let sum = 0;
  let amp = 0.55;
  let norm = 0;
  let fx = x;
  let fz = z;
  for (let i = 0; i < octaves; i++) {
    const n = valueNoise(fx, fz);
    const r = 1 - Math.abs(n * 2 - 1);
    sum += amp * r * r;
    norm += amp;
    const nx = fx * 1.72 + fz * 0.92 + 5.3;
    const nz = -fx * 0.92 + fz * 1.72 - 3.9;
    fx = nx;
    fz = nz;
    amp *= 0.5;
  }
  return sum / norm;
}

/** True when (x,z) is on the paved runway (used for friction and visuals). */
export function isOnRunway(x: number, z: number): boolean {
  return (
    x >= RUNWAY.xMin &&
    x <= RUNWAY.xMax &&
    Math.abs(z) <= RUNWAY.halfWidth &&
    true
  );
}

/**
 * Terrain elevation in metres. Exactly 0 across the flat airfield, so it
 * matches RUNWAY.surfaceY closely enough for wheels (the runway mesh sits a
 * few centimetres above the terrain).
 */
export function terrainHeight(x: number, z: number): number {
  // Outside distance from the airfield rectangle.
  const dx = Math.max(AIRFIELD.xMin - x, 0, x - AIRFIELD.xMax);
  const dz = Math.max(Math.abs(z) - AIRFIELD.zHalfWidth, 0);
  const outside = Math.hypot(dx, dz);
  const fieldBlend = smoothstep(0, 620, outside);

  // Directional mountain masks. Sea is on +Z; mountains dominate -Z and the
  // far ends of the range.
  const south = smoothstep(230, 1750, -z);
  const east = smoothstep(1350, 3300, x);
  const west = smoothstep(1000, 2900, -x);
  const mountainMask = clamp(south * 0.92 + east * 0.8 + west * 0.55, 0, 1);

  const rolling = (fbm(x * 0.0038 + 1.7, z * 0.0038 - 4.2, 4) - 0.5) * 34;
  const ridges = ridged(x * 0.00135 + 3.1, z * 0.00135 + 8.6, 5);
  const peaks = Math.pow(ridges, 1.85) * 1050 * mountainMask;
  const foothills = smoothstep(0, 600, outside) * (rolling + 6);

  // Coast: land falls away toward +Z into the sea.
  const coastT = smoothstep(520, 1040, z + Math.sin(x * 0.0021) * 55);
  const landBeforeCoast = foothills + peaks;
  const coastalHills = landBeforeCoast * (1 - coastT * 0.75);
  const seaDrop = coastT * coastT * 22;

  return fieldBlend * coastalHills - seaDrop;
}

/** True when terrain at this point is below the sea surface. */
export function isWater(x: number, z: number): boolean {
  return terrainHeight(x, z) < SEA_LEVEL;
}

const _n = { x: 0, y: 1, z: 0 };

export function terrainNormal(x: number, z: number): { x: number; y: number; z: number } {
  const e = 1.25;
  const hL = terrainHeight(x - e, z);
  const hR = terrainHeight(x + e, z);
  const hD = terrainHeight(x, z - e);
  const hU = terrainHeight(x, z + e);
  const nx = -(hR - hL) / (2 * e);
  const nz = -(hU - hD) / (2 * e);
  const len = Math.hypot(nx, 1, nz);
  _n.x = nx / len;
  _n.y = 1 / len;
  _n.z = nz / len;
  return _n;
}

/** Sample walkable/collidable ground at (x,z). Writes into `out`. */
export function sampleGround(x: number, z: number, out: GroundSample): void {
  const runway = isOnRunway(x, z);
  if (runway) {
    out.height = RUNWAY.surfaceY;
    out.nx = 0;
    out.ny = 1;
    out.nz = 0;
    out.runway = true;
    out.water = false;
    return;
  }
  let h = terrainHeight(x, z);
  let water = false;
  if (h < SEA_LEVEL) {
    h = SEA_LEVEL;
    water = true;
  }
  const e = 1.25;
  const hL = Math.max(terrainHeight(x - e, z), SEA_LEVEL);
  const hR = Math.max(terrainHeight(x + e, z), SEA_LEVEL);
  const hD = Math.max(terrainHeight(x, z - e), SEA_LEVEL);
  const hU = Math.max(terrainHeight(x, z + e), SEA_LEVEL);
  const nx = -(hR - hL) / (2 * e);
  const nz = -(hU - hD) / (2 * e);
  const len = Math.hypot(nx, 1, nz);
  out.height = h;
  out.nx = nx / len;
  out.ny = 1 / len;
  out.nz = nz / len;
  out.runway = false;
  out.water = water;
}
