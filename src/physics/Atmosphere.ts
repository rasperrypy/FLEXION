import { Vector3 } from 'three';

export interface WeatherParams {
  /** Mean wind speed at 10 m, m/s. */
  windSpeed: number;
  /** Direction the wind blows toward, degrees: 0=+X, 90=+Z, 180=-X. */
  windDirDeg: number;
  /** 0 = calm air, 1 = severe turbulence. */
  turbulence: number;
  temperatureOffsetC: number;
}

export const DEFAULT_WEATHER: WeatherParams = {
  windSpeed: 4,
  windDirDeg: 155,
  turbulence: 0.12,
  temperatureOffsetC: 0,
};

export interface WeatherPreset {
  id: string;
  label: string;
  description: string;
  params: WeatherParams;
}

export const WEATHER_PRESETS: WeatherPreset[] = [
  {
    id: 'calm',
    label: 'Calm',
    description: 'Still evening air. Ideal for load tests and first flights.',
    params: { windSpeed: 0.5, windDirDeg: 180, turbulence: 0.02, temperatureOffsetC: 0 },
  },
  {
    id: 'breezy',
    label: 'Breezy',
    description: 'Light crosswind with gentle thermal bumps.',
    params: { windSpeed: 6, windDirDeg: 115, turbulence: 0.2, temperatureOffsetC: 2 },
  },
  {
    id: 'gusty',
    label: 'Gusty',
    description: 'Strong, shifting wind. Watch the wing roots and ailerons.',
    params: { windSpeed: 11, windDirDeg: 235, turbulence: 0.58, temperatureOffsetC: 4 },
  },
  {
    id: 'storm',
    label: 'Storm cells',
    description: 'Severe gusts and heavy turbulence. Structural loads rise quickly.',
    params: { windSpeed: 17, windDirDeg: 250, turbulence: 1.0, temperatureOffsetC: 7 },
  },
];

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * International Standard Atmosphere (troposphere) plus a filtered gust model.
 * Turbulence is an Ornstein-Uhlenbeck process for each axis, with sigmas that
 * grow with airspeed and correlation times set by an assumed length scale.
 */
export class Atmosphere {
  params: WeatherParams = { ...DEFAULT_WEATHER };
  time = 0;

  // Current atmosphere state
  density = 1.225;
  temperature = 288.15;
  pressure = 101325;
  speedOfSound = 340.29;
  altitude = 0;
  mach = 0;
  /** Ambient wind vector including turbulence (air velocity, world frame). */
  wind = new Vector3(0, 0, 0);
  /** Mean wind only. */
  meanWind = new Vector3(0, 0, 0);
  /** Turbulence component only (world frame). */
  gust = new Vector3(0, 0, 0);
  turbulenceIntensity = 0; // m/s, std dev vector magnitude estimate

  private rng: () => number;
  private spareNormal = 0;
  private hasSpare = false;
  private gustState = new Vector3();
  private gustSigma = new Vector3();
  private airspeedRef = 0;
  private gustFrontPhase = 0;
  /** Optional terrain elevation provider (x, z -> metres) so wind shear uses height above ground. */
  private terrainElevation: ((x: number, z: number) => number) | null = null;

  constructor(seed = 20261230) {
    this.rng = mulberry32(seed);
    this.resetGusts(0);
    this.syncMeanWind();
  }

  /** Register a terrain height sampler so shear is based on height above ground, not sea level. */
  setTerrainProvider(fn: ((x: number, z: number) => number) | null): void {
    this.terrainElevation = fn;
  }

  setParams(params: Partial<WeatherParams>): void {
    this.params = { ...this.params, ...params };
    this.syncMeanWind();
  }

  private syncMeanWind(): void {
    // Mean wind direction is where the air moves toward (blow-to).
    const dir = (this.params.windDirDeg * Math.PI) / 180;
    const ws = this.params.windSpeed;
    this.meanWind.set(Math.cos(dir) * ws, 0, Math.sin(dir) * ws);
  }

  resetGusts(seed?: number): void {
    if (seed !== undefined) this.rng = mulberry32(seed);
    this.gustState.set(0, 0, 0);
    this.gust.set(0, 0, 0);
    this.gustFrontPhase = 0;
    this.hasSpare = false;
    this.wind.copy(this.meanWind);
  }

  /**
   * Reset to a clean scenario start: zero time and gusts, then evaluate ISA
   * density and mean wind at the given altitude. Does not advance turbulence.
   * Call this after setParams/resetGusts and before reading initial air data.
   */
  refresh(altitude: number, airspeed = 0): void {
    this.time = 0;
    this.gustFrontPhase = 0;
    this.gustState.set(0, 0, 0);
    this.gust.set(0, 0, 0);
    this.hasSpare = false;
    this.update(0, altitude, airspeed);
  }

  private normal(): number {
    if (this.hasSpare) {
      this.hasSpare = false;
      return this.spareNormal;
    }
    let u: number;
    let v: number;
    let s: number;
    do {
      u = this.rng() * 2 - 1;
      v = this.rng() * 2 - 1;
      s = u * u + v * v;
    } while (s >= 1 || s === 0);
    const mul = Math.sqrt((-2 * Math.log(s)) / s);
    this.spareNormal = v * mul;
    this.hasSpare = true;
    return u * mul;
  }

  /** Update atmosphere for the given geometric altitude and true airspeed. */
  update(dt: number, altitude: number, airspeed: number): void {
    this.time += dt;
    this.airspeedRef = airspeed;
    this.altitude = altitude;

    // ISA troposphere (0..11 km); clamp gently above.
    const h = Math.min(Math.max(altitude, -500), 11000);
    const T = 288.15 - 0.0065 * h + this.params.temperatureOffsetC;
    const p = 101325 * Math.pow(Math.max(0.05, 1 - (0.0065 * h) / 288.15), 5.25588);
    this.temperature = T;
    this.pressure = p;
    this.density = p / (287.058 * T);
    this.speedOfSound = Math.sqrt(1.4 * 287.058 * T);
    this.mach = Math.abs(airspeed) / this.speedOfSound;

    // Mean wind (direction is where the air moves toward).
    this.syncMeanWind();
    const ws = this.params.windSpeed;

    // Filtered gusts. Sigmas scale with wind + airspeed, capped sensibly.
    const inten = this.params.turbulence;
    const V = Math.abs(airspeed);
    const su = inten * (0.55 + 0.035 * V + 0.35 * ws);
    const sv = inten * (0.5 + 0.03 * V + 0.25 * ws);
    const sw = inten * (0.42 + 0.028 * V + 0.2 * ws);
    this.gustSigma.set(su, sw, sv);

    const tauU = 1.6;
    const tauW = 0.9;
    const tauV = 1.15;
    this.ouAxis(this.gustState, 0, tauU, su, dt);
    this.ouAxis(this.gustState, 1, tauW, sw, dt);
    this.ouAxis(this.gustState, 2, tauV, sv, dt);

    // Occasional discrete gust front in high-turbulence weather.
    let front = 0;
    if (inten > 0.45) {
      this.gustFrontPhase += dt * (0.35 + 0.25 * inten);
      const cycle = this.gustFrontPhase % 1;
      const pulse = cycle < 0.08 ? Math.sin((cycle / 0.08) * Math.PI) : 0;
      front = pulse * inten * (1 - Math.cos(Math.PI * Math.min(1, cycle / 0.08))) * 0.5;
    }
    const gustMag2 = this.gustState.lengthSq();
    const maxGust = 0.55 * V + 12;
    if (gustMag2 > maxGust * maxGust) {
      this.gustState.multiplyScalar(maxGust / Math.sqrt(gustMag2));
    }

    this.gust.set(
      this.gustState.x + front * 3.5,
      this.gustState.y + front * Math.cos(this.gustFrontPhase * 17.0) * 2.0,
      this.gustState.z + front * Math.sin(this.gustFrontPhase * 11.0) * 2.5,
    );
    this.wind.copy(this.meanWind).add(this.gust);
    this.turbulenceIntensity = Math.sqrt(su * su + sv * sv + sw * sw);
  }

  private ouAxis(v: Vector3, axis: 0 | 1 | 2, tau: number, sigma: number, dt: number): void {
    if (dt <= 0) return;
    const decay = Math.exp(-dt / tau);
    const gain = sigma * Math.sqrt(Math.max(0, 1 - decay * decay));
    const next = (axis === 0 ? v.x : axis === 1 ? v.y : v.z) * decay + gain * this.normal();
    if (axis === 0) v.x = next;
    else if (axis === 1) v.y = next;
    else v.z = next;
  }

  /**
   * Local wind sampled at a point. Includes mild shear based on height above
   * ground. Pass the local terrain elevation as `groundY` when it is known;
   * otherwise sea level is used so existing callers keep working.
   */
  windAt(x: number, y: number, z: number, out: Vector3, groundY?: number): Vector3 {
    // Keep a little turbulence right down to the runway, but reduce mean wind.
    const ground = groundY ?? (this.terrainElevation ? this.terrainElevation(x, z) : 0);
    const agl = Math.max(0, y - ground);
    const shear = 0.72 + 0.28 * Math.min(1, agl / 28);
    out.set(
      this.meanWind.x * shear + this.gust.x,
      this.meanWind.y * shear + this.gust.y,
      this.meanWind.z * shear + this.gust.z,
    );
    return out;
  }

  /** Compass label for the current mean wind direction. */
  windFromLabel(): string {
    // Direction wind comes FROM = blow-to + 180 deg. 0 deg = from +X (nose).
    let from = (this.params.windDirDeg + 180) % 360;
    if (from < 0) from += 360;
    const names = ['E', 'SE', 'S', 'SW', 'W', 'NW', 'N', 'NE'];
    // +Z is right/south, -X is W, -Z is N, +X is E.
    // from=0 -> wind from +X = E; from=90 -> from +Z = S; from=180 -> from -X = W; from=270 -> from -Z = N.
    const idx = Math.round(from / 45) % 8;
    return `${Math.round(from)}° ${names[idx]}`;
  }
}

export function standardDensity(altitude: number): number {
  const h = Math.min(Math.max(altitude, 0), 11000);
  const T = 288.15 - 0.0065 * h;
  const p = 101325 * Math.pow(1 - (0.0065 * h) / 288.15, 5.25588);
  return p / (287.058 * T);
}
