import { describe, expect, it } from 'vitest';
import { Vector3 } from 'three';
import { Atmosphere } from '../physics/Atmosphere';
import { FlightSimulator } from '../physics/FlightSimulator';

describe('atmosphere, wind and sideslip conventions', () => {
  it('builds the mean wind vector from blow-toward direction', () => {
    const env = new Atmosphere(42);
    env.setParams({ windSpeed: 9, windDirDeg: 90, turbulence: 0, temperatureOffsetC: 0 });
    env.refresh(10, 20);
    expect(env.meanWind.x).toBeCloseTo(0, 6);
    expect(env.meanWind.y).toBe(0);
    expect(env.meanWind.z).toBeCloseTo(9, 6);

    env.setParams({ windSpeed: 9, windDirDeg: 0, turbulence: 0 });
    expect(env.meanWind.x).toBeCloseTo(9, 6);
    expect(env.meanWind.z).toBeCloseTo(0, 6);

    env.setParams({ windSpeed: 9, windDirDeg: 180, turbulence: 0 });
    expect(env.meanWind.x).toBeCloseTo(-9, 6);
  });

  it('applies wind shear by height above ground, including elevated terrain', () => {
    const env = new Atmosphere(7);
    env.setParams({ windSpeed: 10, windDirDeg: 90, turbulence: 0 });
    env.refresh(10, 20);
    const out = new Vector3();

    env.windAt(0, 10, 0, out);
    const shear10 = 0.72 + 0.28 * (10 / 28);
    expect(out.z).toBeCloseTo(10 * shear10, 4);

    // At 510 m above sea level over 500 m terrain, the same 10 m AGL shear applies.
    env.setTerrainProvider(() => 500);
    env.windAt(0, 510, 0, out);
    expect(out.z).toBeCloseTo(10 * shear10, 4);

    env.setTerrainProvider(null);
    env.windAt(0, 510, 0, out);
    expect(out.z).toBeCloseTo(10, 4);
  });

  it('crosswind load-time air data matches step one and has no sideslip jump', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('crosswind');
    const t0 = sim.telemetry;
    expect(Math.abs(t0.betaDeg)).toBeLessThan(1.5);
    expect(t0.agl).toBeGreaterThan(20);
    expect(t0.agl).toBeLessThan(30);
    expect(t0.vs).toBeLessThan(-1.5);
    expect(t0.headingDeg).toBeGreaterThan(74);
    expect(t0.headingDeg).toBeLessThan(84);
    // Wind is 9 m/s from the left at this height: full shear, +Z direction.
    expect(sim.windLocal.z).toBeGreaterThan(8.5);
    expect(Math.abs(sim.windLocal.x)).toBeLessThan(0.3);

    sim.step(1 / 60);
    const t1 = sim.telemetry;
    expect(Math.abs(t1.betaDeg)).toBeLessThan(2.5);
    expect(Math.abs(t1.betaDeg - t0.betaDeg)).toBeLessThan(1.5);
    expect(Math.abs(t1.tas - t0.tas)).toBeLessThan(0.6);
  });

  it('does not leak wind state when a new scenario is loaded', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('crosswind');
    for (let i = 0; i < 60; i++) sim.step(1 / 60);
    sim.loadScenario('runway');
    const t = sim.telemetry;
    // Runway 09 has a light headwind from 178 deg; the old +Z crosswind must be gone.
    expect(Math.abs(sim.windLocal.z)).toBeLessThan(0.5);
    expect(sim.windLocal.x).toBeLessThan(-1.0);
    expect(t.tas).toBeLessThan(4);
  });

  it('produces the expected sideslip sign for wind from the left and from the right', () => {
    const left = new FlightSimulator();
    left.loadScenario('cruise');
    left.env.setParams({ windSpeed: 9, windDirDeg: 90, turbulence: 0, temperatureOffsetC: 2 });
    left.step(1 / 60);
    // Wind moving toward +Z (from the left of an eastbound aircraft) means
    // the relative airflow comes from the left: beta is negative.
    expect(left.telemetry.betaDeg).toBeLessThan(-3);

    const right = new FlightSimulator();
    right.loadScenario('cruise');
    right.env.setParams({ windSpeed: 9, windDirDeg: 270, turbulence: 0, temperatureOffsetC: 2 });
    right.step(1 / 60);
    expect(right.telemetry.betaDeg).toBeGreaterThan(3);
  });
});
