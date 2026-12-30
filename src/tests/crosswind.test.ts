import { describe, expect, it } from 'vitest';
import { FlightSimulator } from '../physics/FlightSimulator';

const DT = 1 / 60;

describe('crosswind landing approach', () => {
  it('descends from short final, touches down on the runway and rolls out with the engine at idle or above', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('crosswind');
    const t0 = sim.telemetry;
    const startAgl = t0.agl;
    expect(Math.abs(t0.betaDeg)).toBeLessThan(1.5);
    expect(t0.vs).toBeLessThan(-1.5);

    let minThrust = Infinity;
    let minAgl = startAgl;
    let maxBank = 0;
    let touchdownZ: number | null = null;
    let touchdownHdg: number | null = null;
    let twoWheelTouchdown = false;
    let sawThreeWheels = false;

    for (let f = 1; f <= 60 * 20; f++) {
      sim.step(DT);
      const t = sim.telemetry;
      minThrust = Math.min(minThrust, t.thrust);
      minAgl = Math.min(minAgl, t.agl);
      maxBank = Math.max(maxBank, Math.abs(t.bankDeg));
      if (t.gearOnGround >= 3) sawThreeWheels = true;
      if (touchdownZ === null && t.gearOnGround >= 2) {
        touchdownZ = sim.cm.z;
        touchdownHdg = t.headingDeg;
        twoWheelTouchdown = true;
      }
    }

    const t = sim.telemetry;
    expect(minAgl).toBeLessThan(1.8);
    expect(twoWheelTouchdown).toBe(true);
    expect(sawThreeWheels).toBe(true);
    expect(touchdownZ).not.toBeNull();
    expect(Math.abs(touchdownZ ?? 99)).toBeLessThan(8);
    expect(Math.abs((touchdownHdg ?? 0) - 90)).toBeLessThan(15);
    expect(minAgl).toBeLessThan(startAgl - 18);
    // Flare and approach keep a positive flight-idle floor, so thrust never
    // collapses into large negative windmilling drag.
    expect(minThrust).toBeGreaterThan(-30);
    expect(maxBank).toBeLessThan(12);
    expect(t.brokenBeams).toBe(0);
    expect(sim.crashed).toBe(false);
    expect(t.crashed).toBe(false);
    expect(t.gearOnGround).toBeGreaterThanOrEqual(2);
    expect(t.agl).toBeLessThan(2);
    expect(Math.abs(t.headingDeg - 90)).toBeLessThan(3);
    expect(Math.abs(t.bankDeg)).toBeLessThan(5);
    expect(Math.abs(sim.cm.z)).toBeLessThan(2);
    expect(t.tas).toBeLessThan(42);
    expect(Number.isFinite(t.altitude)).toBe(true);
  }, 90000);
});
