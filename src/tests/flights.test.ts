import { describe, expect, it } from 'vitest';
import { FlightSimulator } from '../physics/FlightSimulator';

const DT = 1 / 60;

describe('runway, stall recovery and cruise', () => {
  it('settles on three wheels at rest without damage', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('runway');
    for (let i = 0; i < 120; i++) sim.step(DT);
    const t = sim.telemetry;
    expect(t.gearOnGround).toBe(3);
    expect(t.brokenBeams).toBe(0);
    expect(Math.abs(t.bankDeg)).toBeLessThan(2);
    expect(Math.abs(t.pitchDeg - 2)).toBeLessThan(1.5);
    expect(Math.abs(sim.cm.z)).toBeLessThan(0.15);
    expect(Math.abs(sim.vcm.x)).toBeLessThan(0.15);
  }, 30000);

  it('starts in a real departure stall and recovers with forward stick and power', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('stall');
    const t0 = sim.telemetry;
    expect(t0.stall).toBe(true);
    expect(t0.stallSeverity).toBeGreaterThan(0.35);
    expect(t0.aoaDeg).toBeGreaterThan(17);
    expect(t0.aoaDeg).toBeLessThan(24);
    expect(t0.pitchDeg).toBeGreaterThan(14);
    // Separated wing is not carrying the aircraft's weight.
    expect(t0.wingLift).toBeLessThan(9400);

    let clearedAt = -1;
    let minAlt = t0.altitude;
    let maxBank = 0;
    for (let f = 1; f <= 210; f++) {
      const t = sim.telemetry;
      // Recovery: unload the wing, level the wings, add power, then ease back
      // toward level flight as speed returns.
      const push = f < 55 ? -0.55 : Math.max(-0.35, Math.min(0.35, (5 - t.pitchDeg) * 0.04));
      const roll = Math.max(-0.6, Math.min(0.6, -t.bankDeg * 0.06));
      sim.setStickInputs(push, roll, 0);
      sim.input.throttleAxis = f >= 20 && f < 80 ? 1 : f >= 150 && f < 190 ? -0.4 : 0;
      sim.step(DT);
      const tt = sim.telemetry;
      minAlt = Math.min(minAlt, tt.altitude);
      maxBank = Math.max(maxBank, Math.abs(tt.bankDeg));
      if (clearedAt < 0 && f > 5 && !tt.stall) clearedAt = tt.time;
    }

    const t = sim.telemetry;
    expect(clearedAt).toBeGreaterThan(0);
    expect(clearedAt).toBeLessThan(2.0);
    expect(t0.altitude - minAlt).toBeLessThan(120);
    expect(maxBank).toBeLessThan(20);
    expect(t.brokenBeams).toBe(0);
    expect(t.stall).toBe(false);
    expect(t.aoaDeg).toBeLessThan(14);
    expect(t.aoaDeg).toBeGreaterThan(0);
    expect(t.tas).toBeGreaterThan(36);
    expect(t.altitude).toBeGreaterThan(820);
    expect(Number.isFinite(t.altitude)).toBe(true);
  }, 60000);

  it('holds hands-off cruise altitude, bank, heading and speed without damage', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('cruise');
    for (let i = 0; i < 360; i++) sim.step(DT);
    const t = sim.telemetry;
    expect(t.altitude).toBeGreaterThan(805);
    expect(t.altitude).toBeLessThan(845);
    expect(Math.abs(t.bankDeg)).toBeLessThan(6);
    expect(Math.abs(t.headingDeg - 90)).toBeLessThan(6);
    expect(t.tas).toBeGreaterThan(65);
    expect(t.tas).toBeLessThan(76);
    expect(Math.abs(t.vs)).toBeLessThan(2);
    expect(t.brokenBeams).toBe(0);
    expect(t.stall).toBe(false);
  }, 60000);
});
