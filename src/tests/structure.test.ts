import { describe, expect, it } from 'vitest';
import { SoftBody } from '../physics/SoftBody';
import { FlightSimulator } from '../physics/FlightSimulator';

const DT = 1 / 60;

describe('plasticity, crash and load rig', () => {
  it('yields, keeps residual deformation after unload, and does not fail below ultimate', () => {
    const body = new SoftBody();
    const a = body.addNode('rig', 0, 0, 0, 1, 0.1);
    const b = body.addNode('rig', 1, 0, 0, 1, 0.1);
    const beamId = body.addBeam(a, b, 'frame', 1e-4, { component: 'rig' });
    body.finalize();
    body.setPinned(a, true);
    const beam = body.beams[beamId];

    // Aluminium frame: yield 330 MPa, ultimate 470 MPa. Hold 420 MPa.
    const holdForce = 420e6 * 1e-4;
    for (let i = 0; i < 480; i++) {
      body.nodes[b].force.set(holdForce, 0, 0);
      body.step(1 / 480, { substeps: 1, gravity: 0, iterations: 6, enableFatigue: false, enableDamage: true });
      if (beam.broken) break;
    }
    expect(beam.broken).toBe(false);
    expect(beam.plasticStrain).toBeGreaterThan(0.0002);
    const yieldedRest = beam.restLength;
    expect(yieldedRest).toBeGreaterThan(1.0002);
    expect(body.totalPlasticBeams).toBeGreaterThan(0);

    // Unload: elastic strain recovers, permanent extension stays.
    for (let i = 0; i < 1200; i++) {
      body.nodes[b].force.set(0, 0, 0);
      body.step(1 / 480, { substeps: 1, gravity: 0, iterations: 6, enableFatigue: false, enableDamage: true });
    }
    expect(beam.broken).toBe(false);
    expect(beam.restLength).toBeCloseTo(yieldedRest, 4);
    const length = body.nodes[b].pos.x - body.nodes[a].pos.x;
    expect(length).toBeGreaterThan(1.0002);
    expect(Math.abs(length - beam.restLength)).toBeLessThan(2e-3);
  });

  it('crash impact sets flags, breaks structure, produces plastic deformation and settles without NaN', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('crash');
    let maxSpeed = 0;
    for (let i = 0; i < 195; i++) {
      sim.step(DT);
      maxSpeed = Math.max(maxSpeed, sim.telemetry.tas);
      const nodes = sim.aircraft.body.nodes;
      for (const n of nodes) {
        if (!n.collides || n.grounded) continue;
        expect(n.pos.y - n.radius).toBeGreaterThan(-0.03);
      }
    }
    const t = sim.telemetry;
    expect(sim.crashed).toBe(true);
    expect(t.crashed).toBe(true);
    expect(maxSpeed).toBeGreaterThan(45);
    expect(t.brokenBeams).toBeGreaterThan(150);
    expect(t.integrity).toBeLessThan(0.9);
    expect(t.plasticBeams).toBeGreaterThan(20);
    expect(t.maxPlasticStrain).toBeGreaterThan(0.01);
    expect(t.tas).toBeLessThan(40);
    expect(Number.isFinite(t.altitude)).toBe(true);
    expect(Number.isFinite(t.gLoad)).toBe(true);
    for (const n of sim.aircraft.body.nodes) {
      expect(Number.isFinite(n.pos.x + n.pos.y + n.pos.z + n.vel.x + n.vel.y + n.vel.z)).toBe(true);
    }
    // Some primary fittings and skin members are lost, not just one local member.
    const brokenRoots = sim.aircraft.body.beams.filter((bm) => bm.broken && bm.kind === 'joint').length;
    expect(brokenRoots).toBeGreaterThan(3);
  }, 60000);

  it('rig holds 100/120/150% DLL with plastic wing beams and no wing failure', () => {
    const sim = new FlightSimulator();
    sim.loadScenario('rig');
    for (let i = 0; i < 60 * 23.8; i++) sim.step(DT);
    const t = sim.telemetry;
    const cp = (pct: number) => sim.rigCheckpoints.find((c) => c.pct === pct);
    const cp100 = cp(100);
    const cp120 = cp(120);
    const cp150 = cp(150);
    expect(cp100?.recorded).toBe(true);
    expect(cp100?.passed).toBe(true);
    expect(cp120?.recorded).toBe(true);
    expect(cp120?.passed).toBe(true);
    expect(cp150?.recorded).toBe(true);
    expect(cp150?.passed).toBe(true);
    expect(cp150?.brokenWing).toBe(0);
    expect(cp150?.plasticWing ?? 0).toBeGreaterThan(0);
    expect(t.rigAppliedPct).toBeGreaterThan(149);
    expect(t.rigBrokenWing).toBe(0);
    expect(t.brokenBeams).toBe(0);
    expect(t.rigTipDeflectionCm).toBeGreaterThan(25);
    expect(t.rigTipDeflectionCm).toBeLessThan(55);
    expect(t.rigMaxWingStressPct).toBeLessThan(80);
    expect(t.rigMaxWingStressPct).toBeGreaterThan(45);
    expect(sim.log.some((l) => l.level === 'success' && l.text.includes('150% DLL held'))).toBe(true);
  }, 120000);
});
