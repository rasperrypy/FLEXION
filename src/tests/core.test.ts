import { describe, expect, it } from 'vitest';
import { SoftBody } from '../physics/SoftBody';
import { createAircraft } from '../physics/Aircraft';
import { sampleGround } from '../physics/World';

describe('SoftBody core', () => {
  it('axial elastic extension follows XPBD compliance and unloads to rest', () => {
    const body = new SoftBody();
    const a = body.addNode('rig', 0, 0, 0, 1, 0.1);
    const b = body.addNode('rig', 1, 0, 0, 1, 0.1);
    const beam = body.addBeam(a, b, 'frame', 1e-4, { component: 'rig' });
    body.finalize();
    body.setPinned(a, true);
    // 100 N tension along +X on b.
    for (let i = 0; i < 480; i++) {
      body.nodes[b].force.set(100, 0, 0);
      body.step(1 / 480, { substeps: 1, gravity: 0, iterations: 4 });
    }
    const bm = body.beams[beam];
    const mat = bm.material;
    const k = (mat.E * 1e-4) / 1.0;
    const extension = body.nodes[b].pos.x - body.nodes[a].pos.x - 1;
    const expected = 100 / k;
    expect(Math.abs(extension - expected) / expected).toBeLessThan(0.08);
    expect(bm.plasticStrain).toBe(0);
    // Unload
    for (let i = 0; i < 960; i++) {
      body.nodes[b].force.set(0, 0, 0);
      body.step(1 / 480, { substeps: 1, gravity: 0, iterations: 4 });
    }
    expect(Math.abs(body.nodes[b].pos.x - body.nodes[a].pos.x - 1)).toBeLessThan(5e-4);
    expect(bm.broken).toBe(false);
  });

  it('returns NaN? no: AF-01 builds with expected node/beam counts and mass', () => {
    const ac = createAircraft();
    expect(ac.body.nodes.length).toBeGreaterThan(180);
    expect(ac.body.beams.length).toBeGreaterThan(700);
    expect(ac.body.totalMass()).toBeCloseTo(1000, 1);
    expect(ac.strips.length).toBeGreaterThan(30);
    const cm = ac.body.centerOfMass();
    console.log(
      'AF-01:',
      ac.body.nodes.length,
      'nodes',
      ac.body.beams.length,
      'beams',
      ac.strips.length,
      'strips',
      'mass',
      ac.body.totalMass().toFixed(1),
      'CG',
      cm.x.toFixed(3),
      cm.y.toFixed(3),
      cm.z.toFixed(3),
    );
    void sampleGround;
  });
});
