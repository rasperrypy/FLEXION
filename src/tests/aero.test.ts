import { describe, expect, it } from 'vitest';
import { evaluateSection, type AeroScratchResult, type SectionProps } from '../physics/Aerodynamics';

// Wing section values from the AF-01 builder. Kept local so the test checks
// the section model directly without coupling to aircraft geometry.
const wing: SectionProps = {
  a0: 5.8,
  alphaZero: -0.036,
  stallPos: 0.225,
  stallNeg: 0.195,
  stallWidth: 0.11,
  cd0: 0.0085,
  sepLift: 1.06,
};

const scratch: AeroScratchResult = { cl: 0, cd: 0, stall: 0 };

function at(deg: number, stallBonus = 0): AeroScratchResult {
  const a = (deg * Math.PI) / 180;
  evaluateSection(wing, a, a, stallBonus, scratch);
  return { ...scratch };
}

describe('section aerodynamics and stall blend', () => {
  it('is attached at low alpha, peaks near the critical angle, then loses lift and gains drag smoothly', () => {
    let peakCl = -Infinity;
    let peakDeg = 0;
    let prevCl = at(-5).cl;
    let maxClStep = 0;
    let maxCdStep = 0;
    let prevCd = at(-5).cd;

    for (let deg = -5; deg <= 35.001; deg += 0.25) {
      const r = at(deg);
      expect(Number.isFinite(r.cl)).toBe(true);
      expect(Number.isFinite(r.cd)).toBe(true);
      expect(Number.isFinite(r.stall)).toBe(true);
      expect(r.stall).toBeGreaterThanOrEqual(0);
      expect(r.stall).toBeLessThanOrEqual(1);
      if (r.cl > peakCl) {
        peakCl = r.cl;
        peakDeg = deg;
      }
      if (deg > -5) {
        maxClStep = Math.max(maxClStep, Math.abs(r.cl - prevCl));
        maxCdStep = Math.max(maxCdStep, Math.abs(r.cd - prevCd));
      }
      prevCl = r.cl;
      prevCd = r.cd;
    }

    // Lift rises through attached flow, peaks near stall and is partly retained
    // as a flat plate at very high alpha.
    expect(peakDeg).toBeGreaterThanOrEqual(11);
    expect(peakDeg).toBeLessThanOrEqual(22);
    expect(peakCl).toBeGreaterThan(1.05);
    expect(peakCl).toBeLessThan(1.75);

    const low = at(4);
    expect(low.stall).toBe(0);
    expect(low.cl).toBeGreaterThan(0.25);
    expect(low.cd).toBeLessThan(0.03);

    const post = at(26);
    expect(post.stall).toBeGreaterThan(0.9);
    expect(post.cl).toBeLessThan(peakCl * 0.8);
    expect(post.cl).toBeLessThan(1.0);
    expect(post.cd).toBeGreaterThan(0.2);
    expect(post.cd).toBeGreaterThan(low.cd * 6);

    // The transition is a smooth blend, not a binary switch.
    expect(maxClStep).toBeLessThan(0.1);
    expect(maxCdStep).toBeLessThan(0.06);
  });

  it('has a negative-angle stall branch with symmetric drag growth', () => {
    const pos = at(26);
    const neg = at(-26);
    expect(neg.stall).toBeGreaterThan(0.9);
    expect(neg.cl).toBeLessThan(-0.3);
    expect(neg.cd).toBeGreaterThan(0.2);
    expect(Math.abs(neg.cd - pos.cd)).toBeLessThan(0.12);
  });

  it('stall fraction grows monotonically through the break and a stall bonus delays onset', () => {
    let prev = -1;
    for (let deg = 13; deg <= 28.001; deg += 1) {
      const s = at(deg).stall;
      expect(s).toBeGreaterThanOrEqual(prev - 1e-9);
      prev = s;
    }
    const base = at(16).stall;
    const delayed = at(16, 0.1).stall; // +5.7 deg flap/control stall bonus
    expect(base).toBeGreaterThan(0.02);
    expect(delayed).toBeLessThan(base);
    expect(delayed).toBe(0);
  });
});
