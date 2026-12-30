import { Vector3 } from 'three';
import type { Atmosphere } from './Atmosphere';
import type { SoftBody } from './SoftBody';

export type ControlKey =
  | 'none'
  | 'aileronL'
  | 'aileronR'
  | 'flapL'
  | 'flapR'
  | 'elevator'
  | 'rudder';

export interface ControlDeflections {
  aileronL: number; // rad, + = trailing edge down (more lift)
  aileronR: number;
  flapL: number;
  flapR: number;
  elevator: number; // rad, + = trailing edge down on tail (nose down)
  rudder: number; // rad, + = trailing edge toward fin +normal (yaw right)
  throttle: number; // 0..1
  engineOn: boolean;
}

export interface SectionProps {
  /** 2D lift curve slope, 1/rad. */
  a0: number;
  /** Zero-lift angle of attack, rad. */
  alphaZero: number;
  /** Positive stall angle, rad (total geometric alpha). */
  stallPos: number;
  /** Negative stall angle magnitude, rad. */
  stallNeg: number;
  /** Blend width from attached to separated flow, rad. */
  stallWidth: number;
  /** Profile drag coefficient. */
  cd0: number;
  /** Separated flat-plate lift relief factor. */
  sepLift: number;
}

export interface AeroStrip {
  id: number;
  surface: 'wing' | 'htail' | 'vtail';
  side: -1 | 1 | 0;
  bay: number;
  sub: number;
  control: ControlKey;
  controlGain: number; // flap effectiveness tau
  segmentKey: string;
  section: SectionProps;
  incidence: number; // rad, added to alpha
  groundEffectSpan: number;
  hingeFraction: number;
  /** Live geometry, updated by the aircraft before each aero solve. */
  pA: Vector3; // left bound-vortex endpoint at quarter chord
  pB: Vector3; // right bound-vortex endpoint at quarter chord
  pC: Vector3; // control point
  pMid: Vector3; // force application / reference point
  eChord: Vector3; // unit LE->TE
  eSpan: Vector3; // unit left->right (or root->tip for fin)
  eNormal: Vector3; // eChord x eSpan, points toward positive lift
  chord: number;
  width: number;
  area: number;
  active: boolean;
  attachNodes: number[];
  attachWeights: number[];
  /** Outputs for visualization and telemetry. */
  gamma: number;
  alphaEff: number; // rad, effective section angle including incidence/control
  alphaGeom: number;
  cl: number;
  cd: number;
  stall: number; // 0 attached .. 1 fully separated
  localSpeed: number;
  q: number;
  lift: number; // signed, N
  drag: number;
  force: Vector3;
  effectiveWind: Vector3;
  induced: Vector3;
}

export interface FuselageAero {
  frontPos: Vector3;
  rearPos: Vector3;
  centerPos: Vector3;
  centerVel: Vector3;
  attachCenter: number[];
  weightsCenter: number[];
  areaRef: number;
  cdAxial: number;
  areaCross: number;
  cdCross: number;
}

export interface Slipstream {
  origin: Vector3;
  axis: Vector3;
  radius: number;
  delta: number;
}

export interface PropellerState {
  origin: Vector3;
  axis: Vector3;
  radius: number;
  blades: number;
  radialElements: number;
  chordRoot: number;
  chordTip: number;
  twist: number; // rad, extra pitch at root vs 75% radius
  pitchMin: number;
  pitchMax: number;
  beta75: number;
  targetOmega: number;
  maxPower: number;
  maxTorque: number;
  inertia: number;
  omega: number;
  angle: number;
  attachNodes: number[];
  attachWeights: number[];
  reactionTop: number;
  reactionBottom: number;
  // Outputs
  thrust: number;
  torqueProp: number;
  torqueEngine: number;
  efficiency: number;
  rpm: number;
  wash: Slipstream;
}

export interface AeroScratchResult {
  cl: number;
  cd: number;
  stall: number;
}

/** Spanwise-effective widening of the attached-to-separated blend. */
export const STALL_BLEND_SCALE = 1.6;

/** Shared section coefficient model: attached flow blended to flat-plate flow. */
export function evaluateSection(
  p: SectionProps,
  alphaAtt: number,
  alphaSep: number,
  stallBonus: number,
  out: AeroScratchResult,
  stallOverride = -1,
): void {
  const posThresh = p.stallPos + stallBonus;
  const negThresh = p.stallNeg + stallBonus * 0.55;
  // The raw section stall width is widened so the coupled wing does not snap
  // between attached and separated branches at coarse strip spacing. The
  // blend stays a continuous smoothstep over roughly 10 degrees.
  const width = p.stallWidth * STALL_BLEND_SCALE;
  let s = 0;
  if (stallOverride >= 0) {
    s = stallOverride > 1 ? 1 : stallOverride;
  } else if (alphaAtt > posThresh) {
    const t = Math.min(1, (alphaAtt - posThresh) / width);
    s = t * t * (3 - 2 * t);
  } else if (alphaAtt < -negThresh) {
    const t = Math.min(1, (-alphaAtt - negThresh) / width);
    s = t * t * (3 - 2 * t);
  }
  let clAtt = p.a0 * (alphaAtt - p.alphaZero);
  if (clAtt > 2.2) clAtt = 2.2;
  else if (clAtt < -2.2) clAtt = -2.2;
  const clSep = p.sepLift * Math.sin(2 * alphaSep);
  const cl = clAtt + (clSep - clAtt) * s;
  const sinSep = Math.sin(alphaSep);
  const cdSep = 1.18 * sinSep * sinSep + 0.06;
  let cd = p.cd0 + 0.012 * clAtt * clAtt * (1 - s) + cdSep * s;
  if (cd < 0.004) cd = 0.004;
  out.cl = cl;
  out.cd = cd;
  out.stall = s;
}

// ---------------------------------------------------------------------------
// Numeric vortex-segment helpers (no allocations)
// ---------------------------------------------------------------------------

const FOUR_PI = 4 * Math.PI;
/**
 * Viscous vortex-core radius (m). Real wakes have a finite core, and the
 * finite radius keeps a wake leg from producing a singular spike when it
 * passes close to a downstream control point (for example the wing wake
 * crossing the horizontal tail near its root).
 */
const VORTEX_CORE2 = 0.2 * 0.2;
/**
 * Trailing wakes sink below the wing plane as the aircraft generates lift.
 * Without this deflection the horizontal tail (mounted near wing height on the
 * low-wing AF-01) sits inside the discrete wake sheet: individual vortex legs
 * pass within centimetres of tail strips and create large, alternating
 * up/downwash spikes. A small downward wake slope makes the tail sample the
 * smooth, finite downwash above the wake.
 */
const WAKE_DOWN_SLOPE = 0.055;

/** Adds velocity induced at P by a finite vortex segment A->B of strength gamma. */
function addSegmentVelocity(
  ax: number,
  ay: number,
  az: number,
  bx: number,
  by: number,
  bz: number,
  px: number,
  py: number,
  pz: number,
  gamma: number,
  out: Vector3,
): void {
  const rx = bx - ax;
  const ry = by - ay;
  const rz = bz - az;
  const r1x = px - ax;
  const r1y = py - ay;
  const r1z = pz - az;
  const r2x = px - bx;
  const r2y = py - by;
  const r2z = pz - bz;

  const cx = ry * r1z - rz * r1y;
  const cy = rz * r1x - rx * r1z;
  const cz = rx * r1y - ry * r1x;
  const c2 = cx * cx + cy * cy + cz * cz;
  if (c2 < 1e-12) return;

  const l1 = Math.sqrt(r1x * r1x + r1y * r1y + r1z * r1z);
  const l2 = Math.sqrt(r2x * r2x + r2y * r2y + r2z * r2z);
  if (l1 < 1e-7 || l2 < 1e-7) return;
  const dot1 = r1x * rx + r1y * ry + r1z * rz;
  const dot2 = r2x * rx + r2y * ry + r2z * rz;
  const bracket = dot1 / l1 - dot2 / l2;
  const k = (gamma / FOUR_PI) * bracket / (c2 + VORTEX_CORE2);
  out.x += cx * k;
  out.y += cy * k;
  out.z += cz * k;
}

/**
 * Velocity induced by the two trailing legs of a horseshoe vortex. The bound
 * segment A->B and the leg endpoints sit at the quarter-chord line; the
 * collocation point is at three-quarter chord.
 *
 * The bound segment is deliberately omitted. In lifting-line theory the local
 * two-dimensional bound-vortex effect at the collocation point is already
 * contained in the section lift-curve slope a0, so adding it here would count
 * the chordwise self-induction twice and roughly halve the wing lift slope.
 * The trailing legs still provide finite-span downwash, wake carry-over to the
 * tail, mutual interference between strips and the basis for induced drag.
 */
function addWakeVelocity(
  ax: number,
  ay: number,
  az: number,
  bx: number,
  by: number,
  bz: number,
  wx: number,
  wy: number,
  wz: number,
  wakeLength: number,
  px: number,
  py: number,
  pz: number,
  gamma: number,
  out: Vector3,
  includeLegB = true,
  includeLegA = true,
): void {
  // Trailing leg B -> B + wL.
  if (includeLegB) {
    const bfx = bx + wx * wakeLength;
    const bfy = by + wy * wakeLength;
    const bfz = bz + wz * wakeLength;
    addSegmentVelocity(bx, by, bz, bfx, bfy, bfz, px, py, pz, gamma, out);
  }
  // Trailing leg A + wL -> A (same circulation direction around the ring).
  if (includeLegA) {
    const afx = ax + wx * wakeLength;
    const afy = ay + wy * wakeLength;
    const afz = az + wz * wakeLength;
    addSegmentVelocity(afx, afy, afz, ax, ay, az, px, py, pz, gamma, out);
  }
}

/** Blade-element evaluation of a propeller at a given advance speed, rpm and pitch. */
export function evaluatePropeller(
  prop: PropellerState,
  va: number,
  omega: number,
  rho: number,
  beta75 = prop.beta75,
  out: { thrust: number; torque: number } = { thrust: 0, torque: 0 },
): { thrust: number; torque: number } {
  const blades = prop.blades;
  const elems = prop.radialElements;
  const R = prop.radius;
  const dr = R / elems;
  let thrust = 0;
  let qProp = 0;
  for (let j = 0; j < elems; j++) {
    const rNorm = (j + 0.5) / elems;
    const r = rNorm * R;
    const chord = prop.chordRoot + (prop.chordTip - prop.chordRoot) * rNorm;
    const beta = beta75 + prop.twist * (0.75 - rNorm);
    const ut = omega * r;
    const w = Math.hypot(va, ut);
    if (w < 0.5) continue;
    const phi = Math.atan2(va, ut);
    const alpha = beta - phi;
    const aSt = 0.23;
    const aW = 0.12;
    let s = 0;
    if (alpha > aSt) {
      const t = Math.min(1, (alpha - aSt) / aW);
      s = t * t * (3 - 2 * t);
    } else if (alpha < -aSt) {
      const t = Math.min(1, (-alpha - aSt) / aW);
      s = t * t * (3 - 2 * t);
    }
    const clAtt = Math.max(-1.8, Math.min(1.8, 5.9 * alpha));
    const clSep = 0.85 * Math.sin(2 * alpha);
    const cl = clAtt + (clSep - clAtt) * s;
    const cd = 0.022 + 0.055 * cl * cl + s * 0.8 * Math.sin(alpha) * Math.sin(alpha);
    const qdyn = 0.5 * rho * w * w * chord * dr * blades;
    thrust += qdyn * (cl * Math.cos(phi) - cd * Math.sin(phi));
    qProp += qdyn * (cl * Math.sin(phi) + cd * Math.cos(phi)) * r;
  }
  out.thrust = thrust;
  out.torque = qProp;
  return out;
}

/** Solve the blade pitch that absorbs a target torque at a given speed and rpm. */
export function solvePropellerBeta(
  prop: PropellerState,
  va: number,
  omega: number,
  targetTorque: number,
  rho: number,
): number {
  const out = { thrust: 0, torque: 0 };
  let lo = prop.pitchMin;
  let hi = prop.pitchMax;
  if (evaluatePropeller(prop, va, omega, rho, lo, out).torque >= targetTorque) return lo;
  if (evaluatePropeller(prop, va, omega, rho, hi, out).torque <= targetTorque) return hi;
  for (let i = 0; i < 26; i++) {
    const mid = (lo + hi) * 0.5;
    const q = evaluatePropeller(prop, va, omega, rho, mid, out).torque;
    if (q < targetTorque) lo = mid;
    else hi = mid;
  }
  return (lo + hi) * 0.5;
}

/**
 * Nonlinear lifting-line / strip aerodynamics over the deformed lattice.
 *
 * For every active strip:
 *   w0 = wind + propwash - structural velocity
 *   alpha_geom = atan2(w0 . n + u_induced . n, -w0 . e_chord)
 *   alpha_att  = alpha_geom + incidence + tau * delta_control
 *   Cl, Cd     = attached flow blended to flat-plate separated flow
 *   Gamma      = 0.5 * V_perp * c * Cl       (fixed point with downwash)
 *   F_lift     = rho * Gamma * (W_eff x e_span) * width
 *   F_drag     = q * c * width * Cd * w0_hat
 *
 * The influence matrix is built with finite vortex segments, so induced drag,
 * finite-wing lift reduction, wing-tail downwash and ground effect all emerge
 * from the same geometry that carries the structural loads.
 */
export class AerodynamicSolver {
  strips: AeroStrip[] = [];
  fuselage: FuselageAero | null = null;
  propellers: PropellerState[] = [];

  iterations = 110;
  relaxation = 0.03;
  wakeLength = 160;
  lastResidual = 0;
  lastActiveCount = 0;

  private n = 0;
  private gamma = new Float64Array(0);
  private gammaNew = new Float64Array(0);
  private gammaTarget = new Float64Array(0);
  private activeIds = new Int32Array(0);
  private activeCount = 0;
  /** Raw / spanwise-mixed normal induced velocity per active strip (m/s). */
  private unRaw = new Float64Array(0);
  private unSmooth = new Float64Array(0);
  private unTmp = new Float64Array(0);
  /** Spanwise neighbours in active-strip index space (-1 at a row end). */
  private prevAi = new Int32Array(0);
  private nextAi = new Int32Array(0);
  /** Scratch for section angles, clamped downwash and mixed stall state. */
  private alphaAttArr = new Float64Array(0);
  private alphaSepArr = new Float64Array(0);
  private sLocal = new Float64Array(0);
  private sMix = new Float64Array(0);
  private sMixTmp = new Float64Array(0);
  private unCArr = new Float64Array(0);
  /** Root-fuselage wake leg suppression: 0 none, 1 skip leg A, 2 skip leg B. */
  private skipRootLeg = new Uint8Array(0);
  private w0: Vector3[] = [];
  private ctrlShift = new Float64Array(0);
  private flapBonus = new Float64Array(0);
  private isFlap = new Uint8Array(0);
  private influence = new Float64Array(0);
  private w0Hat: Vector3[] = [];
  private groundFactor = new Float64Array(0);
  private secOut: AeroScratchResult = { cl: 0, cd: 0, stall: 0 };

  private tmpWind = new Vector3();
  private tmpV = new Vector3();
  private tmpWeff = new Vector3();
  private tmpForce = new Vector3();
  private tmpLift = new Vector3();
  private tmpUVel = new Vector3();
  private tmpVel = new Vector3();
  private tmpCross = new Vector3();

  setStrips(strips: AeroStrip[]): void {
    this.strips = strips;
    const n = strips.length;
    this.n = n;
    this.gamma = new Float64Array(n);
    this.gammaNew = new Float64Array(n);
    this.gammaTarget = new Float64Array(n);
    this.activeIds = new Int32Array(n);
    this.ctrlShift = new Float64Array(n);
    this.flapBonus = new Float64Array(n);
    this.isFlap = new Uint8Array(n);
    this.w0 = Array.from({ length: n }, () => new Vector3());
    this.w0Hat = Array.from({ length: n }, () => new Vector3());
    this.influence = new Float64Array(n * n);
    this.groundFactor = new Float64Array(n);
    this.unRaw = new Float64Array(n);
    this.unSmooth = new Float64Array(n);
    this.unTmp = new Float64Array(n);
    this.prevAi = new Int32Array(n);
    this.nextAi = new Int32Array(n);
    this.alphaAttArr = new Float64Array(n);
    this.alphaSepArr = new Float64Array(n);
    this.sLocal = new Float64Array(n);
    this.sMix = new Float64Array(n);
    this.sMixTmp = new Float64Array(n);
    this.unCArr = new Float64Array(n);
    this.skipRootLeg = new Uint8Array(n);
    // The wing and stabilizer pass through the fuselage. Their left and right
    // halves join at the root, so the inboard trailing leg of the root strip
    // on each side is not a physical free vortex. Leaving those two legs in
    // creates a spurious root horseshoe across the fuselage gap whose wake
    // cuts through the tail root; omitting them makes the two halves act as
    // one continuous lifting surface.
    for (const s of strips) {
      if ((s.surface === 'wing' || s.surface === 'htail') && s.bay === 0 && s.sub === 0) {
        this.skipRootLeg[s.id] = s.side < 0 ? 2 : 1;
      }
    }
    for (const s of strips) {
      s.gamma = 0;
      s.force.set(0, 0, 0);
    }
  }

  /** Clear solver memory of previous flight (used when resetting scenarios). */
  resetState(): void {
    this.gamma.fill(0);
    this.gammaNew.fill(0);
    this.gammaTarget.fill(0);
    for (const s of this.strips) {
      s.gamma = 0;
      s.cl = 0;
      s.cd = 0;
      s.stall = 0;
      s.alphaEff = 0;
      s.alphaGeom = 0;
      s.localSpeed = 0;
      s.q = 0;
      s.lift = 0;
      s.drag = 0;
      s.force.set(0, 0, 0);
      s.effectiveWind.set(0, 0, 0);
      s.induced.set(0, 0, 0);
    }
  }

  private addWash(wind: Vector3, pos: Vector3, slip: Slipstream | null): void {
    if (!slip || slip.delta <= 0.01) return;
    // pos relative to propeller origin
    const rx = pos.x - slip.origin.x;
    const ry = pos.y - slip.origin.y;
    const rz = pos.z - slip.origin.z;
    const d = rx * slip.axis.x + ry * slip.axis.y + rz * slip.axis.z;
    if (d > -0.05) return; // upstream or in prop plane
    const axialDist = -d;
    const rrX = rx - slip.axis.x * d;
    const rrY = ry - slip.axis.y * d;
    const rrZ = rz - slip.axis.z * d;
    const radial = Math.sqrt(rrX * rrX + rrY * rrY + rrZ * rrZ);
    // Slight contraction of the slipstream tube, smooth edge falloff.
    const rEff = slip.radius * Math.max(0.72, 0.94 - 0.035 * (axialDist / slip.radius));
    const edge = radial / rEff;
    if (edge >= 1) return;
    let fall = 1;
    if (edge > 0.72) {
      const t = (edge - 0.72) / 0.28;
      fall = 1 - t * t * (3 - 2 * t);
    }
    const decay = Math.max(0.5, 1 - 0.085 * (axialDist / slip.radius));
    const v = -slip.delta * fall * decay;
    wind.x += slip.axis.x * v;
    wind.y += slip.axis.y * v;
    wind.z += slip.axis.z * v;
  }

  /** Link adjacent active strips along each lifting surface for spanwise mixing. */
  private buildNeighbours(): void {
    const count = this.activeCount;
    for (let ai = 0; ai < count; ai++) {
      this.prevAi[ai] = -1;
      this.nextAi[ai] = -1;
    }
    const order: number[] = [];
    for (let ai = 0; ai < count; ai++) order.push(ai);
    const strips = this.strips;
    const rank = (s: AeroStrip): number => (s.surface === 'wing' ? 0 : s.surface === 'htail' ? 1 : 2);
    order.sort((a, b) => {
      const sa = strips[this.activeIds[a]];
      const sb = strips[this.activeIds[b]];
      return rank(sa) - rank(sb) || sa.side - sb.side || sa.bay - sb.bay || sa.sub - sb.sub;
    });
    for (let k = 1; k < order.length; k++) {
      const a = order[k - 1];
      const b = order[k];
      const sa = strips[this.activeIds[a]];
      const sb = strips[this.activeIds[b]];
      if (sa.surface === sb.surface && sa.side === sb.side) {
        this.nextAi[a] = b;
        this.prevAi[b] = a;
      }
    }
  }

  /** Three-point spanwise mixing that preserves constant and linear fields. */
  private mixSpanwise(src: Float64Array, dst: Float64Array, count: number): void {
    for (let ai = 0; ai < count; ai++) {
      const p = this.prevAi[ai];
      const q = this.nextAi[ai];
      const up = p >= 0 ? src[p] : src[ai];
      const uq = q >= 0 ? src[q] : src[ai];
      dst[ai] = 0.5 * src[ai] + 0.25 * up + 0.25 * uq;
    }
  }

  /**
   * Damp spanwise-linear modes on the empennage. On the short-span horizontal
   * tail and fin the discrete horseshoe wake has a self-induction eigenvalue
   * above one for a linear (up on one side, down on the other) load mode; the
   * linear-preserving filter cannot remove it, and the fixed-point iteration
   * then grows a nonphysical rolling/yawing load on the tail. A real low-aspect
   * ratio tail sees nearly uniform self-downwash, so blend that portion of the
   * induced field toward the surface mean. The wing is left untouched.
   */
  private mixEmpennageMean(src: Float64Array, count: number): void {
    const id = this.activeIds;
    const strips = this.strips;
    let hN = 0, hSum = 0, vN = 0, vSum = 0;
    for (let ai = 0; ai < count; ai++) {
      const surf = strips[id[ai]].surface;
      if (surf === 'htail') {
        hSum += src[ai];
        hN++;
      } else if (surf === 'vtail') {
        vSum += src[ai];
        vN++;
      }
    }
    if (hN === 0 && vN === 0) return;
    const hMean = hN > 0 ? hSum / hN : 0;
    const vMean = vN > 0 ? vSum / vN : 0;
    const w = 1.0;
    for (let ai = 0; ai < count; ai++) {
      const surf = strips[id[ai]].surface;
      if (surf === 'htail') src[ai] = (1 - w) * src[ai] + w * hMean;
      else if (surf === 'vtail') src[ai] = (1 - w) * src[ai] + w * vMean;
    }
  }

  /** Main aerodynamic update. Resets node.aero forces and distributes new loads. */
  compute(
    body: SoftBody,
    env: Atmosphere,
    controls: ControlDeflections,
    dt: number,
    usePropeller = true,
  ): void {
    const nodes = body.nodes;
    for (let i = 0; i < nodes.length; i++) nodes[i].aero.set(0, 0, 0);

    // 1. Propulsion first (its slipstream feeds the lifting surfaces).
    let slip: Slipstream | null = null;
    if (usePropeller && this.propellers.length > 0) {
      for (const prop of this.propellers) this.updatePropeller(body, env, prop, controls, dt);
      slip = this.propellers[0].wash;
    }

    // 2. Fuselage drag.
    if (this.fuselage) this.applyFuselageDrag(body, env, this.fuselage, slip);

    // 3. Gather active strips.
    const strips = this.strips;
    const N = this.n;
    let activeCount = 0;
    for (let i = 0; i < N; i++) {
      const s = strips[i];
      s.active = false;
      if (body.getSegmentIntegrity(s.segmentKey) < 0.34) {
        s.force.set(0, 0, 0);
        s.gamma = 0;
        s.stall = 0;
        s.cl = 0;
        s.cd = 0;
        continue;
      }
      if (!(s.chord > 0.04 && s.width > 0.01 && Number.isFinite(s.chord))) continue;
      // Sanity: reject wildly exploded strips.
      if (s.chord > 6 || s.width > 5) continue;
      const spanLen = s.eSpan.lengthSq();
      if (!(spanLen > 0.5)) continue;
      s.active = true;
      this.activeIds[activeCount++] = i;
    }
    this.activeCount = activeCount;
    this.lastActiveCount = activeCount;
    if (activeCount === 0) {
      this.lastResidual = 0;
      return;
    }
    this.buildNeighbours();

    // 4. Local free-stream at every active strip, and influence matrix.
    for (let ai = 0; ai < activeCount; ai++) {
      const id = this.activeIds[ai];
      const s = strips[id];
      // Structural velocity at the force centroid.
      this.tmpVel.set(0, 0, 0);
      for (let k = 0; k < s.attachNodes.length; k++) {
        const node = nodes[s.attachNodes[k]];
        this.tmpVel.addScaledVector(node.vel, s.attachWeights[k]);
      }
      env.windAt(s.pMid.x, s.pMid.y, s.pMid.z, this.tmpWind);
      this.addWash(this.tmpWind, s.pMid, slip);
      const w = this.w0[ai];
      w.copy(this.tmpWind).sub(this.tmpVel);
      const sp = w.length();
      if (sp > 1e-5) {
        this.w0Hat[ai].copy(w).multiplyScalar(1 / sp);
      } else {
        // No flow: wake trails chordwise.
        this.w0Hat[ai].copy(s.eChord).multiplyScalar(-1);
        if (this.w0Hat[ai].lengthSq() < 0.5) this.w0Hat[ai].set(1, 0, 0);
      }
      // Sink the trailing wake gently below the wing plane (see constant note).
      this.w0Hat[ai].y -= WAKE_DOWN_SLOPE;
      this.w0Hat[ai].normalize();

      // Control effectiveness for this strip.
      let delta = 0;
      switch (s.control) {
        case 'aileronL':
          delta = controls.aileronL;
          break;
        case 'aileronR':
          delta = controls.aileronR;
          break;
        case 'flapL':
          delta = controls.flapL;
          break;
        case 'flapR':
          delta = controls.flapR;
          break;
        case 'elevator':
          delta = controls.elevator;
          break;
        case 'rudder':
          delta = controls.rudder;
          break;
        default:
          delta = 0;
      }
      const shift = s.controlGain * delta;
      this.ctrlShift[ai] = shift;
      const flap = s.control === 'flapL' || s.control === 'flapR';
      this.isFlap[ai] = flap ? 1 : 0;
      this.flapBonus[ai] = flap ? Math.min(0.085, 0.22 * Math.abs(shift)) : 0;

      // Ground effect factor for the receiving strip.
      const height = Math.max(0.25, s.pMid.y);
      const span = Math.max(1.5, s.groundEffectSpan);
      const gf = 1 - 0.3 * Math.exp(-Math.pow((2 * height) / span, 2));
      this.groundFactor[ai] = gf;
    }

    // Influence matrix: normal induced velocity per unit circulation.
    for (let ai = 0; ai < activeCount; ai++) {
      const si = strips[this.activeIds[ai]];
      const px = si.pC.x;
      const py = si.pC.y;
      const pz = si.pC.z;
      const nx = si.eNormal.x;
      const ny = si.eNormal.y;
      const nz = si.eNormal.z;
      const gf = this.groundFactor[ai];
      for (let aj = 0; aj < activeCount; aj++) {
        const sj = strips[this.activeIds[aj]];
        const wh = this.w0Hat[aj];
        // Start the wake at the 3/4-chord line, like the collocation point:
        // in lifting-line theory the semi-infinite trailing legs are evaluated
        // in the Trefftz plane at the control point, not half a chord upstream.
        // The quarter-chord offset previously doubled the finite-span downwash
        // and let a wake leg pass through the 3/4-chord point of a tall fin
        // strip at moderate angle of attack (huge spurious side force).
        const shx = sj.pC.x - sj.pMid.x;
        const shy = sj.pC.y - sj.pMid.y;
        const shz = sj.pC.z - sj.pMid.z;
        const rootSkip = this.skipRootLeg[sj.id];
        this.tmpUVel.set(0, 0, 0);
        addWakeVelocity(
          sj.pA.x + shx,
          sj.pA.y + shy,
          sj.pA.z + shz,
          sj.pB.x + shx,
          sj.pB.y + shy,
          sj.pB.z + shz,
          wh.x,
          wh.y,
          wh.z,
          this.wakeLength,
          px,
          py,
          pz,
          1,
          this.tmpUVel,
          rootSkip !== 2,
          rootSkip !== 1,
        );
        this.influence[ai * activeCount + aj] =
          (this.tmpUVel.x * nx + this.tmpUVel.y * ny + this.tmpUVel.z * nz) * gf;
      }
    }

    // 5. Fixed-point lifting-line iterations.
    // Warm start from the previous solution if available.
    for (let ai = 0; ai < activeCount; ai++) {
      const id = this.activeIds[ai];
      const g = this.gamma[id];
      this.gammaNew[ai] = Number.isFinite(g) ? g * 0.85 : 0;
    }
    const omega = this.relaxation;
    let residual = 0;
    for (let iter = 0; iter < this.iterations; iter++) {
      residual = 0;
      // Raw normal induced velocity at every collocation point.
      for (let ai = 0; ai < activeCount; ai++) {
        let un = 0;
        const row = ai * activeCount;
        for (let aj = 0; aj < activeCount; aj++) un += this.influence[row + aj] * this.gammaNew[aj];
        this.unRaw[ai] = un;
      }
      // Spanwise mixing: blend each strip's induced downwash with its two
      // spanwise neighbours. A continuous vortex sheet has no grid-scale
      // upwash/downwash alternation between adjacent panels; without this
      // filter, a separated strip and its attached neighbour can reinforce
      // each other into a non-physical checkerboard stall pattern at coarse
      // strip spacing. The three-point filter is exact for spanwise-uniform
      // and linear downwash, so attached-flow and induced-drag results stay
      // unchanged while the odd/even numerical mode is damped.
      this.mixSpanwise(this.unRaw, this.unTmp, activeCount);
      this.mixSpanwise(this.unTmp, this.unSmooth, activeCount);
      this.mixEmpennageMean(this.unSmooth, activeCount);

      // First pass: section angles and local stall state.
      for (let ai = 0; ai < activeCount; ai++) {
        const id = this.activeIds[ai];
        const s = strips[id];
        const w = this.w0[ai];
        const n = s.eNormal;
        const c = s.eChord;

        let fw = w.x * c.x + w.y * c.y + w.z * c.z;
        // Regularize the chordwise speed at very low airspeed / steep angles so
        // tiny cross-flows cannot flip the section to +-90 degrees of attack.
        const speedRef = Math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
        const fwMin = 0.28 * speedRef + 0.05;
        if (fw < fwMin) fw = fwMin;
        // Bound the induced velocity so low-speed / propwash configurations
        // cannot drive the wake model into a nonphysical feedback loop.
        const unMax = 0.55 * speedRef + 0.4;
        let unC = this.unSmooth[ai];
        if (unC > unMax) unC = unMax;
        else if (unC < -unMax) unC = -unMax;
        this.unCArr[ai] = unC;
        const num = w.x * n.x + w.y * n.y + w.z * n.z + unC;
        let alphaG = Math.atan2(num, fw);
        if (alphaG > 1.45) alphaG = 1.45;
        else if (alphaG < -1.45) alphaG = -1.45;
        const shift = this.ctrlShift[ai];
        const alphaAtt = alphaG + s.incidence + shift;
        const alphaSep = alphaG + s.incidence + shift * (this.isFlap[ai] ? 0.4 : 1);
        this.alphaAttArr[ai] = alphaAtt;
        this.alphaSepArr[ai] = alphaSep;
        evaluateSection(s.section, alphaAtt, alphaSep, this.flapBonus[ai], this.secOut);
        this.sLocal[ai] = this.secOut.stall;
      }

      // Spanwise stall mixing: a finite-span stall cell cannot be narrower
      // than the strip spacing. Without it, a coarse strip can sit fully
      // separated beside a fully attached neighbour and lock in a
      // grid-dependent checkerboard. The local attached/flat-plate blend is
      // still smooth; only its spanwise progression is filtered.
      this.mixSpanwise(this.sLocal, this.sMixTmp, activeCount);
      this.mixSpanwise(this.sMixTmp, this.sMix, activeCount);
      this.mixEmpennageMean(this.sMix, activeCount);

      // Second pass: mixed stall blend, circulation target, relaxation.
      for (let ai = 0; ai < activeCount; ai++) {
        const id = this.activeIds[ai];
        const s = strips[id];
        const w = this.w0[ai];
        const n = s.eNormal;
        const sp = s.eSpan;
        const unC = this.unCArr[ai];
        evaluateSection(
          s.section,
          this.alphaAttArr[ai],
          this.alphaSepArr[ai],
          this.flapBonus[ai],
          this.secOut,
          this.sMix[ai],
        );

        // Effective section speed including normal downwash.
        const wx = w.x + n.x * unC;
        const wy = w.y + n.y * unC;
        const wz = w.z + n.z * unC;
        const wdS = wx * sp.x + wy * sp.y + wz * sp.z;
        const px = wx - sp.x * wdS;
        const py = wy - sp.y * wdS;
        const pz = wz - sp.z * wdS;
        const vPerp = Math.sqrt(px * px + py * py + pz * pz);
        let target = 0.5 * vPerp * s.chord * this.secOut.cl;
        const gammaMax = 1.6 * (vPerp + 0.2) * s.chord;
        if (target > gammaMax) target = gammaMax;
        else if (target < -gammaMax) target = -gammaMax;
        this.gammaTarget[ai] = target;
        const prev = this.gammaNew[ai];
        const next = prev + omega * (target - prev);
        const diff = Math.abs(next - prev);
        if (diff > residual) residual = diff;
        this.gammaNew[ai] = next;
      }
      // Converged solutions do not need the remaining iterations; stalled or
      // separated strips keep iterating to the full budget.
      if (iter >= 28 && residual < 2.5e-4) break;
    }
    this.lastResidual = residual;

    // 6. Final wake-induced velocity at every control point: wake-only,
    // ground-attenuated, bounded, then mixed spanwise the same way as in the
    // fixed-point iteration so the force pass uses the converged downwash.
    for (let ai = 0; ai < activeCount; ai++) {
      const id = this.activeIds[ai];
      const s = strips[id];
      const g = this.gammaNew[ai];
      this.gamma[id] = g;
      s.gamma = g;
      const u = s.induced;
      u.set(0, 0, 0);
      for (let aj = 0; aj < activeCount; aj++) {
        const sj = strips[this.activeIds[aj]];
        const gj = this.gammaNew[aj];
        if (Math.abs(gj) < 1e-7) continue;
        const wh = this.w0Hat[aj];
        const shx = sj.pC.x - sj.pMid.x;
        const shy = sj.pC.y - sj.pMid.y;
        const shz = sj.pC.z - sj.pMid.z;
        const rootSkip = this.skipRootLeg[sj.id];
        addWakeVelocity(
          sj.pA.x + shx,
          sj.pA.y + shy,
          sj.pA.z + shz,
          sj.pB.x + shx,
          sj.pB.y + shy,
          sj.pB.z + shz,
          wh.x,
          wh.y,
          wh.z,
          this.wakeLength,
          s.pC.x,
          s.pC.y,
          s.pC.z,
          gj,
          u,
          rootSkip !== 2,
          rootSkip !== 1,
        );
      }
      u.multiplyScalar(this.groundFactor[ai]);
      const w = this.w0[ai];
      const w0SpeedNow = Math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
      const uLen = u.length();
      const uMax = 0.55 * w0SpeedNow + 0.4;
      if (uLen > uMax) u.multiplyScalar(uMax / uLen);
      this.unRaw[ai] = u.dot(s.eNormal);
    }
    this.mixSpanwise(this.unRaw, this.unTmp, activeCount);
    this.mixSpanwise(this.unTmp, this.unSmooth, activeCount);
    this.mixEmpennageMean(this.unSmooth, activeCount);

    // Same section angles and spanwise stall mixing as the last iteration, so
    // the force pass reports exactly the state the circulation converged to.
    for (let ai = 0; ai < activeCount; ai++) {
      const s = strips[this.activeIds[ai]];
      const w = this.w0[ai];
      const n = s.eNormal;
      const c = s.eChord;
      let fw = w.x * c.x + w.y * c.y + w.z * c.z;
      const speedRef = Math.sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
      const fwMin = 0.28 * speedRef + 0.05;
      if (fw < fwMin) fw = fwMin;
      const unMax = 0.55 * speedRef + 0.4;
      let unC = this.unSmooth[ai];
      if (unC > unMax) unC = unMax;
      else if (unC < -unMax) unC = -unMax;
      this.unCArr[ai] = unC;
      const num = w.x * n.x + w.y * n.y + w.z * n.z + unC;
      let alphaG = Math.atan2(num, fw);
      if (alphaG > 1.45) alphaG = 1.45;
      else if (alphaG < -1.45) alphaG = -1.45;
      const shift = this.ctrlShift[ai];
      const alphaAtt = alphaG + s.incidence + shift;
      const alphaSep = alphaG + s.incidence + shift * (this.isFlap[ai] ? 0.4 : 1);
      this.alphaAttArr[ai] = alphaAtt;
      this.alphaSepArr[ai] = alphaSep;
      evaluateSection(s.section, alphaAtt, alphaSep, this.flapBonus[ai], this.secOut);
      this.sLocal[ai] = this.secOut.stall;
    }
    this.mixSpanwise(this.sLocal, this.sMixTmp, activeCount);
    this.mixSpanwise(this.sMixTmp, this.sMix, activeCount);
    this.mixEmpennageMean(this.sMix, activeCount);

    // 7. Effective angles and forces.
    for (let ai = 0; ai < activeCount; ai++) {
      const id = this.activeIds[ai];
      const s = strips[id];
      const g = this.gammaNew[ai];
      const u = s.induced;
      const w = this.w0[ai];
      const n = s.eNormal;
      const unC = this.unCArr[ai];
      // Replace only the normal component with the spanwise-mixed value.
      u.addScaledVector(n, unC - this.unRaw[ai]);
      const sp = s.eSpan;
      const c = s.eChord;
      const weff = this.tmpWeff.copy(w).add(u);
      let fw = weff.x * c.x + weff.y * c.y + weff.z * c.z;
      const speedRef = Math.sqrt(weff.x * weff.x + weff.y * weff.y + weff.z * weff.z);
      const fwMin = 0.28 * speedRef + 0.05;
      if (fw < fwMin) fw = fwMin;
      const alphaG = Math.atan2(
        weff.x * n.x + weff.y * n.y + weff.z * n.z,
        fw,
      );
      const alphaAtt = this.alphaAttArr[ai];
      evaluateSection(
        s.section,
        alphaAtt,
        this.alphaSepArr[ai],
        this.flapBonus[ai],
        this.secOut,
        this.sMix[ai],
      );
      const cl = this.secOut.cl;
      const cd = this.secOut.cd;

      // Kutta-Joukowski: F = rho * Gamma * (W_eff x span) * width.
      this.tmpLift.crossVectors(weff, sp).multiplyScalar(g * env.density * s.width);
      const liftVecMag = this.tmpLift.length();
      const liftSigned = sp.lengthSq() > 0 ? (g >= 0 ? liftVecMag : -liftVecMag) : 0;

      const w0Speed = w.length();
      const q = 0.5 * env.density * w0Speed * w0Speed;
      if (w0Speed > 1e-5) this.tmpV.copy(w).multiplyScalar(1 / w0Speed);
      else this.tmpV.copy(w);
      const dragMag = q * s.chord * s.width * cd;
      this.tmpForce.copy(this.tmpLift).addScaledVector(this.tmpV, dragMag);

      // Defensive cap against a nonphysical numerical spike.
      const f2 = this.tmpForce.lengthSq();
      const maxForce = 350000;
      if (!Number.isFinite(f2)) {
        this.tmpForce.set(0, 0, 0);
      } else if (f2 > maxForce * maxForce) {
        this.tmpForce.multiplyScalar(maxForce / Math.sqrt(f2));
      }

      if (w0Speed < 0.75) {
        // Negligible dynamic pressure: report quiet coefficients.
        s.force.set(0, 0, 0);
        s.lift = 0;
        s.drag = 0;
        s.cl = 0;
        s.cd = 0;
        s.stall = 0;
        s.alphaEff = 0;
        s.alphaGeom = 0;
        s.localSpeed = w0Speed;
        s.q = q;
        s.gamma = 0;
        this.gamma[id] = 0;
        s.effectiveWind.copy(weff);
        continue;
      }
      s.force.copy(this.tmpForce);
      s.lift = liftSigned;
      s.drag = dragMag;
      s.cl = cl;
      s.cd = cd;
      s.stall = this.secOut.stall;
      s.alphaEff = alphaAtt;
      s.alphaGeom = alphaG;
      s.localSpeed = w0Speed;
      s.q = q;
      s.effectiveWind.copy(weff);

      // Distribute load to lattice nodes.
      for (let k = 0; k < s.attachNodes.length; k++) {
        nodes[s.attachNodes[k]].aero.addScaledVector(this.tmpForce, s.attachWeights[k]);
      }
    }
  }

  private applyFuselageDrag(
    body: SoftBody,
    env: Atmosphere,
    fus: FuselageAero,
    slip: Slipstream | null,
  ): void {
    env.windAt(fus.centerPos.x, fus.centerPos.y, fus.centerPos.z, this.tmpWind);
    this.addWash(this.tmpWind, fus.centerPos, slip);
    const w = this.tmpWind.sub(fus.centerVel);
    let ex = fus.frontPos.x - fus.rearPos.x;
    let ey = fus.frontPos.y - fus.rearPos.y;
    let ez = fus.frontPos.z - fus.rearPos.z;
    const el = Math.hypot(ex, ey, ez);
    if (el < 0.2) return;
    ex /= el;
    ey /= el;
    ez /= el;
    const wpar = w.x * ex + w.y * ey + w.z * ez;
    const wpx = w.x - ex * wpar;
    const wpy = w.y - ey * wpar;
    const wpz = w.z - ez * wpar;
    const parSpeed = Math.abs(wpar);
    const perpSpeed = Math.hypot(wpx, wpy, wpz);
    const rho = env.density;
    const fPar = 0.5 * rho * fus.cdAxial * fus.areaRef * parSpeed;
    const fPerp = 0.5 * rho * fus.cdCross * fus.areaCross * perpSpeed;
    // F = coefficient * |w_component| * w_component
    this.tmpForce.set(
      w.x * fPar + wpx * fPerp,
      w.y * fPar + wpy * fPerp,
      w.z * fPar + wpz * fPerp,
    );
    for (let k = 0; k < fus.attachCenter.length; k++) {
      body.nodes[fus.attachCenter[k]].aero.addScaledVector(this.tmpForce, fus.weightsCenter[k]);
    }
  }

  private updatePropeller(
    body: SoftBody,
    env: Atmosphere,
    prop: PropellerState,
    controls: ControlDeflections,
    dt: number,
  ): void {
    const nodes = body.nodes;
    // Hub velocity & wind.
    this.tmpVel.set(0, 0, 0);
    for (let k = 0; k < prop.attachNodes.length; k++) {
      this.tmpVel.addScaledVector(nodes[prop.attachNodes[k]].vel, prop.attachWeights[k]);
    }
    env.windAt(prop.origin.x, prop.origin.y, prop.origin.z, this.tmpWind);
    this.tmpWind.sub(this.tmpVel);
    const ax = prop.axis.x;
    const ay = prop.axis.y;
    const az = prop.axis.z;
    const va = Math.max(0, -(this.tmpWind.x * ax + this.tmpWind.y * ay + this.tmpWind.z * az));
    const rho = env.density;
    const omega = Math.max(0, prop.omega);
    const R = prop.radius;

    const bem = evaluatePropeller(prop, va, omega, rho);
    const thrust = bem.thrust;
    const qProp = bem.torque;

    const engineOn = controls.engineOn;
    const thr = Math.max(0, Math.min(1, controls.throttle));
    let qEng = 0;
    if (engineOn) {
      const omegaEff = Math.max(omega, 45);
      qEng = Math.min(prop.maxTorque, (thr * prop.maxPower) / omegaEff);
      if (omega < 70) qEng += 120 * (1 - omega / 70); // starter + idle assist
    }
    const friction = 0.03 * omega + (engineOn ? 2 : 8) * Math.tanh(omega * 0.4);
    const netQ = qEng - qProp - friction;
    const prevOmega = omega;
    let omegaNew = omega + (netQ / prop.inertia) * dt;
    // Engine friction prevents negative rotation; off-engine windmilling decays.
    if (omegaNew < 0) omegaNew = 0;
    if (omegaNew > prop.targetOmega * 1.12) omegaNew = prop.targetOmega * 1.12;
    prop.omega = omegaNew;
    prop.angle = (prop.angle + omegaNew * dt) % (Math.PI * 2);

    // Constant-speed propeller governor: a PI-like pitch servo driven by RPM
    // error and acceleration. Coarser pitch absorbs more torque and slows RPM.
    if (engineOn) {
      const errN = (omegaNew - prop.targetOmega) / prop.targetOmega;
      const accel = dt > 1e-6 ? (omegaNew - prevOmega) / dt : 0;
      let betaDot = errN * 26 + accel * 0.35;
      betaDot = Math.max(-0.9, Math.min(0.9, betaDot));
      prop.beta75 += betaDot * dt;
    } else {
      prop.beta75 += (prop.pitchMin + 0.04 - prop.beta75) * Math.min(1, dt * 0.8);
    }
    prop.beta75 = Math.max(prop.pitchMin, Math.min(prop.pitchMax, prop.beta75));

    prop.thrust = thrust;
    prop.torqueProp = qProp;
    prop.torqueEngine = qEng;
    const advSpeed = va;
    prop.efficiency = qProp * omega > 1 ? (thrust * advSpeed) / (qProp * omega) : 0;
    prop.rpm = omegaNew * 60 / (2 * Math.PI);

    // Apply thrust at engine mount nodes along the live axis.
    if (Number.isFinite(thrust)) {
      this.tmpForce.set(ax * thrust, ay * thrust, az * thrust);
      for (let k = 0; k < prop.attachNodes.length; k++) {
        nodes[prop.attachNodes[k]].aero.addScaledVector(this.tmpForce, prop.attachWeights[k]);
      }
      // Reaction torque on the airframe: -qProp * axis, as a force couple
      // between the top and bottom nose-ring nodes.
      const top = nodes[prop.reactionTop];
      const bot = nodes[prop.reactionBottom];
      let dx = top.pos.x - bot.pos.x;
      let dy = top.pos.y - bot.pos.y;
      let dz = top.pos.z - bot.pos.z;
      const dAxis = dx * ax + dy * ay + dz * az;
      dx -= ax * dAxis;
      dy -= ay * dAxis;
      dz -= az * dAxis;
      const d2 = dx * dx + dy * dy + dz * dz;
      if (d2 > 1e-4) {
        // F_top = -(qProp / |d|^2) * (axis x d)
        const cx2 = ay * dz - az * dy;
        const cy2 = az * dx - ax * dz;
        const cz2 = ax * dy - ay * dx;
        const k = -qProp / d2;
        top.aero.x += k * cx2;
        top.aero.y += k * cy2;
        top.aero.z += k * cz2;
        bot.aero.x -= k * cx2;
        bot.aero.y -= k * cy2;
        bot.aero.z -= k * cz2;
      }
    }

    // Momentum-theory slipstream behind the propeller.
    const area = Math.PI * R * R;
    let delta = 0;
    if (thrust > 1) {
      delta = Math.sqrt(Math.max(0, va * va + (2 * thrust) / (rho * area))) - va;
      if (delta > 70) delta = 70;
    }
    prop.wash.origin.copy(prop.origin);
    prop.wash.axis.copy(prop.axis);
    prop.wash.radius = R;
    prop.wash.delta = delta;
  }
}
