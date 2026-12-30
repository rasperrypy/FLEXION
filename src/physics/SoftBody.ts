import { Vector3 } from 'three';
import { MATERIALS, type MaterialDef, type MaterialName } from './materials';
import type { GroundSample, GroundSampler } from './World';

export type ComponentId =
  | 'fuselage'
  | 'wingL'
  | 'wingR'
  | 'htailL'
  | 'htailR'
  | 'vtail'
  | 'gearNose'
  | 'gearL'
  | 'gearR'
  | 'engine'
  | 'rig';

export type NodeRole = 'structure' | 'wheel' | 'engine' | 'support';

export interface BodyNode {
  id: number;
  component: ComponentId;
  role: NodeRole;
  /** Current simulated position (world, metres). */
  pos: Vector3;
  /** Position at the start of the current substep. */
  prev: Vector3;
  /** Original assembled position after the last reset/teleport. */
  originalPos: Vector3;
  vel: Vector3;
  /** Caller-managed external force for the current frame (N). */
  force: Vector3;
  /** Aerodynamic force accumulator written by the aero solver (N). */
  aero: Vector3;
  mass: number;
  invMass: number;
  baseInvMass: number;
  radius: number;
  collides: boolean;
  pinned: boolean;
  isWheel: boolean;
  brake: number;
  wheelForward: Vector3;
  grounded: boolean;
  groundRunway: boolean;
  groundWater: boolean;
  groundNx: number;
  groundNy: number;
  groundNz: number;
  /** Largest normal impact speed seen since the caller last cleared it (m/s). */
  impactSpeed: number;
  /** Largest incoming impact in the most recent substep. */
  substepImpact: number;
  /** Signed stress utilization from the worst incident beam (negative = compression). */
  stress: number;
  /** Largest geometric strain of incident beams. */
  strain: number;
  /** Largest displacement from originalPos (m). */
  displacement: number;
  /** External attachment label for UI/debug. */
  label: string;
}

export interface Beam {
  id: number;
  a: number;
  b: number;
  material: MaterialDef;
  materialName: MaterialName;
  area: number;
  /** Rest length; evolves with plastic flow. */
  restLength: number;
  originalRestLength: number;
  /** XPBD compliance alpha = L0 / (E A). */
  compliance: number;
  damping: number;
  component: ComponentId;
  segmentKey: string;
  label: string;
  broken: boolean;
  /** Signed axial stress (Pa, + tension). */
  stress: number;
  /** Signed stress / tensile ultimate. */
  stressRatio: number;
  axialForce: number;
  peakStressRatio: number;
  plasticStrain: number;
  ductileDamage: number;
  fatigueDamage: number;
  damage: number;
  cycleSign: number;
  cyclePeak: number;
  reversals: number;
  compressionYieldFactor: number;
  compressionUltimateFactor: number;
  /** Producer tag (debug/aero). */
  kind: string;
}

export interface BodyEvent {
  type: 'break';
  beam: number;
  component: ComponentId;
  label: string;
  position: Vector3;
  stress: number;
  wasGear: boolean;
  wasSpar: boolean;
}

export interface StatEntry {
  alive: number;
  total: number;
}

export interface StepOptions {
  substeps: number;
  iterations?: number;
  gravity?: number;
  ground?: GroundSampler;
  enableDamage?: boolean;
  enableFatigue?: boolean;
  /** Called at the start of each substep, before forces are applied. */
  beforeSubstep?: (subDt: number, subIndex: number) => void;
  /** Called after the final substep of the frame, before the material update. */
  afterSubstep?: (subDt: number, subIndex: number) => void;
}

export interface AddBeamOptions {
  component?: ComponentId;
  segmentKey?: string;
  label?: string;
  kind?: string;
  damping?: number;
}

const CONTACT_EPS = 1e-7;
const MIN_REST_LENGTH = 0.015;
const MAX_SPEED = 380;

/**
 * Aircraft soft body: a mass-node / axial-beam lattice solved with small-step
 * XPBD and a 1D elastoplastic-damage constitutive update.
 *
 * Elastic: rest length is fixed, unloading restores the shape.
 * Plastic: return mapping evolves the rest length, unloading leaves a set.
 * Failure: stress above damaged ultimate strength, or ductile/fatigue
 * exhaustion, removes the member and redistributes load.
 *
 * The hot loop works on flat typed arrays; the public node/beam objects are
 * synchronized before aero callbacks, after the frame, and for contacts.
 */
export class SoftBody {
  nodes: BodyNode[] = [];
  beams: Beam[] = [];
  events: BodyEvent[] = [];

  segmentStats = new Map<string, StatEntry>();
  componentStats = new Map<string, StatEntry>();
  segKeyToComponent = new Map<string, ComponentId>();

  totalBroken = 0;
  totalPlasticBeams = 0;
  totalFatigueBeams = 0;
  totalPlasticStrain = 0;
  lastSubsteps = 0;
  lastIterations = 6;
  lastFrameMs = 0;
  gravity = 9.81;

  private beamPair = new Map<string, number>();
  private lambdas = new Float64Array(0);
  private groundCache: GroundSample[] = [];
  private tmpT = new Vector3();

  // Typed solver state (allocated in finalize()).
  private px = new Float64Array(0);
  private py = new Float64Array(0);
  private pz = new Float64Array(0);
  private qx = new Float64Array(0);
  private qy = new Float64Array(0);
  private qz = new Float64Array(0);
  private vx = new Float64Array(0);
  private vy = new Float64Array(0);
  private vz = new Float64Array(0);
  private im = new Float64Array(0);
  private rad = new Float64Array(0);
  private coll = new Uint8Array(0);
  // Per-substep contact impulse accumulator (position units, metres).
  // contactN is the accumulated normal correction from ground projection;
  // multiplying it by mu / dt gives the Coulomb tangential velocity budget.
  private contactN = new Float64Array(0);
  private contactTouched = new Uint8Array(0);
  // Relaxed normal load per node (N). Tyre friction uses this smoothed load
  // instead of raw impact spikes, like a real tyre contact patch. The raw
  // impulse is still available through contactN for event diagnostics.
  private normalLoad = new Float64Array(0);
  private solvedPos = new Float64Array(0);
  private ba = new Int32Array(0);
  private bb = new Int32Array(0);
  private bRest = new Float64Array(0);
  private bComp = new Float64Array(0);
  private bInvEa = new Float64Array(0);
  private bDamp = new Float64Array(0);
  private bBroken = new Uint8Array(0);

  // ------------------------------------------------------------------ build

  addNode(
    component: ComponentId,
    x: number,
    y: number,
    z: number,
    mass: number,
    radius = 0.2,
    role: NodeRole = 'structure',
    label = '',
    collides = true,
  ): number {
    const idx = this.nodes.length;
    const safeMass = Math.max(mass, 0.05);
    const pos = new Vector3(x, y, z);
    const node: BodyNode = {
      id: idx,
      component,
      role,
      pos,
      prev: pos.clone(),
      originalPos: pos.clone(),
      vel: new Vector3(),
      force: new Vector3(),
      aero: new Vector3(),
      mass: safeMass,
      invMass: 1 / safeMass,
      baseInvMass: 1 / safeMass,
      radius,
      collides,
      pinned: false,
      isWheel: role === 'wheel',
      brake: 0,
      wheelForward: new Vector3(1, 0, 0),
      grounded: false,
      groundRunway: false,
      groundWater: false,
      groundNx: 0,
      groundNy: 1,
      groundNz: 0,
      impactSpeed: 0,
      substepImpact: 0,
      stress: 0,
      strain: 0,
      displacement: 0,
      label,
    };
    this.nodes.push(node);
    return idx;
  }

  hasBeam(a: number, b: number): boolean {
    const key = a < b ? `${a}:${b}` : `${b}:${a}`;
    return this.beamPair.has(key);
  }

  addBeam(
    a: number,
    b: number,
    materialName: MaterialName,
    area: number,
    options: AddBeamOptions = {},
  ): number {
    if (a === b) throw new Error('Beam needs two distinct nodes');
    const pairKey = a < b ? `${a}:${b}` : `${b}:${a}`;
    const existing = this.beamPair.get(pairKey);
    if (existing !== undefined) return existing;

    const na = this.nodes[a];
    const nb = this.nodes[b];
    const mat = MATERIALS[materialName];
    const length = Math.max(na.pos.distanceTo(nb.pos), 1e-4);
    const component = options.component ?? na.component;
    const segmentKey = options.segmentKey ?? `${component}:misc`;
    const idx = this.beams.length;
    const beam: Beam = {
      id: idx,
      a,
      b,
      material: mat,
      materialName,
      area,
      restLength: length,
      originalRestLength: length,
      compliance: length / (mat.E * area),
      damping: options.damping ?? mat.damping,
      component,
      segmentKey,
      label: options.label ?? `${component} ${materialName}`,
      broken: false,
      stress: 0,
      stressRatio: 0,
      axialForce: 0,
      peakStressRatio: 0,
      plasticStrain: 0,
      ductileDamage: 0,
      fatigueDamage: 0,
      damage: 0,
      cycleSign: 0,
      cyclePeak: 0,
      reversals: 0,
      compressionYieldFactor: mat.compressionYieldFactor,
      compressionUltimateFactor: mat.compressionUltimateFactor,
      kind: options.kind ?? materialName,
    };
    this.beams.push(beam);
    this.beamPair.set(pairKey, idx);

    this.incrementStat(this.segmentStats, segmentKey);
    this.incrementStat(this.componentStats, component);
    this.segKeyToComponent.set(segmentKey, component);
    return idx;
  }

  private incrementStat(map: Map<string, StatEntry>, key: string): void {
    const s = map.get(key);
    if (s) {
      s.alive++;
      s.total++;
    } else map.set(key, { alive: 1, total: 1 });
  }

  /** Must be called after all beams are added. */
  finalize(): void {
    const N = this.nodes.length;
    const B = this.beams.length;
    this.lambdas = new Float64Array(B);
    this.groundCache = this.nodes.map(() => ({
      height: 0,
      nx: 0,
      ny: 1,
      nz: 0,
      runway: false,
      water: false,
    }));
    this.px = new Float64Array(N);
    this.py = new Float64Array(N);
    this.pz = new Float64Array(N);
    this.qx = new Float64Array(N);
    this.qy = new Float64Array(N);
    this.qz = new Float64Array(N);
    this.vx = new Float64Array(N);
    this.vy = new Float64Array(N);
    this.vz = new Float64Array(N);
    this.im = new Float64Array(N);
    this.rad = new Float64Array(N);
    this.coll = new Uint8Array(N);
    this.contactN = new Float64Array(N);
    this.contactTouched = new Uint8Array(N);
    this.normalLoad = new Float64Array(N);
    this.solvedPos = new Float64Array(N * 3);
    this.ba = new Int32Array(B);
    this.bb = new Int32Array(B);
    this.bRest = new Float64Array(B);
    this.bComp = new Float64Array(B);
    this.bInvEa = new Float64Array(B);
    this.bDamp = new Float64Array(B);
    this.bBroken = new Uint8Array(B);
    for (let i = 0; i < N; i++) {
      const n = this.nodes[i];
      this.rad[i] = n.radius;
      this.coll[i] = n.collides ? 1 : 0;
    }
    for (let bi = 0; bi < B; bi++) {
      const b = this.beams[bi];
      this.ba[bi] = b.a;
      this.bb[bi] = b.b;
      this.bRest[bi] = b.restLength;
      this.bComp[bi] = b.compliance;
      this.bInvEa[bi] = 1 / (b.material.E * b.area);
      this.bDamp[bi] = b.damping;
    }
    this.syncAllToArrays();
  }

  // ------------------------------------------------------------------ queries

  getSegmentIntegrity(key: string): number {
    const s = this.segmentStats.get(key);
    if (!s || s.total === 0) return 1;
    return s.alive / s.total;
  }

  getComponentIntegrity(component: string): number {
    const s = this.componentStats.get(component);
    if (!s || s.total === 0) return 1;
    return s.alive / s.total;
  }

  getComponentStats(component: string): StatEntry {
    return this.componentStats.get(component) ?? { alive: 0, total: 0 };
  }

  get totalBeams(): number {
    return this.beams.length;
  }

  get aliveBeams(): number {
    return this.beams.length - this.totalBroken;
  }

  centerOfMass(out = new Vector3()): Vector3 {
    out.set(0, 0, 0);
    let m = 0;
    for (const n of this.nodes) {
      if (n.pinned) continue;
      out.addScaledVector(n.pos, n.mass);
      m += n.mass;
    }
    if (m > 0) out.multiplyScalar(1 / m);
    return out;
  }

  totalMass(): number {
    let m = 0;
    for (const n of this.nodes) m += n.mass;
    return m;
  }

  /** Average weighted velocity of selected nodes (defaults: all non-pinned). */
  averageVelocity(component?: ComponentId, out = new Vector3()): Vector3 {
    out.set(0, 0, 0);
    let m = 0;
    for (const n of this.nodes) {
      if (n.pinned) continue;
      if (component && n.component !== component) continue;
      out.addScaledVector(n.vel, n.mass);
      m += n.mass;
    }
    if (m > 0) out.multiplyScalar(1 / m);
    return out;
  }

  setPinned(index: number, pinned: boolean): void {
    const n = this.nodes[index];
    if (!n) return;
    n.pinned = pinned;
    n.invMass = pinned ? 0 : n.baseInvMass;
    if (pinned) {
      n.vel.set(0, 0, 0);
      n.prev.copy(n.pos);
    }
  }

  unpinAll(): void {
    for (const n of this.nodes) {
      n.pinned = false;
      n.invMass = n.baseInvMass;
    }
  }

  /** Teleport the whole body, keeping original positions as the new rest pose. */
  translate(dx: number, dy: number, dz: number): void {
    this.normalLoad.fill(0);
    for (const n of this.nodes) {
      n.pos.x += dx;
      n.pos.y += dy;
      n.pos.z += dz;
      n.prev.copy(n.pos);
      n.originalPos.copy(n.pos);
      n.vel.set(0, 0, 0);
      n.aero.set(0, 0, 0);
      n.force.set(0, 0, 0);
    }
    this.syncAllToArrays();
  }

  /** Rotate body around origin (roll about X, then pitch about Z, then yaw about Y). */
  rotate(yaw: number, pitch: number, roll: number): void {
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    const cr = Math.cos(roll);
    const sr = Math.sin(roll);
    const apply = (v: Vector3) => {
      let x = v.x;
      let y = v.y * cr - v.z * sr;
      let z = v.y * sr + v.z * cr;
      const x2 = x * cp - y * sp;
      const y2 = x * sp + y * cp;
      x = x2;
      y = y2;
      const x3 = x * cy + z * sy;
      const z3 = -x * sy + z * cy;
      v.set(x3, y, z3);
    };
    this.normalLoad.fill(0);
    for (const n of this.nodes) {
      apply(n.pos);
      n.prev.copy(n.pos);
      n.originalPos.copy(n.pos);
      apply(n.vel);
      n.aero.set(0, 0, 0);
      n.force.set(0, 0, 0);
    }
    this.syncAllToArrays();
  }

  /** Zero all velocities, forces, event list, and clear per-frame impact data. */
  quiesce(): void {
    this.events.length = 0;
    this.normalLoad.fill(0);
    for (const n of this.nodes) {
      n.vel.set(0, 0, 0);
      n.prev.copy(n.pos);
      n.aero.set(0, 0, 0);
      n.force.set(0, 0, 0);
      n.impactSpeed = 0;
      n.substepImpact = 0;
      n.grounded = false;
      n.stress = 0;
      n.strain = 0;
    }
    this.syncAllToArrays();
  }

  /** Apply a rigid-body velocity field v = v0 + omega x (x - center). */
  setRigidVelocity(v0: Vector3, omega: Vector3, center: Vector3): void {
    const r = this.tmpT;
    for (const n of this.nodes) {
      r.subVectors(n.pos, center);
      n.vel.crossVectors(omega, r).add(v0);
    }
    for (let i = 0; i < this.nodes.length; i++) {
      const n = this.nodes[i];
      this.vx[i] = n.vel.x;
      this.vy[i] = n.vel.y;
      this.vz[i] = n.vel.z;
    }
  }

  // ------------------------------------------------------------------ array sync

  private syncAllToArrays(): void {
    const N = this.nodes.length;
    for (let i = 0; i < N; i++) {
      const n = this.nodes[i];
      this.px[i] = n.pos.x;
      this.py[i] = n.pos.y;
      this.pz[i] = n.pos.z;
      this.qx[i] = n.pos.x;
      this.qy[i] = n.pos.y;
      this.qz[i] = n.pos.z;
      this.vx[i] = n.vel.x;
      this.vy[i] = n.vel.y;
      this.vz[i] = n.vel.z;
      this.im[i] = n.pinned ? 0 : n.baseInvMass;
    }
    const B = this.beams.length;
    for (let bi = 0; bi < B; bi++) {
      const b = this.beams[bi];
      this.bRest[bi] = b.restLength;
      this.bComp[bi] = b.restLength * this.bInvEa[bi];
      this.bDamp[bi] = b.damping;
      this.bBroken[bi] = b.broken ? 1 : 0;
    }
  }

  private syncPosVelToObjects(): void {
    const N = this.nodes.length;
    for (let i = 0; i < N; i++) {
      const n = this.nodes[i];
      n.pos.x = this.px[i];
      n.pos.y = this.py[i];
      n.pos.z = this.pz[i];
      n.vel.x = this.vx[i];
      n.vel.y = this.vy[i];
      n.vel.z = this.vz[i];
    }
  }

  // ------------------------------------------------------------------ solver

  step(dtFrame: number, opts: StepOptions): void {
    const t0 = performance.now();
    const substeps = Math.max(1, Math.round(opts.substeps));
    const iterations = Math.max(1, Math.round(opts.iterations ?? this.lastIterations));
    const gravity = opts.gravity ?? this.gravity;
    const enableDamage = opts.enableDamage ?? true;
    const enableFatigue = opts.enableFatigue ?? true;
    const ground = opts.ground;
    const dt = dtFrame / substeps;
    const invDt = 1 / dt;
    const nodes = this.nodes;
    const beams = this.beams;
    const nCount = nodes.length;
    const bCount = beams.length;

    this.lastSubsteps = substeps;
    this.lastIterations = iterations;
    this.gravity = gravity;

    const {
      px,
      py,
      pz,
      qx,
      qy,
      qz,
      vx,
      vy,
      vz,
      im,
      rad,
      coll,
      groundCache,
      contactN,
      contactTouched,
      normalLoad,
      lambdas,
      ba,
      bb,
      bRest,
      bComp,
      bDamp,
      bBroken,
    } = this;

    // Pull external changes (pins, teleports, force breaks, rest lengths) in.
    for (let i = 0; i < nCount; i++) {
      const n = nodes[i];
      px[i] = n.pos.x;
      py[i] = n.pos.y;
      pz[i] = n.pos.z;
      vx[i] = n.vel.x;
      vy[i] = n.vel.y;
      vz[i] = n.vel.z;
      im[i] = n.pinned ? 0 : n.baseInvMass;
      coll[i] = n.collides ? 1 : 0;
    }
    for (let bi = 0; bi < bCount; bi++) {
      const b = beams[bi];
      bBroken[bi] = b.broken ? 1 : 0;
      bRest[bi] = b.restLength;
      bComp[bi] = b.restLength * this.bInvEa[bi];
    }

    const dt2 = dt * dt;
    const maxSpeed2 = MAX_SPEED * MAX_SPEED;
    const hasGround = ground !== undefined;

    for (let sub = 0; sub < substeps; sub++) {
      if (opts.beforeSubstep) {
        // Aerodynamic and control callbacks read/write node objects.
        this.syncPosVelToObjects();
        opts.beforeSubstep(dt, sub);
      }

      // ---- sample ground once per substep
      if (hasGround) {
        for (let i = 0; i < nCount; i++) {
          if (im[i] === 0 || coll[i] === 0) continue;
          ground!(px[i], pz[i], groundCache[i]);
        }
      }

      // ---- predict
      for (let i = 0; i < nCount; i++) {
        const w = im[i];
        if (w === 0) {
          qx[i] = px[i];
          qy[i] = py[i];
          qz[i] = pz[i];
          vx[i] = 0;
          vy[i] = 0;
          vz[i] = 0;
          continue;
        }
        const n = nodes[i];
        let nvx = vx[i] + (n.aero.x + n.force.x) * w * dt;
        let nvy = vy[i] + ((n.aero.y + n.force.y) * w - gravity) * dt;
        let nvz = vz[i] + (n.aero.z + n.force.z) * w * dt;
        const sp2 = nvx * nvx + nvy * nvy + nvz * nvz;
        if (!Number.isFinite(sp2)) {
          nvx = 0;
          nvy = 0;
          nvz = 0;
          qx[i] = px[i];
          qy[i] = py[i];
          qz[i] = pz[i];
        } else if (sp2 > maxSpeed2) {
          const sc = MAX_SPEED / Math.sqrt(sp2);
          nvx *= sc;
          nvy *= sc;
          nvz *= sc;
        }
        vx[i] = nvx;
        vy[i] = nvy;
        vz[i] = nvz;
        qx[i] = px[i];
        qy[i] = py[i];
        qz[i] = pz[i];
        px[i] += nvx * dt;
        py[i] += nvy * dt;
        pz[i] += nvz * dt;
        n.substepImpact = 0;
      }

      // Impact speed before constraints (for crash reporting and particles).
      if (hasGround) {
        for (let i = 0; i < nCount; i++) {
          if (im[i] === 0 || coll[i] === 0) continue;
          const g = groundCache[i];
          const targetY = g.height + rad[i];
          if (py[i] < targetY) {
            const vPredY = (py[i] - qy[i]) * invDt;
            const vn = vPredY * g.ny;
            if (vn < 0) {
              const impact = -vn;
              const n = nodes[i];
              n.substepImpact = impact;
              if (impact > n.impactSpeed) n.impactSpeed = impact;
            }
          }
        }
      }

      // ---- XPBD distance constraints (hot loop, typed arrays only)
      lambdas.fill(0, 0, bCount);
      if (hasGround) {
        contactN.fill(0, 0, nCount);
        contactTouched.fill(0, 0, nCount);
      }
      for (let iter = 0; iter < iterations; iter++) {
        for (let bi = 0; bi < bCount; bi++) {
          if (bBroken[bi] !== 0) continue;
          const ai = ba[bi];
          const bi2 = bb[bi];
          const wa = im[ai];
          const wb = im[bi2];
          if (wa === 0 && wb === 0) continue;

          let dx = px[ai] - px[bi2];
          let dy = py[ai] - py[bi2];
          let dz = pz[ai] - pz[bi2];
          const len2 = dx * dx + dy * dy + dz * dz;
          if (len2 < 1e-14) continue;
          const len = Math.sqrt(len2);
          const invLen = 1 / len;
          dx *= invLen;
          dy *= invLen;
          dz *= invLen;

          const C = len - bRest[bi];
          const alphaTilde = bComp[bi] / dt2;
          const denom = wa + wb + alphaTilde;
          const dlambda = (-C - alphaTilde * lambdas[bi]) / denom;
          lambdas[bi] += dlambda;

          const cx = dx * dlambda;
          const cy = dy * dlambda;
          const cz = dz * dlambda;
          if (wa > 0) {
            px[ai] += wa * cx;
            py[ai] += wa * cy;
            pz[ai] += wa * cz;
          }
          if (wb > 0) {
            px[bi2] -= wb * cx;
            py[bi2] -= wb * cy;
            pz[bi2] -= wb * cz;
          }
        }

        // Ground projection inside the constraint loop so contacts load
        // beams. The accumulated normal correction is the contact impulse
        // measure used by the Coulomb friction step after velocity recovery.
        if (hasGround) {
          for (let i = 0; i < nCount; i++) {
            if (im[i] === 0 || coll[i] === 0) continue;
            const g = groundCache[i];
            const targetY = g.height + rad[i];
            if (py[i] < targetY - CONTACT_EPS) {
              const pen = (targetY - py[i]) * g.ny;
              px[i] += g.nx * pen;
              py[i] += g.ny * pen;
              pz[i] += g.nz * pen;
              contactN[i] += pen;
              contactTouched[i] = 1;
            }
          }
        }
      }

      // ---- recover velocities
      for (let i = 0; i < nCount; i++) {
        if (im[i] === 0) {
          vx[i] = 0;
          vy[i] = 0;
          vz[i] = 0;
          continue;
        }
        vx[i] = (px[i] - qx[i]) * invDt;
        vy[i] = (py[i] - qy[i]) * invDt;
        vz[i] = (pz[i] - qz[i]) * invDt;
      }

      // ---- axial structural damping (fraction of relative velocity per substep)
      for (let bi = 0; bi < bCount; bi++) {
        if (bBroken[bi] !== 0) continue;
        const damp = bDamp[bi];
        if (damp <= 0) continue;
        const ai = ba[bi];
        const bi2 = bb[bi];
        const wa = im[ai];
        const wb = im[bi2];
        const wsum = wa + wb;
        if (wsum === 0) continue;
        let dx = px[bi2] - px[ai];
        let dy = py[bi2] - py[ai];
        let dz = pz[bi2] - pz[ai];
        const len2 = dx * dx + dy * dy + dz * dz;
        if (len2 < 1e-16) continue;
        const invLen = 1 / Math.sqrt(len2);
        dx *= invLen;
        dy *= invLen;
        dz *= invLen;
        const rel = (vx[ai] - vx[bi2]) * dx + (vy[ai] - vy[bi2]) * dy + (vz[ai] - vz[bi2]) * dz;
        if (rel === 0) continue;
        const k = (rel * damp) / wsum;
        if (wa > 0) {
          vx[ai] -= dx * k * wa;
          vy[ai] -= dy * k * wa;
          vz[ai] -= dz * k * wa;
        }
        if (wb > 0) {
          vx[bi2] += dx * k * wb;
          vy[bi2] += dy * k * wb;
          vz[bi2] += dz * k * wb;
        }
      }

      // ---- contacts: flags, restitution, friction
      if (hasGround) {
        // Relax normal load with a short time constant (about 25 ms) so a
        // single hard contact spike does not turn into an instantaneous tyre
        // lock and a strut-breaking jolt.
        const loadAlpha = 1 - Math.exp(-dt / 0.025);
        for (let i = 0; i < nCount; i++) {
          const w = im[i];
          const inst = w > 0 && contactTouched[i] !== 0 ? (contactN[i] / w) * invDt * invDt : 0;
          normalLoad[i] += (inst - normalLoad[i]) * loadAlpha;
        }
        for (let i = 0; i < nCount; i++) {
          const n = nodes[i];
          if (im[i] === 0 || coll[i] === 0) {
            n.grounded = false;
            continue;
          }
          const g = groundCache[i];
          const targetY = g.height + rad[i];
          if (py[i] <= targetY + 0.012) {
            n.grounded = true;
            n.groundRunway = g.runway;
            n.groundWater = g.water;
            n.groundNx = g.nx;
            n.groundNy = g.ny;
            n.groundNz = g.nz;
            let lvx = vx[i];
            let lvy = vy[i];
            let lvz = vz[i];
            const vn = lvx * g.nx + lvy * g.ny + lvz * g.nz;
            if (vn < 0) {
              const restitution = n.isWheel ? 0.04 : 0.02;
              const dv = vn * (1 + restitution);
              lvx -= g.nx * dv;
              lvy -= g.ny * dv;
              lvz -= g.nz * dv;
            }
            // Tangential Coulomb friction, scaled by the relaxed normal load
            // of this node (mu * N * dt). Grip therefore depends on real wheel
            // load rather than on the small hub mass, and contact spikes are
            // absorbed by the tyre relaxation time constant. Only nodes that
            // touched this substep apply friction.
            if (contactTouched[i] !== 0 && normalLoad[i] > 0) {
              const m = 1 / im[i];
              const vnAfter = lvx * g.nx + lvy * g.ny + lvz * g.nz;
              let vtx = lvx - g.nx * vnAfter;
              let vty = lvy - g.ny * vnAfter;
              let vtz = lvz - g.nz * vnAfter;
              if (n.isWheel) {
                // Project wheel heading onto the contact plane.
                const wf = n.wheelForward;
                const wfN = wf.x * g.nx + wf.y * g.ny + wf.z * g.nz;
                let fx = wf.x - g.nx * wfN;
                let fy = wf.y - g.ny * wfN;
                let fz = wf.z - g.nz * wfN;
                const fl = Math.sqrt(fx * fx + fy * fy + fz * fz);
                if (fl > 1e-5) {
                  fx /= fl;
                  fy /= fl;
                  fz /= fl;
                } else {
                  fx = 1;
                  fy = 0;
                  fz = 0;
                }
                // Lateral grip: cancel sideways slip up to muLat * N * dt.
                const vf = vtx * fx + vty * fy + vtz * fz;
                let lx = vtx - fx * vf;
                let ly = vty - fy * vf;
                let lz = vtz - fz * vf;
                const dvBase = normalLoad[i] * dt / m;
                const latSpeed = Math.sqrt(lx * lx + ly * ly + lz * lz);
                const dvl = (g.water ? 0.5 : 0.85) * dvBase;
                if (latSpeed > 1e-9 && dvl > 0) {
                  const keep = Math.max(0, latSpeed - dvl) / latSpeed;
                  lx *= keep;
                  ly *= keep;
                  lz *= keep;
                }
                // Rolling resistance plus brakes along the wheel heading.
                const dvf = ((g.water ? 0.25 : 0.022) + n.brake * (g.water ? 0.5 : 0.78)) * dvBase;
                let newVf = vf;
                if (newVf > 0) newVf = Math.max(0, newVf - dvf);
                else if (newVf < 0) newVf = Math.min(0, newVf + dvf);
                vtx = fx * newVf + lx;
                vty = fy * newVf + ly;
                vtz = fz * newVf + lz;
              } else {
                const mu = g.water ? 1.4 : g.runway ? 0.5 : 0.58;
                const dv = mu * (normalLoad[i] * dt / m);
                const tSpeed = Math.sqrt(vtx * vtx + vty * vty + vtz * vtz);
                if (tSpeed > 1e-9 && dv > 0) {
                  const keep = Math.max(0, tSpeed - dv) / tSpeed;
                  vtx *= keep;
                  vty *= keep;
                  vtz *= keep;
                }
              }
              lvx = vtx + g.nx * vnAfter;
              lvy = vty + g.ny * vnAfter;
              lvz = vtz + g.nz * vnAfter;
            }
            vx[i] = lvx;
            vy[i] = lvy;
            vz[i] = lvz;
          } else {
            n.grounded = false;
          }
        }
      }

      if (opts.afterSubstep) {
        this.syncPosVelToObjects();
        opts.afterSubstep(dt, sub);
      }
    }

    // ---- publish final kinematic state
    this.syncPosVelToObjects();
    for (let i = 0; i < nCount; i++) {
      const n = nodes[i];
      n.prev.copy(n.pos);
      this.solvedPos[i * 3] = px[i];
      this.solvedPos[i * 3 + 1] = py[i];
      this.solvedPos[i * 3 + 2] = pz[i];
    }

    // ---- constitutive update once per frame: plasticity, damage, fatigue, fracture
    this.updateMaterials(dtFrame, enableDamage, enableFatigue);

    // Pull rest length/compliance/fracture changes into the typed arrays now,
    // so diagnostics and the next frame use the updated state.
    for (let bi = 0; bi < bCount; bi++) {
      const b = beams[bi];
      bBroken[bi] = b.broken ? 1 : 0;
      bRest[bi] = b.restLength;
      bComp[bi] = b.restLength * this.bInvEa[bi];
    }

    for (let i = 0; i < nCount; i++) {
      const n = nodes[i];
      n.displacement = n.pos.distanceTo(n.originalPos);
    }
    this.lastFrameMs = performance.now() - t0;
  }

  private updateMaterials(dt: number, enableDamage: boolean, enableFatigue: boolean): void {
    void dt;
    const nodes = this.nodes;
    const beams = this.beams;

    for (let i = 0; i < nodes.length; i++) {
      nodes[i].stress = 0;
      nodes[i].strain = 0;
    }

    let plasticCount = 0;
    let fatigueCount = 0;
    let plasticSum = 0;

    for (let bi = 0; bi < beams.length; bi++) {
      const beam = beams[bi];
      if (beam.broken) continue;
      const a = nodes[beam.a];
      const b = nodes[beam.b];

      const dx = a.pos.x - b.pos.x;
      const dy = a.pos.y - b.pos.y;
      const dz = a.pos.z - b.pos.z;
      const len = Math.sqrt(dx * dx + dy * dy + dz * dz);
      if (!Number.isFinite(len) || len < 1e-7) {
        beam.stress = 0;
        beam.stressRatio = 0;
        beam.axialForce = 0;
        continue;
      }
      const epsTotal = len / beam.restLength - 1;
      const mat = beam.material;
      const damage = beam.damage;
      const Eeff = mat.E * Math.max(0.12, 1 - 0.85 * damage);
      const comp = epsTotal < 0;
      const compYield = comp ? beam.compressionYieldFactor : 1;
      const compUlt = comp ? beam.compressionUltimateFactor : 1;
      const yieldEff = mat.yieldStress * compYield * Math.max(0.25, 1 - 0.5 * damage);
      const ultEff = mat.ultimateStress * compUlt * Math.max(0.2, 1 - 0.62 * damage);

      const sigmaTrial = Eeff * Math.max(-0.85, Math.min(4.0, epsTotal));
      let sigma = sigmaTrial;

      // Strain state for visualization before any break.
      const nodeStrain = Math.abs(len / beam.originalRestLength - 1);
      if (nodeStrain > a.strain) a.strain = nodeStrain;
      if (nodeStrain > b.strain) b.strain = nodeStrain;

      let broke = false;
      let breakReason = '';

      if (Math.abs(sigmaTrial) > ultEff) {
        broke = true;
        breakReason = pct(Math.abs(sigmaTrial) / (ultEff + 1e-9));
      } else if (enableDamage && Math.abs(sigmaTrial) > yieldEff) {
        // 1D return mapping with linear isotropic hardening.
        const sign = sigmaTrial >= 0 ? 1 : -1;
        const absTrial = Math.abs(sigmaTrial);
        const H = mat.hardening;
        const dgamma = (absTrial - yieldEff) / (Eeff + H + 1e-9);
        if (dgamma > 0) {
          beam.plasticStrain += dgamma;
          const sigmaNew = yieldEff + H * dgamma;
          sigma = sign * sigmaNew;
          const restNew = len / (1 + sigma / Eeff);
          if (Number.isFinite(restNew)) {
            beam.restLength = Math.max(MIN_REST_LENGTH, restNew);
          }
          if (beam.plasticStrain > mat.failureStrain) {
            broke = true;
            breakReason = 'plastic strain limit';
          }
          const ductile = Math.min(0.85, 0.55 * (beam.plasticStrain / mat.failureStrain));
          beam.ductileDamage = ductile;
          beam.damage = Math.min(0.985, ductile + beam.fatigueDamage);
        }
      }

      // Fatigue: half-cycle counting between stress reversals (once per frame).
      if (!broke && enableFatigue) {
        const absS = Math.abs(sigma);
        const sign = sigma >= 0 ? 1 : -1;
        const ratioBase = absS / mat.ultimateStress;
        const limit = mat.fatigueLimitFraction;
        const recordHalfCycle = () => {
          const peakRatio = beam.cyclePeak / mat.ultimateStress;
          if (peakRatio > limit) {
            const effective = (peakRatio - limit) / (1 - limit);
            const inc =
              0.5 *
              mat.fatigueRate *
              Math.pow(effective, mat.fatigueExponent * 0.6) *
              peakRatio;
            beam.fatigueDamage = Math.min(1.2, beam.fatigueDamage + inc);
            beam.reversals++;
          }
        };
        if (beam.cycleSign === 0) {
          if (ratioBase > limit * 0.75) {
            beam.cycleSign = sign;
            beam.cyclePeak = absS;
          }
        } else if (sign !== beam.cycleSign) {
          if (ratioBase > 0.1) {
            recordHalfCycle();
            beam.cycleSign = sign;
            beam.cyclePeak = absS;
          }
        } else if (absS > beam.cyclePeak) {
          beam.cyclePeak = absS;
        }
        if (beam.cycleSign !== 0 && ratioBase < 0.06) {
          recordHalfCycle();
          beam.cycleSign = 0;
          beam.cyclePeak = 0;
        }

        if (enableDamage) {
          const total = Math.min(0.985, beam.ductileDamage + beam.fatigueDamage);
          if (total > beam.damage) beam.damage = total;
        }
        if (beam.fatigueDamage >= 1) {
          broke = true;
          breakReason = 'fatigue life exhausted';
        }
      }

      beam.stress = sigma;
      beam.axialForce = sigma * beam.area;
      beam.stressRatio = sigma / mat.ultimateStress;
      if (Math.abs(beam.stressRatio) > beam.peakStressRatio) {
        beam.peakStressRatio = Math.abs(beam.stressRatio);
      }
      if (beam.plasticStrain > 0) {
        plasticCount++;
        plasticSum += beam.plasticStrain;
      }
      if (beam.fatigueDamage > 1e-6) fatigueCount++;

      const signedRatio = beam.stressRatio;
      if (Math.abs(signedRatio) > Math.abs(a.stress)) a.stress = signedRatio;
      if (Math.abs(signedRatio) > Math.abs(b.stress)) b.stress = signedRatio;

      if (broke) {
        this.breakBeam(beam, sigma, breakReason);
      }
    }

    this.totalPlasticBeams = plasticCount;
    this.totalFatigueBeams = fatigueCount;
    this.totalPlasticStrain = plasticSum;
  }

  private breakBeam(beam: Beam, stressAtBreak: number, reason: string): void {
    if (beam.broken) return;
    beam.broken = true;
    beam.stress = stressAtBreak;
    beam.axialForce = stressAtBreak * beam.area;
    beam.label = reason ? `${beam.label} (${reason})` : beam.label;
    this.totalBroken++;
    this.bBroken[beam.id] = 1;

    const seg = this.segmentStats.get(beam.segmentKey);
    if (seg && seg.alive > 0) seg.alive--;
    const comp = this.componentStats.get(beam.component);
    if (comp && comp.alive > 0) comp.alive--;

    const a = this.nodes[beam.a];
    const b = this.nodes[beam.b];
    this.events.push({
      type: 'break',
      beam: beam.id,
      component: beam.component,
      label: beam.label,
      position: new Vector3(
        (a.pos.x + b.pos.x) * 0.5,
        (a.pos.y + b.pos.y) * 0.5,
        (a.pos.z + b.pos.z) * 0.5,
      ),
      stress: Math.abs(stressAtBreak),
      wasGear: beam.materialName === 'gear',
      wasSpar: beam.materialName === 'carbonSpar' || beam.materialName === 'joint',
    });
  }

  /** Force-break a beam (used by tooling/tests; normal failure uses stress). */
  forceBreak(beamIndex: number): void {
    const beam = this.beams[beamIndex];
    if (beam && !beam.broken) {
      this.breakBeam(beam, 0, 'forced');
      this.bBroken[beamIndex] = 1;
    }
  }
}

function pct(v: number): string {
  return `${Math.round(v * 100)}% ultimate`;
}
