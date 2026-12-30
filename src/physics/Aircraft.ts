import { Vector3 } from 'three';
import { SoftBody, type ComponentId } from './SoftBody';
import {
  AerodynamicSolver,
  evaluatePropeller,
  solvePropellerBeta,
  type AeroStrip,
  type ControlDeflections,
  type ControlKey,
  type FuselageAero,
  type PropellerState,
  type SectionProps,
} from './Aerodynamics';
import type { MaterialName } from './materials';

// ---------------------------------------------------------------------------
// Public geometry/frame types
// ---------------------------------------------------------------------------

export interface FrameStation {
  /** Node references (wing has a separate LE node; 4-node surfaces use -1). */
  le: number;
  ftop: number; // front spar/leading node on the +normal side
  fbot: number; // front node on the -normal side
  rtop: number; // rear node on the +normal side (render only)
  rbot: number; // rear node on the -normal side (render only)
  hinge: number; // explicit hinge-centre node, or -1 to average rtop/rbot
  frontFrac: number;
  hingeFrac: number;
  chordDesign: number;
  thicknessDesign: number;
}

/** Live sampled frame. `thickVec` = ftop - fbot, `eNormal` points to positive lift. */
export interface LiveFrame {
  le: Vector3;
  chordVec: Vector3; // full chord vector LE -> TE
  chord: number;
  eChord: Vector3;
  thickVec: Vector3;
  eNormal: Vector3;
  hingeFrac: number;
  frontFrac: number;
}

export function createLiveFrame(hingeFrac = 0.72, frontFrac = 0.2): LiveFrame {
  return {
    le: new Vector3(),
    chordVec: new Vector3(),
    chord: 1,
    eChord: new Vector3(-1, 0, 0),
    thickVec: new Vector3(0, 1, 0),
    eNormal: new Vector3(0, 1, 0),
    hingeFrac,
    frontFrac,
  };
}

export function extractStationFrame(body: SoftBody, st: FrameStation, out: LiveFrame): void {
  const nodes = body.nodes;
  const ft = nodes[st.ftop].pos;
  const fb = nodes[st.fbot].pos;
  let hx: number;
  let hy: number;
  let hz: number;
  if (st.hinge >= 0) {
    const hp = nodes[st.hinge].pos;
    hx = hp.x;
    hy = hp.y;
    hz = hp.z;
  } else {
    const rt = nodes[st.rtop].pos;
    const rb = nodes[st.rbot].pos;
    hx = (rt.x + rb.x) * 0.5;
    hy = (rt.y + rb.y) * 0.5;
    hz = (rt.z + rb.z) * 0.5;
  }
  const fmx = (ft.x + fb.x) * 0.5;
  const fmy = (ft.y + fb.y) * 0.5;
  const fmz = (ft.z + fb.z) * 0.5;
  const boxFrac = Math.max(0.05, st.hingeFrac - st.frontFrac);
  const cvx = (hx - fmx) / boxFrac;
  const cvy = (hy - fmy) / boxFrac;
  const cvz = (hz - fmz) / boxFrac;
  out.le.set(fmx - cvx * st.frontFrac, fmy - cvy * st.frontFrac, fmz - cvz * st.frontFrac);
  out.chordVec.set(cvx, cvy, cvz);
  const chord = Math.hypot(cvx, cvy, cvz);
  out.chord = Number.isFinite(chord) ? chord : 1;
  if (chord > 1e-6) out.eChord.set(cvx / chord, cvy / chord, cvz / chord);
  else out.eChord.set(-1, 0, 0);
  out.thickVec.set(ft.x - fb.x, ft.y - fb.y, ft.z - fb.z);
  const tl = out.thickVec.length();
  if (tl > 1e-6) out.eNormal.copy(out.thickVec).multiplyScalar(1 / tl);
  else out.eNormal.set(0, 1, 0);
  out.hingeFrac = st.hingeFrac;
  out.frontFrac = st.frontFrac;
}

export function interpolateLiveFrame(a: LiveFrame, b: LiveFrame, t: number, out: LiveFrame): void {
  out.le.lerpVectors(a.le, b.le, t);
  out.chordVec.lerpVectors(a.chordVec, b.chordVec, t);
  out.thickVec.lerpVectors(a.thickVec, b.thickVec, t);
  out.chord = a.chord + (b.chord - a.chord) * t;
  out.eChord.copy(out.chordVec);
  const cl = out.eChord.length();
  if (cl > 1e-7) out.eChord.multiplyScalar(1 / cl);
  else out.eChord.set(-1, 0, 0);
  const tl = out.thickVec.length();
  if (tl > 1e-7) out.eNormal.copy(out.thickVec).multiplyScalar(1 / tl);
  else out.eNormal.set(0, 1, 0);
  out.hingeFrac = a.hingeFrac;
  out.frontFrac = a.frontFrac;
}

export interface FuselageRingDef {
  x: number;
  cy: number;
  ry: number;
  rz: number;
  nodes: number[];
  mass: number;
}

export interface ControlSurfaceDef {
  id: string;
  label: string;
  surface: 'wing' | 'htail' | 'vtail';
  /** 0 = left, 1 = right, 2 = single centreline/vtail, 3 = both htail sides. */
  sides: number[];
  bays: number[];
  control: ControlKey;
  hingeFrac: number;
  maxDeflection: number;
  shortLabel: string;
}

export interface GearUnit {
  component: ComponentId;
  name: string;
  hub: number;
  attachNodes: number[];
  radius: number;
  width: number;
  side: -1 | 0 | 1;
  wheelAngle: number;
  wasOnGround: boolean;
}

export interface StripMeta {
  surface: 'wing' | 'htail' | 'vtail';
  side: -1 | 0 | 1;
  bay: number;
  u0: number;
  u1: number;
}

export interface WingDesignRow {
  zAbs: number;
  chord: number;
  xLe: number;
  yCenter: number;
  tc: number;
}

// ---------------------------------------------------------------------------
// Design tables
// ---------------------------------------------------------------------------

export const AF01 = {
  name: 'AF-01 Kestrel',
  targetMass: 1000,
  targetEmptyMass: 905,
  designLimitG: 4.4,
  ultimateFactor: 1.5,
  wingHalfSpan: 5.4,
  wingRootZ: 0.58,
  wingSpanFull: 10.8,
  htailHalfSpan: 2.22,
  finHeight: 1.9,
};

const WING_Z = [0.58, 1.3833, 2.1867, 2.99, 3.7933, 4.5967, 5.4];
const WING_BEAM_BAYS = WING_Z.length - 1;
const WING_RING: Array<{ frac: number; yn: number; massF: number; label: string }> = [
  { frac: 0.02, yn: 0.0, massF: 0.55, label: 'leading edge' },
  { frac: 0.2, yn: 0.5, massF: 1.25, label: 'front spar upper' },
  { frac: 0.64, yn: 0.34, massF: 1.0, label: 'rear spar upper' },
  { frac: 0.72, yn: 0.0, massF: 0.8, label: 'hinge stringer' },
  { frac: 0.64, yn: -0.34, massF: 1.0, label: 'rear spar lower' },
  { frac: 0.2, yn: -0.5, massF: 1.25, label: 'front spar lower' },
];
const WING_MASS_FACTOR_SUM = WING_RING.reduce((a, b) => a + b.massF, 0);

const WING_SECTION: SectionProps = {
  a0: 5.8,
  alphaZero: -0.036,
  stallPos: 0.225,
  stallNeg: 0.195,
  stallWidth: 0.11,
  cd0: 0.0085,
  sepLift: 1.06,
};

const HTAIL_Z = [0.32, 1.28, 2.22];
const HTAIL_RING = [
  { frac: 0.16, yn: 0.5, massF: 1.2 },
  { frac: 0.16, yn: -0.5, massF: 1.2 },
  { frac: 0.7, yn: 0.36, massF: 0.9 },
  { frac: 0.7, yn: -0.36, massF: 0.9 },
];
const HTAIL_SECTION: SectionProps = {
  a0: 4.9,
  alphaZero: 0,
  stallPos: 0.24,
  stallNeg: 0.24,
  stallWidth: 0.1,
  cd0: 0.011,
  sepLift: 1.0,
};

const FIN_Y = [0.32, 0.96, 1.56, 2.14];
const FIN_RING = [
  { frac: 0.16, zn: -0.5, massF: 1.2 }, // +normal side (-Z)
  { frac: 0.16, zn: 0.5, massF: 1.2 },
  { frac: 0.7, zn: -0.36, massF: 0.9 },
  { frac: 0.7, zn: 0.36, massF: 0.9 },
];
const FIN_SECTION: SectionProps = {
  a0: 4.4,
  alphaZero: 0,
  stallPos: 0.25,
  stallNeg: 0.25,
  stallWidth: 0.1,
  cd0: 0.012,
  sepLift: 1.0,
};

const FUS_X = [3.25, 2.55, 1.75, 0.95, 0.1, -0.8, -1.7, -2.55, -3.35, -4.02];
const FUS_CY = [0.1, 0.1, 0.07, 0.03, 0.0, 0.0, 0.04, 0.08, 0.14, 0.2];
const FUS_RY = [0.3, 0.46, 0.58, 0.65, 0.67, 0.65, 0.59, 0.46, 0.3, 0.12];
const FUS_RZ = [0.28, 0.44, 0.56, 0.62, 0.64, 0.62, 0.55, 0.42, 0.26, 0.1];
const FUS_MASS = [30, 62, 86, 96, 98, 90, 74, 52, 26, 9];

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function makeStrip(
  id: number,
  surface: 'wing' | 'htail' | 'vtail',
  side: -1 | 0 | 1,
  bay: number,
  sub: number,
  control: ControlKey,
  controlGain: number,
  segmentKey: string,
  section: SectionProps,
  incidence: number,
  groundEffectSpan: number,
  hingeFraction: number,
  attachNodes: number[],
  attachWeights: number[],
): AeroStrip {
  return {
    id,
    surface,
    side,
    bay,
    sub,
    control,
    controlGain,
    segmentKey,
    section,
    incidence,
    groundEffectSpan,
    hingeFraction,
    pA: new Vector3(),
    pB: new Vector3(),
    pC: new Vector3(),
    pMid: new Vector3(),
    eChord: new Vector3(-1, 0, 0),
    eSpan: new Vector3(0, 0, 1),
    eNormal: new Vector3(0, 1, 0),
    chord: 1,
    width: 0.8,
    area: 0.8,
    active: false,
    attachNodes,
    attachWeights,
    gamma: 0,
    alphaEff: 0,
    alphaGeom: 0,
    cl: 0,
    cd: 0,
    stall: 0,
    localSpeed: 0,
    q: 0,
    lift: 0,
    drag: 0,
    force: new Vector3(),
    effectiveWind: new Vector3(),
    induced: new Vector3(),
  };
}

function buildAttach(lo: FrameStation, hi: FrameStation, centerT: number): { nodes: number[]; weights: number[] } {
  const wH = (0.25 - lo.frontFrac) / (lo.hingeFrac - lo.frontFrac);
  const wF = (1 - wH) * 0.5;
  const t = centerT;
  const nodes = [
    lo.ftop,
    lo.fbot,
    lo.hinge >= 0 ? lo.hinge : lo.rtop,
    hi.ftop,
    hi.fbot,
    hi.hinge >= 0 ? hi.hinge : hi.rtop,
  ];
  // For 4-node surfaces the hinge centre is the average of rtop/rbot, so each
  // receives half of the hinge weight.
  if (lo.hinge < 0 && hi.hinge < 0) {
    const w = [wF * (1 - t), wF * (1 - t), wH * 0.5 * (1 - t), wF * t, wF * t, wH * 0.5 * t];
    return {
      nodes: [lo.ftop, lo.fbot, lo.rtop, lo.rbot, hi.ftop, hi.fbot, hi.rtop, hi.rbot],
      weights: [w[0], w[1], w[2], w[2], w[3], w[4], w[5], w[5]],
    };
  }
  const weights = [wF * (1 - t), wF * (1 - t), wH * (1 - t), wF * t, wF * t, wH * t];
  return { nodes, weights };
}

// ---------------------------------------------------------------------------
// Aircraft
// ---------------------------------------------------------------------------

export class Aircraft {
  body = new SoftBody();
  aero = new AerodynamicSolver();
  strips: AeroStrip[] = [];
  stripMeta: StripMeta[] = [];
  controls: ControlDeflections = {
    aileronL: 0,
    aileronR: 0,
    flapL: 0,
    flapR: 0,
    elevator: 0,
    rudder: 0,
    throttle: 0.04,
    engineOn: true,
  };

  fuselageRings: FuselageRingDef[] = [];
  noseNode = -1;
  tailNode = -1;

  wingStations: FrameStation[][] = [[], []];
  htailStations: FrameStation[][] = [[], []];
  finStations: FrameStation[] = [];

  wingDesign: WingDesignRow[] = [];
  controlSurfaces: ControlSurfaceDef[] = [];
  gearUnits: GearUnit[] = [];
  prop!: PropellerState;
  fuselageAero!: FuselageAero;

  // Cached live frames for aero geometry.
  private wingLive: LiveFrame[][] = [];
  private htailLive: LiveFrame[][] = [];
  private finLive: LiveFrame[] = [];
  private fuselageCenters: Vector3[] = [];

  private scratchA = createLiveFrame();
  private scratchB = createLiveFrame();
  private scratchMid = createLiveFrame();

  constructor() {
    this.build();
  }

  private sideKey(sideIdx: number): 'L' | 'R' {
    return sideIdx === 0 ? 'L' : 'R';
  }

  // ------------------------------------------------------------------ build

  private build(): void {
    const body = this.body;
    this.buildFuselage();
    this.buildWings();
    this.buildHorizontalTail();
    this.buildVerticalFin();
    this.buildGear();
    this.applyBallast();
    this.buildPropeller();
    this.buildFuselageAero();
    this.setupControlSurfaces();

    body.finalize();
    this.wingLive = this.wingStations.map((arr) => arr.map((s) => createLiveFrame(s.hingeFrac, s.frontFrac)));
    this.htailLive = this.htailStations.map((arr) => arr.map((s) => createLiveFrame(s.hingeFrac, s.frontFrac)));
    this.finLive = this.finStations.map((s) => createLiveFrame(s.hingeFrac, s.frontFrac));
    this.fuselageCenters = this.fuselageRings.map(() => new Vector3());
    this.aero.setStrips(this.strips);
    this.aero.fuselage = this.fuselageAero;
    this.aero.propellers = [this.prop];
    this.updateAeroGeometry();
  }

  private nearestFuselage(x: number, y: number, z: number, count: number, exclude = new Set<number>()): number[] {
    const arr: Array<{ i: number; d: number }> = [];
    for (let r = 0; r < this.fuselageRings.length; r++) {
      const ring = this.fuselageRings[r];
      for (const ni of ring.nodes) {
        if (exclude.has(ni)) continue;
        const p = this.body.nodes[ni].pos;
        const d = (p.x - x) ** 2 + (p.y - y) ** 2 + (p.z - z) ** 2;
        arr.push({ i: ni, d });
      }
    }
    arr.sort((a, b) => a.d - b.d);
    return arr.slice(0, count).map((e) => e.i);
  }

  private buildFuselage(): void {
    const body = this.body;
    for (let r = 0; r < FUS_X.length; r++) {
      const nodes: number[] = [];
      const perNode = FUS_MASS[r] / 8;
      for (let i = 0; i < 8; i++) {
        const a = Math.PI / 2 - (i * Math.PI) / 4;
        const y = FUS_CY[r] + FUS_RY[r] * Math.sin(a);
        const z = FUS_RZ[r] * Math.cos(a);
        const radius = r < 2 ? 0.22 : r > 7 ? 0.16 : 0.25;
        const idx = body.addNode(
          'fuselage',
          FUS_X[r],
          y,
          z,
          perNode,
          radius,
          'structure',
          `Fuselage frame ${r} node ${i}`,
        );
        nodes.push(idx);
      }
      this.fuselageRings.push({
        x: FUS_X[r],
        cy: FUS_CY[r],
        ry: FUS_RY[r],
        rz: FUS_RZ[r],
        nodes,
        mass: FUS_MASS[r],
      });
    }
    this.noseNode = body.addNode('fuselage', 3.82, 0.1, 0, 10, 0.2, 'structure', 'Nose tip');
    this.tailNode = body.addNode('fuselage', -4.44, 0.2, 0, 4, 0.12, 'structure', 'Tail cone tip');

    // Ring frames. The aft tail cone (rings 7-9) carries the horizontal tail
    // and fin loads, so it uses heavier frames and skin than the cabin.
    for (let r = 0; r < this.fuselageRings.length; r++) {
      const nodes = this.fuselageRings[r].nodes;
      const frameArea = r >= 7 ? 8.0e-4 : 3.8e-4;
      for (let i = 0; i < 8; i++) {
        body.addBeam(nodes[i], nodes[(i + 1) % 8], 'frame', frameArea, {
          component: 'fuselage',
          segmentKey: `fus:ring${r}`,
          label: `Fuselage ring frame ${r}`,
          kind: 'frame',
        });
      }
    }

    // Longerons + skin diagonals.
    for (let r = 0; r < this.fuselageRings.length - 1; r++) {
      const a = this.fuselageRings[r].nodes;
      const b = this.fuselageRings[r + 1].nodes;
      const key = `fus:bay${r}`;
      const tailBay = r >= 7;
      const longeronArea = tailBay ? 1.05e-3 : 4.6e-4;
      const skinArea = tailBay ? 2.4e-4 : 1.1e-4;
      for (let i = 0; i < 8; i++) {
        body.addBeam(a[i], b[i], 'frame', longeronArea, {
          component: 'fuselage',
          segmentKey: key,
          label: `Fuselage longeron bay ${r}`,
          kind: 'longeron',
        });
        const j = (i + 1) % 8;
        body.addBeam(a[i], b[j], 'stringer', skinArea, {
          component: 'fuselage',
          segmentKey: key,
          label: `Fuselage skin panel bay ${r}`,
          kind: 'skin',
        });
        body.addBeam(a[j], b[i], 'stringer', skinArea, {
          component: 'fuselage',
          segmentKey: key,
          label: `Fuselage skin panel bay ${r}`,
          kind: 'skin',
        });
      }
    }

    // Nose and tail cones.
    const first = this.fuselageRings[0].nodes;
    const last = this.fuselageRings[this.fuselageRings.length - 1].nodes;
    for (let i = 0; i < 8; i++) {
      body.addBeam(this.noseNode, first[i], 'frame', 2.2e-4, {
        component: 'fuselage',
        segmentKey: 'fus:nose',
        label: 'Engine cowl skin',
        kind: 'skin',
      });
      body.addBeam(this.tailNode, last[i], 'stringer', 1.6e-4, {
        component: 'fuselage',
        segmentKey: 'fus:tail',
        label: 'Tail cone skin',
        kind: 'skin',
      });
    }
  }

  private buildWings(): void {
    const body = this.body;
    const nBays = WING_BEAM_BAYS;
    for (let sideIdx = 0; sideIdx < 2; sideIdx++) {
      const side = sideIdx === 0 ? -1 : 1;
      const comp: ComponentId = side < 0 ? 'wingL' : 'wingR';
      const stations: FrameStation[] = [];
      const stationNodes: number[][] = [];

      for (let st = 0; st < WING_Z.length; st++) {
        const s = (WING_Z[st] - AF01.wingRootZ) / (AF01.wingHalfSpan - AF01.wingRootZ);
        const chord = lerp(1.78, 0.94, s);
        const xLe = lerp(0.72, 0.12, s);
        const tc = lerp(0.15, 0.105, s);
        const thick = tc * chord;
        const yc = -0.08 + (WING_Z[st] - AF01.wingRootZ) * Math.tan((4.5 * Math.PI) / 180);
        if (side > 0) this.wingDesign.push({ zAbs: WING_Z[st], chord, xLe, yCenter: yc, tc });
        const stationTotal = lerp(18.5, 6.2, s);
        const nodes: number[] = [];
        for (let c = 0; c < WING_RING.length; c++) {
          const ring = WING_RING[c];
          const x = xLe - ring.frac * chord;
          const y = yc + ring.yn * thick;
          const z = side * WING_Z[st];
          const mass = (stationTotal * ring.massF) / WING_MASS_FACTOR_SUM;
          const idx = body.addNode(
            comp,
            x,
            y,
            z,
            mass,
            0.17,
            'structure',
            `${this.sideKey(sideIdx)} wing ${ring.label} station ${st}`,
          );
          nodes.push(idx);
        }
        stationNodes.push(nodes);
        stations.push({
          le: nodes[0],
          ftop: nodes[1],
          fbot: nodes[5],
          rtop: nodes[2],
          rbot: nodes[4],
          hinge: nodes[3],
          frontFrac: 0.2,
          hingeFrac: 0.72,
          chordDesign: chord,
          thicknessDesign: thick,
        });
      }
      this.wingStations[sideIdx] = stations;

      // Station rings (ribs, spar webs, torsion diagonals).
      for (let st = 0; st < stations.length; st++) {
        const n = stationNodes[st];
        const segKey = `${comp}:bay${Math.max(0, Math.min(nBays - 1, st - 1))}`;
        const rib = (a: number, b: number, area: number, label: string, mat: MaterialName = 'rib') =>
          body.addBeam(n[a], n[b], mat, area, { component: comp, segmentKey: segKey, label, kind: 'rib' });
        rib(0, 1, 2.2e-4, 'Wing leading-edge rib');
        rib(1, 2, 2.2e-4, 'Wing upper skin rib');
        rib(2, 3, 1.3e-4, 'Wing rear upper rib');
        rib(3, 4, 1.3e-4, 'Wing rear lower rib');
        rib(4, 5, 2.2e-4, 'Wing lower skin rib');
        rib(5, 0, 2.2e-4, 'Wing lower leading-edge rib');
        rib(1, 5, 4.5e-4, 'Front spar web', 'carbonSpar');
        rib(2, 4, 2.6e-4, 'Rear spar web', 'carbonSpar');
        rib(1, 4, 1.0e-4, 'Wing torsion diagonal', 'carbonSkin');
        rib(2, 5, 1.0e-4, 'Wing torsion diagonal', 'carbonSkin');
      }

      // Bays: longitudinal spars + shear/skin cross braces.
      for (let bay = 0; bay < nBays; bay++) {
        const a = stationNodes[bay];
        const b = stationNodes[bay + 1];
        const segKey = `${comp}:bay${bay}`;
        const sparDefs: Array<{ code: number; mat: MaterialName; area: number; label: string }> = [
          { code: 0, mat: 'rib', area: 1.9e-4, label: 'Leading-edge stringer' },
          { code: 1, mat: 'carbonSpar', area: 9.0e-4, label: 'Front spar upper cap' },
          { code: 2, mat: 'carbonSpar', area: 5.5e-4, label: 'Rear spar upper cap' },
          { code: 3, mat: 'rib', area: 2.4e-4, label: 'Hinge-line stringer' },
          { code: 4, mat: 'carbonSpar', area: 5.5e-4, label: 'Rear spar lower cap' },
          { code: 5, mat: 'carbonSpar', area: 9.0e-4, label: 'Front spar lower cap' },
        ];
        for (const d of sparDefs) {
          body.addBeam(a[d.code], b[d.code], d.mat, d.area, {
            component: comp,
            segmentKey: segKey,
            label: `${this.sideKey(sideIdx)} ${d.label}`,
            kind: 'spar',
          });
        }
        const braces: Array<[number, number]> = [
          [1, 2],
          [2, 1],
          [5, 4],
          [4, 5],
          [1, 5],
          [5, 1],
          [2, 4],
          [4, 2],
          [0, 1],
          [1, 0],
          [0, 5],
          [5, 0],
        ];
        for (const [ca, cb] of braces) {
          body.addBeam(a[ca], b[cb], 'carbonSkin', 1.05e-4, {
            component: comp,
            segmentKey: segKey,
            label: `${this.sideKey(sideIdx)} wing skin / shear web`,
            kind: 'skin',
          });
        }
      }

      // Root fittings: nearest fuselage nodes for every root-ring node.
      const rootNodes = stationNodes[0];
      for (let c = 0; c < 6; c++) {
        const p = body.nodes[rootNodes[c]].pos;
        const targets = this.nearestFuselage(p.x, p.y, p.z, 3);
        for (const t of targets) {
          body.addBeam(rootNodes[c], t, 'joint', 7.5e-4, {
            component: comp,
            segmentKey: `${comp}:root`,
            label: `${this.sideKey(sideIdx)} wing root fitting`,
            kind: 'joint',
          });
        }
      }
    }

    // Carry-through spars between left and right root stations.
    const leftRoot = this.wingStations[0][0];
    const rightRoot = this.wingStations[1][0];
    const lNodes = [leftRoot.le, leftRoot.ftop, leftRoot.rtop, leftRoot.hinge, leftRoot.rbot, leftRoot.fbot];
    const rNodes = [rightRoot.le, rightRoot.ftop, rightRoot.rtop, rightRoot.hinge, rightRoot.rbot, rightRoot.fbot];
    const carryAreas = [5.5e-4, 1.45e-3, 1.05e-3, 5.5e-4, 1.05e-3, 1.45e-3];
    const carryMats: MaterialName[] = ['joint', 'carbonSpar', 'carbonSpar', 'joint', 'carbonSpar', 'carbonSpar'];
    for (let c = 0; c < 6; c++) {
      body.addBeam(lNodes[c], rNodes[c], carryMats[c], carryAreas[c], {
        component: 'fuselage',
        segmentKey: 'wing:carry',
        label: 'Wing carry-through spar',
        kind: 'carry',
      });
    }

    // Aerodynamic strips. Left tip -> root, then right root -> tip.
    for (let bay = nBays - 1; bay >= 0; bay--) {
      for (let sub = 1; sub >= 0; sub--) this.addWingStrip(0, bay, sub);
    }
    for (let bay = 0; bay < nBays; bay++) {
      for (let sub = 0; sub < 2; sub++) this.addWingStrip(1, bay, sub);
    }
  }

  private addWingStrip(sideIdx: number, bay: number, sub: number): void {
    const side = sideIdx === 0 ? -1 : 1;
    const comp: ComponentId = side < 0 ? 'wingL' : 'wingR';
    const lo = this.wingStations[sideIdx][bay];
    const hi = this.wingStations[sideIdx][bay + 1];
    const centerT = sub * 0.5 + 0.25;
    const attach = buildAttach(lo, hi, centerT);
    let control: ControlKey = 'none';
    let gain = 0;
    if (bay >= 4) {
      control = side < 0 ? 'aileronL' : 'aileronR';
      gain = 0.58;
    } else if (bay >= 1) {
      control = side < 0 ? 'flapL' : 'flapR';
      gain = 0.55;
    }
    const s =
      (WING_Z[bay] + (WING_Z[bay + 1] - WING_Z[bay]) * centerT - AF01.wingRootZ) / (AF01.wingHalfSpan - AF01.wingRootZ);
    const id = this.strips.length;
    const strip = makeStrip(
      id,
      'wing',
      side,
      bay,
      sub,
      control,
      gain,
      `${comp}:bay${bay}`,
      WING_SECTION,
      0.03 * (1 - s),
      AF01.wingSpanFull,
      0.72,
      attach.nodes,
      attach.weights,
    );
    this.strips.push(strip);
    this.stripMeta.push({ surface: 'wing', side, bay, u0: sub * 0.5, u1: (sub + 1) * 0.5 });
  }

  private buildHorizontalTail(): void {
    const body = this.body;
    const nBays = HTAIL_Z.length - 1;
    const ringFactorSum = HTAIL_RING.reduce((a, b) => a + b.massF, 0);
    for (let sideIdx = 0; sideIdx < 2; sideIdx++) {
      const side = sideIdx === 0 ? -1 : 1;
      const comp: ComponentId = side < 0 ? 'htailL' : 'htailR';
      const stations: FrameStation[] = [];
      const stationNodes: number[][] = [];
      for (let st = 0; st < HTAIL_Z.length; st++) {
        const s = (HTAIL_Z[st] - HTAIL_Z[0]) / (HTAIL_Z[HTAIL_Z.length - 1] - HTAIL_Z[0]);
        const chord = lerp(0.98, 0.6, s);
        const xLe = lerp(-2.92, -3.46, s);
        const tc = lerp(0.11, 0.09, s);
        const thick = tc * chord;
        const yc = 0.24 + (HTAIL_Z[st] - HTAIL_Z[0]) * Math.tan((2.0 * Math.PI) / 180);
        const stationTotal = lerp(6.2, 2.6, s);
        const nodes: number[] = [];
        for (let c = 0; c < 4; c++) {
          const ring = HTAIL_RING[c];
          const mass = (stationTotal * ring.massF) / ringFactorSum;
          const idx = body.addNode(
            comp,
            xLe - ring.frac * chord,
            yc + ring.yn * thick,
            side * HTAIL_Z[st],
            mass,
            0.13,
            'structure',
            `${this.sideKey(sideIdx)} stabilizer station ${st} node ${c}`,
          );
          nodes.push(idx);
        }
        stationNodes.push(nodes);
        stations.push({
          le: -1,
          ftop: nodes[0],
          fbot: nodes[1],
          rtop: nodes[2],
          rbot: nodes[3],
          hinge: -1,
          frontFrac: 0.16,
          hingeFrac: 0.7,
          chordDesign: chord,
          thicknessDesign: thick,
        });
      }
      this.htailStations[sideIdx] = stations;

      for (let st = 0; st < stations.length; st++) {
        const n = stationNodes[st];
        const segKey = `${comp}:bay${Math.max(0, Math.min(nBays - 1, st - 1))}`;
        const rib = (a: number, b: number, mat: MaterialName, area: number, label: string) =>
          body.addBeam(n[a], n[b], mat, area, { component: comp, segmentKey: segKey, label, kind: 'rib' });
        rib(0, 1, 'rib', 2.4e-4, 'Stabilizer front rib');
        rib(1, 3, 'rib', 2.2e-4, 'Stabilizer lower rib');
        rib(3, 2, 'rib', 2.2e-4, 'Stabilizer trailing rib');
        rib(2, 0, 'rib', 2.2e-4, 'Stabilizer upper rib');
        rib(0, 3, 'carbonSkin', 1.3e-4, 'Stabilizer torsion diagonal');
        rib(1, 2, 'carbonSkin', 1.3e-4, 'Stabilizer torsion diagonal');
      }

      for (let bay = 0; bay < nBays; bay++) {
        const a = stationNodes[bay];
        const b = stationNodes[bay + 1];
        const segKey = `${comp}:bay${bay}`;
        body.addBeam(a[0], b[0], 'carbonSpar', 2.7e-4, {
          component: comp,
          segmentKey: segKey,
          label: 'Stabilizer front spar upper',
          kind: 'spar',
        });
        body.addBeam(a[1], b[1], 'carbonSpar', 2.7e-4, {
          component: comp,
          segmentKey: segKey,
          label: 'Stabilizer front spar lower',
          kind: 'spar',
        });
        body.addBeam(a[2], b[2], 'carbonSpar', 1.6e-4, {
          component: comp,
          segmentKey: segKey,
          label: 'Stabilizer rear spar upper',
          kind: 'spar',
        });
        body.addBeam(a[3], b[3], 'carbonSpar', 1.6e-4, {
          component: comp,
          segmentKey: segKey,
          label: 'Stabilizer rear spar lower',
          kind: 'spar',
        });
        const braces: Array<[number, number]> = [
          [0, 2],
          [2, 0],
          [1, 3],
          [3, 1],
          [0, 3],
          [3, 0],
          [1, 2],
          [2, 1],
        ];
        for (const [ca, cb] of braces) {
          body.addBeam(a[ca], b[cb], 'carbonSkin', 1.2e-4, {
            component: comp,
            segmentKey: segKey,
            label: 'Stabilizer skin / shear web',
            kind: 'skin',
          });
        }
      }

      const rootNodes = stationNodes[0];
      for (let c = 0; c < 4; c++) {
        const p = body.nodes[rootNodes[c]].pos;
        const targets = this.nearestFuselage(p.x, p.y, p.z, 5, new Set(rootNodes));
        for (const t of targets) {
          body.addBeam(rootNodes[c], t, 'joint', 1.1e-3, {
            component: comp,
            segmentKey: `${comp}:root`,
            label: `${this.sideKey(sideIdx)} stabilizer root fitting`,
            kind: 'joint',
          });
        }
      }
    }

    // Horizontal stabilizer carry-through.
    const lr = this.htailStations[0][0];
    const rr = this.htailStations[1][0];
    const lNodes = [lr.ftop, lr.fbot, lr.rtop, lr.rbot];
    const rNodes = [rr.ftop, rr.fbot, rr.rtop, rr.rbot];
    for (let c = 0; c < 4; c++) {
      body.addBeam(lNodes[c], rNodes[c], 'carbonSpar', c < 2 ? 9e-4 : 6e-4, {
        component: 'fuselage',
        segmentKey: 'htail:carry',
        label: 'Stabilizer carry-through spar',
        kind: 'carry',
      });
    }

    for (let bay = nBays - 1; bay >= 0; bay--) {
      for (let sub = 1; sub >= 0; sub--) this.addHtailStrip(0, bay, sub);
    }
    for (let bay = 0; bay < nBays; bay++) {
      for (let sub = 0; sub < 2; sub++) this.addHtailStrip(1, bay, sub);
    }
  }

  private addHtailStrip(sideIdx: number, bay: number, sub: number): void {
    const side = sideIdx === 0 ? -1 : 1;
    const comp: ComponentId = side < 0 ? 'htailL' : 'htailR';
    const lo = this.htailStations[sideIdx][bay];
    const hi = this.htailStations[sideIdx][bay + 1];
    const centerT = sub * 0.5 + 0.25;
    const attach = buildAttach(lo, hi, centerT);
    const id = this.strips.length;
    const strip = makeStrip(
      id,
      'htail',
      side,
      bay,
      sub,
      'elevator',
      0.56,
      `${comp}:bay${bay}`,
      HTAIL_SECTION,
      -0.018,
      AF01.htailHalfSpan * 2,
      0.7,
      attach.nodes,
      attach.weights,
    );
    this.strips.push(strip);
    this.stripMeta.push({ surface: 'htail', side, bay, u0: sub * 0.5, u1: (sub + 1) * 0.5 });
  }

  private buildVerticalFin(): void {
    const body = this.body;
    const nBays = FIN_Y.length - 1;
    const ringFactorSum = FIN_RING.reduce((a, b) => a + b.massF, 0);
    const stations: FrameStation[] = [];
    const stationNodes: number[][] = [];
    for (let st = 0; st < FIN_Y.length; st++) {
      const s = (FIN_Y[st] - FIN_Y[0]) / (FIN_Y[FIN_Y.length - 1] - FIN_Y[0]);
      const chord = lerp(1.52, 0.7, s);
      const xLe = lerp(-2.78, -3.55, s);
      const tc = lerp(0.1, 0.09, s);
      const thick = tc * chord;
      const stationTotal = lerp(5.2, 2.0, s);
      const nodes: number[] = [];
      for (let c = 0; c < 4; c++) {
        const ring = FIN_RING[c];
        const mass = (stationTotal * ring.massF) / ringFactorSum;
        const idx = body.addNode(
          'vtail',
          xLe - ring.frac * chord,
          FIN_Y[st],
          ring.zn * thick,
          mass,
          0.13,
          'structure',
          `Fin station ${st} node ${c}`,
        );
        nodes.push(idx);
      }
      stationNodes.push(nodes);
      stations.push({
        le: -1,
        ftop: nodes[0],
        fbot: nodes[1],
        rtop: nodes[2],
        rbot: nodes[3],
        hinge: -1,
        frontFrac: 0.16,
        hingeFrac: 0.7,
        chordDesign: chord,
        thicknessDesign: thick,
      });
    }
    this.finStations = stations;

    for (let st = 0; st < stations.length; st++) {
      const n = stationNodes[st];
      const segKey = `vtail:bay${Math.max(0, Math.min(nBays - 1, st - 1))}`;
      const rib = (a: number, b: number, mat: MaterialName, area: number, label: string) =>
        body.addBeam(n[a], n[b], mat, area, { component: 'vtail', segmentKey: segKey, label, kind: 'rib' });
      rib(0, 1, 'rib', 2.4e-4, 'Fin front rib');
      rib(1, 3, 'rib', 2.2e-4, 'Fin right rib');
      rib(3, 2, 'rib', 2.2e-4, 'Fin trailing rib');
      rib(2, 0, 'rib', 2.2e-4, 'Fin left rib');
      rib(0, 3, 'carbonSkin', 1.3e-4, 'Fin torsion diagonal');
      rib(1, 2, 'carbonSkin', 1.3e-4, 'Fin torsion diagonal');
    }

    for (let bay = 0; bay < nBays; bay++) {
      const a = stationNodes[bay];
      const b = stationNodes[bay + 1];
      const segKey = `vtail:bay${bay}`;
      body.addBeam(a[0], b[0], 'carbonSpar', 2.8e-4, {
        component: 'vtail',
        segmentKey: segKey,
        label: 'Fin front spar left',
        kind: 'spar',
      });
      body.addBeam(a[1], b[1], 'carbonSpar', 2.8e-4, {
        component: 'vtail',
        segmentKey: segKey,
        label: 'Fin front spar right',
        kind: 'spar',
      });
      body.addBeam(a[2], b[2], 'carbonSpar', 1.6e-4, {
        component: 'vtail',
        segmentKey: segKey,
        label: 'Fin rear spar left',
        kind: 'spar',
      });
      body.addBeam(a[3], b[3], 'carbonSpar', 1.6e-4, {
        component: 'vtail',
        segmentKey: segKey,
        label: 'Fin rear spar right',
        kind: 'spar',
      });
      const braces: Array<[number, number]> = [
        [0, 2],
        [2, 0],
        [1, 3],
        [3, 1],
        [0, 3],
        [3, 0],
        [1, 2],
        [2, 1],
      ];
      for (const [ca, cb] of braces) {
        body.addBeam(a[ca], b[cb], 'carbonSkin', 1.2e-4, {
          component: 'vtail',
          segmentKey: segKey,
          label: 'Fin skin / shear web',
          kind: 'skin',
        });
      }
    }

    const rootNodes = stationNodes[0];
    for (let c = 0; c < 4; c++) {
      const p = body.nodes[rootNodes[c]].pos;
      const targets = this.nearestFuselage(p.x, p.y, p.z, 5, new Set(rootNodes));
      for (const t of targets) {
        body.addBeam(rootNodes[c], t, 'joint', 1.1e-3, {
          component: 'vtail',
          segmentKey: 'vtail:root',
          label: 'Fin root fitting',
          kind: 'joint',
        });
      }
    }

    for (let bay = 0; bay < nBays; bay++) {
      for (let sub = 0; sub < 2; sub++) this.addFinStrip(bay, sub);
    }
  }

  private addFinStrip(bay: number, sub: number): void {
    const lo = this.finStations[bay];
    const hi = this.finStations[bay + 1];
    const centerT = sub * 0.5 + 0.25;
    const attach = buildAttach(lo, hi, centerT);
    const id = this.strips.length;
    const strip = makeStrip(
      id,
      'vtail',
      0,
      bay,
      sub,
      'rudder',
      0.56,
      `vtail:bay${bay}`,
      FIN_SECTION,
      0,
      2.3,
      0.7,
      attach.nodes,
      attach.weights,
    );
    this.strips.push(strip);
    this.stripMeta.push({ surface: 'vtail', side: 0, bay, u0: sub * 0.5, u1: (sub + 1) * 0.5 });
  }

  private addGearUnit(
    component: ComponentId,
    name: string,
    hubPos: [number, number, number],
    hubMass: number,
    radius: number,
    width: number,
    side: -1 | 0 | 1,
    strutArea: number,
    attachProbe: [number, number, number],
    attachTargets?: number[],
  ): void {
    const body = this.body;
    const hub = body.addNode(component, hubPos[0], hubPos[1], hubPos[2], hubMass, radius, 'wheel', `${name} wheel hub`);
    const targets =
      attachTargets ?? this.nearestFuselage(attachProbe[0], attachProbe[1], attachProbe[2], 3, new Set([hub]));
    for (const t of targets) {
      body.addBeam(hub, t, 'gear', strutArea, {
        component,
        segmentKey: `${component}:struts`,
        label: `${name} strut`,
        kind: 'gear',
      });
    }
    this.gearUnits.push({
      component,
      name,
      hub,
      attachNodes: targets,
      radius,
      width,
      side,
      wheelAngle: 0,
      wasOnGround: false,
    });
  }

  private buildGear(): void {
    // Main gear hangs from the wing front spar with a rear drag brace to the
    // rear spar and a lateral brace to the fuselage. The earlier all-fuselage
    // tripod was almost horizontal and could not carry vertical load.
    const rSt = this.wingStations[1][1];
    const lSt = this.wingStations[0][1];
    const fusR = this.nearestFuselage(-0.05, -0.2, 0.5, 1);
    const fusL = this.nearestFuselage(-0.05, -0.2, -0.5, 1);
    // Hubs sit near 40% wing chord, about 0.23 m aft of the centre of mass,
    // so the nose wheel carries roughly 10% of the weight and the aircraft
    // rotates cleanly about the main gear.
    this.addGearUnit(
      'gearR',
      'Right main gear',
      [-0.05, -0.64, 1.36],
      10,
      0.3,
      0.2,
      1,
      3.4e-5,
      [-0.05, -0.52, 0.46],
      [rSt.rbot, rSt.fbot, ...fusR],
    );
    this.addGearUnit(
      'gearL',
      'Left main gear',
      [-0.05, -0.64, -1.36],
      10,
      0.3,
      0.2,
      -1,
      3.4e-5,
      [-0.05, -0.52, -0.46],
      [lSt.rbot, lSt.fbot, ...fusL],
    );
    this.addGearUnit('gearNose', 'Nose gear', [2.62, -0.75, 0], 7, 0.26, 0.14, 0, 2.4e-5, [2.6, -0.42, 0.0]);
  }

  private applyBallast(): void {
    const body = this.body;
    const target = AF01.targetMass;
    const current = body.totalMass();
    const ballast = target - current;
    if (ballast <= 0) return;
    // Fuel, systems, occupants and avionics concentrated around the cabin.
    // Biased forward so the centre of mass sits ahead of the main gear and
    // the nose wheel carries a useful share of the weight on the ground.
    const ringWeights: Array<[number, number]> = [
      [0, 0.12],
      [1, 0.3],
      [2, 0.34],
      [3, 0.24],
    ];
    for (const [ringIdx, w] of ringWeights) {
      const ring = this.fuselageRings[ringIdx];
      const per = (ballast * w) / ring.nodes.length;
      for (const ni of ring.nodes) {
        const n = body.nodes[ni];
        n.mass += per;
        n.baseInvMass = 1 / n.mass;
        n.invMass = n.baseInvMass;
      }
    }
  }

  private buildPropeller(): void {
    const ring0 = this.fuselageRings[0].nodes;
    const attachNodes = ring0.slice();
    const attachWeights = ring0.map(() => 1 / ring0.length);
    const origin = new Vector3(4.02, 0.1, 0);
    const axis = new Vector3(1, 0, 0);
    this.prop = {
      origin,
      axis,
      radius: 1.1,
      blades: 3,
      radialElements: 6,
      chordRoot: 0.145,
      chordTip: 0.08,
      twist: 0.26,
      pitchMin: 0.16,
      pitchMax: 0.68,
      beta75: 0.22,
      targetOmega: (2350 * Math.PI * 2) / 60,
      maxPower: 260000,
      maxTorque: 1150,
      inertia: 6.0,
      omega: 0,
      angle: 0,
      attachNodes,
      attachWeights,
      reactionTop: ring0[0],
      reactionBottom: ring0[4],
      thrust: 0,
      torqueProp: 0,
      torqueEngine: 0,
      efficiency: 0,
      rpm: 0,
      wash: {
        origin: origin.clone(),
        axis: axis.clone(),
        radius: 1.1,
        delta: 0,
      },
    };
  }

  private buildFuselageAero(): void {
    const ring = this.fuselageRings[4];
    this.fuselageAero = {
      frontPos: new Vector3(),
      rearPos: new Vector3(),
      centerPos: new Vector3(),
      centerVel: new Vector3(),
      attachCenter: ring.nodes.slice(),
      weightsCenter: ring.nodes.map(() => 1 / ring.nodes.length),
      areaRef: 1.25,
      cdAxial: 0.085,
      areaCross: 2.6,
      cdCross: 0.56,
    };
  }

  private setupControlSurfaces(): void {
    this.controlSurfaces = [
      {
        id: 'aileronL',
        shortLabel: 'AIL L',
        label: 'Left aileron',
        surface: 'wing',
        sides: [0],
        bays: [4, 5],
        control: 'aileronL',
        hingeFrac: 0.72,
        maxDeflection: 0.3,
      },
      {
        id: 'aileronR',
        shortLabel: 'AIL R',
        label: 'Right aileron',
        surface: 'wing',
        sides: [1],
        bays: [4, 5],
        control: 'aileronR',
        hingeFrac: 0.72,
        maxDeflection: 0.3,
      },
      {
        id: 'flapL',
        shortLabel: 'FLAP L',
        label: 'Left flap',
        surface: 'wing',
        sides: [0],
        bays: [1, 2, 3],
        control: 'flapL',
        hingeFrac: 0.72,
        maxDeflection: 0.36,
      },
      {
        id: 'flapR',
        shortLabel: 'FLAP R',
        label: 'Right flap',
        surface: 'wing',
        sides: [1],
        bays: [1, 2, 3],
        control: 'flapR',
        hingeFrac: 0.72,
        maxDeflection: 0.36,
      },
      {
        id: 'elevator',
        shortLabel: 'ELEV',
        label: 'Elevator',
        surface: 'htail',
        sides: [0, 1],
        bays: [0, 1],
        control: 'elevator',
        hingeFrac: 0.7,
        maxDeflection: 0.34,
      },
      {
        id: 'rudder',
        shortLabel: 'RUD',
        label: 'Rudder',
        surface: 'vtail',
        sides: [2],
        bays: [0, 1, 2],
        control: 'rudder',
        hingeFrac: 0.7,
        maxDeflection: 0.36,
      },
    ];
  }

  // ------------------------------------------------------------------ live geometry

  /** Update aero strip geometry, fuselage drag frame, prop frame and wheel directions. */
  updateAeroGeometry(): void {
    const body = this.body;
    const nodes = body.nodes;

    // Fuselage ring centres.
    for (let r = 0; r < this.fuselageRings.length; r++) {
      const ring = this.fuselageRings[r];
      const c = this.fuselageCenters[r];
      c.set(0, 0, 0);
      for (const ni of ring.nodes) c.add(nodes[ni].pos);
      c.multiplyScalar(1 / ring.nodes.length);
    }

    // Live station frames.
    for (let si = 0; si < 2; si++) {
      for (let st = 0; st < this.wingStations[si].length; st++) {
        extractStationFrame(body, this.wingStations[si][st], this.wingLive[si][st]);
      }
      for (let st = 0; st < this.htailStations[si].length; st++) {
        extractStationFrame(body, this.htailStations[si][st], this.htailLive[si][st]);
      }
    }
    for (let st = 0; st < this.finStations.length; st++) {
      extractStationFrame(body, this.finStations[st], this.finLive[st]);
    }

    // Strip geometry from live station frames.
    for (let i = 0; i < this.strips.length; i++) {
      const s = this.strips[i];
      const meta = this.stripMeta[i];
      let fLo: LiveFrame;
      let fHi: LiveFrame;
      if (meta.surface === 'wing') {
        const si = meta.side < 0 ? 0 : 1;
        fLo = this.wingLive[si][meta.bay];
        fHi = this.wingLive[si][meta.bay + 1];
      } else if (meta.surface === 'htail') {
        const si = meta.side < 0 ? 0 : 1;
        fLo = this.htailLive[si][meta.bay];
        fHi = this.htailLive[si][meta.bay + 1];
      } else {
        fLo = this.finLive[meta.bay];
        fHi = this.finLive[meta.bay + 1];
      }
      interpolateLiveFrame(fLo, fHi, meta.u0, this.scratchA);
      interpolateLiveFrame(fLo, fHi, meta.u1, this.scratchB);
      const fa = this.scratchA;
      const fb = this.scratchB;

      // Quarter-chord points at both span edges.
      let ax = fa.le.x + fa.chordVec.x * 0.25;
      let ay = fa.le.y + fa.chordVec.y * 0.25;
      let az = fa.le.z + fa.chordVec.z * 0.25;
      let bx = fb.le.x + fb.chordVec.x * 0.25;
      let by = fb.le.y + fb.chordVec.y * 0.25;
      let bz = fb.le.z + fb.chordVec.z * 0.25;
      // Full lifting surfaces are ordered left -> right. On the left side, u0
      // is inboard and u1 is outboard, so swap to put the left endpoint in A.
      if ((meta.surface === 'wing' || meta.surface === 'htail') && meta.side < 0) {
        const tx = ax;
        const ty = ay;
        const tz = az;
        ax = bx;
        ay = by;
        az = bz;
        bx = tx;
        by = ty;
        bz = tz;
      }
      s.pA.set(ax, ay, az);
      s.pB.set(bx, by, bz);
      s.pMid.set((ax + bx) * 0.5, (ay + by) * 0.5, (az + bz) * 0.5);

      // Chord direction & average chord.
      let cvx = fa.chordVec.x + fb.chordVec.x;
      let cvy = fa.chordVec.y + fb.chordVec.y;
      let cvz = fa.chordVec.z + fb.chordVec.z;
      const cvLen = Math.hypot(cvx, cvy, cvz);
      if (cvLen > 1e-6) {
        cvx /= cvLen;
        cvy /= cvLen;
        cvz /= cvLen;
      } else {
        cvx = -1;
        cvy = 0;
        cvz = 0;
      }
      s.eChord.set(cvx, cvy, cvz);
      s.chord = (fa.chord + fb.chord) * 0.5;

      let sx = bx - ax;
      let sy = by - ay;
      let sz = bz - az;
      const w = Math.hypot(sx, sy, sz);
      s.width = w;
      if (w > 1e-6) {
        sx /= w;
        sy /= w;
        sz /= w;
      } else {
        sx = 0;
        sy = 0;
        sz = 1;
      }
      s.eSpan.set(sx, sy, sz);
      // eNormal = eChord x eSpan
      let nx = cvy * sz - cvz * sy;
      let ny = cvz * sx - cvx * sz;
      let nz = cvx * sy - cvy * sx;
      const nl = Math.hypot(nx, ny, nz);
      if (nl > 1e-6) {
        nx /= nl;
        ny /= nl;
        nz /= nl;
      } else {
        nx = 0;
        ny = 1;
        nz = 0;
      }
      s.eNormal.set(nx, ny, nz);
      s.pC.set(s.pMid.x + cvx * 0.5 * s.chord, s.pMid.y + cvy * 0.5 * s.chord, s.pMid.z + cvz * 0.5 * s.chord);
      s.area = Math.max(0, s.chord * s.width);
    }

    // Fuselage drag frame.
    const fus = this.fuselageAero;
    const nose = nodes[this.noseNode].pos;
    const tail = nodes[this.tailNode].pos;
    fus.frontPos.copy(nose);
    fus.rearPos.copy(tail);
    fus.centerPos.copy(this.fuselageCenters[4]);
    fus.centerVel.set(0, 0, 0);
    for (let k = 0; k < fus.attachCenter.length; k++) {
      fus.centerVel.addScaledVector(nodes[fus.attachCenter[k]].vel, fus.weightsCenter[k]);
    }

    // Propeller frame: live longitudinal axis, hub slightly ahead of the nose.
    const prop = this.prop;
    const pAxisX = this.fuselageCenters[0].x - this.fuselageCenters[6].x;
    const pAxisY = this.fuselageCenters[0].y - this.fuselageCenters[6].y;
    const pAxisZ = this.fuselageCenters[0].z - this.fuselageCenters[6].z;
    const al = Math.hypot(pAxisX, pAxisY, pAxisZ);
    if (al > 0.4) prop.axis.set(pAxisX / al, pAxisY / al, pAxisZ / al);
    else prop.axis.set(1, 0, 0);
    prop.origin.copy(nose).addScaledVector(prop.axis, 0.2);

    // Wheel rolling direction follows the projected longitudinal axis.
    let fx = prop.axis.x;
    let fz = prop.axis.z;
    const fh = Math.hypot(fx, fz);
    if (fh > 0.15) {
      fx /= fh;
      fz /= fh;
    } else {
      fx = 1;
      fz = 0;
    }
    for (const g of this.gearUnits) {
      nodes[g.hub].wheelForward.set(fx, 0, fz).normalize();
    }
  }

  /** Sample a wing/htail frame along a bay. sideIdx: 0 left, 1 right. */
  sampleSurfaceFrame(
    surface: 'wing' | 'htail' | 'vtail',
    sideIdx: number,
    bay: number,
    t: number,
    out: LiveFrame,
  ): void {
    if (surface === 'vtail') {
      const a = createLiveFrame(this.finStations[bay].hingeFrac, this.finStations[bay].frontFrac);
      const b = createLiveFrame(this.finStations[bay + 1].hingeFrac, this.finStations[bay + 1].frontFrac);
      extractStationFrame(this.body, this.finStations[bay], a);
      extractStationFrame(this.body, this.finStations[bay + 1], b);
      interpolateLiveFrame(a, b, t, out);
      return;
    }
    const stations = surface === 'wing' ? this.wingStations[sideIdx] : this.htailStations[sideIdx];
    const a = createLiveFrame(stations[bay].hingeFrac, stations[bay].frontFrac);
    const b = createLiveFrame(stations[bay + 1].hingeFrac, stations[bay + 1].frontFrac);
    extractStationFrame(this.body, stations[bay], a);
    extractStationFrame(this.body, stations[bay + 1], b);
    interpolateLiveFrame(a, b, t, out);
  }

  /** Rebuild live geometry and return the next prop angle (for the visual prop). */
  refresh(): void {
    this.updateAeroGeometry();
  }

  /**
   * Put the propeller at a physical equilibrium for a scenario's airspeed and
   * power setting: governed rpm, blade pitch absorbing engine torque, static
   * thrust matching that equilibrium. Avoids artificial start transients.
   */
  primePropeller(va: number, throttle: number, rho: number, engineOn: boolean): void {
    const prop = this.prop;
    if (!engineOn || throttle < 0.15) {
      prop.beta75 = prop.pitchMin + (engineOn ? 0.02 : 0.05);
      prop.omega = engineOn ? 72 : 0;
      prop.angle = 0.6;
      const res = evaluatePropeller(prop, va, prop.omega, rho);
      prop.thrust = engineOn ? res.thrust : 0;
      prop.torqueProp = engineOn ? res.torque : 0;
      prop.torqueEngine = 0;
      prop.efficiency = 0;
      prop.rpm = (prop.omega * 60) / (2 * Math.PI);
      return;
    }
    const omega = prop.targetOmega;
    const qEng = Math.min(prop.maxTorque, (throttle * prop.maxPower) / omega);
    prop.beta75 = solvePropellerBeta(prop, va, omega, qEng, rho);
    prop.omega = omega;
    prop.angle = 0.6;
    prop.targetOmega = omega;
    const res = evaluatePropeller(prop, va, omega, rho, prop.beta75);
    prop.thrust = res.thrust;
    prop.torqueProp = res.torque;
    prop.torqueEngine = qEng;
    prop.efficiency = res.torque * omega > 1 ? (res.thrust * va) / (res.torque * omega) : 0;
    prop.rpm = (omega * 60) / (2 * Math.PI);
  }
}

export function createAircraft(): Aircraft {
  return new Aircraft();
}
