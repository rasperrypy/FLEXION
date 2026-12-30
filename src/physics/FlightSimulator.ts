import { Vector3 } from 'three';
import { createAircraft, AF01, type Aircraft } from './Aircraft';
import { Atmosphere, WEATHER_PRESETS, type WeatherParams } from './Atmosphere';
import { type GroundSample, sampleGround, terrainHeight } from './World';
import { SoftBody } from './SoftBody';

export const RIG_SITE = new Vector3(85, 0.995, -96);
export const FIXED_DT = 1 / 60;
export const SUBSTEPS = 24;
export const SOLVER_ITERATIONS = 8;
export const AERO_EVERY = 6;

export type ScenarioId = 'runway' | 'cruise' | 'stall' | 'crosswind' | 'rig' | 'crash';

export interface ScenarioDef {
  id: ScenarioId;
  label: string;
  short: string;
  kicker: string;
  title: string;
  description: string;
  preferredCamera: CameraMode;
}

export type CameraMode = 'cine' | 'chase' | 'orbit' | 'wing' | 'cockpit' | 'tower';

export const SCENARIOS: ScenarioDef[] = [
  {
    id: 'runway',
    label: 'Runway',
    short: 'Runway',
    kicker: '01 / TAKEOFF',
    title: 'Runway 09 · AF-01 Kestrel',
    description: 'Engine warm, brakes set. Release brakes, add power and rotate at 34 m/s.',
    preferredCamera: 'cine',
  },
  {
    id: 'cruise',
    label: 'Cruise',
    short: 'Cruise',
    kicker: '02 / FREE FLIGHT',
    title: 'Coastal cruise · 820 m',
    description: 'Trimmed level flight at 140 kt. Test the envelope, weather and airframe modes.',
    preferredCamera: 'chase',
  },
  {
    id: 'stall',
    label: 'Stall Recovery',
    short: 'Stall',
    kicker: '03 / RECOVERY',
    title: 'Departure stall · 900 m',
    description: 'Flaps half, idle-ish power, nose high. Unload the wing and recover before the ground arrives.',
    preferredCamera: 'chase',
  },
  {
    id: 'crosswind',
    label: 'Crosswind Landing',
    short: 'Crosswind',
    kicker: '04 / APPROACH',
    title: 'Short final · 9 m/s left crosswind',
    description: 'Wind 9 m/s from the left. Crab into the wind, flare gently and keep the upwind wing from dropping.',
    preferredCamera: 'chase',
  },
  {
    id: 'rig',
    label: 'Wing Load Rig',
    short: 'Load Rig',
    kicker: '05 / STATIC TEST',
    title: 'Wing load calibration rig',
    description: 'Pinned fuselage, distributed upward wing loads. Automatic ramp to 150% design limit load.',
    preferredCamera: 'orbit',
  },
  {
    id: 'crash',
    label: 'Crash Test',
    short: 'Crash Test',
    kicker: '06 / IMPACT',
    title: 'Impact test · 56 m/s steep descent',
    description: 'Watch beams yield, buckle, snap and separate in real time. No two impacts are identical.',
    preferredCamera: 'chase',
  },
];

export interface InputState {
  pitch: number; // -1..1, + = pull / nose up
  roll: number; // -1..1, + = roll right
  yaw: number; // -1..1, + = yaw right
  throttleAxis: number; // -1..1
}

export interface SimAlert {
  level: 'danger' | 'caution' | 'info' | 'success';
  title: string;
  detail: string;
}

export interface SimLogEntry {
  id: number;
  time: number;
  level: 'info' | 'success' | 'caution' | 'danger';
  text: string;
}

export interface FxEvent {
  type: 'break' | 'impact' | 'touchdown' | 'smoke';
  x: number;
  y: number;
  z: number;
  strength: number;
  isGear?: boolean;
}

export interface RigCheckpoint {
  pct: number;
  recorded: boolean;
  passed: boolean;
  tipDeflectionCm: number;
  maxStressPct: number;
  brokenWing: number;
  plasticWing: number;
}

export interface Telemetry {
  // Air data
  ias: number;
  tas: number;
  gs: number;
  mach: number;
  q: number;
  rho: number;
  altitude: number;
  agl: number;
  vs: number;
  aoaDeg: number;
  betaDeg: number;
  headingDeg: number;
  pitchDeg: number;
  bankDeg: number;
  // Loads & propulsion
  gLoad: number;
  gPeak: number;
  gMin: number;
  thrust: number;
  rpm: number;
  propEfficiency: number;
  powerKW: number;
  // Attitude rates (rad/s)
  rollRate: number;
  pitchRate: number;
  yawRateRight: number;
  // Structure
  integrity: number;
  fuselageIntegrity: number;
  wingLIntegrity: number;
  wingRIntegrity: number;
  tailIntegrity: number;
  gearIntegrity: number;
  brokenBeams: number;
  totalBeams: number;
  plasticBeams: number;
  fatigueBeams: number;
  maxStressRatio: number;
  maxWingStressRatio: number;
  maxFatigueDamage: number;
  maxPlasticStrain: number;
  wingTipDeflectionL: number;
  wingTipDeflectionR: number;
  wingTipFlexPct: number;
  // Status
  stall: boolean;
  stallSeverity: number;
  overspeed: boolean;
  crashed: boolean;
  gearOnGround: number;
  weightOnWheels: boolean;
  brake: number;
  flapsSetting: number;
  engineOn: boolean;
  assist: boolean;
  paused: boolean;
  // Forces
  wingLift: number;
  wingDrag: number;
  liftToDrag: number;
  // Time
  time: number;
  simSteps: number;
  physicsMs: number;
  aeroActiveStrips: number;
  aeroResidual: number;
  // Rig
  rigActive: boolean;
  rigAppliedPct: number;
  rigTargetPct: number;
  rigAutoRun: boolean;
  rigLimitPct: number;
  rigTipDeflectionCm: number;
  rigMaxWingStressPct: number;
  rigBrokenWing: number;
  rigPlasticWing: number;
  rigFailurePct: number | null;
  rigCheckpoints: RigCheckpoint[];
}

function moveToward(cur: number, target: number, maxDelta: number): number {
  if (cur < target) return Math.min(target, cur + maxDelta);
  if (cur > target) return Math.max(target, cur - maxDelta);
  return cur;
}

function clamp(v: number, a: number, b: number): number {
  return v < a ? a : v > b ? b : v;
}

function makeTelemetry(): Telemetry {
  return {
    ias: 0,
    tas: 0,
    gs: 0,
    mach: 0,
    q: 0,
    rho: 1.225,
    altitude: 0,
    agl: 0,
    vs: 0,
    aoaDeg: 0,
    betaDeg: 0,
    headingDeg: 90,
    pitchDeg: 0,
    bankDeg: 0,
    gLoad: 1,
    gPeak: 1,
    gMin: 1,
    thrust: 0,
    rpm: 0,
    propEfficiency: 0,
    powerKW: 0,
    rollRate: 0,
    pitchRate: 0,
    yawRateRight: 0,
    integrity: 1,
    fuselageIntegrity: 1,
    wingLIntegrity: 1,
    wingRIntegrity: 1,
    tailIntegrity: 1,
    gearIntegrity: 1,
    brokenBeams: 0,
    totalBeams: 0,
    plasticBeams: 0,
    fatigueBeams: 0,
    maxStressRatio: 0,
    maxWingStressRatio: 0,
    maxFatigueDamage: 0,
    maxPlasticStrain: 0,
    wingTipDeflectionL: 0,
    wingTipDeflectionR: 0,
    wingTipFlexPct: 0,
    stall: false,
    stallSeverity: 0,
    overspeed: false,
    crashed: false,
    gearOnGround: 0,
    weightOnWheels: false,
    brake: 0,
    flapsSetting: 0,
    engineOn: true,
    assist: true,
    paused: false,
    wingLift: 0,
    wingDrag: 0,
    liftToDrag: 0,
    time: 0,
    simSteps: 0,
    physicsMs: 0,
    aeroActiveStrips: 0,
    aeroResidual: 0,
    rigActive: false,
    rigAppliedPct: 0,
    rigTargetPct: 0,
    rigAutoRun: false,
    rigLimitPct: 150,
    rigTipDeflectionCm: 0,
    rigMaxWingStressPct: 0,
    rigBrokenWing: 0,
    rigPlasticWing: 0,
    rigFailurePct: null,
    rigCheckpoints: [],
  };
}

const RIG_PIN_RINGS = [2, 3, 4, 5, 8];
const RIG_CHECKPOINT_PCTS = [100, 120, 150, 175, 200];

/**
 * Real-time flight simulator built around the soft-body airframe.
 * Runs a 60 Hz frame loop with 24 XPBD substeps and an aero solve every
 * 6 substeps (144 Hz).
 */
export class FlightSimulator {
  aircraft: Aircraft = createAircraft();
  env = new Atmosphere(1337);
  scenarioId: ScenarioId = 'runway';
  scenario: ScenarioDef = SCENARIOS[0];
  paused = false;
  time = 0;
  simTime = 0;
  flightTime = 0;
  simSteps = 0;

  input: InputState = { pitch: 0, roll: 0, yaw: 0, throttleAxis: 0 };
  stickPitch = 0;
  stickRoll = 0;
  stickYaw = 0;

  throttleTarget = 0;
  engineSpool = 0.04;
  engineOn = true;
  parkingBrake = true;
  brakeHeld = false;
  brakeValue = 0;
  flapsSetting = 0;
  assistEnabled = true;
  trimElevator = 0;

  weatherPresetId: string | null = 'calm';
  telemetry: Telemetry = makeTelemetry();
  alerts: SimAlert[] = [];
  log: SimLogEntry[] = [];
  fxEvents: FxEvent[] = [];
  onAircraftReplaced: ((aircraft: Aircraft) => void) | null = null;

  // Rig state
  rigActive = false;
  rigPercentTarget = 0;
  rigPercentApplied = 0;
  rigAutoRun = false;
  rigLimitPct = 150;
  rigCheckpoints: RigCheckpoint[] = [];
  rigFailurePct: number | null = null;
  rigBaselineTipY = 0;
  rigAutoStopped = false;

  // Derived body frame (world)
  readonly cm = new Vector3();
  readonly vcm = new Vector3();
  readonly forwardAxis = new Vector3(1, 0, 0);
  readonly rightAxis = new Vector3(0, 0, 1);
  readonly upAxis = new Vector3(0, 1, 0);
  readonly omega = new Vector3();
  readonly vRel = new Vector3();
  /** Local wind at the centre of mass, including shear and gusts (world frame). */
  readonly windLocal = new Vector3();
  bankRad = 0;
  pitchRad = 0;
  headingRad = 0; // positive to the right of +X
  /** Current nose-wheel steering angle (rad, + = right). */
  noseSteerRad = 0;
  impactKick = 0;
  private rollIntegrator = 0;
  private pitchIntegrator = 0;
  private betaRad = 0;
  crashSpeed = 0;
  crashed = false;

  private prevVcm = new Vector3();
  private gSmooth = 1;
  private gPeak = 1;
  private gMin = 1;
  private baselineTipRawL = 0;
  private baselineTipRawR = 0;
  private logCounter = 0;
  private wasAirborne = false;
  private hadWheelContact = false;
  private crashLogged = false;
  private recentlyLogged = new Map<string, number>();
  private groundSample: GroundSample = {
    height: 0,
    nx: 0,
    ny: 1,
    nz: 0,
    runway: false,
    water: false,
  };
  private tmpVec = new Vector3();
  private tmpVec2 = new Vector3();
  private tmpCenter = new Vector3();

  constructor() {
    this.env = new Atmosphere(1337);
    // Let wind shear use height above the terrain rather than sea level.
    this.env.setTerrainProvider((x, z) => terrainHeight(x, z));
    this.loadScenario('runway');
  }

  // ------------------------------------------------------------------ public API

  setStickInputs(pitch: number, roll: number, yaw: number, throttleAxis?: number): void {
    this.input.pitch = clamp(pitch, -1, 1);
    this.input.roll = clamp(roll, -1, 1);
    this.input.yaw = clamp(yaw, -1, 1);
    if (throttleAxis !== undefined) this.input.throttleAxis = clamp(throttleAxis, -1, 1);
  }

  adjustThrottle(axis: number, dt: number): void {
    if (this.rigActive) return;
    this.throttleTarget = clamp(this.throttleTarget + axis * dt * 0.62, 0, 1);
  }

  setThrottleTarget(v: number): void {
    this.throttleTarget = clamp(v, 0, 1);
  }

  setBrake(held: boolean): void {
    this.brakeHeld = held;
  }

  toggleParkingBrake(): void {
    if (this.rigActive) return;
    this.parkingBrake = !this.parkingBrake;
    this.addLog('info', this.parkingBrake ? 'Parking brake SET' : 'Parking brake RELEASED');
  }

  quickTakeoff(): void {
    if (this.scenarioId !== 'runway') return;
    this.engineOn = true;
    this.parkingBrake = false;
    this.brakeHeld = false;
    this.throttleTarget = 0.88;
    this.addLog('info', 'Takeoff power set · brakes released');
  }

  toggleEngine(): void {
    if (this.rigActive) return;
    this.engineOn = !this.engineOn;
    this.addLog('info', this.engineOn ? 'Engine start · ignition' : 'Engine shut down');
  }

  cycleFlaps(): void {
    if (this.rigActive) return;
    const steps = [0, 0.5, 1];
    const idx = steps.findIndex((v) => Math.abs(v - this.flapsSetting) < 0.01);
    this.flapsSetting = steps[(idx + 1) % steps.length];
    this.addLog('info', `Flaps ${Math.round(this.flapsSetting * 100)}%`);
  }

  setFlapsSetting(v: number): void {
    this.flapsSetting = clamp(v, 0, 1);
  }

  toggleAssist(): void {
    this.assistEnabled = !this.assistEnabled;
    this.addLog('info', `Stability assist ${this.assistEnabled ? 'ON' : 'OFF'}`);
  }

  togglePause(): void {
    this.paused = !this.paused;
    this.telemetry.paused = this.paused;
  }

  setPaused(v: boolean): void {
    this.paused = v;
    this.telemetry.paused = v;
  }

  addTrim(delta: number): void {
    this.trimElevator = clamp(this.trimElevator + delta, -0.22, 0.22);
  }

  setWeatherPreset(id: string): void {
    const p = WEATHER_PRESETS.find((w) => w.id === id);
    if (!p) return;
    this.weatherPresetId = id;
    this.env.setParams(p.params);
    this.env.resetGusts(1337 + id.length);
    this.env.update(0, Math.max(0, this.cm.y), this.telemetry.tas);
    this.addLog('info', `Weather preset · ${p.label}`);
  }

  setWeatherParams(partial: Partial<WeatherParams>): void {
    this.weatherPresetId = null;
    this.env.setParams(partial);
    // Refresh mean wind / density now so telemetry and the next step agree.
    this.env.update(0, Math.max(0, this.cm.y), this.telemetry.tas);
  }

  setRigAutoRun(run: boolean, limitPct?: number): void {
    if (!this.rigActive) return;
    if (limitPct !== undefined) this.rigLimitPct = clamp(limitPct, 0, 200);
    if (run) {
      // Starting a new ramp from a high load restarts from zero only if the
      // structure is still intact; otherwise continue from current load.
      if (this.rigPercentApplied > this.rigLimitPct + 1) {
        this.rigPercentTarget = this.rigPercentApplied;
      }
      if (!this.rigAutoStopped || this.rigPercentApplied <= 0.1) {
        this.rigAutoStopped = false;
        this.rigAutoRun = true;
        this.addLog('info', `Load ramp started · limit ${this.rigLimitPct}% DLL`);
      }
    } else {
      this.rigAutoRun = false;
      this.rigPercentTarget = Math.min(this.rigPercentTarget, this.rigPercentApplied);
      this.addLog('info', `Load ramp paused at ${this.rigPercentApplied.toFixed(1)}% DLL`);
    }
  }

  setRigLoadTarget(pct: number): void {
    if (!this.rigActive) return;
    this.rigAutoRun = false;
    this.rigPercentTarget = clamp(pct, 0, 200);
  }

  loadScenario(id: ScenarioId): void {
    const def = SCENARIOS.find((s) => s.id === id) ?? SCENARIOS[0];
    this.scenarioId = def.id;
    this.scenario = def;
    const ac = createAircraft();
    this.aircraft = ac;
    const body = ac.body;

    this.time = 0;
    this.simTime = 0;
    this.flightTime = 0;
    this.simSteps = 0;
    this.paused = false;
    this.input = { pitch: 0, roll: 0, yaw: 0, throttleAxis: 0 };
    this.stickPitch = 0;
    this.stickRoll = 0;
    this.stickYaw = 0;
    this.brakeHeld = false;
    this.parkingBrake = false;
    this.brakeValue = 0;
    this.flapsSetting = 0;
    this.assistEnabled = true;
    this.trimElevator = 0;
    this.engineOn = true;
    this.engineSpool = 0.04;
    this.throttleTarget = 0;
    this.rigActive = false;
    this.rigPercentTarget = 0;
    this.rigPercentApplied = 0;
    this.rigAutoRun = false;
    this.rigLimitPct = 150;
    this.rigCheckpoints = RIG_CHECKPOINT_PCTS.map((pct) => ({
      pct,
      recorded: false,
      passed: true,
      tipDeflectionCm: 0,
      maxStressPct: 0,
      brokenWing: 0,
      plasticWing: 0,
    }));
    this.rigFailurePct = null;
    this.rigAutoStopped = false;
    this.crashed = false;
    this.crashLogged = false;
    this.crashSpeed = 0;
    this.impactKick = 0;
    this.log = [];
    this.alerts = [];
    this.fxEvents = [];
    this.recentlyLogged.clear();
    this.gSmooth = 1;
    this.gPeak = 1;
    this.gMin = 1;
    this.rollIntegrator = 0;
    this.pitchIntegrator = 0;
    this.omega.set(0, 0, 0);
    this.wasAirborne = false;
    this.hadWheelContact = false;
    this.weatherPresetId = null;
    this.env.resetGusts(4242);
    this.telemetry = makeTelemetry();
    this.telemetry.paused = false;

    const zero = new Vector3();
    switch (def.id) {
      case 'runway': {
        // Runway 09 threshold is at x=-260; start lined up with margin behind it.
        // Spawn at the natural three-point stance so all three wheels settle together.
        body.rotate(0, 0.0345, 0);
        body.translate(-140, 0.972, 0);
        this.env.setParams({ windSpeed: 2.4, windDirDeg: 178, turbulence: 0.035, temperatureOffsetC: 1 });
        this.weatherPresetId = null;
        this.engineOn = true;
        this.throttleTarget = 0;
        this.engineSpool = 0.04;
        this.parkingBrake = true;
        this.flapsSetting = 0;
        this.assistEnabled = true;
        this.trimElevator = 0.0;
        break;
      }
      case 'cruise': {
        const heading = 0;
        const pitch = 0.01;
        const bank = 0;
        body.rotate(-heading, pitch, bank);
        body.translate(40, 820, -35);
        ac.updateAeroGeometry();
        const speed = 68;
        // Level flight: velocity along the horizontal heading, body pitched up.
        body.setRigidVelocity(
          new Vector3(speed * Math.cos(heading), 0, -speed * Math.sin(heading)),
          zero,
          body.centerOfMass(),
        );
        this.env.setParams({ windSpeed: 3.5, windDirDeg: 130, turbulence: 0.12, temperatureOffsetC: 2 });
        this.weatherPresetId = null;
        this.throttleTarget = 0.49;
        this.engineSpool = 0.49;
        this.assistEnabled = true;
        this.trimElevator = 0.03;
        break;
      }
      case 'stall': {
        // Departure stall: the wing is already past its critical angle at
        // t = 0. Nose-up trim holds the high attitude briefly, then the wing
        // drops into separated flow and the nose falls. Recovery is manual:
        // assist is off, so the pilot must unload the wing and add power.
        const heading = 0;
        const pitch = 0.345;
        const bank = 0.03;
        body.rotate(-heading, pitch, bank);
        body.translate(140, 900, -30);
        ac.updateAeroGeometry();
        // Nearly level flight path at 30.5 m/s with the nose 20 deg high.
        body.setRigidVelocity(new Vector3(30.5, -0.5, 0), zero, body.centerOfMass());
        this.env.setParams({ windSpeed: 2, windDirDeg: 175, turbulence: 0.05, temperatureOffsetC: 0 });
        this.weatherPresetId = null;
        this.throttleTarget = 0.42;
        this.engineSpool = 0.42;
        this.flapsSetting = 0.5;
        this.assistEnabled = false;
        this.trimElevator = -0.09;
        break;
      }
      case 'crosswind': {
        // Short final for runway 09. The 9 m/s wind blows toward +Z (from the
        // left/north). Ground velocity tracks +X with a gentle sink and a
        // slight drift onto the centreline; the nose crabs left into wind so
        // the air-relative velocity is aligned with the fuselage at t = 0.
        const windSpeed = 9;
        const groundSpeed = 44;
        const sink = 2.4;
        const sideTrack = 0.25;
        const vAirX = groundSpeed;
        const vAirZ = sideTrack - windSpeed;
        const heading = Math.atan2(vAirZ, vAirX);
        const pitch = 0.04;
        const bank = 0.0;
        body.rotate(-heading, pitch, bank);
        body.translate(-760, 26, -3.0);
        ac.updateAeroGeometry();
        body.setRigidVelocity(new Vector3(groundSpeed, -sink, sideTrack), zero, body.centerOfMass());
        this.env.setParams({ windSpeed, windDirDeg: 90, turbulence: 0.32, temperatureOffsetC: 2 });
        this.weatherPresetId = null;
        this.throttleTarget = 0.24;
        this.engineSpool = 0.24;
        this.flapsSetting = 0.5;
        this.assistEnabled = true;
        this.trimElevator = 0.0;
        break;
      }
      case 'rig': {
        body.translate(RIG_SITE.x, RIG_SITE.y, RIG_SITE.z);
        for (const r of RIG_PIN_RINGS) {
          if (r < ac.fuselageRings.length) {
            for (const ni of ac.fuselageRings[r].nodes) body.setPinned(ni, true);
          }
        }
        this.env.setParams({ windSpeed: 0, windDirDeg: 180, turbulence: 0, temperatureOffsetC: 0 });
        this.weatherPresetId = 'calm';
        this.engineOn = false;
        this.throttleTarget = 0;
        this.engineSpool = 0;
        this.parkingBrake = true;
        this.rigActive = true;
        this.rigAutoRun = true;
        this.rigLimitPct = 150;
        this.rigPercentTarget = 0;
        this.rigPercentApplied = 0;
        break;
      }
      case 'crash': {
        // Steep, low-altitude impact run. The descent is deliberately steep so
        // the aircraft strikes the ground in under a second with the wing
        // generating little lift, independent of the trim/aero model.
        const heading = 0.02;
        const pitch = -0.5;
        const bank = 0.16;
        body.rotate(-heading, pitch, bank);
        body.translate(-30, 20, 0);
        ac.updateAeroGeometry();
        this.setVelocityAlongForward(body, ac, 56);
        this.env.setParams({ windSpeed: 1.5, windDirDeg: 150, turbulence: 0.04, temperatureOffsetC: 0 });
        this.weatherPresetId = 'calm';
        this.engineOn = false;
        this.throttleTarget = 0;
        this.engineSpool = 0;
        this.parkingBrake = false;
        this.flapsSetting = 0;
        this.assistEnabled = false;
        break;
      }
    }

    // Refresh the atmosphere from clean gusts at the scenario's spawn point
    // before priming the propeller and computing load-time telemetry. This
    // prevents weather state from leaking between scenarios and makes t = 0
    // air data agree with the first simulation step.
    {
      const cmInit = body.centerOfMass(this.tmpCenter);
      const vInit = body.averageVelocity(undefined, this.tmpVec);
      this.env.refresh(Math.max(0, cmInit.y), vInit.length());
      const windInit = this.env.windAt(cmInit.x, cmInit.y, cmInit.z, this.windLocal);
      const tasInit = vInit.copy(vInit).sub(windInit).length();
      ac.primePropeller(tasInit, this.engineOn ? Math.max(0.04, this.engineSpool) : 0, this.env.density, this.engineOn);
    }
    ac.controls.engineOn = this.engineOn;
    ac.controls.throttle = this.engineOn ? Math.max(0.035, this.engineSpool) : 0;
    this.snapActuators();
    ac.updateAeroGeometry();
    // Run one aerodynamic pass at scenario load so load-time telemetry (stall
    // flag/severity, lift, drag) describes the actual initial state rather
    // than zeros from before the first solver step. The first step recomputes
    // forces before integrating, so no stale load is carried forward.
    ac.aero.compute(body, this.env, ac.controls, 0, true);
    // Prime the previous velocity so the first g-load sample is not a spike.
    body.averageVelocity(undefined, this.vcm);
    this.prevVcm.copy(this.vcm);
    this.captureBaseline();
    this.updateBodyFrame();
    this.updateTelemetry(0);
    this.telemetry.time = 0;
    this.addLog('info', `${def.kicker} · ${def.title}`);
    if (def.id === 'rig') {
      this.addLog('info', 'Automatic load ramp armed · limit 150% DLL');
    }
    if (this.onAircraftReplaced) this.onAircraftReplaced(ac);
  }

  private setVelocityAlongForward(body: SoftBody, ac: Aircraft, speed: number): void {
    ac.updateAeroGeometry();
    const v0 = this.tmpVec.copy(ac.prop.axis).multiplyScalar(speed);
    body.setRigidVelocity(v0, new Vector3(), body.centerOfMass());
  }

  private captureBaseline(): void {
    const rawL = this.rawWingTipFlex(0);
    const rawR = this.rawWingTipFlex(1);
    this.baselineTipRawL = rawL;
    this.baselineTipRawR = rawR;
    this.rigBaselineTipY = rawL;
  }

  // ------------------------------------------------------------------ frame update

  /** Advance the simulation by dt seconds (call once per rendered frame). */
  step(dtRequest: number): void {
    if (this.paused) return;
    const dt = clamp(dtRequest, 1 / 240, 1 / 30);
    this.time += dt;
    this.simTime += dt;
    this.simSteps++;
    if (!this.rigActive) this.flightTime += dt;

    const ac = this.aircraft;
    const body = ac.body;

    // Air data reference before weather update. TAS from the primed telemetry
    // (local wind at the CG) scales turbulence; the CG altitude sets density.
    body.averageVelocity(undefined, this.vcm);
    body.centerOfMass(this.cm);
    this.env.update(dt, Math.max(0, this.cm.y), this.telemetry.tas);

    this.applyControls(dt);

    // Physics
    for (let i = 0; i < body.nodes.length; i++) body.nodes[i].force.set(0, 0, 0);
    this.updateRig(dt);

    body.step(dt, {
      substeps: SUBSTEPS,
      iterations: SOLVER_ITERATIONS,
      gravity: 9.81,
      ground: sampleGround,
      beforeSubstep: (subDt, subIdx) => {
        if (!this.rigActive && subIdx % AERO_EVERY === 0) {
          ac.updateAeroGeometry();
          this.steerNoseWheel();
          ac.aero.compute(body, this.env, ac.controls, subDt * AERO_EVERY, true);
        }
      },
    });

    ac.updateAeroGeometry();
    this.steerNoseWheel();
    this.drainBodyEvents(dt);
    this.updateBodyFrame();
    this.updateTelemetry(dt);
    this.updateAlerts();
    this.impactKick *= Math.exp(-dt * 5.5);
    this.telemetry.physicsMs = body.lastFrameMs;
  }

  private snapActuators(): void {
    const c = this.aircraft.controls;
    const maxFlap = 0.36;
    c.aileronL = 0;
    c.aileronR = 0;
    c.elevator = clamp(this.trimElevator, -0.34, 0.34);
    c.rudder = 0;
    c.flapL = this.flapsSetting * maxFlap;
    c.flapR = this.flapsSetting * maxFlap;
    c.throttle = this.engineOn ? Math.max(0.035, this.engineSpool) : 0;
    c.engineOn = this.engineOn;
  }

  private applyControls(dt: number): void {
    const ac = this.aircraft;
    const c = ac.controls;
    const input = this.input;

    // Stick shaping.
    const kStick = 1 - Math.exp(-dt / 0.055);
    this.stickPitch += (input.pitch - this.stickPitch) * kStick;
    this.stickRoll += (input.roll - this.stickRoll) * kStick;
    this.stickYaw += (input.yaw - this.stickYaw) * kStick;

    // Throttle axis.
    if (!this.rigActive) {
      this.throttleTarget = clamp(this.throttleTarget + input.throttleAxis * dt * 0.62, 0, 1);
    }
    if (this.parkingBrake && this.throttleTarget > 0.16 && this.scenarioId !== 'rig') {
      this.parkingBrake = false;
    }
    if (!this.rigActive) {
      const spoolTau = this.engineOn ? 0.34 : 0.6;
      const targetSpool = this.engineOn ? this.throttleTarget : 0;
      this.engineSpool += (targetSpool - this.engineSpool) * (1 - Math.exp(-dt / spoolTau));
    }
    // Assist auto-brake: when landing configuration is set, the aircraft is on
    // the wheels and the throttle is near idle, apply wheel brakes for rollout.
    // Raising power or pulling the stick releases the brake for a go-around.
    const autoBrake =
      this.assistEnabled &&
      this.flapsSetting > 0.25 &&
      this.telemetry.gearOnGround > 0 &&
      this.throttleTarget < 0.45 &&
      Math.abs(this.input.pitch) < 0.08;
    const brakeTarget = this.brakeHeld || this.parkingBrake ? 1 : autoBrake ? 0.6 : 0;
    this.brakeValue = moveToward(this.brakeValue, brakeTarget, dt * 5.5);
    // Wheel brakes act on the main gear only; the nose wheel steers and rolls free.
    // With assist on and the wheels on the ground, a small left/right brake
    // bias adds yaw authority to hold the runway axis in a crosswind (fades
    // out when the pilot commands yaw with the stick).
    let groundYawDemand = 0;
    if (this.assistEnabled && !this.rigActive && this.telemetry.gearOnGround > 0) {
      const hold = Math.max(0, 1 - Math.abs(this.input.yaw) / 0.1);
      if (hold > 0) {
        const centreline = clamp(-this.cm.z * 0.025, -0.14, 0.14);
        const yawRateRight = -this.omega.dot(this.upAxis);
        groundYawDemand = hold * clamp((centreline - this.headingRad) * 2.2 - yawRateRight * 0.8, -1, 1);
      }
    }
    for (const g of ac.gearUnits) {
      let b = g.side === 0 ? 0 : this.brakeValue;
      if (g.side !== 0 && groundYawDemand !== 0) {
        const bias = 0.24 * groundYawDemand;
        b = clamp(b + (g.side > 0 ? bias : -bias), 0, 1);
      }
      ac.body.nodes[g.hub].brake = b;
    }

    // Control surface deflection limits. These are sized for the corrected
    // lifting-line effectiveness so full stick gives crisp but controllable
    // response instead of over-rotating the aircraft.
    const maxAil = 0.2;
    const maxElev = 0.22;
    const maxRud = 0.24;
    const maxFlap = 0.36;

    if (this.rigActive) {
      c.aileronL = moveToward(c.aileronL, 0, 2 * dt);
      c.aileronR = moveToward(c.aileronR, 0, 2 * dt);
      c.elevator = moveToward(c.elevator, 0, 1.8 * dt);
      c.rudder = moveToward(c.rudder, 0, 1.7 * dt);
      c.flapL = moveToward(c.flapL, 0, 0.4 * dt);
      c.flapR = moveToward(c.flapR, 0, 0.4 * dt);
      c.throttle = 0;
      c.engineOn = false;
      return;
    }

    let ail = maxAil * this.stickRoll; // + = roll right (left aileron down, right up)
    let elev = -maxElev * this.stickPitch + this.trimElevator;
    let rud = maxRud * this.stickYaw;

    if (this.assistEnabled) {
      // Stability augmentation through the physical control surfaces:
      // rate damping plus slow trims for bank, vertical speed and yaw.
      const rollRate = this.omega.dot(this.forwardAxis);
      const pitchRate = this.omega.dot(this.rightAxis);
      const yawLeftRate = this.omega.dot(this.upAxis);
      const stickRoll = Math.abs(this.input.roll);
      const stickPitch = Math.abs(this.input.pitch);

      // Roll: integral trim cancels engine torque and holds bank near level;
      // it unwinds while the pilot commands a roll.
      if (stickRoll > 0.08) {
        this.rollIntegrator *= Math.exp(-dt * 1.8);
      } else {
        this.rollIntegrator += (-this.bankRad * 0.14 - rollRate * 0.035) * dt;
        this.rollIntegrator = clamp(this.rollIntegrator, -0.06, 0.06);
      }
      const bankHold = Math.max(0, 1 - stickRoll / 0.08);
      ail += -0.14 * rollRate - 0.34 * bankHold * this.bankRad + this.rollIntegrator;

      // Pitch: damp pitch rate and hold vertical speed when the stick is
      // released. In landing configuration (flaps out) the hold tracks a
      // gentle approach sink, eases it near the ground and trims approach
      // speed with throttle, so the aircraft descends instead of levelling off.
      // Pilot pitch/throttle input and high power (go-around) release it.
      const aglNow = this.telemetry.agl;
      const landingConfig = this.flapsSetting > 0.25 && (this.telemetry.tas < 58 || this.scenarioId === 'crosswind');
      const approachHold = landingConfig && this.throttleTarget < 0.55;
      if (approachHold && this.telemetry.gearOnGround === 0 && Math.abs(this.input.throttleAxis) < 0.05) {
        if (aglNow < 4) {
          // Flare: bring the power back toward flight idle so the aircraft
          // settles without the propeller producing large windmilling drag.
          this.throttleTarget = moveToward(this.throttleTarget, 0.12, dt * 0.35);
        } else {
          // Simple approach-speed hold (assist only, pilot throttle overrides).
          // Keep a positive flight-idle floor so the engine never commands less
          // than idle power during the approach.
          const speedErr = clamp(this.telemetry.tas - 44, -15, 15);
          this.throttleTarget = clamp(this.throttleTarget - speedErr * 0.025 * dt, 0.16, 1);
        }
      }
      // Landing configuration stays in descent mode on touchdown too, so the
      // hold does not pull the nose up and bounce the aircraft back into the air.
      const vsTarget = approachHold ? -Math.min(2.6, Math.max(1.0, 0.6 * aglNow)) : 0;
      const vsGain = approachHold ? 0.024 : 0.011;
      const vsIntGain = approachHold ? 0.008 : 0.005;
      const vsIntLimit = approachHold ? 0.09 : 0.055;
      if (stickPitch > 0.08) {
        this.pitchIntegrator *= Math.exp(-dt * 1.5);
      } else {
        // Positive elevator pitches the nose down, so vertical speed above
        // the target must add positive elevator.
        const vsErr = clamp(this.vcm.y - vsTarget, -18, 18);
        this.pitchIntegrator += vsErr * vsIntGain * dt;
        this.pitchIntegrator = clamp(this.pitchIntegrator, -vsIntLimit, vsIntLimit);
      }
      const vsErrNow = clamp(this.vcm.y - vsTarget, -18, 18);
      const pitchHold = Math.max(0, 1 - stickPitch / 0.08);
      // Keep the nose wheel loaded during the ground roll so its steering
      // stays effective; pilot pitch input fades this bias out for rotation.
      const rollingOnGround = this.telemetry.gearOnGround > 0 || this.telemetry.agl < 2.5;
      const plantBias =
        !approachHold && rollingOnGround && this.telemetry.tas > 12 && this.telemetry.tas < 45 ? 0.03 : 0;
      elev += 0.105 * pitchRate + vsGain * pitchHold * vsErrNow + this.pitchIntegrator + plantBias * pitchHold;

      // Yaw damper plus sideslip stiffness. Sideslip and yaw-rate feedback are
      // weakened on the ground and at low speed so the damper does not fight
      // the tyres or swing the rudder while taxiing.
      const grounded = this.telemetry.gearOnGround > 0 || this.telemetry.tas < 18;
      const yawBlend = grounded ? 0.35 : 1;
      const betaClamped = clamp(this.betaRad, -0.45, 0.45);
      rud += (0.2 * yawLeftRate + 0.08 * betaClamped) * yawBlend;
      if (grounded) {
        // Ground heading hold through the rudder: keep the nose on the runway
        // axis and resist weathercocking while taxiing, taking off or rolling
        // out. It fades out when the pilot commands yaw with the stick.
        const stickYaw = Math.abs(this.input.yaw);
        const hold = Math.max(0, 1 - stickYaw / 0.1);
        const centreline = clamp(-this.cm.z * 0.025, -0.14, 0.14);
        const headingErr = centreline - this.headingRad;
        const yawRateRight = -yawLeftRate;
        rud += hold * clamp(headingErr * 2.2 - yawRateRight * 0.8, -0.34, 0.34);
      } else if (this.flapsSetting < 0.25 && this.telemetry.tas > 22) {
        // Clean-configuration flight heading hold. Keeps cruise and the
        // initial crosswind climb on the runway axis without opposing the
        // crabbed approach in landing configuration. Pilot yaw input fades it.
        const stickYaw = Math.abs(this.input.yaw);
        const hold = Math.max(0, 1 - stickYaw / 0.1);
        const yawRateRight = -yawLeftRate;
        rud += hold * clamp(-this.headingRad * 0.9 - yawRateRight * 0.7, -0.22, 0.22);
      }
    }

    ail = clamp(ail, -maxAil, maxAil);
    elev = clamp(elev, -maxElev, maxElev);
    rud = clamp(rud, -maxRud, maxRud);

    c.aileronL = moveToward(c.aileronL, ail, 3.4 * dt);
    c.aileronR = moveToward(c.aileronR, -ail, 3.4 * dt);
    c.elevator = moveToward(c.elevator, elev, 2.4 * dt);
    c.rudder = moveToward(c.rudder, rud, 2.8 * dt);
    const flapTarget = maxFlap * this.flapsSetting;
    c.flapL = moveToward(c.flapL, flapTarget, 0.42 * dt);
    c.flapR = moveToward(c.flapR, flapTarget, 0.42 * dt);
    c.throttle = this.engineOn ? Math.max(0.035, this.engineSpool) : 0;
    c.engineOn = this.engineOn;
  }

  /**
   * Point the nose wheel along the aircraft heading plus steering angle.
   * Pilot yaw input steers directly; with assist on and the wheels on the
   * ground, a mild heading/centreline hold keeps the aircraft straight during
   * crosswind takeoff and landing rollout. Main wheels stay parallel to the
   * fuselage. Called after each aero geometry refresh, which resets the wheels.
   */
  private steerNoseWheel(): void {
    const ac = this.aircraft;
    let nose: (typeof ac.gearUnits)[number] | null = null;
    for (const g of ac.gearUnits) {
      if (g.side === 0) {
        nose = g;
        break;
      }
    }
    if (!nose) return;
    let steer = clamp(this.input.yaw, -1, 1) * 0.6;
    if (this.rigActive) {
      steer = 0;
    } else {
      const onGround = ac.body.nodes[nose.hub].grounded || this.telemetry.gearOnGround > 0;
      if (this.assistEnabled && onGround) {
        const yawRateRight = -this.omega.dot(this.upAxis);
        // Hold runway heading (headingRad 0 = +X) and ease back to the
        // centreline when close to it. Works for both takeoff and rollout.
        const centreline = clamp(-this.cm.z * 0.025, -0.14, 0.14);
        steer += clamp((centreline - this.headingRad) * 1.6 - yawRateRight * 0.5, -0.58, 0.58);
      }
    }
    this.noseSteerRad = clamp(steer, -0.6, 0.6);
    const h = this.headingRad + this.noseSteerRad;
    ac.body.nodes[nose.hub].wheelForward.set(Math.cos(h), 0, Math.sin(h));
  }

  // ------------------------------------------------------------------ load rig

  private updateRig(dt: number): void {
    if (!this.rigActive) return;
    const ac = this.aircraft;
    const body = ac.body;

    const wingBroken = this.countWingBroken();
    if (this.rigAutoRun && !this.rigAutoStopped) {
      this.rigPercentTarget = Math.min(this.rigLimitPct, this.rigPercentTarget + 6.5 * dt);
      if (wingBroken > 0) {
        // Major wing failure: stop the ramp but hold the current load so the
        // structure keeps collapsing under displacement control.
        this.rigAutoRun = false;
        this.rigAutoStopped = true;
        this.rigPercentTarget = this.rigPercentApplied;
        this.addLog('danger', `WING STRUCTURE FAILED AT ${this.rigPercentApplied.toFixed(1)}% DLL`);
      } else if (
        this.rigPercentTarget >= this.rigLimitPct - 1e-4 &&
        this.rigPercentApplied >= this.rigLimitPct - 1e-3
      ) {
        this.rigAutoRun = false;
        this.rigAutoStopped = true;
        if (this.rigFailurePct === null) {
          this.addLog('success', `LOAD TEST PASSED · ${this.rigLimitPct}% DLL sustained with no wing failure`);
        }
      }
    }
    this.rigPercentApplied = moveToward(this.rigPercentApplied, this.rigPercentTarget, 7.5 * dt);

    // Record checkpoints as the applied load crosses them.
    const wingStats = this.getWingStats();
    const tipCm = this.rigCurrentTipCm();
    for (const cp of this.rigCheckpoints) {
      if (!cp.recorded && this.rigPercentApplied >= cp.pct - 1e-3) {
        cp.recorded = true;
        cp.passed = wingStats.broken === 0;
        cp.tipDeflectionCm = tipCm;
        cp.maxStressPct = wingStats.maxStress * 100;
        cp.brokenWing = wingStats.broken;
        cp.plasticWing = wingStats.plastic;
        if (cp.passed) {
          this.addLog(
            'success',
            `${cp.pct}% DLL held · tip deflection ${(tipCm / 100).toFixed(2)} m · peak stress ${cp.maxStressPct.toFixed(0)}%`,
          );
        } else {
          this.addLog('danger', `${cp.pct}% DLL · wing structure failed (${wingStats.broken} members broken)`);
        }
      }
    }

    // Apply distributed upward loads equivalent to n x weight.
    if (this.rigPercentApplied > 0.001) {
      const loadFactor = (this.rigPercentApplied / 100) * AF01.designLimitG;
      const totalLoad = loadFactor * body.totalMass() * body.gravity;
      this.applyWingLoads(totalLoad);
      void wingStats;
    }
  }

  private applyWingLoads(totalUpward: number): void {
    const ac = this.aircraft;
    const body = ac.body;
    // Distribute half the load to each wing in proportion to bay area.
    for (let si = 0; si < 2; si++) {
      const stations = ac.wingStations[si];
      const nBays = stations.length - 1;
      const areas: number[] = [];
      let areaSum = 0;
      for (let b = 0; b < nBays; b++) {
        const a = stations[b].chordDesign;
        const c = stations[b + 1].chordDesign;
        const width = Math.abs(
          body.nodes[stations[b + 1].ftop].originalPos.z - body.nodes[stations[b].ftop].originalPos.z,
        );
        const area = 0.5 * (a + c) * width;
        areas.push(area);
        areaSum += area;
      }
      if (areaSum <= 0) continue;
      for (let b = 0; b < nBays; b++) {
        const bayLoad = (totalUpward * 0.5 * areas[b]) / areaSum;
        const lo = stations[b];
        const hi = stations[b + 1];
        const half = bayLoad * 0.5;
        const up = (nodeIdx: number, f: number) => {
          body.nodes[nodeIdx].force.y += half * f;
        };
        up(lo.ftop, 0.4);
        up(lo.fbot, 0.4);
        up(lo.rtop, 0.1);
        up(lo.rbot, 0.1);
        up(hi.ftop, 0.4);
        up(hi.fbot, 0.4);
        up(hi.rtop, 0.1);
        up(hi.rbot, 0.1);
      }
    }
  }

  private rigCurrentTipCm(): number {
    const rawL = this.rawWingTipFlex(0);
    const rawR = this.rawWingTipFlex(1);
    // rigBaselineTipY holds the left raw baseline; compute both baselines in a
    // side-agnostic way from the initial raw values captured at load.
    return (rawL - this.baselineTipRawL + rawR - this.baselineTipRawR) * 0.5 * 100;
  }

  private countWingBroken(): number {
    const body = this.aircraft.body;
    let n = 0;
    for (const b of body.beams) {
      if (b.broken && (b.component === 'wingL' || b.component === 'wingR')) n++;
    }
    return n;
  }

  private getWingStats(): { broken: number; plastic: number; maxStress: number } {
    const body = this.aircraft.body;
    let broken = 0;
    let plastic = 0;
    let maxStress = 0;
    for (const b of body.beams) {
      if (b.component !== 'wingL' && b.component !== 'wingR') continue;
      if (b.broken) broken++;
      else {
        if (b.plasticStrain > 1e-6) plastic++;
        const r = Math.abs(b.stressRatio);
        if (r > maxStress) maxStress = r;
      }
    }
    return { broken, plastic, maxStress };
  }

  // ------------------------------------------------------------------ events & alerts

  private addLog(level: SimLogEntry['level'], text: string): void {
    this.log.unshift({ id: ++this.logCounter, time: this.simTime, level, text });
    if (this.log.length > 48) this.log.length = 48;
  }

  private logOnce(key: string, level: SimLogEntry['level'], text: string, cooldown = 1.5): void {
    const last = this.recentlyLogged.get(key);
    if (last !== undefined && this.simTime - last < cooldown) return;
    this.recentlyLogged.set(key, this.simTime);
    this.addLog(level, text);
  }

  private drainBodyEvents(dt: number): void {
    const ac = this.aircraft;
    const body = ac.body;
    const nodes = body.nodes;

    let breakCount = 0;
    let breakSparCount = 0;
    let breakGearCount = 0;
    const criticalLabels: string[] = [];
    for (const ev of body.events) {
      breakCount++;
      const beam = body.beams[ev.beam];
      if (beam) {
        const isCritical =
          beam.materialName === 'carbonSpar' ||
          beam.materialName === 'joint' ||
          beam.kind === 'carry' ||
          beam.kind === 'spar';
        if (isCritical && ev.component !== 'gearL' && ev.component !== 'gearR' && ev.component !== 'gearNose') {
          breakSparCount++;
          if (criticalLabels.length < 3) criticalLabels.push(beam.label);
        }
        if (beam.materialName === 'gear') breakGearCount++;
      }
      const strength = Math.min(1.5, 0.35 + Math.abs(ev.stress) / 1.2e9);
      this.fxEvents.push({
        type: 'break',
        x: ev.position.x,
        y: ev.position.y,
        z: ev.position.z,
        strength,
        isGear: ev.wasGear,
      });
      this.impactKick = Math.max(this.impactKick, strength * 0.35);
    }
    body.events.length = 0;

    if (breakCount > 0 && !this.rigActive) {
      if (breakCount >= 6 && criticalLabels.length === 0) {
        this.logOnce('multi-break', 'caution', `${breakCount} skin / rib members failed under load`, 0.7);
      } else if (criticalLabels.length > 0) {
        const more =
          breakSparCount > criticalLabels.length
            ? ` (+${breakSparCount - criticalLabels.length} more primary members)`
            : '';
        this.logOnce('spar-break', 'danger', `PRIMARY STRUCTURE FAILED · ${criticalLabels.join(' · ')}${more}`, 0.8);
      } else {
        this.logOnce('skin-break', 'caution', `${breakCount} secondary members failed`, 0.9);
      }
    } else if (breakCount > 0) {
      this.logOnce('rig-break', 'caution', `${breakCount} structural member${breakCount === 1 ? '' : 's'} failed`, 0.8);
    }

    // Node ground impacts (aggregate per frame).
    let bestNonWheel = 0;
    let bestNonWheelPos: Vector3 | null = null;
    let bestWheel = 0;
    let bestWheelPos: Vector3 | null = null;
    let groundHitCount = 0;
    let groundWaterHit = false;
    for (let i = 0; i < nodes.length; i++) {
      const n = nodes[i];
      if (n.impactSpeed > 0.001) {
        if (n.grounded || n.impactSpeed > 0.6) {
          if (n.isWheel) {
            if (n.impactSpeed > bestWheel) {
              bestWheel = n.impactSpeed;
              bestWheelPos = n.pos;
            }
          } else if (n.impactSpeed > 2.2) {
            groundHitCount++;
            if (n.impactSpeed > bestNonWheel) {
              bestNonWheel = n.impactSpeed;
              bestNonWheelPos = n.pos;
            }
          }
          if (n.groundWater) groundWaterHit = true;
        }
        n.impactSpeed = 0;
      }
    }

    if (bestWheel > 0.6 && bestWheelPos) {
      if (bestWheel > 1.1) {
        this.fxEvents.push({
          type: 'touchdown',
          x: bestWheelPos.x,
          y: bestWheelPos.y,
          z: bestWheelPos.z,
          strength: Math.min(1, bestWheel / 6),
          isGear: true,
        });
        this.impactKick = Math.max(this.impactKick, Math.min(0.6, bestWheel * 0.06));
      }
      if (!this.rigActive) {
        if (bestWheel > 4.4) {
          this.logOnce('hard-landing', 'danger', `HARD LANDING · ${bestWheel.toFixed(1)} m/s vertical contact`, 2);
        } else if (bestWheel > 2.4) {
          this.logOnce('firm-landing', 'caution', `Firm touchdown · ${bestWheel.toFixed(1)} m/s`, 2);
        } else if (this.wasAirborne) {
          this.logOnce('touchdown', 'success', 'Touchdown · weight on wheels', 3);
        }
      }
      this.hadWheelContact = true;
    }

    if (bestNonWheel > 0 && bestNonWheelPos) {
      this.fxEvents.push({
        type: 'impact',
        x: bestNonWheelPos.x,
        y: bestNonWheelPos.y,
        z: bestNonWheelPos.z,
        strength: Math.min(1.5, bestNonWheel / 14),
      });
      this.impactKick = Math.max(this.impactKick, Math.min(1.4, bestNonWheel / 16));
      if (!this.rigActive) {
        const label = groundWaterHit ? 'WATER IMPACT' : 'GROUND STRIKE';
        if (bestNonWheel >= 8.5 || groundHitCount >= 3) {
          if (!this.crashed) {
            this.crashed = true;
            this.crashSpeed = Math.max(this.crashSpeed, bestNonWheel);
          }
          if (!this.crashLogged) {
            this.crashLogged = true;
            this.addLog('danger', `AIRFRAME IMPACT · ${bestNonWheel.toFixed(1)} m/s · ${label}`);
          }
        } else if (bestNonWheel > 3.5) {
          this.logOnce('ground-strike', 'caution', `${label} · ${bestNonWheel.toFixed(1)} m/s`, 1.2);
        }
      }
    }

    // Gear collapse detection.
    if (!this.rigActive && breakGearCount > 0) {
      const gearInt = this.gearIntegrity();
      if (gearInt < 0.7) {
        this.logOnce('gear-fail', 'danger', 'LANDING GEAR COLLAPSED · strut failure', 2);
      } else {
        this.logOnce('gear-dmg', 'caution', 'Landing gear strut yielded / failed', 1.5);
      }
    }

    // Airborne / liftoff state.
    const wheelContact = ac.gearUnits.some((g) => nodes[g.hub].grounded);
    const airborneNow = !wheelContact && this.telemetry.agl > 1.5;
    if (airborneNow && !this.wasAirborne && this.hadWheelContact && !this.rigActive) {
      this.addLog('success', 'AIRBORNE · positive rate, gear clear');
    }
    if (!this.rigActive) this.wasAirborne = airborneNow;

    void dt;
  }

  private gearIntegrity(): number {
    const body = this.aircraft.body;
    let alive = 0;
    let total = 0;
    for (const comp of ['gearL', 'gearR', 'gearNose']) {
      const s = body.getComponentStats(comp);
      alive += s.alive;
      total += s.total;
    }
    return total > 0 ? alive / total : 1;
  }

  private updateAlerts(): void {
    const t = this.telemetry;
    const alerts: SimAlert[] = [];
    if (this.rigActive) {
      this.alerts = alerts;
      return;
    }

    if (this.crashed) {
      alerts.push({
        level: 'danger',
        title: 'AIRFRAME IMPACT',
        detail: `Ground contact at ${Math.max(this.crashSpeed, 8).toFixed(0)} m/s. Inspect the debris or reset.`,
      });
    }
    if (t.stall) {
      alerts.push({
        level: t.stallSeverity > 0.16 ? 'danger' : 'caution',
        title: t.stallSeverity > 0.16 ? 'STALL' : 'STALL MARGIN LOW',
        detail: 'Unload the wing: ease the stick forward and add power.',
      });
    }
    if (t.gLoad > AF01.designLimitG * 1.02) {
      alerts.push({
        level: t.gLoad > 6.1 ? 'danger' : 'caution',
        title: t.gLoad > 6.1 ? 'ULTIMATE LOAD EXCEEDED' : 'LIMIT LOAD EXCEEDED',
        detail: `${t.gLoad.toFixed(1)} g · design limit ${AF01.designLimitG.toFixed(1)} g`,
      });
    }
    if (t.integrity < 0.94 && !this.crashed) {
      const danger = t.integrity < 0.7;
      alerts.push({
        level: danger ? 'danger' : 'caution',
        title: danger ? 'CRITICAL STRUCTURAL DAMAGE' : 'STRUCTURAL DAMAGE',
        detail: `${t.brokenBeams} members broken · airframe integrity ${(t.integrity * 100).toFixed(0)}%`,
      });
    }
    if (t.overspeed) {
      alerts.push({
        level: 'caution',
        title: 'OVERSPEED',
        detail: `${t.tas.toFixed(0)} m/s exceeds the ${118} m/s test limit. Ease off.`,
      });
    }
    if (t.gearIntegrity < 0.7 && !this.crashed) {
      alerts.push({
        level: 'caution',
        title: 'LANDING GEAR FAILURE',
        detail: 'Strut load path is broken. Belly landing will damage the fuselage.',
      });
    }
    if (t.agl < 18 && t.vs < -9 && !this.crashed && !t.stall) {
      alerts.push({ level: 'danger', title: 'TERRAIN · PULL UP', detail: `${t.agl.toFixed(0)} m AGL and descending` });
    }
    if (!this.engineOn && t.agl > 20) {
      alerts.push({ level: 'info', title: 'ENGINE OFF', detail: 'Throttle is idle. Press E to restart.' });
    }
    this.alerts = alerts;
  }

  // ------------------------------------------------------------------ derived state

  private rawWingTipFlex(sideIdx: number): number {
    const ac = this.aircraft;
    const body = ac.body;
    const stations = sideIdx === 0 ? ac.wingStations[0] : ac.wingStations[1];
    const tip = stations[stations.length - 1];
    const root = stations[0];
    const tipY =
      (body.nodes[tip.ftop].pos.y +
        body.nodes[tip.fbot].pos.y +
        body.nodes[tip.rtop].pos.y +
        body.nodes[tip.rbot].pos.y) *
      0.25;
    const rootY =
      (body.nodes[root.ftop].pos.y +
        body.nodes[root.fbot].pos.y +
        body.nodes[root.rtop].pos.y +
        body.nodes[root.rbot].pos.y) *
      0.25;
    return tipY - rootY;
  }

  private updateBodyFrame(): void {
    const ac = this.aircraft;
    const body = ac.body;
    const nodes = body.nodes;
    body.centerOfMass(this.cm);
    body.averageVelocity(undefined, this.vcm);

    // Forward axis comes from the live nose propeller frame.
    this.forwardAxis.copy(ac.prop.axis);
    if (this.forwardAxis.lengthSq() < 0.25) this.forwardAxis.set(1, 0, 0);
    this.forwardAxis.normalize();

    // Right axis from wingtip centres (left -> right).
    const lTip = ac.wingStations[0][ac.wingStations[0].length - 1];
    const rTip = ac.wingStations[1][ac.wingStations[1].length - 1];
    this.tmpVec.set(0, 0, 0);
    this.tmpVec2.set(0, 0, 0);
    for (const idx of [lTip.ftop, lTip.fbot, lTip.rtop, lTip.rbot]) this.tmpVec.add(nodes[idx].pos);
    for (const idx of [rTip.ftop, rTip.fbot, rTip.rtop, rTip.rbot]) this.tmpVec2.add(nodes[idx].pos);
    this.tmpVec.multiplyScalar(0.25);
    this.tmpVec2.multiplyScalar(0.25);
    this.rightAxis.copy(this.tmpVec2).sub(this.tmpVec);
    if (this.rightAxis.lengthSq() < 0.05) {
      this.rightAxis.set(0, 0, 1).cross(this.forwardAxis);
    }
    this.rightAxis.normalize();
    this.upAxis.crossVectors(this.rightAxis, this.forwardAxis);
    if (this.upAxis.lengthSq() < 0.05) this.upAxis.set(0, 1, 0);
    this.upAxis.normalize();
    // Re-orthogonalize right = forward x up (keeps right-handed frame).
    this.rightAxis.crossVectors(this.forwardAxis, this.upAxis).normalize();
    if (this.rightAxis.lengthSq() < 0.1) this.rightAxis.set(0, 0, 1);

    this.pitchRad = Math.asin(clamp(this.forwardAxis.y, -1, 1));
    this.bankRad = Math.atan2(-this.rightAxis.y, Math.hypot(this.rightAxis.x, this.rightAxis.z));
    this.headingRad = Math.atan2(this.forwardAxis.z, this.forwardAxis.x);

    this.computeOmega();
  }

  /** Best-fit rigid-body angular velocity about the mass centre from node motion. */
  private computeOmega(): void {
    const body = this.aircraft.body;
    const nodes = body.nodes;
    if (this.rigActive) {
      this.omega.set(0, 0, 0);
      return;
    }
    let ixx = 0;
    let iyy = 0;
    let izz = 0;
    let ixy = 0;
    let ixz = 0;
    let iyz = 0;
    let lx = 0;
    let ly = 0;
    let lz = 0;
    const cm = this.cm;
    const vcm = this.vcm;
    let totalM = 0;
    for (let i = 0; i < nodes.length; i++) {
      const n = nodes[i];
      if (n.pinned) continue;
      const rx = n.pos.x - cm.x;
      const ry = n.pos.y - cm.y;
      const rz = n.pos.z - cm.z;
      const ux = n.vel.x - vcm.x;
      const uy = n.vel.y - vcm.y;
      const uz = n.vel.z - vcm.z;
      const m = n.mass;
      totalM += m;
      ixx += m * (ry * ry + rz * rz);
      iyy += m * (rx * rx + rz * rz);
      izz += m * (rx * rx + ry * ry);
      ixy -= m * rx * ry;
      ixz -= m * rx * rz;
      iyz -= m * ry * rz;
      lx += m * (ry * uz - rz * uy);
      ly += m * (rz * ux - rx * uz);
      lz += m * (rx * uy - ry * ux);
    }
    if (totalM <= 0) {
      this.omega.set(0, 0, 0);
      return;
    }
    // Slight regularization avoids a singular solve for a fully torn body.
    ixx += 1e-3;
    iyy += 1e-3;
    izz += 1e-3;
    const c00 = iyy * izz - iyz * iyz;
    const c01 = ixz * iyz - ixy * izz;
    const c02 = ixy * iyz - ixz * iyy;
    const c11 = ixx * izz - ixz * ixz;
    const c12 = ixy * ixz - ixx * iyz;
    const c22 = ixx * iyy - ixy * ixy;
    const det = ixx * c00 + ixy * c01 + ixz * c02;
    if (Math.abs(det) < 1e-9) {
      this.omega.set(0, 0, 0);
      return;
    }
    const invDet = 1 / det;
    const wx = (c00 * lx + c01 * ly + c02 * lz) * invDet;
    const wy = (c01 * lx + c11 * ly + c12 * lz) * invDet;
    const wz = (c02 * lx + c12 * ly + c22 * lz) * invDet;
    if (Number.isFinite(wx) && Number.isFinite(wy) && Number.isFinite(wz)) {
      this.omega.set(wx, wy, wz);
    } else {
      this.omega.set(0, 0, 0);
    }
  }

  private updateTelemetry(dt: number): void {
    const ac = this.aircraft;
    const body = ac.body;
    const t = this.telemetry;

    body.centerOfMass(this.cm);
    body.averageVelocity(undefined, this.vcm);
    this.updateBodyFrame();

    // Air data. Use the local wind at the centre of mass (same shear and gust
    // model as the aerodynamic solver) so TAS/beta/AoA agree with the forces.
    sampleGround(this.cm.x, this.cm.z, this.groundSample);
    t.altitude = this.cm.y;
    t.agl = Math.max(0, this.cm.y - groundBaseHeight(this.groundSample));
    this.env.windAt(this.cm.x, this.cm.y, this.cm.z, this.windLocal);
    this.vRel.copy(this.vcm).sub(this.windLocal);
    const tas = this.vRel.length();
    const rho = this.env.density;
    const ias = tas * Math.sqrt(rho / 1.225);
    t.tas = tas;
    t.ias = ias;
    t.gs = this.vcm.length();
    t.rho = rho;
    t.mach = tas / this.env.speedOfSound;
    t.q = 0.5 * rho * tas * tas;
    t.vs = this.vcm.y;

    this.betaRad = 0;
    if (tas > 1.5) {
      const vForward = this.vRel.dot(this.forwardAxis);
      const vUp = this.vRel.dot(this.upAxis);
      const vRight = this.vRel.dot(this.rightAxis);
      if (vForward > 0.5) {
        this.betaRad = Math.atan2(vRight, Math.abs(vForward) + 0.2);
        t.aoaDeg = (Math.atan2(-vUp, vForward) * 180) / Math.PI;
        t.betaDeg = (this.betaRad * 180) / Math.PI;
      } else {
        t.aoaDeg = 0;
        t.betaDeg = 0;
      }
    } else {
      t.aoaDeg = 0;
      t.betaDeg = 0;
    }

    t.headingDeg = (((90 + (this.headingRad * 180) / Math.PI) % 360) + 360) % 360;
    t.pitchDeg = (this.pitchRad * 180) / Math.PI;
    t.bankDeg = (this.bankRad * 180) / Math.PI;
    t.rollRate = this.omega.dot(this.forwardAxis);
    t.pitchRate = this.omega.dot(this.rightAxis);
    t.yawRateRight = -this.omega.dot(this.upAxis);

    // Load factor from the specific force at the CG, expressed along body up.
    if (dt > 0) {
      const ax = (this.vcm.x - this.prevVcm.x) / dt;
      const ay = (this.vcm.y - this.prevVcm.y) / dt;
      const az = (this.vcm.z - this.prevVcm.z) / dt;
      // specific force = a - g, g = (0,-9.81,0)
      const sx = ax;
      const sy = ay + 9.81;
      const sz = az;
      let gInst = (sx * this.upAxis.x + sy * this.upAxis.y + sz * this.upAxis.z) / 9.81;
      gInst = clamp(gInst, -15, 30);
      const k = 1 - Math.exp(-dt / 0.055);
      this.gSmooth += (gInst - this.gSmooth) * k;
      if (this.gSmooth > this.gPeak) this.gPeak = this.gSmooth;
      if (this.gSmooth < this.gMin) this.gMin = this.gSmooth;
    }
    this.prevVcm.copy(this.vcm);
    t.gLoad = this.gSmooth;
    t.gPeak = this.gPeak;
    t.gMin = this.gMin;

    // Propulsion.
    const prop = ac.prop;
    t.thrust = prop.thrust;
    t.rpm = prop.rpm;
    t.propEfficiency = prop.efficiency;
    t.powerKW = Math.max(0, prop.torqueEngine * prop.omega) / 1000;

    // Structure.
    let maxStress = 0;
    let maxWingStress = 0;
    let maxFatigue = 0;
    let maxPlastic = 0;
    let plasticBeams = 0;
    let fatigueBeams = 0;
    let brokenBeams = 0;
    let totalBeams = 0;
    for (let i = 0; i < body.beams.length; i++) {
      const b = body.beams[i];
      totalBeams++;
      // Count plastic/fatigue history for every member, including those that
      // have since broken, then update live stress only for intact members.
      if (b.fatigueDamage > maxFatigue) maxFatigue = b.fatigueDamage;
      if (b.plasticStrain > maxPlastic) maxPlastic = b.plasticStrain;
      if (b.plasticStrain > 1e-5) plasticBeams++;
      if (b.fatigueDamage > 1e-4) fatigueBeams++;
      if (b.broken) {
        brokenBeams++;
        continue;
      }
      const r = Math.abs(b.stressRatio);
      if (r > maxStress) maxStress = r;
      if ((b.component === 'wingL' || b.component === 'wingR') && r > maxWingStress) maxWingStress = r;
    }
    t.totalBeams = totalBeams;
    t.brokenBeams = brokenBeams;
    t.plasticBeams = plasticBeams;
    t.fatigueBeams = fatigueBeams;
    t.maxStressRatio = maxStress;
    t.maxWingStressRatio = maxWingStress;
    t.maxFatigueDamage = maxFatigue;
    t.maxPlasticStrain = maxPlastic;
    t.integrity = totalBeams > 0 ? (totalBeams - brokenBeams) / totalBeams : 0;

    const fus = body.getComponentStats('fuselage');
    t.fuselageIntegrity = fus.total > 0 ? fus.alive / fus.total : 1;
    t.wingLIntegrity = body.getComponentIntegrity('wingL');
    t.wingRIntegrity = body.getComponentIntegrity('wingR');
    const hl = body.getComponentStats('htailL');
    const hr = body.getComponentStats('htailR');
    const vt = body.getComponentStats('vtail');
    const tailTotal = hl.total + hr.total + vt.total;
    t.tailIntegrity = tailTotal > 0 ? (hl.alive + hr.alive + vt.alive) / tailTotal : 1;
    t.gearIntegrity = this.gearIntegrity();

    const flexL = this.rawWingTipFlex(0) - this.baselineTipRawL;
    const flexR = this.rawWingTipFlex(1) - this.baselineTipRawR;
    t.wingTipDeflectionL = flexL;
    t.wingTipDeflectionR = flexR;
    t.wingTipFlexPct = (Math.max(Math.abs(flexL), Math.abs(flexR)) / AF01.wingHalfSpan) * 100;

    // Aerodynamic summary + stall severity.
    let wingLift = 0;
    let wingDrag = 0;
    let stallWeighted = 0;
    let wingAreaActive = 0;
    for (let i = 0; i < ac.strips.length; i++) {
      const s = ac.strips[i];
      if (!s.active) continue;
      if (s.surface === 'wing') {
        wingLift += s.lift;
        wingDrag += s.drag;
        stallWeighted += s.stall * s.area;
        wingAreaActive += s.area;
      }
    }
    const stallSeverity = wingAreaActive > 0 ? stallWeighted / wingAreaActive : 0;
    t.stallSeverity = stallSeverity;
    t.stall = !this.rigActive && tas > 14 && stallSeverity > 0.09;
    t.overspeed = !this.rigActive && tas > 118;
    t.wingLift = wingLift;
    t.wingDrag = wingDrag;
    t.liftToDrag = wingDrag > 1 ? wingLift / wingDrag : 0;

    // Controls / statuses.
    t.gearOnGround = ac.gearUnits.filter((g) => body.nodes[g.hub].grounded).length;
    t.weightOnWheels = t.gearOnGround > 0 && !this.crashed;
    t.crashed = this.crashed;
    t.brake = this.brakeValue;
    t.flapsSetting = this.flapsSetting;
    t.engineOn = this.engineOn;
    t.assist = this.assistEnabled;
    t.paused = this.paused;
    t.time = this.simTime;
    t.simSteps = this.simSteps;
    t.aeroActiveStrips = this.rigActive ? 0 : ac.aero.lastActiveCount;
    t.aeroResidual = ac.aero.lastResidual;

    // Rig fields.
    t.rigActive = this.rigActive;
    t.rigAppliedPct = this.rigPercentApplied;
    t.rigTargetPct = this.rigPercentTarget;
    t.rigAutoRun = this.rigAutoRun;
    t.rigLimitPct = this.rigLimitPct;
    t.rigTipDeflectionCm = this.rigCurrentTipCm();
    const ws = this.getWingStats();
    t.rigMaxWingStressPct = ws.maxStress * 100;
    t.rigBrokenWing = ws.broken;
    t.rigPlasticWing = ws.plastic;
    t.rigFailurePct = this.rigFailurePct;
    t.rigCheckpoints = this.rigCheckpoints;
    if (this.rigActive) {
      t.gLoad = (this.rigPercentApplied / 100) * AF01.designLimitG;
      t.gPeak = t.gLoad;
    }
  }
}

/** Height of the solid ground/water surface, excluding wheel radius offsets. */
function groundBaseHeight(g: GroundSample): number {
  return g.height;
}
