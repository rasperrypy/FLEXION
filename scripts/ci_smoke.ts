/**
 * Fast headless integration smoke checks for CI.
 *
 * These checks complement the Vitest regression suite. They run every
 * scenario for a short window and fail on non-finite state, exceptions or
 * clearly broken behaviour. They are intentionally coarse; detailed physics
 * thresholds live in src/tests/.
 */
import { FlightSimulator, type ScenarioId } from '../src/physics/FlightSimulator';

const DT = 1 / 60;
const failures: string[] = [];

function check(condition: boolean, message: string): void {
  if (!condition) {
    failures.push(message);
    console.error(`  FAIL: ${message}`);
  }
}

function finite(value: number): boolean {
  return Number.isFinite(value);
}

function assertFiniteSim(sim: FlightSimulator, label: string): void {
  const t = sim.telemetry;
  const numeric: Array<[string, number]> = [
    ['tas', t.tas],
    ['ias', t.ias],
    ['altitude', t.altitude],
    ['agl', t.agl],
    ['vs', t.vs],
    ['aoaDeg', t.aoaDeg],
    ['betaDeg', t.betaDeg],
    ['headingDeg', t.headingDeg],
    ['pitchDeg', t.pitchDeg],
    ['bankDeg', t.bankDeg],
    ['gLoad', t.gLoad],
    ['thrust', t.thrust],
    ['rpm', t.rpm],
    ['integrity', t.integrity],
    ['maxStressRatio', t.maxStressRatio],
    ['stallSeverity', t.stallSeverity],
    ['physicsMs', t.physicsMs],
  ];
  for (const [name, value] of numeric) {
    check(finite(value), `${label}: telemetry.${name} is not finite (${value})`);
  }
  const body = sim.aircraft.body;
  const badNode = body.nodes.find(
    (n) =>
      !finite(n.pos.x) ||
      !finite(n.pos.y) ||
      !finite(n.pos.z) ||
      !finite(n.vel.x) ||
      !finite(n.vel.y) ||
      !finite(n.vel.z),
  );
  check(!badNode, `${label}: non-finite node state${badNode ? ` (${badNode.label})` : ''}`);
}

function run(
  scenario: ScenarioId,
  seconds: number,
  tick?: (sim: FlightSimulator, time: number) => void,
): FlightSimulator {
  const sim = new FlightSimulator();
  sim.loadScenario(scenario);
  assertFiniteSim(sim, `${scenario}@t=0`);
  const steps = Math.round(seconds * 60);
  for (let i = 1; i <= steps; i++) {
    sim.step(DT);
    if (i % 30 === 0 || i === steps) assertFiniteSim(sim, `${scenario}@step=${i}`);
    if (tick) tick(sim, i * DT);
  }
  return sim;
}

// 1. Runway: settled three-point stance, no airframe failure while parked.
{
  const sim = run('runway', 2.5);
  const t = sim.telemetry;
  console.log(
    `[runway] wheels=${t.gearOnGround} bank=${t.bankDeg.toFixed(2)} pitch=${t.pitchDeg.toFixed(2)} broken=${t.brokenBeams}`,
  );
  check(t.gearOnGround >= 2, `runway: expected at least two grounded wheels, got ${t.gearOnGround}`);
  check(Math.abs(t.bankDeg) < 12, `runway: parked bank too large (${t.bankDeg.toFixed(1)} deg)`);
  check(t.brokenBeams <= 2, `runway: parked aircraft lost ${t.brokenBeams} beams`);
}

// 2. Cruise: hands-off assisted flight stays controllable and structurally intact.
{
  const sim = run('cruise', 6);
  const t = sim.telemetry;
  console.log(
    `[cruise] alt=${t.altitude.toFixed(1)} vs=${t.vs.toFixed(2)} bank=${t.bankDeg.toFixed(1)} heading=${t.headingDeg.toFixed(1)} broken=${t.brokenBeams}`,
  );
  check(t.altitude > 650, `cruise: altitude collapsed (${t.altitude.toFixed(1)} m)`);
  check(Math.abs(t.bankDeg) < 35, `cruise: excessive bank (${t.bankDeg.toFixed(1)} deg)`);
  check(Math.abs(t.headingDeg - 90) < 50, `cruise: heading diverged (${t.headingDeg.toFixed(1)} deg)`);
  check(t.brokenBeams <= 4, `cruise: unexpected structural failures (${t.brokenBeams} beams)`);
}

// 3. Stall: the scenario must actually show separated flow at some point.
{
  let maxSeverity = 0;
  let maxStall = false;
  const sim = run('stall', 3, (s) => {
    maxSeverity = Math.max(maxSeverity, s.telemetry.stallSeverity);
    maxStall = maxStall || s.telemetry.stall;
  });
  console.log(
    `[stall] maxSeverity=${maxSeverity.toFixed(2)} stallFlag=${maxStall} broken=${sim.telemetry.brokenBeams}`,
  );
  check(
    maxSeverity > 0.1,
    `stall: scenario never reached a separated-flow state (max severity ${maxSeverity.toFixed(3)})`,
  );
  check(maxStall, 'stall: telemetry.stall never became true');
  check(sim.telemetry.brokenBeams <= 4, `stall: unexpected structural failures (${sim.telemetry.brokenBeams})`);
}

// 4. Crosswind: load-time air data and approach descent are physical.
{
  const sim = new FlightSimulator();
  sim.loadScenario('crosswind');
  const t0 = sim.telemetry;
  const initialAgl = t0.agl;
  console.log(`[crosswind] t0 agl=${initialAgl.toFixed(1)} beta=${t0.betaDeg.toFixed(2)} tas=${t0.tas.toFixed(1)}`);
  check(Math.abs(t0.betaDeg) < 12, `crosswind: initial sideslip too large (${t0.betaDeg.toFixed(1)} deg)`);
  for (let i = 1; i <= 300; i++) {
    sim.step(DT);
    if (i % 30 === 0) assertFiniteSim(sim, `crosswind@step=${i}`);
  }
  const t = sim.telemetry;
  console.log(
    `[crosswind] 5s agl=${t.agl.toFixed(1)} beta=${t.betaDeg.toFixed(1)} bank=${t.bankDeg.toFixed(1)} broken=${t.brokenBeams}`,
  );
  check(
    t.agl < initialAgl + 1.5,
    `crosswind: approach did not descend (AGL ${initialAgl.toFixed(1)} -> ${t.agl.toFixed(1)})`,
  );
  check(t.brokenBeams <= 4, `crosswind: approach caused structural failures (${t.brokenBeams} beams)`);
}

// 5. Crash: impact happens and produces real structural failure.
{
  const sim = run('crash', 5.5);
  const t = sim.telemetry;
  console.log(
    `[crash] crashed=${sim.crashed} t.crashed=${t.crashed} broken=${t.brokenBeams} integrity=${t.integrity.toFixed(2)}`,
  );
  check(sim.crashed && t.crashed, 'crash: impact was not registered on the simulator and telemetry');
  check(t.brokenBeams > 20, `crash: impact did not break enough structure (${t.brokenBeams} beams)`);
  check(t.integrity < 0.98, `crash: integrity did not drop (${t.integrity.toFixed(2)})`);
}

// 6. Rig: the load ramp must record the 100% checkpoint and keep the wing intact.
{
  const sim = run('rig', 17.5);
  const cp100 = sim.rigCheckpoints.find((c) => c.pct === 100);
  console.log(
    `[rig] applied=${sim.rigPercentApplied.toFixed(1)}% cp100=${cp100?.recorded ? (cp100.passed ? 'PASS' : 'FAIL') : '-'} brokenWing=${sim.telemetry.rigBrokenWing}`,
  );
  check(!!cp100 && cp100.recorded, 'rig: 100% checkpoint was not recorded');
  check(!!cp100 && cp100.passed, 'rig: 100% checkpoint failed');
  check(sim.telemetry.rigBrokenWing === 0, `rig: wing beams broke below 150% DLL (${sim.telemetry.rigBrokenWing})`);
}

if (failures.length > 0) {
  console.error(`\nPhysics smoke failed with ${failures.length} problem(s):`);
  for (const f of failures) console.error(` - ${f}`);
  process.exit(1);
}
console.log('\nPhysics smoke passed.');
