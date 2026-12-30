import { FlightSimulator, type ScenarioId } from '../src/physics/FlightSimulator';

const scenarios = (process.argv[2] ?? 'cruise,stall,crosswind,rig,crash,runway').split(',') as ScenarioId[];
const seconds = Number(process.argv[3] ?? 10);

function fmt(n: number, d = 2): string {
  return Number.isFinite(n) ? n.toFixed(d) : String(n);
}

for (const sc of scenarios) {
  const sim = new FlightSimulator();
  sim.loadScenario(sc);
  const dt = 1 / 60;
  const steps = Math.round(seconds * 60);
  console.log(`\n=== ${sc.toUpperCase()} (${seconds}s) ===`);
  let time = 0;
  for (let i = 1; i <= steps; i++) {
    sim.step(dt);
    time += dt;
    const showEvery = seconds > 20 ? 120 : 60;
    if (i === 1 || i % showEvery === 0 || i === steps) {
      const t = sim.telemetry;
      console.log(
        `t=${fmt(time, 1)} tas=${fmt(t.tas, 1)} alt=${fmt(t.altitude, 1)} agl=${fmt(t.agl, 1)} vs=${fmt(t.vs, 2)} ` +
          `aoa=${fmt(t.aoaDeg, 1)} pitch=${fmt(t.pitchDeg, 1)} bank=${fmt(t.bankDeg, 1)} hdg=${fmt(t.headingDeg, 0)} ` +
          `g=${fmt(t.gLoad, 2)} thr=${fmt(t.thrust, 0)}N rpm=${fmt(t.rpm, 0)} ias=${fmt(t.ias, 1)} ` +
          `brk=${t.brokenBeams} integ=${fmt(t.integrity, 3)} maxS=${fmt(t.maxStressRatio, 2)} flex=${fmt(t.wingTipDeflectionL, 2)}/${fmt(t.wingTipDeflectionR, 2)} ` +
          `stall=${fmt(t.stallSeverity, 2)} rig=${fmt(t.rigAppliedPct, 1)}% tip=${fmt(t.rigTipDeflectionCm, 1)}cm wingS=${fmt(t.rigMaxWingStressPct, 0)}% wingBrk=${t.rigBrokenWing} wheels=${t.gearOnGround}`,
      );
      if (sim.log[0]) {
        // only print a couple recent log entries when new
      }
    }
  }
  const t = sim.telemetry;
  console.log(
    'final log:',
    sim.log
      .slice(0, 6)
      .map((l) => `[${l.level}] ${l.text}`)
      .join(' | '),
  );
  if (sc === 'rig') {
    console.log(
      'checkpoints:',
      sim.rigCheckpoints
        .map(
          (c) =>
            `${c.pct}%:${c.recorded ? (c.passed ? 'PASS' : 'FAIL') : '-'} tip=${fmt(c.tipDeflectionCm, 1)}cm stress=${fmt(c.maxStressPct, 0)}% brk=${c.brokenWing} pl=${c.plasticWing}`,
        )
        .join(' | '),
      'failure=',
      sim.rigFailurePct,
    );
  }
  void t;
}
