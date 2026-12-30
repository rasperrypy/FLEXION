import { FlightSimulator } from '../src/physics/FlightSimulator';
const sim = new FlightSimulator();
sim.loadScenario('runway');
sim.quickTakeoff();
const dt = 1 / 60;
let rotated = false;
for (let f = 1; f <= 60 * 26; f++) {
  const t = sim.telemetry;
  let pull = 0;
  if (!rotated && t.tas > 34) rotated = true;
  if (rotated && t.agl < 400) {
    const targetPitch = t.agl < 40 ? 9 : 7;
    pull = Math.max(-0.6, Math.min(0.6, (targetPitch - t.pitchDeg) * 0.05 + (0.0 - t.vs) * 0.01));
  }
  sim.setStickInputs(pull, 0, 0);
  sim.step(dt);
  if (f % 30 === 0) {
    const tt = sim.telemetry;
    console.log(
      `t=${tt.time.toFixed(1)} tas=${tt.tas.toFixed(1)} agl=${tt.agl.toFixed(1)} vs=${tt.vs.toFixed(1)} pitch=${tt.pitchDeg.toFixed(1)} bank=${tt.bankDeg.toFixed(1)} hdg=${tt.headingDeg.toFixed(1)} g=${tt.gLoad.toFixed(2)} thr=${tt.thrust.toFixed(0)} rpm=${tt.rpm.toFixed(0)} aoa=${tt.aoaDeg.toFixed(1)} brk=${tt.brokenBeams} wheels=${tt.gearOnGround} stall=${tt.stallSeverity.toFixed(2)} maxS=${tt.maxStressRatio.toFixed(2)}`,
    );
  }
}
console.log(
  sim.log
    .slice(0, 8)
    .map((l) => `[${l.level}] ${l.text}`)
    .join('\n'),
);
