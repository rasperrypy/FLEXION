import { createAircraft } from '../src/physics/Aircraft';
for (const [it, sub] of [
  [4, 24],
  [6, 24],
  [8, 24],
  [12, 24],
  [16, 16],
  [8, 16],
] as const) {
  const ac = createAircraft();
  const body = ac.body;
  for (let i = 0; i < 5; i++) body.step(1 / 60, { substeps: sub, iterations: it, gravity: 9.81 });
  const t0 = performance.now();
  const N = 60;
  for (let i = 0; i < N; i++) body.step(1 / 60, { substeps: sub, iterations: it, gravity: 9.81 });
  const ms = (performance.now() - t0) / N;
  console.log(`it=${it} sub=${sub} → ${ms.toFixed(2)} ms/frame (step only)`);
}
