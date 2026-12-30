import { defineConfig } from 'vite';
import { resolve } from 'node:path';

/**
 * Library build used by CI and release workflows while the browser interface
 * is still in development. It bundles the headless physics engine
 * (FlightSimulator and its exported types) as an ES module; `three` stays
 * external because it is a normal runtime dependency.
 */
export default defineConfig({
  build: {
    outDir: 'dist-physics',
    emptyOutDir: true,
    target: 'es2022',
    sourcemap: true,
    lib: {
      entry: resolve(process.cwd(), 'src/physics/FlightSimulator.ts'),
      formats: ['es'],
      fileName: () => 'flexion-physics.js',
    },
    rollupOptions: {
      external: ['three'],
    },
  },
});
