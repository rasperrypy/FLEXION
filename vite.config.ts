import { defineConfig } from 'vite';

// The browser interface (index.html, renderer, UI) arrives in v0.2. Until then
// this config holds the Vitest settings; the physics library build uses
// scripts/ci_vite.lib.config.ts.
export default defineConfig({
  test: {
    environment: 'node',
    include: ['src/tests/**/*.test.ts'],
  },
});
