import { defineConfig } from 'vitest/config';

export default defineConfig({
  test: {
    // The suite mixes polyglot parity tests with 100-run Monte Carlo and
    // 40-node ADMM guidance solves. Spawning one isolated worker per file
    // oversubscribes the machine and turns legitimate 10-60 s solves into
    // spurious timeouts, so the pool is bounded and the timeout is generous.
    maxWorkers: 4,
    testTimeout: 60000,
  },
});
