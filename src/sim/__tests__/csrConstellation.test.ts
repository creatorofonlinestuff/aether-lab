import { describe, expect, it } from 'vitest';
import {
  SuccinctBitvector,
  bfs,
  buildCsrGraph,
  buildVisibilityGraph,
  communicationBlackouts,
  connectedComponents,
  degree,
  segmentClearsSphere,
  shortestPath,
} from '../csrConstellation';

describe('CSR constellation graph', () => {
  it('builds symmetric rows with sorted targets', () => {
    const graph = buildCsrGraph(4, [
      { a: 0, b: 2, weight: 5 },
      { a: 1, b: 2, weight: 2 },
      { a: 2, b: 3, weight: 9 },
    ]);
    expect(Array.from(graph.offsets)).toEqual([0, 1, 2, 5, 6]);
    expect(Array.from(graph.targets)).toEqual([2, 2, 0, 1, 3, 2]);
    expect(Array.from(graph.weights)).toEqual([5, 2, 5, 2, 9, 9]);
    expect(degree(graph, 2)).toBe(3);
  });

  it('walks BFS distances and shortest paths', () => {
    const graph = buildCsrGraph(5, [
      { a: 0, b: 1 },
      { a: 1, b: 2 },
      { a: 2, b: 3 },
      { a: 0, b: 4 },
    ]);
    const result = bfs(graph, 0);
    expect(Array.from(result.distance)).toEqual([0, 1, 2, 3, 1]);
    expect(result.visited).toBe(5);
    expect(shortestPath(graph, 0, 3)).toEqual([0, 1, 2, 3]);
    expect(shortestPath(graph, 3, 4)).toEqual([3, 2, 1, 0, 4]);
  });

  it('handles disconnected graphs', () => {
    const graph = buildCsrGraph(5, [
      { a: 0, b: 1 },
      { a: 3, b: 4 },
    ]);
    const components = connectedComponents(graph);
    expect(components.count).toBe(3);
    expect(components.labels[0]).toBe(components.labels[1]);
    expect(components.labels[0]).not.toBe(components.labels[3]);
    expect(components.sizes.reduce((sum, size) => sum + size, 0)).toBe(5);
    expect(shortestPath(graph, 0, 3)).toBeNull();
  });

  it('matches a dense adjacency BFS for 128 satellites', () => {
    let seed = 42;
    const rand = (): number => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 2 ** 32;
    };
    const n = 128;
    const edges = [];
    for (let i = 0; i < n; i++)
      for (let j = i + 1; j < n; j++) if (rand() < 0.05) edges.push({ a: i, b: j, weight: rand() * 100 });
    const graph = buildCsrGraph(n, edges);
    const dense = Array.from({ length: n }, () => new Set<number>());
    for (const edge of edges) {
      dense[edge.a].add(edge.b);
      dense[edge.b].add(edge.a);
    }
    const source = 7;
    const csrDistances = bfs(graph, source).distance;
    const denseDistances = new Int32Array(n).fill(-1);
    denseDistances[source] = 0;
    const queue = [source];
    while (queue.length > 0) {
      const node = queue.shift()!;
      for (const next of dense[node]) {
        if (denseDistances[next] === -1) {
          denseDistances[next] = denseDistances[node] + 1;
          queue.push(next);
        }
      }
    }
    expect(Array.from(csrDistances)).toEqual(Array.from(denseDistances));
  });
});

describe('succinct bitvector', () => {
  it('matches naive rank and select on unaligned lengths', () => {
    let seed = 7;
    const rand = (): number => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 2 ** 32;
    };
    for (const length of [1, 31, 32, 33, 63, 64, 65, 257, 1000]) {
      const bits = Array.from({ length }, () => rand() < 0.3);
      const vector = new SuccinctBitvector(bits);
      let running = 0;
      const ones: number[] = [];
      for (let i = 0; i < length; i++) {
        expect(vector.rank1(i)).toBe(running);
        expect(vector.get(i)).toBe(bits[i] ? 1 : 0);
        if (bits[i]) ones.push(i);
        if (bits[i]) running++;
      }
      expect(vector.rank1(length)).toBe(running);
      expect(vector.count1()).toBe(running);
      for (let k = 0; k < ones.length; k++) expect(vector.select1(k)).toBe(ones[k]);
      expect(() => vector.select1(ones.length)).toThrow();
    }
  });

  it('clamps out-of-range access', () => {
    const vector = new SuccinctBitvector([true, false, true]);
    expect(vector.get(-1)).toBe(0);
    expect(vector.get(99)).toBe(0);
    expect(vector.rank1(-5)).toBe(0);
    expect(vector.rank1(99)).toBe(2);
  });
});

describe('visibility and blackout detection', () => {
  it('classifies occluded segments', () => {
    expect(segmentClearsSphere([0, 7000, 0], [0, -7000, 0], 6378)).toBe(false);
    expect(segmentClearsSphere([7000, 7000, 0], [-7000, 7000, 0], 6378)).toBe(true);
  });

  it('builds a 120-satellite visibility graph whose bits agree with its edges', () => {
    const positions = Array.from({ length: 120 }, (_, k) => {
      const angle = (k / 120) * Math.PI * 2;
      const height = 6900 + (k % 7) * 40;
      return [height * Math.cos(angle), height * Math.sin(angle), 300 * Math.sin(angle * 3)] as [number, number, number];
    });
    const ground = [
      [6378.137, 0, 0],
      [-6378.137, 0, 0],
      [0, 6378.137, 0],
    ] as [number, number, number][];
    const visibility = buildVisibilityGraph(positions, { maxRangeKm: 3200, groundPositions: ground });
    expect(visibility.satelliteCount).toBe(120);
    expect(visibility.groundCount).toBe(3);
    expect(visibility.edges.length).toBeGreaterThan(0);
    expect(visibility.visibility.count1()).toBe(visibility.edges.length * 2);
    expect(visibility.csr.n).toBe(123);
    for (const edge of visibility.edges.slice(0, 50)) {
      expect(visibility.visibility.get(edge.a * 123 + edge.b)).toBe(1);
      expect(visibility.visibility.get(edge.b * 123 + edge.a)).toBe(1);
    }
    const { distance } = bfs(visibility.csr, 0);
    expect(distance[0]).toBe(0);
  });

  it('detects blackout windows when the ground segment is lost', () => {
    const base = buildCsrGraph(5, [
      { a: 0, b: 1 },
      { a: 1, b: 2 },
      { a: 2, b: 3 },
      { a: 3, b: 4 },
    ]);
    const isolated = buildCsrGraph(5, [
      { a: 0, b: 1 },
      { a: 1, b: 2 },
    ]);
    // Ground nodes are the last two; steps 2-4 lose every ground link.
    const graphs = [base, base, isolated, isolated, isolated, base];
    const windows = communicationBlackouts(graphs, 2);
    expect(windows).toHaveLength(1);
    expect(windows[0]).toMatchObject({ start: 2, end: 4, steps: 3 });
  });
});
