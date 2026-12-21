#!/usr/bin/env node
/**
 * Dependency-graph gate for src/.
 *
 * 1. Builds the local import graph of every .ts/.tsx file.
 * 2. Fails on any cycle (zero-circular-dependency rule).
 * 3. Fails on forbidden layering edges:
 *      src/sim/**        -> src/components/** | src/state/**
 *      src/lib/telemetry/** -> src/sim/**
 */
import { readdirSync, readFileSync, statSync } from 'node:fs';
import { dirname, join, relative, resolve, sep } from 'node:path';

const root = process.cwd();
const srcRoot = join(root, 'src');

function walk(dir) {
  const out = [];
  for (const entry of readdirSync(dir)) {
    const full = join(dir, entry);
    if (statSync(full).isDirectory()) out.push(...walk(full));
    else if (full.endsWith('.ts') || full.endsWith('.tsx')) out.push(full);
  }
  return out;
}

function resolveSpecifier(fromFile, specifier) {
  if (!specifier.startsWith('.')) return null;
  const base = resolve(dirname(fromFile), specifier);
  const candidates = [base, `${base}.ts`, `${base}.tsx`, join(base, 'index.ts'), join(base, 'index.tsx')];
  for (const candidate of candidates) {
    try {
      if (statSync(candidate).isFile()) return candidate;
    } catch {
      // keep looking
    }
  }
  return null;
}

const importPattern = /(?:^|\n)\s*(?:import|export)\s+(?:type\s+)?(?:[^'"]*?\sfrom\s+)?['"]([^'"]+)['"]/g;
const files = walk(srcRoot).sort();
const graph = new Map(files.map((file) => [file, []]));

for (const file of files) {
  const source = readFileSync(file, 'utf8');
  for (const match of source.matchAll(importPattern)) {
    const target = resolveSpecifier(file, match[1]);
    if (target) graph.get(file).push(target);
  }
}

const rel = (file) => relative(root, file).split(sep).join('/');
const cycles = [];
const color = new Map(files.map((file) => [file, 0]));
const stack = [];

function visit(node) {
  color.set(node, 1);
  stack.push(node);
  for (const next of graph.get(node)) {
    if (color.get(next) === 1) {
      const start = stack.indexOf(next);
      cycles.push([...stack.slice(start), next].map(rel));
    } else if (color.get(next) === 0) {
      visit(next);
    }
  }
  stack.pop();
  color.set(node, 2);
}

for (const file of files) if (color.get(file) === 0) visit(file);

const layering = [];
for (const [from, targets] of graph) {
  for (const to of targets) {
    const a = rel(from);
    const b = rel(to);
    if (a.startsWith('src/sim/') && (b.startsWith('src/components/') || b.startsWith('src/state/'))) {
      layering.push(`${a} -> ${b} (sim must not depend on UI/state)`);
    }
    if (a.startsWith('src/lib/telemetry/') && b.startsWith('src/sim/')) {
      layering.push(`${a} -> ${b} (telemetry must stay a leaf)`);
    }
  }
}

const edgeCount = [...graph.values()].reduce((sum, list) => sum + list.length, 0);
console.log(`module graph: ${files.length} files, ${edgeCount} local edges`);

if (cycles.length > 0) {
  console.error(`cycles detected (${cycles.length}):`);
  for (const cycle of cycles) console.error(`  ${cycle.join(' -> ')}`);
}
if (layering.length > 0) {
  console.error(`layering violations (${layering.length}):`);
  for (const violation of layering) console.error(`  ${violation}`);
}
if (cycles.length > 0 || layering.length > 0) process.exit(1);
console.log('cycles: none');
console.log('layering: ok');
