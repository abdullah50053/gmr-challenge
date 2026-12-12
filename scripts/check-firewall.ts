/**
 * FIREWALL CHECK (challenge Rules 7 and 12).
 *
 * Walks the import graph of every file under src/pipeline, src/common and src/hw and fails if
 * any of them can reach src/truth (directly or transitively), or imports a filesystem module.
 * Only src/executor and src/cli may import truth/; they are the bridge that moves sensor
 * measurements across the boundary. The pipeline only ever receives sensor-frame data and
 * estimated poses.
 */
import { readFileSync, readdirSync, statSync, existsSync } from 'node:fs';
import { join, dirname, resolve, relative } from 'node:path';

const ROOT = resolve(dirname(new URL(import.meta.url).pathname), '..');
const SRC = join(ROOT, 'src');
const GUARDED = ['pipeline', 'common', 'hw'].map((d) => join(SRC, d));
const TRUTH = join(SRC, 'truth');
const FS_MODULES = new Set(['fs', 'node:fs', 'fs/promises', 'node:fs/promises']);

function walk(dir: string): string[] {
  if (!existsSync(dir)) return [];
  return readdirSync(dir).flatMap((f) => {
    const p = join(dir, f);
    return statSync(p).isDirectory() ? walk(p) : /\.(ts|js)$/.test(f) ? [p] : [];
  });
}

const IMPORT_RE = /(?:import|export)\s[^'"]*?from\s*['"]([^'"]+)['"]|import\s*\(\s*['"]([^'"]+)['"]\s*\)|import\s+['"]([^'"]+)['"]/g;

function importsOf(file: string): string[] {
  const src = readFileSync(file, 'utf8');
  const out: string[] = [];
  for (const m of src.matchAll(IMPORT_RE)) out.push(m[1] ?? m[2] ?? m[3]);
  return out;
}

function resolveLocal(from: string, spec: string): string | null {
  if (!spec.startsWith('.')) return null;
  const base = resolve(dirname(from), spec);
  for (const c of [base, base.replace(/\.js$/, '.ts'), base + '.ts', join(base, 'index.ts')]) {
    if (existsSync(c) && statSync(c).isFile()) return c;
  }
  return null;
}

const errors: string[] = [];
for (const root of GUARDED) {
  for (const file of walk(root)) {
    const seen = new Set<string>();
    const stack: { f: string; chain: string[] }[] = [{ f: file, chain: [file] }];
    while (stack.length) {
      const { f, chain } = stack.pop()!;
      if (seen.has(f)) continue;
      seen.add(f);
      for (const spec of importsOf(f)) {
        if (FS_MODULES.has(spec)) errors.push(`${relative(ROOT, f)} imports filesystem module '${spec}'`);
        const r = resolveLocal(f, spec);
        if (!r) continue;
        if (r.startsWith(TRUTH)) {
          errors.push(`${chain.concat(r).map((c) => relative(ROOT, c)).join(' -> ')} reaches truth/`);
        } else if (r.startsWith(SRC)) {
          stack.push({ f: r, chain: chain.concat(r) });
        }
      }
    }
  }
}

if (errors.length) {
  console.error('FIREWALL VIOLATIONS:\n  ' + [...new Set(errors)].join('\n  '));
  process.exit(1);
}
console.log('firewall OK: pipeline/common/hw cannot reach truth/ or the filesystem');
