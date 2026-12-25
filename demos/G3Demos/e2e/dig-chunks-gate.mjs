// The gate of the chunked dig prototype (docs/internal/design/TUNNEL_DIGGER_GAME.md section 8, step 2), in headless Chromium on a published (AOT) build:
// median dig <= 100 ms at 50k world triangles, every chunk closed and manifold, no failed Boolean, and the bits equal to the native run.
//
//   node demos/G3Demos/e2e/dig-chunks-gate.mjs <publish>/wwwroot <three package dir>
//
// The pinned hashes come from the native host: dotnet run --project demos/DigSpikeNative -c Release -- dig-chunks '{"Chunk":4}'
// (chain=... out=...). The latency bound is meaningful on the AOT build only (interpreted is 4 to 5 times slower).
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';

const [root, threeDir] = process.argv.slice(2);
const expected = { chain: 'dec87480e5fa663d', out: '6efc1b2a4628b203' };
const here = dirname(fileURLToPath(import.meta.url));
const line = execFileSync('node', [join(here, 'dig-spike.mjs'), root, threeDir, 'chunks:{"Chunk":4}'], { encoding: 'utf8' }).trim().split('\n').pop();
console.log(line.replace(/ \| ms\/dig=.*/, ''));
const get = k => (line.match(new RegExp(k + '=([0-9a-f.]+)')) || [])[1];
const problems = [];
const median = Number(get('median'));
if (!(median <= 100)) problems.push(`median ${median} ms > 100 ms`);
if (get('failed') !== '0') problems.push('failed Booleans');
if (!line.includes('chunksNotClosed=0 nonManifold=0')) problems.push('a chunk is not closed or not manifold');
if (get('chain') !== expected.chain || get('out') !== expected.out) problems.push(`bits differ from native (expected chain=${expected.chain} out=${expected.out})`);
if (problems.length) { console.error('FAIL: ' + problems.join('; ')); process.exit(1); }
console.log('OK');
