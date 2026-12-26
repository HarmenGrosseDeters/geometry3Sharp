// Browser check of the lignite mine tab (docs/internal/design/TUNNEL_DIGGER_GAME.md, mining follow-up) on a published build:
//  1. the scripted mining sequence (Probe case "mine") equals the native host bit for bit (pinned chain and out below, from
//     `dotnet run --project demos/DigSpikeNative -c Release -- mine '{"Cuts":8}'`),
//  2. real pointer clicks on the canvas cut and dump: no failure, the touched chunks stay closed and manifold, the exact volume check of every cut
//     and the overburden mass balance stay below 1e-9 units^3, and a dump is refused while the haul is empty.
//
//   node demos/G3Demos/e2e/mine-game.mjs <publish>/wwwroot <three package dir> [screenshot.png]
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { extname, join, normalize } from 'node:path';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { chromium } = require('playwright');
const [root, threeDir, shot] = process.argv.slice(2);
const expected = { chain: '8e30cd085f0641a8', out: 'e2022ee4316ac626' };
const types = { '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css', '.json': 'application/json', '.wasm': 'application/wasm' };
const server = createServer(async (req, res) => {
    const path = normalize(decodeURIComponent(new URL(req.url, 'http://x').pathname)).replace(/^(\.\.[/\\])+/, '');
    try {
        const file = join(root, path.endsWith('/') ? path + 'index.html' : path);
        res.writeHead(200, { 'content-type': types[extname(file)] || 'application/octet-stream' });
        res.end(await readFile(file));
    } catch { res.writeHead(404); res.end(); }
}).listen(0);
const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 860 } });
const problems = [];
page.on('console', m => { if (m.type() === 'error') problems.push('console: ' + m.text()); });
page.on('pageerror', e => problems.push('pageerror: ' + e.message));
await page.route('https://cdn.jsdelivr.net/npm/three@0.170.0/**', async route => {
    const rel = new URL(route.request().url()).pathname.replace('/npm/three@0.170.0/', '');
    route.fulfill({ body: await readFile(join(threeDir, rel)), contentType: 'text/javascript', headers: { 'access-control-allow-origin': '*' } });
});
await page.goto(`http://localhost:${server.address().port}/`);
await page.waitForFunction(() => document.querySelector('#headline')?.dataset.state === 'done', null, { timeout: 180000 });

const script = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'mine', '{"Cuts":8}'));
console.log(script);
if (!script.includes(`chain=${expected.chain} out=${expected.out}`)) problems.push('scripted sequence differs from the native run');
if (!/failed=0 unsound=0/.test(script)) problems.push('scripted sequence: failed or unsound cuts');
const res = Number((script.match(/balanceResidual=(\S+)/) || [])[1]), ver = Number((script.match(/verifyResidual=(\S+)/) || [])[1]);
if (!(Math.abs(res) < 1e-9) || !(ver < 1e-9)) problems.push(`residuals ${res} ${ver}`);

const seedLine = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'seedpit', '{"Seed":42}'));
console.log(seedLine);
if (!seedLine.includes('seedpit seed=42 corners=10 benches=2 failed=0 out=4ef3882260463026')) problems.push('the seed pit differs from the native run');
await page.click('#tab-mine-game');
await page.waitForSelector('#dig-headline[data-state="done"]', { timeout: 60000 });
await page.evaluate(async () => { const m = await import('./js/dig.js'); m.setCamera(16, -4, 20, Math.PI / 2, -0.85); });
async function click(fx, fy, label, expectChange = true) {
    const p = await page.evaluate(async ([a, b]) => { const m = await import('./js/dig.js'); return { pt: m.pickInfo(a, b), s: m.screenPoint(a, b) }; }, [fx, fy]);
    if (!p.pt) { problems.push(`no surface under the pointer (${label})`); return; }
    const before = Number(await page.getAttribute('#dig-headline', 'data-digs'));
    await page.mouse.click(p.s[0], p.s[1]);
    if (!expectChange) return;
    try { await page.waitForFunction(n => Number(document.querySelector('#dig-headline').dataset.digs) > n, before, { timeout: 120000 }); }
    catch { problems.push(`${label} did not change the mine`); }
}
await page.selectOption('#mine-mode', 'dump');
await click(0.5, 0.5, 'dump with an empty haul', false);
try { await page.waitForFunction(() => /refused/.test(document.querySelector('#dig-headline').textContent), null, { timeout: 30000 }); }
catch { problems.push('a dump with an empty haul was not refused'); }
// the heap volume comes from the app (the refusal above names it); the haul comes from the status table. A dump needs the haul to cover one heap, so the cuts below
// continue at more places until it does (nothing is hard-coded: the scenario's units and heap size may change)
const heapM3 = Number(((await page.textContent('#dig-headline')).match(/heap needs ([\d,]+) m3/) || [])[1]?.replace(/,/g, ''));
if (!(heapM3 > 0)) problems.push('the refusal did not name the heap volume: ' + (await page.textContent('#dig-headline')).trim());
const haulNow = async () => Number(((await page.textContent('#dig-status')).replace(/\s+/g, ' ').match(/haul \(not yet dumped\)\s*([\d,]+) m3/) || [])[1]?.replace(/,/g, ''));
const spots = [[0.45, 0.5], [0.55, 0.5], [0.5, 0.45], [0.42, 0.58], [0.58, 0.42], [0.4, 0.4], [0.6, 0.6], [0.35, 0.5], [0.65, 0.5], [0.5, 0.35], [0.5, 0.65], [0.3, 0.3]];
async function gatherHaul(label) {
    await page.selectOption('#mine-mode', 'cut');
    let haul = await haulNow();
    for (const [fx, fy] of spots) {
        if (haul > heapM3) break;
        await click(fx, fy, `cut at ${fx}, ${fy} for the haul (${label})`);
        haul = await haulNow();
    }
    console.log(`haul ${haul} m3, one heap ${heapM3} m3 (${label})`);
    if (!(haul > heapM3)) problems.push(`the haul (${haul} m3) does not cover one heap (${heapM3} m3) (${label})`);
}
await page.selectOption('#mine-mode', 'cut');
await page.fill('#mine-shear', '0.5');
await page.dispatchEvent('#mine-shear', 'change');
for (const [fx, fy] of [[0.5, 0.55], [0.45, 0.5], [0.55, 0.6]]) await click(fx, fy, `cut at ${fx},${fy}`);
await gatherHaul('before the dump');
await page.selectOption('#mine-mode', 'dump');
await click(0.3, 0.7, 'dump');
console.log((await page.textContent('#dig-headline')).trim());
const status = await page.textContent('#dig-status');
console.log(status.replace(/\s+/g, ' ').trim());
const cuts = Number(await page.getAttribute('#dig-headline', 'data-cuts')), failed = Number(await page.getAttribute('#dig-headline', 'data-failed'));
if (cuts < 3) problems.push(`only ${cuts} cuts`);
if (failed !== 0) problems.push(`${failed} failures`);
if (/touched chunks closed, manifold\s*False/.test(status)) problems.push('a touched chunk is not closed or not manifold');
if (/residual[^|]*?(?:[1-9]\.\dE-0[0-8](?!\d))/.test(status)) problems.push('a residual above 1e-9');
// STL export: the mine as one watertight solid; the file is 84 + 50 * triangles bytes
const [download] = await Promise.all([page.waitForEvent('download', { timeout: 180000 }), page.click('#mine-export')]);
const stlPath = await download.path();
const { statSync, readFileSync } = await import('node:fs');
const stlBytes = readFileSync(stlPath);
const stlTris = stlBytes.readUInt32LE(80);
console.log(`stl: ${download.suggestedFilename()} ${stlBytes.length} bytes, ${stlTris} triangles`);
if (stlBytes.length !== 84 + 50 * stlTris || stlTris < 12) problems.push('the exported STL has the wrong size');
await page.waitForSelector('#mine-export-info', { timeout: 30000 });
if (!/closed and manifold/.test(await page.textContent('#mine-export-info'))) problems.push('the export did not report a sound solid');
// a pit from a seed
await page.fill('#mine-seed', '7');
await page.dispatchEvent('#mine-seed', 'change');
await page.click('#mine-random');
try { await page.waitForFunction(() => /seed 7 pit: \d benches/.test(document.querySelector('#dig-headline').textContent), null, { timeout: 120000 }); }
catch { problems.push('the seed pit was not loaded: ' + (await page.textContent('#dig-headline')).trim()); }
// bench planning: an L-shaped outline with a reflex corner, three benches
await page.selectOption('#mine-plan-outline', 'l-shape');
await page.click('#mine-plan');
try { await page.waitForFunction(() => /planned pit: 3 benches/.test(document.querySelector('#dig-headline').textContent), null, { timeout: 120000 }); }
catch { problems.push('the bench plan was not applied: ' + (await page.textContent('#dig-headline')).trim()); }
console.log((await page.textContent('#dig-headline')).trim());
if (shot) await page.screenshot({ path: shot.replace(/\.png$/, '-plan.png') });
await page.selectOption('#mine-plan-outline', 'rectangle');
await page.selectOption('#mine-mode', 'cut');
await click(0.5, 0.55, 'cut in the planned pit');
await gatherHaul('planned pit');
// spreader: the conveyor feeds heaps on the dump field until the haul is used up; the balance still closes and nothing fails
const dumpsBefore = Number(await page.getAttribute('#dig-headline', 'data-dumps'));
await page.click('#mine-spreader');
try { await page.waitForFunction(() => /spreader: \d+ heaps placed/.test(document.querySelector('#dig-headline').textContent), null, { timeout: 300000 }); }
catch { problems.push('the spreader run did not finish'); }
const dumpsAfter = Number(await page.getAttribute('#dig-headline', 'data-dumps'));
console.log((await page.textContent('#dig-headline')).trim());
if (!(dumpsAfter > dumpsBefore)) problems.push(`the spreader placed no heap (${dumpsBefore} -> ${dumpsAfter})`);
if (!/not enough hauled material|requested heaps|dump field is full/.test(await page.textContent('#dig-headline'))) problems.push('the spreader gave no stop reason');
if (Number(await page.getAttribute('#dig-headline', 'data-failed')) !== 0) problems.push('failures after the spreader');
if (!(await page.$('#mine-bars .bar'))) problems.push('no mass balance bars');
const st2 = (await page.textContent('#dig-status')).replace(/\s+/g, ' ');
if (/residual[^|]*?(?:[1-9]\.\dE-0[0-8](?!\d))/.test(st2)) problems.push('a residual above 1e-9 after the spreader');
if (shot) await page.screenshot({ path: shot.replace(/\.png$/, '-spreader.png') });
// recultivation lake: fill the planned pit step by step; the exact water volume grows, the surface area is the pit's section at the level
await page.fill('#mine-lake-level', '6');
await page.dispatchEvent('#mine-lake-level', 'change');
try { await page.waitForSelector('#mine-lake-info', { timeout: 120000 }); }
catch { problems.push('no lake info after setting a level'); }
const lakeInfo = (await page.textContent('#mine-lake-info')) || '';
console.log('lake: ' + lakeInfo.trim());
const lakeM3 = Number((lakeInfo.match(/= ([\d,]+) m3/) || [])[1]?.replace(/,/g, ''));
if (!(lakeM3 > 0)) problems.push('the lake holds no water at level 6: ' + lakeInfo);
await page.evaluate(async () => { const m = await import('./js/dig.js'); m.setCamera(-6, -9, 22, 0.9, -0.5); });
await page.waitForTimeout(500);
if (shot) await page.screenshot({ path: shot.replace(/\.png$/, '-lake.png') });
await page.fill('#mine-lake-level', '0');
await page.dispatchEvent('#mine-lake-level', 'change');
// section view: an exact cut through the mine; the strata areas must add up to the cap area, and cutting is disabled while it is on
await page.check('#mine-section');
await page.waitForSelector('#mine-section-table', { timeout: 180000 });
const rows = await page.$$eval('#mine-section-table tr', trs => trs.map(t => [...t.children].map(c => c.textContent.trim())));
const num = t => Number(t.replace(/[^0-9]/g, ''));
const bands = rows.slice(0, 6).map(r => num(r[1])), total = num(rows[6][1].split('(')[0]);
console.log('section rows: ' + JSON.stringify(rows));
if (!(total > 0) || Math.abs(bands.reduce((a, b) => a + b, 0) - total) > 6) problems.push(`strata areas ${bands} do not add up to ${total}`);
await page.waitForTimeout(800);
if (shot) await page.screenshot({ path: shot });
// the Hambach-inspired scenario: real proportions (1 unit = 25 m), four benches of 37.5 m, nothing failed
await page.click('#mine-hambach');
try { await page.waitForFunction(() => /Hambach-inspired pit: 4 benches/.test(document.querySelector('#dig-headline').textContent), null, { timeout: 180000 }); }
catch { problems.push('the Hambach scenario was not loaded: ' + (await page.textContent('#dig-headline')).trim()); }
console.log((await page.textContent('#dig-headline')).trim());
if (!/1 unit = 25 m/.test(await page.textContent('#dig-status'))) problems.push('the status does not show the 25 m scale');
if (Number(await page.getAttribute('#dig-headline', 'data-failed')) !== 0) problems.push('failures in the Hambach scenario');
await page.waitForTimeout(800);
if (shot) await page.screenshot({ path: shot.replace(/\.png$/, '-hambach.png') });
// path mode: mark two points on the last floor of the Hambach pit seen from above, the planner finds a route, Execute digs it away pass by pass
await page.evaluate(async () => { const m = await import('./js/dig.js'); m.setCamera(16, 15, 48, 0, -Math.PI / 2 + 0.02); });
await page.waitForTimeout(500);
await page.selectOption('#mine-mode', 'path');
// the clicks must land on the last floor (z 3.5): check the pick before clicking, and wait for the first mark to be taken before the second click (a click during a dig is ignored)
async function markAt(fx, fy, label) {
    const info = await page.evaluate(async ([a, b]) => { const m = await import('./js/dig.js'); return m.pickInfo(a, b); }, [fx, fy]);
    if (!info || Math.abs(info[2] - 3.5) > 0.2) { problems.push(`${label}: the pick is not on the last floor (z ${info ? info[2] : 'none'})`); return false; }
    await click(fx, fy, label, false);
    return true;
}
// the click points come from the pit's geometry: scan the screen, keep the picks on the last floor (z 3.5), and mark two points a quarter of its width either side of its centre
const floor = await page.evaluate(async () => {
    const m = await import('./js/dig.js');
    const pts = [];
    for (let j = 1; j < 100; ++j) for (let i = 1; i < 100; ++i) {
        const p = m.pickInfo(i / 100, j / 100);
        if (p && Math.abs(p[2] - 3.5) < 0.2) pts.push([i / 100, j / 100, p[0], p[1]]);
    }
    return pts;
});
if (floor.length < 20) problems.push(`the last floor is hardly visible from above (${floor.length} picks)`);
const fxs = floor.map(q => q[0]), fys = floor.map(q => q[1]);
const midX = (Math.min(...fxs) + Math.max(...fxs)) / 2, midY = (Math.min(...fys) + Math.max(...fys)) / 2, quarter = (Math.max(...fxs) - Math.min(...fxs)) / 4;
console.log(`last floor: ${floor.length} picks, screen centre ${midX.toFixed(2)}, ${midY.toFixed(2)}, half distance of the two marks ${quarter.toFixed(3)}`);
const okFirst = await markAt(midX - quarter, midY, 'first path point');
try { await page.waitForFunction(() => /1 point marked/.test(document.querySelector('#mine-path-info')?.textContent || ''), null, { timeout: 60000 }); }
catch { problems.push('the first path point was not taken: ' + (await page.textContent('#mine-path-info'))); }
await markAt(midX + quarter, midY, 'second path point');
try { await page.waitForFunction(() => /passes/.test(document.querySelector('#mine-path-info')?.textContent || ''), null, { timeout: 120000 }); }
catch { problems.push('no route was planned: ' + (await page.textContent('#mine-path-info'))); }
const cutsBeforePath = Number(await page.getAttribute('#dig-headline', 'data-cuts'));
if (await page.isEnabled('#mine-path-execute')) {
    await page.click('#mine-path-execute');
    try { await page.waitForFunction(() => /path (done|stopped|failed)/.test(document.querySelector('#dig-headline').textContent), null, { timeout: 600000 }); }
    catch { problems.push('the path run did not finish'); }
    if (!/path done/.test(await page.textContent('#dig-headline'))) problems.push('the path run: ' + (await page.textContent('#dig-headline')).trim());
    if (!(Number(await page.getAttribute('#dig-headline', 'data-cuts')) > cutsBeforePath)) problems.push('the path run dug nothing');
    if (Number(await page.getAttribute('#dig-headline', 'data-failed')) !== 0) problems.push('failures in the path run');
} else problems.push('Execute is disabled after marking two points');
if (shot) await page.screenshot({ path: shot.replace(/\.png$/, '-path.png') });

// real terrain (local only): the e2e server runs on localhost, so the option is offered; a procedural XYZ grid (a hill with a pit, 1000 m, 25 m cells; no real data) is chosen as a file
if (await page.$('#mine-terrain-file')) {
    const n = 41, cell = 25, lines = [];
    for (let j = 0; j < n; ++j) for (let i = 0; i < n; ++i) {
        const x = (i - 20) / 20, y = (j - 20) / 20;
        const z = 100 + 120 * (1 - x * x) * (1 - y * y) - 90 * Math.max(0, 1 - 6 * ((x - 0.1) ** 2 + y * y));
        lines.push(`${350000 + i * cell} ${5640000 + j * cell} ${z.toFixed(3)}`);
    }
    await page.setInputFiles('#mine-terrain-file', { name: 'synthetic.xyz', mimeType: 'text/plain', buffer: Buffer.from(lines.join('\n') + '\n') });
    try { await page.waitForFunction(() => /41 x 41 nodes/.test(document.querySelector('#mine-terrain-info')?.textContent || ''), null, { timeout: 60000 }); }
    catch { problems.push('the terrain file was not read: ' + (await page.textContent('#mine-terrain-info'))); }
    await page.click('#mine-terrain-build');
    try { await page.waitForFunction(() => /elevations/.test(document.querySelector('#mine-terrain-info')?.textContent || ''), null, { timeout: 600000 }); }
    catch { problems.push('the terrain mine was not built: ' + (await page.textContent('#mine-terrain-info'))); }
    if (Number(await page.getAttribute('#dig-headline', 'data-failed')) !== 0) problems.push('failures in the terrain mine');
    if (shot) await page.screenshot({ path: shot.replace(/\.png$/, '-terrain.png') });
} else problems.push('the terrain option is not offered on localhost');

await browser.close();
server.close();
if (problems.length) { console.error('FAIL: ' + problems.join('; ')); process.exit(1); }
console.log('OK');
