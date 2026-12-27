// Headless browser check of the published demos: loads the page, runs one operation per demo, tests client-side
// mesh upload, saves a screenshot per demo and fails on any console error, page error or failed request.
//
//   node demos/G3Demos/e2e/smoke.mjs <publish>/wwwroot <three package dir> <screenshot dir> [cases.json filter out.txt]
//
// <three package dir> is the unpacked `npm pack three@0.170.0` (the folder with build/ and examples/): the CDN URLs of
// the import map are served from it, so the check needs no network. Uses the pre-installed Playwright + Chromium.
import { createServer } from 'node:http';
import { readFile, mkdir } from 'node:fs/promises';
import { extname, join, normalize } from 'node:path';
import { createRequire } from 'node:module';
import { probeFailed, caseProblems } from './probe-result.mjs';

const require = createRequire(import.meta.url);
const { chromium } = require('playwright');

const [root, threeDir, shotDir, casesFile, caseFilter, caseOut] = process.argv.slice(2);
if (!root || !threeDir || !shotDir) {
    console.error('usage: node smoke.mjs <wwwroot> <three package dir> <screenshot dir>');
    process.exit(2);
}
const types = { '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.css': 'text/css',
    '.json': 'application/json', '.wasm': 'application/wasm', '.dll': 'application/octet-stream', '.dat': 'application/octet-stream',
    '.pdb': 'application/octet-stream', '.webcil': 'application/octet-stream' };
const server = createServer(async (req, res) => {
    const path = normalize(decodeURIComponent(new URL(req.url, 'http://x').pathname)).replace(/^(\.\.[/\\])+/, '');
    try {
        const file = join(root, (path.endsWith('/') || path.endsWith('\\')) ? path + 'index.html' : path);
        const body = await readFile(file);
        res.writeHead(200, { 'content-type': types[extname(file)] || 'application/octet-stream' });
        res.end(body);
    } catch {
        res.writeHead(404); res.end();
    }
}).listen(0);
const port = server.address().port;
await mkdir(shotDir, { recursive: true });

const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 860 }, deviceScaleFactor: 1 });
const problems = [];
const log = [];
page.on('console', m => { log.push(m.type() + ': ' + m.text()); if (m.type() === 'error') problems.push('console: ' + m.text()); });
page.on('pageerror', e => problems.push('pageerror: ' + e.message));
page.on('requestfailed', r => problems.push('requestfailed: ' + r.url()));
await page.route('https://cdn.jsdelivr.net/npm/three@0.170.0/**', async route => {
    const rel = new URL(route.request().url()).pathname.replace('/npm/three@0.170.0/', '');
    route.fulfill({ body: await readFile(join(threeDir, rel)), contentType: 'text/javascript', headers: { 'access-control-allow-origin': '*' } });
});

async function waitDone(label) {
    try {
        await page.waitForFunction(() => document.querySelector('#headline')?.dataset.state === 'done', null, { timeout: 60000 });
    } catch (e) {
        await page.screenshot({ path: join(shotDir, 'timeout.png') });
        console.error(`timeout waiting for ${label}\n` + log.slice(-30).join('\n') + '\n' + problems.join('\n'));
        process.exit(1);
    }
}

const allTabs = ['boolean', 'repair', 'remesh', 'wrap', 'contour', 'quad', 'geodesic', 'tet', 'analysis', 'uv', 'mesh2d', 'terrain', 'deform', 'tolerance-band', 'terrain-offset', 'certified-remesh', 'sweep', 'decomp', 'cutoffset', 'hex', 'holefill'];

await page.goto(`http://localhost:${port}/`);
await waitDone('boolean (initial)');
for (const tab of allTabs) {
    if (await page.locator(`#tab-${tab}`).count() !== 1) {
        problems.push(`missing demo tab: ${tab}`);
        continue;
    }
    if (tab !== 'boolean') {
        await page.click(`#tab-${tab}`);
        await waitDone(tab);
    }
    const started = Date.now();
    await page.click('#run');
    await page.waitForTimeout(100);
    await waitDone(tab + ' (run)');
    const elapsed = Date.now() - started;
    if (['tolerance-band', 'terrain-offset', 'certified-remesh', 'sweep', 'decomp', 'cutoffset', 'hex', 'holefill'].includes(tab) && elapsed > 5000)
        problems.push(`${tab}: operation took ${elapsed} ms (limit 5000 ms)`);
    await page.waitForTimeout(300);
    const headline = await page.textContent('#headline');
    const cls = await page.getAttribute('#headline', 'class');
    console.log(`${tab}: ${headline.trim()} [${cls}]`);
    if (cls && cls.includes('bad'))
        problems.push(`${tab} headline bad: ${headline.trim()}`);
    if (tab === 'decomp') {
        // the headline and the table report the same (relative) concavity
        const value = /max concavity (\S+)/.exec(headline)?.[1];
        const status = await page.textContent('#status');
        if (!value || !status.includes(`(relative to model size)${value}`))
            problems.push(`decomp: the headline concavity ${value} is not the relative value of the table`);
    }
    await page.screenshot({ path: join(shotDir, `${tab}.png`) });
}

// Exercise each new slider and check that its value reached the operation's status output.
for (const [tab, input, value] of [
    ['tolerance-band', 'tolerance-band-value', '0.04'],
    ['terrain-offset', 'terrain-offset-value', '0.25'],
    ['certified-remesh', 'certified-remesh-value', '0.25'],
    ['sweep', 'sweep-value', '0.12'],
    ['decomp', 'decomp-value', '0.12'],
    ['cutoffset', 'cutoffset-value', '0.4'],
    ['hex', 'hex-value', '0.5'],
    ['holefill', 'holefill-value', '0.15']
]) {
    if (await page.locator(`#tab-${tab}`).count() !== 1) continue;
    await page.click(`#tab-${tab}`);
    await waitDone(tab + ' (slider prep)');
    await page.locator(`#${input}`).fill(value);
    await page.locator(`#${input}`).dispatchEvent('change');
    try {
        await page.waitForFunction(v => document.querySelector('#headline')?.dataset.state === 'done'
            && document.querySelector('#status')?.textContent.includes(v), value, { timeout: 5000 });
        if ((await page.getAttribute('#headline', 'class'))?.includes('bad'))
            problems.push(`${tab}: changed value ${value} produced a bad result`);
    } catch {
        problems.push(`${tab}: changed value ${value} did not reach the status within 5 s`);
    }
}

// The hex grids and the hole-fill surfaces (with every filler on the first surface) run: no bad result, 5 s limit.
for (const [tab, selects] of [['hex', [0]], ['holefill', [0, 1]]]) {
    if (await page.locator(`#tab-${tab}`).count() !== 1) continue;
    await page.click(`#tab-${tab}`);
    await waitDone(tab + ' (scenes prep)');
    for (const si of selects) {
        const sel = page.locator('aside.params select').nth(si);
        for (const v of await sel.locator('option').evaluateAll(o => o.map(x => x.value))) {
            const t0 = Date.now();
            await sel.selectOption(v);
            await page.waitForTimeout(100);
            await waitDone(`${tab} ${v}`);
            const cls = (await page.getAttribute('#headline', 'class')) || '';
            if (cls.includes('bad')) problems.push(`${tab} ${v}: bad result: ${(await page.textContent('#headline'))?.trim()}`);
            if (Date.now() - t0 > 5000) problems.push(`${tab} ${v}: took ${Date.now() - t0} ms (limit 5000 ms)`);
        }
    }
}

// Every scene of the three newer tabs runs (no bad result, 5 s limit); the limit scene of the remesher may be uncertified (warn, not bad).
const cubeObj = Buffer.from(
    'v -1 -1 -1\nv 1 -1 -1\nv 1 1 -1\nv -1 1 -1\nv -1 -1 1\nv 1 -1 1\nv 1 1 1\nv -1 1 1\n' +
    'f 1 3 2\nf 1 4 3\nf 5 6 7\nf 5 7 8\nf 1 2 6\nf 1 6 5\nf 2 3 7\nf 2 7 6\nf 3 4 8\nf 3 8 7\nf 4 1 5\nf 4 5 8\n', 'utf8');
for (const tab of ['tolerance-band', 'terrain-offset', 'certified-remesh', 'sweep', 'decomp', 'cutoffset']) {
    if (await page.locator(`#tab-${tab}`).count() !== 1) continue;
    await page.click(`#tab-${tab}`);
    await waitDone(tab + ' (scenes prep)');
    const scene = page.locator('aside.params select').first();
    const values = await scene.locator('option').evaluateAll(o => o.map(x => x.value));
    if (values.length < 4) problems.push(`${tab}: only ${values.length} scenes`);
    for (const v of values) {
        const t0 = Date.now();
        await scene.selectOption(v);
        await page.waitForTimeout(100);
        await waitDone(`${tab} scene ${v}`);
        const cls = (await page.getAttribute('#headline', 'class')) || '';
        if (cls.includes('bad')) problems.push(`${tab} scene ${v}: bad result: ${(await page.textContent('#headline'))?.trim()}`);
        if (tab === 'certified-remesh') {
            // the wedge is the deliberate limit case (not certified: warn); every other scene must be certified (good)
            if (v === 'wedge' && !cls.includes('warn')) problems.push(`${tab} scene wedge: expected the not-certified warning, got: ${cls}`);
            if (v !== 'wedge' && !cls.includes('good')) problems.push(`${tab} scene ${v}: expected a certified result, got: ${cls}`);
        }
        if (Date.now() - t0 > 5000) problems.push(`${tab} scene ${v}: took ${Date.now() - t0} ms (limit 5000 ms)`);
    }
    await page.setInputFiles('#mesh-upload', { name: 'cube.obj', mimeType: 'text/plain', buffer: cubeObj });
    await page.waitForTimeout(200);
    if (!(await scene.locator('option').evaluateAll(o => o.some(x => x.value === 'uploaded'))))
        problems.push(`${tab}: uploaded mesh is not offered as an input`);
    else {
        await scene.selectOption('uploaded');
        await page.waitForTimeout(100);
        const tu = Date.now();
        await waitDone(`${tab} uploaded cube`);
        if (Date.now() - tu > 5000) problems.push(`${tab} uploaded cube: took ${Date.now() - tu} ms (limit 5000 ms)`);
        const cls = (await page.getAttribute('#headline', 'class')) || '';
        if (cls.includes('bad')) problems.push(`${tab} uploaded cube: bad result: ${(await page.textContent('#headline'))?.trim()}`);
    }
}

// Uploads beyond what the exact tools can do in the browser say so: a torus of 9216 triangles
{
    const nu = 96, nv = 48, lines = [];
    for (let i = 0; i < nu; i++) for (let j = 0; j < nv; j++) {
        const u = 2 * Math.PI * i / nu, v = 2 * Math.PI * j / nv, r = 1 + 0.35 * Math.cos(v);
        lines.push(`v ${r * Math.cos(u)} ${r * Math.sin(u)} ${0.35 * Math.sin(v)}`);
    }
    const id = (i, j) => (i % nu) * nv + (j % nv) + 1;
    for (let i = 0; i < nu; i++) for (let j = 0; j < nv; j++)
        lines.push(`f ${id(i, j)} ${id(i + 1, j)} ${id(i + 1, j + 1)}`, `f ${id(i, j)} ${id(i + 1, j + 1)} ${id(i, j + 1)}`);
    const torus = { name: 'torus.obj', mimeType: 'text/plain', buffer: Buffer.from(lines.join('\n') + '\n', 'utf8') };
    await page.click('#tab-sweep');
    await waitDone('sweep (large upload)');
    await page.setInputFiles('#mesh-upload', torus);
    await page.waitForFunction(() => document.querySelector('#headline')?.textContent.includes('too large')
            && document.querySelector('#headline').classList.contains('warn'), null, { timeout: 30000 })
        .catch(() => problems.push('sweep: a too large upload is not a warning that says so'));
    // a ring-shaped cut section gets a clean cap
    await page.click('#tab-cutoffset');
    await waitDone('cutoffset (torus upload)');
    await page.setInputFiles('#mesh-upload', torus);
    // two loops per half tell this result from the cached one of the cube upload
    await page.waitForFunction(() => document.querySelector('#headline')?.dataset.state === 'done'
            && document.querySelector('#status')?.textContent.includes('cut loops (lower / upper)2 / 2')
            && document.querySelector('#headline').textContent.includes('both halves closed and clean'), null, { timeout: 30000 })
        .catch(async () => problems.push('cutoffset: the cut of a torus is not clean: ' + await page.textContent('#headline')));
    await page.click('#tab-decomp');
    await waitDone('decomp (large upload)');
    const before = await page.textContent('#headline');
    // a run blocks the page or changes the headline; neither may happen
    const notRun = async when => {
        await page.waitForTimeout(1000);
        const ok = await page.waitForFunction(h => document.querySelector('#headline')?.dataset.state === 'done'
            && document.querySelector('#headline').textContent === h, before, { timeout: 2000 }).then(() => true, () => false);
        if (ok) return true;
        // the page is now blocked by that run, so report and stop here
        console.error(`FAILED:\n${problems.join('\n')}\ndecomp: a slow upload ran without the Run button (${when})`);
        process.exit(1);
    };
    await page.setInputFiles('#mesh-upload', torus);
    await page.locator('.upload-info.warn', { hasText: 'click Run when ready' }).waitFor({ timeout: 10000 })
        .catch(() => problems.push('decomp: no warning for a slow upload'));
    await notRun('upload');
    await page.locator('#decomp-merge').uncheck();
    await notRun('control change');
    await page.locator('#decomp-merge').check();
    // clearing the upload goes back to a built-in shape and runs it
    await page.click('.upload-head .link-btn');
    await waitDone('decomp (cleared upload)');
    const cleared = await page.textContent('#headline');
    if (!cleared.includes('convex pieces')) problems.push('decomp: no result after clearing the upload: ' + cleared);
    // the merge checkbox reaches the library: the flange at concavity 0.08 stays in more pieces without the pass
    await page.locator('aside.params select').first().selectOption('flange');
    await waitDone('decomp flange');
    await page.locator('#decomp-value').fill('0.08');
    await page.locator('#decomp-value').dispatchEvent('change');
    await page.waitForTimeout(100);
    await waitDone('decomp flange 0.08');
    const merged = await page.textContent('#headline');
    await page.locator('#decomp-merge').uncheck();
    await page.waitForFunction(h => document.querySelector('#headline')?.dataset.state === 'done'
            && document.querySelector('#headline').textContent !== h, merged, { timeout: 10000 })
        .catch(() => problems.push('decomp: unticking the merge pass changes nothing'));
    await page.locator('#decomp-merge').check();
    await waitDone('decomp (merge on)');
}

// The gear cut keeps closed halves at a section where the planar filler alone fails
await page.click('#tab-cutoffset');
await waitDone('cutoffset (gear)');
await page.locator('aside.params select').first().selectOption('cut-gear');
await waitDone('cutoffset gear');
await page.locator('#cutoffset-value').fill('0.6');
await page.locator('#cutoffset-value').dispatchEvent('change');
await page.waitForFunction(() => document.querySelector('#headline')?.dataset.state === 'done'
    && document.querySelector('#status')?.textContent.includes('(0.6 of the height)'), null, { timeout: 30000 })
    .catch(() => problems.push('cutoffset gear: value 0.6 did not reach the status'));
if ((await page.getAttribute('#headline', 'class'))?.includes('bad'))
    problems.push('cutoffset gear at 0.6: ' + await page.textContent('#headline'));

// Verify client-side mesh upload with a tiny synthetic OBJ tetrahedron on the Analysis tab
await page.click('#tab-analysis');
await waitDone('analysis (upload prep)');
const tetraObj = Buffer.from(
    'v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n' +
    'f 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n', 'utf8');
await page.setInputFiles('#mesh-upload', { name: 'tetra.obj', mimeType: 'text/plain', buffer: tetraObj });
await page.waitForTimeout(200);
await waitDone('analysis (uploaded tetra.obj)');
const uploadSummary = await page.textContent('.upload-info');
const uploadCls = await page.getAttribute('#headline', 'class');
console.log(`upload: ${uploadSummary?.trim()} [${uploadCls}]`);
if (!uploadSummary || !uploadSummary.includes('tetra.obj'))
    problems.push('upload did not display tetra.obj summary: ' + uploadSummary);
if (uploadCls && uploadCls.includes('bad'))
    problems.push('upload analysis headline bad: ' + (await page.textContent('#headline'))?.trim());

if (casesFile) {
    const { writeFile } = await import('node:fs/promises');
    const cases = JSON.parse(await readFile(casesFile, 'utf8')).filter(c => new RegExp(caseFilter || '').test(c.name));
    const lines = [];
    for (const c of cases) {
        const line = await page.evaluate(([d, j]) => DotNet.invokeMethod('G3Demos', 'RunCase', d, j), [c.demo, JSON.stringify(c.p)]);
        problems.push(...caseProblems(c, line));
        lines.push(`${c.name} ${line}`);
        console.log(`${c.name} ${line.slice(0, 160)}`);
    }
    await writeFile(caseOut, lines.join('\n') + '\n');
}
await browser.close();
server.close();
if (problems.length) {
    console.error('FAILED:\n' + problems.join('\n'));
    process.exit(1);
}
console.log('OK: no console errors');
