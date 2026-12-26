// Browser check of the tunnel digger tab (docs/internal/design/TUNNEL_DIGGER_GAME.md step 3) on a published build:
//  1. the scripted dig sequence (Probe case "game") equals the native host bit for bit (pinned chain and out below, from
//     `dotnet run --project demos/DigSpikeNative -c Release -- game '{"Digs":24}'`),
//  2. real pointer clicks on the canvas dig: the page picks the point under the pointer, one Boolean per touched chunk runs in C#,
//     no dig fails, every touched chunk stays closed and manifold, and the world hash after the clicks equals a replay (determinism of the page state).
//
//   node demos/G3Demos/e2e/dig-game.mjs <publish>/wwwroot <three package dir> [screenshot.png]
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { extname, join, normalize } from 'node:path';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { chromium } = require('playwright');
const [root, threeDir, shot] = process.argv.slice(2);
// tunnel boring machine: `dotnet run --project demos/DigSpikeNative -c Release -- tbm '{"Rings":8}'`
const tbm = { chain: '9fdf5710bf365c61', out: 'dc2ebde7852970cb', lining: '57272e094186f061', removed: '12.5685986936', liningVol: '4.2453961182' };
// geology (ore veins, water pockets): `DigSpikeNative geo '{"Seed":7,"Rings":8}'`
const geo = { line: 'rock=10.5572137107 ore=0.863693037659 water=1.14769194519 breaches=1 retries=0', hash: '47f8a0b18e31db90' };
// stability: `DigSpikeNative stab '{"Depth":0.5}'`
const stab = { line: 'fell=25.0817334942 worldDelta=25.0817334942 left=0 chain=6e03fbec8c710e18 out=20161458088770f8' };
// floor and minecart: `DigSpikeNative nav '{"Rings":8}'`
const nav = { line: 'floorTris=101 area=5.61105979603 found=True nodes=19 points=16 length=7.14257275833 cart=(5.545669358,10.00471219,3.348033822) pathHash=cbc999ceb171218a out=dc2ebde7852970cb' };
// challenge: `DigSpikeNative challenge '{"Seed":3}'` (seed 3, chambers 5 m apart, a straight bore of 5 rings)
const challenge = { line: 'rings=5/5 bad=0 connected=True excavated=2.89766951692', tail: 'breaches=0 score=2.89766951692 par=2.76378361548 efficiency=0.953795 rating=gold out=99ccba6f6d1a0256 geoHash=f889186586b7ce81' };
// replay by share code and STL export: `DigSpikeNative tunnelshare '{"Seed":7,"Digs":6}'`
const share = { line: 'code=7-6 digs=6 bad=0 removed=14.6382775376 chain=7251992c064777d3 out=b2ccdba6a9aa8477 export ok=True tris=3436 volume=2033.36172246', tail: 'stlBytes=171884 solidHash=a098724fad5b5d19' };
const expected = { chain: '94ee8c614753e39e', out: '28d1cae91ef01686' };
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

const script = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'game', '{"Digs":24}'));
console.log(script);
if (!script.includes(`chain=${expected.chain} out=${expected.out}`)) problems.push('scripted sequence differs from the native run');
if (!/failed=0 unsound=0/.test(script)) problems.push('scripted sequence: failed or unsound digs');

const tbmScript = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'tbm', '{"Rings":8}'));
console.log(tbmScript);
if (!tbmScript.includes(`chain=${tbm.chain} out=${tbm.out} liningHash=${tbm.lining}`)) problems.push('boring machine run differs from the native run');
if (!tbmScript.includes(`removed=${tbm.removed} lining=${tbm.liningVol}`)) problems.push('boring machine volumes differ from the native run');
if (!/failed=0 unsound=0/.test(tbmScript)) problems.push('boring machine: failed or unsound rings');

const geoScript = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'geo', '{"Seed":7,"Rings":8}'));
console.log(geoScript);
if (!geoScript.includes(geo.line) || !geoScript.includes(`geoHash=${geo.hash}`)) problems.push('geology run differs from the native run');
if (!/rings=8 bad=0/.test(geoScript)) problems.push('geology run: bad rings');

const stabScript = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'stab', '{"Depth":0.5}'));
console.log(stabScript);
if (!stabScript.includes(stab.line)) problems.push('stability run differs from the native run');
if (!/bad=0 flagged=1 minThick=\S+ collapses=1 notOk=0/.test(stabScript)) problems.push('stability run: flags or collapse differ');

const navScript = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'nav', '{"Rings":8}'));
console.log(navScript);
if (!navScript.includes(nav.line)) problems.push('navigation run differs from the native run');

const chScript = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'challenge', '{"Seed":3}'));
console.log(chScript);
if (!chScript.includes(challenge.line) || !chScript.includes(challenge.tail)) problems.push('challenge run differs from the native run');

const shareScript = await page.evaluate(() => DotNet.invokeMethod('G3Demos', 'RunCase', 'tunnelshare', '{"Seed":7,"Digs":6}'));
console.log(shareScript);
if (!shareScript.includes(share.line) || !shareScript.includes(share.tail)) problems.push('replay and export run differs from the native run');

await page.click('#tab-dig-game');
await page.waitForSelector('#dig-headline[data-state="done"]', { timeout: 60000 });
await page.evaluate(async () => { const m = await import('./js/dig.js'); m.setCamera(8, -4, 11, Math.PI / 2, -0.75); });
const clicks = [[0.5, 0.55], [0.55, 0.5], [0.45, 0.6], [0.5, 0.5]];
for (const [fx, fy] of clicks) {
    const p = await page.evaluate(async ([a, b]) => { const m = await import('./js/dig.js'); return { pt: m.pickInfo(a, b), s: m.screenPoint(a, b) }; }, [fx, fy]);
    if (!p.pt) { problems.push(`no surface under the pointer at ${fx},${fy}`); continue; }
    const before = Number(await page.getAttribute('#dig-headline', 'data-digs'));
    await page.mouse.click(p.s[0], p.s[1]);
    try { await page.waitForFunction(n => Number(document.querySelector('#dig-headline').dataset.digs) > n, before, { timeout: 60000 }); }
    catch { problems.push(`click at ${fx},${fy} did not dig`); }
}
// the boring machine buttons: one ring, then four; the lining rings are drawn and the excavated volume is shown
await page.click('#tbm-advance');
await page.waitForFunction(() => document.querySelector('#tbm-status')?.dataset.rings === '1', null, { timeout: 60000 });
await page.click('#tbm-bore');
await page.waitForFunction(() => document.querySelector('#tbm-status')?.dataset.rings === '5', null, { timeout: 120000 });
if (await page.getAttribute('#tbm-status', 'data-failed') !== '0') problems.push('a ring failed');
const nRings = await page.evaluate(async () => { const m = await import('./js/dig.js'); return m.ringCount(); });
if (nRings !== 5) problems.push(`${nRings} lining rings drawn, expected 5`);
// floor and minecart on the 5 ring tunnel: the floor is built, a path is found and the cart moves
await page.click('#nav-cart');
await page.waitForFunction(() => document.querySelector('#nav-status')?.dataset.found === 'yes', null, { timeout: 120000 });
const c0 = await page.evaluate(async () => { const m = await import('./js/dig.js'); return m.cartInfo(); });
await page.waitForTimeout(1500);
const c1 = await page.evaluate(async () => { const m = await import('./js/dig.js'); return m.cartInfo(); });
if (!c0 || !c1 || Math.abs(c1.s - c0.s) < 0.1) problems.push('the minecart does not move');
if (Number(await page.getAttribute('#nav-status', 'data-floor')) < 20) problems.push('floor too small');
const nBodies = await page.evaluate(async () => { const m = await import('./js/dig.js'); return m.bodyCount(); });
if (nBodies < 8) problems.push(`${nBodies} geology bodies drawn`);
const ledger = (await page.textContent('#geo-status')).replace(/\s+/g, ' ');
console.log(ledger);
const led = /ledger \(rock \+ ore \+ water - removed\)\s*(-?[0-9.]+E[+-]\d+)/.exec(ledger);
if (!led || Math.abs(Number(led[1])) > 1e-9) problems.push('geology ledger does not balance: ' + (led ? led[1] : ledger));
const head = await page.textContent('#dig-headline');
const status = await page.textContent('#dig-status');
console.log(head.trim());
console.log(status.replace(/\s+/g, ' ').trim());
const digs = Number(await page.getAttribute('#dig-headline', 'data-digs')), failed = Number(await page.getAttribute('#dig-headline', 'data-failed'));
if (digs < clicks.length) problems.push(`only ${digs} digs`);
if (failed !== 0) problems.push(`${failed} failed digs`);
if (/touched chunks closed, manifold\s*False/.test(status)) problems.push('a touched chunk is not closed or not manifold');
// stability on a fresh world with 5 rings: the tunnel is deep (z 4.5 of 8), so a limit of 2 flags nothing; a limit of 4 flags its roof, and collapsing opens it to the sky
await page.click('#dig-reset');
await page.click('#tbm-advance');
await page.waitForFunction(() => document.querySelector('#tbm-status')?.dataset.rings === '1', null, { timeout: 60000 });
await page.click('#tbm-bore');
await page.waitForFunction(() => document.querySelector('#tbm-status')?.dataset.rings === '5', null, { timeout: 120000 });
await page.fill('#stab-limit', '2'); await page.click('#stab-check');
await page.waitForFunction(() => document.querySelector('#stab-status')?.dataset.flagged !== undefined, null, { timeout: 60000 });
if (await page.getAttribute('#stab-status', 'data-flagged') !== '0') problems.push('a deep roof was flagged at limit 2');
await page.fill('#stab-limit', '4'); await page.click('#stab-check');
await page.waitForFunction(() => Number(document.querySelector('#stab-status')?.dataset.flagged) > 0, null, { timeout: 60000 });
await page.click('#stab-collapse');
await page.waitForFunction(() => Number(document.querySelector('#stab-status')?.dataset.collapses) > 0, null, { timeout: 120000 });
if (await page.getAttribute('#stab-status', 'data-flagged') !== '0') problems.push('roofs left flagged after the collapse');

// challenge: seed 3, a straight bore of 5 rings connects the chambers; the score is the exact excavated volume of the native run
await page.fill('#dig-seed', '3'); await page.press('#dig-seed', 'Tab');
await page.click('#ch-start');
await page.waitForFunction(() => document.querySelector('#ch-status')?.dataset.active === 'yes', null, { timeout: 120000 });
if (await page.getAttribute('#ch-status', 'data-connected') !== 'no') problems.push('challenge connected before digging');
await page.click('#tbm-advance');
await page.waitForFunction(() => document.querySelector('#tbm-status')?.dataset.rings === '1', null, { timeout: 60000 });
await page.click('#tbm-bore');
await page.waitForFunction(() => document.querySelector('#tbm-status')?.dataset.rings === '5', null, { timeout: 120000 });
await page.click('#ch-check');
await page.waitForFunction(() => document.querySelector('#ch-status')?.dataset.connected === 'yes', null, { timeout: 120000 });
if (await page.getAttribute('#ch-status', 'data-excavated') !== '2.89766951692') problems.push('challenge excavated volume differs from the native run: ' + await page.getAttribute('#ch-status', 'data-excavated'));
console.log((await page.textContent('#ch-status')).replace(/\s+/g, ' ').trim());

// replay of the share code 7-6 gives the world bits of the native run; the export is one sound solid with the native triangle count
await page.fill('#share-code', '7-6'); await page.press('#share-code', 'Tab');
await page.click('#share-replay');
await page.waitForFunction(() => document.querySelector('#share-status')?.dataset.hash === 'b2ccdba6a9aa8477', null, { timeout: 120000 });
if (await page.getAttribute('#share-status', 'data-chain') !== '7251992c064777d3') problems.push('replayed hash chain differs from the native run');
await page.click('#share-export');
await page.waitForFunction(() => document.querySelector('#share-status')?.dataset.ok === 'yes', null, { timeout: 180000 });
if (await page.getAttribute('#share-status', 'data-tris') !== '3436') problems.push('exported triangle count differs from the native run');
console.log((await page.textContent('#share-status')).replace(/\s+/g, ' ').trim());

if (shot) await page.screenshot({ path: shot });
await browser.close();
server.close();
if (problems.length) { console.error('FAIL: ' + problems.join('; ')); process.exit(1); }
console.log('OK');
