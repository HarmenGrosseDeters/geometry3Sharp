// Runs the dig spike (Demos/DigSpike.cs, case demo "dig") in headless Chromium on a published Blazor build and prints one line per case.
//
//   node demos/G3Demos/e2e/dig-spike.mjs <publish>/wwwroot <three package dir> '<json params>' [...]
//
// <three package dir> is the unpacked `npm pack three@0.170.0` (as for smoke.mjs). Uses the pre-installed Playwright + Chromium.
import { createServer } from 'node:http';
import { readFile } from 'node:fs/promises';
import { extname, join, normalize } from 'node:path';
import { createRequire } from 'node:module';

const require = createRequire(import.meta.url);
const { chromium } = require('playwright');
const [root, threeDir, ...cases] = process.argv.slice(2);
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
const page = await browser.newPage();
await page.route('https://cdn.jsdelivr.net/npm/three@0.170.0/**', async route => {
    const rel = new URL(route.request().url()).pathname.replace('/npm/three@0.170.0/', '');
    route.fulfill({ body: await readFile(join(threeDir, rel)), contentType: 'text/javascript', headers: { 'access-control-allow-origin': '*' } });
});
await page.goto(`http://localhost:${server.address().port}/`);
await page.waitForFunction(() => document.querySelector('#headline')?.dataset.state === 'done', null, { timeout: 120000 });
for (const c of cases) {
    const line = await page.evaluate(j => DotNet.invokeMethod('G3Demos', 'RunCase', j.startsWith('chunks:') ? 'dig-chunks' : 'dig', j.replace(/^chunks:/, '')), c);
    console.log(line);
}
await browser.close();
server.close();
