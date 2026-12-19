// Renders a render.html view to PNG with headless Chromium (serve.mjs must be running).
// Usage: node shoot.mjs out.png "view=street&seed=7" [width] [height]
// Playwright is not a dependency of this folder: set PLAYWRIGHT_MODULE to the
// path of an installed playwright package, or install one where Node finds it.
import { createRequire } from 'node:module';
const require = createRequire(import.meta.url);
const { chromium } = require(process.env.PLAYWRIGHT_MODULE || 'playwright');

const [out, query, w = '1600', h = '900'] = process.argv.slice(2);
const port = Number(process.env.PORT || 8765);
// SwiftShader keeps WebGL available on machines without a GPU.
const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
const page = await browser.newPage({ viewport: { width: Number(w), height: Number(h) }, deviceScaleFactor: 1 });
const logs = [];
page.on('console', m => logs.push(`[${m.type()}] ${m.text()}`));
page.on('pageerror', e => logs.push(`[pageerror] ${e.message}`));
await page.goto(`http://127.0.0.1:${port}/proto/render.html?${query}&w=${w}&h=${h}`);
try {
	await page.waitForFunction(() => window.__done === true, null, { timeout: 120000 });
} catch (e) {
	console.log('timeout waiting for render');
}
await page.screenshot({ path: out });
for (const l of logs) console.log(l);
await browser.close();
