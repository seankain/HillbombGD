// Static server for render.html: /proto/* from this folder, /repo/* from the
// repository root (two levels up), /node_modules/* from this folder.
// Usage: node serve.mjs   (PORT defaults to 8765)
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import url from 'node:url';

const here = path.dirname(url.fileURLToPath(import.meta.url));
const repo = path.resolve(here, '..', '..');
const types = { '.html': 'text/html', '.js': 'text/javascript', '.mjs': 'text/javascript', '.glb': 'model/gltf-binary', '.png': 'image/png', '.json': 'application/json' };

function resolveInside(root, relative) {
	const file = path.resolve(root, relative);
	return file.startsWith(root + path.sep) ? file : null;
}

const server = http.createServer((req, res) => {
	const p = decodeURIComponent(new URL(req.url, 'http://localhost').pathname);
	let file = null;
	if (p.startsWith('/proto/')) file = resolveInside(here, p.slice(7));
	else if (p.startsWith('/repo/')) file = resolveInside(repo, p.slice(6));
	else if (p.startsWith('/node_modules/')) file = resolveInside(here, p.slice(1));
	if (!file || !fs.existsSync(file) || fs.statSync(file).isDirectory()) {
		res.writeHead(404);
		res.end('not found ' + p);
		return;
	}
	res.writeHead(200, { 'Content-Type': types[path.extname(file)] || 'application/octet-stream' });
	fs.createReadStream(file).pipe(res);
});
const port = Number(process.env.PORT || 8765);
server.listen(port, '127.0.0.1', () => console.log(`http://127.0.0.1:${port}/proto/render.html?view=street`));
