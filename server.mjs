#!/usr/bin/env node
/**
 * 零依赖静态服务器。ES Module 与 .glb 都不能用 file:// 打开，必须走 http。
 *
 *   node server.mjs          # 默认 http://127.0.0.1:8124
 *   PORT=9000 node server.mjs
 *
 * 会顺带打印局域网地址，方便把页面开给同组同学看。
 */
import { createServer } from 'node:http';
import { readFile, stat } from 'node:fs/promises';
import { extname, join, normalize, resolve, sep } from 'node:path';
import { networkInterfaces } from 'node:os';
import { fileURLToPath } from 'node:url';

const ROOT = resolve(fileURLToPath(new URL('.', import.meta.url)));
const PORT = Number(process.env.PORT || 8124);
const HOST = process.env.HOST || '0.0.0.0';

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.glb': 'model/gltf-binary',
  '.gltf': 'model/gltf+json',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.svg': 'image/svg+xml',
  '.ico': 'image/x-icon',
  '.yaml': 'text/yaml; charset=utf-8',
  '.urdf': 'application/xml; charset=utf-8',
  '.md': 'text/markdown; charset=utf-8',
};

const server = createServer(async (req, res) => {
  try {
    const url = decodeURIComponent((req.url || '/').split('?')[0]);
    const rel = normalize(url === '/' ? '/index.html' : url).replace(/^([/\\])+/, '');
    const target = resolve(join(ROOT, rel));
    if (target !== ROOT && !target.startsWith(ROOT + sep)) {
      res.writeHead(403).end('forbidden');
      return;
    }
    const info = await stat(target).catch(() => null);
    const file = info?.isDirectory() ? join(target, 'index.html') : target;
    const body = await readFile(file);
    res.writeHead(200, {
      'content-type': MIME[extname(file).toLowerCase()] ?? 'application/octet-stream',
      'cache-control': 'no-store',
    });
    res.end(body);
  } catch (error) {
    const code = error?.code === 'ENOENT' ? 404 : 500;
    res.writeHead(code, { 'content-type': 'text/plain; charset=utf-8' });
    res.end(code === 404 ? '404 not found' : `500 ${error.message}`);
  }
});

server.listen(PORT, HOST, () => {
  console.log(`实验三 静态服务已启动：http://127.0.0.1:${PORT}/`);
  for (const [, list] of Object.entries(networkInterfaces())) {
    for (const net of list ?? []) {
      if (net.family === 'IPv4' && !net.internal) console.log(`  局域网：http://${net.address}:${PORT}/`);
    }
  }
  console.log('如果同学打不开，用管理员 PowerShell 放行端口：');
  console.log(`  netsh advfirewall firewall add rule name="robot-arm-exp3 ${PORT}" dir=in action=allow protocol=TCP localport=${PORT}`);
});
