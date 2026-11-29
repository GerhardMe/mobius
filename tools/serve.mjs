// The web build served for a browser (node tools/serve.mjs DIR PORT OUT):
// DIR's files with the headers that make the page cross-origin isolated
// (its threads share memory), and a POST to /result written to OUT, after
// which the server ends.
import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';

const [dir, port = '8123', resultFile = '/dev/stdout'] = process.argv.slice(2);
const root = path.resolve(dir);
const types = { '.html': 'text/html', '.js': 'text/javascript', '.wasm': 'application/wasm', '.data': 'application/octet-stream' };
const server = http.createServer((request, response) => {
  const headers = {
    'Cross-Origin-Opener-Policy': 'same-origin',
    'Cross-Origin-Embedder-Policy': 'require-corp',
    'Cross-Origin-Resource-Policy': 'same-origin',
    'Cache-Control': 'no-store',
  };
  if (request.method === 'POST' && request.url === '/result') {
    let body = '';
    request.on('data', chunk => (body += chunk));
    request.on('end', () => {
      fs.writeFileSync(resultFile, body);
      response.writeHead(200, headers);
      response.end();
      server.close();
      process.exit(0);
    });
    return;
  }
  const file = path.join(root, decodeURIComponent(new URL(request.url, 'http://x').pathname).replace(/^\/$/, '/index.html'));
  if (!file.startsWith(root) || !fs.existsSync(file)) {
    response.writeHead(404, headers);
    response.end();
    return;
  }
  response.writeHead(200, { ...headers, 'Content-Type': types[path.extname(file)] || 'application/octet-stream' });
  fs.createReadStream(file).pipe(response);
});
server.listen(Number(port), '127.0.0.1');
