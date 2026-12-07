// Live updates of the web interface over a WebSocket (/ws): no polling.
//   server -> client  {type: "snapshot", default, robots}      on connection and after every change
//                     {type: "pull", name, phase: "start"|"end", outcome}   a robot is fetching its configuration
// The client never sends anything: changes are made through the REST API.
import { WebSocketServer } from 'ws';
import { isAuthorized } from './auth.js';
import { snapshot } from './views.js';

const HEARTBEAT_MS = 30_000;

export function attachRealtime(server, { store, adminToken = null, path = '/ws' }) {
  const wss = new WebSocketServer({ noServer: true });

  const broadcast = (message) => {
    const data = JSON.stringify(message);
    for (const client of wss.clients) if (client.readyState === client.OPEN) client.send(data);
  };

  server.on('upgrade', (req, socket, head) => {
    const reject = (status, text, headers = '') => {
      socket.write(`HTTP/1.1 ${status} ${text}\r\n${headers}Connection: close\r\n\r\n`);
      socket.destroy();
    };
    if (new URL(req.url, 'http://x').pathname !== path) return reject(404, 'Not Found');
    // Browsers replay Basic credentials on WebSocket handshakes: refuse other sites (cross-site hijacking).
    const origin = req.headers.origin;
    if (origin) {
      let host = null;
      try {
        host = new URL(origin).host;
      } catch {
        /* malformed */
      }
      if (host !== req.headers.host) return reject(403, 'Forbidden');
    }
    if (!isAuthorized(req.headers.authorization, adminToken)) {
      return reject(401, 'Unauthorized', 'WWW-Authenticate: Basic realm="Roomba"\r\n');
    }
    wss.handleUpgrade(req, socket, head, (ws) => {
      ws.isAlive = true;
      ws.on('pong', () => {
        ws.isAlive = true;
      });
      ws.on('error', () => {});
      ws.send(JSON.stringify(snapshot(store)));
    });
  });

  const onChange = () => broadcast(snapshot(store));
  const onPull = (event) => broadcast({ type: 'pull', ...event });
  store.on('change', onChange);
  store.on('pull', onPull);

  // drop connections that silently died (and keep proxies from closing idle ones)
  const heartbeat = setInterval(() => {
    for (const ws of wss.clients) {
      if (!ws.isAlive) {
        ws.terminate();
        continue;
      }
      ws.isAlive = false;
      ws.ping();
    }
  }, HEARTBEAT_MS);
  heartbeat.unref();

  return {
    close() {
      clearInterval(heartbeat);
      store.off('change', onChange);
      store.off('pull', onPull);
      for (const ws of wss.clients) ws.terminate();
      wss.close();
    },
  };
}
