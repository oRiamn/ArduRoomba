import fs from 'node:fs';
import express from 'express';
import { isAuthorized } from './auth.js';
import { StorageError } from './store.js';
import { robotView } from './views.js';
import {
  ValidationError,
  buildRobotConfig,
  configVersion,
  describeConfig,
  isValidName,
  scheduleToDays,
  timezoneChoices,
  validTimezone,
} from './schedule.js';

const NAME_ERROR = 'invalid robot name (letters, digits, . _ - ; 32 characters max)';

class HttpError extends Error {
  constructor(status, message) {
    super(message);
    this.status = status;
  }
}

const first = (v) => (Array.isArray(v) ? v[0] : v);

/** Validated robot name; null when absent. Throws a 400 when invalid. */
function robotName(value) {
  const v = first(value);
  if (v === undefined || v === null || v === '') return null;
  if (!isValidName(v)) throw new HttpError(400, NAME_ERROR);
  return v;
}

/**
 * Express application.
 *  - the robot endpoints (GET /config, GET /healthz) are never authenticated;
 *  - the admin API (/api) and the web interface need `adminToken` when one is set
 *    (HTTP Basic: any user + token as password, or "Authorization: Bearer <token>").
 */
export function createApp({ store, adminToken = null, webDir = null }) {
  const app = express();
  app.disable('x-powered-by');
  app.use((req, res, next) => {
    res.set('Cache-Control', 'no-store');
    next();
  });

  app.get('/healthz', (req, res) => res.json({ ok: true }));

  // ---- called by the robot ---------------------------------------------------
  app.get('/config', (req, res) => {
    const id = robotName(req.query.id ?? req.get('X-Device-Id'));
    if (!id) return res.json(buildRobotConfig(store.effective(null)));
    store.emit('pull', { name: id, phase: 'start' });
    let outcome = 'config';
    try {
      if (req.query.reset_ack) {
        // the robot received the reset and forgot its settings
        outcome = 'reset-ack';
        store.acknowledgeReset(id);
        return res.json({ ack: true });
      }
      store.touch(id, Number.parseInt(first(req.query.v), 10) || 0);
      const cfg = store.effective(id);
      if (store.isResetPending(id)) {
        outcome = 'reset';
        return res.json({ version: configVersion(cfg), reset: true });
      }
      res.json(buildRobotConfig(cfg));
    } finally {
      store.emit('pull', { name: id, phase: 'end', outcome });
    }
  });

  // ---- admin -------------------------------------------------------------------
  app.use((req, res, next) => {
    if (isAuthorized(req.get('Authorization'), adminToken)) return next();
    res.set('WWW-Authenticate', 'Basic realm="Roomba"').status(401).type('text').send('Authentication required');
  });

  const api = express.Router();
  // Browsers replay Basic credentials: refuse cross-site state changes (CSRF).
  api.use((req, res, next) => {
    const origin = req.get('Origin');
    if (origin && !['GET', 'HEAD'].includes(req.method)) {
      let host = null;
      try {
        host = new URL(origin).host;
      } catch {
        /* malformed */
      }
      if (host !== req.get('Host')) throw new HttpError(403, 'cross-origin request refused');
    }
    next();
  });
  api.use(express.json({ limit: '64kb' }));

  const requireRobot = (req) => {
    const name = robotName(req.params.name);
    if (!name || !store.has(name)) throw new HttpError(404, 'unknown robot');
    return name;
  };

  /** Body {timezone?, schedule?} applied on top of `base`; returns a stored configuration. */
  const configFromBody = (body, base) => {
    if (body === null || typeof body !== 'object' || Array.isArray(body)) throw new ValidationError('JSON object expected');
    let tz = base.tz;
    if ('timezone' in body) {
      tz = body.timezone || null;
      if (tz !== null && typeof tz !== 'string') throw new ValidationError('timezone must be a string');
      if (!validTimezone(tz)) throw new ValidationError('unknown time zone');
    }
    const schedule = 'schedule' in body ? scheduleToDays(body.schedule, base.schedule) : base.schedule;
    return { tz, schedule };
  };

  api.get('/timezones', (req, res) => res.json(timezoneChoices()));

  api.get('/default', (req, res) => res.json(describeConfig(store.state.default)));
  api.put('/default', (req, res) => {
    const cfg = configFromBody(req.body, store.state.default);
    const changed = store.setConfig(null, cfg);
    res.json({ changed, ...describeConfig(cfg) });
  });

  api.get('/robots', (req, res) => res.json(store.names().map((n) => robotView(store, n))));
  api.get('/robots/:name', (req, res) => res.json(robotView(store, requireRobot(req))));
  api.delete('/robots/:name', (req, res) => {
    store.remove(requireRobot(req));
    res.json({ removed: true });
  });

  // own configuration of a robot
  api.put('/robots/:name/config', (req, res) => {
    const name = robotName(req.params.name);
    if (!name) throw new HttpError(400, NAME_ERROR);
    const cfg = configFromBody(req.body, store.effective(name));
    const changed = store.setConfig(name, cfg);
    res.json({ changed, ...robotView(store, name) });
  });
  api.delete('/robots/:name/config', (req, res) => {
    const name = requireRobot(req);
    res.json({ changed: store.useDefault(name), ...robotView(store, name) });
  });
  // what the robot would receive right now
  api.get('/robots/:name/payload', (req, res) => res.json(buildRobotConfig(store.effective(requireRobot(req)))));

  // reset request (Wi-Fi + server settings are erased at the robot's next wake-up)
  api.post('/robots/:name/reset', (req, res) => {
    const name = requireRobot(req);
    store.requestReset(name);
    res.json(robotView(store, name));
  });
  api.delete('/robots/:name/reset', (req, res) => {
    const name = requireRobot(req);
    store.cancelReset(name);
    res.json(robotView(store, name));
  });

  api.use((req, res) => res.status(404).json({ error: 'not found' }));
  app.use('/api', api);

  // ---- web interface (built React app) -------------------------------------------
  if (webDir && fs.existsSync(webDir)) {
    app.use(express.static(webDir, { index: 'index.html' }));
  } else {
    app.get('/', (req, res) =>
      res.type('text').send('The web interface is not built (run "npm run build" in server/). The API is at /api.'));
  }

  app.use((req, res) => res.status(404).json({ error: 'not found' }));
  // eslint-disable-next-line no-unused-vars
  app.use((err, req, res, next) => {
    if (err instanceof HttpError) return res.status(err.status).json({ error: err.message });
    if (err instanceof ValidationError) return res.status(400).json({ error: err.message });
    if (err instanceof StorageError) {
      console.error(err.message);
      return res.status(500).json({ error: err.message });
    }
    if (err.type === 'entity.parse.failed') return res.status(400).json({ error: 'invalid JSON' });
    if (err.type === 'entity.too.large') return res.status(413).json({ error: 'body too large' });
    console.error(err);
    res.status(500).json({ error: 'internal error' });
  });
  return app;
}
