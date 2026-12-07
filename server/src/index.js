// Entry point. Configuration through environment variables:
//   ROOMBA_HOST (0.0.0.0)  ROOMBA_PORT (8080)  ROOMBA_DATA_FILE (roomba_state.json, /data/state.json in Docker)
//   ROOMBA_TZ, ROOMBA_SCHEDULE   seed of the DEFAULT configuration at the very first start only,
//                                e.g. ROOMBA_TZ=Europe/Paris ROOMBA_SCHEDULE="wed,fri@15:00;sat@10:30"
//   ROOMBA_ADMIN_TOKEN           optional: protects the web interface and /api
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createApp } from './app.js';
import { attachRealtime } from './realtime.js';
import { parseSeedSchedule, validTimezone } from './schedule.js';
import { Store } from './store.js';

const env = process.env;
const host = env.ROOMBA_HOST || '0.0.0.0';
const port = Number(env.ROOMBA_PORT || 8080);
const dataFile = env.ROOMBA_DATA_FILE || 'roomba_state.json';
const adminToken = env.ROOMBA_ADMIN_TOKEN || null;
const webDir = env.ROOMBA_WEB_DIR || path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'web', 'dist');

const store = new Store(dataFile);
if (!store.load()) {
  // first start: seed the default configuration from the environment
  try {
    const tz = env.ROOMBA_TZ || null;
    if (!validTimezone(tz)) throw new Error(`unknown time zone: ${tz}`);
    store.state.default = { tz, schedule: parseSeedSchedule(env.ROOMBA_SCHEDULE) };
  } catch (e) {
    console.error(`Bad ROOMBA_TZ / ROOMBA_SCHEDULE: ${e.message}`);
    process.exit(1);
  }
}
try {
  store.save(); // also rewrites a state file written by an older version, and proves the volume is writable
} catch (e) {
  console.error(`${e.message}\nThe configuration could not be persisted: check that the data directory is writable.`);
  process.exit(1);
}

if (!adminToken) console.log('Note: no ROOMBA_ADMIN_TOKEN set, the web interface needs no authentication.');
const server = createApp({ store, adminToken, webDir }).listen(port, host, () =>
  console.log(`Serving on ${host}:${port}  state=${dataFile}  robots=${store.names().length}`));

attachRealtime(server, { store, adminToken });

for (const sig of ['SIGINT', 'SIGTERM']) process.on(sig, () => server.close(() => process.exit(0)));
