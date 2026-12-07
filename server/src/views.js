// What the admin API and the live (WebSocket) updates show.
import { describeConfig } from './schedule.js';

export function robotView(store, name) {
  const dev = store.state.devices[name];
  return {
    name,
    lastSeen: dev.last_seen,
    reportedVersion: dev.reported_version,
    ownConfig: dev.custom !== null,
    resetPending: store.isResetPending(name),
    ...describeConfig(store.effective(name)),
  };
}

export function snapshot(store) {
  return {
    type: 'snapshot',
    default: describeConfig(store.state.default),
    robots: store.names().map((n) => robotView(store, n)),
  };
}
