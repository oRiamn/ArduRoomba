// Persistent state: the default configuration, and one entry per robot.
// File format (the former one, with "HH:MM"|null per day, is still read):
//   { default: {tz, schedule: [{hour, minute, enabled} x7]}, reset_pending: [name],
//     devices: { name: {last_seen, reported_version, custom: null | {tz, schedule}} } }
import { EventEmitter } from 'node:events';
import fs from 'node:fs';
import path from 'node:path';
import { emptyDays, isValidName, normalizeDays, validConfig } from './schedule.js';

const emptyConfig = () => ({ tz: null, schedule: emptyDays() });

export class StorageError extends Error {}

/**
 * Emits "change" after each persisted modification and "pull" ({name, phase: "start"|"end", outcome})
 * while a robot fetches its configuration.
 */
export class Store extends EventEmitter {
  constructor(dataFile) {
    super();
    this.dataFile = dataFile;
    this.state = { default: emptyConfig(), reset_pending: [], devices: {} };
  }

  /** Returns true if a state file was loaded. Also reads the very first single-robot format. */
  load() {
    let data;
    try {
      data = JSON.parse(fs.readFileSync(this.dataFile, 'utf8'));
    } catch (e) {
      if (e.code === 'ENOENT') return false;
      return this.#quarantine(e);
    }
    try {
      const d = data.default || { tz: data.tz, schedule: data.schedule };
      const def = { tz: d.tz || null, schedule: normalizeDays(d.schedule) };
      if (!validConfig(def)) throw new Error('bad default configuration');
      const devices = {};
      for (const [name, info] of Object.entries(data.devices || {})) {
        if (!isValidName(name)) continue;
        let custom = info.custom ?? null;
        if (custom !== null) {
          custom = { tz: custom.tz || null, schedule: normalizeDays(custom.schedule) };
          if (!validConfig(custom)) throw new Error(`bad configuration of ${name}`);
        }
        devices[name] = {
          last_seen: info.last_seen ?? null,
          reported_version: info.reported_version ?? null,
          custom,
        };
      }
      this.state = { default: def, reset_pending: [...(data.reset_pending || [])], devices };
      return true;
    } catch (e) {
      return this.#quarantine(e);
    }
  }

  #quarantine(e) {
    console.warn(`WARNING: ignoring unreadable state file ${this.dataFile}: ${e.message} (kept as ${this.dataFile}.bad)`);
    try {
      fs.renameSync(this.dataFile, `${this.dataFile}.bad`);
    } catch {
      /* ignore */
    }
    return false;
  }

  /** Writes the state file atomically. Throws if it cannot (read-only or wrong-owner volume...). */
  save() {
    const tmp = `${this.dataFile}.tmp`;
    try {
      fs.mkdirSync(path.dirname(path.resolve(this.dataFile)), { recursive: true });
      fs.writeFileSync(tmp, JSON.stringify(this.state, null, 2));
      fs.renameSync(tmp, this.dataFile);
    } catch (e) {
      throw new StorageError(`cannot save ${this.dataFile}: ${e.message}`);
    }
    this.emit('change');
  }

  /** Same, for bookkeeping that must never make a robot's request fail. */
  #saveQuietly() {
    try {
      this.save();
    } catch (e) {
      console.warn(`WARNING: ${e.message}`);
    }
  }

  // -- robots ---------------------------------------------------------------
  has(name) {
    return Object.hasOwn(this.state.devices, name);
  }

  names() {
    return Object.keys(this.state.devices).sort((a, b) => a.localeCompare(b));
  }

  /** The entry of a robot, created if needed (caller saves). */
  ensure(name) {
    if (!this.has(name)) {
      this.state.devices[name] = { last_seen: null, reported_version: null, custom: null };
    }
    return this.state.devices[name];
  }

  /** Configuration a robot receives: its own one, else the default. */
  effective(name) {
    return (name && this.has(name) && this.state.devices[name].custom) || this.state.default;
  }

  isResetPending(name) {
    return this.state.reset_pending.includes(name);
  }

  // -- mutations (each one persists; returns true when something changed) ----
  setConfig(name, cfg) {
    const next = { tz: cfg.tz || null, schedule: cfg.schedule };
    const same = (a) => a && a.tz === next.tz && JSON.stringify(a.schedule) === JSON.stringify(next.schedule);
    let changed;
    if (name === null) {
      changed = !same(this.state.default);
      this.state.default = next;
    } else {
      const dev = this.ensure(name);
      changed = !same(dev.custom);
      dev.custom = next;
    }
    this.save();
    return changed;
  }

  useDefault(name) {
    const dev = this.state.devices[name];
    if (!dev || dev.custom === null) return false;
    dev.custom = null;
    this.save();
    return true;
  }

  touch(name, reportedVersion) {
    const dev = this.ensure(name);
    dev.last_seen = new Date().toISOString();
    dev.reported_version = reportedVersion;
    this.#saveQuietly();
  }

  requestReset(name) {
    this.ensure(name);
    if (!this.isResetPending(name)) this.state.reset_pending.push(name);
    this.save();
  }

  cancelReset(name) {
    this.state.reset_pending = this.state.reset_pending.filter((n) => n !== name);
    this.save();
  }

  /** The robot forgot its Wi-Fi/server settings: stop asking. Its own configuration is kept. */
  acknowledgeReset(name) {
    this.cancelReset(name);
    if (this.has(name)) this.state.devices[name].reported_version = null;
    this.#saveQuietly();
  }

  remove(name) {
    delete this.state.devices[name];
    this.cancelReset(name);
  }
}
