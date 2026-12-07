// Schedule / time-zone helpers. Everything here is pure (no I/O).
import { crc32 } from 'node:zlib';

export const DAYS = ['sun', 'mon', 'tue', 'wed', 'thu', 'fri', 'sat'];
const NAME_RE = /^[A-Za-z0-9._-]{1,32}$/; // same rule as the robot's own name
// "__proto__" matches the rule but must never become an object key
export const isValidName = (n) => typeof n === 'string' && NAME_RE.test(n) && n !== '__proto__';
const TIME_RE = /^([01]\d|2[0-3]):[0-5]\d$/;

export class ValidationError extends Error {}

const isInt = (v) => Number.isInteger(v);

/** 0..6 or an English day name / abbreviation -> 0..6 (Sunday = 0), else null. */
export function dayIndex(value) {
  if (isInt(value) && value >= 0 && value <= 6) return value;
  if (typeof value === 'string' && value.length > 0) {
    if (/^[0-6]$/.test(value)) return Number(value);
    const i = DAYS.indexOf(value.slice(0, 3).toLowerCase());
    if (i >= 0) return i;
  }
  return null;
}

export function validTimezone(name) {
  if (name === null || name === undefined || name === '') return true;
  if (typeof name !== 'string') return false;
  try {
    new Intl.DateTimeFormat('en-US', { timeZone: name });
    return true;
  } catch {
    return false;
  }
}

/** IANA zones offered in the UI. */
export function timezoneChoices() {
  let names = [];
  try {
    names = Intl.supportedValuesOf('timeZone');
  } catch {
    /* very old runtime */
  }
  names = names.filter((n) => (n === 'UTC' || n.includes('/')) && !n.startsWith('Etc/'));
  if (!names.includes('UTC')) names.push('UTC');
  return names.sort();
}

const WEEKDAY = { Sun: 0, Mon: 1, Tue: 2, Wed: 3, Thu: 4, Fri: 5, Sat: 6 };

/** Current local time in a zone (null = the server's own zone): {day (Sun=0), hour, minute}. */
export function localNow(timezone, date = new Date()) {
  const parts = new Intl.DateTimeFormat('en-US', {
    timeZone: timezone || undefined,
    weekday: 'short',
    hour: '2-digit',
    minute: '2-digit',
    hourCycle: 'h23',
  }).formatToParts(date);
  const get = (type) => parts.find((p) => p.type === type).value;
  return { day: WEEKDAY[get('weekday')], hour: Number(get('hour')), minute: Number(get('minute')) };
}

export const DEFAULT_DAY = { hour: 10, minute: 0, enabled: false };
export const emptyDays = () => DAYS.map(() => ({ ...DEFAULT_DAY }));

/**
 * {"mon": {hour, minute, enabled}, ...} -> array of 7 {hour, minute, enabled} (Sunday = 0).
 * The time of a disabled day is kept (so that enabling it again restores it).
 * Days that are not listed become disabled and keep the time they have in `base`.
 * Throws ValidationError.
 */
export function scheduleToDays(schedule, base = emptyDays()) {
  if (schedule === null || typeof schedule !== 'object' || Array.isArray(schedule)) {
    throw new ValidationError('schedule must be an object keyed by day (sun..sat)');
  }
  const out = base.map((d) => ({ ...d, enabled: false }));
  for (const [name, e] of Object.entries(schedule)) {
    const i = dayIndex(name);
    if (i === null) throw new ValidationError(`invalid day: ${name}`);
    if (e === null || typeof e !== 'object' || Array.isArray(e)) {
      throw new ValidationError(`schedule.${name} must be an object`);
    }
    const { hour, minute, enabled } = e;
    if (!(isInt(hour) && hour >= 0 && hour <= 23 && isInt(minute) && minute >= 0 && minute <= 59)) {
      throw new ValidationError(`invalid hour/minute for ${DAYS[i]}`);
    }
    if (typeof enabled !== 'boolean') {
      throw new ValidationError(`'enabled' must be true or false for ${DAYS[i]}`);
    }
    out[i] = { hour, minute, enabled };
  }
  return out;
}

/** Days array -> {"sun": {...}, ..., "sat": {...}} as shown to the admin (real times, even when disabled). */
export function daysToSchedule(days) {
  return Object.fromEntries(DAYS.map((d, i) => [d, { hour: days[i].hour, minute: days[i].minute, enabled: days[i].enabled }]));
}

/** What the robot receives: a disabled day is sent as 00:00 (the Roomba stores zeros for it). */
export function robotSchedule(days) {
  return Object.fromEntries(
    DAYS.map((d, i) => [d, days[i].enabled ? { hour: days[i].hour, minute: days[i].minute, enabled: true } : { hour: 0, minute: 0, enabled: false }]),
  );
}

/** 'wed,fri@15:00;sat@10:30' (seed option / env var) -> days array. */
export function parseSeedSchedule(text) {
  const out = emptyDays();
  for (const part of String(text || '').split(';').map((p) => p.trim()).filter(Boolean)) {
    const at = part.indexOf('@');
    const hhmm = at < 0 ? '' : part.slice(at + 1).trim();
    if (!TIME_RE.test(hhmm)) throw new ValidationError(`invalid time (expected HH:MM): ${hhmm}`);
    for (const d of part.slice(0, at).split(',')) {
      const i = dayIndex(d.trim());
      if (i === null) throw new ValidationError(`invalid day: ${d}`);
      out[i] = { hour: Number(hhmm.slice(0, 2)), minute: Number(hhmm.slice(3)), enabled: true };
    }
  }
  return out;
}

/** Converts a stored schedule; also reads the former format ("HH:MM" | null per day). Returns null if invalid. */
export function normalizeDays(raw) {
  if (!Array.isArray(raw) || raw.length !== 7) return null;
  const out = [];
  for (const e of raw) {
    if (e === null || typeof e === 'string') {
      if (e !== null && !TIME_RE.test(e)) return null;
      out.push(e === null ? { ...DEFAULT_DAY } : { hour: Number(e.slice(0, 2)), minute: Number(e.slice(3)), enabled: true });
    } else if (e && isInt(e.hour) && e.hour >= 0 && e.hour <= 23 && isInt(e.minute) && e.minute >= 0 && e.minute <= 59 && typeof e.enabled === 'boolean') {
      out.push({ hour: e.hour, minute: e.minute, enabled: e.enabled });
    } else {
      return null;
    }
  }
  return out;
}

/** Is it a well-formed stored configuration {tz, schedule}? */
export function validConfig(cfg) {
  return cfg !== null && typeof cfg === 'object' && validTimezone(cfg.tz) && normalizeDays(cfg.schedule) !== null;
}

/** Checksum of what the robot receives (so editing a disabled day's time changes nothing); never 0. */
export function configVersion(cfg) {
  const blob = JSON.stringify({ schedule: robotSchedule(cfg.schedule), tz: cfg.tz || null });
  return crc32(blob) || 1;
}

/** Payload of GET /config for a normal robot. */
export function buildRobotConfig(cfg, date = new Date()) {
  return { version: configVersion(cfg), now: localNow(cfg.tz, date), schedule: robotSchedule(cfg.schedule) };
}

/** Description of a configuration for the admin API. */
export function describeConfig(cfg) {
  return { timezone: cfg.tz || null, schedule: daysToSchedule(cfg.schedule), version: configVersion(cfg) };
}
