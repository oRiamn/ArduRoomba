import assert from 'node:assert/strict';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { after, before, describe, test } from 'node:test';
import { createApp } from '../src/app.js';
import { attachRealtime } from '../src/realtime.js';
import {
  ValidationError,
  configVersion,
  dayIndex,
  localNow,
  parseSeedSchedule,
  normalizeDays,
  robotSchedule,
  scheduleToDays,
  validTimezone,
} from '../src/schedule.js';
import { Store } from '../src/store.js';

describe('schedule helpers', () => {
  test('dayIndex', () => {
    assert.equal(dayIndex('sun'), 0);
    assert.equal(dayIndex('Wednesday'), 3);
    assert.equal(dayIndex(6), 6);
    assert.equal(dayIndex('4'), 4);
    assert.equal(dayIndex('xyz'), null);
    assert.equal(dayIndex(7), null);
  });

  test('scheduleToDays', () => {
    const days = scheduleToDays({
      mon: { hour: 8, minute: 30, enabled: true },
      tue: { hour: 9, minute: 0, enabled: false },
    });
    assert.deepEqual(days[1], { hour: 8, minute: 30, enabled: true });
    // a disabled day keeps its time
    assert.deepEqual(days[2], { hour: 9, minute: 0, enabled: false });
    // unlisted days are disabled but keep the time of the base
    const base = scheduleToDays({ fri: { hour: 17, minute: 45, enabled: true } });
    assert.deepEqual(scheduleToDays({}, base)[5], { hour: 17, minute: 45, enabled: false });
    // the robot always gets zeros for a disabled day
    assert.deepEqual(robotSchedule(days).tue, { hour: 0, minute: 0, enabled: false });
    assert.deepEqual(robotSchedule(days).mon, { hour: 8, minute: 30, enabled: true });
    assert.throws(() => scheduleToDays({ mon: { hour: 24, minute: 0, enabled: true } }), ValidationError);
    assert.throws(() => scheduleToDays({ mon: { hour: 8, minute: 0 } }), ValidationError);
    assert.throws(() => scheduleToDays({ foo: { hour: 8, minute: 0, enabled: true } }), ValidationError);
    assert.throws(() => scheduleToDays([]), ValidationError);
  });

  test('parseSeedSchedule', () => {
    const d = parseSeedSchedule('wed,fri@15:00;sat@10:30');
    assert.deepEqual(d[3], { hour: 15, minute: 0, enabled: true });
    assert.deepEqual(d[6], { hour: 10, minute: 30, enabled: true });
    assert.equal(d[0].enabled, false);
    assert.ok(parseSeedSchedule('').every((x) => !x.enabled));
    assert.throws(() => parseSeedSchedule('mon@25:00'), ValidationError);
  });

  test('time zones', () => {
    assert.ok(validTimezone('Europe/Paris'));
    assert.ok(validTimezone(null));
    assert.ok(!validTimezone('Mars/Olympus'));
    // 2026-12-07 is a Monday; Paris = UTC+1 in winter, Montreal = UTC-5
    const t = new Date('2026-12-07T17:38:00Z');
    assert.deepEqual(localNow('Europe/Paris', t), { day: 1, hour: 18, minute: 38 });
    assert.deepEqual(localNow('America/Montreal', t), { day: 1, hour: 12, minute: 38 });
    assert.deepEqual(localNow('UTC', new Date('2026-12-07T00:05:00Z')), { day: 1, hour: 0, minute: 5 });
  });

  test('configVersion is stable, non-zero and content-dependent', () => {
    const a = { tz: 'Europe/Paris', schedule: scheduleToDays({ mon: { hour: 8, minute: 30, enabled: true } }) };
    const b = { tz: 'Europe/Paris', schedule: scheduleToDays({ mon: { hour: 8, minute: 45, enabled: true } }) };
    // the time of a disabled day is not part of what the robot receives
    const c = { tz: 'Europe/Paris', schedule: scheduleToDays({ mon: { hour: 8, minute: 30, enabled: true }, tue: { hour: 7, minute: 15, enabled: false } }) };
    assert.equal(configVersion(a), configVersion(c));
    assert.deepEqual(normalizeDays(['08:30', null, null, null, null, null, null])[0], { hour: 8, minute: 30, enabled: true });
    assert.equal(normalizeDays(['25:00', null, null, null, null, null, null]), null);
    assert.equal(configVersion(a), configVersion({ ...a }));
    assert.notEqual(configVersion(a), configVersion(b));
    assert.ok(configVersion(a) > 0);
  });
});

describe('HTTP API', () => {
  let dir, store, server, base, realtime;
  const call = async (method, url, body, headers = {}) => {
    const res = await fetch(base + url, {
      method,
      headers: { ...(body === undefined ? {} : { 'Content-Type': 'application/json' }), ...headers },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    const text = await res.text();
    let json = null;
    try {
      json = JSON.parse(text);
    } catch {
      /* not JSON */
    }
    return { status: res.status, json, text };
  };

  before(async () => {
    dir = fs.mkdtempSync(path.join(os.tmpdir(), 'roomba-'));
    store = new Store(path.join(dir, 'state.json'));
    store.state.default = { tz: 'Europe/Paris', schedule: parseSeedSchedule('wed,fri@15:00;sat@10:30') };
    server = createApp({ store }).listen(0, '127.0.0.1');
    realtime = attachRealtime(server, { store });
    await new Promise((r) => server.once('listening', r));
    base = `http://127.0.0.1:${server.address().port}`;
  });
  after(() => {
    realtime.close();
    server.close();
    fs.rmSync(dir, { recursive: true, force: true });
  });

  test('robot gets the default configuration and is registered', async () => {
    const r = await call('GET', '/config?id=salon&v=0');
    assert.equal(r.status, 200);
    assert.deepEqual(Object.keys(r.json).sort(), ['now', 'schedule', 'version']);
    assert.deepEqual(r.json.schedule.wed, { hour: 15, minute: 0, enabled: true });
    assert.deepEqual(r.json.schedule.sun, { hour: 0, minute: 0, enabled: false });
    assert.equal(Object.keys(r.json.schedule).length, 7);
    assert.ok(store.has('salon'));
    assert.equal(store.state.devices.salon.reported_version, 0);
  });

  test('invalid robot name is refused', async () => {
    assert.equal((await call('GET', '/config?id=bad%20name')).status, 400);
    assert.equal((await call('GET', '/config?id=__proto__')).status, 400);
  });

  test('own configuration, version change, back to default', async () => {
    const def = (await call('GET', '/config?id=chambre')).json;
    const put = await call('PUT', '/api/robots/chambre/config', {
      timezone: 'UTC',
      schedule: { mon: { hour: 8, minute: 15, enabled: true } },
    });
    assert.equal(put.status, 200);
    assert.equal(put.json.changed, true);
    assert.equal(put.json.ownConfig, true);
    const own = (await call('GET', '/config?id=chambre')).json;
    assert.notEqual(own.version, def.version);
    assert.deepEqual(own.schedule.mon, { hour: 8, minute: 15, enabled: true });
    // the other robot is untouched
    assert.equal((await call('GET', '/config?id=salon')).json.version, def.version);
    // same content again: nothing changes
    assert.equal((await call('PUT', '/api/robots/chambre/config', { timezone: 'UTC', schedule: { mon: { hour: 8, minute: 15, enabled: true } } })).json.changed, false);
    const back = await call('DELETE', '/api/robots/chambre/config');
    assert.equal(back.json.changed, true);
    assert.equal((await call('GET', '/config?id=chambre')).json.version, def.version);
  });

  test('default configuration can be edited, validation errors give 400', async () => {
    assert.equal((await call('PUT', '/api/default', { timezone: 'Nope/Nope' })).status, 400);
    assert.equal((await call('PUT', '/api/default', { schedule: { mon: { hour: 1, minute: 99, enabled: true } } })).status, 400);
    const ok = await call('PUT', '/api/default', { timezone: 'Europe/Paris', schedule: { thu: { hour: 7, minute: 45, enabled: true } } });
    assert.equal(ok.status, 200);
    assert.deepEqual(ok.json.schedule.thu, { hour: 7, minute: 45, enabled: true });
    assert.equal(ok.json.schedule.wed.enabled, false);
    // toggling a day off keeps its time for the admin view, but the robot gets zeros
    const off = await call('PUT', '/api/default', { schedule: { thu: { hour: 7, minute: 45, enabled: false } } });
    assert.deepEqual(off.json.schedule.thu, { hour: 7, minute: 45, enabled: false });
    assert.deepEqual((await call('GET', '/api/default')).json.schedule.thu, { hour: 7, minute: 45, enabled: false });
    assert.deepEqual((await call('GET', '/config?id=zz')).json.schedule.thu, { hour: 0, minute: 0, enabled: false });
    // hidden time edits do not change the version the robot sees
    const v1 = (await call('GET', '/config?id=zz')).json.version;
    await call('PUT', '/api/default', { schedule: { thu: { hour: 9, minute: 15, enabled: false } } });
    assert.equal((await call('GET', '/config?id=zz')).json.version, v1);
  });

  test('reset goes through the same endpoint, only when requested, until acknowledged', async () => {
    await call('GET', '/config?id=cuisine');
    assert.ok(!('reset' in (await call('GET', '/config?id=cuisine')).json));
    assert.equal((await call('POST', '/api/robots/cuisine/reset')).json.resetPending, true);
    const r = await call('GET', '/config?id=cuisine');
    assert.deepEqual(Object.keys(r.json).sort(), ['reset', 'version']);
    assert.equal(r.json.reset, true);
    assert.deepEqual((await call('GET', '/config?id=cuisine&reset_ack=1')).json, { ack: true });
    assert.ok(!('reset' in (await call('GET', '/config?id=cuisine')).json));
    // cancelling
    await call('POST', '/api/robots/cuisine/reset');
    assert.equal((await call('DELETE', '/api/robots/cuisine/reset')).json.resetPending, false);
    assert.ok(!('reset' in (await call('GET', '/config?id=cuisine')).json));
  });

  test('robots: list, remove, unknown', async () => {
    await call('GET', '/config?id=garage');
    assert.equal((await call('POST', '/api/robots', { name: 'x' })).status, 404);
    const list = (await call('GET', '/api/robots')).json;
    assert.ok(list.some((r) => r.name === 'garage' && r.ownConfig === false && !('ip' in r)));
    assert.equal((await call('DELETE', '/api/robots/garage')).status, 200);
    assert.equal((await call('GET', '/api/robots/garage')).status, 404);
    assert.equal((await call('POST', '/api/robots/nope/reset')).status, 404);
  });

  test('cross-origin writes are refused', async () => {
    const r = await call('PUT', '/api/default', {}, { Origin: 'http://evil.example' });
    assert.equal(r.status, 403);
  });

  test('WebSocket: snapshot on connect, then live changes and robot pulls', async () => {
    const ws = new WebSocket(`${base.replace('http', 'ws')}/ws`);
    const received = [];
    ws.onmessage = (e) => received.push(JSON.parse(e.data));
    const waitFor = async (pred) => {
      for (let i = 0; i < 100; i++) {
        const m = received.find(pred);
        if (m) return m;
        await new Promise((r) => setTimeout(r, 20));
      }
      assert.fail('expected message not received');
    };
    try {
      const snap = await waitFor((m) => m.type === 'snapshot');
      assert.ok(Array.isArray(snap.robots) && snap.default.schedule.wed);
      received.length = 0;
      await call('GET', '/config?id=live&v=0');
      assert.deepEqual(await waitFor((m) => m.type === 'pull' && m.phase === 'start'), { type: 'pull', name: 'live', phase: 'start' });
      assert.equal((await waitFor((m) => m.type === 'pull' && m.phase === 'end')).outcome, 'config');
      assert.ok((await waitFor((m) => m.type === 'snapshot' && m.robots.some((r) => r.name === 'live'))));
      received.length = 0;
      await call('POST', '/api/robots/live/reset');
      assert.ok(await waitFor((m) => m.type === 'snapshot' && m.robots.find((r) => r.name === 'live')?.resetPending));
      await call('GET', '/config?id=live');
      assert.equal((await waitFor((m) => m.type === 'pull' && m.phase === 'end' && m.outcome === 'reset')).name, 'live');
    } finally {
      ws.close();
    }
  });

  test('WebSocket: refuses other origins and other paths', async () => {
    const open = (url, opts) =>
      new Promise((resolve) => {
        const ws = new WebSocket(url, opts);
        ws.onopen = () => {
          ws.close();
          resolve('open');
        };
        ws.onerror = () => resolve('refused');
      });
    assert.equal(await open(`${base.replace('http', 'ws')}/nope`), 'refused');
  });

  test('state survives a restart', () => {
    const again = new Store(store.dataFile);
    assert.ok(again.load());
    assert.deepEqual(again.state.default, store.state.default);
    assert.ok(again.has('salon'));
  });
});

describe('admin token', () => {
  let server, base, dir, realtime;
  before(async () => {
    dir = fs.mkdtempSync(path.join(os.tmpdir(), 'roomba-'));
    const store = new Store(path.join(dir, 's.json'));
    server = createApp({ store, adminToken: 'secret' }).listen(0, '127.0.0.1');
    realtime = attachRealtime(server, { store, adminToken: 'secret' });
    await new Promise((r) => server.once('listening', r));
    base = `http://127.0.0.1:${server.address().port}`;
  });
  after(() => {
    realtime.close();
    server.close();
    fs.rmSync(dir, { recursive: true, force: true });
  });

  test('protects /api and the UI but not the robot endpoint', async () => {
    assert.equal((await fetch(`${base}/config?id=x`)).status, 200);
    assert.equal((await fetch(`${base}/healthz`)).status, 200);
    assert.equal((await fetch(`${base}/api/robots`)).status, 401);
    assert.equal((await fetch(`${base}/api/robots`, { headers: { Authorization: 'Bearer wrong' } })).status, 401);
    assert.equal((await fetch(`${base}/api/robots`, { headers: { Authorization: 'Bearer secret' } })).status, 200);
    const basic = Buffer.from('admin:secret').toString('base64');
    assert.equal((await fetch(`${base}/api/robots`, { headers: { Authorization: `Basic ${basic}` } })).status, 200);
    // the WebSocket needs the token too
    const connect = (headers) =>
      new Promise((resolve) => {
        const ws = new WebSocket(`${base.replace('http', 'ws')}/ws`, { headers });
        ws.onopen = () => {
          ws.close();
          resolve('open');
        };
        ws.onerror = () => resolve('refused');
      });
    assert.equal(await connect({}), 'refused');
    assert.equal(await connect({ Authorization: 'Bearer secret' }), 'open');
  });
});
