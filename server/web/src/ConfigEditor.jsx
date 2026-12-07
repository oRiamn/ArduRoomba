import { useMemo, useState } from 'react';

const DAYS = ['mon', 'tue', 'wed', 'thu', 'fri', 'sat', 'sun']; // Monday first in the UI
const DAY_LABEL = { mon: 'Monday', tue: 'Tuesday', wed: 'Wednesday', thu: 'Thursday', fri: 'Friday', sat: 'Saturday', sun: 'Sunday' };
const HOURS = Array.from({ length: 24 }, (_, i) => i);
const MINUTES = [0, 15, 30, 45]; // 15-minute steps
const pad = (n) => String(n).padStart(2, '0');

/** Options of a select; a value that is not on the grid (e.g. set through the API) stays selectable. */
function numberOptions(values, current) {
  const all = values.includes(current) ? values : [...values, current].sort((a, b) => a - b);
  return all.map((v) => (
    <option key={v} value={v}>
      {pad(v)}
    </option>
  ));
}

function localTimeIn(timezone) {
  if (!timezone) return null;
  try {
    return new Intl.DateTimeFormat('en-GB', { timeZone: timezone, weekday: 'long', hour: '2-digit', minute: '2-digit', hourCycle: 'h23' }).format(new Date());
  } catch {
    return null;
  }
}

export default function ConfigEditor({ config, timezones, onSave, extra }) {
  const [timezone, setTimezone] = useState(config.timezone || '');
  const [schedule, setSchedule] = useState(config.schedule);
  const [saving, setSaving] = useState(false);

  const zones = useMemo(
    () => (timezone && !timezones.includes(timezone) ? [...timezones, timezone].sort() : timezones),
    [timezones, timezone],
  );
  const local = localTimeIn(timezone);

  const setDay = (day, patch) => setSchedule((s) => ({ ...s, [day]: { ...s[day], ...patch } }));

  return (
    <form
      onSubmit={async (e) => {
        e.preventDefault();
        setSaving(true);
        await onSave({ timezone: timezone || null, schedule });
        setSaving(false);
      }}
    >
      <table>
        <tbody>
          {DAYS.map((d) => (
            <tr key={d}>
              <td>
                <label>
                  <input type="checkbox" checked={schedule[d].enabled} onChange={(e) => setDay(d, { enabled: e.target.checked })} /> {DAY_LABEL[d]}
                </label>
              </td>
              <td>
                <select
                  aria-label={`${DAY_LABEL[d]} hour`}
                  value={schedule[d].hour}
                  onChange={(e) => setDay(d, { hour: Number(e.target.value) })}
                >
                  {numberOptions(HOURS, schedule[d].hour)}
                </select>
                {' : '}
                <select
                  aria-label={`${DAY_LABEL[d]} minute`}
                  value={schedule[d].minute}
                  onChange={(e) => setDay(d, { minute: Number(e.target.value) })}
                >
                  {numberOptions(MINUTES, schedule[d].minute)}
                </select>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
      <p className="muted">The Roomba supports a single start time per day. An unchecked day means no cleaning.</p>
      <p>
        Time zone:{' '}
        <select aria-label="Time zone" value={timezone} onChange={(e) => setTimezone(e.target.value)}>
          <option value="">(server time zone)</option>
          {zones.map((z) => (
            <option key={z} value={z}>
              {z}
            </option>
          ))}
        </select>{' '}
        {local && <span className="muted">local time there: {local}</span>}
      </p>
      <p>
        <button type="submit" disabled={saving}>
          Save
        </button>
      </p>
      {extra && <p>{extra}</p>}
    </form>
  );
}
