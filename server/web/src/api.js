// Thin wrapper around the admin API (/api). Throws Error(message) on failure.
// Reading is done through the WebSocket (see useLive.js): only changes go through here.
async function request(method, url, body) {
  const res = await fetch(url, {
    method,
    headers: body === undefined ? {} : { 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.error || `HTTP ${res.status}`);
  return data;
}

const robot = (name) => `api/robots/${encodeURIComponent(name)}`;

export const api = {
  timezones: () => request('GET', 'api/timezones'),
  saveDefault: (cfg) => request('PUT', 'api/default', cfg),
  removeRobot: (name) => request('DELETE', robot(name)),
  saveRobot: (name, cfg) => request('PUT', `${robot(name)}/config`, cfg),
  useDefault: (name) => request('DELETE', `${robot(name)}/config`),
  requestReset: (name) => request('POST', `${robot(name)}/reset`),
  cancelReset: (name) => request('DELETE', `${robot(name)}/reset`),
};
