import { useCallback, useEffect, useState } from 'react';
import { api } from './api.js';
import ConfigEditor from './ConfigEditor.jsx';
import RobotTable from './RobotTable.jsx';
import { useLive } from './useLive.js';

export default function App() {
  const { defaultCfg, robots, connected, pulls } = useLive();
  const [timezones, setTimezones] = useState([]);
  const [selected, setSelected] = useState(null); // null = default configuration
  const [flash, setFlash] = useState(null); // {text, error}

  useEffect(() => {
    api.timezones().then(setTimezones).catch(() => {});
  }, []);

  // Runs an API action and shows its outcome (the lists update themselves through the WebSocket).
  const act = useCallback(
    async (fn, success) => {
      try {
        const result = await fn();
        setFlash({ text: typeof success === 'function' ? success(result) : success, error: false });
        return result;
      } catch (e) {
        setFlash({ text: e.message, error: true });
        return null;
      }
    },
    [],
  );

  const robot = robots.find((r) => r.name === selected) || null;
  const editing = robot ?? (selected === null ? defaultCfg : null);

  return (
    <main>
      <h1>Roomba - configuration sent to the robots</h1>
      {!connected && <p className="msg err">Connection to the server lost, reconnecting…</p>}
      {flash && (
        <p className={`msg${flash.error ? ' err' : ''}`} role="status" onClick={() => setFlash(null)}>
          {flash.text}
        </p>
      )}

      <h2>Robots</h2>
      <RobotTable
        robots={robots}
        pulls={pulls}
        selected={selected}
        onSelect={setSelected}
        onReset={(name) => act(() => api.requestReset(name), 'Reset requested: the robot will apply it at its next wake-up.')}
        onCancelReset={(name) => act(() => api.cancelReset(name), 'Reset cancelled.')}
        onRemove={async (name) => {
          if (await act(() => api.removeRobot(name), 'Robot removed.') && selected === name) setSelected(null);
        }}
      />

      {editing ? (
        <>
          <h2>{robot ? <>Configuration of <code>{robot.name}</code></> : 'Default configuration'}</h2>
          <p className="muted">
            {!robot && 'Used by every robot that has no configuration of its own, including robots that connect for the first time.'}
            {robot && robot.ownConfig && <>This robot has its <b>own</b> configuration.</>}
            {robot && !robot.ownConfig && <>This robot follows the <b>default</b> configuration. Saving here gives it its own one.</>}
          </p>
          {robot && (
            <p>
              <button type="button" className="link" onClick={() => setSelected(null)}>
                Edit the default configuration
              </button>
            </p>
          )}
          <ConfigEditor
            key={`${selected}:${editing.version}`}
            config={editing}
            timezones={timezones}
            onSave={(cfg) =>
              act(
                () => (robot ? api.saveRobot(robot.name, cfg) : api.saveDefault(cfg)),
                (r) => (r.changed ? `Configuration saved (version ${r.version}).` : 'No change.'),
              )
            }
            extra={
              robot &&
              robot.ownConfig && (
                <button
                  type="button"
                  onClick={() => act(() => api.useDefault(robot.name), `${robot.name} now follows the default configuration.`)}
                >
                  Use the default configuration instead
                </button>
              )
            }
          />
        </>
      ) : (
        <p className="muted">{defaultCfg ? 'Unknown robot.' : 'Loading…'}</p>
      )}
    </main>
  );
}
