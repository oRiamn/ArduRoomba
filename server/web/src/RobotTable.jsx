import { useEffect, useState } from 'react';

/** Current time for the relative dates (a local clock, no request): every second while `fast`, else every 30 s. */
function useNow(fast) {
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const t = setInterval(() => setNow(Date.now()), fast ? 1000 : 30_000);
    setNow(Date.now());
    return () => clearInterval(t);
  }, [fast]);
  return now;
}

function ago(iso, now) {
  if (!iso) return 'never';
  const s = Math.max(0, (now - new Date(iso).getTime()) / 1000);
  if (s < 90) return 'just now';
  if (s < 5400) return `${Math.floor(s / 60)} min ago`;
  if (s < 172800) return `${Math.floor(s / 3600)} h ago`;
  return `${Math.floor(s / 86400)} d ago`;
}

const PULL_SHOWN_MS = 4000; // a pull lasts a few milliseconds: keep its trace visible a moment
const OUTCOME = { config: 'configuration sent', reset: 'reset sent', 'reset-ack': 'reset acknowledged' };

function Status({ robot, pull, now }) {
  if (pull && (pull.active || now - pull.startedAt < PULL_SHOWN_MS)) {
    return (
      <span className="pulling">
        {pull.active ? 'pulling its configuration…' : `pulled: ${OUTCOME[pull.outcome] ?? 'done'}`}
      </span>
    );
  }
  if (!robot.lastSeen) return <span className="wait">never seen</span>;
  if (robot.resetPending) return <span className="wait">reset requested</span>;
  if (robot.reportedVersion === robot.version) return <span className="ok">up to date</span>;
  return <span className="wait">pending{robot.reportedVersion ? ` (robot: v${robot.reportedVersion})` : ''}</span>;
}

export default function RobotTable({ robots, pulls, selected, onSelect, onReset, onCancelReset, onRemove }) {
  const now = useNow(Object.values(pulls).some((p) => Date.now() - p.startedAt < PULL_SHOWN_MS));
  return (
    <>
      {robots.length > 0 ? (
        <table>
          <thead>
            <tr>
              <th>Robot</th>
              <th>Last seen</th>
              <th>Config</th>
              <th>Status</th>
              <th />
            </tr>
          </thead>
          <tbody>
            {robots.map((r) => (
              <tr key={r.name}>
                <td>{r.name === selected ? <b>{r.name}</b> : r.name}</td>
                <td>{ago(r.lastSeen, now)}</td>
                <td>{r.ownConfig ? 'own' : 'default'}</td>
                <td>
                  <Status robot={r} pull={pulls[r.name]} now={now} />
                </td>
                <td className="actions">
                  <button type="button" onClick={() => onSelect(r.name)}>
                    Edit
                  </button>
                  {r.resetPending ? (
                    <button type="button" onClick={() => onCancelReset(r.name)}>
                      Cancel reset
                    </button>
                  ) : (
                    <button
                      type="button"
                      onClick={() => window.confirm('The robot will erase its Wi-Fi and server settings. Continue?') && onReset(r.name)}
                    >
                      Reset Wi-Fi / server
                    </button>
                  )}
                  <button
                    type="button"
                    onClick={() => window.confirm(`Remove ${r.name} and its own configuration from the server?`) && onRemove(r.name)}
                  >
                    Remove
                  </button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      ) : (
        <p className="muted">No robot yet: a robot appears here by itself the first time it connects (its name is set in its setup page).</p>
      )}
    </>
  );
}
