import { useEffect, useRef, useState } from 'react';

const RETRY_MS = [500, 1000, 2000, 5000, 10000];

/**
 * Live state pushed by the server over a WebSocket (no polling): the default configuration, the robots,
 * and the robots that are currently fetching their configuration. Reconnects by itself.
 */
export function useLive() {
  const [state, setState] = useState({ defaultCfg: null, robots: [] });
  const [connected, setConnected] = useState(false);
  const [pulls, setPulls] = useState({}); // name -> {startedAt, active, outcome}
  const attempts = useRef(0);

  useEffect(() => {
    let ws;
    let timer;
    let closed = false;

    const connect = () => {
      const url = new URL('ws', window.location.href);
      url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:';
      ws = new WebSocket(url);
      ws.onopen = () => {
        attempts.current = 0;
        setConnected(true);
      };
      ws.onmessage = (event) => {
        const msg = JSON.parse(event.data);
        if (msg.type === 'snapshot') {
          setState({ defaultCfg: msg.default, robots: msg.robots });
        } else if (msg.type === 'pull') {
          setPulls((p) =>
            msg.phase === 'start'
              ? { ...p, [msg.name]: { startedAt: Date.now(), active: true, outcome: null } }
              : { ...p, [msg.name]: { startedAt: p[msg.name]?.startedAt ?? Date.now(), active: false, outcome: msg.outcome } },
          );
        }
      };
      ws.onclose = () => {
        setConnected(false);
        if (closed) return;
        timer = setTimeout(connect, RETRY_MS[Math.min(attempts.current++, RETRY_MS.length - 1)]);
      };
    };
    connect();

    return () => {
      closed = true;
      clearTimeout(timer);
      ws?.close();
    };
  }, []);

  return { ...state, connected, pulls };
}
