/*
 * live-client.js: Connection to the live service on this computer.
 *
 * Copyright: Aaron John Sabu
 */
/** Return a copy of the projection whose samples from rows.start on come from the rows. The viewer may still read the old one. */
function putRows(projection, rows) {
  if (!projection || rows.start > projection.q.length || rows.tracks.length !== projection.tracks.length) throw new Error('Live mission samples are missing; reconnecting');
  const put = (record, fields) => ({ ...record, ...Object.fromEntries(Object.entries(fields).map(([name, values]) => [name, record[name].slice(0, rows.start).concat(values)])) });
  return {
    ...put(projection, rows.samples),
    tracks: projection.tracks.map((track, index) => put(track, rows.tracks[index])),
    target: { ...projection.target, ...rows.target },
  };
}

const PROTOCOL = 4;

/** The simulator answered and refused a command. */
export class RefusedCommand extends Error {}

/** Local authoritative simulator connection. All displayed states come from the service. */
export class LocalMissionClient {
  constructor({ onState, onConnection, base }) {
    this.bases = base ? [base] : ['http://127.0.0.1:8882', 'http://127.0.0.1:8894'];
    this.base = this.bases[0];
    this.onState = onState;
    this.onConnection = onConnection;
    this.revision = -1;
    this.records = { projection: null, lifecycle: null };
    this.sessionId = null;
    this.connected = false;
    // heardAt: when the simulator last answered with its state, in ms.
    this.heardAt = Date.now();
    this.limits = {};
    this.maximumUpdates = null;
    this.poll = null;
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.poll?.abort(); });
  }

  async request(route, options = {}, timeout = 27000, controller = new AbortController()) {
    const timer = setTimeout(() => controller.abort(), timeout);
    try {
      const response = await fetch(this.base + route, { ...options, signal: controller.signal, cache: 'no-store' });
      const body = await response.json();
      if (!response.ok) throw new RefusedCommand(body.message || body.error || `Local simulator returned ${response.status}`);
      return body;
    } finally { clearTimeout(timer); }
  }

  receive(state) {
    const statuses = ['idle', 'starting', 'running', 'pausing', 'paused', 'completing', 'completed', 'stopped', 'failed', 'cancelled'];
    if (!Number.isInteger(state?.revision) || state.revision < 0 || !statuses.includes(state.status)) throw new Error('Unsupported local simulator state.');
    if (state.execution_model !== 'sensed_nonlinear') throw new Error('This viewer requires the current sensed nonlinear simulator.');
    if (this.sessionId && state.session_id !== this.sessionId) throw new Error('Local simulator restarted; reconnecting');
    this.heardAt = Date.now();
    if (state.revision <= this.revision) return;
    // A reply holds only the records that changed after the revision it was asked for.
    const { projection_rows: rows, projection = this.records.projection, lifecycle = this.records.lifecycle, ...values } = state;
    this.records = { projection: rows ? putRows(projection, rows) : projection, lifecycle };
    this.revision = state.revision;
    this.onState({ ...values, ...this.records });
  }

  async command(name, body = {}) {
    if (!this.connected || !this.sessionId) throw new Error('Live connection unavailable');
    const envelope = { protocol_version: PROTOCOL, session_id: this.sessionId, payload: body };
    const state = await this.request('/' + name, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(envelope) }, 15000);
    this.receive(state);
    return state;
  }

  async start() {
    while (true) {
      // A browser opens only six connections to one address. A page that nobody sees gives its own back, so that Stop gets through.
      const woke = document.hidden;
      if (woke) await new Promise(resolve => document.addEventListener('visibilitychange', resolve, { once: true }));
      try {
        if (!this.connected) {
          let health;
          for (const base of this.bases) {
            this.base = base;
            try {
              const candidate = await this.request('/health', {}, 4000);
              if (candidate.service === 'orbexa-live-v2' && candidate.protocol_version === PROTOCOL &&
                  candidate.execution_model === 'sensed_nonlinear' && candidate.status === 'ready' &&
                  typeof candidate.session_id === 'string' && candidate.session_id.length) {
                health = candidate; break;
              }
            } catch { /* Try only the explicitly configured loopback services. */ }
          }
          if (!health) throw new Error('Start the current sensed nonlinear ORBEX-A simulator.');
          this.sessionId = health.session_id;
          this.limits = health.parameter_limits || {};
          this.maximumUpdates = health.maximum_updates ?? null;
          this.revision = -1;
          this.receive(await this.request('/state'));
          this.connected = true;
          this.onConnection(true);
          continue;
        }
        this.poll = new AbortController();
        this.receive(await this.request(`/state?after=${Math.max(0, this.revision)}&timeout=${this.revision < 0 || woke ? 0 : 20}`, {}, 27000, this.poll));
      } catch (error) {
        if (this.connected && document.hidden) continue;
        this.connected = false;
        this.onConnection(false, error.message);
        await new Promise(resolve => setTimeout(resolve, 3000));
      }
    }
  }
}
