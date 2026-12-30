import { $, showText } from './page.js';

/** Attached flight in its own page, for a record that the shared 3D view cannot show. */
export class LifecycleFrame {
  constructor({ onReady }) {
    this.onReady = onReady; this.frame = $('lifecycle-frame');
    this.clear();
    window.addEventListener('message', event => this.receive(event));
  }

  clear() {
    this.data = null; this.ready = false; this.failed = ''; this.session = '';
    this.frame.removeAttribute('src'); this.frame.hidden = true; $('lifecycle-message').hidden = true;
  }

  load(data, session, version) {
    this.clear();
    this.data = data; this.session = String(session);
    this.frame.src = `lifecycle.html?v=${encodeURIComponent(version || '')}&source=parent&controlled=1&session=${session}`;
  }

  post(message) { this.frame.contentWindow?.postMessage({ session: this.session, ...message }, location.origin); }

  receive({ origin, source, data }) {
    if (origin !== location.origin || source !== this.frame.contentWindow || !this.data || data?.session !== this.session) return;
    if (data.type === 'orbexa.lifecycle.request') this.post({ type: 'orbexa.lifecycle.load', data: this.data });
    if (data.type === 'orbexa.lifecycle.error') { console.error(data.message); this.failed = 'The attached flight cannot be shown in this browser. The measurements are beside it.'; this.onReady(); }
    if (data.type === 'orbexa.lifecycle.ready' && data.count === this.data.time_s.length && data.firstTime === this.data.time_s[0] && data.lastTime === this.data.time_s.at(-1)) { this.ready = true; this.onReady(); }
  }

  /** Show the given sample, or hide the page when index is null. */
  show(index) {
    const active = index !== null && Boolean(this.data);
    this.frame.hidden = !active || !this.ready;
    $('lifecycle-message').hidden = !active || this.ready;
    showText($('lifecycle-message'), this.failed || 'Loading the attached flight…');
    if (!this.data) return;
    this.post({ type: 'orbexa.lifecycle.visibility', active });
    if (active && this.ready) this.post({ type: 'orbexa.lifecycle.seek', index });
  }
}
