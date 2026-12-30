/*
 * lifecycle-frame.js: Show lifecycle.html when a record has no finite-contact data.
 *
 * Copyright: Aaron John Sabu
 */
import { $, showText } from './page.js';

const ANSWER_LIMIT_MS = 30_000;

/** Attached flight in its own page, for a record that the shared 3D view cannot show. */
export class LifecycleFrame {
  constructor({ onReady }) {
    this.onReady = onReady; this.frame = $('lifecycle-frame');
    this.clear();
    window.addEventListener('message', event => this.receive(event));
  }

  clear() {
    clearTimeout(this.timer);
    this.data = null; this.ready = false; this.failed = ''; this.session = '';
    this.frame.hidden = true; $('lifecycle-message').hidden = true;
  }

  load(data, session, version) {
    this.clear();
    this.data = data; this.session = String(session);
    // Not by src: each new address there would add a step to the browser history.
    this.frame.contentWindow.location.replace(new URL(`lifecycle.html?v=${encodeURIComponent(version || '')}&source=parent&controlled=1&session=${session}`, window.location.href));
    this.timer = setTimeout(() => { if (!this.ready) this.fail(); }, ANSWER_LIMIT_MS);
  }

  /** The replay goes on without this view. */
  fail() { this.failed = 'This browser cannot show the attached flight. Try another browser. The measurements and plots still work.'; this.onReady(); }

  post(message) { this.frame.contentWindow?.postMessage({ session: this.session, ...message }, location.origin); }

  receive({ origin, source, data }) {
    if (origin !== location.origin || source !== this.frame.contentWindow || !this.data || data?.session !== this.session) return;
    if (data.type === 'orbexa.lifecycle.request') this.post({ type: 'orbexa.lifecycle.load', data: this.data });
    if (data.type === 'orbexa.lifecycle.error') { console.error(data.message); this.fail(); }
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
