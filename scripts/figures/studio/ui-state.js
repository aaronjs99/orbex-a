/*
 * ui-state.js: View state in the page address and in the browser history.
 *
 * It never changes a simulation declaration.
 *
 * Copyright: Aaron John Sabu
 */
export const STUDIO_TABS = Object.freeze(['mission', 'plots', 'theory']);
export const CAMERA_MODES = Object.freeze(['mission', 'overview', 'docking', 'top', 'follow']);
export const PLAYBACK_SPEEDS = Object.freeze([1, 10, 30, 100, 300]);
export const VIEW_FLAGS = Object.freeze({ paths: true, tubes: true, grid: false, envelope: false, loop: false });

export function theoryKey(document) {
  return String(document?.id || document?.href?.split(/[?#]/)[0].split('/').filter(Boolean).at(-1)?.replace(/\.html?$/i, '') || '');
}

function number(value, fallback) {
  if (!['number', 'string'].includes(typeof value) || String(value).trim() === '') return fallback;
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : fallback;
}

export function normalizeUiState(input = {}, limits = {}) {
  const theories = limits.theories || [], chasers = limits.chasers || [];
  const start = number(limits.start, 0), end = Math.max(start, number(limits.end, start));
  let topic = theories.includes(input.theory) ? input.theory : theories[0] || '';
  if (typeof input.theory === 'string' && theories.includes(theoryKey({ href: input.theory }))) topic = theoryKey({ href: input.theory });
  if (!theories.includes(input.theory) && /^\d+$/.test(String(input.theory)) && theories[Number(input.theory)]) topic = theories[Number(input.theory)];
  let chaser = chasers.includes(input.chaser) ? input.chaser : chasers[0] || '';
  if (!chasers.includes(input.chaser) && /^\d+$/.test(String(input.chaser)) && chasers[Number(input.chaser)]) chaser = chasers[Number(input.chaser)];
  const speed = number(input.speed, 30);
  const state = { tab: STUDIO_TABS.includes(input.tab) ? input.tab : 'mission', theory: topic, chaser,
    camera: CAMERA_MODES.includes(input.camera) ? input.camera : 'mission',
    speed: PLAYBACK_SPEEDS.includes(speed) ? speed : 30,
    time: Math.max(start, Math.min(end, number(input.time, start))) };
  for (const [key, fallback] of Object.entries(VIEW_FLAGS)) {
    state[key] = [true, '1', 'true'].includes(input[key]) ? true : [false, '0', 'false'].includes(input[key]) ? false : fallback;
  }
  return state;
}

export function readUiState(address, limits) {
  const url = new URL(address), hash = url.hash.slice(1), values = Object.fromEntries(url.searchParams);
  if (STUDIO_TABS.includes(hash) && !url.searchParams.has('tab')) values.tab = hash;
  else if (hash.startsWith('tab=') || hash.startsWith('theory=')) {
    for (const [key, value] of new URLSearchParams(hash)) if (!url.searchParams.has(key)) values[key] = value;
    if (hash.startsWith('theory=') && !values.tab) values.tab = 'theory';
  }
  return normalizeUiState(values, limits);
}

export function writeUiState(address, input, limits = {}) {
  const url = new URL(address), state = normalizeUiState(input, limits);
  url.searchParams.set('tab', state.tab);
  for (const key of ['theory', 'chaser', 'camera', 'speed', 'time']) {
    const value = state[key], defaults = { theory: '', chaser: '', camera: 'mission', speed: 30, time: number(limits.start, 0) };
    if (value === defaults[key]) url.searchParams.delete(key);
    else url.searchParams.set(key, String(value));
  }
  for (const [key, fallback] of Object.entries(VIEW_FLAGS)) {
    if (state[key] === fallback) url.searchParams.delete(key);
    else url.searchParams.set(key, state[key] ? '1' : '0');
  }
  // A stale link cannot select an older record hidden in the catalog.
  if (limits.mission) url.searchParams.set('mission', limits.mission);
  else url.searchParams.delete('mission');
  if (STUDIO_TABS.includes(url.hash.slice(1)) || /^#(?:tab|theory)=/.test(url.hash)) url.hash = '';
  return url;
}

/** A place where keys type or move a value, so the keys of the page stay out. */
export function isTypingTarget(target) {
  return Boolean(target?.isContentEditable || target?.closest?.('input:not([type="checkbox"]), select, textarea, dialog'));
}

/** A control that the space bar presses by itself. */
export function isPressTarget(target) {
  return Boolean(target?.closest?.('button, a, summary, input[type="checkbox"]'));
}

/** Browser history of the view. Back undoes one jump or choice, or closes what lies on top, and nothing else. */
export class StudioHistory {
  constructor({ window, limits, capture, apply }) {
    this.window = window; this.limits = limits; this.capture = capture; this.apply = apply;
    this.restoring = false; this.timer = null; this.last = null;
    // layer closes what lies on top. It has an empty entry of its own, until a step beneath it takes that entry (stepped).
    this.layer = null; this.stepped = false;
    // leaving: on the way from one entry to another. before: a view to return to from that time.
    this.leaving = false; this.before = null; this.address = null;
    // at: number of the entry that was last written. further: Back passed the entry under what lay on top.
    this.at = 0; this.further = false;
    window.addEventListener('popstate', () => this.back());
    window.addEventListener('hashchange', () => { if (!this.layer) this.restore(); });
    window.addEventListener('pagehide', () => this.save());
    // After a reload nothing lies on top any more. The entry below gets the view that was on the screen.
    if (this.empty) { this.address = window.location.href; this.leave(); }
  }
  get empty() { return Boolean(this.window.history.state?.orbexaLayer); }
  /** Number of the current entry. A push counts one up, so a jump over several entries shows. */
  get depth() { return this.window.history.state?.orbexaDepth || 0; }
  leave() { this.leaving = true; this.window.history.back(); }
  back() {
    const { layer: close, stepped } = this, further = Boolean(close) && !this.leaving && this.at - this.depth > 1;
    this.layer = null; this.stepped = false;
    if (!close && !this.leaving) { if (this.empty) this.leave(); else this.restore(); return; }
    close?.();
    this.further ||= further;
    // The steps are entries already, so return to the last one. Were they added here, without a press on the page, the Back button of the browser would skip the page.
    if (stepped) { this.leaving = true; this.window.history.forward(); return; }
    this.leaving = false; this.cancel();
    if (this.address) this.window.history.replaceState({ orbexaLayer: false, orbexaDepth: this.depth }, '', this.address);
    const view = this.capture(), { before } = this;
    this.address = this.before = null;
    // Two or more entries back: show the view that was reached, do not write this one over it.
    if (this.further) { this.restore(); return; }
    if (!view) return;
    if (before) this.write('replaceState', before);
    this.write(before ? 'pushState' : 'replaceState', view); this.last = view;
  }
  restore() {
    this.cancel(); this.restoring = true;
    try { this.apply(readUiState(this.window.location.href, this.limits())); this.last = this.capture(); }
    finally { this.restoring = false; }
    // A page that is kept still takes no view. closeLayer asks again.
    if (this.last) this.further = false;
  }
  cancel() { if (this.timer !== null) this.window.clearTimeout(this.timer); this.timer = null; }
  /** Keep the view. With push, the view before the change becomes one step back; time is its mission time in s. */
  save(push = false, time = null) {
    this.cancel();
    const view = this.restoring ? null : this.capture();
    if (!view) return;
    const before = push && this.last ? { ...this.last, time: time ?? view.time } : null;
    const address = state => writeUiState(this.window.location.href, state, this.limits()).href;
    // A choice that changes nothing is no step, also beneath what lies on top.
    if (before && address(before) === address(view)) push = false;
    this.last = view;
    if (this.leaving) { this.before ??= before; return; }
    const add = push && (!this.layer || this.stepped);
    if (add && before) this.write('replaceState', before);
    this.stepped = Boolean(this.layer) && (push || this.stepped);
    this.write(add ? 'pushState' : 'replaceState', view);
  }
  write(method, view) {
    const url = writeUiState(this.window.location.href, view, this.limits()), orbexaLayer = Boolean(this.layer) && !this.stepped;
    if (url.href === this.window.location.href && orbexaLayer === this.empty) return false;
    const orbexaDepth = this.depth + (method === 'pushState' ? 1 : 0);
    try { this.window.history[method]({ orbexaLayer, orbexaDepth }, '', url.href); this.at = orbexaDepth; return true; }
    catch { return false; /* A browser that denies History writes still has a usable local view. */ }
  }
  schedule() {
    if (this.restoring || this.timer !== null) return;
    this.timer = this.window.setTimeout(() => { this.timer = null; this.save(); }, 750);
  }
  /** Something opened on top of the page, such as an enlarged figure. Only one thing lies on top at a time. */
  openLayer(close) {
    const view = this.capture(), under = this.layer;
    if (!view) return;
    // What was on top gives its entry to what comes next.
    if (under) { this.layer = null; under(); this.layer = close; return; }
    this.save(); this.layer = close;
    if (!this.write('pushState', view)) this.layer = null;
  }
  /** Close what lies on top for a view that takes over its entry. False when a step has that entry. */
  dropLayer() {
    const { layer: close, stepped } = this;
    this.layer = null; this.stepped = false; close?.();
    return Boolean(close) && !stepped;
  }
  /** It was closed without Back, so its empty entry goes too. */
  closeLayer() {
    if (!this.layer) { if (this.further) this.restore(); return; }
    const { stepped } = this;
    this.layer = null; this.stepped = false;
    if (stepped) this.save(); else this.leave();
  }
}
