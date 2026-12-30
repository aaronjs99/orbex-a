// URL state is presentation only; it never changes a simulation declaration.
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
    this.restoring = false; this.timer = null; this.last = null; this.layer = null; this.leaving = false;
    window.addEventListener('popstate', () => this.back());
    window.addEventListener('hashchange', () => { if (!this.layer) this.restore(); });
    window.addEventListener('pagehide', () => this.save());
  }
  back() {
    const close = this.layer;
    this.layer = null;
    if (!close && !this.leaving) { this.restore(); return; }
    close?.();
    // The entry below the layer still holds the view from before the layer opened.
    this.leaving = false; this.save();
  }
  restore() {
    this.cancel(); this.restoring = true;
    try { this.apply(readUiState(this.window.location.href, this.limits())); this.last = this.capture(); }
    finally { this.restoring = false; }
  }
  cancel() { if (this.timer !== null) this.window.clearTimeout(this.timer); this.timer = null; }
  /** Keep the view. With push, the view before the change becomes one step back; time is its mission time in s. */
  save(push = false, time = null) {
    this.cancel();
    if (this.restoring) return;
    const view = this.capture();
    if (!view) return;
    if (push && this.last) this.write('replaceState', { ...this.last, time: time ?? view.time });
    this.write(push ? 'pushState' : 'replaceState', view);
    this.last = view;
  }
  write(method, view, extra = {}) {
    const url = writeUiState(this.window.location.href, view, this.limits());
    if (url.href === this.window.location.href && !extra.orbexaLayer) return false;
    const previous = this.window.history.state;
    const value = { ...(previous && typeof previous === 'object' ? previous : {}), orbexaStudio: true, ...extra };
    try { this.window.history[method](value, '', url.href); return true; }
    catch { return false; /* A browser that denies History writes still has a usable local view. */ }
  }
  schedule() {
    if (this.restoring || this.timer !== null) return;
    this.timer = this.window.setTimeout(() => { this.timer = null; this.save(); }, 750);
  }
  /** Something opened on top of the page, such as an enlarged figure. Only one thing lies on top at a time. */
  openLayer(close) {
    const view = this.capture();
    if (!view) return;
    if (this.dropLayer()) { this.layer = close; return; }
    this.save();
    if (this.write('pushState', view, { orbexaLayer: true })) this.layer = close;
  }
  /** Close what lies on top; what comes next takes over its history entry. */
  dropLayer() { const close = this.layer; this.layer = null; close?.(); return Boolean(close); }
  /** It was closed without Back, so its history entry goes too. */
  closeLayer() {
    if (!this.layer) return;
    this.layer = null; this.leaving = true;
    this.window.history.back();
  }
}
