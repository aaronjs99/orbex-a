/*
 * charts.js: Plots at the recorded samples; a tap moves the mission time.
 *
 * Copyright: Aaron John Sabu
 */
import { roundStep, showText } from './page.js';
import { timeText } from './wording.js';

const NS = 'http://www.w3.org/2000/svg';
const TIME_STEPS_S = [1, 2, 5, 10, 20, 30, 60, 120, 240, 300, 600, 1200, 1800, 3600, 7200, 14400];
const node = (tag, attributes = {}, text = '') => {
  const element = document.createElementNS(NS, tag);
  Object.entries(attributes).forEach(([key, value]) => element.setAttribute(key, value));
  element.textContent = text;
  return element;
};

/** Round numbers on a linear axis, at most six. */
function linearTicks(low, high) {
  const step = roundStep((high - low) / 5), first = Math.ceil(low / step);
  return Array.from({ length: Math.floor(high / step) - first + 1 }, (_, number) => (first + number) * step);
}

/** Marks of the time axis in the words of the mission clock, after the start at most the given number. */
function timeTicks(low, high, most) {
  const step = TIME_STEPS_S.find(value => (high - low) / value <= most) || (high - low) / most;
  return Array.from({ length: Math.floor((high - low) / step + 1e-9) + 1 }, (_, i) => [low + i * step, timeText(low + i * step, 0)]);
}

/** All curves and cursors use the same recorded node indices as the scene. */
export class MetricChart {
  constructor(container, title, units, key, onSeek, { logarithmic = false, threshold = null, valueText } = {}) {
    Object.assign(this, { container, title, units, key, onSeek, logarithmic, threshold, valueText });
    this.resizeObserver = new ResizeObserver(() => {
      const width = this.container.clientWidth;
      if (this.data && width > 0 && width !== this.lastWidth) { this.load(this.data); this.update(this.index || 0, this.selected || 0); }
    });
    this.resizeObserver.observe(container);
  }

  clear() { this.container.replaceChildren(); this.svg = this.data = null; }

  load(data) {
    this.data = data; this.named = null;
    this.lastWidth = this.container.clientWidth;
    this.container.replaceChildren();
    const heading = document.createElement('h3'), unit = document.createElement('span');
    heading.textContent = this.title;
    unit.textContent = this.units + (this.logarithmic ? ' · log scale' : '');
    heading.append(unit);
    this.reading = document.createElement('p');
    this.reading.className = 'chart-reading';
    this.container.append(heading, this.reading);
    const transform = value => this.logarithmic ? (value > 0 ? Math.log10(value) : null) : value;
    const values = data.tracks.flatMap(track => track[this.key].filter(value => value !== null && Number.isFinite(value)).map(transform)).filter(value => value !== null);
    if (!values.length) {
      const empty = document.createElement('div');
      empty.className = 'chart-empty';
      empty.textContent = 'Not recorded for this mission';
      this.container.append(empty);
      this.svg = null;
      return;
    }
    // One unit of the drawing is one pixel, so the letters follow the text size of the page.
    const em = parseFloat(getComputedStyle(document.documentElement).fontSize) / 16;
    const W = Math.max(240, this.container.clientWidth), H = 240 * em, L = 46 * em, R = 14 * em, T = 14 * em, B = 42 * em;
    const physicalClock = Array.isArray(data.elapsed_s) && data.elapsed_s.length === data.q.length &&
      data.elapsed_s.every((value, index) => Number.isFinite(value) && (!index || value > data.elapsed_s[index - 1]));
    const clock = physicalClock ? data.elapsed_s : data.q;
    const lowQ = clock[0], highQ = clock.at(-1);
    const minimum = values.reduce((a, b) => Math.min(a, b), Infinity);
    const maximum = values.reduce((a, b) => Math.max(a, b), -Infinity);
    const narrowLog = this.logarithmic && maximum - minimum < 1;
    const logPad = Math.max(.001, (maximum - minimum) * .12);
    let low = this.logarithmic ? narrowLog ? minimum - logPad : Math.floor(minimum) : Math.min(0, minimum);
    let high = this.logarithmic ? narrowLog ? maximum + logPad : Math.ceil(maximum) : Math.max(0.1, this.threshold || 0, maximum) * 1.07;
    if (high === low) high = low + 1;
    this.x = q => L + (q - lowQ) / (highQ - lowQ || 1) * (W - L - R);
    const y = value => H - B - (value - low) / (high - low) * (H - B - T);
    Object.assign(this, { y, transform, top: T, bottom: H - B, right: W - R });
    this.svg = node('svg', { viewBox: `0 0 ${W} ${H}`, role: 'img' });
    this.container.append(this.svg);
    const tickStep = Math.max(1, Math.ceil((high - low) / 5));
    const ticks = this.logarithmic && !narrowLog ? Array.from({ length: Math.floor((high - low) / tickStep) + 1 }, (_, i) => low + i * tickStep) : narrowLog ? Array.from({ length: 4 }, (_, i) => low + (high - low) * i / 3) : linearTicks(low, high);
    if (this.logarithmic && !narrowLog && ticks.at(-1) !== high) ticks.push(high);
    for (const value of ticks) {
      const yy = y(value);
      this.svg.append(node('path', { d: `M${L} ${yy}H${W - R}`, class: 'chart-grid' }));
      const label = this.logarithmic ? narrowLog ? Number((10 ** value).toPrecision(4)).toString() : Number(`1e${value}`).toString() : String(Number(value.toPrecision(6)));
      this.svg.append(node('text', { x: L - 6 * em, y: yy + 4 * em, 'text-anchor': 'end' }, label));
    }
    const times = physicalClock ? timeTicks(lowQ, highQ, Math.max(2, Math.min(4, Math.floor((W - L - R) / (64 * em))))) : Array.from({ length: 4 }, (_, i) => { const q = lowQ + (highQ - lowQ) * i / 3; return [q, q.toFixed(3)]; });
    for (const [q, label] of times) {
      const xx = this.x(q);
      this.svg.append(node('path', { d: `M${xx} ${T}V${H - B}`, class: 'chart-grid' }));
      this.svg.append(node('text', { x: xx, y: H - B + 17 * em, 'text-anchor': xx > W - R - 20 * em ? 'end' : 'middle' }, label));
    }
    if (this.threshold !== null) {
      const yy = y(transform(this.threshold));
      this.svg.append(node('path', { d: `M${L} ${yy}H${W - R}`, class: 'chart-limit' }), node('text', { x: L + 4 * em, y: yy - 4 * em, class: 'chart-name' }, 'limit'));
    }
    this.lines = data.tracks.map(track => {
      let d = '', connected = false;
      track[this.key].forEach((raw, index) => {
        const value = raw === null ? null : transform(raw);
        if (value === null || !Number.isFinite(value)) { connected = false; return; }
        d += `${connected ? 'L' : 'M'}${this.x(clock[index]).toFixed(2)},${y(value).toFixed(2)}`;
        connected = true;
      });
      const path = node('path', { d, fill: 'none', stroke: track.color });
      path.append(node('title', {}, track.label));
      this.svg.append(path);
      return path;
    });
    this.cursor = node('path', { class: 'chart-cursor', d: '' });
    this.name = node('text', { class: 'chart-name', 'text-anchor': 'end' });
    this.clock = clock;
    const clockLabel = physicalClock ? 'Mission time' : data.state_frame === 'reference-orbit-frame-v1' ? 'Reference q (rad)' : 'True anomaly (rad)';
    this.svg.append(this.cursor, this.name, node('text', { x: (W + L - R) / 2, y: H - 5 * em, 'text-anchor': 'middle' }, clockLabel));
    // A click, not the first touch: a swipe over the plot scrolls the page and moves nothing.
    this.svg.addEventListener('click', event => {
      const box = this.svg.getBoundingClientRect();
      const x = (event.clientX - box.left) / box.width * W;
      const q = lowQ + Math.max(0, Math.min(1, (x - L) / (W - L - R))) * (highQ - lowQ);
      let index = 0;
      clock.forEach((value, i) => { if (Math.abs(value - q) < Math.abs(clock[index] - q)) index = i; });
      this.onSeek(index);
    });
  }

  /** The curve of one chaser in words: its ends, its range and whether it goes over the limit. */
  course(values) {
    const known = values.filter(Number.isFinite), say = this.valueText;
    if (!known.length) return '';
    const low = known.reduce((a, b) => Math.min(a, b)), high = known.reduce((a, b) => Math.max(a, b));
    const limit = this.threshold === null ? '' : ` It ${high > this.threshold ? 'goes over' : 'stays within'} the limit of ${this.threshold}.`;
    return `From ${say(known[0])} to ${say(known.at(-1))}, lowest ${say(low)}, highest ${say(high)}.${limit}`;
  }

  update(index, selected) {
    this.index = index;
    this.selected = selected;
    if (!this.data) return;
    const track = this.data.tracks[selected], values = track[this.key];
    showText(this.reading, `${track.label}: ${this.valueText(values[index])}`);
    if (!this.svg) return;
    this.svg.setAttribute('aria-label', `${this.title}. ${this.reading.textContent}. ${this.course(values)}`);
    const x = this.x(this.clock[index]);
    this.cursor.setAttribute('d', `M${x} ${this.top}V${this.bottom}`);
    if (this.named === selected) return;
    this.named = selected;
    this.lines.forEach((line, number) => { line.setAttribute('opacity', number === selected ? 1 : 0.6); line.setAttribute('stroke-width', number === selected ? 3 : 1.2); });
    this.cursor.before(this.lines[selected]);
    const end = values.map(this.transform).findLast(value => value !== null && Number.isFinite(value));
    this.name.textContent = end === undefined ? '' : track.label;
    this.name.setAttribute('x', this.right - 4);
    if (end !== undefined) this.name.setAttribute('y', Math.max(this.top + 12, Math.min(this.bottom - 6, this.y(end) - 8)));
  }
}
