/*
 * player.js: Play, steps, time slider and speed of the replay.
 *
 * Copyright: Aaron John Sabu
 */
import { $ } from './page.js';
import { phaseNames, sampleAtTime } from './mission-timeline.js';
import { timeText } from './wording.js';

const ICONS = { play: 'm8 4 12 8-12 8Z', pause: 'M8 5v14M16 5v14' };

/** One mission clock: the chosen saved sample, play and step, and the bar that shows them. It never invents a state between two samples. */
export class MissionPlayer {
  /** onChange follows every new sample; onJump(time) gets the time that a jump left; isReady(sample) tells whether a sample can be shown yet. */
  constructor({ onChange, onJump, isReady }) {
    Object.assign(this, { onChange, onJump, isReady });
    this.timeline = null; this.index = 0; this.names = []; this.shown = '';
    this.playing = this.waiting = this.following = this.locked = false;
    this.pressedAt = null;
    $('play').addEventListener('click', () => this.toggle());
    // After a click or tap the keys belong to the page at once. A keyboard press leaves them on the button.
    const onPress = (id, act) => $(id).addEventListener('click', event => { if (event.detail) event.currentTarget.blur(); act(); });
    onPress('first', () => this.jump(0));
    onPress('last', () => this.jump(Infinity));
    onPress('previous', () => this.step(-1));
    onPress('next', () => this.step(1));
    $('newest').addEventListener('click', () => this.follow());
    $('scrub').addEventListener('pointerdown', () => { this.pressedAt = this.time; });
    $('scrub').addEventListener('input', () => { if (this.timeline) this.seek(sampleAtTime(this.timeline.samples, Number($('scrub').value))); });
    // Safari sends no change for a slider whose value was written while it moved, so the release counts too.
    for (const name of ['change', 'pointerup', 'pointercancel']) $('scrub').addEventListener(name, () => this.release());
    $('speed').addEventListener('change', () => { if (this.playing) this.begin(); });
  }

  /** The slider was let go: a move from the time where it was taken is one jump. */
  release() {
    if (this.pressedAt === null) return;
    if (this.time !== this.pressedAt) this.onJump(this.pressedAt);
    this.pressedAt = null; $('scrub').blur();
  }

  get sample() { return this.timeline?.samples[this.index]; }
  get time() { return this.sample?.time ?? 0; }
  get count() { return this.timeline?.samples.length ?? 0; }
  get phase() { return this.names[this.timeline.phases.findLastIndex(phase => phase.index <= this.index)]; }
  /** Contact samples are 0.03 to 0.05 s apart, so they need two digits. */
  get timeText() { return timeText(this.time, this.sample.kind === 'contact' ? 2 : 1) + (this.timeline.physical ? '' : ' replay time'); }

  load(timeline, index, hasRelease) {
    Object.assign(this, { timeline, names: phaseNames(timeline.phases, hasRelease) });
    this.index = Math.min(index, this.count - 1);
    $('scrub').min = String(timeline.start); $('scrub').max = String(timeline.end);
    $('clock-end').textContent = `of ${timeText(timeline.end)}`;
  }

  clear() { this.stop(); this.timeline = null; this.index = 0; }

  seek(index) {
    if (!this.timeline || this.locked || Number.isNaN(index)) return;
    this.stop(); this.following = false;
    this.index = Math.max(0, Math.min(this.count - 1, index));
    this.onChange();
  }

  step(by) { this.seek(this.index + by); }

  /** A move that Back can undo. */
  jump(index) {
    if (!this.timeline || this.locked) return;
    const from = this.time;
    this.seek(index);
    if (this.time !== from) this.onJump(from);
  }

  /** Stay at the newest sample of a run that still grows. */
  follow() {
    this.following = true; this.stop();
    if (this.timeline && !this.locked) { this.index = this.count - 1; this.onChange(); }
  }

  stop() { this.playing = this.waiting = false; this.paintPlay(); }

  begin() { this.startedAt = performance.now(); this.startTime = this.time; }

  toggle() {
    if (this.count < 2 || this.locked) return;
    if (this.playing || this.waiting) { this.stop(); return; }
    this.play();
  }

  play() {
    this.following = false;
    if (this.index === this.count - 1) this.index = 0;
    this.playing = this.isReady(this.sample); this.waiting = !this.playing;
    this.begin(); this.paintPlay(); this.onChange();
  }

  /** The view of attached flight has arrived. */
  resume() { if (this.waiting) this.play(); }

  tick(now) {
    if (!this.playing || !this.timeline) return;
    const { samples, physical, approachCount } = this.timeline;
    const time = this.startTime + (now - this.startedAt) / 1000 * Number($('speed').value) / (physical ? 1 : 30);
    let index = this.index;
    while (index < samples.length - 1 && samples[index + 1].time <= time) index++;
    if (!this.isReady(samples[index])) { this.playing = false; this.waiting = true; this.paintPlay(); index = approachCount - 1; }
    if (index !== this.index) { this.index = index; this.onChange(); }
    if (index < samples.length - 1) return;
    this.stop();
    if ($('loop').checked) this.play();
  }

  paintPlay() {
    const icon = this.playing ? 'pause' : 'play';
    $('play').setAttribute('aria-label', this.waiting ? 'Stop waiting' : this.playing ? 'Pause' : 'Play');
    if (this.shown !== icon) $('play').querySelector('path').setAttribute('d', ICONS[icon]);
    this.shown = icon;
  }

  /** Phase, time and sample in one line, for the video. */
  get caption() { return `${this.phase}  ·  ${this.timeText}  ·  sample ${this.index + 1} of ${this.count}`; }

  paint({ growing = false } = {}) {
    const { sample, index, count, locked } = this;
    if (!sample) return;
    const { phase, timeText: time } = this;
    $('scrub').value = String(sample.time);
    $('scrub').setAttribute('aria-valuetext', `${time}, ${phase}, sample ${index + 1} of ${count}`);
    $('clock').textContent = time;
    $('clock-phase').textContent = phase;
    $('clock-sample').textContent = `sample ${index + 1} of ${count}`;
    $('newest').hidden = !growing || this.following;
    $('scrub').disabled = $('newest').disabled = locked;
    const held = document.activeElement;
    $('play').disabled = locked || count < 2;
    $('first').disabled = $('previous').disabled = locked || index === 0;
    $('last').disabled = $('next').disabled = locked || index === count - 1;
    // A step button that reached its end keeps the keyboard beside it, on a control where Enter does nothing.
    if (!locked && held.disabled && ['first', 'previous', 'next', 'last'].includes(held.id)) $('scrub').focus();
  }
}
