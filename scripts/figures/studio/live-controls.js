/*
 * live-controls.js: Values, Run, Pause and Stop of a live run, and its reported state.
 *
 * Copyright: Aaron John Sabu
 */
import { $, showText } from './page.js';
import { LocalMissionClient, RefusedCommand } from './live-client.js';
import { distanceText, stopReason, timeText } from './wording.js';

const KNOBS = [['release-distance', 'release_distance_m', ' m'], ['cluster-spacing', 'cluster_spacing_m', ' m'], ['target-spin', 'target_spin_deg_s', ' °/s']];
const REPORTED = { idle: 'Ready', starting: 'Starting…', running: 'Computing', pausing: 'Pausing…', paused: 'Paused', completing: 'Completing the mission',
  completed: 'Mission complete', stopped: 'Mission unfinished', failed: 'Mission unfinished', cancelled: 'Stopped' };
const ASKED = { run: 'Starting…', pause: 'Pausing…', resume: 'Resuming…', stop: 'Stopping…' };
const COMMANDS = { run: 'Run', pause: 'Pause', resume: 'Resume', stop: 'Stop' };
const ACTIVE = ['starting', 'running', 'pausing', 'paused', 'completing'];
const START_HINT = 'Start it on this computer with \u201cpython serve.py\u201d or \u201corbexa-serve-studio\u201d. This page connects by itself. If it already runs, load this page again.';

export const isActive = status => ACTIVE.includes(status);
const secondsSince = time => Math.max(0, (Date.now() - time) / 1000);

/** The start of a job in ms, from the UTC time in its name. */
export function startOf(job) {
  const [, year, month, day, hour, minute, second] = /^(\d{4})(\d\d)(\d\d)T(\d\d)(\d\d)(\d\d)-/.exec(job || '') || [];
  return year ? Date.UTC(year, month - 1, day, hour, minute, second) : null;
}

/** Values, Run, Pause and Stop of the simulator on this computer, and the state that it reports. A command changes no state here; only the report of the simulator does. */
export class SimulationControls {
  constructor({ onState, onStatus, onRun, onAsk, onProblem, hasPicture }) {
    Object.assign(this, { onState, onStatus, onRun, onAsk, onProblem, hasPicture });
    this.connected = this.tried = this.edited = this.asking = this.locked = this.refused = false;
    this.asked = null; this.state = null; this.rested = false;
    this.client = new LocalMissionClient({
      base: document.body.dataset.liveApiBase || undefined,
      onConnection: value => { this.connected = value; this.tried = true; if (value) this.setLimits(); else if (this.refused) this.onProblem(''); this.paint(); },
      onState: value => this.receive(value),
    });
    for (const [id] of KNOBS) $(id).addEventListener('input', () => { this.edited = true; this.showValues(); });
    $('live-run').addEventListener('click', () => this.run());
    $('live-pause').addEventListener('click', () => this.pause());
    $('live-stop').addEventListener('click', () => this.stop());
    $('replace-yes').addEventListener('click', () => { this.ask(false); this.start(); });
    $('replace-no').addEventListener('click', () => this.keep());
    $('run-actions').hidden = false;
    this.showValues(); this.paint();
    setInterval(() => { if (!this.connected || isActive(this.state?.status)) this.paint(); }, 1000);
    this.client.start();
  }

  get status() { return this.state?.status; }

  setLimits() {
    for (const [id, name, unit] of KNOBS) {
      const [low, high] = this.client.limits[name] || [$(id).min, $(id).max];
      $(id).min = low; $(id).max = high;
      $(id + '-limits').textContent = `${low} to ${high}${unit}`;
    }
    this.showValues();
  }

  showValues() { for (const [id, , unit] of KNOBS) { showText($(id + '-value'), $(id).value + unit); $(id).setAttribute('aria-valuetext', $(id).value + unit); } }

  receive(value) {
    if (value.status !== this.status || value.job_id !== this.state?.job_id) this.onProblem('');
    this.state = value;
    if (!this.edited && value.parameters) {
      for (const [id, name] of KNOBS) if (Number.isFinite(value.parameters[name])) $(id).value = value.parameters[name];
      this.showValues();
    }
    // A picture that fails is no lost connection: the reported state and Stop stay.
    try { this.onState(value); }
    catch (error) { console.error(error); this.onProblem('This page cannot show the run. Load the page again.'); }
    this.paint();
  }

  /** What a person needs beside the state word: how far the run is, why it ended, or what to do now. */
  detail() {
    if (!this.connected) {
      if (!this.tried) return 'Looking for the simulator on this computer.';
      return this.hasPicture() ? `Last data ${timeText(secondsSince(this.client.heardAt), 0)} ago; the picture and the numbers are old. If the simulator has ended, its computation has ended too. ${START_HINT}` : `No simulator answers this page. ${START_HINT}`;
    }
    const { status, message, storage_error: unsaved } = this.state || {}, began = startOf(this.state?.job_id);
    if (this.asked === 'stop') return 'The computation is ending.';
    if (this.asked === 'run' || !status) return '';
    if (status === 'idle') return this.hasPicture() ? 'The simulator was started again. The picture shows the earlier run.' : 'Press Run on Mission to start. You can change the three values first.';
    const files = unsaved ? `The simulator could not save all files of this run: ${unsaved}.` : '';
    if (status === 'completed') return `${Object.keys(this.state.lifecycle?.surface_contacts || {}).length} chasers attached${files && `. ${files}`}`;
    if (status === 'cancelled') return files || 'The files of this run stay on your computer.';
    if (['stopped', 'failed'].includes(status)) return `${stopReason(message)} ${this.state.projection ? 'The exact message is on Plots, under \u201cModel, sources & display notes\u201d.' : `The exact message: ${message || 'none'}`} ${files}`.trim();
    const parts = [], { update, received_unix_s: received } = this.state.progress || {}, distances = (this.state.projection?.tracks || []).map(track => track.goal_distance_m.at(-1)).filter(Number.isFinite);
    if (status === 'completing') parts.push('Approach finished. Now the contact, the end of the spin and the disposal are computed');
    else {
      if (Number.isInteger(update)) parts.push(`Step ${update} of at most ${this.client.maximumUpdates}, ${timeText(secondsSince(1000 * received), 0)} ago`);
      if (distances.length) parts.push(`farthest chaser ${distanceText(Math.max(...distances))} from its goal`);
    }
    if (began) parts.push(`started ${timeText(secondsSince(began), 0)} ago`);
    return parts.join(' · ');
  }

  paint() {
    const { connected, status, asked } = this, active = isActive(status) || asked === 'run', lost = !connected && this.tried;
    const focused = document.activeElement.closest('#run-actions, #run-values') && document.activeElement;
    // Only a keyboard press gets the focus back. After a click or tap the keys belong to the page.
    const keyed = Boolean(focused?.matches(':focus-visible'));
    const text = !this.tried && !connected ? 'Connecting…' : lost ? this.hasPicture() ? 'Connection lost' : 'Simulator offline' : ASKED[asked] || REPORTED[status] || 'Connecting…';
    $('live-run').hidden = active; $('live-run').disabled = !connected || Boolean(asked) || this.asking || this.locked;
    $('live-pause').hidden = !active; $('live-pause').disabled = !connected || Boolean(asked) || !['running', 'paused'].includes(status);
    $('live-pause').textContent = status === 'paused' ? 'Resume' : 'Pause';
    // Stop stays usable while another command waits for its answer.
    $('live-stop').disabled = !connected || asked === 'stop' || !active;
    $('stop-note').hidden = !active || !connected;
    if (active || !connected) this.ask(false);
    // With a run on the screen the values come with the question, so the picture keeps its place.
    $('run-values').hidden = active || this.hasPicture() && !this.asking;
    $('run-values').classList.toggle('notice', this.asking);
    $('replace-question').hidden = $('replace-run').hidden = !this.asking;
    // The question is spoken with the group that takes the focus.
    if (this.asking) $('run-values').setAttribute('aria-describedby', 'replace-question');
    else $('run-values').removeAttribute('aria-describedby');
    for (const [id] of KNOBS) $(id).disabled = !connected;
    this.onStatus({ text, detail: this.detail(), bad: lost || !asked && ['stopped', 'failed'].includes(status), active, old: lost || connected && status === 'idle' });
    // The used control can go away or rest. The state word takes the focus, so that a second Enter does nothing.
    if (focused && (focused.disabled || !focused.getClientRects().length)) {
      this.rested = keyed && focused === $('live-pause') && !focused.hidden;
      $('outcome').focus({ preventScroll: true });
    } else if (this.rested && !$('live-pause').disabled) {
      // Pause, or now Resume, takes the focus back once it works again.
      if (document.activeElement === $('outcome')) $('live-pause').focus({ preventScroll: true });
      this.rested = false;
    }
  }

  async send(name, body, asked) {
    this.asked = asked; this.refused = false; this.onProblem(''); this.paint();
    try { await this.client.command(name, body); return true; }
    catch (error) {
      console.error(error);
      // A lost answer is not a "no": the command may still have worked.
      this.refused = error instanceof RefusedCommand;
      this.onProblem(this.refused ? `${COMMANDS[asked]} did not work: the simulator refused it (${error.message}). The state above is what it reports. Try again.` :
        `The simulator has not answered to ${COMMANDS[asked]}. It can still happen, so look at the state above before you try again.`);
      return false;
    } finally {
      if (this.asked === asked) this.asked = null;
      this.paint();
    }
  }

  /** A run replaces the picture, and this page cannot open an old run again, so it asks once. */
  run() {
    if ($('live-run').hidden || $('live-run').disabled) return;
    if (!this.hasPicture()) { this.start(); return; }
    this.ask(true); this.paint(); $('run-values').focus();
  }

  /** No new run while a video is recorded: it would replace the picture. Pause and Stop stay. */
  lock(value) { this.locked = value; this.paint(); }

  ask(value) { if (this.asking !== value) { this.asking = value; this.onAsk(value); } }

  /** Close the question; the run on the screen and the chosen values stay. */
  keep() { if (this.asking) { this.ask(false); this.paint(); } }

  /** The chosen values stay on the sliders until the simulator has taken them. */
  async start() {
    this.onRun();
    if (await this.send('run', Object.fromEntries(KNOBS.map(([id, name]) => [name, Number($(id).value)])), 'run')) this.edited = false;
  }

  pause() {
    if ($('live-pause').hidden || $('live-pause').disabled) return;
    const paused = this.status !== 'paused';
    this.send('pause', { paused }, paused ? 'pause' : 'resume');
  }

  stop() { if (!$('live-stop').disabled) this.send('stop', {}, 'stop'); }
}
