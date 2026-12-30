/*
 * app.js: Open a mission, keep the view state and join the parts of the page.
 *
 * Copyright: Aaron John Sabu
 */
import { MissionScene } from './scene.js';
import { MetricChart } from './charts.js';
import { TubeDetail } from './tube-detail.js';
import { LifecycleScene } from './lifecycle-scene.js';
import { LifecycleFrame } from './lifecycle-frame.js';
import { SceneVideoExporter } from './recorder.js';
import { SceneExport } from './scene-export.js';
import { MissionPlayer } from './player.js';
import { PhaseRow } from './phase-row.js';
import { TheoryPanel } from './theory-panel.js';
import { SimulationControls, isActive, startOf } from './live-controls.js';
import { StudioHistory, STUDIO_TABS, VIEW_FLAGS, isPressTarget, isTypingTarget, theoryKey } from './ui-state.js';
import { installImageViewer } from './image-viewer.js';
import { renderFigures } from './figure-gallery.js';
import { measurementRows } from './measurements.js';
import { missionTimeline, releaseContextVisible, sampleAtTime } from './mission-timeline.js';
import { LoadError, loadProblem, readRecord } from './loading.js';
import { $, option, setLink, showRows, showText } from './page.js';
import { METRICS, dateText, distanceText, megabyteText, ratioText, stopReason, timeText } from './wording.js';

const FRAMES = { 'reference-orbit-frame-v1': 'Reference orbit frame', 'physical-lvlh-v1': 'Physical LVLH frame' };
const state = { tab: 'mission', selected: 0, generation: 0, locked: false, full: false, chosenTab: null };
const run = { job: null, signature: null, snapshot: null };
let status = { text: 'Loading…', detail: '' };
let catalog, catalogText, dataset, lifecycle, entry, scene, lifecycleScene, history, live;

const recordedClock = data => Array.isArray(data.elapsed_s);
const hasRelease = () => { const value = dataset?.deployment?.carrier_center_lvlh_m; return Array.isArray(value) && value.length === 3 && value.every(Number.isFinite); };
const approachIndex = () => player.sample.kind === 'approach' ? player.sample.index : dataset.q.length - 1;
const growing = () => Boolean(run.job) && isActive(run.snapshot?.status);

const player = new MissionPlayer({
  onChange: paint,
  onJump: time => history?.save(true, time),
  isReady: sample => sample.kind === 'approach' || Boolean(lifecycleScene) || frame.ready || Boolean(frame.failed),
});
const frame = new LifecycleFrame({ onReady() { paint(); player.resume(); } });
const phases = new PhaseRow(index => player.jump(index));
const theory = new TheoryPanel(pressKey, () => history?.save());
const tubeDetail = new TubeDetail($('tube-detail'));
const jumpOnPlot = index => player.jump(index);
const charts = [
  new MetricChart($('goal-chart'), METRICS.goal_distance_m, 'm', 'goal_distance_m', jumpOnPlot, { logarithmic: true, valueText: distanceText }),
  new MetricChart($('occupancy-chart'), METRICS.position_occupancy, 'ratio', 'position_occupancy', jumpOnPlot, { threshold: 1, valueText: ratioText }),
  new MetricChart($('reserve-chart'), METRICS.input_reserve_ratio, 'ratio · preceding interval', 'input_reserve_ratio', jumpOnPlot, { threshold: 1, valueText: ratioText }),
];
const stateBar = document.querySelector('.state-bar');
const imageViewer = installImageViewer(document, {
  // Stop stays in sight and usable over an enlarged figure.
  onOpen(dialog) { player.stop(); if (live) dialog.prepend(stateBar, $('live-problem')); history?.openLayer(() => imageViewer.close()); },
  onClose() { if (live) { document.querySelector('.state').prepend(stateBar); document.querySelector('.state').append($('live-problem')); } history?.closeLayer(); },
});
const sceneExport = new SceneExport({
  source() {
    const whole = Boolean(lifecycleScene);
    if (!scene || !dataset || (whole ? player.count : dataset.q.length) < 2) return null;
    player.stop();
    return { catalog, catalogText, entry, dataset, lifecycle, timeline: player.timeline, scene, whole, camera: $('camera').value };
  },
  lock,
  show(index) { player.index = index; paint(); return { chaser: dataset.tracks[state.selected].id, caption: player.caption }; },
});
try { scene = new MissionScene($('viewport'), choose, $('chaser-names'), $('fullscreen')); }
catch (error) {
  console.error(error);
  document.body.classList.add('no-scene');
  $('scene-error').hidden = false;
  $('scene-error').textContent = 'This browser cannot show the 3D picture. Try another browser. The measurements and plots still work.';
}

/** Keep the page still while a video is recorded, then return to the moment that was on the screen. */
function lock(value) {
  if (value) { state.lockedAt = player.index; history?.openLayer(() => sceneExport.cancel()); }
  state.locked = player.locked = value;
  live?.lock(value);
  for (const name of STUDIO_TABS) $(`tab-${name}`).disabled = value;
  for (const id of ['chaser', 'camera', 'speed', 'fullscreen', ...Object.keys(VIEW_FLAGS)]) $(id).disabled = value;
  if (value) return;
  player.index = Math.min(state.lockedAt, player.count - 1);
  paint();
  if (run.snapshot) showRun(run.snapshot);
  history?.closeLayer();
}

/** The state of the mission in words. The large word stays short; the detail says why, how far or what to do. */
function showStatus(next) {
  status = next;
  showText($('outcome'), next.text);
  $('outcome').classList.toggle('bad', Boolean(next.bad));
  document.body.classList.toggle('old-data', Boolean(next.old && dataset));
  paintShowEnd();
  paintPlaceholder();
}

/** "Show the last moment" is offered for a failed mission while the picture of it is not on the screen. */
function paintShowEnd() {
  $('show-end').hidden = !status.bad || status.active || status.old || !player.timeline || state.tab === 'mission' && player.index === player.count - 1;
}

/** Without a mission on the screen, one box says what is going on and what to do. */
function paintPlaceholder() {
  const empty = !dataset && (state.tab !== 'theory' || !catalog);
  $('placeholder').hidden = !empty;
  $('replay').hidden = state.tab !== 'mission' || !dataset;
  $('plots').hidden = state.tab !== 'plots' || !dataset;
  $('theory').hidden = state.tab !== 'theory' || !catalog;
  showText($('outcome-detail'), empty ? '' : status.detail);
  if (!empty) return;
  let box = status.detail;
  if (live && !status.old) {
    if (status.active) box = 'The first positions appear after a few seconds.';
    // A run that ended before its first positions has no picture.
    else if (live.status) box = `This run has no picture. Press Run on Mission to start a new one. ${status.detail}`;
  }
  showText($('placeholder-text'), box || status.text);
}

function paint() {
  const sample = player.sample;
  if (!dataset || !sample) return;
  const index = approachIndex(), attached = sample.kind !== 'approach', shared = attached && Boolean(lifecycleScene);
  const framed = attached && !shared, track = dataset.tracks[state.selected];
  player.paint({ growing: growing() });
  phases.paint(player.index, state.locked);
  showRows($('measurements'), measurementRows(dataset, lifecycle, sample, state.selected));
  const options = { paths: $('paths').checked, tubes: $('tubes').checked, grid: $('grid').checked, envelope: $('envelope').checked };
  lifecycleScene?.setVisible(shared);
  if (shared) lifecycleScene.update(sample, state.selected, options);
  else scene?.update(index, state.selected, options);
  $('viewport').hidden = framed;
  if (framed) leaveFull();
  frame.show(framed && state.tab === 'mission' ? sample.index : null);
  charts.forEach(chart => chart.update(index, state.selected));
  tubeDetail.update(track, index, options.tubes && !attached);
  paintShowEnd();
  paintNotes(sample, index, attached);
  history?.schedule();
}

/** What the marks, axes and lengths of the picture mean, and what the plots cover. */
function paintNotes(sample, index, attached) {
  const [actual, nominal, goal] = $('legend').children;
  goal.firstElementChild.classList.toggle('tip-key', attached);
  nominal.hidden = attached;
  showText(actual.lastElementChild, attached ? 'Actual body poses' : 'Actual');
  showText(goal.lastElementChild, attached ? 'Pad tip' : 'Goal of the center of mass');
  const grid = $('grid').checked && scene?.gridStep_m ? ` One grid square is ${scene.gridStep_m} m.` : '';
  showText($('frame-note'), attached ? 'Capture frame, lengths in m, seen from the target. The axes stay as they were at the capture. Tubes and grid belong to the approach.' :
    `${FRAMES[dataset.state_frame] || 'Recorded frame'}, lengths in m: X −transverse, Y radial, Z orbit normal.${grid}`);
  for (const id of ['tubes', 'grid']) $(id).disabled = attached || state.locked;
  $('camera').querySelector('[value="overview"]').textContent = attached ? 'Capture overview' : 'Full route';
  $('deployment-note').hidden = !hasRelease() || attached || !releaseContextVisible(dataset, index);
  const covered = recordedClock(dataset) ? `${timeText(dataset.elapsed_s[0], 0)} to ${timeText(dataset.elapsed_s.at(-1))}` : 'its recorded samples';
  showText($('plots-hint'), `Tap a plot to move the mission time. The plots cover the approach, ${covered}. ${attached ? 'The mission time is later now, so they show the end of the approach. ' : ''}The thick line is the chosen chaser.`);
}

/** Put one record on the screen. A live record that grew keeps the view that the person has. */
function install({ data, attached, timeline, source, grew, index }) {
  const chosen = dataset?.tracks[state.selected]?.id;
  dataset = data; lifecycle = attached; entry = source;
  state.selected = Math.max(0, data.tracks.findIndex(track => track.id === chosen));
  lifecycleScene?.dispose(); lifecycleScene = null;
  scene?.load(data, { keepView: grew });
  if (scene && attached?.finite_contact) lifecycleScene = new LifecycleScene(scene, attached, data);
  if (attached && !lifecycleScene) frame.load(attached, ++state.generation, catalog.asset_version);
  player.load(timeline, index, hasRelease());
  phases.load(timeline.phases, hasRelease());
  for (const list of document.querySelectorAll('.chaser-choice')) {
    if (!grew) list.replaceChildren(...data.tracks.map((track, number) => option(String(number), track.label)));
    list.value = String(state.selected);
  }
  charts.forEach(chart => chart.load(data));
  $('export-scene').textContent = lifecycleScene ? 'Export mission video' : 'Export approach video';
  $('export-scene').hidden = !scene || !SceneVideoExporter.supported() || (lifecycleScene ? player.count : data.q.length) < 2;
  $('scope-text').textContent = data.scope || '';
}

function clearMission() {
  ++state.generation;
  sceneExport.cancel(); sceneExport.clear();
  lifecycleScene?.dispose(); lifecycleScene = null;
  dataset = entry = lifecycle = null;
  player.clear(); phases.clear(); frame.clear(); scene?.clear();
  charts.forEach(chart => chart.clear());
}

function choose(selected) {
  state.selected = selected;
  for (const list of document.querySelectorAll('.chaser-choice')) list.value = String(selected);
  paint(); history?.save(true);
}

function showTab(name, { persist = true, document: key } = {}) {
  if (state.locked) return;
  const over = persist && name !== state.tab && history?.dropLayer();
  state.tab = STUDIO_TABS.includes(name) ? name : 'mission';
  if (persist && !history) state.chosenTab = state.tab;
  document.body.dataset.tab = state.tab;
  if (state.tab !== 'plots') $('mission-video').pause();
  for (const place of STUDIO_TABS) {
    $(`tab-${place}`).setAttribute('aria-selected', String(place === state.tab));
    $(`tab-${place}`).tabIndex = place === state.tab ? 0 : -1;
  }
  if (state.tab === 'mission') $('lifecycle-frame').after($('transport'));
  if (state.tab === 'plots') $('plots-transport').append($('transport'));
  if (state.tab === 'theory') player.stop();
  paintPlaceholder();
  // Only a document that is on the screen tells its reading position.
  if (state.tab === 'theory') { if (key) theory.choose(key); theory.show(); }
  paint();
  if (persist) history?.save(!over);
}

/** Chaser and time stay in the address until their record is on the screen. */
const addressed = name => new URL(location.href).searchParams.get(name) || '';

function viewLimits() {
  if (!dataset) return { theories: theory.documents.map(theoryKey), chasers: [addressed('chaser')], end: Number.MAX_VALUE };
  return { theories: theory.documents.map(theoryKey), chasers: dataset.tracks.map(track => track.id), start: player.timeline.start, end: player.timeline.end };
}

function captureView() {
  if (!catalog || state.locked) return null;
  return { tab: state.tab, theory: theory.key, chaser: dataset ? dataset.tracks[state.selected].id : addressed('chaser'), camera: $('camera').value, speed: $('speed').value, time: dataset ? player.time : addressed('time'),
    ...Object.fromEntries(Object.keys(VIEW_FLAGS).map(id => [id, $(id).checked])) };
}

function restoreView(view) {
  if (state.locked) return;
  player.stop();
  $('camera').value = view.camera; $('speed').value = String(view.speed);
  for (const id of Object.keys(VIEW_FLAGS)) $(id).checked = view[id];
  theory.choose(view.theory);
  if (dataset) {
    state.selected = Math.max(0, dataset.tracks.findIndex(track => track.id === view.chaser));
    for (const list of document.querySelectorAll('.chaser-choice')) list.value = String(state.selected);
    if (!player.following) player.index = sampleAtTime(player.timeline.samples, view.time);
  }
  showTab(view.tab, { persist: false });
  if (scene && scene.mode !== view.camera) scene.setCamera(view.camera);
}

/** The button names and shows what it does now. */
function paintFullButton() {
  const button = $('fullscreen');
  button.setAttribute('aria-label', state.full ? 'Leave full screen' : 'Full screen');
  button.title = `${button.getAttribute('aria-label')} (F)`;
  button.querySelector('path').setAttribute('d', state.full ? 'M8 3v5H3m18 0h-5V3M3 16h5v5m8 0v-5h5' : 'M8 3H3v5m13-5h5v5M3 16v5h5m13-5v5h-5');
}

function leaveFull() {
  if (!state.full) return;
  state.full = false;
  $('studio').classList.remove('full'); document.querySelector('.places').inert = false; scene?.scrollsPage(true);
  paintFullButton();
  if (document.fullscreenElement) document.exitFullscreen();
  history?.closeLayer();
}

async function toggleFull() {
  if (state.full) { leaveFull(); return; }
  if (state.tab !== 'mission' || !dataset || !scene || state.locked) return;
  state.full = true;
  $('studio').classList.add('full'); document.querySelector('.places').inert = true; scene?.scrollsPage(false);
  paintFullButton();
  history?.openLayer(leaveFull);
  // Without the browser's own full screen the page still gives the picture all its room.
  try { await $('studio').requestFullscreen(); } catch (error) { console.info(error); }
  // It can have been left again before the browser had switched.
  if (!state.full && document.fullscreenElement) document.exitFullscreen();
}

function sourceLinks({ title, evidence_href: evidence, data_href: data, video_href: video, figures = [] }) {
  const proof = theory.find(theoryKey({ href: evidence }));
  setLink('family-evidence', proof ? `?tab=theory&theory=${theoryKey(proof)}` : evidence);
  $('family-evidence').textContent = proof?.title || 'Evidence';
  setLink('download', data); setLink('raw-evidence', data); setLink('video-download', video);
  renderFigures($('plot-gallery'), figures);
  if (video) $('mission-video').src = video; else $('mission-video').removeAttribute('src');
  $('videos').hidden = !video;
  $('mission-title').textContent = title;
}

function notesFor(data, attached) {
  const notes = [...data.notes, 'One mission clock selects saved samples; no intermediate physical states are invented. Paths include later samples. Stars are decorative.', 'The target is a declared component model, not flight CAD. Hull dots mark surface points; orange markers mark the goals of the centers of mass.', 'Tubes belong to each recorded nominal center. Occupancy 1 is the boundary; reserve covers the preceding interval.'];
  if (hasRelease()) notes.push('The shared dispenser marks the declared release location. Its shape and placement behind the payload are illustrative; ascent, carrier motion and ejection are outside this replay.');
  if (attached?.finite_contact) notes.push('Finite contact shows actual saved SI target, bus and pad-tip poses. Capture-fixed display axes remain unchanged through rigid attachment; physical states are not interpolated.');
  else if (attached && attached.time_s[0] > data.elapsed_s.at(-1)) notes.push('The interval between the final approach sample and the first attachment sample is retained on the mission clock. The browser holds the last recorded sample until the next recorded state.');
  $('dataset-notes').replaceChildren(...notes.map(text => { const item = document.createElement('li'); item.textContent = text; return item; }));
}

function recordedStatus() {
  const { outcome, synthetic } = dataset, physical = entry.physical_outcome;
  if (synthetic || !physical) return { text: outcome.label, detail: outcome.success ? '' : stopReason(outcome.message), bad: !outcome.success };
  if (physical.success) return { text: 'Mission complete', detail: `${physical.attached_chaser_count} chasers attached` };
  return { text: 'Mission unfinished', detail: stopReason(outcome.message || physical.message), bad: true };
}

async function openRecording(item) {
  const generation = ++state.generation, loaded = [0, 0], total = (item.dataset_bytes || 0) + (item.lifecycle_bytes || 0);
  const progress = part => bytes => {
    if (generation !== state.generation) return;
    loaded[part] = bytes;
    const sum = loaded[0] + loaded[1];
    $('load-progress').hidden = false;
    if (total) { $('load-progress').max = total; $('load-progress').value = sum; }
    $('load-amount').textContent = `${megabyteText(sum)}${total ? ` of ${megabyteText(total)}` : ''} MB`;
  };
  const [data, attached] = await Promise.all([readRecord(item.dataset, progress(0)), item.lifecycle_href ? readRecord(item.lifecycle_href, progress(1)) : null]);
  if (generation !== state.generation) return;
  let timeline;
  try {
    if (data.schema !== 'orbexa.mission.studio.data.v1' || !data.q.length || !data.tracks.length || attached && attached.schema !== 'orbexa.lifecycle.studio.v1') throw new Error('Unsupported or empty saved record');
    timeline = missionTimeline(data, attached);
  } catch (error) { throw new LoadError('record', error.message); }
  install({ data, attached, timeline, source: item, index: 0 });
  sourceLinks(item); notesFor(data, attached);
  $('mission-subtitle').textContent = data.synthetic ? 'Synthetic physics fixture' : `${data.tracks.length} chasers · adaptive tube MPC`;
  $('speed').title = recordedClock(data) ? 'Replay speed' : 'Replay speed; 30× plays the whole record in 30 seconds because its physical time was not recorded';
  showRows($('provenance'), [['Model', data.model], ['Dynamics scope', data.dynamics_scope], ['Controller', data.controller], ['Raw data SHA-256', item.raw_sha256], ['Outcome', data.outcome.message || data.outcome.label]]);
  scene?.setCamera('mission');
  showStatus(recordedStatus());
  history.restore(); history.save(); paint();
}

/** Show the newest state that the simulator reports. A run without data yet, or a new one, clears the picture; an ended simulator does not. */
function showRun(snapshot) {
  run.snapshot = snapshot;
  const { projection: data, lifecycle: attached, job_id: job } = snapshot;
  if (state.locked) return;
  if (!job) { if (!dataset) showText($('mission-subtitle'), ''); return; }
  const fresh = job !== run.job;
  if (fresh) {
    clearMission();
    Object.assign(run, { job, signature: null });
    player.following = isActive(snapshot.status);
    showText($('mission-subtitle'), `Started ${new Date(startOf(job)).toLocaleString('en-GB', { dateStyle: 'long', timeStyle: 'short' })}`);
  }
  if (!data) return;
  if (data.schema !== 'orbexa.mission.studio.data.v1' || !data.q?.length || !data.tracks?.length ||
      attached && attached.schema !== 'orbexa.lifecycle.studio.v1') throw new Error('Unsupported local simulator projection');
  showRows($('provenance'), [['Model', data.model], ['Controller', data.controller], ['Outcome', snapshot.message || data.outcome.message], ['Source', 'Local authoritative simulator']]);
  const signature = JSON.stringify([job, data.q.length, data.q.at(-1), data.outcome, attached?.time_s.length, attached?.time_s.at(-1), attached?.finite_contact?.source_history_sha256]);
  if (signature === run.signature) { paint(); return; }
  run.signature = signature;
  const timeline = missionTimeline(data, attached), first = !dataset, { following, time } = player;
  const journey = following && !first && !lifecycle && Boolean(attached);
  const index = following && !journey ? timeline.samples.length - 1 : first ? 0 : sampleAtTime(timeline.samples, time);
  install({ data, attached, timeline, source: { key: 'envisat-live', title: 'Envisat' }, grew: !first, index });
  notesFor(data, attached);
  if (first) {
    showText($('mission-subtitle'), `${data.tracks.length} chasers · ${hasRelease() ? `start distance ${Math.hypot(...data.deployment.carrier_center_lvlh_m).toFixed(0)} m · ` : ''}${$('mission-subtitle').textContent.replace(/^S/, 's')}`);
    scene?.setCamera($('camera').value);
    history.restore();
  }
  paintPlaceholder(); paint();
  // The attached flight arrives as one record, so the page plays it from the end of the approach.
  if (journey && !window.matchMedia('(prefers-reduced-motion: reduce)').matches) player.play();
}

function openLive() {
  document.body.classList.add('live');
  $('mode').textContent = 'Live simulation on this computer, no real spacecraft';
  sourceLinks({ title: 'Envisat' });
  live = new SimulationControls({
    hasPicture: () => Boolean(dataset),
    onState: showRun,
    onStatus: showStatus,
    onRun() { player.stop(); },
    onAsk(open) { if (open) history.openLayer(() => live.keep()); else history.closeLayer(); },
    onProblem(text) { $('live-problem').hidden = !text; showText($('live-problem'), text); },
  });
}

/** Load the list of missions and open the first one, or connect to the simulator. "Try again" comes here too. */
async function open() {
  if (document.activeElement === $('retry')) $($('outcome').getClientRects().length ? 'outcome' : `tab-${state.tab}`).focus();
  $('retry').hidden = $('load-progress').hidden = true; $('load-amount').textContent = '';
  showStatus({ text: 'Loading…', detail: 'Loading the mission…' });
  try {
    const list = await readRecord('catalog.json');
    if (list.schema !== 'orbexa.mission.studio.catalog.v1' || !Array.isArray(list.entries) || !list.entries.length && list.live !== true) throw new LoadError('record', 'No recorded mission is in catalog.json');
    catalog = list; catalogText = JSON.stringify(list);
    theory.load(Array.isArray(catalog.theory) ? catalog.theory : []);
    history ??= new StudioHistory({ window, limits: viewLimits, capture: captureView, apply: restoreView });
    history.restore();
    if (state.chosenTab) showTab(state.chosenTab);
    state.chosenTab = null;
    $('mode').hidden = false;
    const item = catalog.entries[0];
    if (!item) { openLive(); return; }
    $('mode').textContent = item.completed_on ? `Simulation recorded on ${dateText(item.completed_on)}` : 'Recorded simulation';
    $('mission-title').textContent = item.title;
    await openRecording(item);
  } catch (error) {
    console.error(error);
    clearMission();
    showStatus({ text: 'Not loaded', detail: loadProblem(error), bad: true });
    $('retry').hidden = false;
  }
  $('load-progress').hidden = true; $('load-amount').textContent = '';
}

/** A control that was pressed by key and left the screen hands the focus to the tab of the place that came. */
function keepFocus(event) { if (event.detail === 0) $(`tab-${state.tab}`).focus(); }

for (const list of document.querySelectorAll('.chaser-choice')) list.addEventListener('change', () => choose(Number(list.value)));
$('camera').addEventListener('change', () => { scene?.setCamera($('camera').value); history?.save(true); });
$('speed').addEventListener('change', () => history?.save(true));
for (const id of Object.keys(VIEW_FLAGS)) $(id).addEventListener('change', () => { paint(); history?.save(true); });
for (const name of STUDIO_TABS) $(`tab-${name}`).addEventListener('click', () => showTab(name));
$('theory-select').addEventListener('change', () => { theory.show(); history?.save(true); });
$('family-evidence').addEventListener('click', event => {
  const key = new URL($('family-evidence').href).searchParams.get('theory');
  if (!key || event.ctrlKey || event.metaKey || event.shiftKey) return;
  event.preventDefault(); showTab('theory', { document: key }); keepFocus(event);
});
$('retry').addEventListener('click', open);
$('show-picture').addEventListener('click', event => { showTab('mission'); keepFocus(event); });
$('show-end').addEventListener('click', event => { player.jump(Infinity); showTab('mission', { persist: state.tab !== 'mission' }); keepFocus(event); });
$('fullscreen').addEventListener('click', toggleFull);
document.addEventListener('fullscreenchange', () => { if (!document.fullscreenElement) leaveFull(); });
document.querySelector('[role="tablist"]').addEventListener('keydown', event => {
  const step = { ArrowLeft: -1, ArrowUp: -1, ArrowRight: 1, ArrowDown: 1 }[event.key], last = STUDIO_TABS.length - 1;
  if (event.altKey || event.ctrlKey || event.metaKey || event.shiftKey || !step && !['Home', 'End'].includes(event.key)) return;
  event.preventDefault();
  const name = STUDIO_TABS[event.key === 'Home' ? 0 : event.key === 'End' ? last : (STUDIO_TABS.indexOf(state.tab) + step + last + 1) % (last + 1)];
  showTab(name); $(`tab-${name}`).focus();
});
// After a tap or click the keys belong to the page again, not to the control that was used.
let pointed = null;
document.addEventListener('pointerdown', event => { pointed = event.target; });
document.addEventListener('change', event => { if (event.target === pointed && event.target.matches('select')) event.target.blur(); });
document.addEventListener('pointerup', event => {
  const pressed = event.target.closest?.('button, label');
  setTimeout(() => { const active = document.activeElement; if (pressed?.contains(active) && active.matches('button, input[type="checkbox"]')) active.blur(); });
});

const KEYS = {
  1: () => showTab('mission'), 2: () => showTab('plots'), 3: () => showTab('theory'),
  f: toggleFull,
};
const LIVE_KEYS = { p: () => live.pause(), s: () => live.stop() };
const REPLAY_KEYS = { ' ': () => player.toggle(), ArrowLeft: () => player.step(-1), ArrowRight: () => player.step(1), Home: () => player.jump(0), End: () => player.jump(Infinity) };

/** The keys of the page, also when the focus is inside a theory document. */
function pressKey(event) {
  if (event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey) return;
  if (event.key === 'Escape' && !imageViewer.isOpen()) { leaveFull(); live?.keep(); return; }
  // Pause and Stop work wherever the focus is. Only the list of documents looks for a letter itself.
  const command = live && !event.shiftKey && !event.target.closest?.('#theory-select') && LIVE_KEYS[event.key.toLowerCase()];
  if (command) { event.preventDefault(); if (!event.repeat) command(); return; }
  if (imageViewer.isOpen() || isTypingTarget(event.target)) return;
  if (event.key === 'R' && event.shiftKey && !event.repeat && state.tab === 'mission') { event.preventDefault(); live?.run(); return; }
  if (event.shiftKey || event.key === ' ' && isPressTarget(event.target)) return;
  const act = state.tab !== 'theory' && dataset && REPLAY_KEYS[event.key] || !event.repeat && KEYS[event.key.toLowerCase()];
  if (act) { event.preventDefault(); act(); }
}
document.addEventListener('keydown', pressKey);

function tick(now) {
  player.tick(now);
  if (state.tab === 'mission' && dataset && !$('viewport').hidden) scene?.render();
  requestAnimationFrame(tick);
}
requestAnimationFrame(tick);
open();
