/*
 * scene-export.js: Video export of the replay with progress and cancel.
 *
 * Copyright: Aaron John Sabu
 */
import { $ } from './page.js';
import { loadProblem, readText } from './loading.js';
import { SceneVideoExporter, downloadVideo, sha256Bytes } from './recorder.js';

/** Export of the replay as a video, bound to the exact saved record that it shows. */
export class SceneExport {
  /** source() gives what to record; lock(true) keeps the page still meanwhile; show(index) puts one sample on the screen. */
  constructor({ source, lock, show }) {
    Object.assign(this, { source, lock, show });
    this.abort = this.recordUrl = null;
    this.ending = false;
    $('export-scene').addEventListener('click', event => this.run(event.detail === 0));
    $('cancel-export').addEventListener('click', () => this.cancel());
  }

  cancel() { this.abort?.abort(); }

  /** Forget the last export when another mission is on the screen. */
  clear() {
    // A run that started during the export comes up as the export ends. The result stays, named as the earlier run's.
    if (this.ending) { $('export-status').prepend('Earlier run: '); return; }
    if (this.recordUrl) URL.revokeObjectURL(this.recordUrl);
    this.recordUrl = null;
    $('export-status').textContent = '';
  }

  progress(percent) {
    $('export-progress').hidden = percent === null;
    $('export-progress').value = percent ?? 0;
    $('export-percent').textContent = percent === null ? '' : `${percent} %`;
  }

  async binding({ catalog, catalogText, entry, dataset, lifecycle, timeline }) {
    const text = await readText('catalog.json', null, this.abort.signal).catch(error => { throw new Error(loadProblem(error, 'The list of missions')); });
    if (JSON.stringify(JSON.parse(text)) !== catalogText) throw new Error('The mission on the site has changed. Load the page again, then export.');
    return { entry_key: entry.key, catalog_sha256: await sha256Bytes(text),
      asset_version: catalog.asset_version, approach_raw_sha256: entry.raw_sha256 ?? null,
      dataset_sha256: await sha256Bytes(JSON.stringify(dataset)), timeline_sha256: await sha256Bytes(JSON.stringify(timeline.samples)),
      lifecycle_projection_sha256: lifecycle ? await sha256Bytes(JSON.stringify(lifecycle)) : null,
      approach_canonical_sha256: lifecycle?.approach_canonical_sha256 ?? null,
      lifecycle_canonical_sha256: lifecycle?.lifecycle_canonical_sha256 ?? null,
      finite_contact_history_sha256: lifecycle?.finite_contact?.source_history_sha256 ?? null };
  }

  /** byKey: the export was started from the keyboard, so the focus follows the button that takes its place. */
  async run(byKey) {
    const source = this.source();
    if (!source || this.abort) return;
    const { scene, dataset, timeline, entry, whole, camera } = source;
    this.abort = new AbortController();
    this.lock(true); this.clear();
    $('export-scene').hidden = true; $('cancel-export').hidden = false;
    if (byKey) $('cancel-export').focus();
    $('export-status').textContent = 'Exporting the video. This takes about 20 seconds. Keep this page in front.';
    this.progress(0);
    try {
      const data = whole ? { elapsed_s: timeline.samples.map(sample => sample.time), phases: timeline.samples.map(sample => sample.phase) } : dataset;
      const output = await new SceneVideoExporter().record(scene, data, entry.title, {
        signal: this.abort.signal, sourceBinding: await this.binding(source),
        onFrame: index => {
          const { chaser, caption } = this.show(index);
          return { ...(whole ? timeline.samples[index] : { kind: 'approach', index, phase: dataset.phases[index] }), selected_chaser: chaser, camera_view: camera, caption };
        },
        onProgress: percent => this.progress(percent),
      });
      downloadVideo(output.blob, `ORBEX-A-${entry.key}-scene.${output.extension}`);
      this.recordUrl = URL.createObjectURL(new Blob([JSON.stringify(output.provenance, null, 2) + '\n'], { type: 'application/json' }));
      const record = document.createElement('a');
      record.href = this.recordUrl; record.download = `ORBEX-A-${entry.key}-recording.json`; record.textContent = 'Recording data';
      $('export-status').replaceChildren('The video is ready. Look in your downloads. ', record);
    } catch (error) {
      $('export-status').textContent = this.abort.signal.aborted ? 'Export cancelled. No file was saved.' : error.message;
    } finally {
      this.abort = null;
      this.progress(null);
      $('export-scene').hidden = false; $('cancel-export').hidden = true;
      if (byKey) $('export-scene').focus();
      this.ending = true; this.lock(false); this.ending = false;
    }
  }
}
