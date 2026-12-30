/*
 * theory-panel.js: The Theory place: one chosen document with its schematic.
 *
 * Copyright: Aaron John Sabu
 */
import { $, option, setLink } from './page.js';
import { theoryKey } from './ui-state.js';
import { loadProblem, readText } from './loading.js';
import { renderTheoryFigure } from './theory-figures.js';

/** The Theory place: one chosen document with its figure. It keeps the reading position of each document. */
export class TheoryPanel {
  /** onKey gets the keys that are pressed inside a document, because they do not reach the page. onFollow hears of a link that led to another document. */
  constructor(onKey, onFollow) {
    this.onKey = onKey; this.onFollow = onFollow; this.documents = []; this.shown = ''; this.scroll = new Map();
    this.frame = $('theory-frame');
    this.frame.addEventListener('load', () => this.arrived());
    $('theory-retry').addEventListener('click', () => { this.shown = ''; this.show(); });
  }

  load(documents) {
    this.documents = documents;
    $('theory-select').replaceChildren(...documents.map((item, index) => option(String(index), item.title)));
  }

  get chosen() { return this.documents[Number($('theory-select').value)]; }
  get key() { return theoryKey(this.chosen); }
  find(key) { return this.documents.find(item => theoryKey(item) === key); }
  choose(key) { $('theory-select').value = String(Math.max(0, this.documents.indexOf(this.find(key)))); }

  say(message, retry = false) {
    $('theory-placeholder').hidden = !message; $('theory-message').textContent = message;
    $('theory-retry').hidden = !retry;
  }

  async show() {
    const topic = this.chosen, key = this.key;
    setLink('theory-open', topic?.href);
    if (!topic) { this.frame.hidden = true; this.say('No theory document is in this Studio.'); return; }
    if (this.shown === key) return;
    try { if (this.shown) this.scroll.set(this.shown, this.frame.contentWindow.scrollY); } catch { /* A document of another origin keeps its own position. */ }
    this.shown = key; this.frame.hidden = true;
    this.say('Loading the document…');
    renderTheoryFigure($('theory-diagram'), topic.title || '');
    // A frame shows the browser's own error page, so ask for the document first.
    try { await readText(topic.href); }
    catch (error) {
      console.error(error);
      if (this.shown === key) this.say(loadProblem(error, 'The document'), true);
      return;
    }
    if (this.shown !== key) return;
    // The Back button of the browser can have brought it already. A second load would lose the reading position.
    if (this.holds(key)) this.reveal();
    // The page's own history already holds the chosen document.
    else this.frame.contentWindow.location.replace(new URL(topic.href, window.location.href));
  }

  /** Whether the frame has this document loaded. */
  holds(key) {
    try { return this.frame.contentDocument.readyState === 'complete' && theoryKey({ href: this.frame.contentWindow.location.href }) === key; }
    catch { return false; }
  }

  /** Put the chosen document on the screen, where it was left. */
  reveal() {
    this.frame.hidden = false; this.say('');
    this.frame.contentWindow.scrollTo(0, this.scroll.get(this.shown) || 0);
  }

  /** The list, the link and the schematic name the document that is on the screen. */
  follow(key) {
    this.choose(key); this.shown = key;
    setLink('theory-open', this.chosen.href);
    renderTheoryFigure($('theory-diagram'), this.chosen.title || '');
    this.onFollow();
  }

  arrived() {
    try {
      const key = theoryKey({ href: this.frame.contentWindow.location.href });
      this.frame.contentDocument.addEventListener('keydown', this.onKey);
      this.frame.contentWindow.addEventListener('pagehide', () => { if (!this.frame.hidden) this.scroll.set(key, this.frame.contentWindow.scrollY); });
      if (!this.shown || key !== this.shown) { if (!this.frame.hidden && this.find(key)) this.follow(key); return; }
      this.reveal();
    } catch { this.frame.hidden = false; this.say(''); }
  }
}
