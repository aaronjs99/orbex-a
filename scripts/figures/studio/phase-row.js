/*
 * phase-row.js: Row of the mission phases; a tap jumps to the start of a phase.
 *
 * Copyright: Aaron John Sabu
 */
import { $ } from './page.js';
import { phaseNames } from './mission-timeline.js';
import { timeText } from './wording.js';

/** The phases of the mission in one row. A tap jumps to the start of a phase. */
export class PhaseRow {
  constructor(onJump) { this.onJump = onJump; this.row = $('mission-phases'); this.buttons = []; this.current = -1; }

  clear() { this.row.replaceChildren(); this.buttons = []; this.phases = []; this.current = -1; }

  load(phases, hasRelease) {
    const names = phaseNames(phases, hasRelease), same = names.length === this.buttons.length && names.every((name, number) => this.buttons[number].textContent === name);
    this.phases = phases;
    if (same) return;
    this.current = -1;
    this.buttons = names.map((name, number) => {
      const button = document.createElement('button');
      button.type = 'button'; button.textContent = name;
      button.title = `Jump to ${timeText(phases[number].time)}`;
      button.addEventListener('click', () => this.onJump(this.phases[number].index));
      // Only for the keyboard: a row that moves under the pointer would lose the click.
      button.addEventListener('focus', () => { if (button.matches(':focus-visible')) this.reveal(button); });
      return button;
    });
    this.row.replaceChildren(...this.buttons);
  }

  paint(index, locked) {
    const current = this.phases.findLastIndex(phase => phase.index <= index);
    for (const button of this.buttons) button.disabled = locked;
    if (current === this.current) return;
    this.current = current;
    this.buttons.forEach((button, number) => { if (number === current) button.setAttribute('aria-current', 'true'); else button.removeAttribute('aria-current'); });
    this.reveal(this.buttons[current]);
  }

  /** Scroll the row so that the whole button shows beside the sticky "Jump to". */
  reveal(button) {
    // The first button starts where the label ends.
    const row = this.row, lead = this.buttons[0].offsetLeft, from = button.offsetLeft - lead;
    if (from >= row.scrollLeft && button.offsetLeft + button.offsetWidth <= row.scrollLeft + row.clientWidth) return;
    row.scrollLeft = from - Math.max(0, row.clientWidth - lead - button.offsetWidth) / 2;
  }
}
