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
    const chosen = this.buttons[current], row = this.row;
    if (chosen.offsetLeft < row.scrollLeft || chosen.offsetLeft + chosen.offsetWidth > row.scrollLeft + row.clientWidth) row.scrollLeft = chosen.offsetLeft - (row.clientWidth - chosen.offsetWidth) / 2;
  }
}
