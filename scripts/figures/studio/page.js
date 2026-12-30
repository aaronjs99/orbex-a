/*
 * page.js: Small helpers for page elements.
 *
 * Copyright: Aaron John Sabu
 */
export const $ = id => document.getElementById(id);

export function option(value, title) {
  const result = document.createElement('option');
  result.value = value;
  result.textContent = title;
  return result;
}

export function setLink(id, href) {
  $(id).hidden = !href;
  if (href) $(id).href = href;
  else $(id).removeAttribute('href');
}

/** Fill a description list. Rows that stay keep their elements, so a value can change many times a second. */
export function showRows(list, rows) {
  const same = list.children.length === rows.length && rows.every(([title], number) => list.children[number].firstElementChild.textContent === title);
  if (!same) list.replaceChildren(...rows.map(([title]) => {
    const row = document.createElement('div'), dt = document.createElement('dt'), dd = document.createElement('dd');
    dt.textContent = title;
    row.append(dt, dd);
    return row;
  }));
  rows.forEach(([, value], number) => { showText(list.children[number].lastElementChild, value || 'Not recorded'); });
}

/** Write a text only when it changes, so that a screen reader hears it once. */
export function showText(element, text) { if (element.textContent !== text) element.textContent = text; }

/** The width to draw for, in pixels at the normal text size: a larger text size then enlarges the whole drawing. */
export const drawingWidth = container => (container.clientWidth || 820) * 16 / parseFloat(getComputedStyle(document.documentElement).fontSize);

/** The next larger number of the 1, 2, 5 series, for the steps of an axis or a grid. */
export function roundStep(value) {
  const power = 10 ** Math.floor(Math.log10(value));
  return [1, 2, 5, 10].find(step => step * power >= value * .999) * power;
}
