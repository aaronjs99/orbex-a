/*
 * figure-gallery.js: List of the exported figures of a mission.
 *
 * Copyright: Aaron John Sabu
 */
const TITLES = {
  'nonlinear_navigation.png': 'Navigation error',
  'nonlinear_navigation_allowance.png': 'Navigation allowance',
  'nonlinear_tubes_bandwidth.png': 'Tubes & bandwidth',
  'nonlinear_physical_set_widths.png': 'Parameter bounds',
  'nonlinear_execution_timeline.png': 'Control & timing',
  'nonlinear_command_timing.png': 'Command timing',
};

/** The saved figures of a mission as links; the image viewer enlarges them. */
export function renderFigures(container, figures = []) {
  const seen = new Set();
  container.replaceChildren(...figures.filter(figure => {
    if (typeof figure?.href !== 'string' || seen.has(figure.href)) return false;
    seen.add(figure.href); return true;
  }).map(figure => {
    const title = TITLES[figure.href.split('/').at(-1)] || figure.title || 'Figure';
    const link = document.createElement('a'), image = document.createElement('img'), caption = document.createElement('span');
    link.href = figure.href; link.setAttribute('aria-haspopup', 'dialog');
    link.setAttribute('aria-label', `Enlarge ${title}`);
    link.dataset.figureTitle = title;
    image.src = figure.href; image.alt = figure.title || 'Figure'; image.loading = 'lazy'; image.decoding = 'async';
    caption.textContent = title;
    link.append(image, caption); return link;
  }));
}
