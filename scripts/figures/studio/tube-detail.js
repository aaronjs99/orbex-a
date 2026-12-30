/*
 * tube-detail.js: Magnified position error of the chosen chaser inside its tube.
 *
 * The main scene keeps the physical dimensions.
 *
 * Copyright: Aaron John Sabu
 */
const lengthLabel = value => !Number.isFinite(value) ? 'Not recorded' : Math.abs(value) < .001 ? `${(value * 1e6).toPrecision(3)} µm` : Math.abs(value) < 1 ? `${(value * 1000).toPrecision(3)} mm` : `${value.toPrecision(3)} m`;

export class TubeDetail {
  constructor(container) {
    this.container = container;
    this.title = document.createElement('div');
    this.title.className = 'tube-detail-title';
    this.canvas = document.createElement('canvas');
    this.canvas.setAttribute('role', 'img');
    this.legend = document.createElement('div');
    this.legend.className = 'tube-detail-legend';
    container.append(this.title, this.canvas, this.legend);
    new ResizeObserver(() => { if (this.shown) this.draw(...this.shown); }).observe(container);
  }

  update(track, index, visible) {
    const center = track?.center?.[index], omega = track?.omega?.[index], actual = track?.states?.[index];
    const valid = center?.length === 3 && omega?.length === 3 && actual?.length >= 3 &&
      [...center, ...omega, ...actual.slice(0, 3)].every(Number.isFinite) && omega.every(value => value >= 0);
    this.container.hidden = !visible || !valid;
    this.shown = null;
    if (!visible || !valid) return;
    const error = actual.slice(0, 3).map((value, axis) => value - center[axis]), radius = Math.hypot(...omega);
    this.title.textContent = radius === 0 ? 'Initial tube · point' : `Tube detail · radius ${lengthLabel(radius)}`;
    this.legend.textContent = radius === 0 ? 'It grows after the release.' : `● Actual  ○ Nominal · magnified. Half widths: ${omega.map(lengthLabel).join(' / ')}`;
    this.canvas.setAttribute('aria-label', `${track.label} magnified position tube, half widths ${omega.map(lengthLabel).join(', ')}, position error ${error.map(lengthLabel).join(', ')}. The physical scene remains at true scale.`);
    this.shown = [omega, error, track.color];
    this.draw(...this.shown);
  }

  /** Draw at the size on the screen, so that the letters keep the text size of the page. */
  draw(omega, error, color) {
    const width = this.canvas.clientWidth, height = Math.round(width * .55), density = Math.max(2, window.devicePixelRatio || 1);
    if (!width) return;
    this.canvas.width = width * density; this.canvas.height = height * density;
    const letter = parseFloat(getComputedStyle(this.title).fontSize), context = this.canvas.getContext('2d');
    context.scale(density, density);
    const corners = Array.from({ length: 8 }, (_, bit) => omega.map((value, axis) => (bit & (1 << axis) ? 1 : -1) * value));
    const project = row => [(row[0] - row[1]) * .75, (row[0] + row[1]) * .35 - row[2]];
    const extent = Math.max(...[...corners, error].map(project).flat().map(Math.abs), 1e-15);
    const scale = Math.min(width * .37, height * .4) / extent;
    const point = row => { const p = project(row); return [width / 2 + p[0] * scale, height / 2 + p[1] * scale]; };
    const line = (from, to, stroke, lineWidth) => {
      context.beginPath(); context.moveTo(...point(from)); context.lineTo(...point(to));
      context.strokeStyle = stroke; context.lineWidth = lineWidth; context.stroke();
    };
    corners.forEach((corner, bit) => { for (const axis of [1, 2, 4]) if (!(bit & axis)) line(corner, corners[bit | axis], color, 1.5); });
    context.font = `${letter}px Segoe UI, sans-serif`;
    ['X', 'Y', 'Z'].forEach((label, axis) => {
      const tip = [0, 0, 0]; tip[axis] = extent * .7;
      line([0, 0, 0], tip, '#8ba0b5', 1);
      const [x, y] = point(tip); context.fillStyle = '#c3d1de'; context.fillText(label, x + 4, y - 4);
    });
    const dot = (row, filled, stroke) => {
      context.beginPath(); context.arc(...point(row), 4, 0, Math.PI * 2);
      context.strokeStyle = context.fillStyle = stroke; context.lineWidth = 1.5;
      if (filled) context.fill(); else context.stroke();
    };
    dot([0, 0, 0], false, '#e5edf5');
    dot(error, true, color);
  }
}
