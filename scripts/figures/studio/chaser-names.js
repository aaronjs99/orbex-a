/*
 * chaser-names.js: Name labels of the chasers over the 3D view.
 *
 * Copyright: Aaron John Sabu
 */
import * as THREE from 'three';
import { showText } from './page.js';

const NEAR_PX = [44, 26];

/** Names beside the chasers in the 3D view, so that color is not the only sign. The chosen chaser comes first; a name that would lie on another one waits. */
export class ChaserNames {
  constructor(layer) { this.layer = layer; this.tags = []; this.point = new THREE.Vector3(); }

  load(labels) {
    this.labels = labels;
    this.tags = labels.map(() => document.createElement('span'));
    this.layer.replaceChildren(...this.tags);
  }

  /** corner is the control in the upper right corner of the picture; no name goes under it. */
  place(bodies, selected, camera, width, height, corner) {
    const taken = [], order = this.tags.map((_, number) => number).sort((a, b) => (b === selected) - (a === selected));
    for (const number of order) {
      const tag = this.tags[number], place = bodies[number].getWorldPosition(this.point).project(camera);
      const x = (place.x + 1) / 2 * width, y = (1 - place.y) / 2 * height;
      const seen = Math.abs(place.x) < 1 && Math.abs(place.y) < 1 && place.z < 1;
      tag.hidden = !seen || taken.some(([left, top]) => Math.abs(left - x) < NEAR_PX[0] && Math.abs(top - y) < NEAR_PX[1]);
      if (tag.hidden) continue;
      taken.push([x, y]);
      tag.className = number === selected ? 'chosen' : '';
      showText(tag, number === selected ? this.labels[number] : this.labels[number].replace(/^\D+/, '') || this.labels[number]);
      const top = Math.max(y - 30, 4), beside = corner && top < corner.offsetTop + corner.offsetHeight ? corner.offsetLeft : width;
      tag.style.transform = `translate(${Math.round(Math.max(4, Math.min(x + 10, beside - tag.offsetWidth - 4)))}px, ${Math.round(top)}px)`;
    }
  }
}
