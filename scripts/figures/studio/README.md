# `figures/studio`

Browser pages of the Mission Studio. `figures/publishing` copies this folder into
every export.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `vendor/` | Pinned Three.js and KaTeX files with their licenses and SHA-256 manifest. | none | `figures/publishing`, `index.html`, `lifecycle-scene.js`, `lifecycle.html`, `lifecycle.js`, `scene.js`, `spacecraft.js`, `theory.js` |
| `app.js` | Studio page logic: one mission clock, tabs, live snapshots and video export. | `charts.js`, `image-viewer.js`, `lifecycle-scene.js`, `lifecycle.html`, `live-client.js`, `mission-timeline.js`, `recorder.js`, `scene.js`, `theory-figures.js`, `tube-detail.js`, `ui-state.js` | `index.html` |
| `charts.js` | Metric charts at the recorded samples. | none | `app.js` |
| `image-viewer.js` | Dialog that enlarges a figure. | none | `app.js`, `theory.js` |
| `index.html` | Markup of the Studio page. | `app.js`, `studio.css`, `theory-figures.css`, `vendor/` | `cli`, `figures/publishing` |
| `lifecycle-scene.js` | 3D contact and attached-flight view from saved poses. | `mission-timeline.js`, `spacecraft.js`, `vendor/` | `app.js`, `lifecycle.js` |
| `lifecycle.html` | Markup of the attached-flight page; the Studio shows it in a frame when a lifecycle record has no finite-contact data. | `lifecycle.js`, `studio.css`, `vendor/` | `app.js` |
| `lifecycle.js` | Attached-flight page logic: assembly and orbit views of one saved record. | `lifecycle-scene.js`, `mission-timeline.js`, `recorder.js`, `spacecraft.js`, `vendor/` | `lifecycle.html` |
| `live-client.js` | Connection to the live service on this computer, and its controls. | `service` | `app.js` |
| `mission-timeline.js` | Approach, contact and attached-flight samples on one clock. | none | `app.js`, `lifecycle-scene.js`, `lifecycle.js`, `scene.js` |
| `recorder.js` | Records a scene as a captioned video that the browser downloads, and describes it: the frames drawn, the SHA-256 of the video, and the source digests that the page supplies. | none | `app.js`, `lifecycle.js` |
| `scene.js` | 3D approach view: target, chasers, paths, tubes and cameras. | `mission-timeline.js`, `spacecraft.js`, `vendor/` | `app.js` |
| `spacecraft.js` | Target models and the star background. | `vendor/` | `lifecycle-scene.js`, `lifecycle.js`, `scene.js` |
| `studio.css` | Styles of the Studio, attached-flight and theory pages. | none | `figures/publishing`, `index.html`, `lifecycle.html` |
| `theory-figures.css` | Styles of the theory schematics. | none | `index.html` |
| `theory-figures.js` | Theory schematics with illustrative dimensions. | `theory-tube.js` | `app.js` |
| `theory-tube.js` | Adjustable sliding-tube schematic. | none | `theory-figures.js` |
| `theory.js` | Mathematics and figure viewer of the exported theory pages. | `image-viewer.js`, `vendor/` | `figures/publishing` |
| `tube-detail.js` | Magnified position error of the selected chaser inside its tube. | none | `app.js` |
| `ui-state.js` | View state in the page address and browser history. | none | `app.js` |
