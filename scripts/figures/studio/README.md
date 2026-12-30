# `figures/studio`

Browser pages of the Mission Studio. `figures/publishing` copies this folder into
every export.

The page has three places: Mission, Plots and Theory. They follow the screen rules in
`CLAUDE.md`: what you tap is at least 48 pixels high, the text has five sizes, and the
page holds at a width of 320 pixels and at double text size. The main sizes, spaces and
colors are variables at the top of `studio.css`. The words and units are in `wording.js`.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `vendor/` | Pinned Three.js and KaTeX files with their licenses and SHA-256 manifest. | none | `chaser-names.js`, `figures/publishing`, `index.html`, `lifecycle-scene.js`, `lifecycle.html`, `lifecycle.js`, `scene.js`, `spacecraft.js`, `theory.js` |
| `app.js` | Studio page: opens a mission, keeps the view state and joins the parts below. | `charts.js`, `figure-gallery.js`, `image-viewer.js`, `lifecycle-frame.js`, `lifecycle-scene.js`, `live-controls.js`, `loading.js`, `measurements.js`, `mission-timeline.js`, `page.js`, `phase-row.js`, `player.js`, `recorder.js`, `scene-export.js`, `scene.js`, `theory-panel.js`, `tube-detail.js`, `ui-state.js`, `wording.js` | `index.html` |
| `charts.js` | Plots at the recorded samples; a tap moves the mission time. | `page.js`, `wording.js` | `app.js` |
| `chaser-names.js` | Name labels of the chasers over the 3D view. | `page.js`, `vendor/` | `scene.js` |
| `figure-gallery.js` | List of the exported figures of a mission. | none | `app.js` |
| `image-viewer.js` | Dialog that enlarges a figure. | none | `app.js`, `theory.js` |
| `index.html` | Markup of the Studio page. | `app.js`, `studio.css`, `theory-figures.css`, `vendor/` | `cli`, `figures/publishing` |
| `lifecycle-frame.js` | Shows `lifecycle.html` in the Studio when a lifecycle record has no finite-contact data. | `lifecycle.html`, `page.js` | `app.js` |
| `lifecycle-scene.js` | 3D contact and attached-flight view from saved poses. | `mission-timeline.js`, `spacecraft.js`, `vendor/` | `app.js`, `lifecycle.js` |
| `lifecycle.html` | Markup of the attached-flight page. | `lifecycle.js`, `studio.css`, `vendor/` | `lifecycle-frame.js` |
| `lifecycle.js` | Attached-flight page logic: assembly and orbit views of one saved record. | `lifecycle-scene.js`, `loading.js`, `measurements.js`, `mission-timeline.js`, `page.js`, `recorder.js`, `spacecraft.js`, `vendor/`, `wording.js` | `lifecycle.html` |
| `live-client.js` | Connection to the live service on this computer. It connects again by itself. | `service` | `live-controls.js` |
| `live-controls.js` | Values, Run, Pause and Stop of the live service, and the state that it reports. | `live-client.js`, `page.js`, `wording.js` | `app.js` |
| `loading.js` | Reads a saved record with progress, and says in plain words why a read failed. | none | `app.js`, `lifecycle.js`, `scene-export.js`, `theory-panel.js` |
| `measurements.js` | Measurements of the chosen chaser and of the assembly at one sample. | `wording.js` | `app.js`, `lifecycle.js` |
| `mission-timeline.js` | Approach, contact and attached-flight samples on one clock. | none | `app.js`, `lifecycle-scene.js`, `lifecycle.js`, `phase-row.js`, `player.js`, `scene.js` |
| `page.js` | Small helpers for page elements. | none | `app.js`, `charts.js`, `chaser-names.js`, `lifecycle-frame.js`, `lifecycle.js`, `live-controls.js`, `phase-row.js`, `player.js`, `scene-export.js`, `scene.js`, `theory-figures.js`, `theory-panel.js`, `theory-tube.js` |
| `phase-row.js` | Row of the mission phases; a tap jumps to the start of a phase. | `mission-timeline.js`, `page.js`, `wording.js` | `app.js` |
| `player.js` | Play, steps, time slider and speed of the replay. | `mission-timeline.js`, `page.js`, `wording.js` | `app.js` |
| `recorder.js` | Records a scene as a captioned video that the browser downloads, and describes it: the frames drawn, the SHA-256 of the video, and the source digests that the page supplies. | none | `app.js`, `lifecycle.js`, `scene-export.js` |
| `scene-export.js` | Video export of the replay with progress and cancel. | `loading.js`, `page.js`, `recorder.js` | `app.js` |
| `scene.js` | 3D approach view: target, chasers, paths, tubes and cameras. | `chaser-names.js`, `mission-timeline.js`, `page.js`, `spacecraft.js`, `vendor/` | `app.js` |
| `spacecraft.js` | Target model and the star background. | `vendor/` | `lifecycle-scene.js`, `lifecycle.js`, `scene.js` |
| `studio.css` | Styles of the Studio, attached-flight and theory pages. | none | `figures/publishing`, `index.html`, `lifecycle.html` |
| `theory-figures.css` | Styles of the theory schematics. | none | `index.html` |
| `theory-figures.js` | Theory schematics with illustrative dimensions. | `page.js`, `theory-tube.js` | `theory-panel.js` |
| `theory-panel.js` | The Theory place: one chosen document with its schematic. | `loading.js`, `page.js`, `theory-figures.js`, `ui-state.js` | `app.js` |
| `theory-tube.js` | Adjustable sliding-tube schematic. | `page.js` | `theory-figures.js` |
| `theory.js` | Mathematics and figure viewer of the exported theory pages. | `image-viewer.js`, `vendor/` | `figures/publishing` |
| `tube-detail.js` | Magnified position error of the chosen chaser inside its tube. | none | `app.js` |
| `ui-state.js` | View state in the page address and browser history. | none | `app.js`, `theory-panel.js` |
| `wording.js` | Words, units and numbers as the Studio shows them. | none | `app.js`, `charts.js`, `lifecycle.js`, `live-controls.js`, `measurements.js`, `phase-row.js`, `player.js` |
