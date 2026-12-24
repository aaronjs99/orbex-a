# Offline display dependencies

This folder holds Three.js 0.186.1 and KaTeX 0.19.0, copied at fixed versions from the
npm registry. `manifest.json` records the registry address and integrity hash of each
package and the SHA-256 of each file. Both packages use the MIT license, and the
upstream license text is in each folder.

The exported Studio holds its own copy of both, so it requests no library from another
site. ORBEX-A computes the mission geometry from recorded numbers; these libraries only
display it.

The copies are complete, including the WOFF and TTF fonts that a current browser does not
load, so each folder can be compared with the published package.

Upstream documentation: https://threejs.org/manual/en/installation.html and
https://katex.org/docs/autorender .

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `katex/` | KaTeX 0.19.0, which typesets the mathematics of the theory pages: scripts, style sheet, fonts and license. | none | `figures/publishing`, `theory.js` |
| `three/` | Three.js 0.186.1, which draws the 3D scenes: core, module, orbit controls and license. | none | `index.html`, `lifecycle-scene.js`, `lifecycle.html`, `lifecycle.js`, `scene.js`, `spacecraft.js` |
| `manifest.json` | Version, registry address, integrity hash and SHA-256 of every file of both packages. | none | none |
