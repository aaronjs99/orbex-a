/*
 * theory.js: Mathematics and figure viewer of an exported theory page.
 *
 * It only formats mathematics that is already in the document.
 *
 * Copyright: Aaron John Sabu
 */
import('./image-viewer.js').then(({ installImageViewer }) => installImageViewer(document));
document.addEventListener('DOMContentLoaded', () => {
  if (typeof renderMathInElement !== 'function') return;
  renderMathInElement(document.body, {
    delimiters: [{left: '$$', right: '$$', display: true}, {left: '\\[', right: '\\]', display: true}, {left: '\\(', right: '\\)', display: false}, {left: '$', right: '$', display: false}],
    throwOnError: false, trust: false,
  });
});
