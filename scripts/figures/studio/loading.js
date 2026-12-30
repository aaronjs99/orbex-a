/*
 * loading.js: Read a saved record, and say in plain words why a read failed.
 *
 * Copyright: Aaron John Sabu
 */
const SILENCE_LIMIT_MS = 30_000;

export class LoadError extends Error {
  /** kind: 'connection' when nothing arrived, 'record' when the file itself is missing or damaged. */
  constructor(kind, detail) { super(detail); this.kind = kind; }
}

export function loadProblem(error, subject = 'The mission file') {
  return error?.kind === 'connection' ? `${subject} could not be loaded. Check your connection, then try again.` :
    `${subject} is missing or damaged. Try again later.`;
}

/** Fetch text and report the bytes received so far. It gives up on the signal, or when nothing arrives for half a minute. */
export async function readText(path, onBytes, signal) {
  const controller = new AbortController(), chunks = [];
  let timer, bytes = 0;
  signal?.addEventListener('abort', () => controller.abort());
  const wait = () => { clearTimeout(timer); timer = setTimeout(() => controller.abort(), SILENCE_LIMIT_MS); };
  try {
    wait();
    const response = await fetch(path, { signal: controller.signal, cache: 'no-cache' });
    if (!response.ok) throw new LoadError('record', `${path}: HTTP ${response.status}`);
    const reader = response.body.getReader();
    for (let part = await reader.read(); !part.done; part = await reader.read()) {
      wait();
      chunks.push(part.value); bytes += part.value.length;
      onBytes?.(bytes);
    }
    return await new Blob(chunks).text();
  } catch (error) {
    throw error instanceof LoadError ? error : new LoadError('connection', `${path}: ${error.message}`);
  } finally { clearTimeout(timer); }
}

export async function readRecord(path, onBytes) {
  const text = await readText(path, onBytes);
  try { return JSON.parse(text); }
  catch (error) { throw new LoadError('record', `${path}: ${error.message}`); }
}
