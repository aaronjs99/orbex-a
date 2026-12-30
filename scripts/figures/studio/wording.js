/*
 * wording.js: Words, units and numbers as the Studio shows them.
 *
 * No page elements and no state.
 *
 * Copyright: Aaron John Sabu
 */
/** One name for each measurement, the same on every screen. */
export const METRICS = Object.freeze({
  goal_distance_m: 'Goal distance', tube_radius_m: 'Tube radius', position_occupancy: 'Position occupancy',
  sliding_occupancy: 'Sliding occupancy', input_reserve_ratio: 'Input reserve ratio',
});

const recorded = (value, text) => Number.isFinite(value) ? text(value) : 'Not recorded';

export const distanceText = value => recorded(value, metres =>
  Math.abs(metres) < .01 ? `${(metres * 1000).toFixed(2)} mm` : `${metres.toFixed(3)} m`);
export const ratioText = value => recorded(value, ratio => ratio.toFixed(3));
export const spinText = value => recorded(value, rad_s => `${Number((rad_s * 180 / Math.PI).toPrecision(3))} °/s`);
export const megabyteText = bytes => (bytes / 1e6).toFixed(1);
export const dateText = iso => new Date(iso + 'T00:00:00Z').toLocaleDateString('en-GB', { day: 'numeric', month: 'long', year: 'numeric', timeZone: 'UTC' });

/** 44.2 s, or 297 min 44.2 s. A whole number of minutes has no seconds when no digits are asked for. */
export function timeText(seconds, digits = 1) {
  const rounded = Number(seconds.toFixed(digits)), minutes = Math.floor(rounded / 60), rest = (rounded % 60).toFixed(digits);
  if (!minutes) return `${rest} s`;
  return !digits && rest === '0' ? `${minutes} min` : `${minutes} min ${rest} s`;
}

// The first match gives the cause; the step limit is named last because it follows most other causes.
const STOP_REASONS = [
  [/Two chasers come too close|whole-set peer separation/, 'The chasers would come too close to each other, so the flight did not begin. A larger chaser spacing avoids this.'],
  [/INITIAL_REFUGE_REFUSED/, 'No safe fallback plan was found at the start, so the flight did not begin.'],
  [/ENGINES_STOPPED/, 'The fleet stopped its engines in a drift that keeps clear of the target.'],
  [/MODEL_MEMBERSHIP_REFUTED/, 'The measurements fit none of the declared physical models.'],
  [/ARRIVAL_DEADLINE_MISSED/, 'The fleet missed its fixed arrival time.'],
  [/EXECUTION_REFUSED|ASSUMPTION_VIOLATION/, 'A step could not be proved safe, so the flight stopped before it.'],
  [/exited without|isolation failed/, 'The computation ended without a result.'],
  [/fuel_exhausted|insufficient.*propellant|propellant.*insufficient/, 'A chaser ran out of propellant.'],
  [/^attachment|finite_contact|final_chaser/, 'The chasers did not lock onto the target.'],
  [/^detumbling/, 'The spin of the target was not stopped.'],
  [/^deorbit/, 'The disposal burn did not reach its goal.'],
  [/update_budget/, 'The fleet did not arrive within the allowed number of steps.'],
];

/** Say why a mission ended early in plain words. The exact message stays in the record. */
export function stopReason(message) {
  return STOP_REASONS.find(([pattern]) => pattern.test(message || ''))?.[1] || 'The simulation ended before the mission was complete.';
}
