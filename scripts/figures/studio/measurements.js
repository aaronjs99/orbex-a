/*
 * measurements.js: Measurements of the chosen chaser and of the assembly at one sample.
 *
 * Copyright: Aaron John Sabu
 */
import { METRICS, distanceText, ratioText, spinText } from './wording.js';

const APPROACH_TEXT = { goal_distance_m: distanceText, tube_radius_m: distanceText, position_occupancy: ratioText, sliding_occupancy: ratioText, input_reserve_ratio: ratioText };
const kilometers = metres => `${(metres / 1000).toFixed(2)} km`;
const newtons = vector => `${Math.hypot(...vector).toFixed(3)} N`;

/** Measurements of attached flight; they belong to the whole assembly. */
export function assemblyRows(lifecycle, index) {
  return [['Angular speed', spinText(lifecycle.angular_speed_rad_s[index])], ['Propellant left, all chasers', `${lifecycle.fuel_kg[index].toFixed(3)} kg`],
    ['Altitude', kilometers(lifecycle.altitude_m[index])], ['Perigee altitude, momentary orbit', kilometers(lifecycle.perigee_altitude_m[index])],
    ['Applied force', newtons(lifecycle.applied_force_body_n[index])]];
}

/** Names and values of the measurements at one recorded sample: approach, contact of one chaser, or attached flight. */
export function measurementRows(dataset, lifecycle, sample, selected) {
  const track = dataset.tracks[selected], index = sample.index;
  if (sample.kind === 'approach') return Object.entries(METRICS).map(([key, name]) => [name, APPROACH_TEXT[key](track[key][index])]);
  if (sample.kind === 'lifecycle') return assemblyRows(lifecycle, index);
  const pad = lifecycle.finite_contact.pads[track.id];
  return [['Pad gap', distanceText(pad.gap_m[index])], ['Tip extension', distanceText(Math.hypot(...pad.extension_body_m[index]))],
    ['Bond activation', ratioText(pad.activation[index])], ['Pad force', newtons(pad.force_eci_n[index])],
    ['Pad moment', `${Math.hypot(...pad.moment_eci_nm[index]).toFixed(3)} N m`]];
}
