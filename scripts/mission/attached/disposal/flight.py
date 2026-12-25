"""flight.py: Numerical flight of an assembly without thrust to the entry interface.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.mission.attached.disposal.orbit import orbital_elements
from scipy.integrate import solve_ivp


class ThrustFreeFlight:
    """Integrate an attached assembly without thrust or control torque."""

    def __init__(self, options):
        """Store the deorbit options with the interface altitude, tolerance and step."""
        self.options = options

    def __call__(self, assembly, initial, duration):
        """Return the DOP853 solution from ``initial``.

        The flight ends after ``duration`` (s) or at the first descending crossing of
        the entry interface, which is the only event of the solution. Its packed state
        is position, velocity, quaternion and body rate.

        Raises RuntimeError if the integration fails or returns non-finite values.
        """
        mass, _, inertia = assembly.mass_properties(initial.fuel_kg)
        values = np.r_[
            initial.position_eci_m,
            initial.velocity_eci_m_s,
            initial.quaternion_body_to_eci,
            initial.angular_velocity_body_rad_s,
        ]

        def rhs(elapsed, state):
            """Return the packed-state derivative with zero thrust and torque.

            The independent variable is the elapsed time (s) since the flight start.
            """
            return assembly.derivative(
                state,
                mass,
                inertia,
                np.zeros(3),
                np.zeros(3),
                time_s=initial.time_s + elapsed,
                fuel_kg=initial.fuel_kg,
            )[0]

        def entry(_, state):
            """Return the geocentric altitude minus the entry-interface altitude (m)."""
            return (
                np.linalg.norm(state[:3])
                - assembly.earth_radius_m
                - self.options.entry_interface_altitude_m
            )

        entry.terminal, entry.direction = True, -1
        solution = solve_ivp(
            rhs,
            (0.0, duration),
            values,
            method="DOP853",
            rtol=self.options.coast_rtol,
            atol=np.r_[
                np.full(3, 1e-4), np.full(3, 1e-7), np.full(4, 1e-12), np.full(3, 1e-13)
            ],
            max_step=self.options.coast_sample_step_s,
            dense_output=True,
            events=entry,
        )
        if (
            not solution.success
            or solution.sol is None
            or not np.all(np.isfinite(solution.y))
        ):
            raise RuntimeError(f"Deorbit coast integration failed: {solution.message}")
        return solution


class EntryPerigee:
    """Predict the perigee that an assembly has when it reaches the entry interface.

    The oblateness of Earth changes the osculating perigee by several kilometers along
    one orbit, so the perigee at burn cutoff is not the perigee at entry.
    """

    def __init__(self, options):
        """Store the deorbit options and the flight that uses them."""
        self.options = options
        self.flight = ThrustFreeFlight(options)

    def __call__(self, assembly, state):
        """Return the osculating perigee radius (m) at the next descending crossing.

        The assembly flies without thrust for at most one orbital period. A state at or
        below the interface returns its own perigee radius. A flight that does not cross
        the interface returns at least the interface radius.
        """
        interface = assembly.earth_radius_m + self.options.entry_interface_altitude_m
        orbit = orbital_elements(
            state.position_eci_m, state.velocity_eci_m_s, assembly.mu_m3_s2
        )
        if orbit["radius_m"] <= interface:
            return orbit["perigee_radius_m"]
        period = (
            2 * np.pi * np.sqrt(orbit["semi_major_axis_m"] ** 3 / assembly.mu_m3_s2)
        )
        solution = self.flight(assembly, state, period)
        final = solution.y[:, -1]
        perigee = orbital_elements(final[:3], final[3:6], assembly.mu_m3_s2)[
            "perigee_radius_m"
        ]
        return perigee if len(solution.t_events[0]) else max(perigee, interface)
