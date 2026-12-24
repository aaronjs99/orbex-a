"""arrival.py: Verify the saved fixed-deadline arrival of an approach.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.common.serialization import fingerprint
from orbexa.evidence.records.archive import semantic_sha256
from orbexa.mission.lifecycle.nonlinear.boundary import terminal_contact_speed_record
from orbexa.mission.lifecycle.nonlinear.contracts import _require
from orbexa.models.dynamics.reference_frame import ReferenceClockFrame, exact


class SavedArrival:
    """The arrival evidence of one saved approach.

    ``verify`` runs the checks in the order of the methods below. Each check raises
    ValueError when the saved evidence contradicts it.
    """

    def __init__(self, approach, clock):
        """Hold the approach result and the reference clock that it names."""
        self.approach = approach
        self.metadata = approach.metadata
        self.clock = clock

    def verify(self):
        """Check the evidence and return the record of the verified arrival."""
        arrival = self._successful_state()
        deadline = self._clock_value(arrival.get("exact_deadline"), "arrival deadline")
        entry = self._clock_value(
            arrival.get("first_admitted_exact_q"), "first terminal entry"
        )
        self._check_dwell_declaration(arrival)
        rows, navigation = self._histories()
        anchor = self._anchor_update(arrival, len(rows), deadline, entry)
        events = self._endpoint_clock(navigation)
        self._check_fixed_horizon(events[anchor], deadline)
        _require(
            entry > events[anchor],
            "terminal entry precedes the anchored update",
        )
        self._check_committed_endpoint(events[-1])
        first, dwell = self._replay_endpoints(
            rows, navigation, events, anchor, deadline
        )
        required = arrival.get("terminal_dwell_updates")
        _require(
            first == entry
            and dwell == arrival.get("final_dwell")
            and dwell >= required,
            "final whole-set dwell or first-entry lineage changed",
        )
        return {
            "method": "verified-fixed-deadline-whole-set-entry-v1",
            "exact_deadline": str(deadline),
            "first_admitted_exact_q": str(entry),
            "final_exact_q": str(events[-1]),
            "terminal_dwell_updates": required,
            "final_dwell": dwell,
            "checked_outer_endpoints": len(rows),
            "arrival_state_sha256": semantic_sha256(arrival),
            "terminal_history_sha256": semantic_sha256(rows),
            "scope": "Rechecked retained whole-set endpoint bounds, exact clock and consecutive dwell; not a new flow proof",
        }

    def _successful_state(self):
        """Return the arrival record if it names this clock and a timely entry."""
        arrival = self.metadata.get("arrival_state")
        _require(
            isinstance(self.clock, ReferenceClockFrame)
            and self.metadata.get("reference_clock_fingerprint")
            == self.clock.fingerprint,
            "arrival requires the original typed reference clock",
        )
        _require(
            isinstance(arrival, dict)
            and arrival.get("method") == "fixed-deadline-whole-set-entry-v1"
            and arrival.get("entry_by_deadline") is True
            and arrival.get("deadline_missed") is False
            and arrival.get("deadline_never_reset") is True,
            "missing or unsuccessful fixed arrival evidence",
        )
        return arrival

    def _check_dwell_declaration(self, arrival):
        """Check that the arrival and the approach declare and count the same dwell."""
        required, final = (
            arrival.get("terminal_dwell_updates"),
            arrival.get("final_dwell"),
        )
        declared, observed = (
            self.metadata.get("terminal_dwell_updates"),
            self.metadata.get("terminal_dwell_observed"),
        )
        _require(
            self._integer(required)
            and required > 0
            and self._integer(final)
            and final >= required
            and self._integer(declared)
            and self._integer(observed)
            and declared == required
            and observed == final,
            "arrival dwell declaration disagrees with the saved approach",
        )

    def _histories(self):
        """Return the terminal rows and the navigation history of every endpoint."""
        rows, navigation = (
            self.metadata.get("terminal_bound_records"),
            self.metadata.get("navigation_history"),
        )
        samples = self.approach.anom_history
        _require(
            isinstance(rows, list)
            and isinstance(navigation, list)
            and len(samples) >= 2
            and len(rows) == len(samples) - 1
            and len(navigation) == len(samples)
            and len(self.approach.sample_phase_history) == len(samples),
            "arrival history must cover every committed outer endpoint",
        )
        return rows, navigation

    def _anchor_update(self, arrival, updates, deadline, entry):
        """Return the update that fixed the deadline.

        The saved events must be exactly one anchor with this deadline and then one
        timely whole-set entry, without a missed deadline among the failures.
        """
        events = arrival.get("events")
        _require(
            isinstance(events, list)
            and all(isinstance(event, dict) for event in events),
            "arrival events must be a saved ordered list",
        )
        anchors = [event for event in events if event.get("status") == "ANCHORED"]
        entries = [
            event for event in events if event.get("status") == "WHOLE_SET_ENTRY"
        ]
        _require(
            len(anchors) == len(entries) == 1
            and len(events) == 2
            and events[0] == anchors[0]
            and events[1] == entries[0]
            and self._integer(anchors[0].get("update"))
            and 0 <= anchors[0]["update"] < updates
            and entries[0].get("by_deadline") is True
            and self._clock_value(anchors[0].get("exact_deadline"), "anchored deadline")
            == deadline
            and self._clock_value(entries[0].get("exact_q"), "entry event") == entry
            and entry <= deadline,
            "arrival was not one unchanged deadline followed by a timely whole-set entry",
        )
        _require(
            not any(
                isinstance(event, dict)
                and event.get("stage") == "ARRIVAL_DEADLINE_MISSED"
                for event in self.metadata.get("failure_events", ())
            ),
            "arrival failure evidence cannot be overridden",
        )
        return anchors[0]["update"]

    def _endpoint_clock(self, navigation):
        """Return the exact, increasing anomaly of every endpoint from navigation."""
        samples, events = self.approach.anom_history, []
        for index, nav in enumerate(navigation):
            _require(
                isinstance(nav, dict)
                and nav.get("clock_fingerprint") == self.clock.fingerprint,
                "arrival navigation clock lineage changed",
            )
            value = self._clock_value(nav.get("exact_q"), "navigation event")
            _require(
                np.isfinite(float(samples[index]))
                and abs(float(value) - float(samples[index])) <= 1e-12
                and (not events or value > events[-1]),
                "arrival event clock is stale or unordered",
            )
            events.append(value)
        return events

    def _check_fixed_horizon(self, anchor_event, deadline):
        """Check that the deadline is one declared horizon after the anchor."""
        count = self.metadata.get("horizon_steps", {}).get(
            "docking", self.metadata.get("horizon_steps", {}).get("all")
        )
        step = self.metadata.get("anom_step")
        _require(
            isinstance(step, (int, float))
            and not isinstance(step, bool)
            and np.isfinite(step)
            and step > 0
            and self._integer(count)
            and count >= 2
            and deadline == anchor_event + (count - 1) * exact(step),
            "anchored arrival deadline differs from the declared fixed horizon",
        )

    def _check_committed_endpoint(self, final_event):
        """Check that proof, physics and navigation end at the same exact event."""
        _require(
            self._clock_value(
                self.metadata.get("continuous_execution_certificate", {}).get(
                    "exact_end_anomaly"
                ),
                "committed endpoint",
            )
            == final_event
            and self._clock_value(
                self.metadata.get("actual_physical_end_exact_q"),
                "actual physical endpoint",
            )
            == final_event,
            "arrival final endpoint differs from the actual committed physical clock",
        )

    def _tolerances(self):
        """Return the declared terminal position (m) and velocity (m/rad) limits."""
        limits = (
            self.metadata.get("docking_position_tolerance"),
            self.metadata.get("docking_velocity_tolerance"),
        )
        _require(
            all(self._finite(value) and value > 0 for value in limits),
            "terminal tolerances are malformed",
        )
        return limits

    def _replay_endpoints(self, rows, navigation, events, anchor, deadline):
        """Recompute the admission of every endpoint and count the dwell.

        Outputs:
            Exact anomaly of the first admitted endpoint, or None, and the number of
            consecutive admitted endpoints at the end.
        """
        ids, dwell, first = set(self.approach.actual_trajectories), 0, None
        limits = self._tolerances()
        for index, row in enumerate(rows):
            event = events[index + 1]
            self._check_row_clock(row, event, index, anchor, deadline)
            bounds = row.get("bounds")
            _require(
                isinstance(bounds, dict) and set(bounds) == ids,
                "terminal bounds must cover the exact fleet",
            )
            admissible = self._contact_admissible(
                row, navigation[index + 1], index, anchor, ids
            )
            admissible &= self._bounds_admissible(bounds, event, limits)
            _require(
                isinstance(row.get("admitted"), bool)
                and row["admitted"] == bool(admissible),
                "terminal admitted flag disagrees with its whole-set bounds or navigation status",
            )
            dwell = dwell + 1 if admissible else 0
            _require(
                self._integer(row.get("dwell")) and row["dwell"] == dwell,
                "terminal dwell is not a consecutive endpoint count",
            )
            if admissible and first is None:
                first = event
            _require(
                event < deadline or admissible,
                "an endpoint at or after the fixed arrival deadline was not admissible",
            )
        return first, dwell

    def _check_row_clock(self, row, event, index, anchor, deadline):
        """Check the exact event of a terminal row and the deadline that it names."""
        _require(
            isinstance(row, dict)
            and self._clock_value(row.get("exact_q"), "terminal event") == event
            and np.isfinite(float(row.get("anomaly", np.nan)))
            and abs(float(row["anomaly"]) - float(event)) <= 1e-12,
            "terminal history is stale or misaligned",
        )
        saved_deadline = row.get("arrival_deadline")
        _require(
            (
                saved_deadline is None
                if index < anchor
                else self._clock_value(saved_deadline, "terminal deadline") == deadline
            ),
            "terminal deadline changed or is missing",
        )

    def _contact_admissible(self, row, navigation, index, anchor, ids):
        """Return whether the endpoint passes the rederived contact admission.

        Only a docking endpoint after the anchor can pass. Its saved certificate must
        equal the one derived again from the saved sensing.
        """
        eligible = (
            index >= anchor
            and self.approach.sample_phase_history[index + 1] == "docking"
        )
        if not eligible:
            _require(
                row.get("contact_speed_admission") is None
                and row.get("observed_goal_states") is None,
                "contact-speed admission requires an already fixed arrival anchor and docking phase",
            )
            return False
        certificate = self._contact_certificate(row, navigation, index, ids)
        saved = row.get("contact_speed_admission")
        _require(
            isinstance(saved, dict) and fingerprint(saved) == fingerprint(certificate),
            "saved contact-speed certificate differs from its exact sensed source derivation",
        )
        return navigation.get("status") == "VALID" and certificate["admissible"]

    def _contact_certificate(self, row, navigation, index, ids):
        """Derive the contact speed and reach record of one endpoint again."""
        metadata = self.metadata
        assignments = metadata.get("chaser_assignments", ())
        points = {
            value["chaser_id"]: value["docking_point_body"] for value in assignments
        }
        standoffs = {
            value["chaser_id"]: value["docking_standoff"] for value in assignments
        }
        _require(
            len(points) == len(assignments) and set(points) == ids,
            "contact-speed assigned points do not name the complete saved fleet",
        )
        diagnostic = self.approach.tube_diagnostics
        return terminal_contact_speed_record(
            navigation=navigation,
            observed_goal_states=row.get("observed_goal_states"),
            goal_bounds=row.get("moving_goal_bound"),
            centers={key: diagnostic[key]["nominal_center"][index + 1] for key in ids},
            phi={key: diagnostic[key]["phi"][index + 1] for key in ids},
            omega={key: diagnostic[key]["omega"][index + 1] for key in ids},
            lambda_gain=metadata["lambda_gain"],
            docking_points=points,
            docking_standoffs=standoffs,
            clock=self.clock,
            expected_model_fingerprint=fingerprint(
                metadata["nonlinear_physical_bounds"]
            ),
            vehicle_design=metadata["scenario"]["vehicle_design"],
            approach_bounds=row["bounds"],
        )

    def _bounds_admissible(self, bounds, event, limits):
        """Return whether every chaser's whole-set bounds meet the terminal limits.

        Inputs:
            bounds: saved position (m) and velocity (m/rad) bound per chaser.
            event: exact anomaly of the endpoint.
            limits: position (m) and velocity (m/rad) limits.
        Outputs:
            True if both limits hold and the inertial speed bound is at most 0.01 m/s.
        """
        position_limit, velocity_limit = map(exact, limits)
        rate = self.clock.interval_bounds((event, event))["rate_s_inv"].upper[0]
        admissible = True
        for bound in bounds.values():
            _require(
                isinstance(bound, dict), "terminal fleet bound must be a saved mapping"
            )
            p, v = bound.get("position_m"), bound.get("velocity_m_per_rad")
            _require(
                all(self._finite(value) and value >= 0 for value in (p, v)),
                "terminal whole-set bounds are malformed",
            )
            admissible &= (
                exact(p) <= position_limit
                and exact(v) <= velocity_limit
                and rate * (exact(p) + exact(v)) <= exact(".01")
            )
        return admissible

    @staticmethod
    def _clock_value(value, label):
        """Return the exact clock value of a saved string.

        Raises ValueError when ``value`` is not a non-empty string or cannot be
        parsed as an exact value.
        """
        _require(
            isinstance(value, str) and bool(value.strip()),
            label + " must be an exact saved clock string",
        )
        try:
            return exact(value)
        except (ValueError, TypeError, ZeroDivisionError) as error:
            raise ValueError("Nonlinear completion: malformed " + label) from error

    @staticmethod
    def _integer(value):
        """Return True when ``value`` is an int and not a bool."""
        return isinstance(value, int) and not isinstance(value, bool)

    @staticmethod
    def _finite(value):
        """Return True when ``value`` is a finite int or float and not a bool."""
        return (
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and np.isfinite(value)
        )


class ArrivalVerifier:
    """Verification of a saved arrival before the physical completion starts."""

    def __call__(self, approach, *, clock):
        """Check the saved fixed deadline and every observed terminal endpoint.

        This rechecks the retained whole-set acceptance numbers and their exact
        clock/dwell lineage. It does not replace the producer's flow certificates.
        A historical record without this evidence cannot enter physical completion.
        """
        return SavedArrival(approach, clock).verify()


verify_nonlinear_arrival = ArrivalVerifier()
