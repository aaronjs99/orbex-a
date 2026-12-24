"""journal.py: Bind and authenticate the complete saved nonlinear hold journal.

Authentication yields one hold at a time so resource checks remain interleaved
with journal checks in their original execution order.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from fractions import Fraction
from itertools import combinations, zip_longest

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.common.serialization import digest, fingerprint, plain
from orbexa.control.fallback.refuge import fingerprint as exact_fingerprint
from orbexa.evidence.records.archive import (
    HOLD_INDEX_SCHEMA,
    NonlinearHoldArchive,
    hold_index,
    semantic_sha256,
)
from orbexa.mission.lifecycle.nonlinear.boundary import capture_truth_from_nonlinear
from orbexa.mission.lifecycle.nonlinear.contracts import (
    _box,
    _compact_hold,
    _identity,
    _pairs,
    _require,
)
from orbexa.models.dynamics.reference_frame import ReferenceClockFrame, exact
from orbexa.models.dynamics.relative import NonlinearModelBounds


@dataclass(frozen=True)
class NonlinearJournalBinding:
    """Model, clock, hold records and identities bound to one approach."""

    model: NonlinearModelBounds
    clock: ReferenceClockFrame
    records: NonlinearHoldArchive | tuple[dict, ...]
    source_hash: str
    journal_hash: str
    actuator_id: str
    sensor_id: str

    @classmethod
    def from_approach(
        cls,
        approach,
        *,
        model,
        clock,
        hold_records,
        expected_actuator_id,
        expected_sensor_id,
    ):
        """Bind a full hold journal to the approach that saved its compact form.

        Checks that the journal is non-empty, has the same number of holds as the
        approach's fleet_hold_records, and that each hold projects to the saved
        compact record.

        Inputs:
            approach: recorded approach result.
            model, clock: physical model and reference clock.
            hold_records: NonlinearHoldArchive or sequence of full hold records.
            expected_actuator_id, expected_sensor_id: identities every hold must carry.

        Outputs:
            NonlinearJournalBinding with the source and journal hashes. Raises
            ValueError on any mismatch; the endpoint check of
            ``capture_truth_from_nonlinear`` also propagates.
        """
        capture_truth_from_nonlinear(approach, model=model, clock=clock)
        records = (
            hold_records
            if isinstance(hold_records, NonlinearHoldArchive)
            else tuple(copy.deepcopy(plain(record)) for record in hold_records)
        )
        _require(len(records) > 0, "complete full nonlinear hold records are required")
        saved = approach.metadata.get("fleet_hold_records", ())
        _require(
            len(saved) == len(records),
            "full journal hold count differs from the saved approach",
        )
        for row, value in zip_longest(records, saved):
            projection = (
                None
                if row is None or value is None
                else hold_index(row)
                if value.get("schema") == HOLD_INDEX_SCHEMA
                else _compact_hold(row)
            )
            _require(
                row is not None
                and value is not None
                and digest(projection) == digest(value),
                "full journal differs from the saved compact approach",
            )
        source_hash = semantic_sha256(vars(approach))
        journal_hash = cls._journal_hash(records)
        actuator_id = _identity(expected_actuator_id, "actuator realization")
        sensor_id = _identity(expected_sensor_id, "sensor profile")

        return cls(
            model, clock, records, source_hash, journal_hash, actuator_id, sensor_id
        )

    def timeline(self, approach):
        """Recheck the binding and return the journal timeline.

        Raises ValueError when the approach or journal hash changed, not every hold
        was admitted by the continuous execution certificate, the release clock
        differs from the first sample, or the saved anomaly history or fleet
        trajectories are invalid.
        """
        _require(
            semantic_sha256(vars(approach)) == self.source_hash
            and self._journal_hash(self.records) == self.journal_hash,
            "bound approach or full journal changed",
        )
        metadata, ids = approach.metadata, tuple(approach.actual_trajectories)
        certificate = metadata["continuous_execution_certificate"]
        _require(
            certificate.get("method") == "nonlinear-sensed-fleet-admission-v1"
            and certificate.get("all_intervals_certified") is True
            and certificate.get("admitted_fleet_holds") == len(self.records),
            "not every retained hold was admitted",
        )
        start = exact(metadata["fleet_hold_records"][0]["exact_start"])
        end = exact(certificate["exact_end_anomaly"])
        _require(
            abs(float(start) - float(approach.anom_history[0])) < 1e-10,
            "journal release clock changed",
        )
        samples = np.asarray(approach.anom_history, dtype=float)
        _require(
            samples.ndim == 1
            and len(samples) >= 2
            and np.all(np.isfinite(samples))
            and np.all(np.diff(samples) > 0)
            and all(
                np.asarray(approach.actual_trajectories[key]).shape == (len(samples), 6)
                for key in ids
            ),
            "saved actual fleet timeline is invalid",
        )
        return NonlinearJournalTimeline(ids, start, end, samples)

    @staticmethod
    def _journal_hash(records):
        """Return the identity of an archive or the digest of the hold records."""
        return (
            records.identity
            if isinstance(records, NonlinearHoldArchive)
            else digest(records)
        )


@dataclass(frozen=True)
class NonlinearJournalTimeline:
    """Fleet ids, exact start and end anomaly, and saved sample anomalies."""

    ids: tuple[str, ...]
    start: Fraction
    end: Fraction
    samples: np.ndarray


@dataclass(frozen=True)
class AuthenticatedNonlinearHold:
    """One authenticated hold: exact anomaly interval, input boxes and delivered
    inputs per chaser.
    """

    exact_start: Fraction
    exact_end: Fraction
    input_boxes: dict[str, IntervalBox]
    actual_inputs: dict[str, tuple]

    def input_box(self, agent_id):
        """Check delivered support at the original per-body resource boundary."""
        box = self.input_boxes[agent_id]
        _require(
            box.contains(IntervalBox.point(self.actual_inputs[agent_id])),
            agent_id + ": delivered actuator value escapes its support",
        )
        return box


class HoldJournalAuthenticator:
    """Checks of every hold of one bound journal against the saved approach.

    A failed check raises ValueError.
    """

    def __init__(self, approach, binding, timeline, body_radii):
        """Derive the bodies, separations and target model that each hold must cover.

        Inputs:
            approach: recorded approach result.
            binding: NonlinearJournalBinding.
            timeline: result of ``NonlinearJournalBinding.timeline``.
            body_radii: required minimum bus radius per chaser (m).
        """
        self.approach, self.binding = approach, binding
        self.timeline, self.body_radii = timeline, body_radii
        self.component_ids = tuple(
            value["id"] for value in approach.target["geometry"]["components"]
        )
        self.separations = {
            ("target_component", key, component)
            for key in timeline.ids
            for component in self.component_ids
        }
        self.separations.update(
            ("peer", *sorted(pair)) for pair in combinations(timeline.ids, 2)
        )
        target_model = dict(approach.metadata["nonlinear_physical_bounds"])
        for key in (
            "sigma_chaser",
            "relative_position_limit_m",
            "relative_velocity_limit_m_per_rad",
        ):
            target_model.pop(key)
        self.target_id = fingerprint(target_model)
        self.decision_ids = set()

    def holds(self):
        """Yield each authenticated hold in order.

        A check runs when the generator reaches its hold. The journal must end exactly
        at the timeline end with every saved sample used.
        """
        _require(
            any(
                self.binding.sensor_id in row.get("sensor_fingerprints", ())
                for row in self.approach.metadata["navigation_history"]
            ),
            "journal sensor source was never accepted by navigation",
        )
        q, sample_index = self.timeline.start, 1
        for row in self.binding.records:
            end = self._check_clock(row, q)
            self._check_decision(row, end)
            self._check_geometry(row["decision"]["geometry"], q, end)
            self._check_source(row)
            boxes = {
                key: _box(value, 3) for key, value in row["decision"]["applied_inputs"]
            }
            actual = _pairs(
                row["actual_input_at_start"],
                self.timeline.ids,
                "delivered actuator input",
            )
            sample_index = self._match_sample(row, end, sample_index)
            yield AuthenticatedNonlinearHold(q, end, boxes, actual)
            q = end
        _require(
            q == self.timeline.end and sample_index == len(self.timeline.samples),
            "full journal does not cover every saved actual endpoint",
        )

    def _check_clock(self, row, start):
        """Return the exact end of a hold that begins at ``start``."""
        q0, q1 = exact(row["exact_start"]), exact(row["exact_end"])
        h = exact(row["decision"]["hold_width"])
        _require(
            q0 == start
            and q1 == q0 + h
            and h > 0
            and q1 <= self.timeline.end
            and exact(row["decision"]["start"]) == q0,
            "full journal is not the complete exact contiguous shared clock",
        )
        return q1

    def _check_decision(self, row, end):
        """Check that one new, unchanged fleet decision was committed for the hold."""
        decision, commit, ids = (
            row["decision"],
            row["runtime_commit"],
            self.timeline.ids,
        )
        identity = _identity(decision["identity"], "fleet decision")
        _require(
            identity not in self.decision_ids
            and identity
            == exact_fingerprint(
                {key: value for key, value in decision.items() if key != "identity"}
            ),
            "decision identity changed or repeated",
        )
        self.decision_ids.add(identity)
        _require(
            commit.get("status") in ("COMMITTED", "FINITE_SAFE_WINDOW_ENDED")
            and exact(commit["exact_end"]) == end
            and digest(commit["decision"]) == digest(decision),
            "hold lacks its matching committed fleet admission",
        )
        _require(
            row["actuator_realization_id"] == self.binding.actuator_id
            and row["sensor_profile_id"] == self.binding.sensor_id
            and row["navigation_status"] in ("VALID", "BLACKOUT_CONDITIONAL"),
            "hold source or navigation status changed",
        )
        for key in ("active_fallback_id", "successor_fallback_id"):
            _identity(decision[key], key)
        for key in ("context_ids", "observation_ids"):
            for value in _pairs(decision[key], ids, key).values():
                _identity(value, key)
        for key in ("commands", "applied_inputs", "charged_fuel"):
            _pairs(decision[key], ids, key)
        _pairs(commit["remaining_fuel"], ids, "remaining fuel")
        _require(
            all(exact(value) >= 0 for _, value in decision["charged_fuel"])
            and all(exact(value) >= 0 for value in commit["remaining_fuel"].values()),
            "negative committed fuel",
        )

    def _check_geometry(self, geometry, start, end):
        """Check the separation record of the hold from ``start`` to ``end``."""
        ids = self.timeline.ids
        _require(
            geometry
            and not geometry["reasons"]
            and geometry["records"]
            and geometry["clock_id"] == self.binding.clock.fingerprint
            and geometry["target_model_id"] == self.target_id
            and geometry["geometry_id"] == self.approach.target["geometry_fingerprint"]
            and set(geometry["component_ids"]) == set(self.component_ids)
            and geometry["method"] == "exact-component-box-fleet-sweep-v1"
            and geometry["frame"] == "reference-orbit-frame-v1"
            and set(geometry["object_ids"]) == set(ids)
            and exact(geometry["start"]) <= start
            and exact(geometry["end"]) >= end,
            "hold lacks complete matching fleet geometry admission",
        )
        _require(
            all(
                exact(value["distance_squared_lower"])
                > exact(value["required_squared"])
                for value in geometry["records"]
            ),
            "a retained component/peer separation was not admitted",
        )
        self._check_coverage(geometry["records"], start, end)
        radii = _pairs(geometry["body_radii"], ids, "finite body radii")
        _require(
            all(exact(radii[key]) >= exact(self.body_radii[key]) for key in ids),
            "admitted finite bus envelope is too small",
        )

    def _check_coverage(self, records, start, end):
        """Check that the records of every separation cover the whole hold."""
        coverage = {key: [] for key in self.separations}
        for value in records:
            key = (
                ("peer", *sorted((value["first_id"], value["second_id"])))
                if value["kind"] == "peer"
                else (value["kind"], value["first_id"], value["second_id"])
            )
            _require(
                key in coverage,
                "geometry admission contains an unknown body or component",
            )
            _identity(value["occupied_bounds_id"], "occupied geometry bounds")
            coverage[key].append((exact(value["start"]), exact(value["end"])))
        for intervals in coverage.values():
            covered = start
            for lower, upper in sorted(intervals):
                if lower <= covered:
                    covered = max(covered, upper)
            _require(
                covered >= end,
                "a component or peer has missing whole-hold separation coverage",
            )

    def _check_source(self, row):
        """Check the command source, and the flow identities of a performance hold."""
        source = row["decision"]["source"]
        _require(
            source in ("PERFORMANCE", "FALLBACK_TRACK", "FALLBACK_HOLD"),
            "unrecognized executed command source",
        )
        if source == "PERFORMANCE":
            _identity(row["target_flow_id"], "target flow")
            _require(
                set(row["flow_ids"])
                == set(row["nominal_flow_ids"])
                == set(self.timeline.ids),
                "performance proof fleet is incomplete",
            )
            for value in (*row["flow_ids"].values(), *row["nominal_flow_ids"].values()):
                _identity(value, "flow source")

    def _match_sample(self, row, end, sample_index):
        """Compare the hold's endpoint with the saved sample at the same time.

        Outputs:
            Index of the next saved sample that a later hold must reach.
        """
        ids, samples = self.timeline.ids, self.timeline.samples
        actual_end = _pairs(
            row["actual_truth_relative"], ids, "retained actual endpoint"
        )
        if sample_index >= len(samples):
            return sample_index
        if abs(float(end) - samples[sample_index]) <= 1e-12:
            _require(
                all(
                    np.array_equal(
                        np.asarray(actual_end[key], dtype=float),
                        np.asarray(
                            self.approach.actual_trajectories[key][sample_index],
                            dtype=float,
                        ),
                    )
                    for key in ids
                ),
                "actual journal endpoint differs from the saved approach fleet",
            )
            return sample_index + 1
        _require(
            float(end) < samples[sample_index],
            "journal skipped a saved actual fleet event",
        )
        return sample_index


class VerifiedNonlinearHolds:
    """Authenticated holds of a bound journal, one at a time."""

    def __call__(self, approach, *, binding, timeline, body_radii):
        """Yield each journal hold after authenticating it in order.

        See ``HoldJournalAuthenticator`` for the inputs and the checks. The first check
        runs when the first hold is requested.
        """
        yield from HoldJournalAuthenticator(
            approach, binding, timeline, body_radii
        ).holds()


verified_nonlinear_holds = VerifiedNonlinearHolds()
