"""contact.py: Replay record of a finite contact, projected from its saved samples.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.common.serialization import fingerprint
from scipy.spatial.transform import Rotation


class FiniteContactReplay:
    """Recorded finite contact of one capture, checked against its approach.

    Every pose is a recorded SI sample. The finite positioner lock separates the
    last contact sample from the first rigid assembly state.
    """

    def __init__(self, attachment, approach, assembly, first_state):
        """Hold the records and the physical sample times.

        Inputs:
            attachment: capture record with a finite contact in its audit.
            approach: source approach record.
            assembly: rigid assembly record.
            first_state: first recorded assembly state, at the end of the lock.
        Raises ValueError for another contact model, an unsuccessful or empty
        contact, sample times that do not increase or another fleet.
        """
        self.attachment, self.approach = attachment, approach
        self.first_state = first_state
        self.contact = attachment["audit"]["finite_contact"]
        if (
            self.contact.get("audit", {}).get("model")
            != "finite_coupled_rigid_body_compliant_adhesive.v1"
        ):
            raise ValueError("Unsupported recorded finite-contact model")
        self.history = self.contact.get("history", [])
        if (
            not self.history
            or not self.contact.get("success")
            or not attachment.get("success")
        ):
            raise ValueError(
                "An assembled replay requires its successful actual finite-contact history"
            )
        self.times = np.asarray([row["time_s"] for row in self.history], dtype=float)
        if not np.all(np.isfinite(self.times)) or np.any(np.diff(self.times) <= 0):
            raise ValueError(
                "Finite-contact physical samples must have increasing finite times"
            )
        self.ids = tuple(approach["actual_trajectories"])
        if {row["name"] for row in assembly["elements"]} != {"target", *self.ids}:
            raise ValueError(
                "Finite-contact/assembled histories must name the exact source fleet"
            )

    def to_dict(self, approach_digest):
        """Return the replay record.

        Inputs:
            approach_digest: SHA-256 of the approach record.
        Outputs:
            Raises ValueError if a history is malformed, the contact does not start at
            the end of the approach, or the first assembly state is not the recorded
            end of the lock that follows this contact.
        """
        for row in self.history:
            if set(row["chasers"]) != set(self.ids) or set(row["pads"]) != set(
                self.ids
            ):
                raise ValueError(
                    "Every finite-contact sample must contain the exact source fleet and pad tips"
                )
        target = self._body_states("target")
        bodies = {key: self._body_states(key) for key in self.ids}
        relative_rotation = self._reference_rotation()
        self._check_inertial_start(target)
        display_rotation = (
            relative_rotation @ body_rotation(target["quaternion_body_to_eci"][0]).T
        )
        start_time_s = self._start_time()
        endpoint = self._start_positions(target, bodies, display_rotation)
        latch_time_s = self._latch_time()
        pads = {key: self._pad(key, bodies[key]) for key in self.ids}
        return {
            "schema": "orbexa.finite-contact.studio.v1",
            "time_s": self.times.tolist(),
            "target": target,
            "chasers": bodies,
            "pads": pads,
            "display_rotation_eci_to_capture": display_rotation.tolist(),
            "approach_canonical_sha256": approach_digest,
            "source_history_sha256": fingerprint(self.history),
            "approach_binding": {
                "final_anomaly": self.approach["anom_history"][-1],
                "physical_time_s": start_time_s,
                "positions_reference_m": endpoint,
                "target_rotation_reference": relative_rotation.tolist(),
            },
            "frame": "Recorded ECI SI poses; display uses capture-fixed reference axes and the current target center as origin",
            "interpolation": "None; every displayed body and tip pose is a retained physical sample",
            "latch_time_s": latch_time_s,
            "success": True,
        }

    @property
    def _metadata(self):
        """Return the metadata of the approach record, or an empty dict."""
        return self.approach.get("metadata", {})

    def _body_states(self, name):
        """Return the finite-contact history of one body as lists, with fuel in kg.

        Outputs:
            Raises ValueError if the state fields are not aligned and finite, a
            quaternion is not unit, a sample time differs from the contact clock by
            more than 1e-9 s, or fuel is not finite and nonnegative.
        """
        values = [
            row["target"] if name == "target" else row["chasers"][name]
            for row in self.history
        ]
        result = {}
        for field, width in (
            ("position_eci_m", 3),
            ("velocity_eci_m_s", 3),
            ("quaternion_body_to_eci", 4),
            ("angular_velocity_body_rad_s", 3),
        ):
            result[field] = self._samples(
                values,
                field,
                (width,),
                "Finite contact lacks aligned finite SI body poses: " + name,
            ).tolist()
        for row in values:
            body_rotation(row["quaternion_body_to_eci"])
        if any(
            abs(float(row["time_s"]) - time) > 1e-9
            for row, time in zip(values, self.times)
        ):
            raise ValueError(
                "Finite-contact body poses disagree with their physical sample clock"
            )
        fuel = np.asarray([row["fuel_kg"] for row in values], dtype=float)
        if not np.all(np.isfinite(fuel)) or np.any(fuel < 0):
            raise ValueError(
                "Finite-contact fuel samples must be finite and nonnegative"
            )
        result["fuel_kg"] = fuel.tolist()
        return result

    def _samples(self, values, field, shape, message):
        """Return one field of every sample, or raise ValueError with ``message``.

        Each sample must have ``shape`` and finite values.
        """
        value = np.asarray([row[field] for row in values], dtype=float)
        if value.shape != (len(self.times), *shape) or not np.all(np.isfinite(value)):
            raise ValueError(message)
        return value

    def _reference_rotation(self):
        """Return the target-to-reference rotation at the end of the approach."""
        kinematics = self._metadata.get("target_kinematics", {})
        saved_q = np.asarray(kinematics.get("anomaly", []))
        rotations = np.asarray(kinematics.get("rotations", []), dtype=float)
        if (
            saved_q.ndim != 1
            or not len(saved_q)
            or saved_q[-1] != self.approach["anom_history"][-1]
            or rotations.shape != (len(saved_q), 3, 3)
        ):
            raise ValueError(
                "Finite-contact display frame requires the source approach recorded target rotation"
            )
        rotation = rotations[-1]
        if (
            not np.all(np.isfinite(rotation))
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8, rtol=0)
            or abs(np.linalg.det(rotation) - 1) > 1e-8
        ):
            raise ValueError("Source target-to-reference rotation must be proper")
        return rotation

    def _check_inertial_start(self, target):
        """Check the first target sample against the recorded end of the approach.

        A sensed nonlinear approach must hold the inertial state and attitude; for
        other records each is checked when present.
        """
        kinematics = self._metadata.get("target_kinematics", {})
        states = kinematics.get(
            "target_inertial_states", kinematics.get("cartesian_state")
        )
        quaternions = kinematics.get(
            "inertial_quaternions", kinematics.get("body_to_eci_quaternion")
        )
        if self._metadata.get(
            "model_version"
        ) == "nonlinear-reference-relative-v1" and (
            states is None or quaternions is None
        ):
            raise ValueError(
                "Nonlinear finite contact requires the actual retained inertial target boundary"
            )
        if states is not None:
            states = np.asarray(states, dtype=float)
            if (
                states.shape != (len(kinematics["anomaly"]), 6)
                or not np.all(np.isfinite(states))
                or np.linalg.norm(states[-1, :3] - target["position_eci_m"][0]) > 5e-7
                or np.linalg.norm(states[-1, 3:] - target["velocity_eci_m_s"][0]) > 1e-8
            ):
                raise ValueError(
                    "Finite-contact target SI state differs from the saved actual source ephemeris"
                )
        if quaternions is not None and (
            np.linalg.norm(
                body_rotation(quaternions[-1])
                - body_rotation(target["quaternion_body_to_eci"][0]),
                ord=2,
            )
            > 1e-8
        ):
            raise ValueError(
                "Finite-contact target attitude differs from the actual source boundary"
            )

    def _start_time(self):
        """Return the physical end time (s) of the approach, the first contact sample."""
        source_times = self._metadata.get("elapsed_time_seconds", [])
        if not source_times or abs(float(source_times[-1]) - self.times[0]) > 1e-8:
            raise ValueError(
                "Finite contact must start at its actual source approach physical epoch"
            )
        return float(source_times[-1])

    def _start_positions(self, target, bodies, display_rotation):
        """Return the final approach position (m) of each chaser after a pose check."""
        endpoint = {}
        for key in self.ids:
            point = np.asarray(
                self.approach["actual_trajectories"][key][-1][:3], dtype=float
            )
            physical = display_rotation @ (
                np.asarray(bodies[key]["position_eci_m"][0])
                - target["position_eci_m"][0]
            )
            if point.shape != (3,) or np.linalg.norm(point - physical) > 5e-7:
                raise ValueError(
                    "Finite-contact initial body positions differ from their actual source approach"
                )
            endpoint[key] = point.tolist()
        return endpoint

    def _latch_time(self):
        """Return the time (s) of the first assembly state, the end of the lock."""
        latch_time_s = float(self.first_state["time_s"])
        lock_duration_s = float(
            self.attachment["audit"]["finite_lock"]["accepted_elapsed_s"]
        )
        if abs(self.times[-1] + lock_duration_s - latch_time_s) > 1e-8:
            raise ValueError(
                "The first recorded rigid assembly epoch must equal the finite-contact final epoch plus the accepted lock duration"
            )
        locked = self.attachment["final_state"]
        if (
            self.first_state != locked | {"phase": "attachment"}
            or locked["enclosure"]["source"]["contact_proof_chain_sha256"]
            != self.contact["audit"]["continuous_enclosure"]["proof_chain_sha256"]
        ):
            raise ValueError(
                "The first recorded rigid assembly state must be the locked end state of this finite contact"
            )
        return latch_time_s

    def _pad(self, key, body):
        """Return the pad histories of one chaser and its tip offsets in the body frame.

        ``mount_body_m`` is the mount at the first sample and ``latched_tip_body_m``
        the tip at the last one.
        """
        values = [row["pads"][key] for row in self.history]
        entry = {
            field: self._samples(
                values,
                field,
                (3,),
                "Finite contact requires aligned actual pad-tip/wrench records",
            ).tolist()
            for field in (
                "tip_position_eci_m",
                "extension_body_m",
                "force_eci_n",
                "moment_eci_nm",
            )
        }
        for field in ("gap_m", "activation"):
            entry[field] = self._samples(
                values,
                field,
                (),
                "Finite contact requires finite gap/activation histories",
            ).tolist()
        activation = np.asarray(entry["activation"])
        if np.any(activation < 0) or np.any(activation > 1):
            raise ValueError(
                "Recorded finite-contact activation is outside its declared unit interval"
            )
        entry["mount_body_m"] = (
            self._tip_in_body(entry, body, 0) - entry["extension_body_m"][0]
        ).tolist()
        entry["latched_tip_body_m"] = self._tip_in_body(entry, body, -1).tolist()
        return entry

    @staticmethod
    def _tip_in_body(entry, body, index):
        """Return the pad tip (m) of one sample in the frame of its chaser."""
        return body_rotation(body["quaternion_body_to_eci"][index]).T @ (
            np.asarray(entry["tip_position_eci_m"][index])
            - body["position_eci_m"][index]
        )


def body_rotation(quaternion):
    """Return the rotation matrix of a unit xyzw body-to-ECI quaternion.

    Outputs:
        Raises ValueError if the shape is not (4,), a value is not finite or the
        norm differs from 1 by more than 1e-8.
    """
    value = np.asarray(quaternion, dtype=float)
    if (
        value.shape != (4,)
        or not np.all(np.isfinite(value))
        or abs(np.linalg.norm(value) - 1) > 1e-8
    ):
        raise ValueError(
            "Recorded physical poses require unit xyzw body-to-ECI quaternions"
        )
    return Rotation.from_quat(value).as_matrix()
