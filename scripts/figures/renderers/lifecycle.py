"""lifecycle.py: Saved lifecycle projection and scientific plots, without mission execution.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import json
from collections.abc import Mapping
from pathlib import Path

import numpy as np
from orbexa.common.io.data import convert_numpy_to_list
from orbexa.common.serialization import fingerprint
from orbexa.evidence.records.lifecycle import assembly_history
from orbexa.figures.renderers.contact import FiniteContactReplay


class LifecycleDataset:
    """Physical assembly histories with explicit fixture/mission provenance."""

    def __init__(self, result):
        """Store the lifecycle result as plain lists and dicts.

        Inputs:
            result: live lifecycle result object with ``to_dict``, or the mapping of a
                saved one.
        """
        # A live record holds arrays that a saved one has as lists.
        self.result = (
            convert_numpy_to_list(result.to_dict())
            if hasattr(result, "to_dict")
            else result
        )

    def to_dict(self):
        """Return the replay dataset projected from the recorded lifecycle result.

        Reads the approach, attachment, detumbling, deorbit and configuration records,
        and derives altitude and osculating perigee altitude in m from the recorded
        positions and velocities. Nothing is interpolated. The flag of a stage is False
        when the lifecycle refused it, even if its own result succeeded, and None when
        it was not reached.

        Outputs:
            Dict with schema orbexa.lifecycle.studio.v1 and approach and lifecycle
            SHA-256 digests. Raises ValueError if there is no assembly history, it
            is misaligned, non-finite or not increasing in time, or masses, fuel,
            orbital constants, surface contacts or body radii are not physical.
        """
        r = self.result
        from orbexa.evidence.records.results import ADTMPCMissionResult

        source_approach = vars(ADTMPCMissionResult.from_dict(r["approach"]))
        approach_digest = fingerprint(source_approach)
        # The parts are hashed one by one: the text of a whole mission has gigabytes.
        lifecycle_digest = fingerprint(
            {
                key: approach_digest if key == "approach" else fingerprint(value)
                for key, value in r.items()
            }
        )
        history = assembly_history(r)
        if not history:
            raise ValueError("No recorded assembly states are available")
        times = np.array([x["time_s"] for x in history], dtype=float)
        positions = np.array([x["position_eci_m"] for x in history], dtype=float)
        velocities = np.array([x["velocity_eci_m_s"] for x in history], dtype=float)
        rotations = np.array(
            [x["quaternion_body_to_eci"] for x in history], dtype=float
        )
        rates = np.array(
            [x["angular_velocity_body_rad_s"] for x in history], dtype=float
        )
        masses = np.array([x["mass_kg"] for x in history], dtype=float)
        fuel = np.array([x["total_fuel_kg"] for x in history], dtype=float)
        centers = np.array([x["center_of_mass_body_m"] for x in history], dtype=float)
        if (
            positions.shape != (len(times), 3)
            or velocities.shape != positions.shape
            or rotations.shape != (len(times), 4)
            or rates.shape != positions.shape
            or centers.shape != positions.shape
            or len(times) < 1
            or np.any(np.diff(times) <= 0)
            or not all(
                np.all(np.isfinite(x))
                for x in (
                    times,
                    positions,
                    velocities,
                    rotations,
                    rates,
                    masses,
                    fuel,
                    centers,
                )
            )
            or np.any(masses <= 0)
            or np.any(fuel < 0)
            or not np.allclose(
                np.linalg.norm(rotations, axis=1), 1.0, atol=1e-8, rtol=0
            )
        ):
            raise ValueError(
                "Lifecycle histories require aligned finite physical samples and increasing time"
            )
        assembly = r["attachment"]["assembly"]
        finite_contact = None
        if r["attachment"].get("audit", {}).get("finite_contact") is not None:
            finite_contact = FiniteContactReplay(
                r["attachment"], source_approach, assembly, history[0]
            ).to_dict(approach_digest) | {
                "lifecycle_canonical_sha256": lifecycle_digest
            }
        mu, earth_radius = (
            float(assembly["mu_m3_s2"]),
            float(assembly["earth_radius_m"]),
        )
        radius = np.linalg.norm(positions, axis=1)
        if (
            not np.isfinite(mu)
            or mu <= 0
            or not np.isfinite(earth_radius)
            or earth_radius <= 0
            or np.any(radius <= 0)
            or np.any(fuel > masses)
        ):
            raise ValueError(
                "Lifecycle orbital constants, radius and wet/fuel masses must be physical"
            )
        momentum = np.cross(positions, velocities)
        eccentricity = np.linalg.norm(
            np.cross(velocities, momentum) / mu - positions / radius[:, None], axis=1
        )
        perigee = np.sum(momentum**2, axis=1) / mu / (1 + eccentricity) - earth_radius
        configuration = r.get("configuration", {}).get("deorbit", {}).get("options", {})
        provenance = (
            r.get("approach", {})
            .get("metadata", {})
            .get("qualification_provenance", "")
        )
        synthetic = "SYNTHETIC" in provenance.upper()
        capture = r.get("configuration", {}).get("capture", {})
        attachment = r.get("attachment", {})
        failed_stage = r.get("failure", {}).get("stage")
        surface_contacts = attachment.get("audit", {}).get("surface_contacts", {})
        if not surface_contacts and attachment.get("success"):
            surface_contacts = {
                name: {"surface_point_body_m": gate["surface_anchor_body_m"]}
                for name, gate in attachment.get("gates", {}).items()
                if isinstance(gate, Mapping)
                and gate.get("passed")
                and "surface_anchor_body_m" in gate
            }
        if not isinstance(surface_contacts, Mapping):
            raise ValueError("Surface contact records must be keyed by chaser")  # noqa: TRY004 - refused input is a ValueError
        for contact in surface_contacts.values():
            if not isinstance(contact, Mapping):
                raise ValueError(  # noqa: TRY004 - refused input is a ValueError
                    "Each surface contact requires its recorded target-body point"
                )
            point = np.asarray(contact.get("surface_point_body_m"), dtype=float)
            if point.shape != (3,) or not np.all(np.isfinite(point)):
                raise ValueError(
                    "Surface contact records require a finite target-body point"
                )
        default_radius = float(
            capture.get("default_chaser", {}).get("body_radius_m", 0.15)
        )
        body_radii = {
            component["name"]: float(
                capture.get("chasers", {})
                .get(component["name"], {})
                .get("body_radius_m", default_radius)
            )
            for component in assembly["elements"]
            if component["name"] != "target"
        }
        if (
            not np.isfinite(default_radius)
            or default_radius <= 0
            or any(
                not np.isfinite(value) or value <= 0 for value in body_radii.values()
            )
        ):
            raise ValueError(
                "Each displayed chaser requires a finite positive recorded body radius"
            )
        controls = (r.get("detumbling") or {}).get("controls", []) + (
            r.get("deorbit") or {}
        ).get("controls", [])
        applied = []
        control_index = 0
        for time in times:
            while (
                control_index < len(controls)
                and controls[control_index]["time_s"]
                + controls[control_index]["duration_s"]
                < time - 1e-8
            ):
                control_index += 1
            control = controls[control_index] if control_index < len(controls) else None
            applied.append(
                control["allocation"]["force_body_n"]
                if control is not None and control["time_s"] <= time + 1e-8
                else [0.0, 0.0, 0.0]
            )
        return {
            "schema": "orbexa.lifecycle.studio.v1",
            "time_s": times.tolist(),
            "elapsed_s": (times - times[0]).tolist(),
            "positions_eci_m": positions.tolist(),
            "quaternions": rotations.tolist(),
            "angular_speed_rad_s": np.linalg.norm(rates, axis=1).tolist(),
            "mass_kg": masses.tolist(),
            "fuel_kg": fuel.tolist(),
            "center_of_mass_body_m": centers.tolist(),
            "phases": [x["phase"] for x in history],
            "altitude_m": (radius - earth_radius).tolist(),
            "applied_force_body_n": applied,
            "perigee_altitude_m": perigee.tolist(),
            "earth_radius_m": earth_radius,
            "components": assembly["elements"],
            "target": r.get("approach", {}).get("target", {}),
            "body_radius_m": default_radius,
            "body_radii_m": body_radii,
            "surface_contacts": surface_contacts,
            "attachment_success": bool(attachment.get("success")),
            "finite_contact": finite_contact,
            "approach_canonical_sha256": approach_digest,
            "lifecycle_canonical_sha256": lifecycle_digest,
            "stages": {
                "attachment": bool(attachment.get("success")),
                "detumbling": False
                if failed_stage == "detumbling"
                else None
                if r.get("detumbling") is None
                else bool(r["detumbling"].get("success")),
                "deorbit": False
                if failed_stage == "deorbit"
                else None
                if r.get("deorbit") is None
                else bool(r["deorbit"].get("success")),
            },
            "force_alignment": "Applied force over the recorded hold ending at this node; the first node shows its following hold",
            "entry_interface_altitude_m": configuration.get(
                "entry_interface_altitude_m", 120000.0
            ),
            "target_perigee_altitude_m": configuration.get(
                "target_perigee_altitude_m", 80000.0
            ),
            "outcome": {
                "success": bool(r.get("success")),
                "message": r.get("message", ""),
            },
            "provenance": provenance
            or "Recorded physical approach and modeled post-capture stages",
            "synthetic": synthetic,
            "scope": r.get("scope", ""),
            "capture_assumptions": r.get("attachment", {}).get("assumptions", []),
        }


class LifecycleRenderer:
    """Export source-derived plots and a compact browser replay data file."""

    def __init__(self, output_dir: Path):
        """Store the output directory and an empty skipped-artifact record."""
        self.output_dir = Path(output_dir)
        self.skipped_artifacts = {}

    def render(self, result, *, animate: bool = False, fps: int = 12):
        """Write the replay data and lifecycle plot, and optionally an animation.

        Inputs:
            result: lifecycle result accepted by ``LifecycleDataset``.
            animate: also write the animation files.
            fps: animation frames per second.

        Outputs:
            Writes replay-data.json and mission-lifecycle.png into ``output_dir``;
            returns a dict of the written paths (``data``, ``plot``, and the
            animation entries when requested).
        """
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        data = LifecycleDataset(result).to_dict()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        (self.output_dir / "replay-data.json").write_text(
            json.dumps(data, allow_nan=False), encoding="utf-8"
        )
        t = np.asarray(data["elapsed_s"]) / 60
        self.skipped_artifacts = {}
        with (
            plt.rc_context(
                {
                    "font.family": "DejaVu Sans",
                    "font.size": 10,
                    "axes.spines.top": False,
                    "axes.spines.right": False,
                }
            ),
            plt.style.context("dark_background"),
        ):
            figure, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
            axes[0, 0].semilogy(
                t, np.maximum(data["angular_speed_rad_s"], 1e-14), color="#5bd4bd"
            )
            axes[0, 0].set(
                ylabel="Body angular speed (rad/s)",
                title="External-thruster detumbling and pointing",
            )
            axes[0, 1].plot(t, data["fuel_kg"], color="#f5b567")
            axes[0, 1].set(
                ylabel="Remaining modeled propellant (kg)",
                title="Propellant accounting",
            )
            axes[1, 0].plot(
                t,
                np.asarray(data["altitude_m"]) / 1000,
                label="Actual altitude",
                color="#74b9ff",
            )
            axes[1, 0].plot(
                t,
                np.asarray(data["perigee_altitude_m"]) / 1000,
                label="Osculating perigee",
                color="#f5b567",
            )
            axes[1, 0].axhline(
                data["entry_interface_altitude_m"] / 1000,
                color="#aaa",
                ls=":",
                label="Entry interface",
            )
            axes[1, 0].axhline(
                data["target_perigee_altitude_m"] / 1000,
                color="#5bd4bd",
                ls=":",
                label="Perigee target",
            )
            axes[1, 0].set(
                ylabel="Altitude (km)", title="Orbital lowering and descending handoff"
            )
            axes[1, 0].legend(fontsize=8)
            p = np.asarray(data["positions_eci_m"]) / 1e6
            ax = axes[1, 1]
            ax.add_patch(
                plt.Circle((0, 0), data["earth_radius_m"] / 1e6, color="#123d68")
            )
            ax.plot(p[:, 0], p[:, 1], color="#74b9ff", lw=1.6)
            ax.scatter(p[0, 0], p[0, 1], color="#5bd4bd", label="Attachment", s=25)
            ax.scatter(
                p[-1, 0], p[-1, 1], color="#f5b567", label="Final recorded state", s=25
            )
            ax.set(
                xlabel="ECI X (1000 km)",
                ylabel="ECI Y (1000 km)",
                title="Recorded orbital projection",
                aspect="equal",
            )
            ax.legend(fontsize=8)
            for axis in axes.flat:
                axis.grid(alpha=0.13)
            for axis in (axes[0, 0], axes[0, 1], axes[1, 0]):
                axis.set_xlabel("Time after attachment (min)")
            prefix = (
                "Synthetic physics fixture"
                if data["synthetic"]
                else "Recorded ADTMPC approach → physical lifecycle"
            )
            outcome = (
                "Entry interface handoff"
                if data["outcome"]["success"]
                else "Incomplete physical lifecycle"
            )
            figure.suptitle("ORBEX-A | " + prefix + " | " + outcome, fontsize=15)
            figure.savefig(
                self.output_dir / "mission-lifecycle.png", dpi=180, facecolor="#080d14"
            )
            plt.close(figure)
        artifacts = {
            "data": self.output_dir / "replay-data.json",
            "plot": self.output_dir / "mission-lifecycle.png",
        }
        if animate:
            artifacts.update(self._animation(data, fps))
        return artifacts

    def _animation(self, data, fps):
        """Write the GIF, an MP4 if encoding succeeds, and the provenance file.

        Frames are evenly spaced samples plus every phase change. A failed MP4
        encode is recorded in ``skipped_artifacts``.

        Inputs:
            data: replay dataset from ``LifecycleDataset.to_dict``.
            fps: positive integer frames per second.

        Outputs:
            Writes mission-lifecycle.gif, optionally mission-lifecycle.mp4 and
            animation-provenance.json; returns a dict of the GIF and MP4 paths.
            Raises ValueError if ``fps`` is not a positive integer.
        """
        import matplotlib.pyplot as plt
        from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

        if isinstance(fps, bool) or not isinstance(fps, int) or fps < 1:
            raise ValueError("fps must be a positive integer")
        times = np.asarray(data["elapsed_s"])
        desired = np.linspace(times[0], times[-1], min(180, len(times)))
        indices = set(np.minimum(np.searchsorted(times, desired), len(times) - 1))
        indices.update(
            i
            for i in range(1, len(times))
            if data["phases"][i] != data["phases"][i - 1]
        )
        indices = sorted(indices | {0, len(times) - 1})
        p = np.asarray(data["positions_eci_m"]) / 1e6
        t = times / 60
        with plt.style.context("dark_background"):
            figure, axes = plt.subplots(
                1, 2, figsize=(11.5, 5), constrained_layout=True
            )
            left, right = axes
            left.add_patch(
                plt.Circle((0, 0), data["earth_radius_m"] / 1e6, color="#153c63")
            )
            left.plot(p[:, 0], p[:, 1], color="#74b9ff", alpha=0.4)
            (marker,) = left.plot([], [], "o", color="#f5b567", ms=6)
            left.set(xlabel="ECI X (1000 km)", ylabel="ECI Y (1000 km)", aspect="equal")
            right.plot(
                t,
                np.asarray(data["altitude_m"]) / 1000,
                color="#74b9ff",
                label="Altitude",
            )
            right.plot(
                t,
                np.asarray(data["perigee_altitude_m"]) / 1000,
                color="#f5b567",
                label="Perigee",
            )
            right.axhline(
                data["entry_interface_altitude_m"] / 1000,
                color="#5bd4bd",
                ls=":",
                label="Entry interface",
            )
            cursor = right.axvline(0, color="white", alpha=0.5)
            right.set(xlabel="Time after attachment (min)", ylabel="Altitude (km)")
            right.legend(fontsize=8)
            for axis in axes:
                axis.grid(alpha=0.13)
            status = figure.suptitle("ORBEX-A")

            def draw(i):
                """Move the marker and cursor to sample ``i`` and update the title."""
                marker.set_data([p[i, 0]], [p[i, 1]])
                cursor.set_xdata([t[i], t[i]])
                prefix = (
                    "Synthetic physics fixture"
                    if data["synthetic"]
                    else "Recorded mission lifecycle"
                )
                status.set_text(
                    f"ORBEX-A | {prefix}\n{data['phases'][i].replace('_', ' ')} | {t[i]:.1f} min | fuel {data['fuel_kg'][i]:.3f} kg"
                )
                return marker, cursor, status

            animation = FuncAnimation(
                figure, draw, frames=indices, interval=1000 / fps, blit=False
            )
            gif = self.output_dir / "mission-lifecycle.gif"
            animation.save(gif, writer=PillowWriter(fps=fps), dpi=105)
            artifacts = {"gif": gif}
            try:
                import shutil
                import tempfile

                import matplotlib

                encoder = shutil.which("ffmpeg")
                if encoder is None:
                    import imageio_ffmpeg

                    encoder = imageio_ffmpeg.get_ffmpeg_exe()
                with (
                    tempfile.TemporaryDirectory(
                        prefix="orbexa-video-", dir=self.output_dir
                    ) as temporary,
                    matplotlib.rc_context({"animation.ffmpeg_path": encoder}),
                ):
                    encoded = Path(temporary) / "mission-lifecycle.mp4"
                    animation.save(
                        encoded,
                        writer=FFMpegWriter(
                            fps=fps, codec="libx264", extra_args=["-pix_fmt", "yuv420p"]
                        ),
                        dpi=120,
                    )
                    mp4 = self.output_dir / "mission-lifecycle.mp4"
                    encoded.replace(mp4)
                    artifacts["mp4"] = mp4
            except Exception as error:  # noqa: BLE001 - a missing encoder must not lose the other figures
                self.skipped_artifacts["mission-lifecycle.mp4"] = (
                    f"{type(error).__name__}: {error}"
                )
            finally:
                plt.close(figure)
            (self.output_dir / "animation-provenance.json").write_text(
                json.dumps(
                    {
                        "recorded_sample_indices": list(map(int, indices)),
                        "fps": fps,
                        "playback": "Even physical-time frame selection plus every phase transition; no interpolated state",
                        "source_samples": len(times),
                        "synthetic": data["synthetic"],
                        "skipped_artifacts": dict(self.skipped_artifacts),
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )
            return artifacts
