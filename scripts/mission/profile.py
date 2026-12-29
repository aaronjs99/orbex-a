"""profile.py: Explicit prospective cases for sensed, nonlinear multi-spacecraft missions.

These are simulated hardware/environment declarations, not Envisat telemetry
or a sensor specification. Case construction has no access to future truth.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
import math
from dataclasses import asdict, dataclass, field, replace
from fractions import Fraction

import numpy as np
from orbexa.common.serialization import fingerprint
from orbexa.control.pointing import ThrustPointingBound
from orbexa.estimation.adaptation.belief import ParameterBelief
from orbexa.estimation.navigation.records import StudySensorProfile
from orbexa.estimation.navigation.visibility import VisibilityOptions
from orbexa.mission.approach.deployment.component import (
    CompositeDeploymentOptions,
    CompositePatchDeployment,
)
from orbexa.mission.approach.safety import MissionSafety
from orbexa.mission.lifecycle.configuration.profile import MissionCompletionProfile
from orbexa.models.dynamics.reference_frame import ReferenceClockFrame
from orbexa.models.dynamics.relative import ExponentialAtmosphere, NonlinearModelBounds


@dataclass(frozen=True)
class NonlinearStudyOptions:
    """Declared parameters of one simulated nonlinear mission study.

    Distances are in m, rates in rad/s or per rad of anomaly (nominal_spin_deg_s in
    deg/s), masses in kg, drag descriptors (area per mass) in m^2/kg, and times in s;
    the fields are validated and normalized on construction.
    """

    release_distance_m: float = 300.0
    release_pitch_m: float = 1.8
    nominal_spin_deg_s: float = 2.4
    initial_position_radius_m: float = 0.005
    initial_velocity_radius_m_s: float = 0.005
    lambda_per_rad: float = 300.0
    # Common initial/fixed baseline selected from the sensed terminal budget;
    # every comparison arm starts at this same declared bandwidth.
    initial_bandwidth_per_rad: float = 1000.0
    bandwidth_bounds_per_rad: tuple = (160.0, 1200.0)
    bandwidth_rate_per_rad2: float = 6000.0
    precontact_position_tolerance_m: float = 0.04
    # At the profile's rate ceiling, nu*(9+.04) remains below the
    # separately enforced 0.01 m/s physical contact-speed gate.
    precontact_velocity_tolerance_m_per_rad: float = 9.0
    observation_position_floor_m: float = 0.0015
    observation_velocity_floor_m_per_rad: float = 0.5
    nominal_position_transfer_budget_m: float = 1e-9
    nominal_velocity_transfer_budget_m_per_rad: float = 1e-8
    sliding_peak_padding_m_per_rad: float = 1e-6
    position_peak_padding_m: float = 1e-7
    actuator_gain_error: float = 0.001
    actuator_axis_error_rad: float = 0.001
    actuator_bias_m_per_rad2: float = 0.2
    # Largest input error per axis that every fallback plan covers.
    fallback_actuator_error_m_per_rad2: float = 300.0
    # None charges no thrust direction error from the attitude of the bus.
    thrust_pointing: ThrustPointingBound | None = None
    maximum_updates: int = 1200
    planning_workers: int = 8
    # Fallback plans fly the updates between two plans of the optimizer.
    planning_period_updates: int = 1
    # Zero plans in the update that flies the plan. A larger number plans for a start
    # this many updates later and flies the stored plan meanwhile.
    planning_ahead_updates: int = 0
    fallback_fuel_reserve_kg: float = 10.0
    sensor: StudySensorProfile = field(default_factory=StudySensorProfile)
    # None keeps every in-range sample visible; a declaration gates range/bearing.
    sensor_visibility: VisibilityOptions | None = None
    # Legacy keeps saved adaptive/frozen declarations unchanged. Enabled lets
    # both arms share initial orbit conditioning before online membership.
    initial_orbit_conditioning: str = "legacy"
    membership_policy: str = "independent-holds-v1"
    membership_window_holds: int = 8
    membership_max_nuisance_cells: int = 2
    membership_max_flow_evaluations_per_candidate: int = 256
    rendezvous_horizon_steps: int = 8
    docking_horizon_steps: int = 6
    near_feedback_subdivisions: int = 1
    near_target_radius_m: float = 30.0
    terminal_activation_distance_m: float = 0.25
    # A missed arrival deadline ends the mission after this many attempts.
    arrival_attempts: int = 1
    # Rehearse a loss of all sensors after every so many updates; zero never does.
    blind_rehearsal_updates: int = 0
    # A fleet that stays without measurements stops its engines while its drift, if needed
    # after one short burn, is proved clear for this many orbits; zero never stops them. It
    # needs plans ahead.
    drift_end_orbits: float = 0.0
    initial_target_orientation_error: float = 0.02
    target_rate_bound_rad_s: float = 0.08
    target_acceleration_bound_rad_s2: float = 0.005
    controller_parameter_prior: tuple = ()
    target_sigma_prior_m2_kg: tuple = (0.008, 0.04)
    chaser_sigma_prior_m2_kg: tuple = (0.018, 0.09)
    nominal_body_spin_rad_s: tuple | None = None
    deployment: CompositeDeploymentOptions | None = None
    carrier_transfer_duration_rad: float | None = None
    near_refuge_extra_holds: tuple = ()
    completion: MissionCompletionProfile | None = None

    def __post_init__(self):
        """Validate and normalize the declared study options.

        Outputs: replaces list-like and mapping fields with canonical tuples or typed
        options. Raises ValueError for non-positive or non-finite scalars, invalid
        counts, policies, priors, spin vectors, durations or refuge holds, and
        TypeError for an untyped deployment.
        """
        for key, value in vars(self).items():
            if key in (
                "sensor",
                "bandwidth_bounds_per_rad",
                "maximum_updates",
                "planning_workers",
                "planning_period_updates",
                "planning_ahead_updates",
                "initial_orbit_conditioning",
                "membership_policy",
                "membership_window_holds",
                "membership_max_nuisance_cells",
                "membership_max_flow_evaluations_per_candidate",
                "rendezvous_horizon_steps",
                "docking_horizon_steps",
                "arrival_attempts",
                "blind_rehearsal_updates",
                "drift_end_orbits",
                "controller_parameter_prior",
                "near_feedback_subdivisions",
                "near_target_radius_m",
                "target_sigma_prior_m2_kg",
                "chaser_sigma_prior_m2_kg",
                "nominal_body_spin_rad_s",
                "deployment",
                "sensor_visibility",
                "thrust_pointing",
                "completion",
                "carrier_transfer_duration_rad",
                "near_refuge_extra_holds",
            ):
                continue
            if isinstance(value, bool) or not np.isfinite(value) or value <= 0:
                raise ValueError(key + " must be positive and finite")
        if (
            isinstance(self.maximum_updates, bool)
            or not isinstance(self.maximum_updates, int)
            or self.maximum_updates < 1
            or not isinstance(self.sensor, StudySensorProfile)
        ):
            raise ValueError("Explicit sensor profile and update limit are required")
        if (
            isinstance(self.planning_workers, bool)
            or not isinstance(self.planning_workers, int)
            or not 1 <= self.planning_workers <= 8
        ):
            raise ValueError("Declare one to eight native GEKKO workers")
        if (
            isinstance(self.planning_period_updates, bool)
            or not isinstance(self.planning_period_updates, int)
            or self.planning_period_updates < 1
        ):
            raise ValueError("planning_period_updates must be a positive integer")
        if (
            isinstance(self.planning_ahead_updates, bool)
            or not isinstance(self.planning_ahead_updates, int)
            or not 0
            <= self.planning_ahead_updates
            < min(self.rendezvous_horizon_steps, self.docking_horizon_steps)
            or (self.planning_ahead_updates and self.planning_period_updates > 1)
        ):
            raise ValueError(
                "planning_ahead_updates must be a nonnegative integer below both horizons and excludes a planning period"
            )
        if not isinstance(
            self.initial_orbit_conditioning, str
        ) or self.initial_orbit_conditioning not in ("legacy", "enabled", "disabled"):
            raise ValueError(
                "Initial orbit conditioning must be legacy, enabled or disabled"
            )
        if self.membership_policy not in (
            "independent-holds-v1",
            "linked-affine-window-v1",
        ):
            raise ValueError("Select an explicit nonlinear membership policy")
        for name in (
            "membership_window_holds",
            "membership_max_nuisance_cells",
            "membership_max_flow_evaluations_per_candidate",
            "arrival_attempts",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(name + " must be a positive integer")
        if (
            isinstance(self.blind_rehearsal_updates, bool)
            or not isinstance(self.blind_rehearsal_updates, int)
            or self.blind_rehearsal_updates < 0
        ):
            raise ValueError("blind_rehearsal_updates must be a nonnegative integer")
        if (
            isinstance(self.drift_end_orbits, bool)
            or not isinstance(self.drift_end_orbits, (int, float))
            or not 0 <= self.drift_end_orbits < float("inf")
            or (self.drift_end_orbits and not self.planning_ahead_updates)
        ):
            raise ValueError(
                "drift_end_orbits must be nonnegative and finite and needs planning_ahead_updates"
            )
        for name in ("rendezvous_horizon_steps", "docking_horizon_steps"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or value < 2:
                raise ValueError(name + " must contain at least two nodes")
        if (
            isinstance(self.near_feedback_subdivisions, bool)
            or not isinstance(self.near_feedback_subdivisions, int)
            or self.near_feedback_subdivisions < 1
        ):
            raise ValueError("near_feedback_subdivisions must be a positive integer")
        value = self.near_target_radius_m
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError("near_target_radius_m must be positive and finite")
        object.__setattr__(self, "near_target_radius_m", float(value))
        for name in ("target_sigma_prior_m2_kg", "chaser_sigma_prior_m2_kg"):
            pair = tuple(map(float, getattr(self, name)))
            if (
                len(pair) != 2
                or any(not np.isfinite(v) or v < 0 for v in pair)
                or pair[0] > pair[1]
            ):
                raise ValueError(
                    name + " must be a finite ordered nonnegative interval"
                )
            object.__setattr__(self, name, pair)
        prior = self.controller_parameter_prior
        pairs = tuple(prior.items()) if hasattr(prior, "items") else tuple(prior)
        if pairs:
            if len(pairs) != 3 or {key for key, _ in pairs} != {
                "eccentricity",
                "alpha",
                "beta",
            }:
                raise ValueError(
                    "Controller prior needs eccentricity, alpha and beta intervals"
                )
            normalized = []
            for key, pair in pairs:
                low, high = map(float, pair)
                if (
                    not np.isfinite(low + high)
                    or not 0 <= low <= high
                    or key == "eccentricity"
                    and high >= 1
                ):
                    raise ValueError("Invalid controller parameter interval: " + key)
                normalized.append((key, (low, high)))
            pairs = tuple(sorted(normalized))
        object.__setattr__(self, "controller_parameter_prior", pairs)
        if self.nominal_body_spin_rad_s is not None:
            vector = tuple(map(float, self.nominal_body_spin_rad_s))
            if len(vector) != 3 or not all(np.isfinite(value) for value in vector):
                raise ValueError(
                    "Nominal body spin must have three finite rad/s components"
                )
            object.__setattr__(self, "nominal_body_spin_rad_s", vector)
        duration = self.carrier_transfer_duration_rad
        if duration is not None:
            if (
                isinstance(duration, bool)
                or not isinstance(duration, (int, float))
                or not math.isfinite(duration)
                or duration <= 0
            ):
                raise ValueError(
                    "carrier_transfer_duration_rad must be positive and finite"
                )
            object.__setattr__(self, "carrier_transfer_duration_rad", float(duration))
        extra = tuple(self.near_refuge_extra_holds)
        if (
            any(type(value) is not int or value <= 1024 for value in extra)
            or tuple(sorted(set(extra))) != extra
        ):
            raise ValueError(
                "Extra near-refuge holds must be distinct increasing integers above 1024"
            )
        object.__setattr__(self, "near_refuge_extra_holds", extra)
        if self.sensor_visibility is not None:
            visibility = self.sensor_visibility
            if hasattr(visibility, "items"):
                visibility = VisibilityOptions(**dict(visibility))
            if not isinstance(visibility, VisibilityOptions):
                raise TypeError(
                    "Sensor visibility must declare VisibilityOptions or its named fields"
                )
            object.__setattr__(self, "sensor_visibility", visibility)
        if self.thrust_pointing is not None:
            pointing = self.thrust_pointing
            if hasattr(pointing, "items"):
                pointing = ThrustPointingBound(**dict(pointing))
            if not isinstance(pointing, ThrustPointingBound):
                raise TypeError(
                    "Thrust pointing must declare ThrustPointingBound or its named fields"
                )
            object.__setattr__(self, "thrust_pointing", pointing)
        if self.deployment is not None:
            declared = self.deployment
            if hasattr(declared, "items"):
                declared = CompositeDeploymentOptions(**dict(declared))
            if not isinstance(declared, CompositeDeploymentOptions):
                raise TypeError(
                    "Deployment must declare CompositeDeploymentOptions or its named fields"
                )
            if (
                duration is not None
                and float(duration) != declared.carrier_transfer_duration_rad
            ):
                raise ValueError(
                    "Carrier transfer duration conflicts with the explicit deployment"
                )
            object.__setattr__(self, "deployment", declared)
        if self.completion is not None:
            object.__setattr__(
                self,
                "completion",
                MissionCompletionProfile.from_declaration(self.completion),
            )
        lo, hi = self.bandwidth_bounds_per_rad
        if not 0 < lo <= self.initial_bandwidth_per_rad <= hi:
            raise ValueError("Initial bandwidth must belong to its prospective range")

    def as_dict(self):
        """Return the declaration as a dictionary.

        Optional fields that are unset, and under the independent-holds policy the
        membership fields and fields at their legacy defaults, are omitted so older
        saved declarations keep their identity. Under the linked policy an unset
        nominal_body_spin_rad_s, deployment or controller_parameter_prior is kept.
        """
        result = asdict(self) | {
            "sensor": self.sensor.as_dict(),
            "scope": "Prospective bounded synthetic model, sensor products and vehicle study; no flight qualification",
        }
        if self.completion is None:
            result.pop("completion")
        else:
            result["completion"] = self.completion.as_dict()
        if self.sensor_visibility is None:
            result.pop("sensor_visibility")
        if self.thrust_pointing is None:
            result.pop("thrust_pointing")
        else:
            result["thrust_pointing"] = self.thrust_pointing.as_dict()
        if self.carrier_transfer_duration_rad is None:
            result.pop("carrier_transfer_duration_rad")
        if not self.near_refuge_extra_holds:
            result.pop("near_refuge_extra_holds")
        if self.near_target_radius_m == 30.0:
            result.pop("near_target_radius_m")
        if self.planning_period_updates == 1:
            result.pop("planning_period_updates")
        if self.planning_ahead_updates == 0:
            result.pop("planning_ahead_updates")
        if self.arrival_attempts == 1:
            result.pop("arrival_attempts")
        if self.blind_rehearsal_updates == 0:
            result.pop("blind_rehearsal_updates")
        if self.drift_end_orbits == 0:
            result.pop("drift_end_orbits")
        if self.fallback_actuator_error_m_per_rad2 == 300.0:
            result.pop("fallback_actuator_error_m_per_rad2")
        # Old saved cohorts keep their exact declarations and identities.
        if self.membership_policy == "independent-holds-v1":
            for name in (
                "membership_policy",
                "membership_window_holds",
                "membership_max_nuisance_cells",
                "membership_max_flow_evaluations_per_candidate",
            ):
                result.pop(name)
            defaults = {
                "rendezvous_horizon_steps": 8,
                "docking_horizon_steps": 6,
                "terminal_activation_distance_m": 0.25,
                "near_feedback_subdivisions": 1,
                "initial_target_orientation_error": 0.02,
                "target_rate_bound_rad_s": 0.08,
                "target_acceleration_bound_rad_s2": 0.005,
                "controller_parameter_prior": (),
                "target_sigma_prior_m2_kg": (0.008, 0.04),
                "chaser_sigma_prior_m2_kg": (0.018, 0.09),
                "nominal_body_spin_rad_s": None,
                "deployment": None,
            }
            for name, value in defaults.items():
                if getattr(self, name) == value:
                    result.pop(name)
        return result

    @property
    def fingerprint(self):
        """Return the fingerprint of the declaration returned by as_dict."""
        return fingerprint(self.as_dict())

    @property
    def nominal_spin_vector(self):
        """Return the nominal body spin (rad/s) as a three-tuple.

        This is the explicit vector when declared, otherwise a rotation about the third
        axis at nominal_spin_deg_s converted to rad/s.
        """
        return (
            (0.0, 0.0, math.radians(self.nominal_spin_deg_s))
            if self.nominal_body_spin_rad_s is None
            else self.nominal_body_spin_rad_s
        )

    def controller_config(self, base):
        """Return a deep copy of base with this study's controller settings applied.

        Sets the sliding gains, bandwidth and its bounds and rate limit, docking
        tolerances, horizon steps and terminal activation distance, then re-runs the
        configuration's __post_init__.
        """
        cfg = copy.deepcopy(base)
        cfg.tube.sliding_gains = np.full(3, self.lambda_per_rad)
        cfg.tube.bandwidth_0 = np.full(3, self.initial_bandwidth_per_rad)
        cfg.tube.bandwidth_range = {
            "lower": self.bandwidth_bounds_per_rad[0],
            "upper": self.bandwidth_bounds_per_rad[1],
        }
        cfg.tube.bandwidth_rate_limit = self.bandwidth_rate_per_rad2
        cfg.mpc.docking_position_tolerance = self.precontact_position_tolerance_m
        cfg.mpc.docking_velocity_tolerance = (
            self.precontact_velocity_tolerance_m_per_rad
        )
        cfg.mpc.horizon_steps = {
            "rendezvous": self.rendezvous_horizon_steps,
            "docking": self.docking_horizon_steps,
        }
        cfg.mission.terminal_activation_distance = self.terminal_activation_distance_m
        cfg.__post_init__()
        return cfg


@dataclass(frozen=True)
class IndependentTruthCase:
    """One physical truth selection for a run: initial eccentricity, target and
    chaser drag descriptors (m^2/kg), target spin (deg/s or body vector) and noise
    seed, chosen independently of the controller prior.
    """

    case_id: str
    initial_eccentricity: float
    target_sigma_m2_kg: float
    chaser_sigma_m2_kg: float
    target_spin_deg_s: float
    seed: int
    body_spin_rad_s: tuple | None = None

    def __post_init__(self):
        """Validate the case and normalize the optional body spin.

        Raises ValueError for an empty id, eccentricity outside [0, 1), a non-positive
        sigma or spin, a non-integer seed or a body spin that is not three finite
        rad/s components.
        """
        if (
            not self.case_id
            or not 0 <= self.initial_eccentricity < 1
            or min(
                self.target_sigma_m2_kg, self.chaser_sigma_m2_kg, self.target_spin_deg_s
            )
            <= 0
            or isinstance(self.seed, bool)
            or not isinstance(self.seed, int)
        ):
            raise ValueError("Invalid independently selected physical truth case")
        if self.body_spin_rad_s is not None:
            vector = tuple(map(float, self.body_spin_rad_s))
            if len(vector) != 3 or not all(np.isfinite(value) for value in vector):
                raise ValueError(
                    "Physical body spin must have three finite rad/s components"
                )
            object.__setattr__(self, "body_spin_rad_s", vector)

    @property
    def spin_vector(self):
        """Return the truth body spin (rad/s) as a three-tuple.

        This is body_spin_rad_s when given, otherwise a rotation about the third axis
        at target_spin_deg_s converted to rad/s.
        """
        return (
            (0.0, 0.0, math.radians(self.target_spin_deg_s))
            if self.body_spin_rad_s is None
            else self.body_spin_rad_s
        )


def declared_position_limit_m(config, options):
    """Return the relative position limit (m) of the plant a study declares.

    The limit is 500 m, or the release-centre distance plus 25 m plus the release
    pattern extent when that is larger.
    """
    if options.deployment is None:
        center = (0.0, 0.0, options.release_distance_m)
        pitch = options.release_pitch_m
    else:
        center = options.deployment.carrier_center_lvlh_m
        pitch = (
            config.mpc.min_chaser_separation
            + 2 * options.deployment.reference_tube_radius_m
            + options.deployment.separation_buffer_m
        )
    return max(
        500.0,
        float(np.linalg.norm(center)) + 25.0 + 2 * np.sqrt(config.num_chasers) * pitch,
    )


def reference_environment(
    config,
    *,
    sigma_target=(0.008, 0.04),
    sigma_chaser=(0.018, 0.09),
    relative_position_limit_m=500,
):
    """Earth axis is inclined in the fixed initial-reference inertial basis."""
    t = Fraction(1161600, 1000000)
    axis = (0, 2 * t / (1 + t * t), (1 - t * t) / (1 + t * t))
    atmosphere = ExponentialAtmosphere(
        rho0_kg_m3="2.786238816920409e-14",
        reference_radius_m=config.orbit.semi_major_axis,
        scale_height_m=80000,
        rotation_rad_s=tuple(Fraction("7.292115e-5") * v for v in axis),
        declaration="Declared radial exponential atmosphere near800km with rigid Earth corotation; fixed study density, no space-weather forecast",
    )
    return NonlinearModelBounds(
        mu_m3_s2=config.orbit.mu,
        j2_axis=axis,
        atmosphere=atmosphere,
        sigma_target=sigma_target,
        sigma_chaser=sigma_chaser,
        radius_domain_m=(
            config.orbit.central_body_radius + 120000,
            config.orbit.semi_major_axis + 50000,
        ),
        relative_position_limit_m=relative_position_limit_m,
        relative_velocity_limit_m_per_rad=10000,
    )


def reference_clock(config, options):
    """Return the reference clock frame for the configured orbit.

    The anomaly domain runs from 0 to (maximum_updates + 100) outer steps of
    anom_step (rad).
    """
    return ReferenceClockFrame(
        semi_major_axis_m=config.orbit.semi_major_axis,
        eccentricity=config.orbit.eccentricity,
        alpha=config.orbit.target_drag,
        mu_m3_s2=config.orbit.mu,
        q_domain=(0, (options.maximum_updates + 100) * config.anom_step),
    )


def initial_target_state(config, eccentricity):
    """Return the initial six-component target state (m, m/s) for an eccentricity.

    The position is at radius a(1 - e) along the second axis and the velocity is the
    corresponding speed along the negative first axis.
    """
    a, mu = config.orbit.semi_major_axis, config.orbit.mu
    r = a * (1 - eccentricity)
    return np.array((0.0, r, 0.0, -np.sqrt(mu * (1 + eccentricity) / r), 0.0, 0.0))


def controller_prior(config, options=None):
    """Return the controller's initial ParameterBelief.

    The eccentricity, alpha and beta intervals come from the options' controller
    prior when one is declared, otherwise from fixed defaults; each estimate is the
    interval mean.
    """
    ranges = (
        dict(options.controller_parameter_prior)
        if options is not None and options.controller_parameter_prior
        else {
            "eccentricity": (0.0003, 0.0017),
            "alpha": (0.8e-9, 4e-9),
            "beta": (1.8e-9, 9e-9),
        }
    )
    return ParameterBelief(
        ranges, {key: float(np.mean(value)) for key, value in ranges.items()}
    )


def compose_deployment(config, design, preview, options):
    """Build the composite deployment and its mission scenario.

    Uses options.deployment when declared; otherwise creates default deployment
    options and sets the separation buffer so the requested release pitch is kept.
    Outputs: the (CompositePatchDeployment, scenario) pair, with the scenario built
    in adaptive mode from the controller prior and the vehicle design.
    """
    deployment = options.deployment
    if deployment is None:
        deployment = CompositeDeploymentOptions(
            carrier_center_lvlh_m=(0.0, 0.0, options.release_distance_m)
        )
        duration = options.carrier_transfer_duration_rad
        deployment = replace(
            deployment,
            carrier_transfer_duration_rad=(
                deployment.carrier_transfer_duration_rad
                if duration is None
                else duration
            ),
            # Keep the requested physical pitch after the prospective tube buffer.
            separation_buffer_m=options.release_pitch_m
            - config.mpc.min_chaser_separation
            - 2 * deployment.reference_tube_radius_m,
        )
    composed = CompositePatchDeployment(
        config, preview, body_radius_m=design.chaser.body_radius_m, options=deployment
    )
    safety = MissionSafety(
        config, preview, chaser_body_radius=design.chaser.body_radius_m
    )
    scenario = composed.create_scenario(
        initial_belief=controller_prior(config, options),
        safety=safety,
        vehicle_design=design.as_dict(),
        adaptation_mode="adaptive",
    )
    return composed, scenario
