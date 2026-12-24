"""profile.py: Explicit contact, detumbling, disposal and sensing settings for any target design.

Vehicle mass, geometry and propulsion remain in ``SpacecraftMissionDesign``.
This profile configures stage timing, contact mechanics and disposal goals.
The existing stage constructors validate their own physical relationships.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import asdict, dataclass, field, fields

from orbexa.mission.attached.assembly.observation import AssemblySensorBounds
from orbexa.mission.attached.detumbling import DetumblingOptions
from orbexa.mission.attached.disposal.simulator import DeorbitOptions
from orbexa.mission.attached.loads import AttachmentLoadEncloser
from orbexa.mission.contact.contracts import FiniteContactOptions

_CONTACT_HARDWARE = frozenset(
    (
        "translation_force_n",
        "attitude_nozzle_force_n",
        "attitude_moment_arm_m",
        "specific_impulse_s",
    )
)


def _options(value, kind, *, forbidden=frozenset()):
    """Return ``value`` as an options object of type ``kind``.

    An instance passes through; a mapping is checked and expanded into ``kind``.

    Inputs:
        value: options instance or mapping of field names to settings.
        kind: options dataclass type.
        forbidden: setting names refused in the mapping.

    Outputs:
        Instance of ``kind``. Raises TypeError when value is neither, and
        ValueError for unknown names, forbidden names or boolean values.
    """
    if isinstance(value, kind):
        return value
    if not isinstance(value, Mapping):
        raise TypeError(kind.__name__ + " requires named settings")
    allowed = {item.name for item in fields(kind)}
    if set(value) - allowed:
        raise ValueError(
            "Unknown "
            + kind.__name__
            + " settings: "
            + ", ".join(sorted(set(value) - allowed))
        )
    if set(value) & forbidden:
        raise ValueError(
            "Declare propulsion hardware in vehicle_design, not completion.contact"
        )
    if any(isinstance(item, bool) for item in value.values()):
        raise ValueError(
            kind.__name__ + " physical settings require numbers, not booleans"
        )
    return kind(**value)


@dataclass(frozen=True)
class MissionCompletionProfile:
    """Contact, detumbling and deorbit options for the completion stages.

    ``sensing`` declares the sensors that observe the captured assembly; None keeps the
    default supports without outages.
    """

    contact: FiniteContactOptions = field(default_factory=FiniteContactOptions)
    detumbling: DetumblingOptions = field(default_factory=DetumblingOptions)
    deorbit: DeorbitOptions = field(default_factory=DeorbitOptions)
    sensing: AssemblySensorBounds | None = None

    def __post_init__(self):
        """Coerce each stage option into its options type.

        Raises ValueError for contact propulsion hardware settings, for a declared
        deorbit burn force, which the throttle planner selects, and for a detumbling
        or deorbit hold longer than the attachment load proof covers.
        """
        object.__setattr__(
            self,
            "contact",
            _options(self.contact, FiniteContactOptions, forbidden=_CONTACT_HARDWARE),
        )
        object.__setattr__(
            self, "detumbling", _options(self.detumbling, DetumblingOptions)
        )
        object.__setattr__(self, "deorbit", _options(self.deorbit, DeorbitOptions))
        if self.sensing is not None:
            object.__setattr__(
                self, "sensing", _options(self.sensing, AssemblySensorBounds)
            )
        if self.deorbit.burn_force_n is not None:
            raise ValueError(
                "completion.deorbit.burn_force_n must be omitted or null: the throttle"
                " planner selects the burn force"
            )
        limit = AttachmentLoadEncloser().max_hold_s
        holds = {
            "detumbling": min(
                self.detumbling.control_step_s, self.detumbling.max_duration_s
            ),
            "deorbit": self.deorbit.control_step_s,
        }
        for stage, hold in holds.items():
            if hold > limit:
                raise ValueError(
                    f"completion.{stage}.control_step_s must lie in (0, "
                    f"{float(limit):g}] s, the longest hold whose attachment loads can"
                    " be proved"
                )

    @classmethod
    def from_declaration(cls, value=None):
        """Return a profile from None, a profile or a mapping.

        Inputs:
            value: None for defaults, an existing profile, or a mapping with only
                the contact, detumbling, deorbit and sensing keys.

        Outputs:
            MissionCompletionProfile. Raises ValueError for any other mapping keys
            or non-mapping values.
        """
        if value is None:
            return cls()
        if isinstance(value, cls):
            return value
        if not isinstance(value, Mapping) or set(value) - {
            "contact",
            "detumbling",
            "deorbit",
            "sensing",
        }:
            raise ValueError(
                "Completion profile accepts contact, detumbling, deorbit and sensing settings"
            )
        return cls(**value)

    def as_dict(self):
        """Return the profile as plain dicts, leaving out the contact propulsion
        hardware fields and undeclared sensing.
        """
        record = {
            "contact": {
                key: value
                for key, value in asdict(self.contact).items()
                if key not in _CONTACT_HARDWARE
            },
            "detumbling": asdict(self.detumbling),
            "deorbit": asdict(self.deorbit),
        }
        if self.sensing is not None:
            record["sensing"] = asdict(self.sensing)
        return record
