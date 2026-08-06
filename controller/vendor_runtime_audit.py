"""Pure, fail-closed static evidence extraction for vendor motion runtimes.

This module deliberately does *not* open a binary, run a process, contact a
robot, or make a routing decision.  Callers give it text already collected by
a read-only ``strings``/``readelf`` style probe.  The result is evidence that a
CompatibilityProfile can retain when a vendor hash changes.

``safe_to_audit`` is intentionally a narrow label: it only means that the
supplied static text contains recognisable ECAN/config evidence and no known
host-service control command.  It never means that it is safe to send a motor
command.  Unknown evidence and any service-control evidence must remain
fail-closed at the motion-routing layer.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Iterable


STATIC_AUDIT_SCHEMA_VERSION = 1

SAFE_TO_AUDIT = "safe_to_audit"
PROCESS_SIDE_EFFECT_HAZARD = "process_side_effect_hazard"
UNKNOWN = "unknown"


@dataclass(frozen=True)
class VendorRuntimeAudit:
    """Static, serialisable evidence from one vendor runtime inspection."""

    schema_version: int
    risk_classification: str
    service_control_markers: tuple[str, ...]
    ecan_api_markers: tuple[str, ...]
    dynamic_library_markers: tuple[str, ...]
    config_fields: tuple[str, ...]
    reason: str

    @property
    def safe_for_motion(self) -> bool:
        """Always false: static inspection alone cannot authorise motion."""

        return False

    def as_dict(self) -> dict[str, object]:
        """Return a plain data shape suitable for a profile evidence field."""

        return {
            "schema_version": self.schema_version,
            "risk_classification": self.risk_classification,
            "service_control_markers": list(self.service_control_markers),
            "ecan_api_markers": list(self.ecan_api_markers),
            "dynamic_library_markers": list(self.dynamic_library_markers),
            "config_fields": list(self.config_fields),
            "reason": self.reason,
            "safe_for_motion": self.safe_for_motion,
        }


_SERVICE_CONTROL_RE = re.compile(
    r"\b(?:sudo\s+)?systemctl\s+"
    r"(?P<action>start|stop|restart|reload|try-restart|kill|disable|enable)\s+"
    r"(?P<unit>[A-Za-z0-9_.@-]+\.service)\b",
    re.IGNORECASE,
)
_SERVICE_LEGACY_RE = re.compile(
    r"\b(?:sudo\s+)?service\s+(?P<unit>[A-Za-z0-9_.@-]+)\s+"
    r"(?P<action>start|stop|restart|reload|kill)\b",
    re.IGNORECASE,
)
_CONFIG_FIELD_RE = re.compile(
    r"(?<![A-Za-z0-9_.-])(?P<field>[A-Za-z][A-Za-z0-9_.-]{0,63})\s*=",
)
_DYNAMIC_LIBRARY_RE = re.compile(r"\b(?P<library>lib[A-Za-z0-9_.-]+\.so(?:\.[0-9.]+)*)\b")

# ``socket``/``sendto`` by themselves describe ordinary network code.  Keep
# them as evidence, but do not make them sufficient for the less restrictive
# safe_to_audit classification; an ECAN-specific marker must also exist.
_ECAN_MARKERS: tuple[tuple[str, re.Pattern[str], bool], ...] = (
    ("library:libecanmaster.so", re.compile(r"\blibecanmaster\.so\b", re.I), True),
    ("library:libecan", re.compile(r"\blibecan(?:[A-Za-z0-9_.-]*)\.so\b", re.I), True),
    ("token:ecan_master", re.compile(r"\becan_master\b", re.I), True),
    ("token:PF_CAN", re.compile(r"\bPF_CAN\b", re.I), True),
    ("token:CAN_RAW", re.compile(r"\bCAN_RAW\b", re.I), True),
    ("path:/dev/can", re.compile(r"/dev/can(?:[0-9A-Za-z_.-]*)", re.I), True),
    ("api:socket", re.compile(r"\bsocket(?:@|\b)", re.I), False),
    ("api:sendto", re.compile(r"\bsendto(?:@|\b)", re.I), False),
    ("api:recvfrom", re.compile(r"\brecvfrom(?:@|\b)", re.I), False),
)


def _text(value: str | bytes | None) -> str:
    """Normalise pre-collected text without touching the file system."""

    if value is None:
        return ""
    if isinstance(value, bytes):
        value = value.decode("utf-8", errors="replace")
    # Raw binary fragments commonly separate command tokens by NUL; replacing
    # them lets the command detector recognise an otherwise identical string.
    return value.replace("\x00", " ")


def _unique(items: Iterable[str]) -> tuple[str, ...]:
    return tuple(dict.fromkeys(item for item in items if item))


def _service_controls(text: str) -> tuple[str, ...]:
    markers: list[str] = []
    for match in _SERVICE_CONTROL_RE.finditer(text):
        markers.append(
            "systemctl "
            f"{match.group('action').lower()} {match.group('unit').lower()}"
        )
    for match in _SERVICE_LEGACY_RE.finditer(text):
        markers.append(
            "service "
            f"{match.group('unit').lower()} {match.group('action').lower()}"
        )
    return _unique(markers)


def _ecan_markers(text: str) -> tuple[tuple[str, ...], bool]:
    markers: list[str] = []
    ecan_specific = False
    for marker, pattern, is_specific in _ECAN_MARKERS:
        if pattern.search(text):
            markers.append(marker)
            ecan_specific = ecan_specific or is_specific
    return _unique(markers), ecan_specific


def _libraries(text: str) -> tuple[str, ...]:
    return _unique(
        f"library:{match.group('library')}"
        for match in _DYNAMIC_LIBRARY_RE.finditer(text)
    )


def _config_fields(text: str) -> tuple[str, ...]:
    """Extract possible configuration keys, preserving their first spelling.

    This intentionally returns fields rather than values so a Profile has
    useful structural evidence without accidentally persisting a calibration
    or other mutable robot setting.
    """

    fields: list[str] = []
    seen_lower: set[str] = set()
    for match in _CONFIG_FIELD_RE.finditer(text):
        field = match.group("field")
        lowered = field.lower()
        if lowered in seen_lower:
            continue
        seen_lower.add(lowered)
        fields.append(field)
    return tuple(fields)


def audit_vendor_runtime(
    binary_strings: str | bytes | None,
    dynamic_library_info: str | bytes | None = None,
    config_text: str | bytes | None = None,
) -> VendorRuntimeAudit:
    """Classify supplied static evidence without executing or reading anything.

    Priority is deliberate: a host-service command is a process-side-effect
    hazard even if the same runtime also clearly has ECAN markers and a valid
    configuration.  A caller must use a separate reviewed route instead of
    assuming an outbound-frame shim can neutralise process side effects.
    """

    strings_text = _text(binary_strings)
    library_text = _text(dynamic_library_info)
    config_source = _text(config_text)
    combined_runtime_text = "\n".join((strings_text, library_text))

    service_controls = _service_controls(combined_runtime_text)
    ecan_markers, ecan_specific = _ecan_markers(combined_runtime_text)
    dynamic_libraries = _libraries(library_text or strings_text)
    config_fields = _config_fields("\n".join((strings_text, config_source)))

    if service_controls:
        classification = PROCESS_SIDE_EFFECT_HAZARD
        reason = (
            "static evidence contains host service-control command(s); do not "
            "launch this runtime as a motion route"
        )
    elif ecan_specific:
        classification = SAFE_TO_AUDIT
        reason = (
            "static ECAN/config evidence found with no recognised host "
            "service-control command; static evidence still does not authorise motion"
        )
    else:
        classification = UNKNOWN
        reason = (
            "static evidence lacks a recognised ECAN-specific marker; retain "
            "a fail-closed motion decision"
        )

    return VendorRuntimeAudit(
        schema_version=STATIC_AUDIT_SCHEMA_VERSION,
        risk_classification=classification,
        service_control_markers=service_controls,
        ecan_api_markers=ecan_markers,
        dynamic_library_markers=dynamic_libraries,
        config_fields=config_fields,
        reason=reason,
    )
