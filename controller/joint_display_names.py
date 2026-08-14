from __future__ import annotations

"""Chinese operator-facing names for the CD1 legs and joints.

The control protocol continues to use numeric leg/joint identifiers.  This
module is deliberately display-only so UI wording can stay consistent without
changing any command masks, telemetry parsing, or saved runtime parameters.
"""

import re
from collections.abc import Iterable


LEG_DISPLAY_NAMES = {
    1: "左前腿",
    2: "右前腿",
    3: "左后腿",
    4: "右后腿",
}

JOINT_DISPLAY_NAMES = {
    1: "侧摆关节",
    2: "髋关节",
    3: "膝关节",
    4: "轮关节",
}

LEG_SHORT_NAMES = {
    1: "左前",
    2: "右前",
    3: "左后",
    4: "右后",
}

JOINT_SHORT_NAMES = {
    1: "侧摆",
    2: "髋",
    3: "膝",
    4: "轮",
}


def _number(value: object) -> int | None:
    try:
        return int(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return None


def leg_display_name(leg: object) -> str:
    number = _number(leg)
    return LEG_DISPLAY_NAMES.get(number, f"腿{leg}")


def joint_display_name(joint: object) -> str:
    number = _number(joint)
    return JOINT_DISPLAY_NAMES.get(number, f"关节{joint}")


def axis_display_name(leg: object, joint: object) -> str:
    return f"{leg_display_name(leg)} {joint_display_name(joint)}"


def leg_short_name(leg: object) -> str:
    number = _number(leg)
    return LEG_SHORT_NAMES.get(number, leg_display_name(leg))


def joint_short_name(joint: object) -> str:
    number = _number(joint)
    return JOINT_SHORT_NAMES.get(number, joint_display_name(joint))


def compact_axis_display_name(leg: object, joint: object) -> str:
    return f"{leg_short_name(leg)} {joint_short_name(joint)}"


def format_leg_names(legs: Iterable[object], separator: str = "、") -> str:
    return separator.join(leg_display_name(leg) for leg in legs)


def format_joint_names(joints: Iterable[object], separator: str = "、") -> str:
    return separator.join(joint_display_name(joint) for joint in joints)


_COMBINED_LJ_RE = re.compile(
    r"(?<![A-Za-z0-9_])L([1-4])J([1-4])(?![A-Za-z0-9_])"
)
_COMBINED_CN_J_RE = re.compile(r"腿\s*([1-4])\s*[- ]?\s*J([1-4])")
_COMBINED_CN_RE = re.compile(r"腿\s*([1-4])\s*关节\s*([1-4])")
_LEG_RE = re.compile(r"腿\s*([1-4])(?!\d)")
_JOINT_RE = re.compile(r"关节\s*([1-4])(?!\d)")
_J_RE = re.compile(r"(?<![A-Za-z0-9_])J([1-4])(?![A-Za-z0-9_])")


def humanize_runtime_text(text: str) -> str:
    """Translate axis tokens in text shown to operators.

    Callers should keep the original text for parsing and diagnostic files.
    The conservative ASCII boundaries avoid rewriting protocol variables such
    as ``CD1_J23_KP``.
    """

    value = str(text)
    value = _COMBINED_LJ_RE.sub(
        lambda match: axis_display_name(match.group(1), match.group(2)), value
    )
    value = _COMBINED_CN_J_RE.sub(
        lambda match: axis_display_name(match.group(1), match.group(2)), value
    )
    value = _COMBINED_CN_RE.sub(
        lambda match: axis_display_name(match.group(1), match.group(2)), value
    )
    value = _LEG_RE.sub(lambda match: leg_display_name(match.group(1)), value)
    value = _JOINT_RE.sub(
        lambda match: joint_display_name(match.group(1)), value
    )
    value = _J_RE.sub(lambda match: joint_display_name(match.group(1)), value)
    return value


def humanize_temperature_log_preview(text: str) -> str:
    """Show saved numeric temperature rows with descriptive axis names.

    The file on disk retains the stable numeric schema required by existing
    parsers.  Only the in-application preview is transformed.
    """

    rendered: list[str] = []
    for line in str(text).splitlines():
        if line.startswith("检测时间\t主机\t腿\t关节\t") or line.startswith(
            "# 检测时间\t主机\t腿\t关节\t"
        ):
            rendered.append(
                line.replace("\t腿\t关节\t", "\t腿部\t关节名称\t", 1)
            )
            continue
        fields = line.split("\t")
        if len(fields) >= 9 and fields[2] in {"1", "2", "3", "4"} and fields[3] in {
            "1",
            "2",
            "3",
            "4",
        }:
            fields[2] = leg_display_name(fields[2])
            fields[3] = joint_display_name(fields[3])
            rendered.append("\t".join(fields))
            continue
        rendered.append(humanize_runtime_text(line))
    return "\n".join(rendered)
