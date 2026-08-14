from __future__ import annotations

"""Create the operator-facing Excel report for one-click inspections.

The JSON/JSONL and two-second text log remain the audit source of truth.  This
module turns the already-finalised report into a readable, filterable workbook
without performing any network, SSH, or robot-control work.
"""

import math
import os
import unicodedata
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Iterator

from .joint_display_names import axis_display_name


STATUS_TEXT = {"success": "成功", "warning": "预警", "failure": "失败"}
STATUS_COLORS = {
    "success": {"fill": "#E6F4EA", "font": "#137333"},
    "warning": {"fill": "#FFF4CE", "font": "#8A5A00"},
    "failure": {"fill": "#FCE8E6", "font": "#C5221F"},
}
AXIS_COLORS = (
    "#38BDF8", "#A78BFA", "#34D399", "#FBBF24",
    "#FB7185", "#22D3EE", "#C084FC", "#4ADE80",
    "#F97316", "#60A5FA", "#E879F9", "#2DD4BF",
    "#FACC15", "#818CF8", "#F472B6", "#84CC16",
)
LEG_NAMES = {1: "左前腿", 2: "右前腿", 3: "左后腿", 4: "右后腿"}
COMPLETENESS_FAILURE_THRESHOLD = 0.20
COMPLETENESS_SUCCESS_THRESHOLD = 0.80


class InspectionWorkbookError(RuntimeError):
    """Raised when the final Excel workbook cannot be materialised."""


@dataclass(frozen=True)
class InspectionLogSample:
    captured_at: datetime
    elapsed_seconds: float
    host: str
    leg: int
    joint: int
    angle_deg: float
    motor_celsius: float
    driver_celsius: float

    @property
    def axis(self) -> str:
        return f"L{self.leg}J{self.joint}"


@dataclass(frozen=True)
class InspectionLogData:
    path: Path | None
    sample_count: int
    elapsed_point_count: int
    malformed_rows: int

    def iter_samples(self) -> Iterator[InspectionLogSample]:
        if self.path is None:
            return
        yield from _iter_inspection_samples(self.path)

    def iter_time_points(
        self,
    ) -> Iterator[tuple[float, dict[str, InspectionLogSample]]]:
        elapsed: float | None = None
        samples: dict[str, InspectionLogSample] = {}
        for sample in self.iter_samples():
            if elapsed is not None and sample.elapsed_seconds != elapsed:
                yield elapsed, samples
                samples = {}
            elapsed = sample.elapsed_seconds
            samples[sample.axis] = sample
        if elapsed is not None:
            yield elapsed, samples


@dataclass
class _InspectionAxisSummary:
    count: int = 0
    angle_min: float | None = None
    angle_max: float | None = None
    motor_sum: float = 0.0
    motor_max: float | None = None
    driver_sum: float = 0.0
    driver_max: float | None = None

    def observe(self, sample: InspectionLogSample) -> None:
        self.count += 1
        self.angle_min = (
            sample.angle_deg
            if self.angle_min is None
            else min(self.angle_min, sample.angle_deg)
        )
        self.angle_max = (
            sample.angle_deg
            if self.angle_max is None
            else max(self.angle_max, sample.angle_deg)
        )
        self.motor_sum += sample.motor_celsius
        self.motor_max = (
            sample.motor_celsius
            if self.motor_max is None
            else max(self.motor_max, sample.motor_celsius)
        )
        self.driver_sum += sample.driver_celsius
        self.driver_max = (
            sample.driver_celsius
            if self.driver_max is None
            else max(self.driver_max, sample.driver_celsius)
        )


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    try:
        number = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _parse_inspection_sample(
    line: str,
    origin: datetime | None,
) -> tuple[InspectionLogSample | None, datetime | None, bool]:
    if not line or not line[0].isdigit():
        return None, origin, False
    fields = line.rstrip("\r\n").split("\t")
    if len(fields) != 9:
        return None, origin, True
    try:
        captured = datetime.fromisoformat(fields[0])
        leg = int(fields[2])
        joint = int(fields[3])
        angle = float(fields[4])
        motor = float(fields[6])
        driver = float(fields[7])
    except (ValueError, OverflowError):
        return None, origin, True
    if (
        captured.tzinfo is None
        or not 1 <= leg <= 4
        or not 1 <= joint <= 4
        or not all(math.isfinite(value) for value in (angle, motor, driver))
        or not -40.0 <= motor <= 200.0
        or not -40.0 <= driver <= 200.0
    ):
        return None, origin, True
    if origin is None:
        origin = captured
    return (
        InspectionLogSample(
            captured_at=captured,
            elapsed_seconds=max(0.0, (captured - origin).total_seconds()),
            host=fields[1],
            leg=leg,
            joint=joint,
            angle_deg=angle,
            motor_celsius=motor,
            driver_celsius=driver,
        ),
        origin,
        False,
    )


def _iter_inspection_samples(target: Path) -> Iterator[InspectionLogSample]:
    origin: datetime | None = None
    with target.open("r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            sample, origin, _malformed = _parse_inspection_sample(line, origin)
            if sample is not None:
                yield sample


def read_inspection_log(path: str | Path | None) -> InspectionLogData:
    """Index the nine-column log without retaining its samples in RAM."""

    if not path:
        return InspectionLogData(None, 0, 0, 0)
    target = Path(path)
    origin: datetime | None = None
    previous_elapsed: float | None = None
    sample_count = 0
    elapsed_point_count = 0
    malformed = 0
    with target.open("r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            sample, origin, invalid = _parse_inspection_sample(line, origin)
            if invalid:
                malformed += 1
            if sample is None:
                continue
            sample_count += 1
            if sample.elapsed_seconds != previous_elapsed:
                elapsed_point_count += 1
                previous_elapsed = sample.elapsed_seconds
    return InspectionLogData(target, sample_count, elapsed_point_count, malformed)


def _status(value: object) -> str:
    normalized = str(value or "failure")
    return normalized if normalized in STATUS_TEXT else "failure"


def _status_summary(items: Sequence[object], field: str) -> tuple[str, str]:
    statuses = [
        _status(item.get(field))
        for item in items
        if isinstance(item, Mapping)
    ]
    counts = {name: statuses.count(name) for name in STATUS_TEXT}
    worst = (
        "failure" if counts["failure"]
        else "warning" if counts["warning"]
        else "success"
    )
    return (
        f"成功 {counts['success']}　预警 {counts['warning']}　失败 {counts['failure']}",
        worst,
    )


def _number(value: object) -> float | None:
    return _finite(value)


def _reasons(value: object) -> str:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        return "-"
    text = "；".join(str(item) for item in value if str(item).strip())
    return text or "-"


def _axis_code(value: object) -> str | None:
    if isinstance(value, str):
        normalized = value.strip().upper()
        if len(normalized) == 4 and normalized[0] == "L" and normalized[2] == "J":
            try:
                leg, joint = int(normalized[1]), int(normalized[3])
            except ValueError:
                return None
            if 1 <= leg <= 4 and 1 <= joint <= 4:
                return normalized
    if (
        isinstance(value, Sequence)
        and not isinstance(value, (str, bytes))
        and len(value) == 2
    ):
        try:
            leg, joint = int(value[0]), int(value[1])
        except (TypeError, ValueError):
            return None
        if 1 <= leg <= 4 and 1 <= joint <= 4:
            return f"L{leg}J{joint}"
    return None


def _worst(*statuses: str) -> str:
    if "failure" in statuses:
        return "failure"
    if "warning" in statuses:
        return "warning"
    return "success"


def _device_model(report: Mapping[str, object]) -> str:
    """Return the saved run model without trusting arbitrary report text."""

    model = str(report.get("device_model") or "CD1").strip().upper()
    return model if model in {"CD1", "M20S"} else "CD1"


def _visible_axis_codes(report: Mapping[str, object]) -> list[str]:
    """Return axes intended for the operator-facing workbook.

    Timed/unlimited runs have no stage sheet and should show only the joints
    selected for that run.  Quick/complete inspections retain the full
    16-joint overview.  Raw JSON/JSONL and the safety log are deliberately not
    filtered by this presentation helper.
    """

    all_axes = [f"L{leg}J{joint}" for leg in range(1, 5) for joint in range(1, 5)]
    selected = {
        axis
        for axis in (_axis_code(value) for value in report.get("selected_axes", []))
        if axis is not None
    }
    if not bool(report.get("show_stage_results", True)) and selected:
        return [axis for axis in all_axes if axis in selected]
    return all_axes


def normalize_timed_run_report(report: Mapping[str, object]) -> dict[str, object]:
    """Adapt a timed/unlimited JSON report to the shared three-page schema.

    Stability verdicts remain sourced from the selected moving joints.  The
    dedicated two-second log is used to add the remaining joints to the visual
    temperature/angle report; their lack of movement is never a stationary
    failure because they were not commanded to move.
    """

    normalized = dict(report)
    normalized["format"] = "CD1_TIMED_RUN_REPORT_V2"
    normalized["show_stage_results"] = False
    normalized["stages"] = []
    normalized["started_at"] = report.get("started_at") or report.get("start")
    normalized["ended_at"] = report.get("ended_at") or report.get("end")
    timed = report.get("planned_seconds") is not None
    normalized["test_mode"] = "timed" if timed else "unlimited"
    normalized["test_name"] = "定时检测" if timed else "不限时检测"

    selected_axes = {
        axis
        for axis in (_axis_code(value) for value in report.get("selected_axes", []))
        if axis is not None
    }
    hard_fused_axes = {
        axis
        for axis in (_axis_code(value) for value in report.get("hard_fused_axes", []))
        if axis is not None
    }
    effective_axes = selected_axes - hard_fused_axes
    normalized["selected_axes"] = sorted(selected_axes)
    normalized["hard_fused_axes"] = sorted(hard_fused_axes)
    visible_axes = set(_visible_axis_codes(normalized))

    visual_rows = report.get("visual_joint_stats")
    raw_joint_stats = report.get("joint_stats")
    # New reports retain the raw per-axis mapping as the audit source. Always
    # rebuild presentation rows from it so a historical workbook saved under
    # an older completeness policy is recoloured using the current thresholds.
    # Only legacy presentation-only reports need the stored visual rows.
    if (
        not isinstance(raw_joint_stats, Mapping)
        and isinstance(visual_rows, Sequence)
        and not isinstance(visual_rows, (str, bytes))
    ):
        normalized["joint_stats"] = [
            dict(row)
            for row in visual_rows
            if isinstance(row, Mapping)
            and _axis_code(row.get("axis") or (row.get("leg"), row.get("joint")))
            in visible_axes
        ]
        return normalized

    try:
        log_data = read_inspection_log(str(report.get("temperature_log_path") or ""))
    except OSError:
        log_data = InspectionLogData(None, 0, 0, 0)
    summaries: dict[str, _InspectionAxisSummary] = {
        f"L{leg}J{joint}": _InspectionAxisSummary()
        for leg in range(1, 5)
        for joint in range(1, 5)
    }
    for sample in log_data.iter_samples():
        summaries[sample.axis].observe(sample)

    raw_stats = raw_joint_stats
    stats_by_axis = raw_stats if isinstance(raw_stats, Mapping) else {}
    warning_limit = _finite(report.get("temperature_warning_celsius")) or 65.0
    joint_rows: list[dict[str, object]] = []
    for axis in _visible_axis_codes(normalized):
            leg, joint = int(axis[1]), int(axis[3])
            raw = stats_by_axis.get(axis)
            stat = dict(raw) if isinstance(raw, Mapping) else {}
            logged = summaries[axis]
            samples = int(stat.get("sample_count", logged.count) or 0)
            angle_min = _finite(stat.get("angle_min_deg"))
            angle_max = _finite(stat.get("angle_max_deg"))
            motor_avg = _finite(stat.get("motor_temperature_average_c"))
            motor_max = _finite(stat.get("motor_temperature_max_c"))
            driver_avg = _finite(stat.get("driver_temperature_average_c"))
            driver_max = _finite(stat.get("driver_temperature_max_c"))
            if angle_min is None:
                angle_min = logged.angle_min
            if angle_max is None:
                angle_max = logged.angle_max
            if motor_avg is None and logged.count:
                motor_avg = logged.motor_sum / logged.count
            if motor_max is None:
                motor_max = logged.motor_max
            if driver_avg is None and logged.count:
                driver_avg = logged.driver_sum / logged.count
            if driver_max is None:
                driver_max = logged.driver_max

            quality_status = "success"
            quality_reasons: list[str] = []
            completeness = _finite(stat.get("completeness"))
            if stat:
                if completeness is None or completeness < COMPLETENESS_FAILURE_THRESHOLD:
                    quality_status = "failure"
                    quality_reasons.append(
                        "从未获得完整数据"
                        if samples == 0
                        else f"记录完整率低于20%（{completeness:.2%}）"
                    )
                elif completeness <= COMPLETENESS_SUCCESS_THRESHOLD:
                    quality_status = "warning"
                    quality_reasons.append(
                        f"记录完整率为20%～80%，预警（{completeness:.2%}）"
                    )
                if stat.get("long_time_read_failure"):
                    quality_status = "failure"
                    quality_reasons.append("存在连续30秒无完整数据")
            elif not logged.count:
                quality_status = "failure"
                quality_reasons.append("本次报告没有该关节的可用反馈")

            temperature_reasons = list(quality_reasons)
            temperature_status = quality_status
            motor_zero = bool(stat.get("motor_zero_temperature_failure"))
            driver_zero = bool(stat.get("driver_zero_temperature_failure"))
            if motor_zero:
                temperature_status = "failure"
                temperature_reasons.append("电机温度连续30秒为0°C")
            if driver_zero:
                temperature_status = "failure"
                temperature_reasons.append("驱动器温度连续30秒为0°C")
            hottest = max(
                (value for value in (motor_max, driver_max) if value is not None),
                default=None,
            )
            if hottest is not None and hottest > warning_limit:
                temperature_status = "failure"
                temperature_reasons.append(
                    f"最高温度 {hottest:.1f}°C 超过预警阈值 {warning_limit:.1f}°C"
                )

            angle_reasons = list(quality_reasons)
            angle_status = quality_status
            stationary = bool(stat.get("long_time_stationary")) and axis in effective_axes
            if stationary:
                angle_status = "failure"
                angle_reasons.append("指定运动关节存在长时间不摆动")
            joint_rows.append(
                {
                    "axis": axis,
                    "leg": leg,
                    "joint": joint,
                    "display_name": axis_display_name(leg, joint),
                    "selected_for_motion": axis in effective_axes,
                    "samples": samples if stat else logged.count,
                    "completeness": completeness,
                    "angle_min_deg": angle_min,
                    "angle_max_deg": angle_max,
                    "angle_range_deg": (
                        angle_max - angle_min
                        if angle_min is not None and angle_max is not None
                        else None
                    ),
                    "motor_avg_c": motor_avg,
                    "motor_max_c": motor_max,
                    "driver_avg_c": driver_avg,
                    "driver_max_c": driver_max,
                    "motor_zero_temperature_failure": motor_zero,
                    "driver_zero_temperature_failure": driver_zero,
                    "stationary": stationary,
                    "data_timeout": bool(stat.get("long_time_read_failure")),
                    "temperature_status": temperature_status,
                    "angle_status": angle_status,
                    "status": _worst(temperature_status, angle_status),
                    "temperature_reasons": list(dict.fromkeys(temperature_reasons)),
                    "angle_reasons": list(dict.fromkeys(angle_reasons)),
                    "reasons": list(
                        dict.fromkeys(temperature_reasons + angle_reasons)
                    ),
                }
            )
    normalized["joint_stats"] = joint_rows
    normalized["visual_joint_stats"] = joint_rows
    normalized["events"] = [
        {
            **dict(event),
            "event": event.get("event_type", "事件"),
            "level": event.get("severity", "info"),
            "at": f"+{float(event.get('elapsed_seconds', 0.0)):.3f}s",
        }
        for event in report.get("events", [])
        if isinstance(event, Mapping)
    ]
    return normalized


def _axis_label(axis: object) -> str:
    text = str(axis)
    if len(text) == 4 and text[0] == "L" and text[2] == "J":
        try:
            return axis_display_name(int(text[1]), int(text[3]))
        except (TypeError, ValueError):
            pass
    return text


def _wrapped_line_count(value: object, column_units: int) -> int:
    """Estimate Excel wrapped lines without relying on its auto-height.

    XlsxWriter deliberately does not calculate row height for wrapped text.
    The stage table can contain all sixteen Chinese joint labels, so using a
    fixed height cuts the final row off in Excel and common previewers.  Wide
    CJK characters are counted as two display units; explicit newlines retain
    their own rows.
    """

    available = max(1, int(column_units))
    lines = str(value or "-").splitlines() or [""]
    total = 0
    for line in lines:
        width = sum(
            2 if unicodedata.east_asian_width(character) in {"W", "F"} else 1
            for character in line
        )
        total += max(1, math.ceil(width / available))
    return total


def _wrapped_row_height(
    *columns: tuple[object, int],
    minimum: float = 31.0,
    maximum: float = 180.0,
) -> float:
    """Return a conservative readable height for a row of wrapped cells."""

    line_count = max(
        (_wrapped_line_count(value, width) for value, width in columns),
        default=1,
    )
    return min(float(maximum), max(float(minimum), 16.0 * line_count))


def _xlsxwriter_module() -> Any:
    try:
        import xlsxwriter  # type: ignore[import-not-found]
    except ImportError as exc:
        raise InspectionWorkbookError(
            "Excel报告组件XlsxWriter未安装，无法生成正式.xlsx报告"
        ) from exc
    return xlsxwriter


def generate_inspection_workbook(
    report: Mapping[str, object],
    destination: str | Path,
    *,
    include_stage_sheet: bool | None = None,
) -> Path:
    """Write one atomic, coloured .xlsx workbook and return its final path."""

    xlsxwriter = _xlsxwriter_module()
    target = Path(destination)
    if target.suffix.lower() != ".xlsx":
        target = target.with_suffix(".xlsx")
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_suffix(target.suffix + ".tmp")
    if temporary.exists():
        temporary.unlink()

    log_error = ""
    try:
        log_data = read_inspection_log(str(report.get("temperature_log_path") or ""))
    except OSError as exc:
        log_data = InspectionLogData(None, 0, 0, 0)
        log_error = f"原始温度/角度日志无法读取：{exc}"

    workbook = xlsxwriter.Workbook(
        str(temporary),
        {
            # Worksheet rows are flushed to temporary files instead of being
            # retained in RAM for the lifetime of a long inspection export.
            "constant_memory": True,
            "in_memory": False,
            "strings_to_numbers": False,
            "strings_to_formulas": False,
            "strings_to_urls": False,
        },
    )
    device_model = _device_model(report)
    workbook.set_properties(
        {
            "title": f"{device_model} {report.get('test_name') or '一键检测'}报告",
            "subject": f"{device_model}关节快速/一键检测结果",
            "author": f"{device_model}关节测试控制台",
            "comments": (
                f"由{device_model}关节测试控制台离线生成；"
                "未验证机械关节停稳。"
            ),
        }
    )
    formats = _create_formats(workbook)
    try:
        _write_overview_sheet(workbook, formats, report, log_data, log_error)
        if include_stage_sheet is None:
            include_stage_sheet = bool(report.get("show_stage_results", True))
        if include_stage_sheet:
            _write_stage_sheet(workbook, formats, report)
        _write_temperature_sheet(workbook, formats, report, log_data, log_error)
        _write_angle_sheet(workbook, formats, report, log_data, log_error)
        workbook.close()
        os.replace(temporary, target)
    except Exception:
        try:
            workbook.close()
        except Exception:
            pass
        try:
            temporary.unlink()
        except OSError:
            pass
        raise
    return target


def generate_timed_run_workbook(
    report: Mapping[str, object],
    destination: str | Path,
) -> tuple[Path, dict[str, object]]:
    """Generate the shared three-sheet workbook for timed/unlimited runs."""

    normalized = normalize_timed_run_report(report)
    path = generate_inspection_workbook(
        normalized,
        destination,
        include_stage_sheet=False,
    )
    return path, normalized


def _create_formats(workbook: Any) -> dict[str, Any]:
    base_font = "Microsoft YaHei"
    formats: dict[str, Any] = {
        "title": workbook.add_format(
            {"font_name": base_font, "font_size": 18, "bold": True, "font_color": "#FFFFFF", "bg_color": "#17365D", "align": "left", "valign": "vcenter"}
        ),
        "section": workbook.add_format(
            {"font_name": base_font, "font_size": 12, "bold": True, "font_color": "#FFFFFF", "bg_color": "#245B8F", "align": "left", "valign": "vcenter"}
        ),
        "header": workbook.add_format(
            {"font_name": base_font, "font_size": 10, "bold": True, "font_color": "#FFFFFF", "bg_color": "#2F75B5", "align": "center", "valign": "vcenter", "text_wrap": True, "border": 1, "border_color": "#B4C7E7"}
        ),
        "label": workbook.add_format(
            {"font_name": base_font, "bold": True, "font_color": "#203864", "bg_color": "#D9EAF7", "valign": "vcenter", "border": 1, "border_color": "#D6E4F0"}
        ),
        "text": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "valign": "top"}
        ),
        "wrap": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "valign": "top", "text_wrap": True}
        ),
        "integer": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "num_format": "0", "align": "right"}
        ),
        "decimal": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "num_format": "0.0", "align": "right"}
        ),
        "decimal3": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "num_format": "0.000", "align": "right"}
        ),
        "percent": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "num_format": "0.0%", "align": "right"}
        ),
        "datetime": workbook.add_format(
            {"font_name": base_font, "font_color": "#1F2937", "num_format": "yyyy-mm-dd hh:mm:ss", "align": "left"}
        ),
        "note": workbook.add_format(
            {"font_name": base_font, "font_color": "#5B6573", "italic": True, "text_wrap": True, "valign": "top"}
        ),
    }
    for status, colors in STATUS_COLORS.items():
        formats[f"status_{status}"] = workbook.add_format(
            {"font_name": base_font, "bold": True, "font_color": colors["font"], "bg_color": colors["fill"], "align": "center", "valign": "vcenter", "border": 1, "border_color": "#D6DCE5"}
        )
        formats[f"row_{status}"] = workbook.add_format(
            {"font_name": base_font, "font_color": colors["font"], "bg_color": colors["fill"], "valign": "top", "text_wrap": True, "border": 1, "border_color": "#D6DCE5"}
        )
        formats[f"row_number_{status}"] = workbook.add_format(
            {"font_name": base_font, "font_color": colors["font"], "bg_color": colors["fill"], "num_format": "0.0", "align": "right", "valign": "top", "border": 1, "border_color": "#D6DCE5"}
        )
        formats[f"card_{status}"] = workbook.add_format(
            {"font_name": base_font, "font_size": 22, "bold": True, "font_color": colors["font"], "bg_color": colors["fill"], "align": "center", "valign": "vcenter", "border": 2, "border_color": colors["font"]}
        )
    return formats


def _write_overview_sheet(
    workbook: Any,
    formats: Mapping[str, Any],
    report: Mapping[str, object],
    log_data: InspectionLogData,
    log_error: str,
) -> None:
    sheet = workbook.add_worksheet("主页面")
    sheet.hide_gridlines(2)
    sheet.set_tab_color("#2F75B5")
    sheet.set_column("A:A", 18)
    sheet.set_column("B:B", 32)
    sheet.set_column("C:C", 3)
    sheet.set_column("D:H", 18)
    device_model = _device_model(report)
    sheet.merge_range(
        "A1:H2",
        f"{device_model} {report.get('test_name') or '一键检测'}正式报告",
        formats["title"],
    )
    sheet.set_row(0, 27)
    sheet.set_row(1, 12)

    parameters = report.get("parameters")
    parameter_text = "；".join(
        f"{name}={value}"
        for name, value in sorted(
            (parameters.items() if isinstance(parameters, Mapping) else ()),
            key=lambda item: str(item[0]),
        )
    ) or "-"
    planned_value = report.get("planned_seconds")
    planned_text = (
        "不限时"
        if planned_value is None
        else f"{_number(planned_value) or 0.0:g}秒"
    )
    info = (
        ("运行ID", report.get("run_id") or "-"),
        ("检测模式", report.get("test_mode") or "-"),
        ("开始时间", report.get("started_at") or "-"),
        ("结束时间", report.get("ended_at") or "-"),
        ("计划/实际", f"{planned_text} / {_number(report.get('actual_seconds')) or 0.0:.3f}秒"),
        ("温度预警阈值", f"{report.get('temperature_warning_celsius') or 65}°C"),
        ("反馈/曲线间隔", f"{report.get('feedback_interval_seconds') or 1}秒 / {report.get('chart_log_interval_seconds') or 2}秒"),
        ("硬熔断关节", "、".join(str(item) for item in report.get("hard_fused_axes", [])) or "无"),
        ("停止原因", report.get("stop_reason") or "-"),
        ("控制进程停止已确认", "是" if report.get("stop_confirmed") else "否"),
        ("运动参数", parameter_text),
    )
    result = _status(report.get("result"))
    stages = report.get("stages") if isinstance(report.get("stages"), Sequence) else []
    joints = report.get("joint_stats") if isinstance(report.get("joint_stats"), Sequence) else []
    summary_items = []
    if report.get("show_stage_results", True):
        summary_items.append(("流程", stages, "status"))
    summary_items.extend(
        (
            ("关节温度", joints, "temperature_status"),
            ("关节角度", joints, "angle_status"),
        )
    )
    summaries_by_row = {
        row: (label, items, field)
        for row, (label, items, field) in enumerate(summary_items, start=8)
    }
    # Write strictly in row order. XlsxWriter's constant-memory mode flushes a
    # row when the next one begins, so the old multi-row cards are represented
    # as wider single-row cards with the same report content.
    for row, (label, value) in enumerate(info, start=3):
        sheet.write(row, 0, label, formats["label"])
        sheet.write(row, 1, str(value), formats["wrap"])
        if row == 3:
            sheet.merge_range(
                row,
                3,
                row,
                7,
                f"总结果：{STATUS_TEXT[result]}",
                formats[f"card_{result}"],
            )
        if row in summaries_by_row:
            summary_label, items, field = summaries_by_row[row]
            summary, status = _status_summary(items, field)
            sheet.merge_range(
                row,
                3,
                row,
                7,
                f"{summary_label}：{summary}",
                formats[f"status_{status}"],
            )
        if row == 11:
            sheet.merge_range(
                row,
                3,
                row,
                7,
                "停止确认仅表示PC/SSH观察到控制进程退出；未验证机械关节停稳。"
                "正式Excel只展示结论与趋势；原始数据保留在JSON/JSONL和2秒日志中。",
                formats["note"],
            )

    issue_rows: list[tuple[str, str, str, str]] = []
    for stage in report.get("stages", []) if isinstance(report.get("stages"), Sequence) else []:
        if not isinstance(stage, Mapping):
            continue
        status = _status(stage.get("status"))
        if status != "success":
            issue_rows.append(("检测环节", str(stage.get("display_name") or "-"), status, _reasons(stage.get("reasons"))))
    for joint in report.get("joint_stats", []) if isinstance(report.get("joint_stats"), Sequence) else []:
        if not isinstance(joint, Mapping):
            continue
        status = _status(joint.get("status"))
        if status != "success":
            issue_rows.append(("关节", str(joint.get("display_name") or "-"), status, _reasons(joint.get("reasons"))))
    for event in report.get("events", []) if isinstance(report.get("events"), Sequence) else []:
        if not isinstance(event, Mapping):
            continue
        severity = str(event.get("severity") or "")
        if severity in {"warning", "error"}:
            issue_rows.append(("事件", str(event.get("event_type") or "-"), "warning" if severity == "warning" else "failure", str(event.get("message") or "-")))
    if log_error:
        issue_rows.append(("日志", "温度/角度数据", "failure", log_error))
    if log_data.malformed_rows:
        issue_rows.append(("日志", "温度/角度数据", "warning", f"忽略{log_data.malformed_rows}行损坏或无效记录"))

    start_row = 16
    sheet.merge_range(start_row, 0, start_row, 7, "异常与预警前置说明", formats["section"])
    header_row = start_row + 1
    headers = ("类型", "对象", "状态", "详细说明")
    for column, header in enumerate(headers):
        end_col = (0, 1, 2, 7)[column]
        if column == 3:
            sheet.merge_range(header_row, 3, header_row, 7, header, formats["header"])
        else:
            sheet.write(header_row, end_col, header, formats["header"])
    if not issue_rows:
        sheet.merge_range(header_row + 1, 0, header_row + 1, 7, "无异常或预警", formats["row_success"])
        issue_end = header_row + 1
    else:
        for offset, (kind, target, status, detail) in enumerate(issue_rows, start=1):
            row = header_row + offset
            row_format = formats[f"row_{status}"]
            sheet.write(row, 0, kind, row_format)
            sheet.write(row, 1, target, row_format)
            sheet.write(row, 2, STATUS_TEXT[status], formats[f"status_{status}"])
            sheet.merge_range(row, 3, row, 7, detail, row_format)
            sheet.set_row(
                row,
                _wrapped_row_height(
                    (kind, 18), (target, 34), (detail, 104), minimum=32.0
                ),
            )
        issue_end = header_row + len(issue_rows)

    sheet.freeze_panes(3, 0)
    sheet.set_landscape()
    sheet.fit_to_pages(1, 0)
    sheet.set_margins(0.3, 0.3, 0.5, 0.5)
    sheet.set_footer(f"&L{device_model}关节测试控制台&C第 &P / &N 页&R&F")


def _write_stage_sheet(workbook: Any, formats: Mapping[str, Any], report: Mapping[str, object]) -> None:
    sheet = workbook.add_worksheet("流程结果")
    sheet.hide_gridlines(2)
    sheet.set_tab_color("#2F75B5")
    headers = (
        "序号", "检测环节", "计划秒", "实际秒", "状态", "异常/预警原因",
    )
    widths = (8, 42, 12, 12, 12, 68)
    for column, (header, width) in enumerate(zip(headers, widths)):
        sheet.set_column(column, column, width)
        sheet.write(0, column, header, formats["header"])
    stages = report.get("stages") if isinstance(report.get("stages"), Sequence) else []
    for row, stage in enumerate(stages, start=1):
        if not isinstance(stage, Mapping):
            continue
        status = _status(stage.get("status"))
        text_format = formats[f"row_{status}"]
        number_format = formats[f"row_number_{status}"]
        reasons = _reasons(stage.get("reasons"))
        values = (
            int(stage.get("index", row) or row),
            str(stage.get("display_name") or "-"),
            _number(stage.get("duration_seconds")),
            _number(stage.get("actual_seconds")),
        )
        for column, value in enumerate(values):
            sheet.write(row, column, value, number_format if column in {0, 2, 3} else text_format)
        sheet.write(row, 4, STATUS_TEXT[status], formats[f"status_{status}"])
        sheet.write(row, 5, reasons, text_format)
        sheet.set_row(
            row,
            _wrapped_row_height(
                (values[1], 42),
                (reasons, 68),
            ),
        )
    last_row = max(1, len(stages))
    sheet.autofilter(0, 0, last_row, len(headers) - 1)
    sheet.set_landscape()
    sheet.fit_to_pages(1, 0)
    sheet.repeat_rows(0)
    sheet.set_footer(f"&L{_device_model(report)}阶段结果&C第 &P / &N 页&R&F")


def _write_joint_sheet(workbook: Any, formats: Mapping[str, Any], report: Mapping[str, object]) -> None:
    sheet = workbook.add_worksheet("16关节汇总")
    sheet.hide_gridlines(2)
    sheet.set_tab_color("#70AD47")
    headers = (
        "关节", "状态", "全程样本", "最小角度°", "最大角度°", "活动范围°",
        "电机均温°C", "电机最高°C", "驱动均温°C", "驱动最高°C",
        "电机持续0°C失败", "驱动持续0°C失败", "原因",
    )
    widths = (22, 10, 11, 12, 12, 12, 13, 13, 13, 13, 16, 16, 58)
    for column, (header, width) in enumerate(zip(headers, widths)):
        sheet.set_column(column, column, width)
        sheet.write(0, column, header, formats["header"])
    joints = report.get("joint_stats") if isinstance(report.get("joint_stats"), Sequence) else []
    for row, joint in enumerate(joints, start=1):
        if not isinstance(joint, Mapping):
            continue
        status = _status(joint.get("status"))
        text_format = formats[f"row_{status}"]
        number_format = formats[f"row_number_{status}"]
        values = (
            str(joint.get("display_name") or "-"),
            STATUS_TEXT[status],
            int(joint.get("samples", 0) or 0),
            _number(joint.get("angle_min_deg")),
            _number(joint.get("angle_max_deg")),
            _number(joint.get("angle_range_deg")),
            _number(joint.get("motor_avg_c")),
            _number(joint.get("motor_max_c")),
            _number(joint.get("driver_avg_c")),
            _number(joint.get("driver_max_c")),
            "是" if joint.get("motor_zero_temperature_failure") else "否",
            "是" if joint.get("driver_zero_temperature_failure") else "否",
            _reasons(joint.get("reasons")),
        )
        for column, value in enumerate(values):
            if column == 1:
                cell_format = formats[f"status_{status}"]
            elif 2 <= column <= 9:
                cell_format = number_format
            else:
                cell_format = text_format
            sheet.write(row, column, value, cell_format)
        sheet.set_row(
            row,
            _wrapped_row_height((values[0], 32), (values[-1], 90)),
        )
    last_row = max(1, len(joints))
    sheet.autofilter(0, 0, last_row, len(headers) - 1)
    sheet.freeze_panes(1, 2)
    sheet.set_landscape()
    sheet.fit_to_pages(1, 0)
    sheet.repeat_rows(0)
    sheet.set_footer(f"&L{_device_model(report)}关节汇总&C第 &P / &N 页&R&F")


def _write_temperature_sheet(
    workbook: Any,
    formats: Mapping[str, Any],
    report: Mapping[str, object],
    log_data: InspectionLogData,
    log_error: str,
) -> None:
    sheet = workbook.add_worksheet("关节温度")
    sheet.hide_gridlines(2)
    sheet.set_tab_color("#ED7D31")
    sheet.merge_range("A1:AO2", "16关节温度状态与趋势", formats["title"])
    note = log_error or (
        f"有效记录{log_data.sample_count}行；忽略损坏/无效记录{log_data.malformed_rows}行。"
        "曲线数据来自程序每2秒保存的完整16关节反馈；原始行保留在日志中。"
    )
    sheet.merge_range("A3:AO3", note, formats["note"])
    sheet.set_row(2, 30)
    summary_headers = (
        "关节", "状态", "样本", "电机均温°C", "电机最高°C", "驱动均温°C",
        "驱动最高°C", "电机持续0°C", "驱动持续0°C", "温度判定原因",
    )
    summary_widths = (22, 10, 10, 13, 13, 13, 13, 14, 14, 58)
    for column, (header, width) in enumerate(zip(summary_headers, summary_widths)):
        sheet.set_column(column, column, width)
        sheet.write(4, column, header, formats["header"])
    joints = report.get("joint_stats") if isinstance(report.get("joint_stats"), Sequence) else []
    for row, joint in enumerate(joints, start=5):
        if not isinstance(joint, Mapping):
            continue
        status = _status(joint.get("temperature_status") or joint.get("status"))
        text_format = formats[f"row_{status}"]
        number_format = formats[f"row_number_{status}"]
        values = (
            str(joint.get("display_name") or "-"),
            STATUS_TEXT[status],
            int(joint.get("samples", 0) or 0),
            _number(joint.get("motor_avg_c")),
            _number(joint.get("motor_max_c")),
            _number(joint.get("driver_avg_c")),
            _number(joint.get("driver_max_c")),
            "是" if joint.get("motor_zero_temperature_failure") else "否",
            "是" if joint.get("driver_zero_temperature_failure") else "否",
            _reasons(joint.get("temperature_reasons") or joint.get("reasons")),
        )
        for column, value in enumerate(values):
            if column == 1:
                cell_format = formats[f"status_{status}"]
            elif 2 <= column <= 6:
                cell_format = number_format
            else:
                cell_format = text_format
            sheet.write(row, column, value, cell_format)
        sheet.set_row(row, _wrapped_row_height((values[0], 22), (values[-1], 58)))
    if not log_data.elapsed_point_count:
        sheet.merge_range("A24:Q33", "本次报告没有可绘制的温度数据", formats["note"])
        return
    data_start = 68
    # Keep chart helper data to the right of the visible summary.  Placing it
    # beside the raw table used to overwrite the summary column widths.
    helper_col = 12
    sheet.set_row(data_start, None, None, {"hidden": True})
    sheet.write(data_start, helper_col, "相对秒", formats["header"])
    axes = _visible_axis_codes(report)
    for index, axis in enumerate(axes):
        sheet.write(data_start, helper_col + 1 + index * 2, f"{_axis_label(axis)} 电机", formats["header"])
        sheet.write(data_start, helper_col + 2 + index * 2, f"{_axis_label(axis)} 驱动器", formats["header"])
    point_count = 0
    for row_offset, (value, point) in enumerate(log_data.iter_time_points(), start=1):
        row = data_start + row_offset
        sheet.set_row(row, None, None, {"hidden": True})
        sheet.write_number(row, helper_col, value, formats["decimal"])
        for index, axis in enumerate(axes):
            sample = point.get(axis)
            if sample is not None:
                sheet.write_number(row, helper_col + 1 + index * 2, sample.motor_celsius, formats["decimal"])
                sheet.write_number(row, helper_col + 2 + index * 2, sample.driver_celsius, formats["decimal"])
        point_count = row_offset
    sheet.set_column(helper_col, helper_col + len(axes) * 2, None, None, {"hidden": True})
    _insert_temperature_charts(workbook, sheet, data_start, point_count, helper_col, axes)
    # Keep the opening view on the four charts.  Freezing row 51 would freeze
    # the entire chart dashboard instead of only the raw-data header.


def _insert_temperature_charts(
    workbook: Any,
    sheet: Any,
    header_row: int,
    point_count: int,
    helper_col: int,
    axes: Sequence[str],
) -> None:
    first_row = header_row + 1
    last_row = header_row + point_count
    # Keep the two chart columns adjacent.  Anchoring the right charts on the
    # hidden helper columns makes WPS/Excel preserve a large horizontal gap.
    anchors = ((23, 0), (23, 8), (45, 0), (45, 8))
    visible_legs = [leg for leg in range(1, 5) if any(int(axis[1]) == leg for axis in axes)]
    for chart_index, leg in enumerate(visible_legs):
        chart = workbook.add_chart({"type": "line"})
        for visible_index, axis in enumerate(axes):
            if int(axis[1]) != leg:
                continue
            axis_index = (int(axis[1]) - 1) * 4 + int(axis[3]) - 1
            color = AXIS_COLORS[axis_index]
            motor_col = helper_col + 1 + visible_index * 2
            driver_col = motor_col + 1
            for suffix, column, dash in (("电机", motor_col, "solid"), ("驱动", driver_col, "dash")):
                chart.add_series(
                    {
                        "name": [sheet.name, header_row, column],
                        "categories": [sheet.name, first_row, helper_col, last_row, helper_col],
                        "values": [sheet.name, first_row, column, last_row, column],
                        "line": {"color": color, "width": 1.25, "dash_type": dash},
                    }
                )
        chart.set_title({"name": f"{LEG_NAMES[leg]}温度趋势（°C）", "name_font": {"name": "Microsoft YaHei", "size": 12}})
        chart.set_x_axis({"name": "相对时间（秒）", "num_format": "0", "major_gridlines": {"visible": False}})
        chart.set_y_axis({"name": "温度（°C）", "num_format": "0.0", "major_gridlines": {"visible": True, "line": {"color": "#E5E7EB"}}})
        chart.set_legend({"position": "bottom", "font": {"name": "Microsoft YaHei", "size": 8}})
        chart.show_hidden_data()
        chart.set_size({"width": 760, "height": 390})
        sheet.insert_chart(anchors[chart_index][0], anchors[chart_index][1], chart)


def _write_angle_sheet(
    workbook: Any,
    formats: Mapping[str, Any],
    report: Mapping[str, object],
    log_data: InspectionLogData,
    log_error: str,
) -> None:
    sheet = workbook.add_worksheet("关节角度")
    sheet.hide_gridlines(2)
    sheet.set_tab_color("#8064A2")
    sheet.merge_range("A1:W2", "16关节角度状态与趋势", formats["title"])
    note = log_error or (
        f"有效记录{log_data.sample_count}行；忽略损坏/无效记录{log_data.malformed_rows}行。"
        "未被当前阶段指定运动的关节仍记录角度，但不据此判定静止失败；原始行保留在日志中。"
    )
    sheet.merge_range("A3:W3", note, formats["note"])
    sheet.set_row(2, 30)
    summary_headers = (
        "关节", "状态", "样本", "最小角度°", "最大角度°", "活动范围°", "角度判定原因",
    )
    summary_widths = (22, 10, 10, 13, 13, 13, 64)
    for column, (header, width) in enumerate(zip(summary_headers, summary_widths)):
        sheet.set_column(column, column, width)
        sheet.write(4, column, header, formats["header"])
    joints = report.get("joint_stats") if isinstance(report.get("joint_stats"), Sequence) else []
    for row, joint in enumerate(joints, start=5):
        if not isinstance(joint, Mapping):
            continue
        status = _status(joint.get("angle_status") or joint.get("status"))
        text_format = formats[f"row_{status}"]
        number_format = formats[f"row_number_{status}"]
        values = (
            str(joint.get("display_name") or "-"),
            STATUS_TEXT[status],
            int(joint.get("samples", 0) or 0),
            _number(joint.get("angle_min_deg")),
            _number(joint.get("angle_max_deg")),
            _number(joint.get("angle_range_deg")),
            _reasons(joint.get("angle_reasons") or joint.get("reasons")),
        )
        for column, value in enumerate(values):
            if column == 1:
                cell_format = formats[f"status_{status}"]
            elif 2 <= column <= 5:
                cell_format = number_format
            else:
                cell_format = text_format
            sheet.write(row, column, value, cell_format)
        sheet.set_row(row, _wrapped_row_height((values[0], 22), (values[-1], 64)))
    if not log_data.elapsed_point_count:
        sheet.merge_range("A24:Q33", "本次报告没有可绘制的角度数据", formats["note"])
        return
    data_start = 68
    # Keep chart helper data clear of the visible summary columns.
    helper_col = 9
    sheet.set_row(data_start, None, None, {"hidden": True})
    sheet.write(data_start, helper_col, "相对秒", formats["header"])
    axes = _visible_axis_codes(report)
    for index, axis in enumerate(axes):
        sheet.write(data_start, helper_col + 1 + index, _axis_label(axis), formats["header"])
    point_count = 0
    for row_offset, (value, point) in enumerate(log_data.iter_time_points(), start=1):
        row = data_start + row_offset
        sheet.set_row(row, None, None, {"hidden": True})
        sheet.write_number(row, helper_col, value, formats["decimal"])
        for index, axis in enumerate(axes):
            sample = point.get(axis)
            if sample is not None:
                sheet.write_number(row, helper_col + 1 + index, sample.angle_deg, formats["decimal"])
        point_count = row_offset
    sheet.set_column(helper_col, helper_col + len(axes), None, None, {"hidden": True})
    _insert_angle_charts(workbook, sheet, data_start, point_count, helper_col, axes)
    # Keep the opening view on the four charts; raw rows retain an autofilter.


def _insert_angle_charts(
    workbook: Any,
    sheet: Any,
    header_row: int,
    point_count: int,
    helper_col: int,
    axes: Sequence[str],
) -> None:
    first_row = header_row + 1
    last_row = header_row + point_count
    anchors = ((23, 0), (23, 6), (45, 0), (45, 6))
    visible_legs = [leg for leg in range(1, 5) if any(int(axis[1]) == leg for axis in axes)]
    for chart_index, leg in enumerate(visible_legs):
        chart = workbook.add_chart({"type": "line"})
        for visible_index, axis in enumerate(axes):
            if int(axis[1]) != leg:
                continue
            axis_index = (int(axis[1]) - 1) * 4 + int(axis[3]) - 1
            value_col = helper_col + 1 + visible_index
            chart.add_series(
                {
                    "name": [sheet.name, header_row, value_col],
                    "categories": [sheet.name, first_row, helper_col, last_row, helper_col],
                    "values": [sheet.name, first_row, value_col, last_row, value_col],
                    "line": {"color": AXIS_COLORS[axis_index], "width": 1.5},
                }
            )
        chart.set_title({"name": f"{LEG_NAMES[leg]}绝对角度趋势（°）", "name_font": {"name": "Microsoft YaHei", "size": 12}})
        chart.set_x_axis({"name": "相对时间（秒）", "num_format": "0", "major_gridlines": {"visible": False}})
        chart.set_y_axis({"name": "角度（°）", "num_format": "0.0", "major_gridlines": {"visible": True, "line": {"color": "#E5E7EB"}}})
        chart.set_legend({"position": "bottom", "font": {"name": "Microsoft YaHei", "size": 8}})
        chart.show_hidden_data()
        chart.set_size({"width": 680, "height": 390})
        sheet.insert_chart(anchors[chart_index][0], anchors[chart_index][1], chart)
