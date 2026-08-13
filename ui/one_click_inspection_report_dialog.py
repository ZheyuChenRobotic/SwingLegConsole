from __future__ import annotations

"""Overview plus three auditable report views for quick/one-click inspections."""

import math
import shutil
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QDialog,
    QFileDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from controller.joint_display_names import axis_display_name, compact_axis_display_name
STATUS_TEXT = {"success": "成功", "warning": "预警", "failure": "失败"}
STATUS_COLORS = {
    # Light row fills plus high-contrast dark text stay readable both under
    # the application's dark palette and under Windows' native light table
    # viewport.  These are intentionally the same three colours as Excel.
    "success": (QColor("#E6F4EA"), QColor("#137333")),
    "warning": (QColor("#FFF4CE"), QColor("#8A5A00")),
    "failure": (QColor("#FCE8E6"), QColor("#C5221F")),
}
AXIS_COLORS = (
    "#38BDF8", "#A78BFA", "#34D399", "#FBBF24",
    "#FB7185", "#22D3EE", "#C084FC", "#4ADE80",
    "#F97316", "#60A5FA", "#E879F9", "#2DD4BF",
    "#FACC15", "#818CF8", "#F472B6", "#A3E635",
)
REPORT_LIGHT_SURFACE_TEXT = QColor("#111111")
REPORT_LIGHT_SURFACE_STYLESHEET = """
QTableWidget {
    color: #111111;
    background-color: #FFFFFF;
    gridline-color: #D1D5DB;
    selection-color: #000000;
    selection-background-color: #BFDBFE;
}
QHeaderView::section {
    color: #111111;
    background-color: #F3F4F6;
    border: 0;
    border-right: 1px solid #D1D5DB;
    border-bottom: 1px solid #D1D5DB;
    padding: 5px;
    font-weight: 700;
}
"""


@dataclass(frozen=True)
class InspectionSeries:
    points: Mapping[tuple[int, int, str], tuple[tuple[float, float], ...]]
    malformed_rows: int


def _finite(value: object) -> float | None:
    try:
        result = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def load_inspection_series(path: str | Path) -> InspectionSeries:
    """Read the program-owned nine-column temperature/angle text log."""

    target = Path(path)
    mutable: dict[tuple[int, int, str], list[tuple[float, float]]] = {
        (leg, joint, signal): []
        for leg in range(1, 5)
        for joint in range(1, 5)
        for signal in ("angle", "motor", "driver")
    }
    malformed = 0
    origin: datetime | None = None
    with target.open("r", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if not line or not line[0].isdigit():
                continue
            fields = line.rstrip("\r\n").split("\t")
            if len(fields) != 9:
                malformed += 1
                continue
            try:
                captured = datetime.fromisoformat(fields[0])
                leg = int(fields[2])
                joint = int(fields[3])
                angle = float(fields[4])
                motor = float(fields[6])
                driver = float(fields[7])
            except (ValueError, OverflowError):
                malformed += 1
                continue
            if (
                captured.tzinfo is None
                or not 1 <= leg <= 4
                or not 1 <= joint <= 4
                or not all(math.isfinite(value) for value in (angle, motor, driver))
                or not -40.0 <= motor <= 200.0
                or not -40.0 <= driver <= 200.0
            ):
                malformed += 1
                continue
            if origin is None:
                origin = captured
            elapsed = max(0.0, (captured - origin).total_seconds())
            mutable[(leg, joint, "angle")].append((elapsed, angle))
            mutable[(leg, joint, "motor")].append((elapsed, motor))
            mutable[(leg, joint, "driver")].append((elapsed, driver))
    return InspectionSeries(
        points={key: tuple(value) for key, value in mutable.items()},
        malformed_rows=malformed,
    )


def _filter_series_for_report(
    series: InspectionSeries,
    report: Mapping[str, Any],
) -> InspectionSeries:
    """Keep trend lines aligned with the operator-facing joint rows."""

    visible = {
        (int(row.get("leg", 0) or 0), int(row.get("joint", 0) or 0))
        for row in report.get("joint_stats") or []
        if isinstance(row, Mapping)
    }
    if not visible:
        return series
    return InspectionSeries(
        points={
            key: points
            for key, points in series.points.items()
            if (key[0], key[1]) in visible
        },
        malformed_rows=series.malformed_rows,
    )


class InspectionTrendWidget(QWidget):
    def __init__(
        self,
        series: InspectionSeries | None,
        *,
        mode: str,
        phase_markers: Sequence[tuple[int, float]],
        error_text: str = "",
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.series = series
        self.mode = mode
        self.phase_markers = tuple(phase_markers)
        self.error_text = error_text
        self.setMinimumSize(1050, 520)

    def paintEvent(self, _event: object) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor("#08111E"))
        plot = QRectF(68, 38, max(100.0, self.width() - 92.0), max(100.0, self.height() - 108.0))
        painter.fillRect(plot, QColor("#0D1929"))
        if self.series is None:
            self._draw_placeholder(painter, self.error_text or "本次报告没有可绘制数据")
            return
        signals = ("angle",) if self.mode == "angle" else ("motor", "driver")
        selected = {
            key: points
            for key, points in self.series.points.items()
            if key[2] in signals and points
        }
        if not selected:
            self._draw_placeholder(painter, self.error_text or "本次报告没有可绘制数据")
            return
        x_max = max(point[0] for points in selected.values() for point in points)
        values = [point[1] for points in selected.values() for point in points]
        y_min, y_max = min(values), max(values)
        if math.isclose(y_min, y_max, abs_tol=1e-9):
            y_min -= 1.0
            y_max += 1.0
        else:
            padding = (y_max - y_min) * 0.08
            y_min -= padding
            y_max += padding
        x_span = max(1.0, x_max)

        grid_pen = QPen(QColor("#20344F"), 1)
        painter.setPen(grid_pen)
        for step in range(6):
            y = plot.top() + plot.height() * step / 5
            painter.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            value = y_max - (y_max - y_min) * step / 5
            painter.setPen(QColor("#8EA5C4"))
            painter.drawText(QRectF(3, y - 10, 60, 20), Qt.AlignRight | Qt.AlignVCenter, f"{value:.1f}")
            painter.setPen(grid_pen)
        for step in range(6):
            x = plot.left() + plot.width() * step / 5
            painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))
            painter.setPen(QColor("#8EA5C4"))
            painter.drawText(QRectF(x - 35, plot.bottom() + 5, 70, 20), Qt.AlignCenter, f"{x_span * step / 5:.0f}s")
            painter.setPen(grid_pen)

        marker_pen = QPen(QColor("#6B7280"), 1, Qt.DashLine)
        painter.setPen(marker_pen)
        for index, elapsed in self.phase_markers:
            if elapsed < 0 or elapsed > x_span:
                continue
            x = plot.left() + plot.width() * elapsed / x_span
            painter.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()))
            if index == 1 or index % 4 == 1:
                painter.setPen(QColor("#CBD5E1"))
                painter.drawText(QPointF(x + 2, plot.top() + 13), str(index))
                painter.setPen(marker_pen)

        for (leg, joint, signal), points in sorted(selected.items()):
            color = QColor(AXIS_COLORS[(leg - 1) * 4 + joint - 1])
            style = Qt.SolidLine if signal in {"angle", "motor"} else Qt.DashLine
            painter.setPen(QPen(color, 1.5, style))
            previous: QPointF | None = None
            for elapsed, value in points:
                current = QPointF(
                    plot.left() + plot.width() * elapsed / x_span,
                    plot.bottom() - plot.height() * (value - y_min) / (y_max - y_min),
                )
                if previous is not None:
                    painter.drawLine(previous, current)
                previous = current

        painter.setFont(QFont(painter.font().family(), 9))
        visible_axes = sorted(
            {(key[0], key[1]) for key, points in selected.items() if points}
        )
        columns = min(8, max(1, len(visible_axes)))
        legend_y = self.height() - (46 if len(visible_axes) > columns else 25)
        for position, (leg, joint) in enumerate(visible_axes):
            color_index = (leg - 1) * 4 + joint - 1
            x = 22 + (position % columns) * max(110, (self.width() - 44) // columns)
            y = legend_y + (position // columns) * 21
            painter.setPen(QPen(QColor(AXIS_COLORS[color_index]), 3))
            painter.drawLine(x, y + 7, x + 16, y + 7)
            painter.setPen(QColor("#C8D5E8"))
            painter.drawText(x + 21, y, 92, 17, Qt.AlignLeft | Qt.AlignVCenter, compact_axis_display_name(leg, joint))
        painter.setPen(QColor("#D7E4F7"))
        unit = "角度(°)" if self.mode == "angle" else "温度(°C)：实线电机 / 虚线驱动器"
        painter.drawText(QRectF(plot.left(), 8, plot.width(), 24), Qt.AlignCenter, unit)

    def _draw_placeholder(self, painter: QPainter, text: str) -> None:
        painter.setPen(QColor("#9FB2CC"))
        painter.drawText(self.rect(), Qt.AlignCenter | Qt.TextWordWrap, text)


def _status_item(status: object) -> QTableWidgetItem:
    normalized = str(status or "failure")
    item = QTableWidgetItem(STATUS_TEXT.get(normalized, "失败"))
    background, foreground = STATUS_COLORS.get(normalized, STATUS_COLORS["failure"])
    item.setBackground(background)
    item.setForeground(foreground)
    item.setTextAlignment(Qt.AlignCenter)
    return item


def _value_text(value: object, suffix: str = "", precision: int = 1) -> str:
    number = _finite(value)
    return "-" if number is None else f"{number:.{precision}f}{suffix}"


def save_excel_copy(source_path: str | Path, destination_path: str | Path) -> Path:
    """Copy the generated workbook without overwriting source or destination."""

    source = Path(source_path).expanduser()
    destination = Path(destination_path).expanduser()
    if not source.is_file():
        raise FileNotFoundError(f"正式Excel不存在：{source}")
    try:
        if source.resolve() == destination.resolve():
            raise ValueError("另存位置不能与原始Excel相同")
    except OSError:
        pass
    destination.parent.mkdir(parents=True, exist_ok=True)
    created = False
    try:
        with source.open("rb") as input_stream, destination.open("xb") as output_stream:
            created = True
            shutil.copyfileobj(input_stream, output_stream, length=1024 * 1024)
    except Exception:
        if created:
            try:
                destination.unlink()
            except OSError:
                pass
        raise
    return destination


class OneClickInspectionReportDialog(QDialog):
    def __init__(self, report: Mapping[str, Any] | None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.report = dict(report or {})
        self.show_stage_results = bool(self.report.get("show_stage_results", True))
        device_model = str(self.report.get("device_model") or "CD1").strip().upper()
        if device_model not in {"CD1", "M20S"}:
            device_model = "CD1"
        self.setWindowTitle(
            f"{self.report.get('test_name') or '一键检测'}报告 - "
            f"{device_model}关节测试控制台"
        )
        self.resize(1240, 820)
        self.setMinimumSize(900, 600)
        # The status tables and trend chart need the available screen area.
        # Set the state here so both newly-finished and historical reports use
        # the same maximized presentation.
        self.setWindowState(self.windowState() | Qt.WindowMaximized)

        root = QVBoxLayout(self)
        title = QLabel(str(self.report.get("test_name") or "一键检测总报告"))
        title.setStyleSheet("font-size: 18px; font-weight: 800; color: #F4F8FF;")
        root.addWidget(title)
        result = str(self.report.get("result") or "failure")
        background, foreground = STATUS_COLORS.get(result, STATUS_COLORS["failure"])
        summary_parts = [f"总结果：{STATUS_TEXT.get(result, '失败')}"]
        if self.show_stage_results:
            summary_parts.append(f"环节：{len(self.report.get('stages') or [])}")
        planned = self.report.get("planned_seconds")
        planned_text = "不限时" if planned is None else _value_text(planned, "秒", 0)
        summary_parts.extend(
            (
                f"计划/实际：{planned_text} / {_value_text(self.report.get('actual_seconds'), '秒', 1)}",
                f"控制进程停止已确认：{'是' if self.report.get('stop_confirmed') else '否'}",
            )
        )
        summary = QLabel("  ·  ".join(summary_parts))
        summary.setWordWrap(True)
        summary.setStyleSheet(
            f"background: {background.name()}; color: {foreground.name()}; "
            "padding: 10px; border-radius: 5px; font-weight: 700;"
        )
        summary.setToolTip("停止确认仅表示PC/SSH观察到控制进程退出；未验证机械关节停稳。")
        root.addWidget(summary)

        self.tabs = QTabWidget()
        self.tabs.setStyleSheet(
            "QTabBar::tab { color: #111111; background: #E5E7EB; padding: 8px 16px; }"
            "QTabBar::tab:selected { color: #000000; background: #FFFFFF; font-weight: 700; }"
        )
        self.tabs.addTab(self._overview_tab(), "主页面")
        if self.show_stage_results:
            self.tabs.addTab(self._stage_tab(), "流程结果")
        self.tabs.addTab(self._joint_signal_tab("temperature"), "关节温度")
        self.tabs.addTab(self._joint_signal_tab("angle"), "关节角度")
        root.addWidget(self.tabs, 1)

        path_label = QLabel(f"正式Excel：{self.report.get('excel_path') or '未生成'}")
        path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        path_label.setWordWrap(True)
        path_label.setStyleSheet("color: #8EA5C4;")
        root.addWidget(path_label)
        buttons = QHBoxLayout()
        buttons.addStretch(1)
        save_button = QPushButton("Excel另存为…")
        self.save_excel_button = save_button
        save_button.setEnabled(Path(str(self.report.get("excel_path") or "")).is_file())
        if not save_button.isEnabled():
            save_button.setToolTip("正式Excel尚未生成或已被移动")
        save_button.clicked.connect(self.save_excel_as)
        buttons.addWidget(save_button)
        close_button = QPushButton("关闭")
        close_button.clicked.connect(self.accept)
        buttons.addWidget(close_button)
        root.addLayout(buttons)

    def _overview_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        parameters = self.report.get("parameters")
        parameter_rows = list(parameters.items()) if isinstance(parameters, Mapping) else []
        hard_fused = "、".join(str(item) for item in self.report.get("hard_fused_axes") or []) or "无"
        rows = [
            ("运行ID", self.report.get("run_id") or "-"),
            ("检测模式", self.report.get("test_mode") or "-"),
            ("开始时间", self.report.get("started_at") or "-"),
            ("结束时间", self.report.get("ended_at") or "-"),
            ("计划/实际时长", f"{_value_text(self.report.get('planned_seconds'), '秒', 0)} / {_value_text(self.report.get('actual_seconds'), '秒', 1)}"),
            ("温度预警阈值", _value_text(self.report.get("temperature_warning_celsius", 65), "°C", 1)),
            ("反馈/曲线间隔", f"{self.report.get('feedback_interval_seconds', 1)}秒 / {self.report.get('chart_log_interval_seconds', 2)}秒"),
            ("硬熔断关节", hard_fused),
            ("停止原因", self.report.get("stop_reason") or "-"),
            ("控制进程停止已确认", "是" if self.report.get("stop_confirmed") else "否"),
        ]
        rows.extend((f"运动参数 {name}", value) for name, value in parameter_rows)
        table = QTableWidget(len(rows), 2)
        self.overview_table = table
        table.setHorizontalHeaderLabels(("项目", "值"))
        for row, (name, value) in enumerate(rows):
            name_item = QTableWidgetItem(str(name))
            value_item = QTableWidgetItem(str(value))
            name_item.setForeground(REPORT_LIGHT_SURFACE_TEXT)
            value_item.setForeground(REPORT_LIGHT_SURFACE_TEXT)
            table.setItem(row, 0, name_item)
            table.setItem(row, 1, value_item)
        self._configure_table(table)
        table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        layout.addWidget(table, 1)

        issues: list[str] = []
        for stage in self.report.get("stages") or []:
            if str(stage.get("status")) != "success":
                reasons = "；".join(str(item) for item in stage.get("reasons", [])) or "无补充原因"
                issues.append(f"流程{int(stage.get('index', 0)):02d} {stage.get('display_name')}：{STATUS_TEXT.get(str(stage.get('status')), '失败')}；{reasons}")
        for joint in self.report.get("joint_stats") or []:
            if str(joint.get("status")) != "success":
                reasons = "；".join(str(item) for item in joint.get("reasons", [])) or "无补充原因"
                issues.append(f"{joint.get('display_name')}：{STATUS_TEXT.get(str(joint.get('status')), '失败')}；{reasons}")
        issue_label = QLabel("异常/预警前置说明：\n" + ("\n".join(f"• {item}" for item in issues) if issues else "• 无"))
        issue_label.setWordWrap(True)
        issue_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        issue_label.setStyleSheet("color: #C8D6EA; padding: 8px;")
        issue_scroll = QScrollArea()
        issue_scroll.setWidgetResizable(True)
        issue_scroll.setWidget(issue_label)
        issue_scroll.setMinimumHeight(130)
        layout.addWidget(issue_scroll)
        return page

    def _stage_tab(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        table = QTableWidget()
        self.stage_table = table
        columns = (
            "序号", "检测环节", "计划秒", "实际有效运动秒", "活动关节",
            "指令流确认", "控制进程停止确认", "状态", "原因",
        )
        stages = list(self.report.get("stages") or [])
        table.setColumnCount(len(columns))
        table.setHorizontalHeaderLabels(columns)
        table.setRowCount(len(stages))
        for row, stage in enumerate(stages):
            values = (
                str(stage.get("index", row + 1)),
                str(stage.get("display_name") or "-"),
                str(stage.get("duration_seconds") or "-"),
                _value_text(stage.get("actual_seconds"), "", 1),
                "、".join(str(item) for item in stage.get("effective_axes", [])) or "-",
                "是" if stage.get("command_stream_confirmed") else "否",
                (
                    "是" if stage.get("process_stop_confirmed") is True
                    else "否" if stage.get("process_stop_confirmed") is False
                    else "未知"
                ),
            )
            for column, value in enumerate(values):
                table.setItem(row, column, QTableWidgetItem(value))
            table.setItem(row, 7, _status_item(stage.get("status")))
            table.setItem(
                row,
                8,
                QTableWidgetItem("；".join(str(item) for item in stage.get("reasons", [])) or "-"),
            )
            background, foreground = STATUS_COLORS.get(
                str(stage.get("status")), STATUS_COLORS["failure"]
            )
            for column in range(table.columnCount()):
                item = table.item(row, column)
                if item is not None:
                    item.setBackground(background)
                    item.setForeground(foreground)
        self._configure_table(table)
        table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        table.horizontalHeader().setSectionResizeMode(8, QHeaderView.Stretch)
        layout.addWidget(table)
        return page

    def _joint_signal_tab(self, mode: str) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        table = QTableWidget()
        if mode == "temperature":
            self.temperature_table = table
            self.joint_table = table
            columns = (
                "关节", "状态", "样本", "电机均温°C", "电机最高°C",
                "驱动均温°C", "驱动最高°C", "电机持续0°C", "驱动持续0°C", "原因",
            )
        else:
            self.angle_table = table
            columns = (
                "关节", "状态", "样本", "最小角度°", "最大角度°", "活动范围°", "原因",
            )
        rows = list(self.report.get("joint_stats") or [])
        table.setColumnCount(len(columns))
        table.setHorizontalHeaderLabels(columns)
        table.setRowCount(len(rows))
        for row, stat in enumerate(rows):
            leg = int(stat.get("leg", 0) or 0)
            joint = int(stat.get("joint", 0) or 0)
            name = str(stat.get("display_name") or (axis_display_name(leg, joint) if leg and joint else "-"))
            table.setItem(row, 0, QTableWidgetItem(name))
            status_key = "temperature_status" if mode == "temperature" else "angle_status"
            reasons_key = "temperature_reasons" if mode == "temperature" else "angle_reasons"
            status = stat.get(status_key) or stat.get("status")
            table.setItem(row, 1, _status_item(status))
            if mode == "temperature":
                values = (
                    str(stat.get("samples") or 0),
                    _value_text(stat.get("motor_avg_c")),
                    _value_text(stat.get("motor_max_c")),
                    _value_text(stat.get("driver_avg_c")),
                    _value_text(stat.get("driver_max_c")),
                    "是" if stat.get("motor_zero_temperature_failure") else "否",
                    "是" if stat.get("driver_zero_temperature_failure") else "否",
                    "；".join(str(item) for item in stat.get(reasons_key, [])) or "-",
                )
            else:
                values = (
                    str(stat.get("samples") or 0),
                    _value_text(stat.get("angle_min_deg")),
                    _value_text(stat.get("angle_max_deg")),
                    _value_text(stat.get("angle_range_deg")),
                    "；".join(str(item) for item in stat.get(reasons_key, [])) or "-",
                )
            for column, value in enumerate(values, start=2):
                table.setItem(row, column, QTableWidgetItem(value))
            background, foreground = STATUS_COLORS.get(
                str(status), STATUS_COLORS["failure"]
            )
            for column in range(table.columnCount()):
                item = table.item(row, column)
                if item is not None:
                    item.setBackground(background)
                    item.setForeground(foreground)
        self._configure_table(table)
        table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        table.horizontalHeader().setSectionResizeMode(table.columnCount() - 1, QHeaderView.Stretch)
        table.setMaximumHeight(300)
        layout.addWidget(table)
        layout.addWidget(self._trend_tab(mode), 1)
        return page

    def _trend_tab(self, mode: str) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        source_path = str(self.report.get("temperature_log_path") or "").strip()
        series: InspectionSeries | None = None
        error = ""
        if source_path:
            try:
                series = _filter_series_for_report(
                    load_inspection_series(source_path),
                    self.report,
                )
            except (OSError, ValueError) as exc:
                error = f"曲线日志无法读取：{exc}"
        else:
            error = "本次报告未生成2秒温度/角度曲线日志"
        chart_origin = 0.0
        for event in self.report.get("events") or []:
            if event.get("event_type") == "temperature_log_started":
                chart_origin = _finite(event.get("elapsed_seconds")) or 0.0
                break
        markers = []
        for stage in self.report.get("stages") or []:
            elapsed = _finite(stage.get("started_elapsed_seconds"))
            if elapsed is not None:
                markers.append((int(stage.get("index", 0)), elapsed - chart_origin))
        note = QLabel(
            "灰色竖线为阶段切换；数字标注每4个阶段显示一次。"
            + ("16种颜色对应16个关节；实线为电机、虚线为驱动器。" if mode == "temperature" else "16种颜色对应16个关节绝对角度。")
        )
        note.setWordWrap(True)
        note.setStyleSheet("color: #8EA5C4;")
        layout.addWidget(note)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        widget = InspectionTrendWidget(
            series,
            mode="temperature" if mode == "temperature" else "angle",
            phase_markers=markers,
            error_text=error,
        )
        if mode == "temperature":
            self.temperature_chart = widget
        else:
            self.angle_chart = widget
        scroll.setWidget(widget)
        layout.addWidget(scroll, 1)
        return page

    @staticmethod
    def _configure_table(table: QTableWidget) -> None:
        # The application palette is dark, while native Windows table
        # viewports are light.  Pin both the cell fallback and header text to
        # near-black so report contents never inherit the pale global text.
        table.setStyleSheet(REPORT_LIGHT_SURFACE_STYLESHEET)
        table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        table.setSelectionBehavior(QAbstractItemView.SelectRows)
        table.setAlternatingRowColors(False)
        table.verticalHeader().setVisible(False)
        table.horizontalHeader().setStretchLastSection(True)
        table.setSortingEnabled(False)

    def save_excel_as(self) -> Path | None:
        source = Path(str(self.report.get("excel_path") or ""))
        if not source.is_file():
            QMessageBox.warning(self, "无法另存为", "本次正式Excel不存在或已被移动。")
            return None
        selected, _ = QFileDialog.getSaveFileName(
            self,
            "Excel报告另存为",
            str(source.with_name(source.stem + "-副本.xlsx")),
            "Excel工作簿 (*.xlsx)",
        )
        if not selected:
            return None
        destination = Path(selected)
        if destination.suffix.lower() != ".xlsx":
            destination = destination.with_suffix(".xlsx")
        try:
            return save_excel_copy(source, destination)
        except (OSError, ValueError) as exc:
            QMessageBox.critical(self, "另存为失败", str(exc))
            return None

    # Compatibility alias for focused callers from the earlier TXT-only UI.
    def save_summary_as(self) -> Path | None:
        return self.save_excel_as()
