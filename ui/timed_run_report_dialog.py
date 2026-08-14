from __future__ import annotations

"""Operator-facing completion reports for timed and unlimited test runs.

The dialogs deliberately consume an ordinary mapping so the run controller can
remain independent from Qt.  Missing, partial, and malformed report fields are
rendered as operator-readable placeholders instead of escaping into the event
loop as exceptions.
"""

import math
import re
import shutil
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from typing import Any

from PyQt5.QtCore import QRect, QRectF, Qt
from PyQt5.QtGui import QBrush, QColor, QPainter, QPen
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QDialog,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from controller.joint_display_names import (
    axis_display_name,
    compact_axis_display_name,
)
from controller.temperature_session_log import read_temperature_log_series
from ui.temperature_history_chart import TemperatureHistoryChart

_DIALOG_STYLE = """
QDialog { background: #0B1320; color: #E7EEF9; }
QWidget#ReportSurface, QScrollArea, QScrollArea > QWidget > QWidget {
    background: #0B1320;
}
QLabel { color: #E7EEF9; }
QLabel[muted="true"] { color: #8FA2BC; }
QLabel#ReportSectionTitle { color: #F3F7FF; font-size: 17px; font-weight: 700; }
QLabel#ReportSuccessTitle { color: #4DE0B1; font-size: 28px; font-weight: 800; }
QLabel#ReportFailureTitle { color: #FF7188; font-size: 28px; font-weight: 800; }
QLabel#ReportReasonBox {
    color: #FFE4E8; background: #28131A; border: 1px solid #783246;
    border-radius: 8px; padding: 12px;
}
QLabel#ReportNeutralBox {
    color: #DCE7F7; background: #101B2B; border: 1px solid #263B58;
    border-radius: 8px; padding: 11px;
}
QFrame#ReportCard {
    background: #101827; border: 1px solid #24344D; border-radius: 10px;
}
QTableWidget {
    background: #F8FAFC; color: #111827; gridline-color: #CBD5E1;
    border: 1px solid #52657C; selection-background-color: #1769AA;
    selection-color: #FFFFFF;
}
QTableWidget::item { padding: 6px 8px; }
QHeaderView::section {
    background: #17263B; color: #F8FAFC; border: 0;
    border-right: 1px solid #35557C; border-bottom: 1px solid #35557C;
    padding: 7px;
}
QTabWidget::pane { border: 1px solid #2A3D59; background: #0F1928; }
QTabBar::tab {
    background: #17263B; color: #BFD0E5; border: 1px solid #2A3D59;
    padding: 9px 17px;
}
QTabBar::tab:selected { background: #24517D; color: #FFFFFF; }
QPushButton {
    background: #18304D; color: #F5F8FC; border: 1px solid #35557C;
    border-radius: 6px; padding: 9px 16px; font-weight: 600;
}
QPushButton:hover { background: #24517D; }
QPushButton:disabled { color: #66758A; background: #111B29; border-color: #243248; }
QPushButton[role="primary"] { color: #061411; background: #2DD4BF; border-color: #43E4CE; }
QPushButton[role="primary"]:hover { background: #55E3D0; }
"""


def save_summary_copy(source_path: str | Path, destination_path: str | Path) -> Path:
    """Copy an existing summary TXT without modifying or replacing either file.

    The destination is opened in exclusive-create mode.  This makes the helper
    safe even when another process creates the selected name between the file
    chooser check and the copy itself.
    """

    source = Path(source_path).expanduser()
    destination = Path(destination_path).expanduser()
    if not source.is_file():
        raise FileNotFoundError(f"总结TXT不存在：{source}")
    try:
        if source.resolve() == destination.resolve():
            raise ValueError("另存位置不能与原始总结TXT相同")
    except OSError:
        # The exclusive destination open below remains the final safety gate.
        pass
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination_created = False
    try:
        with source.open("rb") as input_stream, destination.open("xb") as output_stream:
            destination_created = True
            shutil.copyfileobj(input_stream, output_stream, length=1024 * 1024)
    except Exception:
        # Remove only a file created by this failed attempt. Existing targets
        # never set the flag because opening them with ``xb`` fails first.
        if destination_created:
            try:
                destination.unlink()
            except OSError:
                pass
        raise
    return destination


def normalized_report(report: Mapping[str, Any] | None) -> dict[str, Any]:
    """Return a UI-safe report that accepts both live and archived schemas.

    Final JSON reports store ``joint_stats`` as an ``L1J1`` keyed mapping,
    while the live main-window path historically converted that mapping to a
    list before opening this dialog.  Normalizing both forms here keeps history
    replay and live completion reports identical.
    """

    raw = dict(report or {})
    if not raw.get("started_at"):
        raw["started_at"] = raw.get("start")
    if not raw.get("ended_at"):
        raw["ended_at"] = raw.get("end")
    raw["reasons"] = _text_list(raw.get("reasons"))
    raw["joint_stats"] = _joint_stat_list(raw.get("joint_stats"))
    raw["events"] = _event_list(raw.get("events"))
    raw["selected_axes"] = _axis_list(raw.get("selected_axes"))
    raw["hard_fused_axes"] = _axis_list(raw.get("hard_fused_axes"))
    return raw


class TimedRunReportDialog(QDialog):
    """Short completion result with exactly two primary operator actions."""

    def __init__(
        self,
        report: Mapping[str, Any] | None,
        parent: QWidget | None = None,
        *,
        detail_dialog_factory: Callable[[Mapping[str, Any], QWidget | None], QDialog]
        | None = None,
    ) -> None:
        super().__init__(parent)
        self.report = normalized_report(report)
        self._detail_dialog_factory = detail_dialog_factory
        self.detail_dialog: QDialog | None = None
        self.setWindowTitle("运行结束报告")
        self.setStyleSheet(_DIALOG_STYLE)
        self._build_ui()
        self._apply_available_screen_limit()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(24, 22, 24, 20)
        root.setSpacing(14)

        self.content_scroll = QScrollArea()
        self.content_scroll.setObjectName("ReportSummaryScroll")
        self.content_scroll.setWidgetResizable(True)
        self.content_scroll.setFrameShape(QFrame.NoFrame)
        self.content_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.content_widget = QWidget()
        self.content_widget.setObjectName("ReportSurface")
        content = QVBoxLayout(self.content_widget)
        content.setContentsMargins(0, 0, 6, 0)
        content.setSpacing(14)

        success = _is_success(self.report.get("result"))
        self.result_title = QLabel("运行成功" if success else "运行失败")
        self.result_title.setObjectName(
            "ReportSuccessTitle" if success else "ReportFailureTitle"
        )
        self.result_title.setAlignment(Qt.AlignCenter)
        content.addWidget(self.result_title)

        conclusion = _conclusion_text(self.report)
        self.conclusion_label = QLabel(conclusion)
        self.conclusion_label.setObjectName("ReportNeutralBox")
        self.conclusion_label.setWordWrap(True)
        self.conclusion_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        content.addWidget(self.conclusion_label)

        self.stop_scope_label = QLabel(
            "停止状态和响应耗时仅表示PC通过SSH控制的厂家进程返回结果；"
            "未验证机械关节停稳，请结合设备反馈与现场状态确认。"
        )
        self.stop_scope_label.setObjectName("ReportReasonBox")
        self.stop_scope_label.setWordWrap(True)
        self.stop_scope_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        content.addWidget(self.stop_scope_label)

        reasons = self.report["reasons"]
        reason_title = QLabel("失败/停止原因" if reasons else "运行说明")
        reason_title.setObjectName("ReportSectionTitle")
        content.addWidget(reason_title)
        self.reasons_label = QLabel(
            "\n".join(
                f"{index}. {_operator_reason_text(reason)}"
                for index, reason in enumerate(reasons, 1)
            )
            if reasons
            else "本次报告没有记录额外原因。"
        )
        self.reasons_label.setObjectName(
            "ReportReasonBox" if reasons and not success else "ReportNeutralBox"
        )
        self.reasons_label.setWordWrap(True)
        self.reasons_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        # No elision, collapsed state, or fixed height: every reason is visible.
        self.reasons_label.setMinimumHeight(self.reasons_label.sizeHint().height())
        content.addWidget(self.reasons_label)

        facts = QFrame()
        facts.setObjectName("ReportCard")
        facts_layout = QGridLayout(facts)
        facts_layout.setContentsMargins(16, 13, 16, 13)
        facts_layout.setHorizontalSpacing(20)
        facts_layout.setVerticalSpacing(9)
        fact_values = (
            ("计划时间", _planned_duration(self.report.get("planned_seconds"))),
            ("实际时间", _duration(self.report.get("actual_seconds"))),
            ("最高温关节", _highest_temperature(self.report["joint_stats"])),
            (
                "控制进程停止状态",
                _stop_confirmation(self.report.get("stop_confirmed")),
            ),
        )
        self.fact_labels: dict[str, QLabel] = {}
        for row, (name, value) in enumerate(fact_values):
            name_label = QLabel(name)
            name_label.setProperty("muted", True)
            value_label = QLabel(value)
            value_label.setWordWrap(True)
            value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            facts_layout.addWidget(name_label, row, 0)
            facts_layout.addWidget(value_label, row, 1)
            self.fact_labels[name] = value_label
        facts_layout.setColumnStretch(1, 1)
        content.addWidget(facts)
        content.addStretch(1)
        self.content_scroll.setWidget(self.content_widget)
        root.addWidget(self.content_scroll, 1)

        footer = QHBoxLayout()
        footer.setSpacing(12)
        self.close_button = QPushButton("退出/关闭")
        self.close_button.clicked.connect(self.reject)
        self.detail_button = QPushButton("查看详细日志")
        self.detail_button.setProperty("role", "primary")
        self.detail_button.clicked.connect(self.open_detail_dialog)
        footer.addWidget(self.close_button, 1)
        footer.addWidget(self.detail_button, 1)
        root.addLayout(footer)

    def _apply_available_screen_limit(self, available: QRect | None = None) -> None:
        """Keep the summary and its fixed footer inside the usable desktop."""

        if available is None:
            screen = self.screen() or QApplication.primaryScreen()
            available = screen.availableGeometry() if screen is not None else QRect()
        if not available.isValid():
            available = QRect(0, 0, 800, 600)
        margin = 24
        maximum_width = max(1, available.width() - margin)
        maximum_height = max(1, available.height() - margin)
        self.setMinimumWidth(min(670, maximum_width))
        self.setMaximumSize(maximum_width, maximum_height)
        self.resize(min(760, maximum_width), min(560, maximum_height))

    def open_detail_dialog(self) -> QDialog:
        factory = self._detail_dialog_factory
        if factory is None:
            dialog = TimedRunDetailedReportDialog(self.report, self)
        else:
            dialog = factory(self.report, self)
        self.detail_dialog = dialog
        dialog.exec_()
        return dialog


class TimedRunDetailedReportDialog(QDialog):
    """Full run report with statistics, plots, data quality, and paths."""

    def __init__(
        self,
        report: Mapping[str, Any] | None,
        parent: QWidget | None = None,
        *,
        choose_summary_path: Callable[[QWidget, Path], str | Path | None] | None = None,
    ) -> None:
        super().__init__(parent)
        self.report = normalized_report(report)
        self._choose_summary_path = choose_summary_path
        self.setWindowTitle("运行详细报告")
        self.setMinimumSize(900, 620)
        self.resize(1240, 820)
        self.setStyleSheet(_DIALOG_STYLE)
        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(11)

        heading = QLabel("定时/不限时运行详细报告")
        heading.setObjectName("ReportSectionTitle")
        root.addWidget(heading)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_overview_page(), "结论与基础信息")
        self.tabs.addTab(self._build_joint_table_page(), "关节统计")
        self.tabs.addTab(self._build_temperature_page(), "温度趋势")
        self.tabs.addTab(self._build_angle_page(), "角度活动范围")
        root.addWidget(self.tabs, 1)

        footer = QHBoxLayout()
        source = _optional_path(self.report.get("summary_text_path"))
        self.summary_path_label = QLabel(
            f"总结TXT：{source}" if source is not None else "总结TXT：未生成"
        )
        self.summary_path_label.setProperty("muted", True)
        self.summary_path_label.setWordWrap(True)
        self.summary_path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.save_summary_button = QPushButton("总结TXT另存为…")
        self.save_summary_button.setEnabled(source is not None and source.is_file())
        if not self.save_summary_button.isEnabled():
            self.save_summary_button.setToolTip("本次报告没有可复制的总结TXT")
        self.save_summary_button.clicked.connect(self.save_summary_as)
        close_button = QPushButton("关闭")
        close_button.clicked.connect(self.accept)
        footer.addWidget(self.summary_path_label, 1)
        footer.addWidget(self.save_summary_button)
        footer.addWidget(close_button)
        root.addLayout(footer)

    def _build_overview_page(self) -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        surface = QWidget()
        surface.setObjectName("ReportSurface")
        layout = QVBoxLayout(surface)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(12)

        conclusion_title = QLabel("运行结论")
        conclusion_title.setObjectName("ReportSectionTitle")
        layout.addWidget(conclusion_title)
        self.detail_conclusion_label = QLabel(_conclusion_text(self.report))
        self.detail_conclusion_label.setObjectName(
            "ReportNeutralBox"
            if _is_success(self.report.get("result"))
            else "ReportReasonBox"
        )
        self.detail_conclusion_label.setWordWrap(True)
        self.detail_conclusion_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.detail_conclusion_label)

        self.detail_stop_scope_label = QLabel(
            "停止状态和响应耗时仅表示PC通过SSH控制的厂家进程返回结果；"
            "未验证机械关节停稳，请结合设备反馈与现场状态确认。"
        )
        self.detail_stop_scope_label.setObjectName("ReportReasonBox")
        self.detail_stop_scope_label.setWordWrap(True)
        self.detail_stop_scope_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.detail_stop_scope_label)

        layout.addWidget(_section_label("基础信息"))
        self.basic_table = _read_only_table(0, 2, ["项目", "内容"])
        basic_rows = (
            ("运行编号", _text(self.report.get("run_id"))),
            ("机器人", _text(self.report.get("robot_host"))),
            ("开始时间", _text(self.report.get("started_at"))),
            ("结束时间", _text(self.report.get("ended_at"))),
            ("计划时间", _planned_duration(self.report.get("planned_seconds"))),
            ("实际时间", _duration(self.report.get("actual_seconds"))),
            ("已选关节", _axes_text(self.report["selected_axes"])),
            ("硬件熔断关节", _axes_text(self.report["hard_fused_axes"])),
            ("停止原因", _text(self.report.get("stop_reason"))),
            (
                "控制进程停止状态",
                _stop_confirmation(self.report.get("stop_confirmed")),
            ),
            (
                "Ctrl+C请求时刻",
                _duration(self.report.get("stop_requested_elapsed_seconds")),
            ),
            (
                "Ctrl+C 至控制进程响应耗时（PC/SSH）",
                _duration(self.report.get("stop_confirmation_latency_seconds")),
            ),
        )
        _fill_table(self.basic_table, basic_rows)
        self.basic_table.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents
        )
        self.basic_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        self.basic_table.setMinimumHeight(min(360, 42 + len(basic_rows) * 32))
        layout.addWidget(self.basic_table)

        layout.addWidget(_section_label("启动参数快照"))
        self.parameters_label = QLabel(_parameters_text(self.report.get("parameters")))
        self.parameters_label.setObjectName("ReportNeutralBox")
        self.parameters_label.setWordWrap(True)
        self.parameters_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.parameters_label)

        layout.addWidget(_section_label("反馈/读取质量"))
        self.quality_label = QLabel(_quality_text(self.report["joint_stats"]))
        self.quality_label.setObjectName("ReportNeutralBox")
        self.quality_label.setWordWrap(True)
        self.quality_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.quality_label)

        layout.addWidget(_section_label("事件时间线"))
        self.events_table = _read_only_table(0, 3, ["时间", "事件", "说明"])
        event_rows = [
            (event["time"], event["event"], event["detail"])
            for event in self.report["events"]
        ]
        if not event_rows:
            event_rows = [("-", "无事件记录", "本次报告未提供事件时间线。")]
        _fill_table(self.events_table, event_rows)
        self.events_table.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents
        )
        self.events_table.horizontalHeader().setSectionResizeMode(
            1, QHeaderView.ResizeToContents
        )
        self.events_table.horizontalHeader().setSectionResizeMode(
            2, QHeaderView.Stretch
        )
        self.events_table.setMinimumHeight(min(360, 42 + len(event_rows) * 34))
        layout.addWidget(self.events_table)

        layout.addWidget(_section_label("原始日志路径"))
        self.paths_label = QLabel(_paths_text(self.report))
        self.paths_label.setObjectName("ReportNeutralBox")
        self.paths_label.setWordWrap(True)
        self.paths_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.paths_label)
        layout.addStretch(1)
        scroll.setWidget(surface)
        return scroll

    def _build_joint_table_page(self) -> QWidget:
        page = QWidget()
        page.setObjectName("ReportSurface")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        self.joint_status_legend = QLabel(
            '<span style="color:#4ADE80; font-weight:700;">● 正常/成功</span>　'
            '<span style="color:#FBBF24; font-weight:700;">● 预警</span>　'
            '<span style="color:#FB7185; font-weight:700;">● 失败</span>　'
            '<span style="color:#94A3B8; font-weight:700;">● 未选择/硬熔断</span>'
        )
        self.joint_status_legend.setTextFormat(Qt.RichText)
        self.joint_status_legend.setToolTip(
            "关节统计整行按最终判定着色；选中行仍使用蓝色高亮。"
        )
        layout.addWidget(self.joint_status_legend)
        self.joint_table = _read_only_table(
            0,
            15,
            [
                "关节",
                "样本",
                "完整率",
                "最小角度°",
                "最大角度°",
                "活动范围°",
                "电机均温°C",
                "电机最高°C",
                "驱动均温°C",
                "驱动最高°C",
                "最长间隔s",
                "静止",
                "读取超时",
                "状态",
                "原因",
            ],
        )
        rows = [_joint_stat_row(stat) for stat in self.report["joint_stats"]]
        if not rows:
            self.joint_table.setColumnCount(1)
            self.joint_table.setHorizontalHeaderLabels(["关节统计"])
            rows = [("本次报告没有关节统计数据。",)]
        _fill_table(self.joint_table, rows)
        for row, stat in enumerate(self.report["joint_stats"]):
            _apply_joint_status_row(self.joint_table, row, stat)
        self.joint_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeToContents
        )
        self.joint_table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.joint_table)
        return page

    def _build_temperature_page(self) -> QWidget:
        page = QWidget()
        page.setObjectName("ReportSurface")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        self.temperature_chart_status = QLabel()
        self.temperature_chart_status.setWordWrap(True)
        self.temperature_chart_status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.temperature_chart_status.setProperty("muted", True)
        self.temperature_chart = TemperatureHistoryChart()
        self.temperature_chart.setMinimumHeight(470)
        path = _optional_path(self.report.get("temperature_log_path"))
        if path is None:
            self.temperature_chart.set_log_data(None)
            self.temperature_chart_status.setText(
                "未提供温度日志路径；图表保留占位，关节汇总仍可在“关节统计”中查看。"
            )
        else:
            try:
                series = read_temperature_log_series(path)
            except (OSError, ValueError) as exc:
                self.temperature_chart.set_log_data(None)
                self.temperature_chart_status.setText(f"温度趋势读取失败：{exc}")
            else:
                self.temperature_chart.set_log_data(series)
                self.temperature_chart_status.setText(
                    f"{path}　·　{series.point_count} 个温度点"
                    + (
                        f"　·　忽略 {series.malformed_rows} 条损坏记录"
                        if series.malformed_rows
                        else ""
                    )
                )
        layout.addWidget(self.temperature_chart_status)
        layout.addWidget(self.temperature_chart, 1)
        return page

    def _build_angle_page(self) -> QWidget:
        page = QWidget()
        page.setObjectName("ReportSurface")
        layout = QVBoxLayout(page)
        layout.setContentsMargins(10, 10, 10, 10)
        hint = QLabel("每条横线表示该关节在本次运行中的最小—最大角度，圆点为零度。")
        hint.setProperty("muted", True)
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.angle_chart = AngleRangeChart(self.report["joint_stats"])
        layout.addWidget(self.angle_chart, 1)
        return page

    def save_summary_as(self) -> Path | None:
        source = _optional_path(self.report.get("summary_text_path"))
        if source is None or not source.is_file():
            QMessageBox.warning(self, "无法另存", "本次运行的总结TXT不存在或已被移动。")
            return None
        if self._choose_summary_path is not None:
            selected = self._choose_summary_path(self, source)
        else:
            suggested = source.with_name(f"{source.stem}-副本.txt")
            selected, _ = QFileDialog.getSaveFileName(
                self,
                "总结TXT另存为",
                str(suggested),
                "文本文件 (*.txt);;所有文件 (*)",
            )
        if selected is None or not str(selected).strip():
            return None
        destination = Path(str(selected).strip()).expanduser()
        if not destination.suffix:
            destination = destination.with_suffix(".txt")
        try:
            copied = save_summary_copy(source, destination)
        except FileExistsError:
            QMessageBox.warning(
                self,
                "目标已存在",
                "为保护已有文件，本程序不会覆盖目标。请选择一个新文件名。",
            )
            return None
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, "另存失败", str(exc))
            return None
        QMessageBox.information(self, "另存成功", f"总结TXT已复制到：\n{copied}")
        return copied


class AngleRangeChart(QWidget):
    """Dependency-free compact min/max angle visualization."""

    def __init__(
        self,
        joint_stats: Sequence[Mapping[str, Any]] | None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.joint_stats = list(joint_stats or [])
        self.setMinimumHeight(430)

    def set_joint_stats(self, joint_stats: Sequence[Mapping[str, Any]] | None) -> None:
        self.joint_stats = list(joint_stats or [])
        self.update()

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing, True)
        painter.fillRect(self.rect(), QColor("#FFFFFF"))
        rows: list[tuple[str, float, float]] = []
        for stat in self.joint_stats:
            minimum = _finite_number(stat.get("angle_min_deg"))
            maximum = _finite_number(stat.get("angle_max_deg"))
            if minimum is None or maximum is None:
                continue
            if minimum > maximum:
                minimum, maximum = maximum, minimum
            rows.append((_compact_stat_name(stat), minimum, maximum))
        if not rows:
            painter.setPen(QColor("#111827"))
            painter.drawText(
                self.rect(), Qt.AlignCenter, "本次报告没有可绘制的角度活动范围数据。"
            )
            return

        domain_min = min(minimum for _, minimum, _ in rows)
        domain_max = max(maximum for _, _, maximum in rows)
        domain_min = min(domain_min, 0.0)
        domain_max = max(domain_max, 0.0)
        if math.isclose(domain_min, domain_max, abs_tol=1e-9):
            domain_min -= 1.0
            domain_max += 1.0
        padding = max(1.0, (domain_max - domain_min) * 0.08)
        domain_min -= padding
        domain_max += padding
        left, right = 96.0, max(116.0, self.width() - 28.0)
        top, bottom = 35.0, max(55.0, self.height() - 38.0)
        row_height = (bottom - top) / max(1, len(rows))

        def map_x(value: float) -> float:
            return left + (value - domain_min) / (domain_max - domain_min) * (
                right - left
            )

        painter.setPen(QColor("#64748B"))
        painter.drawLine(int(left), int(bottom + 8), int(right), int(bottom + 8))
        for index in range(5):
            ratio = index / 4
            value = domain_min + ratio * (domain_max - domain_min)
            x = map_x(value)
            painter.setPen(QPen(QColor("#CBD5E1"), 1, Qt.DotLine))
            painter.drawLine(int(x), int(top - 10), int(x), int(bottom))
            painter.setPen(QColor("#334155"))
            painter.drawText(
                QRectF(x - 36, bottom + 11, 72, 20), Qt.AlignCenter, f"{value:.1f}°"
            )
        zero_x = map_x(0.0)
        painter.setPen(QPen(QColor("#475569"), 1.3))
        painter.drawLine(int(zero_x), int(top - 12), int(zero_x), int(bottom))

        for index, (name, minimum, maximum) in enumerate(rows):
            y = top + (index + 0.5) * row_height
            painter.setPen(QColor("#111827"))
            painter.drawText(
                QRectF(5, y - 10, left - 12, 20), Qt.AlignRight | Qt.AlignVCenter, name
            )
            color = QColor.fromHsv((index * 360 // max(1, len(rows))) % 360, 175, 210)
            painter.setPen(QPen(color, max(3.0, min(8.0, row_height * 0.34))))
            painter.drawLine(int(map_x(minimum)), int(y), int(map_x(maximum)), int(y))
            painter.setBrush(color)
            painter.setPen(QPen(QColor("#FFFFFF"), 1))
            painter.drawEllipse(QRectF(map_x(minimum) - 3, y - 3, 6, 6))
            painter.drawEllipse(QRectF(map_x(maximum) - 3, y - 3, 6, 6))


def _read_only_table(rows: int, columns: int, headers: Sequence[str]) -> QTableWidget:
    table = QTableWidget(rows, columns)
    table.setHorizontalHeaderLabels(list(headers))
    table.setEditTriggers(QAbstractItemView.NoEditTriggers)
    table.setSelectionBehavior(QAbstractItemView.SelectRows)
    table.setSelectionMode(QAbstractItemView.SingleSelection)
    table.setAlternatingRowColors(True)
    table.verticalHeader().setVisible(False)
    table.verticalHeader().setDefaultSectionSize(32)
    return table


def _fill_table(table: QTableWidget, rows: Sequence[Sequence[object]]) -> None:
    table.setRowCount(len(rows))
    for row, values in enumerate(rows):
        for column, value in enumerate(values):
            item = QTableWidgetItem(str(value))
            item.setToolTip(str(value))
            table.setItem(row, column, item)


def _apply_joint_status_row(
    table: QTableWidget,
    row: int,
    stat: Mapping[str, Any],
) -> None:
    state = _joint_status_state(stat)
    palette = {
        "success": ("#DCFCE7", "#166534"),
        "warning": ("#FEF3C7", "#92400E"),
        "failure": ("#FEE2E2", "#991B1B"),
        "neutral": ("#E5E7EB", "#374151"),
    }
    background, foreground = palette[state]
    for column in range(table.columnCount()):
        item = table.item(row, column)
        if item is None:
            continue
        item.setBackground(QBrush(QColor(background)))
        item.setForeground(QBrush(QColor(foreground)))
        if column == 13:
            font = item.font()
            font.setBold(True)
            item.setFont(font)
            item.setTextAlignment(Qt.AlignCenter)


def _section_label(text: str) -> QLabel:
    label = QLabel(text)
    label.setObjectName("ReportSectionTitle")
    return label


def _text(value: object, default: str = "未提供") -> str:
    if value is None:
        return default
    rendered = str(value).strip()
    return rendered or default


def _sequence(value: object) -> list[Any]:
    if value is None:
        return []
    if isinstance(value, str):
        return [value] if value.strip() else []
    if isinstance(value, Sequence):
        return list(value)
    return [value]


def _text_list(value: object) -> list[str]:
    rendered: list[str] = []
    for item in _sequence(value):
        text = str(item).strip()
        if text:
            rendered.append(text)
    return rendered


_AXIS_TOKEN_RE = re.compile(r"^L([1-4])J([1-4])$", re.IGNORECASE)


def _axis_pair(value: object) -> tuple[int, int] | None:
    if isinstance(value, Mapping):
        if "leg" in value and "joint" in value:
            try:
                leg, joint = int(value["leg"]), int(value["joint"])
            except (TypeError, ValueError):
                return None
            if 1 <= leg <= 4 and 1 <= joint <= 4:
                return leg, joint
        for key in ("axis", "axis_id", "name"):
            if key in value:
                pair = _axis_pair(value[key])
                if pair is not None:
                    return pair
        return None
    if isinstance(value, Sequence) and not isinstance(value, str) and len(value) >= 2:
        try:
            leg, joint = int(value[0]), int(value[1])
        except (TypeError, ValueError):
            return None
        if 1 <= leg <= 4 and 1 <= joint <= 4:
            return leg, joint
        return None
    match = _AXIS_TOKEN_RE.fullmatch(str(value).strip())
    if match is None:
        return None
    return int(match.group(1)), int(match.group(2))


def _axis_list(value: object) -> list[object]:
    axes: list[object] = []
    for item in _sequence(value):
        pair = _axis_pair(item)
        axes.append(pair if pair is not None else item)
    return axes


def _looks_like_joint_stat(value: Mapping[object, object]) -> bool:
    return any(
        field in value
        for field in (
            "leg",
            "joint",
            "sample_count",
            "samples",
            "angle_min_deg",
            "completeness",
            "assessment",
            "status",
        )
    )


def _copy_alias(stat: dict[str, Any], target: str, source: str) -> None:
    if stat.get(target) is None and stat.get(source) is not None:
        stat[target] = stat[source]


def _normalize_joint_stat(
    value: Mapping[str, Any], axis_hint: object = None
) -> dict[str, Any]:
    stat = dict(value)
    pair = _axis_pair(axis_hint) or _axis_pair(stat)
    if pair is not None:
        leg, joint = pair
        stat["leg"] = leg
        stat["joint"] = joint
        if not str(stat.get("display_name") or "").strip():
            stat["display_name"] = axis_display_name(leg, joint)

    aliases = (
        ("samples", "sample_count"),
        ("motor_avg_c", "motor_temperature_average_c"),
        ("motor_max_c", "motor_temperature_max_c"),
        ("driver_avg_c", "driver_temperature_average_c"),
        ("driver_max_c", "driver_temperature_max_c"),
        ("longest_gap_seconds", "longest_read_interval_seconds"),
        ("stationary", "long_time_stationary"),
        ("data_timeout", "long_time_read_failure"),
        ("status", "assessment"),
    )
    for target, source in aliases:
        _copy_alias(stat, target, source)
    return stat


def _joint_stat_list(value: object) -> list[dict[str, Any]]:
    if isinstance(value, Mapping):
        if _looks_like_joint_stat(value):
            entries = [(None, value)]
        else:
            entries = sorted(value.items(), key=lambda pair: str(pair[0]))
        return [
            _normalize_joint_stat(item, axis_hint)
            for axis_hint, item in entries
            if isinstance(item, Mapping)
        ]
    return [
        _normalize_joint_stat(item)
        for item in _sequence(value)
        if isinstance(item, Mapping)
    ]


def _event_list(value: object) -> list[dict[str, str]]:
    events: list[dict[str, str]] = []
    for item in _sequence(value):
        if isinstance(item, Mapping):
            elapsed = _finite_number(item.get("elapsed_seconds"))
            elapsed_text = f"+{elapsed:.3f}s" if elapsed is not None else None
            events.append(
                {
                    "time": _text(
                        item.get(
                            "time",
                            item.get("at", item.get("timestamp", elapsed_text)),
                        ),
                        "-",
                    ),
                    "event": _text(
                        item.get(
                            "event",
                            item.get("event_type", item.get("type", item.get("name"))),
                        ),
                        "事件",
                    ),
                    "detail": _text(
                        item.get("detail", item.get("message", item.get("reason"))), "-"
                    ),
                }
            )
        else:
            text = str(item).strip()
            if text:
                events.append({"time": "-", "event": "事件", "detail": text})
    return events


def _is_success(result: object) -> bool:
    return str(result or "").strip().casefold() in {
        "success",
        "succeeded",
        "passed",
        "pass",
        "ok",
        "complete",
        "completed",
        "成功",
        "通过",
        "完成",
    }


def _conclusion_text(report: Mapping[str, Any]) -> str:
    result = "成功" if _is_success(report.get("result")) else "失败"
    reasons = report.get("reasons") or []
    stop_reason = _text(report.get("stop_reason"), "未记录")
    detail = (
        "；".join(_operator_reason_text(reason) for reason in reasons)
        if reasons
        else "无额外原因"
    )
    return f"结论：{result}　停止原因：{stop_reason}\n{detail}"


def _operator_reason_text(reason: object) -> str:
    text = str(reason).strip()
    if text == "停止未确认":
        return "控制进程停止未确认"
    return text


def _finite_number(value: object) -> float | None:
    try:
        number = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _duration(value: object) -> str:
    seconds = _finite_number(value)
    if seconds is None or seconds < 0:
        return "未提供"
    whole_seconds = round(seconds)
    hours, remainder = divmod(whole_seconds, 3600)
    minutes, remaining_seconds = divmod(remainder, 60)
    if hours:
        return f"{hours}小时{minutes:02d}分{remaining_seconds:02d}秒"
    if minutes:
        return f"{minutes}分{remaining_seconds:02d}秒"
    return f"{seconds:.1f}秒" if not seconds.is_integer() else f"{whole_seconds}秒"


def _planned_duration(value: object) -> str:
    seconds = _finite_number(value)
    if seconds is None or seconds <= 0:
        return "不限时"
    return _duration(seconds)


def _stop_confirmation(value: object) -> str:
    if value is True:
        return "控制进程停止已确认"
    if value is False:
        return "控制进程停止未确认"
    return "未提供控制进程停止状态"


def _stat_axis_name(stat: Mapping[str, Any]) -> str:
    display_name = str(stat.get("display_name") or "").strip()
    if display_name:
        return display_name
    return axis_display_name(stat.get("leg", "?"), stat.get("joint", "?"))


def _compact_stat_name(stat: Mapping[str, Any]) -> str:
    leg = stat.get("leg")
    joint = stat.get("joint")
    if leg is not None and joint is not None:
        return compact_axis_display_name(leg, joint)
    return _stat_axis_name(stat)


def _highest_temperature(joint_stats: Sequence[Mapping[str, Any]]) -> str:
    highest: tuple[float, str, str] | None = None
    for stat in joint_stats:
        for key, sensor in (("motor_max_c", "电机"), ("driver_max_c", "驱动器")):
            value = _finite_number(stat.get(key))
            if value is None:
                continue
            candidate = (value, _stat_axis_name(stat), sensor)
            if highest is None or candidate[0] > highest[0]:
                highest = candidate
    if highest is None:
        return "无有效温度统计"
    value, name, sensor = highest
    return f"{name} {sensor} {value:.1f}°C"


def _number_text(value: object, suffix: str = "", digits: int = 1) -> str:
    number = _finite_number(value)
    return "-" if number is None else f"{number:.{digits}f}{suffix}"


def _bool_text(value: object) -> str:
    if value is True:
        return "是"
    if value is False:
        return "否"
    return "-"


def _status_reasons(stat: Mapping[str, Any]) -> str:
    reasons = _text_list(stat.get("reasons"))
    return "；".join(reasons) if reasons else "-"


def _joint_status_state(stat: Mapping[str, Any]) -> str:
    rendered = _joint_status_value(stat).casefold()
    compact = rendered.replace("-", "_").replace(" ", "_")
    if compact in {
        "normal",
        "success",
        "successful",
        "passed",
        "pass",
        "ok",
        "正常",
        "成功",
        "通过",
    }:
        return "success"
    if compact in {
        "failed",
        "failure",
        "fail",
        "error",
        "失败",
        "异常",
    }:
        return "failure"
    if compact in {"warning", "warn", "预警", "警告"}:
        return "warning"
    return "neutral"


def _joint_status_text(stat: Mapping[str, Any]) -> str:
    raw_status = _joint_status_value(stat) or "-"
    translations = {
        "normal": "正常",
        "success": "成功",
        "successful": "成功",
        "passed": "通过",
        "pass": "通过",
        "ok": "正常",
        "warning": "预警",
        "warn": "预警",
        "failed": "失败",
        "failure": "失败",
        "fail": "失败",
        "error": "失败",
        "unselected": "未选择",
        "hard_fused": "硬熔断",
    }
    return translations.get(raw_status.strip().casefold(), raw_status)


def _joint_status_value(stat: Mapping[str, Any]) -> str:
    status = _text(stat.get("status"), "")
    if status:
        return status
    return _text(stat.get("assessment"), "")


def _joint_stat_row(stat: Mapping[str, Any]) -> tuple[str, ...]:
    completeness = _finite_number(stat.get("completeness"))
    if completeness is None:
        completeness_text = "-"
    else:
        percent = completeness * 100.0 if 0.0 <= completeness <= 1.0 else completeness
        completeness_text = f"{percent:.1f}%"
    return (
        _stat_axis_name(stat),
        _text(stat.get("samples"), "0"),
        completeness_text,
        _number_text(stat.get("angle_min_deg")),
        _number_text(stat.get("angle_max_deg")),
        _number_text(stat.get("angle_range_deg")),
        _number_text(stat.get("motor_avg_c")),
        _number_text(stat.get("motor_max_c")),
        _number_text(stat.get("driver_avg_c")),
        _number_text(stat.get("driver_max_c")),
        _number_text(stat.get("longest_gap_seconds"), digits=2),
        _bool_text(stat.get("stationary")),
        _bool_text(stat.get("data_timeout")),
        _joint_status_text(stat),
        _status_reasons(stat),
    )


def _quality_text(joint_stats: Sequence[Mapping[str, Any]]) -> str:
    if not joint_stats:
        return "没有关节统计，无法计算反馈完整率、读取间隔或超时情况。"
    completeness_values: list[float] = []
    gap_values: list[float] = []
    stationary: list[str] = []
    timeout: list[str] = []
    samples = 0
    for stat in joint_stats:
        samples_value = _finite_number(stat.get("samples"))
        if samples_value is not None and samples_value > 0:
            samples += int(samples_value)
        completeness = _finite_number(stat.get("completeness"))
        if completeness is not None:
            completeness_values.append(
                completeness * 100.0 if 0.0 <= completeness <= 1.0 else completeness
            )
        gap = _finite_number(stat.get("longest_gap_seconds"))
        if gap is not None:
            gap_values.append(gap)
        if stat.get("stationary") is True:
            stationary.append(_stat_axis_name(stat))
        if stat.get("data_timeout") is True:
            timeout.append(_stat_axis_name(stat))
    completeness_text = (
        f"{sum(completeness_values) / len(completeness_values):.1f}%"
        if completeness_values
        else "未提供"
    )
    longest_gap = f"{max(gap_values):.2f}秒" if gap_values else "未提供"
    return (
        f"关节数：{len(joint_stats)}　样本合计：{samples}　平均完整率：{completeness_text}　"
        f"最长读取间隔：{longest_gap}\n"
        f"静止关节：{'、'.join(stationary) if stationary else '无'}\n"
        f"读取超时关节：{'、'.join(timeout) if timeout else '无'}"
    )


def _axis_text(axis: object) -> str:
    pair = _axis_pair(axis)
    if pair is not None:
        return axis_display_name(*pair)
    if isinstance(axis, Mapping):
        return _text(axis.get("display_name", axis.get("name")))
    if isinstance(axis, Sequence) and not isinstance(axis, str) and len(axis) >= 2:
        return axis_display_name(axis[0], axis[1])
    return _text(axis)


def _axes_text(axes: Sequence[object]) -> str:
    return "、".join(_axis_text(axis) for axis in axes) if axes else "无"


def _optional_path(value: object) -> Path | None:
    if value is None or not str(value).strip():
        return None
    return Path(str(value).strip()).expanduser()


def _paths_text(report: Mapping[str, Any]) -> str:
    rows = (
        ("温度日志", report.get("temperature_log_path")),
        ("运动日志", report.get("motion_log_path")),
        ("总结TXT", report.get("summary_text_path")),
        ("报告JSON", report.get("json_path")),
    )
    return "\n".join(f"{name}：{_text(value)}" for name, value in rows)


def _parameters_text(value: object) -> str:
    if not isinstance(value, Mapping) or not value:
        return "本次报告未提供启动参数快照。"
    return "　".join(
        f"{key}={item}"
        for key, item in sorted(value.items(), key=lambda pair: str(pair[0]))
    )


__all__ = [
    "AngleRangeChart",
    "TimedRunDetailedReportDialog",
    "TimedRunReportDialog",
    "normalized_report",
    "save_summary_copy",
]
