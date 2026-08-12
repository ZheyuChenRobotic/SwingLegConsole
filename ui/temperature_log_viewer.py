from __future__ import annotations

"""In-application browser for saved temperature and angle session logs."""

import json
import re
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QDialog,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from controller.joint_display_names import humanize_temperature_log_preview
from controller.temperature_session_log import (
    TEMPERATURE_LOG_INTERVAL_SECONDS,
    TemperatureLogEntry,
    read_temperature_log_preview,
    read_temperature_log_series,
    scan_temperature_logs,
)
from ui.temperature_history_chart import TemperatureHistoryChart
from ui.one_click_inspection_report_dialog import OneClickInspectionReportDialog
from controller.inspection_excel_report import normalize_timed_run_report


@dataclass(frozen=True)
class TimedRunHistoryEntry:
    """One recoverable timed/one-click history item assembled from siblings."""

    stem: str
    run_id: str
    started_at: str
    result: str
    planned_seconds: float | None
    actual_seconds: float | None
    stop_reason: str
    selected_axes_count: int
    report_path: Path | None
    excel_path: Path | None
    summary_path: Path | None
    incremental_path: Path | None
    report: Mapping[str, Any] | None
    error: str
    modified_time: float

    @property
    def preferred_path(self) -> Path | None:
        return self.excel_path or self.report_path or self.summary_path or self.incremental_path


def scan_timed_run_history(log_directory: Path) -> list[TimedRunHistoryEntry]:
    """Read final and recoverable timed/one-click artifacts without trusting one file.

    A completed run normally has JSON, TXT, and JSONL siblings.  Interrupted
    runs can have only JSONL, while older copied archives can contain only TXT.
    Grouping by stem keeps every run visible and lets the UI degrade safely.
    """

    report_directory = Path(log_directory) / "run_reports"
    try:
        paths = [
            path
            for path in report_directory.iterdir()
            if path.is_file()
            and path.name.startswith(("timed-run-", "quick-", "complete-"))
            and path.suffix.casefold() in {".json", ".jsonl", ".txt", ".xlsx"}
        ]
    except OSError:
        return []

    stems = sorted({path.stem for path in paths})
    entries = [_read_timed_run_entry(report_directory, stem) for stem in stems]
    entries.sort(key=lambda entry: entry.modified_time, reverse=True)
    return entries


def read_timed_run_preview(entry: TimedRunHistoryEntry) -> str:
    """Return an operator-readable preview while tolerating missing artifacts."""

    prefix = ""
    if entry.error:
        prefix = f"报告文件读取异常：{entry.error}\n\n"
    if entry.summary_path is not None:
        try:
            with entry.summary_path.open(
                "r", encoding="utf-8", errors="replace"
            ) as stream:
                content = stream.read(512 * 1024 + 1)
            if len(content) > 512 * 1024:
                content = content[: 512 * 1024] + "\n\n（内容过长，预览已截断）"
            if content.strip():
                return prefix + content
        except OSError as exc:
            prefix += f"总结TXT读取失败：{exc}\n\n"

    if entry.report is not None:
        reasons = entry.report.get("reasons")
        reason_lines = (
            [str(reason) for reason in reasons] if isinstance(reasons, list) else []
        )
        lines = [
            f"运行ID：{entry.run_id or '-'}",
            f"开始时间：{entry.started_at or '-'}",
            f"结果：{_run_result_text(entry.result)}",
            f"计划/实际时长：{_duration_text(entry.planned_seconds, entry.actual_seconds)}",
            f"停止原因：{_stop_reason_text(entry.stop_reason)}",
            f"所选关节：{entry.selected_axes_count} 个",
        ]
        if reason_lines:
            lines.extend(("", "原因：", *(f"- {reason}" for reason in reason_lines)))
        lines.extend(
            ("", "点击“打开完整运行报告”可查看关节统计、温度曲线和事件时间线。")
        )
        return prefix + "\n".join(lines)

    if entry.incremental_path is not None:
        return (
            prefix
            + "完整 JSON/TXT 报告尚未生成。\n"
            + f"已找到增量记录：{entry.incremental_path.name}\n"
            + "这通常表示运行仍在进行，或程序在最终报告生成前被关闭。"
        )
    return prefix + "这条运行记录没有可读取的内容。"


def _read_timed_run_entry(
    report_directory: Path,
    stem: str,
) -> TimedRunHistoryEntry:
    report_candidate = report_directory / f"{stem}.json"
    excel_candidate = report_directory / f"{stem}.xlsx"
    summary_candidate = report_directory / f"{stem}.txt"
    incremental_candidate = report_directory / f"{stem}.jsonl"
    report_path = report_candidate if _is_file(report_candidate) else None
    excel_path = excel_candidate if _is_file(excel_candidate) else None
    summary_path = summary_candidate if _is_file(summary_candidate) else None
    incremental_path = (
        incremental_candidate if _is_file(incremental_candidate) else None
    )

    report: Mapping[str, Any] | None = None
    error = ""
    if report_path is not None:
        try:
            raw = json.loads(report_path.read_text(encoding="utf-8-sig"))
            if not isinstance(raw, dict):
                raise TypeError("最终JSON顶层不是对象")
            report = raw
        except (OSError, UnicodeError, json.JSONDecodeError, TypeError) as exc:
            error = str(exc)

    artifacts = [
        path
        for path in (report_path, excel_path, summary_path, incremental_path)
        if path is not None
    ]
    modified_time = max((_safe_mtime(path) for path in artifacts), default=0.0)
    run_id = str((report or {}).get("run_id") or stem.removeprefix("timed-run-"))
    started_at = str(
        (report or {}).get("started_at")
        or (report or {}).get("start")
        or _timestamp_from_run_id(run_id)
    )
    result = str((report or {}).get("result") or "")
    if report is None:
        if error:
            result = "invalid"
        elif summary_path is not None:
            result = "summary_only"
        else:
            result = "incomplete"
    selected_axes = (report or {}).get("effective_selected_axes")
    if not isinstance(selected_axes, (list, tuple)):
        selected_axes = (report or {}).get("selected_axes")
    if not isinstance(selected_axes, (list, tuple)):
        selected_axes = (report or {}).get("joint_stats")
    return TimedRunHistoryEntry(
        stem=stem,
        run_id=run_id,
        started_at=started_at,
        result=result,
        planned_seconds=_optional_float((report or {}).get("planned_seconds")),
        actual_seconds=_optional_float((report or {}).get("actual_seconds")),
        stop_reason=str((report or {}).get("stop_reason") or ""),
        selected_axes_count=(
            len(selected_axes) if isinstance(selected_axes, (list, tuple)) else 0
        ),
        report_path=report_path,
        excel_path=excel_path,
        summary_path=summary_path,
        incremental_path=incremental_path,
        report=report,
        error=error,
        modified_time=modified_time,
    )


def _is_file(path: Path) -> bool:
    try:
        return path.is_file()
    except OSError:
        return False


def _safe_mtime(path: Path) -> float:
    try:
        return path.stat().st_mtime
    except OSError:
        return 0.0


def _optional_float(value: Any) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _timestamp_from_run_id(run_id: str) -> str:
    match = re.search(r"\d{8}-\d{6}", str(run_id))
    if match is None:
        return ""
    try:
        parsed = datetime.strptime(match.group(0), "%Y%m%d-%H%M%S").replace(
            tzinfo=datetime.now().astimezone().tzinfo
        )
    except (TypeError, ValueError):
        return ""
    return parsed.strftime("%Y-%m-%d %H:%M:%S")


def _run_result_text(result: str) -> str:
    return {
        "success": "成功",
        "warning": "预警",
        "failure": "失败",
        "invalid": "报告损坏",
        "summary_only": "仅有总结",
        "incomplete": "未完成",
    }.get(result.casefold(), result or "未知")


def _duration_text(planned: float | None, actual: float | None) -> str:
    planned_text = "不限时" if planned is None else f"{planned:.3g}秒"
    actual_text = "-" if actual is None else f"{actual:.3f}秒"
    return f"{planned_text} / {actual_text}"


def _display_run_timestamp(value: str) -> str:
    if not value:
        return "-"
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return value
    if parsed.tzinfo is not None:
        parsed = parsed.astimezone()
    return parsed.strftime("%Y-%m-%d %H:%M:%S")


def _stop_reason_text(reason: str) -> str:
    return {
        "timer_expired": "定时到点",
        "manual_stop": "人工停止",
        "high_temperature": "高温保护",
        "hard_fuse": "硬熔断",
        "ssh_disconnected": "SSH断联",
        "remote_process_exit": "远端进程退出",
        "inspection_complete": "一键流程完成",
        "quick_check_complete": "快速检测完成",
        "app_close": "关闭程序",
    }.get(reason.casefold(), reason or "-")


def default_report_dialog_factory(
    report: Mapping[str, Any],
    parent: QWidget | None = None,
) -> QDialog:
    if str(report.get("format") or "") == "CD1_ONE_CLICK_INSPECTION_REPORT_V1":
        return OneClickInspectionReportDialog(report, parent)
    return OneClickInspectionReportDialog(normalize_timed_run_report(report), parent)


class TemperatureLogViewerDialog(QDialog):
    def __init__(
        self,
        log_directory: Path,
        parent=None,
        *,
        warning_threshold_celsius: float = 65.0,
        choose_directory: Callable[[QWidget], Path | None] | None = None,
        report_dialog_factory: Callable[[Mapping[str, Any], QWidget | None], QDialog]
        | None = None,
    ) -> None:
        super().__init__(parent)
        self.log_directory = Path(log_directory)
        self.warning_threshold_celsius = float(warning_threshold_celsius)
        self.choose_directory = choose_directory
        self.report_dialog_factory = report_dialog_factory or default_report_dialog_factory
        self.run_entries: list[TimedRunHistoryEntry] = []
        self.visible_run_entries: list[TimedRunHistoryEntry] = []
        self.entries: list[TemperatureLogEntry] = []
        self.visible_entries: list[TemperatureLogEntry] = []
        self.setWindowTitle("历史运行与温度日志")
        self.resize(1100, 680)
        self.setMinimumSize(820, 500)
        self.setWindowState(self.windowState() | Qt.WindowMaximized)
        self.setStyleSheet(
            "QDialog { background: #0B1320; color: #E7EEF9; }"
            "QLabel { color: #E7EEF9; }"
            "QLineEdit, QTextEdit, QTableWidget {"
            " background: #FFFFFF; color: #000000;"
            " border: 1px solid #64748B; selection-background-color: #1477B8;"
            " selection-color: #FFFFFF; }"
            "QLineEdit { padding: 8px 10px; }"
            "QTableWidget { gridline-color: #A8B2C1; }"
            "QTableWidget::item { padding: 7px 9px; }"
            "QHeaderView::section { background: #17263B; color: #F3F7FD;"
            " border: 0; border-right: 1px solid #29405F;"
            " border-bottom: 1px solid #29405F; padding: 8px; }"
            "QTabWidget::pane { border: 1px solid #64748B; background: #FFFFFF; }"
            "QTabWidget#HistoryTypeTabs::pane { background: #0B1320;"
            " border: 1px solid #29405F; }"
            "QWidget#HistoryDarkPage { background: #0B1320; }"
            "QTabBar::tab { background: #17263B; color: #CAD8EA;"
            " padding: 9px 18px; border: 1px solid #29405F; }"
            "QTabBar::tab:selected { background: #24517D; color: #FFFFFF; }"
            "QPushButton { background: #18304D; color: #F5F8FC;"
            " border: 1px solid #35557C; border-radius: 5px; padding: 8px 14px; }"
            "QPushButton:hover { background: #24517D; }"
            "QPushButton[role='primary'] { background: #2DD4BF; color: #061411;"
            " border-color: #43E4CE; font-weight: 600; }"
        )
        self._build_ui()
        self.refresh()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(18, 16, 18, 16)
        root.setSpacing(12)
        title = QLabel("历史运行与温度日志")
        title.setStyleSheet("font-size: 16px; font-weight: 600;")
        root.addWidget(title)

        self.history_tabs = QTabWidget()
        self.history_tabs.setObjectName("HistoryTypeTabs")
        self.run_page = QWidget()
        self.run_page.setObjectName("HistoryDarkPage")
        self.temperature_page = QWidget()
        self.temperature_page.setObjectName("HistoryDarkPage")
        self._build_run_history_page(self.run_page)
        self._build_temperature_history_page(self.temperature_page)
        self.history_tabs.addTab(self.run_page, "运行日志")
        self.history_tabs.addTab(self.temperature_page, "温度日志")
        self.history_tabs.setCurrentIndex(0)
        root.addWidget(self.history_tabs, 1)

        footer = QHBoxLayout()
        close_button = QPushButton("关闭")
        close_button.clicked.connect(self.accept)
        footer.addStretch(1)
        footer.addWidget(close_button)
        root.addLayout(footer)

    def _build_run_history_page(self, page: QWidget) -> None:
        layout = QVBoxLayout(page)
        layout.setContentsMargins(12, 12, 12, 10)
        layout.setSpacing(10)

        self.run_path_label = QLabel(
            f"当前运行报告目录：{self.log_directory / 'run_reports'}"
        )
        self.run_path_label.setWordWrap(True)
        self.run_path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.run_path_label.setToolTip(str(self.log_directory / "run_reports"))
        layout.addWidget(self.run_path_label)

        search_row = QHBoxLayout()
        self.run_search_edit = QLineEdit()
        self.run_search_edit.setPlaceholderText(
            "按日期、结果、停止原因、运行ID或文件名搜索"
        )
        self.run_search_edit.setClearButtonEnabled(True)
        self.run_search_edit.textChanged.connect(self._apply_run_filter)
        refresh_button = QPushButton("刷新")
        refresh_button.clicked.connect(self.refresh)
        self.run_choose_directory_button = QPushButton("选择日志目录")
        self.run_choose_directory_button.clicked.connect(self._choose_log_directory)
        self.run_choose_directory_button.setEnabled(self.choose_directory is not None)
        copy_button = QPushButton("复制所选路径")
        copy_button.clicked.connect(self._copy_selected_run_path)
        self.run_open_button = QPushButton("打开完整运行报告")
        self.run_open_button.setProperty("role", "primary")
        self.run_open_button.setEnabled(False)
        self.run_open_button.clicked.connect(self._open_selected_run_report)
        search_row.addWidget(self.run_search_edit, 1)
        search_row.addWidget(refresh_button)
        search_row.addWidget(self.run_choose_directory_button)
        search_row.addWidget(copy_button)
        search_row.addWidget(self.run_open_button)
        layout.addLayout(search_row)

        self.run_table = QTableWidget(0, 6)
        self.run_table.setHorizontalHeaderLabels(
            ["开始时间", "结果", "计划/实际时长", "关节数", "停止原因", "文件名"]
        )
        self.run_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.run_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.run_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.run_table.setMinimumHeight(210)
        self.run_table.verticalHeader().setDefaultSectionSize(38)
        self.run_table.verticalHeader().setVisible(False)
        for column in range(5):
            self.run_table.horizontalHeader().setSectionResizeMode(
                column, QHeaderView.ResizeToContents
            )
        self.run_table.horizontalHeader().setSectionResizeMode(5, QHeaderView.Stretch)
        self.run_table.itemSelectionChanged.connect(self._load_selected_run)
        self.run_table.itemDoubleClicked.connect(
            lambda _item: self._open_selected_run_report()
        )
        layout.addWidget(self.run_table, 2)

        preview_title = QLabel("运行总结预览（双击上方记录可重新打开完整报告）")
        preview_title.setStyleSheet("font-weight: 600;")
        layout.addWidget(preview_title)
        self.run_preview = QTextEdit()
        self.run_preview.setReadOnly(True)
        self.run_preview.setLineWrapMode(QTextEdit.NoWrap)
        self.run_preview.setPlaceholderText("选择一条运行记录后查看总结。")
        layout.addWidget(self.run_preview, 3)
        self.run_summary_label = QLabel()
        layout.addWidget(self.run_summary_label)

    def _build_temperature_history_page(self, page: QWidget) -> None:
        layout = QVBoxLayout(page)
        layout.setContentsMargins(12, 12, 12, 10)
        layout.setSpacing(10)

        self.path_label = QLabel(f"当前日志目录：{self.log_directory}")
        self.path_label.setWordWrap(True)
        self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.path_label.setToolTip(str(self.log_directory))
        layout.addWidget(self.path_label)

        search_row = QHBoxLayout()
        self.search_edit = QLineEdit()
        self.search_edit.setPlaceholderText("按日期、主机或文件名搜索")
        self.search_edit.setClearButtonEnabled(True)
        self.search_edit.textChanged.connect(self._apply_filter)
        refresh_button = QPushButton("刷新")
        refresh_button.clicked.connect(self.refresh)
        self.choose_directory_button = QPushButton("选择日志目录")
        self.choose_directory_button.clicked.connect(self._choose_log_directory)
        self.choose_directory_button.setEnabled(self.choose_directory is not None)
        copy_button = QPushButton("复制所选路径")
        copy_button.clicked.connect(self._copy_selected_path)
        self.manual_button = QPushButton("温度阅读手册")
        self.manual_button.clicked.connect(self._show_manual)
        search_row.addWidget(self.search_edit, 1)
        search_row.addWidget(refresh_button)
        search_row.addWidget(self.choose_directory_button)
        search_row.addWidget(copy_button)
        search_row.addWidget(self.manual_button)
        layout.addLayout(search_row)

        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(
            ["连接时间", "主机", "记录批次", "状态", "文件名"]
        )
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setMinimumHeight(210)
        self.table.verticalHeader().setDefaultSectionSize(38)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(
            0, QHeaderView.ResizeToContents
        )
        self.table.horizontalHeader().setSectionResizeMode(
            1, QHeaderView.ResizeToContents
        )
        self.table.horizontalHeader().setSectionResizeMode(
            2, QHeaderView.ResizeToContents
        )
        self.table.horizontalHeader().setSectionResizeMode(
            3, QHeaderView.ResizeToContents
        )
        self.table.horizontalHeader().setSectionResizeMode(4, QHeaderView.Stretch)
        self.table.itemSelectionChanged.connect(self._load_selected)
        layout.addWidget(self.table, 2)

        self.tabs = QTabWidget()
        self.chart = TemperatureHistoryChart()
        chart_page = QWidget()
        chart_layout = QVBoxLayout(chart_page)
        chart_layout.setContentsMargins(0, 0, 0, 0)
        self.chart_hint = QLabel(
            "固定显示16个关节的电机/驱动器温度，共32条曲线；鼠标移到图上可查看该时刻数值。"
        )
        # The chart page is white, while the dialog-wide label rule is light
        # text for the dark shell. Override it explicitly so every explanatory
        # line above the plot remains high-contrast and readable.
        self.chart_hint.setStyleSheet("color: #000000; background: #FFFFFF;")
        self.chart_hint.setWordWrap(True)
        chart_layout.addWidget(self.chart_hint)
        chart_layout.addWidget(self.chart, 1)
        self.tabs.addTab(chart_page, "二维温度曲线（32条）")

        self.preview = QTextEdit()
        self.preview.setReadOnly(True)
        self.preview.setLineWrapMode(QTextEdit.NoWrap)
        self.preview.setPlaceholderText("选择上方日志后在这里直接查看内容。")
        self.tabs.addTab(self.preview, "日志明细")
        layout.addWidget(self.tabs, 3)

        self.summary_label = QLabel()
        layout.addWidget(self.summary_label)

    def refresh(self) -> None:
        self.run_entries = scan_timed_run_history(self.log_directory)
        self._apply_run_filter()
        self.entries = scan_temperature_logs(self.log_directory)
        self._apply_filter()

    def set_log_directory(self, directory: Path) -> None:
        self.log_directory = Path(directory)
        self.path_label.setText(f"当前日志目录：{self.log_directory}")
        self.path_label.setToolTip(str(self.log_directory))
        report_directory = self.log_directory / "run_reports"
        self.run_path_label.setText(f"当前运行报告目录：{report_directory}")
        self.run_path_label.setToolTip(str(report_directory))
        self.run_search_edit.clear()
        self.search_edit.clear()
        self.refresh()

    def _choose_log_directory(self) -> None:
        if self.choose_directory is None:
            return
        directory = self.choose_directory(self)
        if directory is not None:
            self.set_log_directory(directory)

    def _apply_run_filter(self) -> None:
        query = self.run_search_edit.text().strip().casefold()
        self.visible_run_entries = [
            entry
            for entry in self.run_entries
            if not query
            or query
            in " ".join(
                (
                    entry.started_at,
                    entry.run_id,
                    _run_result_text(entry.result),
                    entry.stop_reason,
                    _stop_reason_text(entry.stop_reason),
                    entry.stem,
                )
            ).casefold()
        ]
        self._render_run_table()

    def _render_run_table(self) -> None:
        self.run_table.setRowCount(len(self.visible_run_entries))
        for row, entry in enumerate(self.visible_run_entries):
            preferred = entry.preferred_path
            values = (
                _display_run_timestamp(entry.started_at),
                _run_result_text(entry.result),
                _duration_text(entry.planned_seconds, entry.actual_seconds),
                str(entry.selected_axes_count) if entry.report is not None else "-",
                _stop_reason_text(entry.stop_reason),
                preferred.name if preferred is not None else entry.stem,
            )
            tooltip = "\n".join(
                str(path)
                for path in (
                    entry.report_path,
                    entry.excel_path,
                    entry.summary_path,
                    entry.incremental_path,
                )
                if path is not None
            )
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(tooltip)
                self.run_table.setItem(row, column, item)
        self.run_summary_label.setText(
            f"显示 {len(self.visible_run_entries)} / {len(self.run_entries)} 个运行日志"
        )
        if self.visible_run_entries:
            self.run_table.selectRow(0)
            # Filtering can keep the current row number at zero, in which case
            # Qt does not always emit itemSelectionChanged.  Load explicitly so
            # the preview can never show the previously filtered record.
            self._load_selected_run()
        else:
            self.run_open_button.setEnabled(False)
            self.run_preview.setPlainText(
                "还没有运行报告。定时、不限时、快速或一键检测结束后，会在 run_reports 目录生成。"
            )

    def _selected_run_entry(self) -> TimedRunHistoryEntry | None:
        row = self.run_table.currentRow()
        if 0 <= row < len(self.visible_run_entries):
            return self.visible_run_entries[row]
        return None

    def _load_selected_run(self) -> None:
        entry = self._selected_run_entry()
        if entry is None:
            self.run_open_button.setEnabled(False)
            return
        try:
            self.run_preview.setPlainText(read_timed_run_preview(entry))
        except Exception as exc:  # noqa: BLE001 - damaged archive UI boundary
            self.run_preview.setPlainText(f"运行总结读取失败：{exc}")
        self.run_open_button.setEnabled(entry.report is not None)
        self.run_open_button.setToolTip(
            ""
            if entry.report is not None
            else "完整 JSON 报告不存在或无法读取，但仍可查看上方总结预览。"
        )

    def _copy_selected_run_path(self) -> None:
        entry = self._selected_run_entry()
        path = entry.preferred_path if entry is not None else None
        if path is None:
            QMessageBox.information(self, "未选择运行日志", "请先选择一条运行日志。")
            return
        QApplication.clipboard().setText(str(path))

    def _open_selected_run_report(self) -> None:
        entry = self._selected_run_entry()
        if entry is None or entry.report is None:
            QMessageBox.information(
                self,
                "完整报告不可用",
                "这条记录没有可读取的最终 JSON 报告，请查看总结预览或增量记录。",
            )
            return
        try:
            dialog = self.report_dialog_factory(entry.report, self)
            dialog.showMaximized()
            dialog.exec_()
        except Exception as exc:  # noqa: BLE001 - third-party Qt dialog boundary
            QMessageBox.warning(self, "运行报告打开失败", str(exc))

    def _apply_filter(self) -> None:
        query = self.search_edit.text().strip().casefold()
        self.visible_entries = [
            entry
            for entry in self.entries
            if not query
            or query
            in f"{entry.started_at} {entry.control_host} {entry.path.name}".casefold()
        ]
        self._render_table()

    def _render_table(self) -> None:
        self.table.setRowCount(len(self.visible_entries))
        for row, entry in enumerate(self.visible_entries):
            values = (
                entry.started_at or "-",
                entry.control_host or "-",
                "-" if entry.snapshots is None else str(entry.snapshots),
                "已保存" if entry.is_complete else "记录中",
                entry.path.name,
            )
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(str(entry.path))
                self.table.setItem(row, column, item)
        self.summary_label.setText(
            f"显示 {len(self.visible_entries)} / {len(self.entries)} 个会话日志"
        )
        if self.visible_entries:
            self.table.selectRow(0)
        else:
            self.chart.set_log_data(None)
            self.preview.setPlainText(
                "还没有温度和角度日志。设备成功联通后会在此目录自动创建。"
            )

    def _selected_entry(self) -> TemperatureLogEntry | None:
        row = self.table.currentRow()
        if 0 <= row < len(self.visible_entries):
            return self.visible_entries[row]
        return None

    def _load_selected(self) -> None:
        entry = self._selected_entry()
        if entry is None:
            return
        try:
            self.preview.setPlainText(
                humanize_temperature_log_preview(
                    read_temperature_log_preview(entry.path)
                )
            )
            series = read_temperature_log_series(entry.path)
            self.chart.set_log_data(series)
            snapshot_points = max(
                (len(points) for points in series.series.values()),
                default=0,
            )
            warning = (
                f"；忽略 {series.malformed_rows} 条损坏记录"
                if series.malformed_rows
                else ""
            )
            self.chart_hint.setText(
                f"{entry.control_host or '-'} · 32条曲线 · "
                f"{snapshot_points}个时间点 · "
                f"每{series.log_interval_seconds:g}秒一批{warning}；"
                "鼠标移到图上可查看该时刻全部关节温度。"
            )
        except (OSError, ValueError) as exc:
            self.chart.set_log_data(None)
            self.preview.setPlainText(f"日志读取失败：{exc}")

    def _copy_selected_path(self) -> None:
        entry = self._selected_entry()
        if entry is None:
            QMessageBox.information(self, "未选择日志", "请先选择一条日志。")
            return
        QApplication.clipboard().setText(str(entry.path))

    def _show_manual(self) -> None:
        dialog = TemperatureManualDialog(
            self.warning_threshold_celsius,
            self,
        )
        dialog.exec_()


class TemperatureManualDialog(QDialog):
    def __init__(self, warning_threshold_celsius: float, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("温度和角度日志阅读手册")
        self.resize(760, 600)
        self.setStyleSheet(
            "QDialog { background: #0B1320; color: #E7EEF9; }"
            "QLabel { color: #F3F7FD; }"
            "QTextEdit { background: #FFFFFF; color: #000000;"
            " border: 1px solid #35557C; padding: 14px; }"
            "QPushButton { background: #18304D; color: #FFFFFF;"
            " border: 1px solid #35557C; border-radius: 5px; padding: 8px 16px; }"
        )
        root = QVBoxLayout(self)
        title = QLabel("温度和角度日志阅读手册")
        title.setStyleSheet("font-size: 16px; font-weight: 600;")
        root.addWidget(title)
        body = QTextEdit()
        body.setReadOnly(True)
        body.setHtml(
            "<h3>一、曲线代表什么</h3>"
            "<p>横轴是本机记录的检测时间，纵轴是温度（°C）。每条历史记录固定显示32条曲线："
            "16个关节各有一条电机温度实线和一条驱动器温度虚线。同一种颜色表示同一个关节。</p>"
            "<h3>二、采集与记录频率</h3>"
            "<p>主界面按每秒5次接收完整16路反馈；日志在首个完整数据到达时立即记录，"
            f"之后每{TEMPERATURE_LOG_INTERVAL_SECONDS:g}秒记录一批。"
            "每一批包含16个关节，每个数据点均带完整年月日、时分秒、毫秒和时区。</p>"
            "<h3>三、怎样看温度</h3>"
            f"<p>当前界面告警阈值是 <b>{warning_threshold_celsius:.1f}°C</b>。"
            "单次接近阈值时先观察后续趋势；持续升高、同一关节明显高于其他关节或超过阈值时，"
            "应停止测试并检查负载、机械阻力、散热和关节状态。</p>"
            "<h3>四、状态为0、角度为0°</h3>"
            "<p>状态字为0或角度为0°仍会按设备原值记录，不会被当作缺失，也不会伪造温度。"
            "如果设备没有返回完整且校验正确的反馈，界面显示等待，曲线保留空档，不会用0°C补齐。</p>"
            "<h3>五、曲线断开和日志明细</h3>"
            "<p>相邻记录间隔超过约3秒时曲线会断开，表示这段时间没有连续有效数据；"
            "横轴会压缩这段无数据时间，避免图中出现大片无用留白，但刻度仍显示真实检测时刻。"
            "需要精确核对时请切换到“日志明细”；每行依次记录检测时间、主机、腿部名称、关节名称、"
            "绝对角度、相对首帧角度、电机温度、驱动器温度和状态字。</p>"
            "<h3>六、会话文件</h3>"
            "<p>每次设备连接自动创建一个独立文本。正常断开或关闭程序时，文件末尾会写入结束时间、"
            "结束原因和已记录批次数；正在连接的文件会显示为“记录中”。</p>"
        )
        root.addWidget(body, 1)
        close_button = QPushButton("我知道了")
        close_button.clicked.connect(self.accept)
        root.addWidget(close_button, 0, Qt.AlignRight)
