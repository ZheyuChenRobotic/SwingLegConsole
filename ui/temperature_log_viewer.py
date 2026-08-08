from __future__ import annotations

"""In-application browser for saved temperature and angle session logs."""

from pathlib import Path
from typing import Callable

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
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from controller.temperature_session_log import (
    TemperatureLogEntry,
    read_temperature_log_preview,
    read_temperature_log_series,
    scan_temperature_logs,
)
from controller.joint_display_names import humanize_temperature_log_preview
from ui.temperature_history_chart import TemperatureHistoryChart


class TemperatureLogViewerDialog(QDialog):
    def __init__(
        self,
        log_directory: Path,
        parent=None,
        *,
        warning_threshold_celsius: float = 65.0,
        choose_directory: Callable[[QWidget], Path | None] | None = None,
    ) -> None:
        super().__init__(parent)
        self.log_directory = Path(log_directory)
        self.warning_threshold_celsius = float(warning_threshold_celsius)
        self.choose_directory = choose_directory
        self.entries: list[TemperatureLogEntry] = []
        self.visible_entries: list[TemperatureLogEntry] = []
        self.setWindowTitle("温度和角度历史日志")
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
            "QTabBar::tab { background: #17263B; color: #CAD8EA;"
            " padding: 9px 18px; border: 1px solid #29405F; }"
            "QTabBar::tab:selected { background: #24517D; color: #FFFFFF; }"
            "QPushButton { background: #18304D; color: #F5F8FC;"
            " border: 1px solid #35557C; border-radius: 5px; padding: 8px 14px; }"
            "QPushButton:hover { background: #24517D; }"
        )
        self._build_ui()
        self.refresh()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(18, 16, 18, 16)
        root.setSpacing(12)
        title = QLabel("温度和角度历史日志")
        title.setStyleSheet("font-size: 16px; font-weight: 600;")
        root.addWidget(title)

        self.path_label = QLabel(f"当前日志目录：{self.log_directory}")
        self.path_label.setWordWrap(True)
        self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        root.addWidget(self.path_label)

        search_row = QHBoxLayout()
        self.search_edit = QLineEdit()
        self.search_edit.setPlaceholderText("按日期、主机或文件名搜索")
        self.search_edit.setClearButtonEnabled(True)
        self.search_edit.textChanged.connect(self._apply_filter)
        refresh_button = QPushButton("刷新")
        refresh_button.clicked.connect(self.refresh)
        self.choose_directory_button = QPushButton("选择日志目录")
        self.choose_directory_button.clicked.connect(
            self._choose_log_directory
        )
        self.choose_directory_button.setEnabled(
            self.choose_directory is not None
        )
        copy_button = QPushButton("复制所选路径")
        copy_button.clicked.connect(self._copy_selected_path)
        self.manual_button = QPushButton("温度阅读手册")
        self.manual_button.clicked.connect(self._show_manual)
        search_row.addWidget(self.search_edit, 1)
        search_row.addWidget(refresh_button)
        search_row.addWidget(self.choose_directory_button)
        search_row.addWidget(copy_button)
        search_row.addWidget(self.manual_button)
        root.addLayout(search_row)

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
        self.table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(3, QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setSectionResizeMode(4, QHeaderView.Stretch)
        self.table.itemSelectionChanged.connect(self._load_selected)
        root.addWidget(self.table, 2)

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
        root.addWidget(self.tabs, 3)

        footer = QHBoxLayout()
        self.summary_label = QLabel()
        close_button = QPushButton("关闭")
        close_button.clicked.connect(self.accept)
        footer.addWidget(self.summary_label, 1)
        footer.addWidget(close_button)
        root.addLayout(footer)

    def refresh(self) -> None:
        self.entries = scan_temperature_logs(self.log_directory)
        self._apply_filter()

    def set_log_directory(self, directory: Path) -> None:
        self.log_directory = Path(directory)
        self.path_label.setText(f"当前日志目录：{self.log_directory}")
        self.path_label.setToolTip(str(self.log_directory))
        self.search_edit.clear()
        self.refresh()

    def _choose_log_directory(self) -> None:
        if self.choose_directory is None:
            return
        directory = self.choose_directory(self)
        if directory is not None:
            self.set_log_directory(directory)

    def _apply_filter(self) -> None:
        query = self.search_edit.text().strip().casefold()
        self.visible_entries = [
            entry
            for entry in self.entries
            if not query
            or query
            in " ".join(
                (
                    entry.started_at,
                    entry.control_host,
                    entry.path.name,
                )
            ).casefold()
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
                f"{snapshot_points}个时间点 · 每5秒一批{warning}；"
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
            "<p>主界面按每秒5次接收完整16路反馈；日志在首个完整数据到达时立即记录，之后每5秒记录一批。"
            "每一批包含16个关节，每个数据点均带完整年月日、时分秒、毫秒和时区。</p>"
            "<h3>三、怎样看温度</h3>"
            f"<p>当前界面告警阈值是 <b>{warning_threshold_celsius:.1f}°C</b>。"
            "单次接近阈值时先观察后续趋势；持续升高、同一关节明显高于其他关节或超过阈值时，"
            "应停止测试并检查负载、机械阻力、散热和关节状态。</p>"
            "<h3>四、状态为0、角度为0°</h3>"
            "<p>状态字为0或角度为0°仍会按设备原值记录，不会被当作缺失，也不会伪造温度。"
            "如果设备没有返回完整且校验正确的反馈，界面显示等待，曲线保留空档，不会用0°C补齐。</p>"
            "<h3>五、曲线断开和日志明细</h3>"
            "<p>相邻记录间隔超过约7.5秒时曲线会断开，表示这段时间没有连续有效数据；"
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
