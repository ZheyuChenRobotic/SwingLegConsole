from __future__ import annotations

import html
import json
import math
import re
import threading
import time
import traceback
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Mapping

from PyQt5.QtCore import QObject, QRunnable, QSettings, Qt, QThreadPool, QTimer, pyqtSignal, pyqtSlot
from PyQt5.QtGui import QCloseEvent
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QSpinBox,
    QTabWidget,
    QTextEdit,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from controller.connection_defaults import (
    BUILTIN_CD1_CONNECTION_DEFAULTS,
    ConnectionDefaultsError,
    derive_cd1_aos_control_host,
    load_cd1_connection_defaults,
)
from controller.log_directory import (
    DEFAULT_TEMPERATURE_LOG_DIRECTORY,
    LEGACY_DEFAULT_TEMPERATURE_LOG_DIRECTORY,
    TEMPERATURE_LOG_DIRECTORY_SETTING,
    TEMPERATURE_LOG_DIRECTORY_USER_SELECTED_SETTING,
    TEMPERATURE_LOG_SUBDIRECTORY_NAME,
    ensure_writable_log_directory,
    initial_temperature_log_directory,
    migrate_temperature_logs,
    temperature_log_directory_for_root,
)
from controller.leg3_calibration import calibration_path, load_profile
from controller.existing_factory_runtime import ExistingFactoryReferenceAdapter
from controller.compatibility import (
    CompatibilityProfile,
    PcNetworkProfile,
    write_profile_bundle,
)
from controller.robot import (
    HostKeyConfirmationRequired,
    MXX5_DEFAULT_PARAMETERS,
    RobotConnection,
    RobotError,
    RuntimeServiceTopology,
    SERVICE_TOPOLOGY_RUNTIME7_DIRECT,
    SERVICE_TOPOLOGY_STANDARD,
)
from controller.runtime_package import (
    DEVICE_MODEL_CD1,
    DEVICE_MODEL_M20S,
    FALLBACK_PARAMETERS,
    M20S_PARAMETER_DEFAULTS,
    PARAMETER_LIMITS,
    REMOTE_RUNTIME_DIR,
    RuntimePackage,
    RuntimePackageError,
    inspect_runtime_package,
)
from controller.reference_runtime import (
    DebugTraceRecorder,
    MotionSelection,
    ReferenceRuntimeError,
    create_reference_operation_schedule,
    create_test_environment_policy,
)
from controller.runtime_debug import log_runtime_event
from controller.joint_feedback import (
    JointFeedbackSnapshot,
    JointFeedbackStreamClient,
    JointSessionTracker,
    TrackedJointFeedbackSnapshot,
    parse_temperature_tap_line,
)
from controller.joint_display_names import (
    axis_display_name,
    compact_axis_display_name,
    format_joint_names,
    format_leg_names,
    humanize_runtime_text,
    joint_display_name,
    joint_short_name,
    leg_display_name,
    leg_short_name,
)
from controller.temperature_session_log import (
    TEMPERATURE_LOG_INTERVAL_SECONDS,
    TemperatureSessionLog,
)
from controller.precision_timer import AbsoluteDeadlineTimer, DeadlineSnapshot
from controller.timed_run_power import TimedRunAwakeGuard, TimedRunPowerError
from controller.timed_run_stability import TimedRunStabilitySession
from controller.quick_check import (
    COMPLETE_CHECK_PHASES,
    QUICK_CHECK_PHASES,
    OneClickInspectionSession,
    QuickCheckPhase,
)
from controller.inspection_sequence import (
    InspectionSequenceResult,
    InspectionSequenceSupervisor,
)
from controller.inspection_excel_report import (
    generate_timed_run_workbook,
    normalize_timed_run_report,
)
from ui.temperature_log_viewer import TemperatureLogViewerDialog
from ui.one_click_inspection_report_dialog import OneClickInspectionReportDialog
from ui.folder_picker import choose_folder

# Retain the historical test/injection name while the implementation now
# decodes full angle + temperature feedback from the same read-only stream.
TemperatureStreamClient = JointFeedbackStreamClient


# Temperature always remains visible in the main program.  The reader accepts
# only a complete 16-joint snapshot and otherwise shows a clear feedback
# waiting/error state; it never fills the grid with invented values.
TEMPERATURE_MONITORING_ENABLED = True

TEMPERATURE_ALARM_THRESHOLD_SETTING = "temperature_alarm/threshold_celsius"
TEMPERATURE_ALARM_AUTO_STOP_SETTING = "temperature_alarm/auto_stop"
TEMPERATURE_ALARM_DEFAULT_CELSIUS = 65.0
INSPECTION_PHASE_LOG_RE = re.compile(
    r"(?:\[stderr\]\s*)?CD1_INSPECTION_PHASE index=(\d+) count=(\d+) "
    r"mask=0x([0-9A-Fa-f]{4}) elapsed_ns=(\d+)"
)
TEMPERATURE_ALARM_MINIMUM_CELSIUS = 50.0
TEMPERATURE_ALARM_MAXIMUM_CELSIUS = 120.0
# This is an independent, non-configurable safety ceiling.  It applies to
# every active motion mode and cannot be disabled by the configurable alarm.
# Missing feedback is represented by an absent value and must never be
# converted into a temperature that could trigger this limit.
TEMPERATURE_HARD_STOP_CELSIUS = 100.0

# The ECAN installer is always staged in the operator account's home.  Keep
# this independent from the editable legacy work-directory field so a user
# cannot accidentally upload a system package into a motion subdirectory.
ECAN_REMOTE_UPLOAD_DIR = "/home/user"


def _ecan_sync_summary(result: dict[str, str]) -> str:
    package_state = {
        "reused": "DEB哈希一致，已复用",
        "uploaded": "DEB缺失，已上传并校验",
        "updated": "DEB哈希变化，已更新并校验",
    }.get(result.get("package", ""), "DEB状态未知")
    if result.get("status") == "installed_now":
        runtime_state = "ECAN缺失/损坏，已执行安装并校验libecanmaster.so"
    else:
        runtime_state = "ECAN及libecanmaster.so已存在，未重复安装"
    return f"{package_state}；{runtime_state}"

# M20S baseline supplied for the vendor package.  These are global package
# gains, not a CA9B/CA9C identity or a per-joint mapping.
M20S_VENDOR_DEFAULT_KP = 80.0
M20S_VENDOR_DEFAULT_KD = 4.0
M20S_VENDOR_DEFAULT_DURATION_SECONDS = 180.0
DEVICE_MODELS = (DEVICE_MODEL_CD1, DEVICE_MODEL_M20S)

# Field notes from the independently verified /home/user/mxx/5 package.
# Both models use the same 16-switch protocol; these are M20S tuning defaults,
# kept separate from the current CD1/7 INI and never silently copied between
# profiles.

_LIMIT_CONTACT_RE = re.compile(
    r"^LIMIT_CONTACT leg=(\d+) joint=(\d+) hit=(\d+)(?:\s|$)"
)
_LIMIT_RETURN_RE = re.compile(
    r"^LIMIT_SCAN_RETURN leg=(\d+) joint=(\d+) hits=(\d+)(?:\s|$)"
)
_LIMIT_COMPLETE_RE = re.compile(
    r"^LIMIT_SCAN_COMPLETE leg=(\d+) joint=(\d+)(?:\s|$)"
)


class WorkerSignals(QObject):
    result = pyqtSignal(object)
    error = pyqtSignal(object)
    finished = pyqtSignal()


class TimedRunSignals(QObject):
    """Marshal the authoritative timer's worker-thread expiry into Qt."""

    expired = pyqtSignal(object)


class Worker(QRunnable):
    def __init__(self, fn: Callable[[], Any]):
        super().__init__()
        self.fn = fn
        self.signals = WorkerSignals()

    @pyqtSlot()
    def run(self) -> None:
        try:
            self.signals.result.emit(self.fn())
        except Exception as exc:  # surfaced to the GUI with its original type
            traceback_text = traceback.format_exc()
            # Preserve the historical convenience attribute when the
            # exception supports it, but never let an unusual exception with
            # restricted ``__setattr__`` suppress the original failure.
            try:
                exc.__traceback_text__ = traceback_text  # type: ignore[attr-defined]
            except Exception:
                pass
            log_runtime_event(
                "worker.exception",
                exception_type=exc.__class__.__name__,
                message=str(exc),
                traceback=traceback_text,
            )
            self.signals.error.emit(exc)
        finally:
            self.signals.finished.emit()


class TemperatureMonitorWorker:
    """Run telemetry in Python and let the GUI timer drain a lossless queue.

    Avoiding Qt cross-thread signals is intentional: the field computer's
    Python 3.13 + legacy PyQt5 5.15.2 combination can terminate inside
    Qt5Core while delivering a high-rate ``pyqtSignal(object)``.  The SSH
    stream remains outside the GUI thread and the GUI still updates at 5 Hz.
    """

    def __init__(self, client: JointFeedbackStreamClient):
        self.client = client
        # The GUI normally drains this every 200 ms. Never overwrite a formal
        # temperature/angle sample merely because the UI was temporarily busy.
        self._events: deque[tuple[str, object]] = deque()
        self._event_lock = threading.Lock()
        self._thread = threading.Thread(
            target=self._run,
            name="cd1-temperature-monitor",
            daemon=True,
        )

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self.client.stop()

    def drain(self) -> list[tuple[str, object]]:
        with self._event_lock:
            events = list(self._events)
            self._events.clear()
        return events

    def _emit(self, kind: str, value: object) -> None:
        with self._event_lock:
            self._events.append((kind, value))

    def _run(self) -> None:
        try:
            self.client.run(
                lambda value: self._emit("snapshot", value),
                lambda value: self._emit("state", value),
                lambda value: self._emit("error", value),
            )
        except Exception as exc:
            log_runtime_event(
                "temperature_worker.exception",
                exception_type=exc.__class__.__name__,
                message=str(exc),
                traceback=traceback.format_exc(),
            )
            self._emit("error", exc)
        finally:
            self._emit("finished", None)


def _refresh_style(widget: QWidget) -> None:
    widget.style().unpolish(widget)
    widget.style().polish(widget)
    widget.update()


class TemperatureAlarmDialog(QDialog):
    """Edit the PC-side alarm threshold without touching robot parameters."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("高温报警设置")
        self.setModal(True)
        self.setMinimumWidth(460)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.setSpacing(14)

        title = QLabel("32路温度报警")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        hint = QLabel(
            "实时检查16个关节的电机温度和驱动器温度。任一温度达到或超过阈值时，"
            "对应关节变黄，主界面报警按钮变红。"
        )
        hint.setProperty("muted", True)
        hint.setWordWrap(True)
        layout.addWidget(hint)

        threshold_row = QHBoxLayout()
        threshold_row.addWidget(QLabel("报警温度"))
        threshold_row.addStretch(1)
        self.threshold_spin = QSpinBox()
        self.threshold_spin.setRange(
            int(TEMPERATURE_ALARM_MINIMUM_CELSIUS),
            int(TEMPERATURE_ALARM_MAXIMUM_CELSIUS),
        )
        self.threshold_spin.setSuffix(" °C")
        self.threshold_spin.setValue(int(TEMPERATURE_ALARM_DEFAULT_CELSIUS))
        threshold_row.addWidget(self.threshold_spin)
        layout.addLayout(threshold_row)

        self.auto_stop_check = QCheckBox("达到或超过报警温度时直接停止测试")
        self.auto_stop_check.setChecked(True)
        self.auto_stop_check.setToolTip(
            "勾选后，高温报警会调用与“停止测试”按钮相同的Ctrl+C停止入口。"
        )
        layout.addWidget(self.auto_stop_check)

        notice = QLabel(
            "自动停止属于软件保护，不替代现场实体急停；温度恢复后不会自动重新启动测试。"
        )
        notice.setObjectName("WarningBox")
        notice.setWordWrap(True)
        layout.addWidget(notice)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Save | QDialogButtonBox.Cancel
        )
        buttons.button(QDialogButtonBox.Save).setText("保存")
        buttons.button(QDialogButtonBox.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def restore(self, threshold_celsius: float, auto_stop: bool) -> None:
        self.threshold_spin.setValue(int(round(threshold_celsius)))
        self.auto_stop_check.setChecked(bool(auto_stop))

    def values(self) -> tuple[float, bool]:
        return float(self.threshold_spin.value()), self.auto_stop_check.isChecked()


class JointHardFuseDialog(QDialog):
    """Edit the non-persistent per-connection hard-fuse set."""

    def __init__(
        self,
        fused_joints: set[tuple[int, int]],
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("关节硬熔断（仅本次连接）")
        self.setModal(True)
        self.setMinimumWidth(760)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.setSpacing(14)

        title = QLabel("16关节临时硬熔断")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)

        hint = QLabel(
            "默认16个关节全部可用。点亮红色按钮后，该关节在本次连接中强制使用"
            "零增益、零力矩、被动控制状态；断联后自动恢复全部可用。"
        )
        hint.setProperty("muted", True)
        hint.setWordWrap(True)
        layout.addWidget(hint)

        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(8)
        for column, text in enumerate(
            (joint_short_name(joint) for joint in range(1, 5)), 1
        ):
            label = QLabel(text)
            label.setAlignment(Qt.AlignCenter)
            label.setProperty("muted", True)
            grid.addWidget(label, 0, column)

        self.joint_buttons: dict[tuple[int, int], QToolButton] = {}
        for leg in range(1, 5):
            leg_label = QLabel(leg_short_name(leg))
            leg_label.setAlignment(Qt.AlignCenter)
            grid.addWidget(leg_label, leg, 0)
            for joint in range(1, 5):
                button = QToolButton()
                button.setObjectName("HardFuseButton")
                button.setCheckable(True)
                button.setChecked((leg, joint) in fused_joints)
                button.setMinimumHeight(52)
                button.toggled.connect(
                    lambda _checked, current=button, axis=(leg, joint):
                    self._refresh_button(current, axis)
                )
                self.joint_buttons[(leg, joint)] = button
                self._refresh_button(button, (leg, joint))
                grid.addWidget(button, leg, joint)
        layout.addLayout(grid)

        restore_all = QPushButton("全部恢复可用")
        restore_all.clicked.connect(self._restore_all)
        layout.addWidget(restore_all)

        notice = QLabel(
            "硬熔断优先于腿/关节勾选。温度和角度反馈仍保持只读采集，不会被屏蔽。"
        )
        notice.setObjectName("WarningBox")
        notice.setWordWrap(True)
        layout.addWidget(notice)

        buttons = QDialogButtonBox(
            QDialogButtonBox.Ok | QDialogButtonBox.Cancel
        )
        buttons.button(QDialogButtonBox.Ok).setText("应用到本次连接")
        buttons.button(QDialogButtonBox.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    @staticmethod
    def _refresh_button(
        button: QToolButton,
        axis: tuple[int, int],
    ) -> None:
        leg, joint = axis
        button.setText(
            f"{compact_axis_display_name(leg, joint)}\n"
            + ("硬熔断" if button.isChecked() else "可用")
        )
        button.setToolTip(
            f"{axis_display_name(leg, joint)}：本次连接强制零增益、零力矩、被动控制"
            if button.isChecked()
            else f"{axis_display_name(leg, joint)}：当前可由普通腿/关节选择启用"
        )

    def _restore_all(self) -> None:
        for button in self.joint_buttons.values():
            button.setChecked(False)

    def fused_joints(self) -> set[tuple[int, int]]:
        return {
            axis
            for axis, button in self.joint_buttons.items()
            if button.isChecked()
        }


class StatusPill(QFrame):
    def __init__(self) -> None:
        super().__init__()
        self.setObjectName("StatusPill")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(12, 7, 12, 7)
        layout.setSpacing(8)
        self.dot = QLabel()
        self.dot.setObjectName("StatusDot")
        self.text = QLabel("未连接")
        layout.addWidget(self.dot)
        layout.addWidget(self.text)
        self.set_state("idle", "未连接")

    def set_state(self, state: str, text: str) -> None:
        self.dot.setProperty("state", state)
        self.text.setText(text)
        _refresh_style(self.dot)


class CheckRow(QFrame):
    def __init__(self, name: str) -> None:
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 2, 0, 2)
        layout.setSpacing(9)
        self.badge = QLabel("·")
        self.badge.setObjectName("CheckBadge")
        self.badge.setAlignment(Qt.AlignCenter)
        self.name = QLabel(name)
        self.detail = QLabel("等待检测")
        self.detail.setProperty("muted", True)
        self.detail.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.detail.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.badge)
        layout.addWidget(self.name)
        layout.addStretch(1)
        layout.addWidget(self.detail, 1)

    def reset(self) -> None:
        self.badge.setText("·")
        self.badge.setProperty("state", "")
        self.detail.setText("等待检测")
        self.detail.setToolTip("")
        _refresh_style(self.badge)

    def set_result(self, ok: bool, detail: str) -> None:
        self.badge.setText("✓" if ok else "!")
        self.badge.setProperty("state", "ok" if ok else "error")
        one_line = " ".join(detail.split())
        self.detail.setText(one_line[:34] + ("…" if len(one_line) > 34 else ""))
        self.detail.setToolTip(detail)
        _refresh_style(self.badge)


class MotionParameterDialog(QDialog):
    """Keep tuning controls available without crowding the main operation card."""

    PRESETS = {
        "慢速检查（推荐）": {
            "kp": M20S_VENDOR_DEFAULT_KP,
            "kd": M20S_VENDOR_DEFAULT_KD,
            "kp1": 0.0,
            "kd1": 0.0,
            "swing_freq": 0.50,
            "motion_amplitude": 0.250,
            "wheel_amplitude": 0.004,
            "motion_seconds": M20S_VENDOR_DEFAULT_DURATION_SECONDS,
            "cycle_count": 1,
            "wheel_speed": 0.10,
            "torque_limit": 3.0,
            "wheel_torque_limit": 2.0,
            "limit_speed": 0.03,
            "limit_acceleration": 0.010,
            "fatigue_segment_cycles": 10,
            "fatigue_pause_seconds": 5.0,
            "fatigue_maximum_hours": 8.0,
        },
        "标准摆动": {
            "kp": M20S_VENDOR_DEFAULT_KP,
            "kd": M20S_VENDOR_DEFAULT_KD,
            "kp1": 0.0,
            "kd1": 0.0,
            "swing_freq": 0.10,
            "motion_amplitude": 0.250,
            "wheel_amplitude": 0.008,
            "motion_seconds": M20S_VENDOR_DEFAULT_DURATION_SECONDS,
            "cycle_count": 1,
            "wheel_speed": 0.10,
            "torque_limit": 3.0,
            "wheel_torque_limit": 2.0,
            "limit_speed": 0.05,
            "limit_acceleration": 0.020,
            "fatigue_segment_cycles": 20,
            "fatigue_pause_seconds": 5.0,
            "fatigue_maximum_hours": 8.0,
        },
        "轮关节检查": {
            "kp": M20S_VENDOR_DEFAULT_KP,
            "kd": M20S_VENDOR_DEFAULT_KD,
            "kp1": 0.0,
            "kd1": 0.0,
            "swing_freq": 0.10,
            "motion_amplitude": 0.250,
            "wheel_amplitude": 0.020,
            "motion_seconds": M20S_VENDOR_DEFAULT_DURATION_SECONDS,
            "cycle_count": 1,
            "wheel_speed": 0.10,
            "torque_limit": 3.0,
            "wheel_torque_limit": 2.0,
            "limit_speed": 0.03,
            "limit_acceleration": 0.010,
            "fatigue_segment_cycles": 20,
            "fatigue_pause_seconds": 5.0,
            "fatigue_maximum_hours": 8.0,
        },
    }

    def __init__(
        self,
        parent: QWidget | None = None,
        package_defaults: dict[str, float] | None = None,
    ) -> None:
        super().__init__(parent)
        self.package_defaults = dict(package_defaults or MXX5_DEFAULT_PARAMETERS)
        self.profile_defaults = {
            DEVICE_MODEL_CD1: dict(self.package_defaults),
            DEVICE_MODEL_M20S: dict(M20S_PARAMETER_DEFAULTS),
        }
        self._profile_widgets: dict[str, dict[str, QDoubleSpinBox]] = {}
        self.setWindowTitle("CD1 / M20S 独立关节运行参数")
        self.setModal(True)
        self.setMinimumWidth(760)
        available_screen = QApplication.primaryScreen()
        if available_screen is not None:
            self.setMaximumHeight(
                max(560, available_screen.availableGeometry().height() - 36)
            )
        self.resize(780, 720)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.setSpacing(14)

        title = QLabel("四类关节 Kp/Kd、频率与摆动角度")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)
        hint = QLabel(
            "CD1与M20S使用独立参数档案；每类关节参数在四条腿之间共享。"
            "当前标签决定下一次连接和运行的设备模式，每次运行只修改临时副本。"
        )
        hint.setProperty("muted", True)
        hint.setWordWrap(True)
        layout.addWidget(hint)

        preset_row = QHBoxLayout()
        self.preset_combo = QComboBox()
        for name in self.PRESETS:
            self.preset_combo.addItem(name)
        self.preset_button = QPushButton("应用动作模板")
        self.preset_button.clicked.connect(self._apply_selected_preset)
        preset_row.addWidget(QLabel("动作模板"))
        preset_row.addWidget(self.preset_combo, 1)
        preset_row.addWidget(self.preset_button)
        # Legacy presets belong to the old controller route and are retained
        # only for settings compatibility; they are not shown for mxx/5.

        self.model_tabs = QTabWidget()
        self.model_tabs.setObjectName("DeviceModelTabs")
        self.model_tabs.setStyleSheet(
            "QTabWidget#DeviceModelTabs::pane {"
            " border: 1px solid #2A3D59; background: #101827; }"
            "QTabWidget#DeviceModelTabs QTabBar::tab {"
            " color: #CAD8EA; background: #17263B;"
            " border: 1px solid #2A3D59; border-bottom: none;"
            " padding: 8px 16px; }"
            "QTabWidget#DeviceModelTabs QTabBar::tab:selected {"
            " color: #FFFFFF; background: #24517D; font-weight: 700; }"
            "QTabWidget#DeviceModelTabs QWidget#DeviceModelPage {"
            " background: #101827; color: #DCE7F7; }"
        )
        for model in DEVICE_MODELS:
            self.model_tabs.addTab(
                self._build_model_parameter_page(
                    model, self.profile_defaults[model]
                ),
                f"{model}模式",
            )
        self.model_tabs.currentChanged.connect(self._model_tab_changed)
        layout.addWidget(self.model_tabs)
        self._model_tab_changed(0)

        legacy_safety_label = QLabel("旧路线保护参数（新版 mxx/5 运行不下发）")
        legacy_safety_label.setVisible(False)
        layout.addWidget(legacy_safety_label)
        safety_grid = QGridLayout()
        safety_grid.setHorizontalSpacing(12)
        safety_grid.setVerticalSpacing(10)
        self.amplitude_spin = self._spin(0.250, 0.005, 3, 0.005, 1.50)
        self.wheel_amplitude_spin = self._spin(0.004, 0.001, 3, 0.001, 0.20)
        self.motion_seconds_spin = self._spin(
            M20S_VENDOR_DEFAULT_DURATION_SECONDS, 1.0, 1, 10.0, 300.0
        )
        self.cycle_count_spin = QSpinBox()
        # Match the PC-side fatigue contract.  The independent maximum-hours
        # estimate still rejects an oversized plan, while low-speed J4 tests
        # can now express several hours without being capped at 1000 cycles.
        self.cycle_count_spin.setRange(1, 200_000)
        self.cycle_count_spin.setValue(1)
        self.wheel_speed_spin = self._spin(0.05, 0.01, 2, 0.01, 0.25)
        self.limit_speed_spin = self._spin(0.05, 0.01, 2, 0.01, 0.25)
        self.limit_acceleration_spin = self._spin(
            0.020, 0.005, 3, 0.001, 0.20
        )
        self.torque_limit_spin = self._spin(3.00, 0.10, 2, 0.05, 20.0)
        self.wheel_torque_limit_spin = self._spin(2.00, 0.10, 2, 0.05, 20.0)
        self.velocity_limit_spin = self._spin(0.03, 0.01, 2, 0.01, 0.10)
        self.temperature_limit_spin = self._spin(65.0, 1.0, 1, 45.0, 75.0)
        self.position_margin_spin = self._spin(0.030, 0.005, 3, 0.005, 0.10)
        self.feedback_timeout_spin = self._spin(1.5, 0.5, 1, 0.3, 2.0)
        self.contact_samples_spin = QSpinBox()
        self.contact_samples_spin.setRange(2, 10)
        self.contact_samples_spin.setValue(3)
        self.segment_cycles_spin = QSpinBox()
        self.segment_cycles_spin.setRange(1, 500)
        self.segment_cycles_spin.setValue(20)
        self.segment_pause_spin = self._spin(5.0, 1.0, 1, 0.0, 600.0)
        self.maximum_hours_spin = self._spin(8.0, 0.5, 1, 0.1, 24.0)
        safety_fields = (
            ("侧摆/髋/膝关节最大半行程（rad）", self.amplitude_spin, 0, 0),
            ("侧摆/髋/膝关节接近速度（rad/s）", self.limit_speed_spin, 0, 1),
            ("侧摆/髋/膝关节加速度（rad/s²）", self.limit_acceleration_spin, 0, 2),
            ("腿关节接触扭矩（N·m）", self.torque_limit_spin, 1, 0),
            ("轮关节接触扭矩（N·m）", self.wheel_torque_limit_spin, 1, 1),
            ("连续确认帧数", self.contact_samples_spin, 1, 2),
            ("停滞速度阈值（rad/s）", self.velocity_limit_spin, 2, 0),
            ("接触退让距离（rad）", self.position_margin_spin, 2, 1),
            ("反馈超时（s）", self.feedback_timeout_spin, 2, 2),
            ("温度上限（°C）", self.temperature_limit_spin, 3, 0),
            ("旧路线单循环时长（厂家摆腿忽略）", self.motion_seconds_spin, 3, 1),
            ("轮关节共同目标速度（rad/s）", self.wheel_speed_spin, 3, 2),
            ("总循环次数", self.cycle_count_spin, 4, 0),
            ("每段循环数", self.segment_cycles_spin, 4, 1),
            ("段间暂停（s）", self.segment_pause_spin, 4, 2),
            ("总时长硬上限（h）", self.maximum_hours_spin, 5, 0),
        )
        for label_text, widget, row, column in safety_fields:
            field = QVBoxLayout()
            field.setSpacing(4)
            field.addWidget(QLabel(label_text))
            field.addWidget(widget)
            safety_grid.addLayout(field, row, column)
        # Keep these widgets alive for old saved settings/tests, but do not
        # display the unrelated legacy route controls in the new tuning page.

        self.safety_notice = QLabel(
            "保存后，参数只保存在电脑，并写入本次运行的临时 INI；/home/user/7 下的源 INI"
            "不会被修改。四类关节依次为侧摆关节、髋关节、膝关节和轮关节；"
            "停止只向启动程序的同一PTY发送真实Ctrl+C字符0x03。"
        )
        self.safety_notice.setObjectName("WarningBox")
        self.safety_notice.setWordWrap(True)
        layout.addWidget(self.safety_notice)

        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        reset_button = buttons.addButton("恢复当前模式默认值", QDialogButtonBox.ResetRole)
        reset_button.clicked.connect(self._restore_package_defaults)
        buttons.button(QDialogButtonBox.Save).setText("保存参数")
        buttons.button(QDialogButtonBox.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def _build_model_parameter_page(
        self, model: str, defaults: Mapping[str, float]
    ) -> QWidget:
        page = QWidget()
        page.setObjectName("DeviceModelPage")
        page_layout = QVBoxLayout(page)
        page_layout.setContentsMargins(12, 12, 12, 12)
        page_layout.setSpacing(10)
        description = QLabel(
            f"{model} 独立参数；切换标签不会复制另一型号的值。"
        )
        description.setProperty("muted", True)
        page_layout.addWidget(description)

        widgets: dict[str, QDoubleSpinBox] = {}
        # Compatibility keys are still written to the same temporary INI and
        # therefore belong to the selected model even though they are hidden.
        for name, maximum in (
            ("kp", 2000.0), ("kd", 500.0),
            ("kp1", 2000.0), ("kd1", 500.0),
        ):
            widgets[name] = self._spin(
                defaults[name], 1.0, 1, 0.0, maximum
            )
        for name, maximum in (
            ("kp_hipx", 2000.0), ("kd_hipx", 500.0),
            ("kp_hipy", 2000.0), ("kd_hipy", 500.0),
            ("kp_knee", 2000.0), ("kd_knee", 500.0),
            ("kp_foot", 2000.0), ("kd_foot", 500.0),
        ):
            widgets[name] = self._spin(defaults[name], 1.0, 1, 0.0, maximum)
        widgets["swing_frequency"] = self._spin(
            defaults["swing_frequency"], 0.01, 2, 0.01, 5.0
        )
        vendor_grid = QGridLayout()
        vendor_grid.setHorizontalSpacing(12)
        vendor_grid.setVerticalSpacing(8)
        vendor_fields = (
            ("侧摆关节 Kp", "kp_hipx", 0, 0),
            ("侧摆关节 Kd", "kd_hipx", 0, 1),
            ("摆动频率（Hz）", "swing_frequency", 0, 2),
            ("髋关节 Kp", "kp_hipy", 1, 0),
            ("髋关节 Kd", "kd_hipy", 1, 1),
            ("膝关节 Kp", "kp_knee", 2, 0),
            ("膝关节 Kd", "kd_knee", 2, 1),
            ("轮关节 Kp", "kp_foot", 3, 0),
            ("轮关节 Kd", "kd_foot", 3, 1),
        )
        for label_text, name, row, column in vendor_fields:
            field = QVBoxLayout()
            field.setSpacing(4)
            field.addWidget(QLabel(label_text))
            field.addWidget(widgets[name])
            vendor_grid.addLayout(field, row, column)
        page_layout.addLayout(vendor_grid)

        page_layout.addWidget(QLabel("摆动轨迹（弧度）：范围 = 中心 ± 幅值"))
        trajectory_grid = QGridLayout()
        trajectory_grid.setHorizontalSpacing(12)
        trajectory_grid.setVerticalSpacing(8)
        for row in range(4):
            for prefix, minimum, maximum in (
                ("amplitude", 0.0, 6.3),
                ("offset", -12.6, 12.6),
                ("phase", -12.6, 12.6),
            ):
                name = f"{prefix}{row}"
                widgets[name] = self._spin(
                    defaults[name], 0.01, 3, minimum, maximum
                )
            labels = (
                (f"{joint_display_name(row + 1)}幅值", f"amplitude{row}"),
                (f"{joint_display_name(row + 1)}中心", f"offset{row}"),
                (f"{joint_display_name(row + 1)}相位", f"phase{row}"),
            )
            for column, (label_text, name) in enumerate(labels):
                field = QVBoxLayout()
                field.setSpacing(4)
                field.addWidget(QLabel(label_text))
                field.addWidget(widgets[name])
                trajectory_grid.addLayout(field, row, column)
        page_layout.addLayout(trajectory_grid)
        self._profile_widgets[model] = widgets
        return page

    def _model_tab_changed(self, index: int) -> None:
        model = DEVICE_MODELS[max(0, min(index, len(DEVICE_MODELS) - 1))]
        widgets = self._profile_widgets[model]
        for name in ("kp", "kd", "kp1", "kd1"):
            setattr(self, f"{name}_spin", widgets[name])
        for name in (
            "kp_hipx", "kd_hipx", "kp_hipy", "kd_hipy",
            "kp_knee", "kd_knee", "kp_foot", "kd_foot",
        ):
            setattr(self, f"{name}_spin", widgets[name])
        self.freq_spin = widgets["swing_frequency"]
        for index_value in range(4):
            for prefix in ("amplitude", "offset", "phase"):
                name = f"{prefix}{index_value}"
                setattr(self, f"{name}_spin", widgets[name])

    @property
    def current_model(self) -> str:
        return DEVICE_MODELS[self.model_tabs.currentIndex()]

    def set_current_model(self, model: str) -> None:
        normalized = str(model).strip().upper()
        if normalized not in DEVICE_MODELS:
            normalized = DEVICE_MODEL_CD1
        self.model_tabs.setCurrentIndex(DEVICE_MODELS.index(normalized))

    def set_model_switch_enabled(self, enabled: bool) -> None:
        # The parameter dialog itself is unavailable while a test is running,
        # so disabling its model tabs again from connection/busy state only
        # creates a dead UI (most visibly after connecting to Runtime7).
        # Keep CD1/M20S selection interactive whenever the dialog is open.
        self.model_tabs.tabBar().setEnabled(True)

    def runtime_values_for_model(self, model: str) -> dict[str, float]:
        if model not in DEVICE_MODELS:
            raise ValueError(f"不支持的设备模式：{model}")
        return {
            name: widget.value()
            for name, widget in self._profile_widgets[model].items()
        }

    def restore_model(self, model: str, values: Mapping[str, Any]) -> None:
        if model not in DEVICE_MODELS:
            raise ValueError(f"不支持的设备模式：{model}")
        for name, widget in self._profile_widgets[model].items():
            if name in values:
                widget.setValue(float(values[name]))

    def snapshot(self) -> dict[str, Any]:
        return {
            "current_model": self.current_model,
            "profiles": {
                model: self.runtime_values_for_model(model)
                for model in DEVICE_MODELS
            },
            "common": self.values(),
        }

    def restore_snapshot(self, snapshot: Mapping[str, Any]) -> None:
        profiles = dict(snapshot.get("profiles") or {})
        for model in DEVICE_MODELS:
            self.restore_model(model, dict(profiles.get(model) or {}))
        self.set_current_model(str(snapshot.get("current_model") or DEVICE_MODEL_CD1))
        self.restore(dict(snapshot.get("common") or self.values()))

    def _restore_package_defaults(self) -> None:
        values = self.values()
        values.update(self.profile_defaults[self.current_model])
        self.restore(values)

    def _apply_selected_preset(self) -> None:
        preset = self.PRESETS[self.preset_combo.currentText()]
        current = self.values()
        current.update(preset)
        self.restore(current)

    @staticmethod
    def _spin(
        value: float,
        step: float,
        decimals: int,
        minimum: float = 0.0,
        maximum: float = 5000.0,
    ) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(minimum, maximum)
        spin.setDecimals(decimals)
        spin.setSingleStep(step)
        spin.setValue(value)
        return spin

    def values(self) -> dict[str, Any]:
        result = {
            "device_model": self.current_model,
            "kp_hipx": self.kp_hipx_spin.value(),
            "kd_hipx": self.kd_hipx_spin.value(),
            "kp_hipy": self.kp_hipy_spin.value(),
            "kd_hipy": self.kd_hipy_spin.value(),
            "kp_knee": self.kp_knee_spin.value(),
            "kd_knee": self.kd_knee_spin.value(),
            "kp_foot": self.kp_foot_spin.value(),
            "kd_foot": self.kd_foot_spin.value(),
            "kp": self.kp_spin.value(),
            "kd": self.kd_spin.value(),
            "kp1": self.kp1_spin.value(),
            "kd1": self.kd1_spin.value(),
            "swing_freq": self.freq_spin.value(),
            "swing_frequency": self.freq_spin.value(),
            "motion_amplitude": self.amplitude_spin.value(),
            "wheel_amplitude": self.wheel_amplitude_spin.value(),
            "motion_seconds": self.motion_seconds_spin.value(),
            "cycle_count": self.cycle_count_spin.value(),
            "wheel_speed": self.wheel_speed_spin.value(),
            "limit_speed": self.limit_speed_spin.value(),
            "limit_acceleration": self.limit_acceleration_spin.value(),
            "wheel_position_servo_enabled": True,
            "torque_limit": self.torque_limit_spin.value(),
            "wheel_torque_limit": self.wheel_torque_limit_spin.value(),
            "velocity_limit": self.velocity_limit_spin.value(),
            "temperature_limit": self.temperature_limit_spin.value(),
            "position_margin": self.position_margin_spin.value(),
            "feedback_timeout": self.feedback_timeout_spin.value(),
            "contact_confirmation_samples": self.contact_samples_spin.value(),
            "fatigue_segment_cycles": self.segment_cycles_spin.value(),
            "fatigue_pause_seconds": self.segment_pause_spin.value(),
            "fatigue_maximum_hours": self.maximum_hours_spin.value(),
        }
        for index in range(4):
            result[f"amplitude{index}"] = getattr(
                self, f"amplitude{index}_spin"
            ).value()
            result[f"offset{index}"] = getattr(
                self, f"offset{index}_spin"
            ).value()
            result[f"phase{index}"] = getattr(
                self, f"phase{index}_spin"
            ).value()
        return result

    def accept(self) -> None:
        try:
            self.values()
        except ValueError as exc:
            QMessageBox.warning(
                self, "限位参数无效", humanize_runtime_text(str(exc))
            )
            return
        super().accept()

    def restore(self, values: dict[str, Any]) -> None:
        if "device_model" in values:
            self.set_current_model(str(values["device_model"]))
        for name in (
            "kp_hipx", "kd_hipx", "kp_hipy", "kd_hipy",
            "kp_knee", "kd_knee", "kp_foot", "kd_foot",
        ):
            getattr(self, f"{name}_spin").setValue(
                float(values.get(name, MXX5_DEFAULT_PARAMETERS[name]))
            )
        self.kp_spin.setValue(float(values.get("kp", 140.0)))
        self.kd_spin.setValue(float(values.get("kd", 40.0)))
        self.kp1_spin.setValue(float(values.get("kp1", 0.0)))
        self.kd1_spin.setValue(float(values.get("kd1", 0.0)))
        self.freq_spin.setValue(
            float(values.get("swing_frequency", values.get("swing_freq", 0.2)))
        )
        for index in range(4):
            for prefix in ("amplitude", "offset", "phase"):
                name = f"{prefix}{index}"
                getattr(self, f"{name}_spin").setValue(
                    float(values.get(name, MXX5_DEFAULT_PARAMETERS[name]))
                )
        self.amplitude_spin.setValue(float(values["motion_amplitude"]))
        self.wheel_amplitude_spin.setValue(float(values["wheel_amplitude"]))
        self.motion_seconds_spin.setValue(float(values["motion_seconds"]))
        self.cycle_count_spin.setValue(int(float(values.get("cycle_count", 1))))
        self.wheel_speed_spin.setValue(float(values.get("wheel_speed", 0.10)))
        self.limit_speed_spin.setValue(float(values.get("limit_speed", 0.05)))
        self.limit_acceleration_spin.setValue(
            float(values.get("limit_acceleration", 0.020))
        )
        self.torque_limit_spin.setValue(float(values["torque_limit"]))
        self.wheel_torque_limit_spin.setValue(float(values["wheel_torque_limit"]))
        self.velocity_limit_spin.setValue(float(values["velocity_limit"]))
        self.temperature_limit_spin.setValue(float(values["temperature_limit"]))
        self.position_margin_spin.setValue(float(values["position_margin"]))
        self.feedback_timeout_spin.setValue(float(values["feedback_timeout"]))
        self.contact_samples_spin.setValue(
            int(float(values.get("contact_confirmation_samples", 3)))
        )
        self.segment_cycles_spin.setValue(
            int(float(values.get("fatigue_segment_cycles", 20)))
        )
        self.segment_pause_spin.setValue(
            float(values.get("fatigue_pause_seconds", 5.0))
        )
        self.maximum_hours_spin.setValue(
            float(values.get("fatigue_maximum_hours", 8.0))
        )


class MainWindow(QMainWindow):
    def __init__(
        self,
        archive_path: Path,
        data_dir: Path,
        runtime_package_dir: Path | None = None,
        connection_settings_path: Path | None = None,
        sdk_program_path: Path | None = None,
        direct_base_source_path: Path | None = None,
        direct_cycle_source_path: Path | None = None,
        factory_isolator_source_path: Path | None = None,
        factory_binary_path: Path | None = None,
        factory_config_path: Path | None = None,
        temperature_tap_source_path: Path | None = None,
        process_temperature_source_path: Path | None = None,
        settings: QSettings | None = None,
        ecan_package_path: Path | None = None,
        connection_host_override: str = "",
        remote_dir_override: str = "",
        application_directory: Path | None = None,
    ):
        super().__init__()
        self.archive_path = archive_path
        self.runtime_package_dir = Path(
            runtime_package_dir
            if runtime_package_dir is not None
            else archive_path.parent.parent.parent / "7"
        )
        self.runtime_package: RuntimePackage | None = None
        self.runtime_package_error = ""
        try:
            self.runtime_package = inspect_runtime_package(self.runtime_package_dir)
            self.runtime_defaults = dict(self.runtime_package.parameter_defaults)
        except RuntimePackageError as exc:
            self.runtime_defaults = dict(FALLBACK_PARAMETERS)
            self.runtime_package_error = str(exc)
        self.ecan_package_path = ecan_package_path
        self.connection_host_override = connection_host_override.strip()
        self.remote_dir_override = remote_dir_override.strip()
        self.sdk_program_path = sdk_program_path or archive_path.parent.parent / "payload" / "cd1_joint_motion_test.txt"
        payload_dir = archive_path.parent.parent / "payload"
        self.direct_base_source_path = (
            direct_base_source_path or payload_dir / "cd1_direct_controller.cpp"
        )
        self.direct_cycle_source_path = (
            direct_cycle_source_path or payload_dir / "cd1_cycle_controller.cpp"
        )
        self.factory_isolator_source_path = (
            factory_isolator_source_path
            or payload_dir / "cd1_factory_joint_isolator.cpp"
        )
        # None deliberately means "extract the unmodified vendor binary and
        # INI from the verified archive".  Skipping its five-second startup
        # loop also skips hardware ownership settling on the live CD1.
        self.factory_binary_path = factory_binary_path
        self.factory_config_path = factory_config_path
        self.process_temperature_source_path = (
            process_temperature_source_path
            or payload_dir / "cd1_process_memory_temperature.py"
        )
        self.robot = RobotConnection(
            data_dir / "known_hosts",
            command_snapshot_source_path=(
                payload_dir / "cd1_raw_command_snapshot.py"
            ),
            temperature_tap_source_path=(
                temperature_tap_source_path
                or payload_dir / "cd1_temperature_tap.cpp"
            ),
        )
        # Installing code capability does not grant motion authority.  Every
        # start still needs a fresh profile whose selected route explicitly
        # verifies fatigue plus the requested body/wheel operation.
        self.robot.install_reference_runtime_adapter(
            ExistingFactoryReferenceAdapter()
        )
        self.thread_pool = QThreadPool.globalInstance()
        self.settings = settings or QSettings()
        self.busy_count = 0
        self._stop_in_progress = False
        self.preflight_ok = False
        self.deployed = False
        self.compatibility_profile: CompatibilityProfile | None = None
        self.pc_network_profile = PcNetworkProfile(
            "unverified", detail="尚未执行电脑网卡只读检测"
        )
        self.log_sequence = 0
        self.data_dir = data_dir
        self.application_directory = Path(application_directory or data_dir)
        self._motion_log_path: Path | None = None
        self._motion_log_lock = threading.RLock()
        stored_temperature_log_dir = self.settings.value(
            TEMPERATURE_LOG_DIRECTORY_SETTING,
            "",
            type=str,
        )
        (
            self.temperature_log_dir,
            self._temperature_log_directory_ready,
            self._temperature_log_directory_error,
        ) = initial_temperature_log_directory(
            stored_temperature_log_dir,
            self.application_directory,
            self.data_dir,
        )
        if self._temperature_log_directory_ready:
            migration_sources = (
                stored_temperature_log_dir,
                self.application_directory,
                LEGACY_DEFAULT_TEMPERATURE_LOG_DIRECTORY,
                self.data_dir / TEMPERATURE_LOG_SUBDIRECTORY_NAME,
            )
            seen_sources: set[Path] = set()
            for source in migration_sources:
                source_text = str(source or "").strip().strip('"')
                if not source_text:
                    continue
                source_path = Path(source_text).resolve()
                if source_path in seen_sources:
                    continue
                seen_sources.add(source_path)
                try:
                    migrate_temperature_logs(
                        source_path,
                        self.temperature_log_dir,
                    )
                except OSError:
                    # A migration failure must never prevent new logs from
                    # being written.  The verified source remains untouched.
                    pass
            self.settings.setValue(
                TEMPERATURE_LOG_DIRECTORY_SETTING,
                str(self.temperature_log_dir),
            )
            self.settings.sync()
        self._temperature_session_log = TemperatureSessionLog(
            self.temperature_log_dir,
            log_interval_seconds=TEMPERATURE_LOG_INTERVAL_SECONDS,
        )
        try:
            stored_temperature_warning = float(
                self.settings.value(
                    TEMPERATURE_ALARM_THRESHOLD_SETTING,
                    TEMPERATURE_ALARM_DEFAULT_CELSIUS,
                    type=float,
                )
            )
        except (TypeError, ValueError):
            stored_temperature_warning = TEMPERATURE_ALARM_DEFAULT_CELSIUS
        self.temperature_warning_celsius = max(
            TEMPERATURE_ALARM_MINIMUM_CELSIUS,
            min(TEMPERATURE_ALARM_MAXIMUM_CELSIUS, stored_temperature_warning),
        )
        self.temperature_alarm_auto_stop = self.settings.value(
            TEMPERATURE_ALARM_AUTO_STOP_SETTING,
            True,
            type=bool,
        )
        self._temperature_alarm_active = False
        self._temperature_alarm_max_celsius: float | None = None
        self._temperature_alarm_stop_requested = False
        self._temperature_alarm_run_failure_recorded = False
        self._temperature_monitor_enabled = False
        self._temperature_worker: TemperatureMonitorWorker | None = None
        self._temperature_pending_remote_ownership: dict[str, object] | None = None
        self._temperature_monitor_restart_pending = False
        self._temperature_last_error = ""
        self._temperature_error_count = 0
        self._temperature_history_error_reported = False
        self._temperature_tracker = JointSessionTracker()
        self._temperature_telemetry_sequence = 0
        self._temperature_monitor_started_monotonic = 0.0
        self._temperature_last_sample_monotonic = 0.0
        self._temperature_feedback_restore_in_progress = False
        self._temperature_last_restore_attempt_monotonic = 0.0
        self._temperature_previous_robot_running = False
        self.check_rows: list[CheckRow] = []
        self.leg_buttons: list[QToolButton] = []
        self.joint_buttons: list[QToolButton] = []
        # This set is deliberately session-only.  It is never loaded from or
        # written to QSettings and is cleared at every connection boundary.
        self._hard_fused_joints: set[tuple[int, int]] = set()
        self._last_robot_connected = False
        # The countdown is a reusable session configuration.  ``None`` means
        # unlimited operation; a positive value is reused for every later run
        # until the operator adopts another editor value.  Nothing here is
        # written to QSettings, so a new application session starts unlimited.
        self._countdown_adopted_seconds: int | None = None
        self._countdown_editor_update = False
        self._timed_run_active = False
        self._deadline_timer = AbsoluteDeadlineTimer()
        self._timed_run_signals = TimedRunSignals(self)
        self._timed_run_signals.expired.connect(self._timed_run_deadline_reached)
        self._timed_run_awake_guard = TimedRunAwakeGuard()
        self._timed_run_started_at: datetime | None = None
        self._timed_run_stop_reason = ""
        self._timed_run_stop_requested_ns: int | None = None
        self._timed_run_disconnect_after_stop = False
        self._timed_run_session: TimedRunStabilitySession | None = None
        self._timed_run_temperature_log: TemperatureSessionLog | None = None
        self._timed_run_report: dict[str, Any] | None = None
        self._timed_run_previous_robot_running = False
        self._timed_run_feedback_next_due_ns: int | None = None
        self._timed_run_last_feedback_identity: tuple[Any, ...] | None = None
        self._timed_run_metadata: dict[str, Any] = {}
        self._inspection_active = False
        self._inspection_mode = ""
        self._inspection_phases: tuple[QuickCheckPhase, ...] = ()
        self._inspection_session: OneClickInspectionSession | None = None
        self._inspection_sequence: InspectionSequenceSupervisor | None = None
        self._inspection_temperature_log: TemperatureSessionLog | None = None
        self._inspection_feedback_next_due_ns: int | None = None
        self._inspection_last_feedback_identity: tuple[Any, ...] | None = None
        self._inspection_last_remote_phase_index = 0
        self._inspection_previous_robot_running = False
        self._inspection_generation = 0
        self._inspection_cancel_event = threading.Event()
        self._inspection_cancel_reason = ""
        self._inspection_launch_in_progress = False
        self._inspection_waiting_for_connection = False
        self._inspection_report: dict[str, Any] | None = None
        self._inspection_stop_requested_ns: int | None = None
        self._inspection_high_temperature_recorded = False
        self._updating_motion_selection = False
        self._fixture_selection_signature: (
            tuple[tuple[int, ...], tuple[int, ...]] | None
        ) = None
        self._fixture_acknowledged_signature: (
            tuple[str, tuple[int, ...], tuple[int, ...]] | None
        ) = None
        self.setWindowTitle("CD1 Runtime7 · 关节测试控制台")
        self.setMinimumSize(1200, 760)
        self.resize(1440, 900)
        # Build the single parameter editor before the connection card. Its
        # entry button now lives in that card, while the motion card only
        # consumes the same widgets/values.
        self.parameter_dialog = MotionParameterDialog(
            self, package_defaults=self.runtime_defaults
        )
        self.run_count_spin = self.parameter_dialog.cycle_count_spin
        self.wheel_speed_control_spin = self.parameter_dialog.wheel_speed_spin
        self.parameter_button = QPushButton("参数设置…")
        self.parameter_button.setMinimumHeight(38)
        self.parameter_button.setToolTip(
            "选择CD1或M20S模式，并设置四类关节Kp/Kd、频率、幅值、中心和相位"
        )
        self.parameter_button.clicked.connect(self._open_motion_parameters)
        self._build_ui()
        self._load_settings()
        self._load_connection_defaults(connection_settings_path)
        self._load_archive_info()

        self.poll_timer = QTimer(self)
        self.poll_timer.timeout.connect(self._poll_state)
        # Runtime7's receive-only preload publishes at 5 Hz. Polling at
        # 100 ms avoids coalescing two real telemetry samples into one GUI
        # update while keeping all SSH work outside the main thread.
        self.poll_timer.start(100)
        self.countdown_display_timer = QTimer(self)
        self.countdown_display_timer.setInterval(200)
        self.countdown_display_timer.timeout.connect(
            self._refresh_active_countdown_display
        )
        self._update_controls()

    def _build_ui(self) -> None:
        root = QWidget()
        root.setObjectName("Root")
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(26, 20, 26, 24)
        outer.setSpacing(14)

        header = QHBoxLayout()
        title_box = QVBoxLayout()
        title_box.setSpacing(2)
        self.title_label = QLabel("CD1 关节测试工具")
        self.title_label.setObjectName("Title")
        title_box.addWidget(self.title_label)
        self.payload_label = QLabel("Runtime7 · 正在校验电脑CD1\\7")
        self.payload_label.setObjectName("Subtitle")
        title_box.addWidget(self.payload_label)
        header.addLayout(title_box)
        header.addStretch(1)
        safety = QLabel("现场调参  ·  架空并保持实体急停就绪")
        safety.setObjectName("WarningBox")
        header.addWidget(safety)
        self.status_pill = StatusPill()
        header.addWidget(self.status_pill)
        outer.addLayout(header)

        body = QHBoxLayout()
        body.setSpacing(14)
        outer.addLayout(body, 1)

        left_layout = QVBoxLayout()
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(14)
        left_layout.addWidget(self._build_connection_card())
        self.preflight_card = self._build_preflight_card()
        self.preflight_card.setVisible(False)
        left_layout.addWidget(self.preflight_card)
        left_layout.addStretch(1)
        left_holder = QWidget()
        left_holder.setLayout(left_layout)
        left_holder.setMinimumWidth(390)
        left_holder.setMaximumWidth(460)
        body.addWidget(left_holder)

        middle = QVBoxLayout()
        middle.setSpacing(14)
        middle.addWidget(self._build_parameter_card())
        middle.addWidget(self._build_joint_hard_fuse_card())
        middle.addStretch(1)
        middle_holder = QWidget()
        middle_holder.setLayout(middle)
        middle_holder.setMinimumWidth(380)
        middle_holder.setMaximumWidth(450)
        body.addWidget(middle_holder)

        right = QVBoxLayout()
        right.setSpacing(14)
        right.addWidget(self._build_control_card())
        self.temperature_card = self._build_temperature_card()
        self.temperature_card.setVisible(TEMPERATURE_MONITORING_ENABLED)
        right.addWidget(self.temperature_card)
        right.addWidget(self._build_log_card(), 1)
        right_holder = QWidget()
        right_holder.setLayout(right)
        right_holder.setMinimumWidth(450)
        body.addWidget(right_holder, 1)

    def _card(self, title: str, hint: str = "") -> tuple[QFrame, QVBoxLayout]:
        card = QFrame()
        card.setObjectName("Card")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(20, 18, 20, 20)
        layout.setSpacing(12)
        title_label = QLabel(title)
        title_label.setObjectName("SectionTitle")
        layout.addWidget(title_label)
        if hint:
            hint_label = QLabel(hint)
            hint_label.setObjectName("CardHint")
            hint_label.setWordWrap(True)
            layout.addWidget(hint_label)
        return card, layout

    @staticmethod
    def _field_label(text: str) -> QLabel:
        label = QLabel(text)
        label.setProperty("muted", True)
        return label

    def _build_connection_card(self) -> QFrame:
        card, layout = self._card(
            "01  连接与权限",
            "连接成功后记住全部连接参数；下次启动优先使用上次成功配置。",
        )
        self.connection_source_label = QLabel("连接配置：手动输入")
        self.connection_source_label.setProperty("muted", True)
        layout.addWidget(self.connection_source_label)
        self.compatibility_label = QLabel("运行包：尚未连接；等待校验 /home/user/7")
        self.compatibility_label.setProperty("muted", True)
        self.compatibility_label.setWordWrap(True)
        layout.addWidget(self.compatibility_label)
        host_row = QHBoxLayout()
        host_col = QVBoxLayout()
        host_col.addWidget(self._field_label("机器人 IP / 主机名"))
        self.host_edit = QLineEdit()
        self.host_edit.setPlaceholderText("例如 192.168.1.20")
        host_col.addWidget(self.host_edit)
        port_col = QVBoxLayout()
        port_col.addWidget(self._field_label("端口"))
        self.port_spin = QSpinBox()
        self.port_spin.setRange(1, 65535)
        self.port_spin.setValue(22)
        self.port_spin.setMaximumWidth(90)
        port_col.addWidget(self.port_spin)
        host_row.addLayout(host_col, 1)
        host_row.addLayout(port_col)
        layout.addLayout(host_row)

        user_auth = QHBoxLayout()
        user_col = QVBoxLayout()
        user_col.addWidget(self._field_label("SSH 用户"))
        self.user_edit = QLineEdit("user")
        user_col.addWidget(self.user_edit)
        auth_col = QVBoxLayout()
        auth_col.addWidget(self._field_label("认证方式"))
        self.auth_combo = QComboBox()
        self.auth_combo.addItem("密码", "password")
        self.auth_combo.addItem("私钥", "key")
        self.auth_combo.addItem("SSH Agent", "agent")
        self.auth_combo.currentIndexChanged.connect(self._auth_changed)
        auth_col.addWidget(self.auth_combo)
        user_auth.addLayout(user_col, 1)
        user_auth.addLayout(auth_col, 1)
        layout.addLayout(user_auth)

        password_row = QHBoxLayout()
        password_col = QVBoxLayout()
        self.password_label = self._field_label("SSH 密码")
        self.password_edit = QLineEdit()
        self.password_edit.setEchoMode(QLineEdit.Password)
        self.password_edit.setPlaceholderText("SSH 登录")
        password_col.addWidget(self.password_label)
        password_col.addWidget(self.password_edit)
        sudo_col = QVBoxLayout()
        sudo_col.addWidget(self._field_label("sudo 密码"))
        self.sudo_edit = QLineEdit()
        self.sudo_edit.setEchoMode(QLineEdit.Password)
        self.sudo_edit.setPlaceholderText("免密可留空")
        sudo_col.addWidget(self.sudo_edit)
        password_row.addLayout(password_col, 1)
        password_row.addLayout(sudo_col, 1)
        layout.addLayout(password_row)

        self.key_row_widget = QWidget()
        key_row = QHBoxLayout(self.key_row_widget)
        key_row.setContentsMargins(0, 0, 0, 0)
        self.key_edit = QLineEdit()
        self.key_edit.setPlaceholderText("SSH 私钥文件")
        key_button = QPushButton("浏览")
        key_button.clicked.connect(self._browse_key)
        key_row.addWidget(self.key_edit, 1)
        key_row.addWidget(key_button)
        layout.addWidget(self.key_row_widget)

        layout.addWidget(self._field_label("远程工作目录"))
        self.remote_dir_edit = QLineEdit("/home/user")
        self.remote_dir_edit.setReadOnly(True)
        self.remote_dir_edit.setToolTip(
            "固定上传到/home/user/7；运行时只修改/tmp/cd1-runtime7.*临时副本"
        )
        layout.addWidget(self.remote_dir_edit)

        layout.addWidget(self._field_label("设备模式与运动参数"))
        layout.addWidget(self.parameter_button)

        buttons = QHBoxLayout()
        self.connect_button = QPushButton("连接设备")
        self.connect_button.setProperty("role", "primary")
        self.connect_button.clicked.connect(lambda: self._connect_robot(False))
        self.disconnect_button = QPushButton("断开")
        self.disconnect_button.clicked.connect(self._disconnect_robot)
        buttons.addWidget(self.connect_button, 1)
        buttons.addWidget(self.disconnect_button)
        layout.addLayout(buttons)
        self._auth_changed()
        return card

    def _build_archive_card(self) -> QFrame:
        card, layout = self._card("测试载荷", "程序固定读取同目录的 swing_leg_run.ini。")
        self.archive_name = QLabel(self.archive_path.name)
        self.archive_name.setObjectName("SectionTitle")
        self.archive_meta = QLabel("正在检查压缩包…")
        self.archive_meta.setWordWrap(True)
        self.archive_meta.setProperty("muted", True)
        self.archive_hash = QLabel("")
        self.archive_hash.setObjectName("CardHint")
        self.archive_hash.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.archive_name)
        layout.addWidget(self.archive_meta)
        layout.addWidget(self.archive_hash)
        return card

    def _build_parameter_card(self) -> QFrame:
        card, layout = self._card(
            "02  关节循环",
            "直接点击腿和关节：单腿或多腿都只运行明确选中的关节，身体轴按顺序执行。",
        )

        self.motion_mode_combo = QComboBox(self)
        self.motion_mode_combo.addItem("单关节活动", "single_joint")
        self.motion_mode_combo.addItem("多关节活动", "multi_joint")
        self.motion_mode_combo.addItem("多腿活动", "multi_leg")
        self.motion_mode_combo.setVisible(False)

        layout.addWidget(self._field_label("选择摆动腿（可多选）"))
        legs = QHBoxLayout()
        legs.setSpacing(8)
        for index in range(4):
            button = QToolButton()
            button.setObjectName("LegButton")
            button.setText(leg_display_name(index + 1))
            button.setCheckable(True)
            button.setChecked(False)
            button.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            button.setToolTip(f"选择{leg_display_name(index + 1)}")
            self.leg_buttons.append(button)
            legs.addWidget(button, 1)
        layout.addLayout(legs)

        self.joint_choice_label = self._field_label("选择关节（单腿时可多选）")
        layout.addWidget(self.joint_choice_label)
        self.joint_choice_panel = QWidget()
        joints = QHBoxLayout(self.joint_choice_panel)
        joints.setContentsMargins(0, 0, 0, 0)
        joints.setSpacing(8)
        for index in range(4):
            button = QToolButton()
            button.setObjectName("SelectionButton")
            button.setText(joint_display_name(index + 1))
            button.setCheckable(True)
            button.setChecked(False)
            button.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            button.setMinimumHeight(40)
            button.setToolTip(f"选择{joint_display_name(index + 1)}")
            self.joint_buttons.append(button)
            joints.addWidget(button, 1)
        layout.addWidget(self.joint_choice_panel)

        self.motion_summary = QLabel()
        self.motion_summary.setObjectName("SelectionSummary")
        self.motion_summary.setWordWrap(True)
        layout.addWidget(self.motion_summary)

        self.mode_notice = QLabel()
        self.mode_notice.setWordWrap(True)
        layout.addWidget(self.mode_notice)

        layout.addWidget(self._field_label("疲劳测试支架工况（必须明确选择）"))
        self.test_environment_combo = QComboBox()
        self.test_environment_combo.addItem(
            "未确认：保持动作闭锁", "unconfirmed"
        )
        self.test_environment_combo.addItem(
            "关节支架：机身固定，侧摆/髋/膝关节全行程净空", "body_joint_fixture"
        )
        self.test_environment_combo.addItem(
            "轮子支架：机身固定，所选轮关节全部悬空", "wheel_fixture"
        )
        self.test_environment_combo.addItem(
            "全净空支架：机身固定，所选关节与轮子均无干涉",
            "full_clearance_fixture",
        )
        self.test_environment_combo.setToolTip(
            "选择类型后还必须点击独立确认按钮；程序不会从反馈中猜测支架状态，"
            "支架接触将按障碍阻力执行退让或闭锁。"
        )
        self.test_environment_combo.currentIndexChanged.connect(
            self._test_environment_changed
        )
        layout.addWidget(self.test_environment_combo)
        self.test_environment_ack_button = QPushButton(
            "确认当前支架、所选轴与全行程净空"
        )
        self.test_environment_ack_button.setToolTip(
            "确认只对当前腿/关节、当前连接和本次程序会话有效；改变选择、重连或重启后失效。"
        )
        self.test_environment_ack_button.clicked.connect(
            self._acknowledge_test_environment
        )
        layout.addWidget(self.test_environment_ack_button)

        # Keep the narrow main card focused on selection and fixture state.
        # Every editable motion/fatigue value lives in one modal dialog so the
        # page cannot collapse into wrapped labels and duplicated controls.
        for button in self.joint_buttons + self.leg_buttons:
            button.toggled.connect(self._motion_selection_changed)
        self._apply_motion_selection_rules()

        self.deploy_button = QPushButton("重新校验并同步ECAN与7文件夹")
        self.deploy_button.setProperty("role", "primary")
        self.deploy_button.clicked.connect(self._deploy)
        self.deploy_button.setVisible(True)
        layout.addWidget(self.deploy_button)
        return card

    def _build_joint_hard_fuse_card(self) -> QFrame:
        card, layout = self._card(
            "关节硬熔断（仅本次连接）",
            "默认16关节全部可用；断联后自动清空，不保存。",
        )
        self.hard_fuse_summary = QLabel()
        self.hard_fuse_summary.setObjectName("SelectionSummary")
        self.hard_fuse_summary.setWordWrap(True)
        layout.addWidget(self.hard_fuse_summary)

        self.hard_fuse_button = QPushButton("设置16关节硬熔断…")
        self.hard_fuse_button.setMinimumHeight(40)
        self.hard_fuse_button.setToolTip(
            "熔断关节强制零增益、零力矩、被动控制；仅对当前连接有效"
        )
        self.hard_fuse_button.clicked.connect(self._open_joint_hard_fuses)
        layout.addWidget(self.hard_fuse_button)
        self._refresh_hard_fuse_summary()
        return card

    @staticmethod
    def _hard_fuse_label(axis: tuple[int, int]) -> str:
        leg, joint = axis
        return axis_display_name(leg, joint)

    def _hard_fuse_mask(self) -> int:
        return sum(
            1 << ((leg - 1) * 4 + joint - 1)
            for leg, joint in self._hard_fused_joints
        )

    def _requested_joint_axes(self) -> set[tuple[int, int]]:
        return {
            (leg, joint)
            for leg in self._selected_legs()
            for joint in self._selected_joints()
        }

    def _effective_joint_axes(self) -> set[tuple[int, int]]:
        return self._requested_joint_axes() - self._hard_fused_joints

    def _refresh_hard_fuse_summary(self) -> None:
        if not hasattr(self, "hard_fuse_summary"):
            return
        fused = sorted(self._hard_fused_joints)
        if not fused:
            self.hard_fuse_summary.setText("16/16关节可用 · 当前没有硬熔断")
            self.hard_fuse_button.setProperty("role", "")
        else:
            labels = "、".join(self._hard_fuse_label(axis) for axis in fused)
            self.hard_fuse_summary.setText(
                f"{16 - len(fused)}/16关节可用 · 已硬熔断：{labels}"
            )
            self.hard_fuse_button.setProperty("role", "danger")
        _refresh_style(self.hard_fuse_button)

    def _open_joint_hard_fuses(self) -> None:
        if not self.robot.connected:
            QMessageBox.warning(
                self,
                "尚未连接",
                "硬熔断只对当前连接有效，请先连接机器狗。",
            )
            return
        if self.robot.running or self.busy_count:
            QMessageBox.warning(
                self,
                "当前不能修改",
                "测试运行或后台操作期间不能修改硬熔断清单。",
            )
            return
        dialog = JointHardFuseDialog(set(self._hard_fused_joints), self)
        if dialog.exec_() != QDialog.Accepted:
            return
        updated = dialog.fused_joints()
        released = sorted(self._hard_fused_joints - updated)
        if released:
            labels = "、".join(self._hard_fuse_label(axis) for axis in released)
            answer = QMessageBox.question(
                self,
                "确认解除硬熔断",
                f"将恢复以下关节的运动权限：{labels}\n\n确认继续吗？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )
            if answer != QMessageBox.Yes:
                return
        if updated == self._hard_fused_joints:
            return
        self._hard_fused_joints = updated
        self._reset_test_environment_acknowledgement("hard_fuse_changed")
        labels = [self._hard_fuse_label(axis) for axis in sorted(updated)]
        log_runtime_event(
            "joint_hard_fuse.changed",
            mask=f"0x{self._hard_fuse_mask():04X}",
            fused=labels,
            persistence="connection_only",
        )
        self._append_local_log(
            "硬熔断",
            "本次连接：" + ("、".join(labels) if labels else "全部解除"),
        )
        self._refresh_hard_fuse_summary()
        self._refresh_motion_summary()
        self._update_controls()

    def _reset_joint_hard_fuses(self, reason: str) -> None:
        if not self._hard_fused_joints:
            self._refresh_hard_fuse_summary()
            return
        previous = [
            self._hard_fuse_label(axis)
            for axis in sorted(self._hard_fused_joints)
        ]
        self._hard_fused_joints.clear()
        log_runtime_event(
            "joint_hard_fuse.reset",
            reason=reason,
            previous=previous,
            restored_available=16,
        )
        self._append_local_log(
            "硬熔断",
            f"{reason}：临时清单已清空，16/16关节恢复可用。",
        )
        self._refresh_hard_fuse_summary()
        self._refresh_motion_summary()

    def _open_motion_parameters(self) -> None:
        before = self.parameter_dialog.snapshot()
        if self.parameter_dialog.exec_() == QDialog.Accepted:
            self._save_settings()
            self._apply_device_model_ui()
            self._refresh_motion_summary()
            self._update_controls()
        else:
            self.parameter_dialog.restore_snapshot(before)

    def _test_environment_changed(self, _index: int) -> None:
        # Merely choosing an item is not physical acknowledgement.  The
        # separate confirmation button is deliberate friction against an
        # accidental fixture selection.
        self._fixture_acknowledged_signature = None
        log_runtime_event(
            "fixture.selection_changed",
            mode=self.test_environment_combo.currentData(),
            legs=self._selected_legs(),
            joints=self._selected_joints(),
            acknowledged=0,
        )
        self._save_settings()
        self._refresh_motion_summary()
        self._update_controls()

    def _current_fixture_authorization_signature(
        self,
    ) -> tuple[str, tuple[int, ...], tuple[int, ...]]:
        return (
            str(self.test_environment_combo.currentData() or "unconfirmed"),
            tuple(self._selected_legs()),
            tuple(self._selected_joints()),
        )

    def _test_environment_acknowledged(self) -> bool:
        mode = str(self.test_environment_combo.currentData() or "unconfirmed")
        return bool(
            mode != "unconfirmed"
            and self._fixture_acknowledged_signature
            == self._current_fixture_authorization_signature()
        )

    def _acknowledge_test_environment(self) -> None:
        mode = str(self.test_environment_combo.currentData() or "unconfirmed")
        if mode == "unconfirmed":
            QMessageBox.warning(
                self,
                "尚未选择支架",
                "请先选择与现场一致的支架类型；未确认时动作入口保持锁定。",
            )
            return
        selection = MotionSelection(
            legs=tuple(self._selected_legs()),
            joints=tuple(self._selected_joints()),
        )
        try:
            policy = create_test_environment_policy(
                mode=mode,
                selection=selection,
                acknowledged=True,
            )
        except ReferenceRuntimeError as exc:
            QMessageBox.warning(
                self, "支架工况无效", humanize_runtime_text(str(exc))
            )
            return
        if not policy.execution_allowed:
            QMessageBox.warning(
                self,
                "支架与所选轴不匹配",
                humanize_runtime_text(policy.blocked_reason),
            )
            return
        requirements = "\n".join(
            f"- {humanize_runtime_text(item)}" for item in policy.requirements
        )
        answer = QMessageBox.question(
            self,
            "确认本次支架与净空",
            "本次确认仅适用于：\n"
            f"腿：{format_leg_names(selection.legs)}\n"
            f"关节：{format_joint_names(selection.joints)}\n\n"
            "请现场逐项确认：\n"
            f"{requirements}\n\n"
            "以上条件全部真实满足吗？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            self._fixture_acknowledged_signature = None
            log_runtime_event(
                "fixture.acknowledgement_declined",
                mode=mode,
                legs=selection.legs,
                joints=selection.joints,
            )
            self._update_controls()
            return
        self._fixture_acknowledged_signature = (
            self._current_fixture_authorization_signature()
        )
        log_runtime_event(
            "fixture.acknowledged",
            mode=mode,
            legs=selection.legs,
            joints=selection.joints,
            requirements=policy.requirements,
        )
        self._refresh_motion_summary()
        self._update_controls()

    def _reset_test_environment_acknowledgement(self, reason: str) -> None:
        previous = self.test_environment_combo.currentData()
        self._fixture_acknowledged_signature = None
        self.test_environment_combo.blockSignals(True)
        self.test_environment_combo.setCurrentIndex(0)
        self.test_environment_combo.blockSignals(False)
        self.settings.remove("motion/test_environment")
        if previous != "unconfirmed":
            log_runtime_event(
                "fixture.acknowledgement_reset",
                previous=previous,
                reason=reason,
            )
            self._refresh_motion_summary()

    def _motion_selection_changed(self) -> None:
        if self._updating_motion_selection:
            return
        previous_signature = self._fixture_selection_signature
        self._apply_motion_selection_rules()
        current_signature = self._current_motion_selection_signature()
        if (
            previous_signature is not None
            and current_signature != previous_signature
        ):
            # A fixture acknowledgement applies only to the exact physical
            # axes inspected by the operator.  Adding/removing a leg or joint
            # changes clearance requirements and must return to fail-closed.
            self._reset_test_environment_acknowledgement(
                "motion_selection_changed"
            )
        self._fixture_selection_signature = current_signature
        self._save_settings()
        self._update_controls()

    def _current_motion_selection_signature(
        self,
    ) -> tuple[tuple[int, ...], tuple[int, ...]]:
        return (tuple(self._selected_legs()), tuple(self._selected_joints()))

    def _apply_motion_selection_rules(self) -> None:
        self._updating_motion_selection = True
        try:
            checked_legs = [button for button in self.leg_buttons if button.isChecked()]

            for button in self.joint_buttons:
                button.setEnabled(True)
            checked_joints = [
                button for button in self.joint_buttons if button.isChecked()
            ]
            if len(checked_legs) > 1:
                # Never silently add J4 to a body-joint fatigue selection.
                # The runtime expands an explicit selection into sequential
                # body targets and only creates a wheel group when J4 is chosen.
                actual_mode = "multi_leg"
            elif len(checked_joints) > 1:
                actual_mode = "multi_joint"
            else:
                actual_mode = "single_joint"

            mode_index = self.motion_mode_combo.findData(actual_mode)
            if (
                mode_index >= 0
                and mode_index != self.motion_mode_combo.currentIndex()
            ):
                self.motion_mode_combo.setCurrentIndex(mode_index)

            self.joint_choice_label.setVisible(True)
            self.joint_choice_panel.setVisible(True)
        finally:
            self._updating_motion_selection = False
        self._refresh_motion_summary()

    def _refresh_motion_summary(self) -> None:
        selected_legs = [
            leg_display_name(index + 1)
            for index, button in enumerate(self.leg_buttons)
            if button.isChecked()
        ]
        selected_joints = [
            joint_display_name(index + 1)
            for index, button in enumerate(self.joint_buttons)
            if button.isChecked()
        ]
        if not selected_legs:
            self.motion_summary.setText(
                "当前选择：无腿（enable_legs_mask=0x0，16个关节开关均为0）"
            )
            self.mode_notice.setObjectName("CardHint")
            self.mode_notice.setText(
                "未选择腿时，无论是否勾选关节都不会把任何关节开关写为1。"
            )
            _refresh_style(self.mode_notice)
            return
        if not selected_joints:
            mask = sum(
                1 << index
                for index, button in enumerate(self.leg_buttons)
                if button.isChecked()
            )
            self.motion_summary.setText(
                f"当前选择：腿掩码0x{mask:X}；未选择关节，16个关节开关均为0"
            )
            self.mode_notice.setObjectName("CardHint")
            self.mode_notice.setText(
                "允许只选择腿做无关节动作联通；所有enable_leg*开关保持0。"
            )
            _refresh_style(self.mode_notice)
            return
        mode = self.motion_mode_combo.currentData()
        if mode == "multi_leg":
            selection_text = (
                f"多腿活动 · {'、'.join(selected_legs)} · "
                f"每腿 {'、'.join(selected_joints)}"
            )
        elif mode == "multi_joint":
            selection_text = (
                f"多关节活动 · {'、'.join(selected_legs)} · "
                f"{'、'.join(selected_joints)}"
            )
        else:
            selection_text = (
                f"单关节活动 · {'、'.join(selected_legs)} · "
                f"{'、'.join(selected_joints)}"
            )

        block_reason = self._motion_block_reason()
        if block_reason:
            self.mode_notice.setObjectName("WarningBox")
            self.mode_notice.setText(
                "保护锁定：" + humanize_runtime_text(block_reason)
            )
        else:
            self.mode_notice.setObjectName("CardHint")
            if mode == "multi_leg":
                self.mode_notice.setText(
                    "程序会对每条选中腿启用相同的所选关节；"
                    "未选中的腿和关节保持开关为0。"
                )
            else:
                self.mode_notice.setText(
                    "四类关节依次为侧摆关节、髋关节、膝关节和轮关节；"
                    "只有当前勾选的腿×关节组合写为1。"
                )
        _refresh_style(self.mode_notice)
        requested = self._requested_joint_axes()
        blocked = sorted(requested & self._hard_fused_joints)
        effective = requested - self._hard_fused_joints
        fuse_suffix = ""
        if blocked:
            fuse_suffix = (
                f"\n硬熔断覆盖{len(blocked)}路，实际运行{len(effective)}路："
                + "、".join(self._hard_fuse_label(axis) for axis in blocked)
            )
        self.motion_summary.setText(f"当前选择：{selection_text}{fuse_suffix}")

    def _build_preflight_card(self) -> QFrame:
        card, layout = self._card("设备预检")
        self.preflight_summary = QLabel("连接设备后检查控制接口")
        self.preflight_summary.setProperty("muted", True)
        self.preflight_summary.setWordWrap(True)
        layout.addWidget(self.preflight_summary)
        self.preflight_button = QPushButton("检查控制接口")
        self.preflight_button.clicked.connect(self._preflight)
        layout.addWidget(self.preflight_button)
        return card

    def _build_control_card(self) -> QFrame:
        card, layout = self._card("03  运行测试")

        # The manual countdown editor remains available for ordinary tests.
        # The old 30 min / 1 h / 2 h / 4 h quick buttons consumed a complete
        # row while duplicating the editor, so they are deliberately removed.
        # Keep the empty list for the shared enable-state code and backwards
        # compatible settings/tests; no hidden clickable duration controls
        # remain in this card.
        self.countdown_preset_buttons: list[QPushButton] = []

        countdown_row = QHBoxLayout()
        countdown_row.setSpacing(6)
        countdown_row.addWidget(QLabel("倒计时"))
        self.countdown_hour_spin = QSpinBox()
        self.countdown_hour_spin.setRange(0, 99)
        self.countdown_hour_spin.setFixedWidth(72)
        self.countdown_hour_spin.setAlignment(Qt.AlignCenter)
        self.countdown_hour_spin.setToolTip("最多99小时59分59秒")
        countdown_row.addWidget(self.countdown_hour_spin)
        countdown_row.addWidget(QLabel("时"))
        self.countdown_minute_spin = QSpinBox()
        self.countdown_minute_spin.setRange(0, 59)
        self.countdown_minute_spin.setFixedWidth(64)
        self.countdown_minute_spin.setAlignment(Qt.AlignCenter)
        countdown_row.addWidget(self.countdown_minute_spin)
        countdown_row.addWidget(QLabel("分"))
        self.countdown_second_spin = QSpinBox()
        self.countdown_second_spin.setRange(0, 59)
        self.countdown_second_spin.setFixedWidth(64)
        self.countdown_second_spin.setAlignment(Qt.AlignCenter)
        countdown_row.addWidget(self.countdown_second_spin)
        countdown_row.addWidget(QLabel("秒"))
        self.countdown_adopt_button = QPushButton("已采用")
        self.countdown_adopt_button.setProperty("role", "primary")
        self.countdown_adopt_button.clicked.connect(self._adopt_countdown)
        countdown_row.addWidget(self.countdown_adopt_button)
        countdown_row.addStretch(1)
        layout.addLayout(countdown_row)

        inspection_row = QHBoxLayout()
        inspection_row.setSpacing(8)
        inspection_label = QLabel("自动检测")
        inspection_label.setProperty("muted", True)
        inspection_row.addWidget(inspection_label)
        self.quick_inspection_button = QPushButton("快速检测（约5分钟）")
        self.quick_inspection_button.setProperty("role", "primary")
        self.quick_inspection_button.setToolTip(
            "一键自动连接；立即启动温度/角度监听并执行21项/300秒，结束后生成总报告"
        )
        self.quick_inspection_button.clicked.connect(
            lambda: self._start_one_click_inspection("quick")
        )
        inspection_row.addWidget(self.quick_inspection_button, 1)
        self.complete_inspection_button = QPushButton("一键检测（约15分钟）")
        self.complete_inspection_button.setProperty("role", "primary")
        self.complete_inspection_button.setToolTip(
            "一键自动连接；立即启动温度/角度监听并执行7项/780秒，结束后生成总报告"
        )
        self.complete_inspection_button.clicked.connect(
            lambda: self._start_one_click_inspection("complete")
        )
        inspection_row.addWidget(self.complete_inspection_button, 1)
        layout.addLayout(inspection_row)
        self.countdown_status_label = QLabel(
            "当前配置：不限时 · 启动后持续运行至人工停止或安全中断"
        )
        self.countdown_status_label.setObjectName("CardHint")
        self.countdown_status_label.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        layout.addWidget(self.countdown_status_label)

        for editor in (
            self.countdown_hour_spin,
            self.countdown_minute_spin,
            self.countdown_second_spin,
        ):
            editor.valueChanged.connect(self._countdown_editor_changed)

        self.start_gate_label = QLabel()
        self.start_gate_label.setWordWrap(True)
        self.start_gate_label.setVisible(False)

        self.limit_status_label = QLabel(
            "限位：默认双向搜索；启动后先等待所选关节的真实反馈。"
        )
        self.limit_status_label.setProperty("muted", True)
        self.limit_status_label.setWordWrap(True)
        self.limit_status_label.setVisible(False)

        run_row = QHBoxLayout()
        self.start_button = QPushButton("▶  启动测试")
        self.start_button.setProperty("role", "warning")
        self.start_button.clicked.connect(self._start_test)
        self.stop_button = QPushButton("■  停止测试")
        self.stop_button.setToolTip(
            "点击后只向启动厂家程序的同一SSH PTY发送真实Ctrl+C字符0x03；"
            "键盘Ctrl+C保留给日志复制，不会停止测试"
        )
        self.stop_button.setProperty("role", "danger")
        self.stop_button.clicked.connect(self._stop_test)
        run_row.addWidget(self.start_button, 1)
        run_row.addWidget(self.stop_button, 1)
        layout.addLayout(run_row)

        self.restore_button = QPushButton("恢复机器人系统服务")
        self.restore_button.clicked.connect(self._restore_services)
        self.restore_button.setVisible(False)
        layout.addWidget(self.restore_button)
        return card

    @staticmethod
    def _format_countdown(seconds: float | int) -> str:
        whole_seconds = max(0, int(math.ceil(float(seconds))))
        hours, remainder = divmod(whole_seconds, 3600)
        minutes, seconds_value = divmod(remainder, 60)
        return f"{hours:02d}时{minutes:02d}分{seconds_value:02d}秒"

    def _countdown_editor_seconds(self) -> int:
        return (
            self.countdown_hour_spin.value() * 3600
            + self.countdown_minute_spin.value() * 60
            + self.countdown_second_spin.value()
        )

    def _set_countdown_preset(self, seconds: int) -> None:
        if self._timed_run_active:
            return
        whole_seconds = max(0, min(int(seconds), 99 * 3600 + 59 * 60 + 59))
        hours, remainder = divmod(whole_seconds, 3600)
        minutes, seconds_value = divmod(remainder, 60)
        self._countdown_editor_update = True
        try:
            self.countdown_hour_spin.setValue(hours)
            self.countdown_minute_spin.setValue(minutes)
            self.countdown_second_spin.setValue(seconds_value)
        finally:
            self._countdown_editor_update = False
        self._mark_countdown_editor_pending()

    def _countdown_editor_changed(self, _value: int) -> None:
        if self._countdown_editor_update or self._timed_run_active:
            return
        self._mark_countdown_editor_pending()

    def _mark_countdown_editor_pending(self) -> None:
        """Keep the active duration while marking editor changes as pending."""

        if not hasattr(self, "countdown_status_label"):
            return
        self.countdown_adopt_button.setText("采用修改")
        active = self._countdown_adopted_seconds
        active_text = (
            "不限时"
            if active is None
            else self._format_countdown(active)
        )
        self.countdown_status_label.setText(
            f"编辑值尚未采用 · 当前测试仍使用 {active_text}"
        )
        self.countdown_status_label.setStyleSheet(
            "color: #FBBF24; font-weight: 600;"
        )

    def _adopt_countdown(self) -> None:
        if self._timed_run_active:
            return
        seconds = self._countdown_editor_seconds()
        self._countdown_adopted_seconds = seconds if seconds > 0 else None
        self.countdown_adopt_button.setText("已采用")
        if self._countdown_adopted_seconds is None:
            self.countdown_status_label.setText(
                "已采用 · 不限时运行，直至人工停止或安全中断"
            )
        else:
            self.countdown_status_label.setText(
                "已采用 · 后续每次启动均计时 "
                f"{self._format_countdown(self._countdown_adopted_seconds)}"
            )
        self.countdown_status_label.setStyleSheet(
            "color: #2DD4BF; font-weight: 600;"
        )

    def _record_timed_run_event(
        self,
        event_type: str,
        *,
        severity: str,
        message: str,
        data: Mapping[str, Any] | None = None,
        session: TimedRunStabilitySession | None = None,
    ) -> bool:
        """Best-effort event logging that can never block a safety stop."""
        target = session or self._timed_run_session
        if target is None or target.finalized:
            return False
        try:
            target.record_event(
                event_type,
                severity=severity,
                message=message,
                data=data,
            )
            return True
        except (OSError, ValueError, RuntimeError) as exc:
            self._append_local_log(
                "运行报告",
                f"事件写入失败（{event_type}）：{exc}",
            )
            return False

    def _begin_run_reporting(
        self,
        *,
        planned_seconds: int | None,
        selected_axes: list[tuple[int, int]],
        hard_fused_axes: tuple[tuple[int, int], ...],
        parameters: Mapping[str, Any],
    ) -> bool:
        """Start one PC-local incremental report after motion is confirmed.

        This method performs no network or robot-control operation.  A
        reporting failure is surfaced to the caller so the already-running
        motion can immediately use its normal Ctrl+C stop path.
        """
        report_directory = self.temperature_log_dir / "run_reports"
        run_id = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        temperature_path = self._temperature_session_log.path
        try:
            session = TimedRunStabilitySession(
                report_directory,
                selected_axes=selected_axes,
                hard_fused_axes=hard_fused_axes,
                planned_seconds=planned_seconds,
                run_id=run_id,
                temperature_log_path=temperature_path,
                motion_log_path=self._motion_log_path,
            )
        except (OSError, ValueError) as exc:
            self._append_local_log(
                "运行报告",
                f"无法创建增量运行报告，正在安全停止：{exc}",
            )
            return False

        dedicated_temperature_log = TemperatureSessionLog(
            report_directory,
            log_interval_seconds=TEMPERATURE_LOG_INTERVAL_SECONDS,
            # Every timed/unlimited report keeps all 16 joints. Selection
            # affects the motion/stationary verdict only, not observability.
            included_axes=None,
        )
        try:
            dedicated_temperature_log.start(
                self.robot.host_label or self.host_edit.text().strip()
            )
        except OSError as exc:
            # The JSONL stability stream already exists and is flushed on
            # every record.  Keep the run auditable while clearly recording
            # that the optional chart source could not be created.
            dedicated_temperature_log = None
            self._record_timed_run_event(
                "run_temperature_log_error",
                severity="error",
                message=f"本次运行专用温度曲线日志创建失败：{exc}",
                session=session,
            )

        self._timed_run_session = session
        self._timed_run_temperature_log = dedicated_temperature_log
        self._timed_run_report = None
        self._timed_run_active = True
        self._temperature_alarm_run_failure_recorded = False
        self._timed_run_started_at = datetime.now().astimezone()
        self._timed_run_stop_reason = ""
        self._timed_run_stop_requested_ns = None
        self._timed_run_disconnect_after_stop = False
        # Anchor every passive 1 Hz opportunity to the exact session start.
        # Never move the grid with packet-arrival jitter.
        self._timed_run_feedback_next_due_ns = session.start_ns
        self._timed_run_last_feedback_identity = None
        self._timed_run_metadata = {
            "robot_host": self.robot.host_label or self.host_edit.text().strip(),
            "device_model": self.parameter_dialog.current_model,
            "runtime_service_topology": (
                self.robot.runtime_service_topology.as_dict()
                if self.robot.runtime_service_topology is not None
                else {}
            ),
            "selected_legs": sorted({leg for leg, _joint in selected_axes}),
            "selected_joints": sorted({joint for _leg, joint in selected_axes}),
            "parameters": dict(parameters),
        }
        self._record_timed_run_event(
            "run_started",
            severity="info",
            message=(
                "远端运行已确认，开始不限时记录"
                if planned_seconds is None
                else f"远端运行已确认，开始倒计时{planned_seconds}秒"
            ),
            data=self._timed_run_metadata,
            session=session,
        )
        self._timed_run_previous_robot_running = self.robot.running

        if planned_seconds is None:
            self.countdown_status_label.setText("不限时运行中 · 手动停止后生成报告")
            self.countdown_status_label.setStyleSheet(
                "color: #4FA7FF; font-weight: 600;"
            )
            return True

        try:
            self._timed_run_awake_guard.acquire()
            self._deadline_timer.start(
                planned_seconds,
                on_expire=lambda snapshot: self._timed_run_signals.expired.emit(
                    snapshot
                ),
            )
        except (TimedRunPowerError, ValueError, RuntimeError) as exc:
            self._record_timed_run_event(
                "timer_start_error",
                severity="error",
                message=f"定时器或Windows防休眠启动失败：{exc}",
                session=session,
            )
            try:
                self._timed_run_awake_guard.release()
            except TimedRunPowerError:
                pass
            self._append_local_log(
                "定时运行",
                f"定时保护无法可靠启动，正在安全停止：{exc}",
            )
            return False
        self.countdown_display_timer.start()
        self._refresh_active_countdown_display()
        self._append_local_log(
            "定时运行",
            f"倒计时已从远端运行确认时刻开始：{self._format_countdown(planned_seconds)}；"
            "已阻止Windows系统休眠，允许关闭屏幕。",
        )
        return True

    def _timed_run_deadline_reached(self, snapshot: DeadlineSnapshot) -> None:
        if not self._timed_run_active:
            return
        if self._stop_in_progress:
            # The first operator action owns the verdict.  If Manual Stop was
            # requested before the deadline, a later timer signal must not
            # relabel that early stop as a successful timed completion merely
            # because remote Ctrl+C acknowledgement took longer.
            return
        self.countdown_status_label.setText("倒计时已到 · 正在安全停止……")
        self.countdown_status_label.setStyleSheet(
            "color: #FF6078; font-weight: 700;"
        )
        self._request_test_stop("timer_expired")
        self._record_timed_run_event(
            "timer_expired",
            severity="info",
            message="倒计时到点，已进入现有Ctrl+C安全停止流程",
            data={"planned_seconds": snapshot.planned_seconds},
        )

    def _refresh_active_countdown_display(self) -> None:
        if self._inspection_active:
            self._refresh_inspection_countdown_display()
            return
        if not self._timed_run_active or not self._deadline_timer.snapshot().running:
            return
        snapshot = self._deadline_timer.snapshot()
        self.countdown_status_label.setText(
            f"倒计时 {self._format_countdown(snapshot.remaining_seconds)}"
        )
        color = "#F3B65A" if snapshot.remaining_seconds <= 300.0 else "#2DD4BF"
        self.countdown_status_label.setStyleSheet(
            f"color: {color}; font-weight: 700;"
        )

    def _refresh_inspection_countdown_display(self) -> None:
        """Show the remaining motion time of the current inspection phase."""

        session = self._inspection_session
        phases = self._inspection_phases
        if not self._inspection_active or session is None or not phases:
            return
        phase_count = len(phases)
        active_index = session.active_phase_index
        if active_index is not None:
            deadline_ns = session.active_phase_deadline_ns
            active_remaining = (
                max(0.0, (deadline_ns - time.monotonic_ns()) / 1_000_000_000.0)
                if deadline_ns is not None
                else float(phases[active_index - 1].duration_seconds)
            )
            phase_remaining_seconds = active_remaining
            total_remaining_seconds = active_remaining + sum(
                phase.duration_seconds for phase in phases[active_index:]
            )
            phase = phases[active_index - 1]
            phase_text = f"{active_index}/{phase_count} {phase.display_name}"
        else:
            completed = max(
                0,
                min(int(self._inspection_last_remote_phase_index), phase_count),
            )
            next_index = min(completed + 1, phase_count)
            phase = phases[next_index - 1]
            phase_remaining_seconds = float(phase.duration_seconds)
            total_remaining_seconds = float(
                sum(item.duration_seconds for item in phases[completed:])
            )
            activity = "正在准备" if completed == 0 else "正在切换"
            phase_text = f"{next_index}/{phase_count} {activity} {phase.display_name}"
        self.countdown_status_label.setText(
            f"{self._inspection_display_name()} · {phase_text} · "
            f"本项剩余 {self._format_countdown(phase_remaining_seconds)} · "
            f"总流程计划运动剩余 {self._format_countdown(total_remaining_seconds)}"
        )
        color = "#F3B65A" if total_remaining_seconds <= 300.0 else "#2DD4BF"
        self.countdown_status_label.setStyleSheet(
            f"color: {color}; font-weight: 700;"
        )

    def _build_temperature_card(self) -> QFrame:
        card = QFrame()
        card.setObjectName("Card")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(20, 18, 20, 20)
        layout.setSpacing(12)

        title_row = QHBoxLayout()
        title = QLabel("04  温度和角度检测")
        title.setObjectName("SectionTitle")
        title_row.addWidget(title)
        title_row.addStretch(1)
        self.temperature_alarm_button = QPushButton()
        self.temperature_alarm_button.clicked.connect(
            self._show_temperature_alarm_settings
        )
        title_row.addWidget(self.temperature_alarm_button)
        layout.addLayout(title_row)
        self._refresh_temperature_alarm_button()

        row = QHBoxLayout()
        self.temperature_status_label = QLabel("未启动")
        self.temperature_status_label.setProperty("muted", True)
        self.temperature_status_label.setWordWrap(True)
        row.addWidget(self.temperature_status_label, 1)
        self.temperature_monitor_button = QPushButton("启动温度和角度检测")
        self.temperature_monitor_button.clicked.connect(self._toggle_temperature_monitor)
        row.addWidget(self.temperature_monitor_button)
        self.temperature_history_button = QPushButton("查看历史日志")
        self.temperature_history_button.clicked.connect(self._show_temperature_history)
        row.addWidget(self.temperature_history_button)
        self.temperature_log_directory_button = QPushButton("更改日志目录")
        self.temperature_log_directory_button.clicked.connect(
            self._choose_temperature_log_directory
        )
        row.addWidget(self.temperature_log_directory_button)
        layout.addLayout(row)

        self.temperature_log_directory_label = QLabel()
        self.temperature_log_directory_label.setWordWrap(False)
        self.temperature_log_directory_label.setTextInteractionFlags(
            Qt.TextSelectableByMouse
        )
        self.temperature_log_directory_label.setVisible(False)
        self._refresh_temperature_log_directory_label()

        grid = QGridLayout()
        grid.setHorizontalSpacing(7)
        grid.setVerticalSpacing(1)
        for column in range(4):
            grid.setColumnStretch(column, 1)
        self.temperature_labels: dict[tuple[int, int], QLabel] = {}
        for leg in range(1, 5):
            for joint in range(1, 5):
                label = QLabel(
                    f"{compact_axis_display_name(leg, joint)}  角 --°\n"
                    "电 --°C  驱 --°C"
                )
                label.setAlignment(Qt.AlignCenter)
                label.setProperty("muted", True)
                label.setMinimumWidth(88)
                label.setMinimumHeight(34)
                label.setToolTip(
                    "主界面数据：绝对角度、电机温度、驱动器温度\n"
                    "相对本次监测首帧的角度变化会显示在这里。"
                )
                self.temperature_labels[(leg, joint)] = label
                grid.addWidget(label, leg - 1, joint - 1)
        layout.addLayout(grid)
        return card

    def _show_temperature_alarm_settings(self) -> None:
        dialog = TemperatureAlarmDialog(self)
        dialog.restore(
            self.temperature_warning_celsius,
            self.temperature_alarm_auto_stop,
        )
        if dialog.exec_() != QDialog.Accepted:
            return
        threshold, auto_stop = dialog.values()
        self.temperature_warning_celsius = max(
            TEMPERATURE_ALARM_MINIMUM_CELSIUS,
            min(TEMPERATURE_ALARM_MAXIMUM_CELSIUS, threshold),
        )
        self.temperature_alarm_auto_stop = bool(auto_stop)
        self._temperature_alarm_stop_requested = False
        self.settings.setValue(
            TEMPERATURE_ALARM_THRESHOLD_SETTING,
            self.temperature_warning_celsius,
        )
        self.settings.setValue(
            TEMPERATURE_ALARM_AUTO_STOP_SETTING,
            self.temperature_alarm_auto_stop,
        )
        self.settings.sync()
        self._refresh_temperature_alarm_button()
        self._append_local_log(
            "高温保护",
            f"报警阈值已设置为 {self.temperature_warning_celsius:.0f}°C；"
            f"超温自动停止={'开启' if self.temperature_alarm_auto_stop else '关闭'}",
        )

    def _refresh_temperature_alarm_button(self) -> None:
        if not hasattr(self, "temperature_alarm_button"):
            return
        if self._temperature_alarm_active:
            maximum = self._temperature_alarm_max_celsius
            value_text = f" {maximum:.1f}°C" if maximum is not None else ""
            self.temperature_alarm_button.setText(f"高温报警{value_text}")
            self.temperature_alarm_button.setProperty("role", "danger")
            prefix = "当前检测到高温。"
        else:
            self.temperature_alarm_button.setText(
                f"高温报警 {self.temperature_warning_celsius:.0f}°C"
            )
            self.temperature_alarm_button.setProperty("role", "")
            prefix = ""
        auto_stop_text = "已开启" if self.temperature_alarm_auto_stop else "已关闭"
        self.temperature_alarm_button.setToolTip(
            f"{prefix}点击设置60～80°C报警阈值；"
            f"达到或超过阈值即报警。超温自动停止：{auto_stop_text}。"
        )
        _refresh_style(self.temperature_alarm_button)

    def _refresh_temperature_log_directory_label(self) -> None:
        if not hasattr(self, "temperature_log_directory_label"):
            return
        if self._temperature_log_directory_ready:
            text = f"日志目录：{self.temperature_log_dir}"
            tooltip = text
            self.temperature_log_directory_label.setStyleSheet("")
        else:
            detail = self._temperature_log_directory_error or "目录不可写"
            text = "日志目录不可用，请点击“更改日志目录”"
            tooltip = f"{self.temperature_log_dir}\n{detail}"
            self.temperature_log_directory_label.setStyleSheet(
                "color: #FFBE76; font-weight: 600;"
            )
        self.temperature_log_directory_label.setText(text)
        self.temperature_log_directory_label.setToolTip(tooltip)
        if hasattr(self, "temperature_log_directory_button"):
            self.temperature_log_directory_button.setToolTip(tooltip)

    def _choose_temperature_log_directory(
        self,
        _checked: bool = False,
        *,
        parent: QWidget | None = None,
    ) -> bool:
        dialog_parent = parent or self
        if self._temperature_session_log.is_open:
            QMessageBox.information(
                dialog_parent,
                "当前日志正在记录",
                "请先断开设备，当前会话保存完成后再更改日志目录。",
            )
            return False
        initial_dir = (
            self.temperature_log_dir.parent.parent
            if self.temperature_log_dir.exists()
            else DEFAULT_TEMPERATURE_LOG_DIRECTORY.parent.parent
        )
        selected = choose_folder(
            dialog_parent,
            "选择温度和角度日志保存目录",
            initial_dir,
        )
        if not selected:
            return False
        directory = temperature_log_directory_for_root(selected)
        try:
            directory = ensure_writable_log_directory(directory)
        except OSError as exc:
            self._temperature_log_directory_ready = False
            self._temperature_log_directory_error = str(exc)
            self._refresh_temperature_log_directory_label()
            QMessageBox.critical(
                dialog_parent,
                "日志目录不可写",
                f"无法在所选目录创建温度日志：\n{directory}\n\n{exc}",
            )
            return False
        previous_directory = self.temperature_log_dir
        try:
            migrated = migrate_temperature_logs(previous_directory, directory)
            selected_root = Path(selected).resolve()
            if selected_root != previous_directory.resolve():
                migrated.extend(
                    migrate_temperature_logs(selected_root, directory)
                )
        except OSError as exc:
            QMessageBox.critical(
                dialog_parent,
                "历史日志迁移失败",
                "新目录可以写入，但旧历史尚未完整迁移，因此保存目录未改变。\n\n"
                f"原目录：{previous_directory}\n"
                f"新目录：{directory}\n\n{exc}",
            )
            return False
        self.temperature_log_dir = directory
        self._temperature_log_directory_ready = True
        self._temperature_log_directory_error = ""
        self._temperature_session_log = TemperatureSessionLog(
            directory,
            log_interval_seconds=TEMPERATURE_LOG_INTERVAL_SECONDS,
        )
        self.settings.setValue(
            TEMPERATURE_LOG_DIRECTORY_SETTING,
            str(directory),
        )
        self.settings.setValue(
            TEMPERATURE_LOG_DIRECTORY_USER_SELECTED_SETTING,
            True,
        )
        self.settings.sync()
        self._refresh_temperature_log_directory_label()
        self._append_local_log(
            "温度日志",
            f"日志目录已更改为：{directory}；已迁移 {len(migrated)} 个历史文件",
        )
        return True

    def _prompt_for_required_temperature_log_directory(self) -> None:
        if self._temperature_log_directory_ready:
            return
        QMessageBox.warning(
            self,
            "默认D盘日志目录不可用",
            "默认日志目录无法写入。请先选择一个可写文件夹；"
            "未选定前不会连接设备，以免漏记温度日志。",
        )
        self._choose_temperature_log_directory()

    def _toggle_temperature_monitor(self) -> None:
        if self._temperature_monitor_enabled:
            self._stop_temperature_monitor()
        else:
            self._start_temperature_monitor()

    def _start_temperature_monitor(self) -> None:
        if not TEMPERATURE_MONITORING_ENABLED:
            self._append_local_log(
                "反馈",
                "温度和角度检测已临时禁用",
            )
            return
        if self._temperature_worker is not None:
            if not self._temperature_monitor_enabled and self.robot.connected:
                self._temperature_monitor_restart_pending = True
            return
        self._temperature_monitor_restart_pending = False
        self._temperature_monitor_enabled = True
        self._temperature_error_count = 0
        self._temperature_last_error = ""
        self._temperature_monitor_started_monotonic = time.monotonic()
        self._temperature_last_sample_monotonic = 0.0
        self.temperature_monitor_button.setText("停止温度和角度检测")
        self.temperature_status_label.setText("正在连接5 Hz温度和角度反馈…")
        args = self._connection_args(accept_host_key=True)
        configured_host = str(args["host"]).strip()
        profile = self.compatibility_profile
        if profile is not None:
            source_identity_host = (
                profile.identity_canonical_host
                or profile.identity_host
                or configured_host
            )
            temperature_host = (
                profile.companion_host
                or derive_cd1_aos_control_host(source_identity_host)
            )
            fallback_hosts = tuple(
                dict.fromkeys(
                    host
                    for host in (
                        source_identity_host,
                        profile.identity_host,
                        configured_host,
                    )
                    if host and host != temperature_host
                )
            )
        else:
            source_identity_host = configured_host
            temperature_host = derive_cd1_aos_control_host(configured_host)
            fallback_hosts = (configured_host,)
        pending_ownership = self._temperature_pending_remote_ownership
        if pending_ownership is not None:
            # An unresolved owner may belong to a compatibility host that is
            # not part of the newly selected connection profile.  Include it
            # only so B can confirm/terminate its exact PID; no second capture
            # may start until that succeeds.
            fallback_hosts = tuple(
                dict.fromkeys(
                    (
                        *fallback_hosts,
                        str(pending_ownership.get("capture_host") or "").strip(),
                        str(pending_ownership.get("trigger_host") or "").strip(),
                    )
                )
            )
            fallback_hosts = tuple(host for host in fallback_hosts if host)
        client = TemperatureStreamClient(
            identity_host=temperature_host,
            port=int(args["port"]),
            username=str(args["username"]),
            auth_mode=str(args["auth_mode"]),
            password=str(args["password"]),
            key_path=str(args["key_path"]),
            known_hosts_path=self.robot.known_hosts_path,
            sudo_password=self.sudo_edit.text(),
            source_identity_host=source_identity_host,
            fallback_hosts=fallback_hosts,
            sample_interval=0.2,
            stale_timeout=3.0,
            process_tap_source_path=self.process_temperature_source_path,
            exclusive_feedback_collector=True,
        )
        if pending_ownership is not None:
            client.adopt_pending_remote_ownership(pending_ownership)
        worker = TemperatureMonitorWorker(client)
        self._temperature_tracker.reset()
        self._temperature_worker = worker
        worker.start()
        self._append_local_log(
            "反馈",
            "温度和角度检测已启动：自动兼容单机/分体节点，"
            "同一时刻仅1条只读采集，5 Hz完整16路刷新；首帧作为相对角度零点",
        )

    def _stop_temperature_monitor(self, silent: bool = False) -> None:
        worker = self._temperature_worker
        if not self._temperature_monitor_enabled and worker is None:
            return
        self._temperature_monitor_enabled = False
        self._temperature_monitor_restart_pending = False
        if worker is not None:
            worker.stop()
        self.temperature_monitor_button.setText("启动温度和角度检测")
        self.temperature_status_label.setText("已停止；历史记录已保留")
        self._clear_temperature_labels()
        if not silent:
            self._append_local_log("反馈", "温度和角度检测已停止；历史记录已保留")

    def _apply_temperature_snapshot(
        self, snapshot: TrackedJointFeedbackSnapshot
    ) -> None:
        self._temperature_last_sample_monotonic = time.monotonic()
        threshold = self.temperature_warning_celsius
        observed_temperatures: list[float] = []
        hot_readings: list[str] = []
        hottest_observation: tuple[tuple[int, int], str, float] | None = None
        for key, label in self.temperature_labels.items():
            tracked = snapshot.joints.get(key)
            if tracked is None:
                label.setText(
                    f"{compact_axis_display_name(*key)}  角 --°\n"
                    "电 --°C  驱 --°C"
                )
                label.setToolTip(
                    "主界面数据：绝对角度、电机温度、驱动器温度\n"
                    "当前尚未收到该关节的完整反馈。"
                )
                label.setStyleSheet("")
                continue
            reading = tracked.raw
            observed_temperatures.extend(
                (reading.motor_celsius, reading.driver_celsius)
            )
            for sensor_name, value in (
                ("电机", reading.motor_celsius),
                ("驱动器", reading.driver_celsius),
            ):
                if hottest_observation is None or value > hottest_observation[2]:
                    hottest_observation = (key, sensor_name, value)
            label.setText(
                f"{compact_axis_display_name(*key)}  "
                f"角 {math.degrees(reading.position_rad):+.1f}°\n"
                f"电 {reading.motor_celsius:.1f}°C  "
                f"驱 {reading.driver_celsius:.1f}°C"
            )
            label.setToolTip(
                f"{axis_display_name(*key)}\n"
                f"绝对角度：{math.degrees(reading.position_rad):+.3f}°\n"
                "相对本次首帧："
                f"{math.degrees(tracked.displacement_from_start_rad):+.3f}°\n"
                f"电机温度：{reading.motor_celsius:.1f}°C\n"
                f"驱动器温度：{reading.driver_celsius:.1f}°C"
            )
            hot = max(reading.motor_celsius, reading.driver_celsius) >= threshold
            label.setStyleSheet("color: #F3B65A; font-weight: 600;" if hot else "")
            if reading.motor_celsius >= threshold:
                hot_readings.append(
                    f"{axis_display_name(*key)} 电机 {reading.motor_celsius:.1f}°C"
                )
            if reading.driver_celsius >= threshold:
                hot_readings.append(
                    f"{axis_display_name(*key)} 驱动 {reading.driver_celsius:.1f}°C"
                )
        if observed_temperatures:
            self.robot.update_reference_temperature(max(observed_temperatures))
        # Safety evaluation must precede every report/history disk write.  A
        # full or failing disk can degrade the report, never delay a 100°C or
        # configured high-temperature stop.
        self._apply_global_hard_temperature_limit(
            observed_temperatures,
            hottest_observation=hottest_observation,
        )
        self._record_timed_run_feedback(snapshot)
        self._update_temperature_alarm(
            observed_temperatures,
            hot_readings,
            hottest_observation=hottest_observation,
        )
        local_time = snapshot.captured_at.astimezone().strftime("%H:%M:%S")
        self.temperature_status_label.setText(
            f"{snapshot.control_host} · 温度+角度 16/16 · 5 Hz · {local_time}"
        )
        self._append_temperature_history(snapshot)

    def _record_timed_run_feedback(
        self, snapshot: TrackedJointFeedbackSnapshot
    ) -> None:
        self._record_inspection_feedback(snapshot)
        session = self._timed_run_session
        if not self._timed_run_active or session is None or session.finalized:
            return

        dedicated_log = self._timed_run_temperature_log
        if dedicated_log is not None:
            try:
                dedicated_log.record_if_due(snapshot)
            except (OSError, ValueError) as exc:
                self._record_timed_run_event(
                    "run_temperature_log_error",
                    severity="error",
                    message=f"本次运行温度曲线写入失败：{exc}",
                    session=session,
                )
                try:
                    dedicated_log.close("write_error")
                except OSError:
                    pass
                self._timed_run_temperature_log = None

        identity = (
            snapshot.source_timestamp_ns,
            snapshot.source_frame_id,
            snapshot.captured_at.isoformat(),
        )
        if identity == self._timed_run_last_feedback_identity:
            return

        now_ns = time.monotonic_ns()
        next_due = self._timed_run_feedback_next_due_ns
        if next_due is None:
            next_due = now_ns
        coverage_limit_ns = self._timed_run_feedback_coverage_limit_ns(session)
        if coverage_limit_ns is not None and now_ns >= coverage_limit_ns:
            return
        # Stability accounting is intentionally passive and limited to 1 Hz.
        # It observes data already used by the UI and never sends a probe or
        # adds work to the controller command path.
        if now_ns < next_due:
            return
        one_second_ns = 1_000_000_000
        grace_ns = 500_000_000
        try:
            while (
                next_due + grace_ns < now_ns
                and (
                    coverage_limit_ns is None
                    or next_due < coverage_limit_ns
                )
            ):
                session.record_feedback_missing(
                    "被动温度/角度记录点缺失",
                    captured_ns=next_due,
                )
                next_due += one_second_ns
            if (
                coverage_limit_ns is not None
                and next_due >= coverage_limit_ns
            ):
                self._timed_run_feedback_next_due_ns = next_due
                return
            samples = {
                f"L{axis[0]}J{axis[1]}": {
                    "angle_deg": math.degrees(tracked.raw.position_rad),
                    "motor_celsius": tracked.raw.motor_celsius,
                    "driver_celsius": tracked.raw.driver_celsius,
                }
                for axis, tracked in snapshot.joints.items()
            }
            session.record_feedback(samples, captured_ns=now_ns)
            self._timed_run_last_feedback_identity = identity
            self._timed_run_feedback_next_due_ns = next_due + one_second_ns
        except (OSError, ValueError, TypeError) as exc:
            self._append_local_log(
                "运行报告",
                f"增量温度/角度统计写入失败：{exc}",
            )

    def _record_inspection_feedback(
        self,
        snapshot: TrackedJointFeedbackSnapshot,
    ) -> None:
        session = self._inspection_session
        if not self._inspection_active or session is None or session.finalized:
            return
        dedicated_log = self._inspection_temperature_log
        if dedicated_log is not None:
            try:
                dedicated_log.record_if_due(snapshot)
            except (OSError, ValueError) as exc:
                try:
                    session.record_event(
                        "temperature_log_error",
                        severity="error",
                        message=f"一键检测2秒温度/角度日志写入失败：{exc}",
                    )
                except (OSError, RuntimeError, ValueError):
                    pass
                try:
                    dedicated_log.close("write_error")
                except OSError:
                    pass
                self._inspection_temperature_log = None

        if session.active_phase_index is None:
            return
        identity = (
            snapshot.source_timestamp_ns,
            snapshot.source_frame_id,
            snapshot.captured_at.isoformat(),
        )
        if identity == self._inspection_last_feedback_identity:
            return
        now_ns = time.monotonic_ns()
        phase_deadline_ns = session.active_phase_deadline_ns
        if phase_deadline_ns is not None and now_ns >= phase_deadline_ns:
            return
        next_due = self._inspection_feedback_next_due_ns
        if next_due is None:
            next_due = now_ns
        if now_ns < next_due:
            return
        one_second_ns = 1_000_000_000
        grace_ns = 500_000_000
        try:
            while (
                next_due + grace_ns < now_ns
                and (phase_deadline_ns is None or next_due < phase_deadline_ns)
            ):
                session.record_feedback_missing(
                    "被动温度/角度固定1Hz记录点缺失",
                    captured_ns=next_due,
                )
                next_due += one_second_ns
            samples = {
                f"L{leg}J{joint}": {
                    "angle_deg": math.degrees(tracked.raw.position_rad),
                    "motor_celsius": tracked.raw.motor_celsius,
                    "driver_celsius": tracked.raw.driver_celsius,
                }
                for (leg, joint), tracked in snapshot.joints.items()
            }
            session.record_feedback(samples, captured_ns=now_ns)
            self._inspection_last_feedback_identity = identity
            self._inspection_feedback_next_due_ns = next_due + one_second_ns
        except (OSError, RuntimeError, TypeError, ValueError) as exc:
            self._append_local_log("一键检测报告", f"反馈统计写入失败：{exc}")

    def _record_inspection_missing_if_due(self) -> None:
        session = self._inspection_session
        next_due = self._inspection_feedback_next_due_ns
        if (
            not self._inspection_active
            or session is None
            or session.finalized
            or session.active_phase_index is None
            or next_due is None
        ):
            return
        now_ns = time.monotonic_ns()
        phase_deadline_ns = session.active_phase_deadline_ns
        effective_now_ns = (
            now_ns if phase_deadline_ns is None else min(now_ns, phase_deadline_ns)
        )
        one_second_ns = 1_000_000_000
        grace_ns = 500_000_000
        try:
            while (
                next_due + grace_ns < effective_now_ns
                and (phase_deadline_ns is None or next_due < phase_deadline_ns)
            ):
                session.record_feedback_missing(
                    "被动温度/角度固定1Hz记录点缺失",
                    captured_ns=next_due,
                )
                next_due += one_second_ns
            self._inspection_feedback_next_due_ns = next_due
        except (OSError, RuntimeError, ValueError) as exc:
            self._append_local_log("一键检测报告", f"反馈缺失记录失败：{exc}")

    def _flush_inspection_feedback_slots(self, *, ended_ns: int) -> None:
        session = self._inspection_session
        next_due = self._inspection_feedback_next_due_ns
        if session is None or session.finalized or next_due is None:
            return
        phase_deadline_ns = session.active_phase_deadline_ns
        limit_ns = ended_ns if phase_deadline_ns is None else min(ended_ns, phase_deadline_ns)
        try:
            while next_due < limit_ns:
                session.record_feedback_missing(
                    "结束前固定1Hz记录点缺失",
                    captured_ns=next_due,
                )
                next_due += 1_000_000_000
            self._inspection_feedback_next_due_ns = next_due
        except (OSError, RuntimeError, ValueError) as exc:
            self._append_local_log("一键检测报告", f"最终反馈槽补齐失败：{exc}")

    def _finish_inspection_reporting(
        self,
        stop_reason: str,
        *,
        stop_confirmed: bool,
        stop_confirmed_ns: int | None = None,
    ) -> dict[str, Any] | None:
        self.countdown_display_timer.stop()
        session = self._inspection_session
        if session is None:
            return None
        ended_ns = time.monotonic_ns()
        process_confirmed_ns = (
            ended_ns if stop_confirmed_ns is None else int(stop_confirmed_ns)
        )
        dedicated_log = self._inspection_temperature_log
        temperature_path = dedicated_log.path if dedicated_log is not None else None
        if dedicated_log is not None:
            try:
                dedicated_log.close(stop_reason)
            except OSError as exc:
                try:
                    session.record_event(
                        "temperature_log_error",
                        severity="error",
                        message=f"一键检测温度/角度日志收尾失败：{exc}",
                    )
                except (OSError, RuntimeError, ValueError):
                    pass
        self._flush_inspection_feedback_slots(ended_ns=ended_ns)
        if self._inspection_stop_requested_ns is not None and not session.finalized:
            try:
                session.record_event(
                    "control_process_stop_confirmation",
                    severity="info" if stop_confirmed else "error",
                    message=(
                        "控制进程停止已确认；未验证机械关节停稳"
                        if stop_confirmed
                        else "控制进程停止未确认；未验证机械关节停稳"
                    ),
                    data={
                        "ctrl_c_to_process_response_seconds": max(
                            0.0,
                            (process_confirmed_ns - self._inspection_stop_requested_ns)
                            / 1_000_000_000.0,
                        )
                    },
                    captured_ns=ended_ns,
                )
            except (OSError, RuntimeError, ValueError):
                pass
        report: dict[str, Any] | None = None
        try:
            materialization_error: Exception | None = None
            for attempt in range(2):
                try:
                    report = dict(
                        session.finalize(
                            stop_reason=stop_reason,
                            stop_confirmed=stop_confirmed,
                            ended_ns=ended_ns,
                            temperature_log_path=temperature_path,
                            motion_log_path=self._motion_log_path,
                        )
                    )
                    break
                except (OSError, RuntimeError, ValueError) as exc:
                    materialization_error = exc
                    if attempt == 0:
                        self._append_local_log(
                            "一键检测报告",
                            f"Excel/JSON报告物化首次失败，正在补写：{exc}",
                        )
            if report is None:
                assert materialization_error is not None
                raise materialization_error
            self._inspection_report = report
            self._append_local_log(
                "一键检测报告",
                f"{report.get('test_name')}结果={report.get('result')}；"
                f"Excel={report.get('excel_path')}；JSON={report.get('json_path')}",
            )
        except (OSError, RuntimeError, ValueError) as exc:
            self._append_local_log("一键检测报告", f"报告收尾失败：{exc}")
        try:
            self._timed_run_awake_guard.release()
        except TimedRunPowerError as exc:
            self._append_local_log("一键检测", f"Windows防休眠状态恢复失败：{exc}")
        display_name = self._inspection_display_name()
        self._inspection_cancel_event.set()
        self._inspection_launch_in_progress = False
        self._inspection_active = False
        self._inspection_session = None
        self._inspection_sequence = None
        self._inspection_temperature_log = None
        self._inspection_feedback_next_due_ns = None
        self._inspection_last_feedback_identity = None
        self._inspection_previous_robot_running = False
        self._inspection_waiting_for_connection = False
        self._inspection_stop_requested_ns = None
        self._inspection_high_temperature_recorded = False
        self._inspection_phases = ()
        self._inspection_generation += 1
        self.countdown_status_label.setText(f"{display_name}已结束 · 下次仍可一键启动")
        self.countdown_status_label.setStyleSheet("color: #7F90A9; font-weight: 600;")
        self._update_controls()
        return report

    def _record_timed_run_missing_if_due(self) -> None:
        session = self._timed_run_session
        next_due = self._timed_run_feedback_next_due_ns
        if (
            not self._timed_run_active
            or session is None
            or session.finalized
            or next_due is None
        ):
            return
        now_ns = time.monotonic_ns()
        coverage_limit_ns = self._timed_run_feedback_coverage_limit_ns(session)
        effective_now_ns = (
            now_ns
            if coverage_limit_ns is None
            else min(now_ns, coverage_limit_ns)
        )
        one_second_ns = 1_000_000_000
        grace_ns = 500_000_000
        try:
            while (
                next_due + grace_ns < effective_now_ns
                and (
                    coverage_limit_ns is None
                    or next_due < coverage_limit_ns
                )
            ):
                session.record_feedback_missing(
                    "被动温度/角度记录点缺失",
                    captured_ns=next_due,
                )
                next_due += one_second_ns
            self._timed_run_feedback_next_due_ns = next_due
        except (OSError, ValueError) as exc:
            self._append_local_log("运行报告", f"反馈缺失记录失败：{exc}")

    def _timed_run_feedback_coverage_limit_ns(
        self,
        session: TimedRunStabilitySession,
    ) -> int | None:
        """Return the exclusive end of the passive 1 Hz coverage grid."""

        limits: list[int] = []
        planned_seconds = session.planned_seconds
        if isinstance(planned_seconds, (int, float)) and not isinstance(
            planned_seconds,
            bool,
        ):
            limits.append(
                session.start_ns
                + round(planned_seconds * 1_000_000_000)
            )
        if self._timed_run_stop_requested_ns is not None:
            limits.append(max(session.start_ns, self._timed_run_stop_requested_ns))
        return min(limits) if limits else None

    def _flush_timed_run_feedback_slots(
        self,
        session: TimedRunStabilitySession,
        *,
        ended_ns: int,
    ) -> None:
        """Fill the fixed [start, end) 1 Hz grid before final report freeze."""

        next_due = self._timed_run_feedback_next_due_ns
        if next_due is None or session.finalized:
            return
        limit_ns = max(session.start_ns, int(ended_ns))
        coverage_limit_ns = self._timed_run_feedback_coverage_limit_ns(session)
        if coverage_limit_ns is not None:
            limit_ns = min(limit_ns, coverage_limit_ns)
        one_second_ns = 1_000_000_000
        try:
            while next_due < limit_ns:
                session.record_feedback_missing(
                    "被动温度/角度固定1Hz记录点缺失",
                    captured_ns=next_due,
                )
                next_due += one_second_ns
            self._timed_run_feedback_next_due_ns = next_due
        except (OSError, ValueError) as exc:
            self._append_local_log(
                "运行报告",
                f"最终反馈槽补齐失败：{exc}",
            )

    def _apply_global_hard_temperature_limit(
        self,
        observed_temperatures: list[float],
        *,
        hottest_observation: tuple[tuple[int, int], str, float] | None = None,
    ) -> None:
        session = self._timed_run_session
        # This safety path is deliberately independent from the editable alarm
        # and from countdown adoption.  Missing/failed reads contribute no
        # values, so they cannot be mistaken for an over-temperature event.
        valid_temperatures = [
            float(value)
            for value in observed_temperatures
            if isinstance(value, (int, float)) and math.isfinite(float(value))
        ]
        if (
            not self.robot.running
            or not valid_temperatures
            or max(valid_temperatures) <= TEMPERATURE_HARD_STOP_CELSIUS
            or self._stop_in_progress
        ):
            return
        maximum = max(valid_temperatures)
        axis_code = ""
        sensor_name = ""
        display_name = ""
        if hottest_observation is not None:
            (leg, joint), sensor_name, observed_value = hottest_observation
            if math.isclose(observed_value, maximum, abs_tol=0.01):
                axis_code = f"L{leg}J{joint}"
                display_name = axis_display_name(leg, joint)
        if not self._cancel_active_inspection_sequence(
            "high_temperature", disconnect_after=True
        ):
            self._request_test_stop("high_temperature", disconnect_after=True)
        if session is not None and not session.finalized:
            self._record_timed_run_event(
                "high_temperature",
                severity="error",
                message=(
                    f"{display_name} {sensor_name}最高温度{maximum:.1f}°C，"
                    f"超过不可提高的{TEMPERATURE_HARD_STOP_CELSIUS:.0f}°C硬上限"
                    if display_name
                    else f"运行最高温度{maximum:.1f}°C，超过不可提高的"
                    f"{TEMPERATURE_HARD_STOP_CELSIUS:.0f}°C硬上限"
                ),
                data={
                    "axis": axis_code,
                    "sensor": sensor_name,
                    "maximum_celsius": maximum,
                    "hard_limit_celsius": TEMPERATURE_HARD_STOP_CELSIUS,
                },
                session=session,
            )
        self._append_local_log(
            "高温保护",
            f"运行中检测到 {maximum:.1f}°C（硬上限"
            f"{TEMPERATURE_HARD_STOP_CELSIUS:.0f}°C），正在安全停止；"
            "确认退出后将断开连接。",
        )

    def _apply_timed_hard_temperature_limit(
        self,
        observed_temperatures: list[float],
        *,
        hottest_observation: tuple[tuple[int, int], str, float] | None = None,
    ) -> None:
        """Compatibility shim for callers predating the global hard limit."""
        self._apply_global_hard_temperature_limit(
            observed_temperatures,
            hottest_observation=hottest_observation,
        )

    def _update_temperature_alarm(
        self,
        observed_temperatures: list[float],
        hot_readings: list[str],
        *,
        hottest_observation: tuple[tuple[int, int], str, float] | None = None,
    ) -> None:
        if hot_readings:
            detail = "；".join(hot_readings)
            newly_active = not self._temperature_alarm_active
            self._temperature_alarm_active = True
            self._temperature_alarm_max_celsius = max(observed_temperatures)
            if newly_active:
                self._temperature_alarm_stop_requested = False
                self._append_local_log(
                    "高温保护",
                    f"达到 {self.temperature_warning_celsius:.0f}°C 报警阈值：{detail}",
                )
            self._refresh_temperature_alarm_button()
            inspection_session = self._inspection_session
            if (
                self._inspection_active
                and inspection_session is not None
                and not inspection_session.finalized
                and not self._inspection_high_temperature_recorded
            ):
                try:
                    hottest_axis = None
                    if hottest_observation is not None:
                        (hot_leg, hot_joint), _sensor, hot_value = hottest_observation
                        if math.isclose(
                            hot_value,
                            max(observed_temperatures),
                            abs_tol=0.01,
                        ):
                            hottest_axis = f"L{hot_leg}J{hot_joint}"
                    inspection_session.mark_high_temperature(
                        maximum_celsius=max(observed_temperatures),
                        configured_limit_celsius=self.temperature_warning_celsius,
                        detail=(
                            f"达到用户设置的预警阈值"
                            f"{self.temperature_warning_celsius:.0f}°C：{detail}"
                        ),
                        axis=hottest_axis,
                    )
                except (OSError, RuntimeError, ValueError) as exc:
                    # Report I/O must never suppress the actual safety stop.
                    self._append_local_log(
                        "一键检测报告",
                        f"高温事件写入报告失败，但仍立即停止：{exc}",
                    )
                self._inspection_high_temperature_recorded = True
                if self._cancel_active_inspection_sequence("high_temperature"):
                    self._temperature_alarm_stop_requested = True
                elif self.robot.running and not self._stop_in_progress:
                    self._temperature_alarm_stop_requested = True
                    self._request_test_stop("high_temperature")
                elif not self.robot.running:
                    generation = self._inspection_generation
                    QTimer.singleShot(
                        0,
                        lambda: self._inspection_prestart_failed(
                            generation,
                            "high_temperature",
                            RobotError("预热期间达到高温阈值，未发送运动指令"),
                        ),
                    )
            session = self._timed_run_session
            if (
                self._timed_run_active
                and session is not None
                and not session.finalized
                and not self._temperature_alarm_run_failure_recorded
            ):
                axis_code = ""
                sensor_name = ""
                if hottest_observation is not None:
                    (leg, joint), sensor_name, observed_value = hottest_observation
                    if math.isclose(
                        observed_value,
                        max(observed_temperatures),
                        abs_tol=0.01,
                    ):
                        axis_code = f"L{leg}J{joint}"
                self._temperature_alarm_run_failure_recorded = (
                    self._record_timed_run_event(
                        "high_temperature",
                        severity="error",
                        message=(
                            f"达到用户设置的预警阈值"
                            f"{self.temperature_warning_celsius:.0f}°C："
                            + "；".join(hot_readings)
                        ),
                        data={
                            "maximum_celsius": max(observed_temperatures),
                            "configured_limit_celsius": (
                                self.temperature_warning_celsius
                            ),
                            "axis": axis_code,
                            "sensor": sensor_name,
                            "hot_readings": list(hot_readings),
                        },
                        session=session,
                    )
                )
            if (
                self.temperature_alarm_auto_stop
                and self.robot.running
                and not self._stop_in_progress
                and not self._temperature_alarm_stop_requested
            ):
                self._temperature_alarm_stop_requested = True
                self._append_local_log(
                    "高温保护",
                    "已触发自动停止；温度恢复后不会自动重新启动测试",
                )
                self._request_test_stop(
                    "high_temperature",
                    disconnect_after=self._countdown_adopted_seconds is not None,
                )
            return

        # A complete frame contains exactly 16 motor and 16 driver values.
        # Missing feedback must not be mistaken for proof that an alarm cleared.
        if len(observed_temperatures) != 32:
            return
        if self._temperature_alarm_active:
            self._append_local_log(
                "高温保护",
                f"全部32路温度已低于 {self.temperature_warning_celsius:.0f}°C，报警解除",
            )
        self._reset_temperature_alarm_state()

    def _reset_temperature_alarm_state(self) -> None:
        self._temperature_alarm_active = False
        self._temperature_alarm_max_celsius = None
        self._temperature_alarm_stop_requested = False
        self._refresh_temperature_alarm_button()

    def _clear_temperature_labels(self) -> None:
        for (leg, joint), label in self.temperature_labels.items():
            label.setText(
                f"{compact_axis_display_name(leg, joint)}  角 --°\n"
                "电 --°C  驱 --°C"
            )
            label.setToolTip(
                "主界面数据：绝对角度、电机温度、驱动器温度\n"
                "相对本次监测首帧的角度变化会显示在这里。"
            )
            label.setStyleSheet("")
        self._reset_temperature_alarm_state()

    def _append_temperature_history(
        self, snapshot: TrackedJointFeedbackSnapshot
    ) -> None:
        try:
            self._temperature_session_log.record_if_due(snapshot)
            self._temperature_history_error_reported = False
        except (OSError, ValueError) as exc:
            if not self._temperature_history_error_reported:
                self._append_local_log("反馈", f"温度和角度历史写入失败：{exc}")
                self._temperature_history_error_reported = True

    def _begin_temperature_session_log(self, control_host: str) -> bool:
        if self._temperature_session_log.is_open:
            self._end_temperature_session_log("new_connection")
        try:
            path = self._temperature_session_log.start(control_host)
            self._temperature_history_error_reported = False
            self._append_local_log(
                "温度日志",
                f"连接后已自动创建：{path}；5 Hz检测，每2秒记录完整16路。",
            )
            return True
        except OSError as exc:
            self._temperature_history_error_reported = True
            self._temperature_log_directory_ready = False
            self._temperature_log_directory_error = str(exc)
            self._refresh_temperature_log_directory_label()
            self._append_local_log("温度日志", f"会话日志创建失败：{exc}")
            try:
                self.robot.disconnect()
            except Exception as disconnect_exc:
                self._append_local_log(
                    "温度日志",
                    f"日志失败后的自动断开也失败：{disconnect_exc}",
                )
            self.deployed = False
            self.preflight_ok = False
            self._update_controls()
            QMessageBox.critical(
                self,
                "无法创建温度日志",
                "连接已自动断开，避免出现未记录的检测会话。\n\n"
                f"当前目录：{self.temperature_log_dir}\n{exc}\n\n"
                "请选择新的日志目录后重新连接。",
            )
            return False

    def _end_temperature_session_log(self, reason: str) -> None:
        if not self._temperature_session_log.is_open:
            return
        path = self._temperature_session_log.path
        try:
            self._temperature_session_log.close(reason)
            self._append_local_log(
                "温度日志",
                f"会话日志已保存：{path}",
            )
        except OSError as exc:
            self._append_local_log("温度日志", f"会话日志收尾失败：{exc}")

    def _show_temperature_history(self) -> None:
        def choose_directory(parent: QWidget) -> Path | None:
            if self._choose_temperature_log_directory(parent=parent):
                return self.temperature_log_dir
            return None

        dialog = TemperatureLogViewerDialog(
            self.temperature_log_dir,
            self,
            warning_threshold_celsius=self.temperature_warning_celsius,
            choose_directory=choose_directory,
        )
        dialog.showMaximized()
        dialog.exec_()

    def _build_log_card(self) -> QFrame:
        card, layout = self._card("实时日志")
        self.log_view = QTextEdit()
        self.log_view.setObjectName("LogView")
        self.log_view.setReadOnly(True)
        self.log_view.document().setMaximumBlockCount(4000)
        layout.addWidget(self.log_view, 1)
        clear_button = QPushButton("清空显示")
        clear_button.clicked.connect(self.log_view.clear)
        clear_button.setMaximumWidth(110)
        layout.addWidget(clear_button, 0, Qt.AlignRight)
        return card

    def _load_archive_info(self) -> None:
        package = self.runtime_package
        if package is None:
            self.payload_label.setText(
                "CD1运行包不可用：" + self.runtime_package_error
            )
            return
        self.payload_label.setText(
            "CD1 Runtime 7 · AArch64 / ARM64 Linux · 独立腿/关节临时参数运行"
        )
        self._append_local_log(
            "本地包",
            f"已校验 {package.directory}；binary="
            f"{package.file_sha256['swing_leg_run'][:12]}…；"
            f"ini={package.file_sha256['swing_leg_run.ini'][:12]}…",
        )

    def _load_connection_defaults(self, settings_path: Path | None) -> None:
        defaults = dict(BUILTIN_CD1_CONNECTION_DEFAULTS)
        default_source = "EXE 内置初始配置"
        if settings_path is not None:
            try:
                external = load_cd1_connection_defaults(settings_path)
            except ConnectionDefaultsError:
                pass
            else:
                defaults.update(
                    {
                        "identity_host": external["identity_host"],
                        "port": external["port"],
                        "username": external["username"],
                        "auth_mode": "password",
                        "ssh_password": external["ssh_password"],
                        "sudo_password": external["sudo_password"],
                    }
                )
                default_source = "外部初始配置"

        # Environment/entry-point overrides are first-run defaults only.  A
        # profile that has actually connected successfully always wins.
        if self.connection_host_override:
            defaults["identity_host"] = self.connection_host_override
        if self.remote_dir_override:
            defaults["remote_dir"] = self.remote_dir_override

        profile_saved = self.settings.value(
            "connection/profile_saved",
            False,
            type=bool,
        )
        if profile_saved:
            profile = {
                "host": self.settings.value(
                    "connection/host", defaults["identity_host"], type=str
                ),
                "port": self.settings.value(
                    "connection/port", defaults["port"], type=int
                ),
                "username": self.settings.value(
                    "connection/user", defaults["username"], type=str
                ),
                "auth_mode": self.settings.value(
                    "connection/auth", defaults["auth_mode"], type=str
                ),
                "ssh_password": self.settings.value(
                    "connection/ssh_password",
                    defaults["ssh_password"],
                    type=str,
                ),
                "sudo_password": self.settings.value(
                    "connection/sudo_password",
                    defaults["sudo_password"],
                    type=str,
                ),
                "key_path": self.settings.value(
                    "connection/key_path", defaults["key_path"], type=str
                ),
                "remote_dir": self.settings.value(
                    "connection/remote_dir", defaults["remote_dir"], type=str
                ),
            }
            source_text = "用户上次连接成功的配置"
        else:
            profile = {
                "host": defaults["identity_host"],
                "port": defaults["port"],
                "username": defaults["username"],
                "auth_mode": defaults["auth_mode"],
                "ssh_password": defaults["ssh_password"],
                "sudo_password": defaults["sudo_password"],
                "key_path": defaults["key_path"],
                "remote_dir": defaults["remote_dir"],
            }
            source_text = default_source

        self.host_edit.setText(str(profile["host"]).strip())
        self.port_spin.setValue(int(profile["port"]))
        self.user_edit.setText(str(profile["username"]).strip())
        auth_index = self.auth_combo.findData(str(profile["auth_mode"]))
        if auth_index < 0:
            auth_index = self.auth_combo.findData("password")
        if auth_index >= 0:
            self.auth_combo.setCurrentIndex(auth_index)
        self.password_edit.setText(str(profile["ssh_password"]))
        self.sudo_edit.setText(str(profile["sudo_password"]))
        self.key_edit.setText(str(profile["key_path"]).strip())
        self.remote_dir_edit.setText(str(profile["remote_dir"]).strip())
        self.connection_source_label.setText(f"连接配置：{source_text}")

    def _load_settings(self) -> None:
        def safe_number(
            key: str,
            default: float,
            minimum: float,
            maximum: float,
        ) -> float:
            """Read one remembered number without letting damaged settings abort startup."""
            raw = self.settings.value(key, default)
            try:
                value = float(raw)
            except (TypeError, ValueError, OverflowError):
                value = float(default)
            if not math.isfinite(value):
                value = float(default)
            return max(minimum, min(maximum, value))

        parameter_names = (
            "kp", "kd", "kp1", "kd1",
            "kp_hipx", "kd_hipx", "kp_hipy", "kd_hipy",
            "kp_knee", "kd_knee", "kp_foot", "kd_foot",
            "swing_frequency",
            "amplitude0", "offset0", "phase0",
            "amplitude1", "offset1", "phase1",
            "amplitude2", "offset2", "phase2",
            "amplitude3", "offset3", "phase3",
        )
        for model in DEVICE_MODELS:
            model_defaults = self.parameter_dialog.profile_defaults[model]
            loaded: dict[str, float] = {}
            for name in parameter_names:
                minimum, maximum = PARAMETER_LIMITS[name]
                scoped_key = f"runtime7/{model.lower()}/{name}"
                # Upgrade old, unscoped settings as CD1 only. M20S must not
                # inherit tuned CD1 values merely because the app was updated.
                key = (
                    scoped_key
                    if self.settings.contains(scoped_key)
                    or model == DEVICE_MODEL_M20S
                    else f"runtime7/{name}"
                )
                loaded[name] = safe_number(
                    key, model_defaults[name], minimum, maximum
                )
            self.parameter_dialog.restore_model(model, loaded)
        self.parameter_dialog.set_current_model(
            str(self.settings.value("runtime7/device_model", DEVICE_MODEL_CD1))
        )
        defaults = self.parameter_dialog.values()
        saved_count = safe_number(
            "motion/factory_cycle_count", 1.0, 1.0, 200_000.0
        )
        defaults["cycle_count"] = int(saved_count)
        defaults["wheel_speed"] = safe_number(
            "motion/wheel_speed", 0.05, 0.01, 0.25
        )
        self.parameter_dialog.restore(defaults)
        self._apply_device_model_ui()
        # A physical fixture acknowledgement is scoped to the current app
        # session and connected robot.  Never restore it from a previous run.
        self.settings.remove("motion/test_environment")
        self.test_environment_combo.blockSignals(True)
        self.test_environment_combo.setCurrentIndex(0)
        self.test_environment_combo.blockSignals(False)
        # Every application start begins with the explicit all-off INI state:
        # mask 0x0 and all 16 per-leg joint switches at zero.  Saved tuning
        # values are retained, but motion axes are never restored implicitly.
        self._updating_motion_selection = True
        try:
            for button in self.leg_buttons:
                button.setChecked(False)
            for button in self.joint_buttons:
                button.setChecked(False)
        finally:
            self._updating_motion_selection = False
        self._apply_motion_selection_rules()
        self._fixture_selection_signature = (
            self._current_motion_selection_signature()
        )

    def _apply_device_model_ui(self) -> None:
        model = self.parameter_dialog.current_model
        self.setWindowTitle(f"{model} Runtime7 · 关节测试控制台")
        self.title_label.setText(f"{model} 关节测试工具")
        self.parameter_button.setText("参数设置…")
        self.parameter_button.setToolTip(
            f"当前为{model}模式；断开连接后可在参数窗口切换CD1/M20S"
        )
        if hasattr(self, "payload_label"):
            self.payload_label.setText(
                f"Runtime7 · {model}模式 · 本地运行包固定为 CD1\\7"
            )

    def _save_settings(self) -> None:
        parameter_names = (
            "kp", "kd", "kp1", "kd1",
            "kp_hipx", "kd_hipx", "kp_hipy", "kd_hipy",
            "kp_knee", "kd_knee", "kp_foot", "kd_foot",
            "swing_frequency",
            "amplitude0", "offset0", "phase0",
            "amplitude1", "offset1", "phase1",
            "amplitude2", "offset2", "phase2",
            "amplitude3", "offset3", "phase3",
        )
        for model in DEVICE_MODELS:
            model_values = self.parameter_dialog.runtime_values_for_model(model)
            for name in parameter_names:
                self.settings.setValue(
                    f"runtime7/{model.lower()}/{name}", model_values[name]
                )
        cd1_values = self.parameter_dialog.runtime_values_for_model(
            DEVICE_MODEL_CD1
        )
        for name in parameter_names:
            self.settings.setValue(f"runtime7/{name}", cd1_values[name])
        self.settings.setValue(
            "runtime7/device_model", self.parameter_dialog.current_model
        )
        self.settings.setValue(
            "motion/factory_cycle_count", self.parameter_dialog.cycle_count_spin.value()
        )
        self.settings.setValue(
            "motion/wheel_speed", self.parameter_dialog.wheel_speed_spin.value()
        )
        self.settings.remove("motion/test_environment")
        self.settings.setValue("motion/factory_mode", self.motion_mode_combo.currentData())
        self.settings.setValue("motion/factory_legs", ",".join(map(str, self._selected_legs())))
        self.settings.setValue("motion/factory_joints", ",".join(map(str, self._selected_joints())))
        # The Save button is an explicit persistence action.  Flush now so a
        # power loss, forced process close, or a concurrently opened newer EXE
        # cannot observe the previous parameter profile.
        self.settings.sync()

    def _current_connection_profile(self) -> dict[str, Any]:
        return {
            "host": self.host_edit.text().strip(),
            "port": self.port_spin.value(),
            "username": self.user_edit.text().strip(),
            "auth_mode": self.auth_combo.currentData(),
            "ssh_password": self.password_edit.text(),
            "sudo_password": self.sudo_edit.text(),
            "key_path": self.key_edit.text().strip(),
            "remote_dir": self.remote_dir_edit.text().strip(),
        }

    def _save_connection_settings(self, profile: Mapping[str, Any]) -> None:
        """Persist only a profile whose connection workflow succeeded."""

        self.settings.setValue("connection/host", str(profile["host"]).strip())
        self.settings.setValue("connection/port", int(profile["port"]))
        self.settings.setValue(
            "connection/user", str(profile["username"]).strip()
        )
        self.settings.setValue(
            "connection/auth", str(profile["auth_mode"])
        )
        self.settings.setValue(
            "connection/ssh_password", str(profile["ssh_password"])
        )
        self.settings.setValue(
            "connection/sudo_password", str(profile["sudo_password"])
        )
        self.settings.setValue(
            "connection/key_path", str(profile["key_path"]).strip()
        )
        self.settings.setValue(
            "connection/remote_dir", str(profile["remote_dir"]).strip()
        )
        self.settings.setValue("connection/profile_saved", True)
        self.settings.sync()
        self.connection_source_label.setText(
            "连接配置：用户上次连接成功的配置"
        )

    def _auth_changed(self) -> None:
        mode = self.auth_combo.currentData()
        self.key_row_widget.setVisible(mode == "key")
        self.password_label.setVisible(mode != "agent")
        self.password_edit.setVisible(mode != "agent")
        self.password_label.setText("私钥口令（可选）" if mode == "key" else "SSH 密码")

    def _browse_key(self) -> None:
        filename, _ = QFileDialog.getOpenFileName(self, "选择 SSH 私钥", str(Path.home()), "所有文件 (*)")
        if filename:
            self.key_edit.setText(filename)

    def _run_task(
        self,
        label: str,
        fn: Callable[[], Any],
        on_result: Callable[[Any], None] | None = None,
        on_error: Callable[[Exception], None] | None = None,
    ) -> None:
        self.busy_count += 1
        self.status_pill.set_state("busy", label)
        self._update_controls()
        worker = Worker(fn)
        if on_result:
            worker.signals.result.connect(on_result)
        worker.signals.error.connect(on_error or self._show_error)

        def done() -> None:
            self.busy_count = max(0, self.busy_count - 1)
            self._update_controls()

        worker.signals.finished.connect(done)
        try:
            self.thread_pool.start(worker)
        except Exception:
            # Keep the busy-state accounting transactional if Qt refuses the
            # task synchronously (for example during application shutdown).
            self.busy_count = max(0, self.busy_count - 1)
            self._update_controls()
            raise

    def _show_error(self, exc: Exception) -> None:
        message = humanize_runtime_text(str(exc) or exc.__class__.__name__)
        self._append_local_log("错误", message)
        QMessageBox.critical(self, "操作失败", message)

    def _connection_args(self, accept_host_key: bool) -> dict[str, Any]:
        return {
            "host": self.host_edit.text(),
            "port": self.port_spin.value(),
            "username": self.user_edit.text(),
            "auth_mode": self.auth_combo.currentData(),
            "password": self.password_edit.text(),
            "key_path": self.key_edit.text(),
            "accept_host_key": accept_host_key,
        }

    def _connect_robot(
        self,
        accept_host_key: bool,
        accept_companion_host_key: bool = False,
        *,
        on_connected: Callable[[], None] | None = None,
        on_failed: Callable[[Exception], None] | None = None,
    ) -> None:
        if (
            not self._temperature_log_directory_ready
            and not self._choose_temperature_log_directory()
        ):
            QMessageBox.warning(
                self,
                "需要日志目录",
                "未选择可写日志目录，本次不会连接设备。",
            )
            if on_failed is not None:
                on_failed(RobotError("未选择可写日志目录"))
            return
        # A hard-fuse list is scoped to one transport session and must never
        # cross even a retry/reconnect boundary.
        self._reset_joint_hard_fuses("new_connection_attempt")
        self._reset_test_environment_acknowledgement("new_connection_attempt")
        attempted_profile = self._current_connection_profile()
        attempted_device_model = self.parameter_dialog.current_model
        sudo_password = self.sudo_edit.text()
        attempted_profile["sudo_password"] = sudo_password
        args = {
            "host": attempted_profile["host"],
            "port": attempted_profile["port"],
            "username": attempted_profile["username"],
            "auth_mode": attempted_profile["auth_mode"],
            "password": attempted_profile["ssh_password"],
            "key_path": attempted_profile["key_path"],
            "accept_host_key": accept_host_key,
        }

        def connect_and_sync() -> dict[str, Any]:
            connection_args = dict(args)
            result: dict[str, Any] = self.robot.connect(**connection_args)
            if self.runtime_package is None:
                raise RobotError(self.runtime_package_error or "CD1/7运行包不可用")
            if self.ecan_package_path is None or not self.ecan_package_path.is_file():
                raise RobotError(
                    "找不到ECAN安装包："
                    + str(self.ecan_package_path or "<未配置>")
                )
            # ECAN is idempotent: an installed package with a readable
            # libecanmaster.so is reused without uploading or reinstalling.
            # Only an absent/broken runtime stages the supplied DEB in
            # /home/user and invokes dpkg.  Runtime7 is then hash-synchronised
            # independently into /home/user/7.
            result["ecan_result"] = self.robot.ensure_ecan_runtime(
                self.ecan_package_path,
                ECAN_REMOTE_UPLOAD_DIR,
                sudo_password,
            )
            result["upload_results"] = self.robot.ensure_runtime_directory_uploaded(
                self.runtime_package.directory,
                REMOTE_RUNTIME_DIR,
            )
            result["upload_results"].update(
                self.robot.ensure_temperature_feedback_tap(REMOTE_RUNTIME_DIR)
            )
            # Service topology is a connection/runtime compatibility concern.
            # Keep the existing temperature-feedback function unchanged: call
            # it only on images that actually provide both legacy services.
            topology = self.robot.inspect_runtime_service_topology()
            result["temperature_feedback_source"] = (
                self._prepare_feedback_for_service_topology(
                    topology, sudo_password
                )
            )
            result["runtime_service_topology"] = (
                topology.as_dict() if topology is not None else {}
            )
            result["device_model"] = attempted_device_model
            result["fast_upload_only"] = True
            result["runtime_dir"] = REMOTE_RUNTIME_DIR
            result["identity_host"] = str(args["host"]).strip()
            return result

        def connected(result: dict[str, Any]) -> None:
            if result.get("fast_upload_only"):
                self.preflight_ok = False
                self.deployed = True
                self.compatibility_profile = None
                self.pc_network_profile = PcNetworkProfile(
                    "unverified", detail="快速连接：已跳过 103/106 兼容性扫描"
                )
                self._save_connection_settings(attempted_profile)
                self._save_settings()
                self.host_edit.setText(str(result["identity_host"]))
                ecan_result = result.get("ecan_result", {})
                self._append_local_log("ECAN", _ecan_sync_summary(ecan_result))
                self._append_local_log(
                    "温度",
                    " ".join(
                        str(result.get("temperature_feedback_source", "")).split()
                    ),
                )
                topology_data = dict(result.get("runtime_service_topology") or {})
                topology_mode = str(topology_data.get("mode") or "unknown")
                self._append_local_log(
                    "模式",
                    f"设备={result.get('device_model', DEVICE_MODEL_CD1)}；"
                    f"服务拓扑={topology_mode}",
                )
                uploaded = result.get("upload_results", {})
                self._append_local_log(
                    "上传",
                    "连接完成；/home/user/7 文件检查："
                    + ", ".join(
                        f"{name}={state}" for name, state in uploaded.items()
                    ),
                )
                self._append_local_log(
                    "连接", f"已确认主机密钥 {result['fingerprint']}；已跳过 103/106 兼容性扫描"
                )
                self.compatibility_label.setText(
                    f"{result.get('device_model', DEVICE_MODEL_CD1)}模式 · "
                    f"服务拓扑 {topology_mode} · /home/user/7 已校验"
                )
                self._update_controls()
                if not self._begin_temperature_session_log(
                    str(result["identity_host"])
                ):
                    if on_failed is not None:
                        on_failed(RobotError("温度与角度日志无法启动"))
                    return
                self._start_temperature_monitor()
                if on_connected is not None:
                    QTimer.singleShot(0, on_connected)
                return
            self.preflight_ok = False
            self.deployed = result.get("controller_ready") == "1"
            self.pc_network_profile = result["pc_network"]
            self.compatibility_profile = result["compatibility_profile"]
            profile = self.compatibility_profile
            self._save_connection_settings(attempted_profile)
            self._save_settings()
            self.host_edit.setText(profile.identity_host)
            uploaded = result.get("upload_results", {})
            self._append_local_log(
                "上传",
                "连接阶段包检查完成："
                + ", ".join(f"{name}={state}" for name, state in uploaded.items()),
            )
            self._append_local_log(
                "网络",
                f"{profile.pc_network.detail}；入口="
                f"{profile.wifi_entry_host or '未验证'}；"
                f"identity候选={','.join(result['identity_candidates']) or '-'}",
            )
            self._append_local_log("连接", f"已确认主机密钥 {result['fingerprint']}")
            self._append_local_log(
                "兼容性",
                f"{profile.device_class}；{profile.topology}；"
                f"反馈={profile.feedback_state}；休眠={profile.sleep_state}；"
                f"路线={profile.selected_motion_route}",
            )
            self.compatibility_label.setText(
                f"兼容性：{profile.device_class} · 反馈 {profile.feedback_state} · "
                + (
                    "厂家ECAN隔离路线已选中"
                    if profile.motion_allowed
                    else "未选出安全发送路线，已闭锁"
                )
            )
            for conclusion in profile.conclusions:
                self._append_local_log(
                    "共享结论",
                    f"[{conclusion.status}] {conclusion.subject} · "
                    f"{conclusion.detail} · root/wheel/multi_joint",
                )
            paths = result["profile_paths"]
            self._append_local_log(
                "兼容性",
                f"电脑端统一档案：{paths['json']}；统一TXT：{paths['txt']}",
            )
            if self.deployed:
                self._append_local_log(
                    "控制器",
                    "已只读核验机器狗现有控制器；"
                    "未上传、编译或改写任何持久文件",
                )
            else:
                self._append_local_log(
                    "控制器",
                    "兼容能力或现有控制器未通过只读核验，运动入口保持锁定；"
                    + result.get("controller_detail", ""),
                )
            self._update_controls()
            if not self._begin_temperature_session_log(profile.identity_host):
                if on_failed is not None:
                    on_failed(RobotError("温度与角度日志无法启动"))
                return
            self._start_temperature_monitor()
            if on_connected is not None:
                QTimer.singleShot(0, on_connected)

        def failed(exc: Exception) -> None:
            if isinstance(exc, HostKeyConfirmationRequired):
                companion_confirmation = self.robot.connected
                answer = QMessageBox.question(
                    self,
                    "确认 SSH 主机密钥",
                    f"首次连接 {exc.host}\n\n类型：{exc.key_type}\n指纹：{exc.fingerprint}\n\n"
                    "请与设备侧记录核对。确认信任这台设备吗？",
                    QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.No,
                )
                if answer == QMessageBox.Yes:
                    self._connect_robot(
                        accept_host_key=not companion_confirmation,
                        accept_companion_host_key=companion_confirmation,
                        on_connected=on_connected,
                        on_failed=on_failed,
                    )
                else:
                    self._end_temperature_session_log("host_key_rejected")
                    self.robot.disconnect()
                    self._reset_joint_hard_fuses("host_key_rejected")
                    self.compatibility_profile = None
                    self.deployed = False
                    self._update_controls()
                    if on_failed is not None:
                        on_failed(RobotError("用户未确认SSH主机密钥"))
                return
            self._stop_temperature_monitor(silent=True)
            self._end_temperature_session_log("connection_failed")
            self.robot.disconnect()
            self._reset_joint_hard_fuses("connection_failed")
            self.compatibility_profile = None
            self.deployed = False
            self._show_error(exc)
            if on_failed is not None:
                on_failed(exc)

        self._run_task(
            "正在连接并按需准备ECAN、校验/home/user/7…",
            connect_and_sync,
            connected,
            failed,
        )

    def _prepare_feedback_for_service_topology(
        self,
        topology: RuntimeServiceTopology,
        sudo_password: str,
    ) -> str:
        """Route connection preparation without changing feedback internals."""

        if topology.mode == SERVICE_TOPOLOGY_STANDARD:
            return self.robot.ensure_temperature_feedback_services(sudo_password)
        if topology.mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT:
            return "Runtime7直连：旧反馈服务不存在，连接兼容已跳过服务启动"
        return topology.operator_summary()

    def _disconnect_robot(self) -> None:
        if self.robot.running:
            QMessageBox.warning(self, "无法断开", "测试仍在运行，请先停止测试进程。")
            return
        self._reset_test_environment_acknowledgement("disconnect")
        self._stop_temperature_monitor(silent=True)
        self._end_temperature_session_log("user_disconnect")
        self.robot.disconnect()
        self._reset_joint_hard_fuses("user_disconnect")
        self.preflight_ok = False
        self.deployed = False
        self.compatibility_profile = None
        self.compatibility_label.setText("运行包：尚未连接；等待校验 /home/user/7")
        for row in self.check_rows:
            row.reset()
        self.preflight_summary.setText("连接设备后执行检查")
        self._update_controls()

    def _preflight(self) -> None:
        def complete(checks: list[dict[str, Any]]) -> None:
            self._apply_preflight_result(checks)
            if not self.preflight_ok:
                QMessageBox.warning(self, "预检未通过", "存在关键检查失败，请查看实时日志。")
            self._update_controls()

        self._run_task("正在预检…", self.robot.preflight, complete)

    def _apply_preflight_result(
        self,
        checks: list[dict[str, Any]],
        *,
        invalidate_deployment: bool = False,
    ) -> None:
        self.preflight_ok = all(bool(item["ok"]) for item in checks[:6])
        if invalidate_deployment:
            self.deployed = False
        passed = sum(1 for item in checks if bool(item["ok"]))
        failed_names = [str(item["name"]) for item in checks if not bool(item["ok"])]
        if self.preflight_ok:
            self.preflight_summary.setText(f"检查通过：{passed}/{len(checks)}")
        else:
            self.preflight_summary.setText("未通过：" + "、".join(failed_names))
        for item in checks:
            mark = "通过" if item["ok"] else "失败"
            self._append_local_log("预检", f"{mark} · {item['name']} · {item['detail']}")

    @staticmethod
    def _require_preflight(checks: list[dict[str, Any]]) -> None:
        failed_names = [str(item["name"]) for item in checks[:6] if not bool(item["ok"])]
        if failed_names:
            raise RobotError("设备预检未通过：" + "、".join(failed_names))

    def _parameters(self) -> dict[str, Any]:
        values = self.parameter_dialog.values()
        values["device_model"] = self.parameter_dialog.current_model
        values["mxx5_runtime_dir"] = REMOTE_RUNTIME_DIR
        values["test_environment_mode"] = self.test_environment_combo.currentData()
        values["test_environment_acknowledged"] = (
            self._test_environment_acknowledged()
        )
        if self._selected_legs() == [3] and self._selected_joints() == [1, 2, 3]:
            profile_path = calibration_path(self.data_dir)
            if profile_path.is_file():
                values.update(load_profile(profile_path).motion_parameters())
            else:
                values["leg3_calibration_complete"] = False
        return values

    def _selected_legs(self) -> list[int]:
        return [index + 1 for index, button in enumerate(self.leg_buttons) if button.isChecked()]

    def _selected_joints(self) -> list[int]:
        return [index + 1 for index, button in enumerate(self.joint_buttons) if button.isChecked()]

    def _motion_block_reason(self) -> str:
        # Runtime 7 accepts every combination, including no selected legs
        # and/or no selected joints.  Those states are deliberate no-motion
        # connectivity runs, not errors and not legacy gate conditions.
        requested = self._requested_joint_axes()
        if requested and not self._effective_joint_axes():
            return "当前请求的关节全部处于硬熔断状态，没有可运行关节"
        topology = self.robot.runtime_service_topology
        if (
            self.robot.connected
            and topology is not None
            and not topology.motion_allowed
        ):
            return topology.operator_summary()
        return ""

    def _automatic_inspection_block_reason(self) -> str:
        """Only gates automatic inspection on machine/runtime conditions.

        Quick/complete inspection intentionally owns all 16 axis selections
        and must remain one-click. The manually selected fixture contract is
        therefore enforced only by the manual Start button, never inserted as
        an extra acknowledgement into the automatic 21/7-stage flows.
        """

        topology = self.robot.runtime_service_topology
        if (
            self.robot.connected
            and topology is not None
            and not topology.motion_allowed
        ):
            return topology.operator_summary()
        return ""

    def _has_unsupported_joint_selection(self) -> bool:
        return bool(self._motion_block_reason())

    def _deploy(self) -> None:
        if not self.robot.connected:
            QMessageBox.warning(self, "尚未连接", "请先连接 CD1。")
            return
        sudo_password = self.sudo_edit.text()
        if self.runtime_package is None:
            QMessageBox.critical(
                self, "CD1运行包不可用", self.runtime_package_error
            )
            return
        log_runtime_event(
            "cd1.runtime7.sync_requested",
            local_dir=str(self.runtime_package.directory),
            remote_dir=REMOTE_RUNTIME_DIR,
        )
        if self.ecan_package_path is None or not self.ecan_package_path.is_file():
            QMessageBox.critical(
                self,
                "ECAN安装包不可用",
                "找不到ECAN安装包：" + str(self.ecan_package_path or "<未配置>"),
            )
            return
        self._append_local_log(
            "操作",
            "正在按需校验ECAN安装状态，并逐文件同步/home/user/7…",
        )

        def deploy_packages() -> dict[str, Any]:
            ecan_result = self.robot.ensure_ecan_runtime(
                self.ecan_package_path,
                ECAN_REMOTE_UPLOAD_DIR,
                sudo_password,
            )
            runtime_result = self.robot.ensure_runtime_directory_uploaded(
                self.runtime_package.directory,
                REMOTE_RUNTIME_DIR,
            )
            runtime_result.update(
                self.robot.ensure_temperature_feedback_tap(REMOTE_RUNTIME_DIR)
            )
            return {"ecan": ecan_result, "runtime": runtime_result}

        def deployed_packages(result: dict[str, Any]) -> None:
            self.deployed = True
            ecan_result = result["ecan"]
            runtime_result = result["runtime"]
            log_runtime_event(
                "cd1.runtime7.sync_completed",
                remote_dir=REMOTE_RUNTIME_DIR,
                ecan=ecan_result,
                results=runtime_result,
            )
            self._append_local_log(
                "ECAN",
                _ecan_sync_summary(ecan_result),
            )
            self._append_local_log(
                "上传",
                "/home/user/7 已就绪："
                + ", ".join(
                    f"{name}={state}" for name, state in runtime_result.items()
                ),
            )
            self._update_controls()

        self._run_task(
            "正在校验并同步ECAN与/home/user/7…",
            deploy_packages,
            deployed_packages,
        )

    def _start_one_click_inspection(self, mode: str) -> None:
        """Start a quick/complete inspection without consuming editor state."""

        normalized_mode = str(mode).strip().lower()
        if normalized_mode not in {"quick", "complete"}:
            raise ValueError(f"unknown inspection mode: {mode}")
        if (
            self._inspection_active
            or self._timed_run_active
            or self.robot.running
            or self._stop_in_progress
        ):
            QMessageBox.warning(self, "检测入口被占用", "当前已有连接、检测或停止流程正在执行。")
            return
        if (
            not self._temperature_log_directory_ready
            and not self._choose_temperature_log_directory()
        ):
            QMessageBox.warning(self, "需要日志目录", "未选择可写日志目录，无法开始一键检测。")
            return

        phases = QUICK_CHECK_PHASES if normalized_mode == "quick" else COMPLETE_CHECK_PHASES
        display_name = "快速检测（约5分钟）" if normalized_mode == "quick" else "一键检测（约15分钟）"
        report_directory = self.temperature_log_dir / "run_reports"
        run_id = f"{normalized_mode}-{datetime.now():%Y%m%d-%H%M%S-%f}"
        try:
            session = OneClickInspectionSession(
                report_directory,
                hard_fused_axes=tuple(sorted(self._hard_fused_joints)),
                run_id=run_id,
                phases=phases,
                test_mode=normalized_mode,
                test_name=display_name,
                metadata={
                    "robot_host": self.host_edit.text().strip(),
                    "device_model": self.parameter_dialog.current_model,
                    "runtime_service_topology": (
                        self.robot.runtime_service_topology.as_dict()
                        if self.robot.runtime_service_topology is not None
                        else {}
                    ),
                    "temperature_warning_celsius": self.temperature_warning_celsius,
                    "parameters": self._parameters(),
                    "feedback_interval_seconds": 1.0,
                    "chart_log_interval_seconds": TEMPERATURE_LOG_INTERVAL_SECONDS,
                },
            )
        except (OSError, ValueError, RuntimeError) as exc:
            self._show_error(exc)
            return

        self._inspection_active = True
        self._inspection_mode = normalized_mode
        self._inspection_phases = phases
        self._inspection_session = session
        self._inspection_sequence = None
        self._inspection_temperature_log = None
        self._inspection_feedback_next_due_ns = None
        self._inspection_last_feedback_identity = None
        self._inspection_last_remote_phase_index = 0
        self._inspection_previous_robot_running = False
        self._inspection_stop_requested_ns = None
        self._inspection_high_temperature_recorded = False
        self._inspection_cancel_event.clear()
        self._inspection_cancel_reason = ""
        self._inspection_launch_in_progress = False
        self._timed_run_stop_reason = ""
        self._timed_run_disconnect_after_stop = False
        self._inspection_generation += 1
        generation = self._inspection_generation
        self._inspection_waiting_for_connection = not self.robot.connected
        self.countdown_status_label.setText(f"{display_name} · 正在准备一键流程……")
        self.countdown_status_label.setStyleSheet("color: #2DD4BF; font-weight: 700;")
        self.countdown_display_timer.start()
        self._refresh_inspection_countdown_display()
        self._append_local_log(
            "一键检测",
            f"{display_name}已请求：{len(phases)}项，计划运动{sum(item.duration_seconds for item in phases)}秒；"
            "不读取或修改当前腿/关节选择和倒计时配置。",
        )
        self._update_controls()

        if self.robot.connected:
            if not self._temperature_monitor_enabled:
                self._start_temperature_monitor()
            self._append_local_log(
                "一键检测",
                "温度/角度监听已请求；不再要求启动前先收到完整反馈，立即进入第一阶段。",
            )
            self._launch_one_click_inspection(generation)
            return

        self._connect_robot(
            False,
            on_connected=lambda: self._inspection_auto_connected(generation),
            on_failed=lambda exc: self._inspection_prestart_failed(
                generation, "connection_failed", exc
            ),
        )

    def _inspection_auto_connected(self, generation: int) -> None:
        """Start feedback capture and launch the inspection immediately.

        ``_connect_robot`` normally starts the monitor itself, but the
        inspection path owns this explicit guarantee rather than depending on
        a connection callback implementation detail. Temperature and angle
        values share the same feedback source, so this activates both at the
        first possible UI-thread point after connection. Some controllers do
        not publish a complete feedback frame until motion starts, so feedback
        availability is deliberately not a precondition for launching.
        """

        if generation != self._inspection_generation or not self._inspection_active:
            return
        if not self._temperature_monitor_enabled:
            self._start_temperature_monitor()
        self._append_local_log(
            "一键检测",
            "自动连接成功；温度/角度监听已请求，取消启动前反馈门槛并立即进入第一阶段。",
        )
        self._launch_one_click_inspection(generation)

    def _launch_one_click_inspection(self, generation: int) -> None:
        if generation != self._inspection_generation or not self._inspection_active:
            return
        session = self._inspection_session
        if session is None or session.finalized:
            return
        if not self.robot.connected:
            self._inspection_prestart_failed(
                generation, "connection_failed", RobotError("启动前SSH连接已断开")
            )
            return

        report_directory = self.temperature_log_dir / "run_reports"
        dedicated_log = TemperatureSessionLog(
            report_directory,
            log_interval_seconds=TEMPERATURE_LOG_INTERVAL_SECONDS,
        )
        try:
            inspection_temperature_path = dedicated_log.start(
                self.robot.host_label or self.host_edit.text().strip()
            )
            session.record_event(
                "temperature_log_started",
                severity="info",
                message="一键检测2秒温度/角度曲线日志已启动",
                data={"path": str(inspection_temperature_path)},
            )
        except (OSError, RuntimeError, ValueError) as exc:
            try:
                dedicated_log.close("temperature_log_error")
            except OSError:
                pass
            try:
                session.record_event(
                    "temperature_log_error",
                    severity="error",
                    message=f"一键检测2秒温度/角度日志创建失败：{exc}",
                )
            except (OSError, RuntimeError, ValueError):
                self._append_local_log(
                    "一键检测报告",
                    f"温度日志与事件日志均无法写入：{exc}",
                )
            # The dedicated two-second log is the source for the required
            # temperature and angle worksheets.  Do not run motion when that
            # audit trail cannot be created: fail closed before the local
            # motion log, runtime upload, or remote start path is entered.
            self._inspection_temperature_log = None
            self._inspection_prestart_failed(
                generation,
                "temperature_log_error",
                RobotError(f"一键检测温度/角度日志无法启动，未发送运动指令：{exc}"),
            )
            return
        self._inspection_temperature_log = dedicated_log
        params = self._parameters()
        hard_fused_joints = tuple(sorted(self._hard_fused_joints))
        remote_dir = self.remote_dir_edit.text()
        sudo_password = self.sudo_edit.text()
        try:
            self._begin_local_motion_log(
                [1, 2, 3, 4],
                [1, 2, 3, 4],
                params,
                hard_fused_joints=hard_fused_joints,
            )
            self._timed_run_awake_guard.acquire()
        except (OSError, TimedRunPowerError) as exc:
            self._inspection_prestart_failed(generation, "local_setup_failed", exc)
            return

        self.countdown_status_label.setText(
            f"{self._inspection_display_name()} · 正在准备逐阶段独立控制进程……"
        )

        def prepare() -> None:
            if self._inspection_cancel_event.is_set():
                raise RobotError("一键检测已取消，未发送运动指令")
            if self.runtime_package is None:
                raise RobotError(self.runtime_package_error or "CD1/7运行包不可用")
            self.robot.ensure_runtime_directory_uploaded(
                self.runtime_package.directory,
                REMOTE_RUNTIME_DIR,
            )
            if self._inspection_cancel_event.is_set():
                raise RobotError("一键检测在运行包准备期间被取消，未发送运动指令")
            self.robot.ensure_temperature_feedback_tap(REMOTE_RUNTIME_DIR)
            if self._inspection_cancel_event.is_set():
                raise RobotError("一键检测在安全层准备期间被取消，未发送运动指令")

        def start_stage(
            phase: QuickCheckPhase,
            effective_axes: tuple[str, ...],
            expected_mask: int,
            cancel_event: threading.Event,
        ) -> None:
            legs = sorted({int(axis[1]) for axis in effective_axes})
            joints = sorted({int(axis[3]) for axis in effective_axes})
            self.robot.start_vendor_motion(
                remote_dir,
                legs,
                sudo_password,
                motion_seconds=float(phase.duration_seconds),
                vendor_parameters=params,
                joints=joints,
                hard_fused_joints=hard_fused_joints,
                stage_expected_mask=expected_mask,
                cancel_event=cancel_event,
            )

        supervisor = InspectionSequenceSupervisor(
            self._inspection_phases,
            hard_fused_axes=tuple(
                f"L{leg}J{joint}" for leg, joint in hard_fused_joints
            ),
            prepare=prepare,
            start_stage=start_stage,
            stop_stage=lambda: self.robot.stop_vendor_motion(
                remote_dir, sudo_password
            ),
            is_running=lambda: self.robot.factory_segment_active,
            is_connected=lambda: self.robot.connected,
            command_heartbeat_age=lambda: self.robot.stage_command_heartbeat_age,
            cancel_event=self._inspection_cancel_event,
            cancel_reason=lambda: self._inspection_cancel_reason or "manual_stop",
        )
        self._inspection_sequence = supervisor

        def completed(result: InspectionSequenceResult) -> None:
            self._inspection_launch_in_progress = False
            if generation != self._inspection_generation or not self._inspection_active:
                return
            self._drain_inspection_sequence_events()
            self.deployed = True
            self._append_local_log(
                "一键检测",
                f"逐阶段独立进程序列结束：完成记录{result.completed_phases}/"
                f"{result.phase_count}，停止原因={result.stop_reason}，"
                f"控制进程停止确认={result.stop_confirmed}。",
            )
            self._maintain_temperature_feedback_source("rtps")
            report = self._finish_inspection_reporting(
                result.stop_reason,
                stop_confirmed=result.stop_confirmed,
            )
            if self._timed_run_disconnect_after_stop and self.robot.connected:
                self._disconnect_robot()
            self._show_inspection_report(report)

        def failed(exc: Exception) -> None:
            self._inspection_launch_in_progress = False
            self._drain_inspection_sequence_events()
            self._maintain_temperature_feedback_source("rtps")
            if generation != self._inspection_generation or not self._inspection_active:
                return
            self._inspection_sequence = None
            self._show_error(exc)
            self._inspection_prestart_failed(generation, "runtime_error", exc)

        try:
            self._inspection_launch_in_progress = True
            self._run_task(
                f"正在执行{self._inspection_display_name()}的逐阶段控制进程……",
                supervisor.run,
                completed,
                failed,
            )
        except Exception as exc:
            self._inspection_launch_in_progress = False
            self._inspection_sequence = None
            self._maintain_temperature_feedback_source("rtps")
            self._inspection_prestart_failed(generation, "runtime_start_failed", exc)

    def _drain_inspection_sequence_events(self) -> None:
        supervisor = self._inspection_sequence
        session = self._inspection_session
        if supervisor is None or session is None or session.finalized:
            return
        for event in supervisor.drain_events():
            phase_index = event.phase_index
            data = dict(event.data)
            try:
                if event.kind == "stage_starting" and phase_index is not None:
                    phase = self._inspection_phases[phase_index - 1]
                    self.countdown_status_label.setText(
                        f"{self._inspection_display_name()} · {phase_index}/"
                        f"{len(self._inspection_phases)} 正在启动 {phase.display_name}"
                    )
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        f"STARTING {phase.display_name} "
                        f"mask={data.get('expected_mask', '')}"
                    )
                elif event.kind == "stage_started" and phase_index is not None:
                    session.phase_started(phase_index, captured_ns=event.captured_ns)
                    self._inspection_last_remote_phase_index = phase_index
                    self._inspection_feedback_next_due_ns = event.captured_ns
                    self._inspection_last_feedback_identity = None
                    phase = self._inspection_phases[phase_index - 1]
                    self.countdown_status_label.setText(
                        f"{self._inspection_display_name()} · {phase_index}/"
                        f"{len(self._inspection_phases)} {phase.display_name} · "
                        f"有效运动{phase.duration_seconds}秒"
                    )
                    self._maintain_temperature_feedback_source("process")
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        "ACTIVE_START_CONFIRMED"
                    )
                elif event.kind == "stage_finished" and phase_index is not None:
                    self._flush_inspection_feedback_slots(ended_ns=event.captured_ns)
                    session.phase_finished(
                        captured_ns=event.captured_ns,
                        command_stream_confirmed=bool(
                            data.get("command_stream_confirmed", True)
                        ),
                        process_stop_confirmed=bool(data.get("stop_confirmed")),
                        process_stop_detail=str(data.get("stop_detail") or ""),
                    )
                    session.record_event(
                        "stage_process_stopped",
                        severity="info",
                        message=f"第{phase_index}项控制进程停止已确认",
                        data=data,
                        captured_ns=event.captured_ns,
                    )
                    self._maintain_temperature_feedback_source("rtps")
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        f"FINISHED stop={data.get('stop_detail', '')}"
                    )
                elif (
                    event.kind == "stage_monitoring_warning"
                    and phase_index is not None
                ):
                    message = str(
                        data.get("message")
                        or "PC/SSH关节指令心跳观察延迟；远端阶段继续运行"
                    )
                    session.record_event(
                        "command_stream_observation_delayed",
                        severity="warning",
                        message=f"第{phase_index}项监控告警：{message}",
                        data=data,
                        captured_ns=event.captured_ns,
                    )
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        f"MONITORING_WARNING {message}"
                    )
                elif (
                    event.kind == "stage_monitoring_recovered"
                    and phase_index is not None
                ):
                    message = str(data.get("message") or "PC/SSH关节指令心跳观察已恢复")
                    session.record_event(
                        "command_stream_observation_recovered",
                        severity="info",
                        message=f"第{phase_index}项监控恢复：{message}",
                        data=data,
                        captured_ns=event.captured_ns,
                    )
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        f"MONITORING_RECOVERED {message}"
                    )
                elif event.kind == "stage_failed" and phase_index is not None:
                    reason = str(data.get("reason") or "stage_failed")
                    message = str(data.get("message") or reason)
                    if bool(data.get("started")) and session.active_phase_index == phase_index:
                        self._flush_inspection_feedback_slots(ended_ns=event.captured_ns)
                        session.phase_finished(
                            captured_ns=event.captured_ns,
                            interrupted=True,
                            runtime_failure=message,
                            command_stream_confirmed=True,
                            process_stop_confirmed=bool(data.get("stop_confirmed")),
                            process_stop_detail=str(data.get("stop_detail") or ""),
                        )
                    else:
                        session.phase_not_started(
                            phase_index,
                            message,
                            captured_ns=event.captured_ns,
                        )
                    session.record_event(
                        reason,
                        severity="error",
                        message=f"第{phase_index}项失败：{message}",
                        data=data,
                        captured_ns=event.captured_ns,
                    )
                    self._maintain_temperature_feedback_source("rtps")
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        f"FAILED reason={reason} detail={message}"
                    )
                elif event.kind == "stage_skipped" and phase_index is not None:
                    reason = str(data.get("reason") or "阶段被硬熔断跳过")
                    session.phase_not_started(
                        phase_index,
                        reason,
                        status="warning",
                        captured_ns=event.captured_ns,
                    )
                    self._append_motion_file_log(
                        f"[阶段 {phase_index}/{len(self._inspection_phases)}] "
                        f"WARNING {reason}"
                    )
                elif event.kind in {
                    "sequence_failed",
                    "sequence_cancelled",
                    "sequence_finished",
                }:
                    reason = str(data.get("reason") or event.kind)
                    session.record_event(
                        event.kind,
                        severity=(
                            "info" if event.kind == "sequence_finished" else "error"
                        ),
                        message=reason,
                        data=data,
                        captured_ns=event.captured_ns,
                    )
            except (OSError, RuntimeError, ValueError, IndexError) as exc:
                self._append_local_log(
                    "一键检测报告",
                    f"阶段{phase_index or '-'}事件{event.kind}写入失败：{exc}",
                )

    def _inspection_prestart_failed(
        self,
        generation: int,
        reason: str,
        exc: Exception,
    ) -> None:
        if generation != self._inspection_generation or not self._inspection_active:
            return
        self._inspection_cancel_event.set()
        if (
            not self._inspection_cancel_reason
            or self._stop_reason_priority(reason)
            > self._stop_reason_priority(self._inspection_cancel_reason)
        ):
            self._inspection_cancel_reason = reason
        session = self._inspection_session
        if session is not None and not session.finalized:
            try:
                session.record_event(
                    reason,
                    severity="error",
                    message=str(exc),
                )
            except (OSError, RuntimeError, ValueError):
                pass
        self._append_local_log("一键检测", f"未进入运动：{exc}")
        if self._inspection_launch_in_progress:
            self.countdown_status_label.setText(
                f"{self._inspection_display_name()} · 正在取消后台启动准备……"
            )
            return
        if self.robot.running and not self._stop_in_progress:
            self._request_test_stop(reason)
            return
        report = self._finish_inspection_reporting(reason, stop_confirmed=not self.robot.running)
        self._show_inspection_report(report)

    def _inspection_display_name(self) -> str:
        return "快速检测（约5分钟）" if self._inspection_mode == "quick" else "一键检测（约15分钟）"

    def _show_inspection_report(self, report: dict[str, Any] | None) -> None:
        if report is None:
            return
        # Imported lazily by the module; keeping display in one method makes
        # headless lifecycle tests able to replace it without opening a modal.
        dialog = OneClickInspectionReportDialog(report, self)
        dialog.showMaximized()
        dialog.exec_()

    def _start_test(self) -> None:
        if not self.robot.connected:
            QMessageBox.warning(self, "尚未连接", "请先连接 CD1。")
            return
        block_reason = self._motion_block_reason()
        if block_reason:
            QMessageBox.warning(
                self, "动作被硬熔断锁定", humanize_runtime_text(block_reason)
            )
            return
        legs = self._selected_legs()
        joints = self._selected_joints()
        planned_seconds = self._countdown_adopted_seconds
        hard_fused_joints = tuple(sorted(self._hard_fused_joints))
        hard_fuse_labels = [
            self._hard_fuse_label(axis) for axis in hard_fused_joints
        ]
        effective_axes = sorted(
            self._requested_joint_axes() - set(hard_fused_joints)
        )
        remote_dir = self.remote_dir_edit.text()
        sudo_password = self.sudo_edit.text()
        params = self._parameters()
        try:
            self._begin_local_motion_log(
                legs,
                joints,
                params,
                hard_fused_joints=hard_fused_joints,
            )
        except OSError as exc:
            self._motion_log_path = None
            self._append_local_log(
                "日志",
                f"本地运行日志创建失败（{exc.__class__.__name__}），界面日志仍继续显示。",
            )
        log_runtime_event(
            "cd1.runtime7.motion_requested",
            remote_dir=remote_dir,
            legs=legs,
            joints=joints,
            hard_fuse_mask=f"0x{self._hard_fuse_mask():04X}",
            hard_fused_joints=hard_fuse_labels,
            effective_joint_axes=[
                self._hard_fuse_label(axis) for axis in effective_axes
            ],
            run_until_stopped=True,
            kp_hipx=params.get("kp_hipx"),
            kd_hipx=params.get("kd_hipx"),
            kp_hipy=params.get("kp_hipy"),
            kd_hipy=params.get("kd_hipy"),
            kp_knee=params.get("kp_knee"),
            kd_knee=params.get("kd_knee"),
            kp_foot=params.get("kp_foot"),
            kd_foot=params.get("kd_foot"),
        )
        self._append_local_log(
            "操作",
            "正在从 /home/user/7 创建临时运行副本；当前腿、关节和参数只写入"
            "/tmp/cd1-runtime7.*，源INI保持不变。",
        )
        self._append_local_log(
            "硬熔断",
            (
                "本次启动无硬熔断，16/16关节可用"
                if not hard_fused_joints
                else "强制被动零力矩：" + "、".join(hard_fuse_labels)
            ),
        )

        def deploy_and_start_m20s() -> None:
            if self.runtime_package is None:
                raise RobotError(self.runtime_package_error or "CD1/7运行包不可用")
            # Recheck hashes immediately before a run. Identical files are
            # reused, so this does not repeat an upload on every click.
            self.robot.ensure_runtime_directory_uploaded(
                self.runtime_package.directory,
                REMOTE_RUNTIME_DIR,
            )
            self.robot.ensure_temperature_feedback_tap(REMOTE_RUNTIME_DIR)
            self.robot.start_vendor_motion(
                remote_dir,
                legs,
                sudo_password,
                vendor_parameters=params,
                joints=joints,
                hard_fused_joints=hard_fused_joints,
            )

        def started_m20s(_: None) -> None:
            self.deployed = True
            log_runtime_event(
                "cd1.runtime7.motion_started",
                remote_dir=remote_dir,
                legs=legs,
                joints=joints,
                hard_fuse_mask=f"0x{sum(1 << ((leg - 1) * 4 + joint - 1) for leg, joint in hard_fused_joints):04X}",
                hard_fused_joints=hard_fuse_labels,
                run_until_stopped=True,
            )
            # Do not wait for the next 100 ms UI poll: hand the already
            # running collector B to the vendor-process source before the
            # report's first 1 Hz opportunity is created.  This neither
            # rebuilds B nor resets the angle tracker.
            self._maintain_temperature_feedback_source("process")
            reporting_ready = self._begin_run_reporting(
                planned_seconds=planned_seconds,
                selected_axes=[
                    (leg, joint) for leg in legs for joint in joints
                ],
                hard_fused_axes=hard_fused_joints,
                parameters=params,
            )
            if not reporting_ready:
                self._request_test_stop("runtime_error")
            self._update_controls()

        def start_failed(exc: Exception) -> None:
            # A failed vendor start must not leave the pre-warmed process
            # source waiting. Keep the same B and return it immediately to
            # the normal compatibility sequence.
            self._maintain_temperature_feedback_source("rtps")
            self._show_error(exc)
            self._update_controls()

        # Pre-warm the same B before the vendor initialization/countdown. The
        # process helper only reads and waits; it emits no motion command and
        # opens no second receiver. Its first real frame can therefore be
        # ready when start_vendor_motion confirms exact "测试开始".
        self._maintain_temperature_feedback_source("process")
        try:
            self._run_task(
                "正在启动 /home/user/7 厂家程序…",
                deploy_and_start_m20s,
                started_m20s,
                start_failed,
            )
        except Exception as exc:
            # QThreadPool.start can fail synchronously, before the worker can
            # emit its error signal. That path must release the pre-warm too.
            self._maintain_temperature_feedback_source("rtps")
            self._show_error(exc)
            self._update_controls()
        return

        block_reason = self._motion_block_reason()
        if block_reason:
            QMessageBox.warning(
                self, "动作被保护锁定", humanize_runtime_text(block_reason)
            )
            return
        if not self.deployed:
            QMessageBox.warning(
                self,
                "控制器未通过核验",
                "当前仅允许温度监测；机器狗上的现有控制器版本未通过只读核验。",
            )
            return
        remote_dir = self.remote_dir_edit.text()
        params = self._parameters()
        legs = self._selected_legs()
        joints = self._selected_joints()
        # PC-local planning deliberately happens before any remote operation.
        # It records the exact reference-package identity and the requested
        # fatigue segmentation without sending a command or changing the dog.
        try:
            fatigue_plan = self.robot.build_reference_fatigue_plan(
                self.archive_path,
                legs,
                joints,
                params,
            )
            body_joints = [joint for joint in joints if joint in (1, 2, 3)]
            limit_plan = (
                self.robot.build_reference_limit_probe_plan(legs, body_joints, params)
                if body_joints
                else None
            )
            wheel_plan = (
                self.robot.build_reference_wheel_low_speed_plan(legs, params)
                if 4 in joints
                else None
            )
            operation_schedule = create_reference_operation_schedule(
                fatigue_plan, limit_plan, wheel_plan
            )
            trace = DebugTraceRecorder(
                self.data_dir / "debug" / "fatigue", fatigue_plan.run_id
            )
            trace_path = trace.record(
                "plan.created",
                plan=fatigue_plan.to_dict(),
                limit_probe_plan=limit_plan.to_dict() if limit_plan else None,
                wheel_low_speed_plan=wheel_plan.to_dict() if wheel_plan else None,
                operation_schedule=[
                    operation.to_dict() for operation in operation_schedule
                ],
                connection_host=self.robot.host_label,
                action="no_remote_command_sent_by_planner",
            )
        except (ReferenceRuntimeError, RobotError, OSError) as exc:
            log_runtime_event(
                "fatigue.plan_creation_failed",
                exception_type=exc.__class__.__name__,
                message=str(exc),
                remote_command_sent=0,
            )
            QMessageBox.warning(
                self, "疲劳计划未通过", humanize_runtime_text(str(exc))
            )
            return
        self._append_local_log(
            "Debug",
            f"local fatigue plan={trace_path.name}; segments={fatigue_plan.segment_count}; "
            f"estimated_minutes={fatigue_plan.estimated_seconds / 60:.1f}; planner_sent=0",
        )
        # A generally supported route is not permission to use its fatigue or
        # limit adapter.  Those route-specific approvals are intentionally
        # absent until an isolated live validation has been recorded.
        blocked = [
            reason
            for reason in (
                fatigue_plan.blocked_reason,
                limit_plan.blocked_reason if limit_plan else "",
                wheel_plan.blocked_reason if wheel_plan else "",
            )
            if reason
        ]
        if blocked:
            try:
                trace.record("plan.blocked", reasons=blocked, planner_sent=0)
            except (OSError, ReferenceRuntimeError) as exc:
                log_runtime_event(
                    "fatigue.plan_block_log_failed",
                    exception_type=exc.__class__.__name__,
                    remote_command_sent=0,
                )
                QMessageBox.warning(
                    self,
                    "本地审计日志不可用",
                    "动作仍保持锁定；无法记录本次闭锁证据："
                    f"{exc.__class__.__name__}",
                )
                return
            QMessageBox.warning(
                self,
                "动作路线尚未验证",
                "\n".join(blocked) + "\n未发送任何远端命令。",
            )
            return
        self._append_local_log(
            "操作", "正在启动侧摆关节及髋关节/膝关节成对组合保护控制…"
        )

        def prepare_and_start() -> CompatibilityProfile:
            profile = self.robot.detect_compatibility(
                self.pc_network_profile,
                remote_dir,
            )
            write_profile_bundle(profile, self.data_dir / "compatibility")
            if not profile.motion_allowed:
                raise RobotError(
                    "启动前兼容性复核失败，未发送运动指令：" + profile.block_reason
                )
            self.robot.start_reference_runtime(
                remote_dir=remote_dir,
                fatigue_plan=fatigue_plan,
                limit_plan=limit_plan,
                wheel_plan=wheel_plan,
                parameters=params,
                sudo_password=sudo_password,
                trace=trace,
            )
            return profile

        def complete(profile: CompatibilityProfile) -> None:
            self.compatibility_profile = profile
            self.deployed = True
            self._update_controls()

        self._run_task(
            "正在启动…",
            prepare_and_start,
            complete,
        )

    def _cancel_active_inspection_sequence(
        self,
        reason: str,
        *,
        disconnect_after: bool = False,
    ) -> bool:
        """Latch a supervisor stop; its worker owns the exact PTY Ctrl+C."""
        supervisor = self._inspection_sequence
        if not self._inspection_active or supervisor is None:
            return False
        normalized = str(reason).strip() or "runtime_error"
        if (
            not self._inspection_cancel_reason
            or self._stop_reason_priority(normalized)
            > self._stop_reason_priority(self._inspection_cancel_reason)
        ):
            self._inspection_cancel_reason = normalized
        self._timed_run_disconnect_after_stop = (
            self._timed_run_disconnect_after_stop or disconnect_after
        )
        if self._inspection_stop_requested_ns is None:
            self._inspection_stop_requested_ns = time.monotonic_ns()
        self._inspection_cancel_event.set()
        self.countdown_status_label.setText(
            f"{self._inspection_display_name()} · 已请求停止，正在确认当前控制进程退出……"
        )
        self._append_local_log(
            "一键检测",
            f"已锁存停止原因={normalized}；由阶段监督器向当前唯一PTY发送Ctrl+C。",
        )
        self._update_controls()
        return True

    def _stop_test(self) -> None:
        if self._inspection_active:
            # Latch cancellation before reading ``robot.running``.  The
            # background starter checks this token before every remote start
            # boundary; if the process appears concurrently, the normal
            # Ctrl+C path below or the 100 ms poll catches it.
            self._inspection_cancel_event.set()
            if not self._inspection_cancel_reason:
                self._inspection_cancel_reason = "manual_stop"
            if self._cancel_active_inspection_sequence("manual_stop"):
                return
            if self.robot.running:
                self._request_test_stop("manual_stop")
                return
            session = self._inspection_session
            if session is not None and not session.finalized:
                try:
                    session.record_event(
                        "manual_stop",
                        severity="warning",
                        message="人工在连接/监听启动/启动准备阶段取消一键检测；未发送运动指令",
                    )
                except (OSError, RuntimeError, ValueError):
                    pass
            if self._inspection_launch_in_progress:
                self.countdown_status_label.setText(
                    f"{self._inspection_display_name()} · 已请求取消，等待后台启动准备退出……"
                )
                self._append_local_log(
                    "一键检测",
                    "人工停止已锁存；后台准备完成前不会发送运动指令，也不会提前关闭报告会话。",
                )
                return
            report = self._finish_inspection_reporting(
                "manual_stop",
                stop_confirmed=True,
            )
            self._show_inspection_report(report)
            return
        self._request_test_stop("manual_stop")

    @staticmethod
    def _stop_reason_priority(reason: str) -> int:
        return {
            "hard_fuse": 100,
            "high_temperature": 90,
            "ssh_disconnect": 80,
            "runtime_error": 70,
            "remote_process_exit": 65,
            "timer_expired": 50,
            "manual_stop": 40,
        }.get(reason, 10)

    def _promote_stop_reason(self, reason: str) -> str:
        """Keep the highest-priority cause observed during this run."""
        normalized_reason = str(reason).strip() or "runtime_error"
        if (
            not self._timed_run_stop_reason
            or self._stop_reason_priority(normalized_reason)
            > self._stop_reason_priority(self._timed_run_stop_reason)
        ):
            self._timed_run_stop_reason = normalized_reason
        return self._timed_run_stop_reason

    def _request_test_stop(
        self,
        reason: str,
        *,
        disconnect_after: bool = False,
    ) -> None:
        """Serialize every stop source onto the existing PTY Ctrl+C path."""
        normalized_reason = str(reason).strip() or "runtime_error"
        self._promote_stop_reason(normalized_reason)
        self._timed_run_disconnect_after_stop = (
            self._timed_run_disconnect_after_stop or disconnect_after
        )
        if self._stop_in_progress:
            return
        remote_dir = self.remote_dir_edit.text()
        sudo_password = self.sudo_edit.text()
        inspection_stop = self._inspection_active
        self._stop_in_progress = True
        self._timed_run_stop_requested_ns = time.monotonic_ns()
        if inspection_stop:
            self._inspection_stop_requested_ns = self._timed_run_stop_requested_ns
        if self._deadline_timer.snapshot().running:
            self._deadline_timer.cancel()
        self.countdown_display_timer.stop()

        def stop_complete(_: str) -> None:
            self._stop_in_progress = False
            # The motion process is now down, but collector B remains the same
            # worker.  Return it to the standard feedback source immediately;
            # do not wait behind report materialisation or a modal dialog.
            self._maintain_temperature_feedback_source("rtps")
            process_exit_ns = self.robot.vendor_process_exit_monotonic_ns
            if inspection_stop:
                report = self._finish_inspection_reporting(
                    self._timed_run_stop_reason or normalized_reason,
                    stop_confirmed=True,
                    stop_confirmed_ns=process_exit_ns,
                )
            else:
                report = self._finish_run_reporting(
                    self._timed_run_stop_reason or normalized_reason,
                    stop_confirmed=True,
                    stop_confirmed_ns=process_exit_ns,
                )
            if self._timed_run_disconnect_after_stop and self.robot.connected:
                self._disconnect_robot()
            self._update_controls()
            if report is not None:
                if inspection_stop:
                    self._show_inspection_report(report)
                else:
                    self._show_timed_run_report(report)

        def stop_failed(exc: Exception) -> None:
            self._stop_in_progress = False
            if inspection_stop:
                report = self._finish_inspection_reporting(
                    self._timed_run_stop_reason or normalized_reason,
                    stop_confirmed=False,
                )
            else:
                report = self._finish_run_reporting(
                    self._timed_run_stop_reason or normalized_reason,
                    stop_confirmed=False,
                )
            self._show_error(exc)
            if report is not None:
                if inspection_stop:
                    self._show_inspection_report(report)
                else:
                    self._show_timed_run_report(report)

        try:
            self._run_task(
                "正在向当前厂家终端发送 Ctrl+C…",
                lambda: self.robot.stop_vendor_motion(remote_dir, sudo_password),
                stop_complete,
                stop_failed,
            )
        except Exception as exc:
            # A local scheduling failure is not a remote stop confirmation.
            self._stop_in_progress = False
            if inspection_stop:
                report = self._finish_inspection_reporting(
                    self._timed_run_stop_reason or normalized_reason,
                    stop_confirmed=False,
                )
            else:
                report = self._finish_run_reporting(
                    self._timed_run_stop_reason or normalized_reason,
                    stop_confirmed=False,
                )
            self._show_error(exc)
            if report is not None:
                if inspection_stop:
                    self._show_inspection_report(report)
                else:
                    self._show_timed_run_report(report)
            return

        # Schedule the single Ctrl+C worker first.  Incremental report I/O is
        # deliberately best effort and must never delay the safety action.
        severity = (
            "error"
            if normalized_reason
            in {
                "hard_fuse",
                "high_temperature",
                "ssh_disconnect",
                "runtime_error",
                "remote_process_exit",
            }
            else "info"
        )
        if inspection_stop:
            session = self._inspection_session
            if session is not None and not session.finalized:
                try:
                    session.record_event(
                        "stop_requested",
                        severity=severity,
                        message=f"请求停止：{normalized_reason}",
                        data={"reason": normalized_reason},
                    )
                except (OSError, RuntimeError, ValueError):
                    pass
        else:
            self._record_timed_run_event(
                "stop_requested",
                severity=severity,
                message=f"请求停止：{normalized_reason}",
                data={"reason": normalized_reason},
            )

    def _finish_run_reporting(
        self,
        stop_reason: str,
        *,
        stop_confirmed: bool,
        stop_confirmed_ns: int | None = None,
    ) -> dict[str, Any] | None:
        """Converge all endings onto one idempotent local report finalizer."""
        if self._deadline_timer.snapshot().running:
            self._deadline_timer.cancel()
        self.countdown_display_timer.stop()
        try:
            self._timed_run_awake_guard.release()
        except TimedRunPowerError as exc:
            self._append_local_log("定时运行", f"Windows防休眠状态恢复失败：{exc}")

        session = self._timed_run_session
        dedicated_log = self._timed_run_temperature_log
        temperature_path = dedicated_log.path if dedicated_log is not None else None
        if dedicated_log is not None:
            try:
                dedicated_log.close(stop_reason)
            except OSError as exc:
                if session is not None and not session.finalized:
                    self._record_timed_run_event(
                        "run_temperature_log_error",
                        severity="error",
                        message=f"本次运行温度曲线收尾失败：{exc}",
                        session=session,
                    )

        report: dict[str, Any] | None = None
        if session is not None:
            report_ended_ns = time.monotonic_ns()
            self._flush_timed_run_feedback_slots(
                session,
                ended_ns=report_ended_ns,
            )
            try:
                raw_report: dict[str, Any] | None = None
                materialization_error: Exception | None = None
                # The session freezes its verdict exactly once and can safely
                # retry only a missing JSON/TXT artifact.  One immediate retry
                # handles transient rename/antivirus contention without ever
                # touching the already-closed incremental JSONL again.
                for attempt in range(2):
                    try:
                        raw_report = session.finalize(
                            stop_reason=stop_reason,
                            stop_confirmed=stop_confirmed,
                            ended_ns=report_ended_ns,
                            temperature_log_path=temperature_path,
                            motion_log_path=self._motion_log_path,
                        )
                        break
                    except (OSError, ValueError, RuntimeError) as exc:
                        materialization_error = exc
                        if attempt == 0:
                            self._append_local_log(
                                "运行报告",
                                f"报告物化首次失败，正在补写缺失文件：{exc}",
                            )
                if raw_report is None:
                    assert materialization_error is not None
                    raise materialization_error
                raw_report.update(self._timed_run_metadata)
                raw_report["started_at"] = raw_report.get("start")
                raw_report["ended_at"] = raw_report.get("end")
                raw_report["format"] = "CD1_TIMED_RUN_REPORT_V2"
                raw_report["show_stage_results"] = False
                raw_report["excel_path"] = str(
                    Path(str(raw_report["json_path"])).with_suffix(".xlsx")
                )
                stop_requested_ns = self._timed_run_stop_requested_ns
                if stop_requested_ns is not None:
                    raw_report["stop_requested_elapsed_seconds"] = max(
                        0.0,
                        (stop_requested_ns - session.start_ns) / 1_000_000_000.0,
                    )
                    confirmed_ns = (
                        time.monotonic_ns()
                        if stop_confirmed_ns is None
                        else int(stop_confirmed_ns)
                    )
                    raw_report["stop_confirmation_latency_seconds"] = max(
                        0.0,
                        (confirmed_ns - stop_requested_ns)
                        / 1_000_000_000.0,
                    )
                workbook_error: Exception | None = None
                normalized_report: dict[str, Any] | None = None
                for attempt in range(2):
                    try:
                        _excel_path, normalized = generate_timed_run_workbook(
                            raw_report,
                            raw_report["excel_path"],
                        )
                        normalized_report = dict(normalized)
                        break
                    except (OSError, ValueError, RuntimeError) as exc:
                        workbook_error = exc
                        if attempt == 0:
                            self._append_local_log(
                                "运行报告",
                                f"Excel物化首次失败，正在重试：{exc}",
                            )
                if normalized_report is None:
                    assert workbook_error is not None
                    raise workbook_error
                raw_report["visual_joint_stats"] = normalized_report["joint_stats"]
                self._rewrite_enriched_run_report(raw_report)
                report = normalized_report
                self._timed_run_report = report
                self._append_local_log(
                    "运行报告",
                    f"本次运行{'成功' if raw_report.get('result') == 'success' else '失败'}；"
                    f"Excel={raw_report.get('excel_path')}；"
                    f"TXT={raw_report.get('summary_text_path')}；"
                    f"JSON={raw_report.get('json_path')}",
                )
            except (OSError, ValueError, RuntimeError) as exc:
                self._append_local_log("运行报告", f"报告收尾失败：{exc}")

        planned_seconds = self._countdown_adopted_seconds
        self._timed_run_active = False
        self._timed_run_session = None
        self._timed_run_temperature_log = None
        self._timed_run_feedback_next_due_ns = None
        self._timed_run_last_feedback_identity = None
        self._timed_run_previous_robot_running = False
        self.countdown_adopt_button.setText("已采用")
        if planned_seconds is None:
            self.countdown_status_label.setText(
                "不限时运行已结束 · 下次启动仍为不限时"
            )
        else:
            self.countdown_status_label.setText(
                "本次倒计时已结束 · 下次仍使用 "
                f"{self._format_countdown(planned_seconds)}"
            )
        self.countdown_status_label.setStyleSheet(
            "color: #7F90A9; font-weight: 600;"
        )
        return report

    def _rewrite_enriched_run_report(self, report: Mapping[str, Any]) -> None:
        json_path = Path(str(report.get("json_path", "")))
        if json_path.is_file():
            temporary = json_path.with_suffix(json_path.suffix + ".tmp")
            temporary.write_text(
                json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
                + "\n",
                encoding="utf-8",
            )
            temporary.replace(json_path)

        summary_path = Path(str(report.get("summary_text_path", "")))
        if summary_path.is_file():
            with summary_path.open("a", encoding="utf-8", newline="\n") as stream:
                stream.write("\n控制与停止补充：\n")
                stream.write(
                    f"机器人：{report.get('robot_host') or '未提供'}\n"
                )
                stream.write(
                    "Ctrl+C请求时刻（相对启动）："
                    f"{report.get('stop_requested_elapsed_seconds', '未提供')} 秒\n"
                )
                stream.write(
                    "停止确认耗时："
                    f"{report.get('stop_confirmation_latency_seconds', '未提供')} 秒\n"
                )
                stream.write("参数快照：\n")
                for key, value in sorted(
                    dict(report.get("parameters") or {}).items()
                ):
                    stream.write(f"- {key}={value}\n")

    def _report_for_dialog(self, raw_report: Mapping[str, Any]) -> dict[str, Any]:
        return dict(normalize_timed_run_report(raw_report))

    def _show_timed_run_report(self, report: Mapping[str, Any] | None) -> None:
        if not report:
            return
        dialog = OneClickInspectionReportDialog(report, self)
        dialog.showMaximized()
        dialog.exec_()

    def _restore_services(self) -> None:
        answer = QMessageBox.question(
            self,
            "恢复系统服务",
            "将依次启动 motion_master.service 和 robot_server.service。\n"
            "请确认测试进程已停止。继续吗？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if answer != QMessageBox.Yes:
            return
        sudo_password = self.sudo_edit.text()
        self._run_task(
            "正在恢复服务…",
            lambda: self.robot.restore_services(sudo_password),
            lambda output: QMessageBox.information(self, "服务已恢复", str(output)),
        )

    def _append_local_log(self, category: str, message: str) -> None:
        safe = html.escape(f"[{category}] {humanize_runtime_text(message)}")
        self.log_view.append(f"<span style='color:#7ED7C7'>{safe}</span>")
        self._append_motion_file_log(f"[{category}] {message}")

    def _begin_local_motion_log(
        self,
        legs: list[int],
        joints: list[int],
        parameters: dict[str, Any],
        *,
        hard_fused_joints: tuple[tuple[int, int], ...] = (),
    ) -> None:
        """Open one PC-local UTF-8 log; nothing is persisted on the robot."""
        log_dir = self.data_dir / "logs"
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        model_slug = self.parameter_dialog.current_model.lower()
        path = log_dir / f"{model_slug}-runtime7-{stamp}.log"
        header = {
            "started_local": datetime.now().isoformat(timespec="seconds"),
            "robot": self.robot.host_label,
            "device_model": self.parameter_dialog.current_model,
            "runtime_service_topology": (
                self.robot.runtime_service_topology.as_dict()
                if self.robot.runtime_service_topology is not None
                else {}
            ),
            "runtime": REMOTE_RUNTIME_DIR,
            "legs": legs,
            "joints": joints,
            "hard_fused_joints": [
                {"leg": leg, "joint": joint}
                for leg, joint in hard_fused_joints
            ],
            "hard_fuse_persistence": "connection_only_not_saved",
            "no_motion_connectivity_test": not legs or not joints,
            "parameters": {
                key: parameters[key]
                for key in (
                    "kp_hipx", "kd_hipx", "kp_hipy", "kd_hipy",
                    "kp_knee", "kd_knee", "kp_foot", "kd_foot",
                    "swing_frequency",
                    "amplitude0", "offset0", "phase0",
                    "amplitude1", "offset1", "phase1",
                    "amplitude2", "offset2", "phase2",
                    "amplitude3", "offset3", "phase3",
                )
            },
        }
        with self._motion_log_lock:
            path.write_text(
                json.dumps(header, ensure_ascii=False, indent=2)
                + "\n--- runtime output ---\n",
                encoding="utf-8",
            )
            self._motion_log_path = path
        # Persist each SSH line in the reader thread. The 4000-line QTextEdit
        # queue remains a preview only and can no longer truncate this file.
        self.robot.set_log_sink(self._append_motion_file_log)
        self.log_view.append(
            html.escape(f"[本地日志] {self._motion_log_path}")
        )

    def _append_motion_file_log(self, line: str) -> None:
        error: OSError | None = None
        failed_path: Path | None = None
        try:
            with self._motion_log_lock:
                path = self._motion_log_path
                if path is None:
                    return
                with path.open("a", encoding="utf-8", newline="\n") as stream:
                    stream.write(line.rstrip("\r\n") + "\n")
        except OSError as exc:
            error = exc
            with self._motion_log_lock:
                failed_path = self._motion_log_path
                self._motion_log_path = None
        if error is not None:
            log_runtime_event(
                "cd1.runtime7.local_log_write_failed",
                exception_type=error.__class__.__name__,
                path=str(failed_path or ""),
            )

    def _poll_state(self) -> None:
        connected_now = self.robot.connected
        if self._last_robot_connected and not connected_now:
            # Covers an unexpected SSH/transport loss as well as explicit UI
            # disconnects.  A reconnect always starts with all 16 available.
            self._stop_temperature_monitor(silent=True)
            self._end_temperature_session_log("transport_disconnected")
            self._reset_joint_hard_fuses("transport_disconnected")
            if self._inspection_active:
                self._drain_inspection_sequence_events()
                session = self._inspection_session
                if session is not None and not session.finalized:
                    try:
                        session.record_event(
                            "ssh_disconnect",
                            severity="error",
                            message="SSH控制连接在一键检测中断开；不会自动恢复运动",
                        )
                    except (OSError, RuntimeError, ValueError):
                        pass
                report = self._finish_inspection_reporting(
                    "ssh_disconnect",
                    stop_confirmed=False,
                )
                QMessageBox.critical(
                    self,
                    "一键检测异常中断",
                    "SSH控制连接已断开，程序不会自动恢复运动。\n"
                    "控制进程停止和机械关节停稳均未确认，请立即现场检查并准备实体急停。",
                )
                self._show_inspection_report(report)
            if self._timed_run_active:
                session = self._timed_run_session
                if session is not None and not session.finalized:
                    self._record_timed_run_event(
                        "ssh_disconnect",
                        severity="error",
                        message=(
                            "SSH控制连接在运行中断开；不会自动恢复运动，"
                            "远端停止状态无法确认"
                        ),
                        session=session,
                    )
                stop_reason = self._promote_stop_reason("ssh_disconnect")
                report = self._finish_run_reporting(
                    stop_reason,
                    stop_confirmed=False,
                )
                QMessageBox.critical(
                    self,
                    "运行异常中断",
                    "SSH控制连接已断开，程序不会自动恢复运动。\n"
                    "远端停止状态未确认，请立即现场检查并准备实体急停。",
                )
                if report is not None:
                    self._show_timed_run_report(report)
        self._last_robot_connected = connected_now
        # Apply process-boundary events before consuming the newest feedback
        # snapshot.  This prevents restart/countdown samples from being
        # attributed to the phase that just ended and ensures the first valid
        # sample after CD1_STAGE_FRAME belongs to the new phase.
        self._drain_inspection_sequence_events()
        self._drain_temperature_worker()
        telemetry_sequence, telemetry_lines = self.robot.telemetry_after(
            self._temperature_telemetry_sequence
        )
        self._temperature_telemetry_sequence = telemetry_sequence
        self.robot.discard_telemetry_through(telemetry_sequence)
        # Runtime7 direct has no standard DDS services. While its vendor process
        # is running, the preload already mirrors the exact checksum-valid ECAN
        # frame returned to swing_leg_run. Consume that lossless local queue
        # directly instead of relying only on the /proc/<pid>/mem compatibility
        # scanner, whose cached address can become stale during a long run.
        topology = self.robot.runtime_service_topology
        if (
            self._temperature_monitor_enabled
            and topology is not None
            and topology.mode == SERVICE_TOPOLOGY_RUNTIME7_DIRECT
        ):
            for offset, line in enumerate(telemetry_lines, start=1):
                try:
                    raw_snapshot = parse_temperature_tap_line(
                        line,
                        self.robot.host_label or self.host_edit.text().strip(),
                        max(1, telemetry_sequence - len(telemetry_lines) + offset),
                    )
                    self._apply_temperature_snapshot(
                        self._temperature_tracker.update(raw_snapshot)
                    )
                except (ValueError, RuntimeError) as exc:
                    self._append_local_log(
                        "反馈",
                        f"Runtime7进程内只读反馈解析失败：{exc}",
                    )
        sequence, lines = self.robot.logs_after(self.log_sequence)
        self.log_sequence = sequence
        for line in lines:
            self.log_view.append(html.escape(humanize_runtime_text(line)))
            self._update_limit_status_from_log(line)
            inspection_phase = INSPECTION_PHASE_LOG_RE.search(line)
            if (
                inspection_phase
                and self._inspection_active
                and self._inspection_sequence is None
            ):
                observed_index = int(inspection_phase.group(1))
                observed_count = int(inspection_phase.group(2))
                session = self._inspection_session
                if (
                    session is not None
                    and not session.finalized
                    and observed_count == len(self._inspection_phases)
                    and observed_index == self._inspection_last_remote_phase_index + 1
                ):
                    marker_ns = time.monotonic_ns()
                    try:
                        session.phase_started(observed_index, captured_ns=marker_ns)
                        self._inspection_last_remote_phase_index = observed_index
                        self._inspection_feedback_next_due_ns = marker_ns
                        self._inspection_last_feedback_identity = None
                        phase = self._inspection_phases[observed_index - 1]
                        self.countdown_status_label.setText(
                            f"{self._inspection_display_name()} · "
                            f"{observed_index}/{observed_count} {phase.display_name} · "
                            f"本阶段{phase.duration_seconds}秒"
                        )
                    except (OSError, RuntimeError, ValueError) as exc:
                        self._append_local_log("一键检测报告", f"阶段标记写入失败：{exc}")
            if (
                self._timed_run_active
                and "硬熔断" in line
                and ("不一致" in line or "闭锁停止" in line)
            ):
                session = self._timed_run_session
                if session is not None and not session.finalized:
                    self._record_timed_run_event(
                        "hard_fuse",
                        severity="error",
                        message="硬熔断帧校验异常，远端已按最高优先级闭锁停止",
                        data={"log_line": line},
                        session=session,
                    )
                self._promote_stop_reason("hard_fuse")
            if self._inspection_active and self._inspection_sequence is None and (
                "一键检测远端阶段" in line
                or "一键检测完成标记" in line
                or "正在闭锁停止" in line
            ):
                session = self._inspection_session
                if session is not None and not session.finalized:
                    try:
                        session.record_event(
                            "runtime_protocol_error",
                            severity="error",
                            message=line,
                        )
                    except (OSError, RuntimeError, ValueError):
                        pass
        if lines:
            bar = self.log_view.verticalScrollBar()
            bar.setValue(bar.maximum())
        self._drain_inspection_sequence_events()
        self._record_timed_run_missing_if_due()
        self._record_inspection_missing_if_due()
        running_now = self.robot.running
        if (
            self._inspection_active
            and self._inspection_sequence is None
            and self._inspection_cancel_event.is_set()
            and running_now
            and not self._stop_in_progress
        ):
            self._request_test_stop(
                self._inspection_cancel_reason or "manual_stop"
            )
        if (
            self._inspection_active
            and self._inspection_sequence is None
            and self._inspection_previous_robot_running
            and not running_now
            and not self._stop_in_progress
        ):
            self._maintain_temperature_feedback_source("rtps")
            if self.robot.inspection_complete_seen and not self.robot.inspection_violation:
                reason = "inspection_complete"
                stop_confirmed = True
            else:
                reason = "remote_process_exit"
                stop_confirmed = True
                session = self._inspection_session
                if session is not None and not session.finalized:
                    try:
                        session.record_event(
                            "runtime_error",
                            severity="error",
                            message=(
                                "远端控制进程在全部阶段完成前退出："
                                + (self.robot.inspection_violation or "未收到完整完成标记")
                            ),
                        )
                    except (OSError, RuntimeError, ValueError):
                        pass
            report = self._finish_inspection_reporting(
                reason,
                stop_confirmed=stop_confirmed,
            )
            self._show_inspection_report(report)
        if (
            self._timed_run_active
            and self._timed_run_previous_robot_running
            and not running_now
            and not self._stop_in_progress
        ):
            # A spontaneous remote exit is also a source edge for the same B.
            # Switch before report finalisation/dialog display can delay it.
            self._maintain_temperature_feedback_source("rtps")
            reason = self._promote_stop_reason("remote_process_exit")
            session = self._timed_run_session
            if session is not None and not session.finalized:
                self._record_timed_run_event(
                    "runtime_error",
                    severity="error",
                    message=f"远端运行进程在未收到本机停止确认前退出：{reason}",
                    session=session,
                )
            report = self._finish_run_reporting(reason, stop_confirmed=True)
            if report is not None:
                self._show_timed_run_report(report)
        self._timed_run_previous_robot_running = running_now
        self._inspection_previous_robot_running = (
            running_now if self._inspection_active else False
        )
        self._maintain_temperature_feedback_source()
        self._update_controls()

    def _maintain_temperature_feedback_source(
        self,
        requested_mode: str | None = None,
    ) -> None:
        """Hand one persistent B between sources without an early start edge.

        ``robot.running`` becomes true as soon as the vendor process is
        spawned, several seconds before its exact "测试开始" marker.  Therefore
        a rising edge is deliberately *not* enough to request ``process``;
        the successful vendor-start callback passes that mode explicitly.
        Falling edges may still return B to the standard source immediately.
        """
        running = self.robot.running
        motion_just_ended = self._temperature_previous_robot_running and not running
        self._temperature_previous_robot_running = running
        worker = self._temperature_worker
        target_mode = requested_mode or ("rtps" if motion_just_ended else None)
        if (
            worker is not None
            and self._temperature_monitor_enabled
            and target_mode is not None
        ):
            try:
                switched = worker.client.request_profile(target_mode)
            except Exception as exc:
                self._append_local_log(
                    "反馈",
                    f"温度采集源自动交接失败：{exc}",
                )
            else:
                if switched:
                    target_label = (
                        "厂家进程只读旁路"
                        if target_mode == "process"
                        else "标准DDS反馈"
                    )
                    self.temperature_status_label.setText(
                        f"正在由同一个B切换到{target_label}…"
                    )
                    self._append_local_log(
                        "反馈",
                        f"运行状态变化：同一个B立即切换到{target_label}，不新建第二采集者",
                    )
                    self._record_timed_run_event(
                        "feedback_source_handoff",
                        severity="info",
                        message=f"计划内反馈源交接：同一个B切换到{target_label}",
                        data={
                            "target_mode": target_mode,
                            "collector_restarted": False,
                        },
                    )
        # A joint start/stop edge or a quiet source must never restart or
        # restore the temperature service behind collector B. B remains the
        # sole receiver for the full monitoring session; it keeps performing
        # its own compatible, sequential source checks without being replaced.
        # Only an explicit monitor stop/restart or a device/SSH disconnect may
        # end this session. Missing frames remain visible to the report.
        return

    def _drain_temperature_worker(self) -> None:
        worker = self._temperature_worker
        if worker is None:
            return
        # A worker can be replaced/stopped while a queued GUI timer callback is
        # still pending.  Treat a malformed drain result as an empty batch so
        # an auxiliary telemetry object (or a test double during teardown)
        # cannot raise through Qt's event loop and terminate the application.
        events = worker.drain()
        if not isinstance(events, (list, tuple)):
            return
        for event in events:
            if not isinstance(event, tuple) or len(event) != 2:
                continue
            kind, value = event
            if kind == "snapshot":
                if not self._temperature_monitor_enabled:
                    continue
                snapshot = value
                if not isinstance(snapshot, JointFeedbackSnapshot):
                    continue
                self._temperature_error_count = 0
                self._temperature_last_error = ""
                try:
                    self._apply_temperature_snapshot(
                        self._temperature_tracker.update(snapshot)
                    )
                except Exception as exc:
                    self._append_local_log("反馈", f"温度反馈应用失败：{exc}")
            elif kind == "state":
                if not self._temperature_monitor_enabled:
                    continue
                message = str(value)
                if message.startswith("等待"):
                    if self._temperature_last_sample_monotonic > 0.0:
                        # A source handoff must not make live values disappear.
                        # Keep the last real frame visible, but label it as
                        # stale rather than pretending it is a new sample.
                        self.temperature_status_label.setText(
                            humanize_runtime_text(message)
                            + "；暂时保留上一帧真实数据，等待新反馈"
                        )
                    else:
                        self.temperature_status_label.setText(
                            humanize_runtime_text(message)
                        )
                        self._clear_temperature_labels()
                else:
                    self.temperature_status_label.setText(
                        humanize_runtime_text(message)
                    )
            elif kind == "error":
                if not self._temperature_monitor_enabled:
                    continue
                exc = value
                self._temperature_error_count += 1
                message = str(exc) or exc.__class__.__name__
                if (
                    message != self._temperature_last_error
                    or self._temperature_error_count in (1, 3, 6)
                ):
                    self._append_local_log("反馈", message)
                self._temperature_last_error = message
            elif kind == "finished":
                try:
                    ownership = worker.client.export_pending_remote_ownership()
                except Exception as exc:
                    ownership = None
                    self._append_local_log(
                        "反馈",
                        f"温度采集远端所有权读取失败：{exc}",
                    )
                self._temperature_pending_remote_ownership = (
                    dict(ownership) if isinstance(ownership, Mapping) else None
                )
                if self._temperature_worker is worker:
                    self._temperature_worker = None
                restart = (
                    self._temperature_monitor_restart_pending
                    and self.robot.connected
                )
                self._temperature_monitor_restart_pending = False
                if restart:
                    self._start_temperature_monitor()
                    continue
                if self._temperature_monitor_enabled and self.robot.connected:
                    self.temperature_status_label.setText("反馈线程已停止，可重新启动")

    def _update_limit_status_from_log(self, line: str) -> None:
        """Surface only verified limit-search milestones on the main page."""
        text = line.removeprefix("[stderr] ").strip()
        first_token = text.split(maxsplit=1)[0] if text else ""
        if first_token == "ISOLATOR_WAITING_FEEDBACK":
            self.limit_status_label.setText("限位：等待所选关节的真实反馈；当前不出力。")
            return
        match = _LIMIT_CONTACT_RE.search(text)
        if match:
            leg, joint, hit = match.groups()
            self.limit_status_label.setText(
                f"限位：{axis_display_name(leg, joint)} 已确认第{hit}侧，"
                "正在回退并寻找另一侧。"
            )
            return
        match = _LIMIT_RETURN_RE.search(text)
        if match:
            leg, joint, _hits = match.groups()
            self.limit_status_label.setText(
                f"限位：{axis_display_name(leg, joint)} 两侧均已确认，正在回到中点。"
            )
            return
        match = _LIMIT_COMPLETE_RE.search(text)
        if match:
            leg, joint = match.groups()
            self.limit_status_label.setText(
                f"限位：{axis_display_name(leg, joint)} 已完成双侧限位并释放。"
            )
            return
        if (
            first_token == "LIMIT_SEARCH_REVERSE"
            and "reason=software_travel_cap" in text
        ):
            self.limit_status_label.setText("限位：未确认机械触限，已到探索上限并回摆；不记录为限位。")

    def _update_controls(self) -> None:
        connected = self.robot.connected
        running = self.robot.running
        busy = self.busy_count > 0
        motion_supported = not self._has_unsupported_joint_selection()

        if busy:
            gate_text = "正在执行操作，请等待实时日志返回。"
            gate_warning = False
        elif running:
            gate_text = "测试正在运行；停止只发送真实Ctrl+C，异常时使用实体急停。"
            gate_warning = True
        elif not connected:
            gate_text = (
                "连接后自动按SHA256核对并同步电脑CD1\\7到机器人/home/user/7。"
            )
            gate_warning = False
        elif not self.deployed:
            gate_text = "SSH已连接，但/home/user/7尚未完成逐文件校验。"
            gate_warning = True
        elif not motion_supported:
            gate_text = "当前动作选择无效，请查看中间栏说明。"
            gate_warning = True
        else:
            gate_text = "运行包已校验；启动时仅创建临时INI并以前台PTY运行。"
            gate_warning = False
        if connected and not busy and not running:
            gate_text = (
                "CD1新版独立关节程序已接入：运行源为 /home/user/7；"
                "所选腿写入 enable_legs_mask，所选关节写入对应的16路开关。"
            )
            gate_warning = False
        self.start_gate_label.setObjectName("WarningBox" if gate_warning else "CardHint")
        self.start_gate_label.setText(gate_text)
        _refresh_style(self.start_gate_label)

        self.connect_button.setEnabled(not connected and not busy)
        self.disconnect_button.setEnabled(connected and not running and not busy)
        self.preflight_button.setEnabled(connected and not running and not busy)
        self.deploy_button.setEnabled(connected and not running and not busy)
        self.start_button.setEnabled(
            connected
            and self.deployed
            and motion_supported
            and not running
            and not busy
            and not self._inspection_active
        )
        inspection_supported = not self._automatic_inspection_block_reason()
        inspection_entry_enabled = (
            not running
            and not busy
            and not self._inspection_active
            and not self._timed_run_active
            and (not connected or inspection_supported)
        )
        self.quick_inspection_button.setEnabled(inspection_entry_enabled)
        self.complete_inspection_button.setEnabled(inspection_entry_enabled)
        self.deploy_button.setToolTip(
            "按需检查ECAN并将缺失DEB上传到/home/user；同时按SHA256同步电脑CD1/7到/home/user/7"
        )
        self.start_button.setToolTip(
            "从/home/user/7创建临时副本，运行后只允许真实Ctrl+C停止"
            if motion_supported
            else gate_text
        )
        # Keep one explicit stop path available while the startup worker waits
        # for the countdown, but disable it after the first request so two
        # callbacks cannot race on the same PTY.
        self.stop_button.setEnabled(
            not self._stop_in_progress
            and (
                (connected and running)
                or (self._inspection_active and not running)
            )
        )
        self.restore_button.setEnabled(connected and not running and not busy)
        self.temperature_monitor_button.setEnabled(True)
        self.temperature_history_button.setEnabled(True)
        self.temperature_log_directory_button.setEnabled(
            not self._temperature_session_log.is_open and not busy
        )
        selectors_enabled = not running and not busy and not self._inspection_active
        for button in self.leg_buttons:
            button.setEnabled(selectors_enabled)
        joints_enabled = selectors_enabled
        for button in self.joint_buttons:
            button.setEnabled(joints_enabled)
        self.motion_mode_combo.setEnabled(selectors_enabled)
        self.run_count_spin.setEnabled(selectors_enabled)
        self.wheel_speed_control_spin.setEnabled(selectors_enabled)
        self.test_environment_combo.setEnabled(selectors_enabled)
        self.test_environment_ack_button.setEnabled(
            selectors_enabled
            and self.test_environment_combo.currentData() != "unconfirmed"
        )
        self.parameter_button.setEnabled(selectors_enabled)
        self.parameter_dialog.set_model_switch_enabled(True)
        self.hard_fuse_button.setEnabled(
            connected and not running and not busy
        )
        countdown_editor_enabled = (
            not running
            and not busy
            and not self._timed_run_active
            and not self._inspection_active
        )
        for button in self.countdown_preset_buttons:
            button.setEnabled(countdown_editor_enabled)
        self.countdown_hour_spin.setEnabled(countdown_editor_enabled)
        self.countdown_minute_spin.setEnabled(countdown_editor_enabled)
        self.countdown_second_spin.setEnabled(countdown_editor_enabled)
        self.countdown_adopt_button.setEnabled(countdown_editor_enabled)

        if busy:
            return
        if self._inspection_active:
            self.status_pill.set_state("warn", self._inspection_display_name())
        elif running:
            self.status_pill.set_state("warn", "测试运行中")
        elif connected:
            self.status_pill.set_state("ok", self.robot.host_label)
        else:
            self.status_pill.set_state("idle", "未连接")

    def closeEvent(self, event: QCloseEvent) -> None:
        if (
            self.robot.running
            or self.busy_count
            or self._timed_run_active
            or self._inspection_active
        ):
            if self.robot.running:
                reason = "motion_running"
            elif self._timed_run_active or self._inspection_active:
                reason = "run_report_pending"
            else:
                reason = "background_task_running"
            log_runtime_event(
                "application.close_blocked",
                reason=reason,
                busy_count=self.busy_count,
            )
            message = (
                "为避免失去控制，请先停止测试进程再关闭窗口。"
                if self.robot.running
                else (
                    "本次运行正在生成最终报告，请等待结束弹窗出现后再关闭窗口。"
                    if self._timed_run_active or self._inspection_active
                    else "连接、预检或部署任务仍在后台执行，请等待任务结束后再关闭窗口。"
                )
            )
            QMessageBox.warning(self, "当前任务尚未安全结束", message)
            event.ignore()
            return
        self._stop_temperature_monitor(silent=True)
        self._end_temperature_session_log("application_close")
        if self._deadline_timer.snapshot().running:
            self._deadline_timer.cancel()
        try:
            self._timed_run_awake_guard.release()
        except TimedRunPowerError:
            pass
        self._save_settings()
        self.robot.set_log_sink(None)
        self.robot.disconnect()
        event.accept()
