from __future__ import annotations

import html
import re
import time
import traceback
from pathlib import Path
from typing import Any, Callable

from PyQt5.QtCore import QObject, QRunnable, QSettings, Qt, QThreadPool, QTimer, pyqtSignal, pyqtSlot
from PyQt5.QtGui import QCloseEvent
from PyQt5.QtWidgets import (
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
    QSpinBox,
    QTextEdit,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from controller.archive import ArchiveError, inspect_archive
from controller.connection_defaults import (
    ConnectionDefaultsError,
    derive_cd1_aos_control_host,
    load_cd1_connection_defaults,
)
from controller.leg3_calibration import calibration_path, load_profile
from controller.existing_factory_runtime import ExistingFactoryReferenceAdapter
from controller.compatibility import (
    CompatibilityProfile,
    FATIGUE_RUNTIME_OPERATION,
    LIMIT_EXPLORATION_OPERATION,
    PcNetworkProfile,
    WHEEL_LOW_SPEED_OPERATION,
    choose_identity_endpoint,
    discover_pc_network,
    write_profile_bundle,
)
from controller.robot import (
    HostKeyConfirmationRequired,
    RobotConnection,
    RobotError,
)
from controller.reference_runtime import (
    DebugTraceRecorder,
    MotionSelection,
    ReferenceRuntimeError,
    create_reference_operation_schedule,
    create_test_environment_policy,
)
from controller.runtime_debug import log_runtime_event
from controller.temperature import (
    TemperatureSnapshot,
    TemperatureStreamClient,
    append_temperature_history,
)


# Temperature always remains visible in the main program.  The reader accepts
# only a complete 16-joint snapshot and otherwise shows a clear feedback
# waiting/error state; it never fills the grid with invented values.
TEMPERATURE_MONITORING_ENABLED = True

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


class TemperatureMonitorSignals(QObject):
    snapshot = pyqtSignal(object)
    state = pyqtSignal(str)
    error = pyqtSignal(object)
    finished = pyqtSignal()


class TemperatureMonitorWorker(QRunnable):
    """Keep the blocking SSH/ROS stream entirely outside the GUI thread."""

    def __init__(self, client: TemperatureStreamClient):
        super().__init__()
        self.client = client
        self.signals = TemperatureMonitorSignals()

    def stop(self) -> None:
        self.client.stop()

    @pyqtSlot()
    def run(self) -> None:
        try:
            self.client.run(
                self.signals.snapshot.emit,
                self.signals.state.emit,
                self.signals.error.emit,
            )
        except Exception as exc:
            log_runtime_event(
                "temperature_worker.exception",
                exception_type=exc.__class__.__name__,
                message=str(exc),
                traceback=traceback.format_exc(),
            )
            self.signals.error.emit(exc)
        finally:
            self.signals.finished.emit()


def _refresh_style(widget: QWidget) -> None:
    widget.style().unpolish(widget)
    widget.style().polish(widget)
    widget.update()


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
            "kp": 400.0,
            "kd": 20.0,
            "kp1": 8.0,
            "kd1": 0.8,
            "swing_freq": 0.05,
            "motion_amplitude": 0.250,
            "wheel_amplitude": 0.004,
            "motion_seconds": 8.0,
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
            "kp": 400.0,
            "kd": 20.0,
            "kp1": 8.0,
            "kd1": 0.8,
            "swing_freq": 0.10,
            "motion_amplitude": 0.250,
            "wheel_amplitude": 0.008,
            "motion_seconds": 8.0,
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
            "kp": 400.0,
            "kd": 20.0,
            "kp1": 8.0,
            "kd1": 0.8,
            "swing_freq": 0.10,
            "motion_amplitude": 0.250,
            "wheel_amplitude": 0.020,
            "motion_seconds": 8.0,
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

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("受保护限位与疲劳参数")
        self.setModal(True)
        self.setMinimumWidth(760)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.setSpacing(14)

        title = QLabel("受保护限位、低速轮动与疲劳分段")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)
        hint = QLabel(
            "这里的值只生成电脑端动作合同，不会自行解锁发送。J1～J3按低速"
            "接近、连续阻力确认、退让和反向状态机运行；J4使用反馈限速轮组。"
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
        layout.addLayout(preset_row)

        # Historical vendor gain/frequency values remain available to the
        # immutable-package parser but are intentionally not exposed as a way
        # to bypass the verified reference contract.
        self.kp_spin = self._spin(400.0, 5.0, 1, 0.0, 1000.0)
        self.kd_spin = self._spin(20.0, 0.5, 1, 0.0, 100.0)
        self.kp1_spin = self._spin(8.0, 1.0, 1, 0.0, 30.0)
        self.kd1_spin = self._spin(0.8, 0.1, 1, 0.0, 3.0)
        self.freq_spin = self._spin(0.05, 0.01, 2, 0.01, 0.5)

        layout.addWidget(QLabel("实际进入动作合同的参数"))
        safety_grid = QGridLayout()
        safety_grid.setHorizontalSpacing(12)
        safety_grid.setVerticalSpacing(10)
        self.amplitude_spin = self._spin(0.250, 0.005, 3, 0.005, 1.50)
        self.wheel_amplitude_spin = self._spin(0.004, 0.001, 3, 0.001, 0.20)
        self.motion_seconds_spin = self._spin(8.0, 1.0, 1, 2.0, 15.0)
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
            ("J1-J3最大半行程（rad）", self.amplitude_spin, 0, 0),
            ("J1-J3接近速度（rad/s）", self.limit_speed_spin, 0, 1),
            ("J1-J3加速度（rad/s²）", self.limit_acceleration_spin, 0, 2),
            ("腿关节接触扭矩（N·m）", self.torque_limit_spin, 1, 0),
            ("轮关节接触扭矩（N·m）", self.wheel_torque_limit_spin, 1, 1),
            ("连续确认帧数", self.contact_samples_spin, 1, 2),
            ("停滞速度阈值（rad/s）", self.velocity_limit_spin, 2, 0),
            ("接触退让距离（rad）", self.position_margin_spin, 2, 1),
            ("反馈超时（s）", self.feedback_timeout_spin, 2, 2),
            ("温度上限（°C）", self.temperature_limit_spin, 3, 0),
            ("请求单循环时长（s）", self.motion_seconds_spin, 3, 1),
            ("J4共同目标速度（rad/s）", self.wheel_speed_spin, 3, 2),
            ("每段循环数", self.segment_cycles_spin, 4, 0),
            ("段间暂停（s）", self.segment_pause_spin, 4, 1),
            ("总时长硬上限（h）", self.maximum_hours_spin, 4, 2),
        )
        for label_text, widget, row, column in safety_fields:
            field = QVBoxLayout()
            field.setSpacing(4)
            field.addWidget(QLabel(label_text))
            field.addWidget(widget)
            safety_grid.addLayout(field, row, column)
        layout.addLayout(safety_grid)

        self.safety_notice = QLabel(
            "腿关节必须先取得新鲜反馈才会起动；早期阻力只按障碍退让反向，"
            "接近搜索边缘的连续阻力才可能计为限位。J4反馈丢失或实际轮速超限"
            "会立即闭锁。所有参数在运行期间冻结，重新启动程序后恢复保守默认值。"
        )
        self.safety_notice.setObjectName("WarningBox")
        self.safety_notice.setWordWrap(True)
        layout.addWidget(self.safety_notice)

        buttons = QDialogButtonBox(QDialogButtonBox.Save | QDialogButtonBox.Cancel)
        buttons.button(QDialogButtonBox.Save).setText("保存参数")
        buttons.button(QDialogButtonBox.Cancel).setText("取消")
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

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
            "kp": self.kp_spin.value(),
            "kd": self.kd_spin.value(),
            "kp1": self.kp1_spin.value(),
            "kd1": self.kd1_spin.value(),
            "swing_freq": self.freq_spin.value(),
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
        return result

    def accept(self) -> None:
        try:
            self.values()
        except ValueError as exc:
            QMessageBox.warning(self, "限位参数无效", str(exc))
            return
        super().accept()

    def restore(self, values: dict[str, Any]) -> None:
        self.kp_spin.setValue(float(values["kp"]))
        self.kd_spin.setValue(float(values["kd"]))
        self.kp1_spin.setValue(float(values["kp1"]))
        self.kd1_spin.setValue(float(values["kd1"]))
        self.freq_spin.setValue(float(values["swing_freq"]))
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
        connection_settings_path: Path | None = None,
        sdk_program_path: Path | None = None,
        direct_base_source_path: Path | None = None,
        direct_cycle_source_path: Path | None = None,
        factory_isolator_source_path: Path | None = None,
        factory_binary_path: Path | None = None,
        factory_config_path: Path | None = None,
        settings: QSettings | None = None,
    ):
        super().__init__()
        self.archive_path = archive_path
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
        self.robot = RobotConnection(
            data_dir / "known_hosts",
            command_snapshot_source_path=(
                payload_dir / "cd1_raw_command_snapshot.py"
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
        self.preflight_ok = False
        self.deployed = False
        self.compatibility_profile: CompatibilityProfile | None = None
        self.pc_network_profile = PcNetworkProfile(
            "unverified", detail="尚未执行电脑网卡只读检测"
        )
        self.log_sequence = 0
        self.data_dir = data_dir
        self.temperature_history_path = data_dir / "temperature_history.csv"
        self.temperature_warning_celsius = 65.0
        self._temperature_monitor_enabled = False
        self._temperature_worker: TemperatureMonitorWorker | None = None
        self._temperature_last_error = ""
        self._temperature_error_count = 0
        self._temperature_last_history_write = 0.0
        self._temperature_history_error_reported = False
        self.check_rows: list[CheckRow] = []
        self.leg_buttons: list[QToolButton] = []
        self.joint_buttons: list[QToolButton] = []
        self._updating_motion_selection = False
        self._fixture_selection_signature: (
            tuple[tuple[int, ...], tuple[int, ...]] | None
        ) = None
        self._fixture_acknowledged_signature: (
            tuple[str, tuple[int, ...], tuple[int, ...]] | None
        ) = None
        self.setWindowTitle("Swing Leg Console · 摆腿关节测试工具（测试版）")
        self.setMinimumSize(1200, 760)
        self.resize(1440, 900)
        self._build_ui()
        self._load_settings()
        if connection_settings_path is not None:
            self._load_connection_defaults(connection_settings_path)
        self._load_archive_info()

        self.poll_timer = QTimer(self)
        self.poll_timer.timeout.connect(self._poll_state)
        self.poll_timer.start(350)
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
        title = QLabel("摆腿关节测试工具")
        title.setObjectName("Title")
        title_box.addWidget(title)
        self.payload_label = QLabel("测试版 · 正在校验程序包")
        self.payload_label.setObjectName("Subtitle")
        title_box.addWidget(self.payload_label)
        header.addLayout(title_box)
        header.addStretch(1)
        safety = QLabel("测试版  ·  小幅低速关节测试")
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
        card, layout = self._card("01  连接与权限", "SSH 和 sudo 放在一起，密码只保留在当前窗口。")
        self.connection_source_label = QLabel("连接配置：手动输入")
        self.connection_source_label.setProperty("muted", True)
        layout.addWidget(self.connection_source_label)
        self.compatibility_label = QLabel("兼容性：尚未检测；运动入口默认锁定")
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
        self.remote_dir_edit = QLineEdit("/home/user/swing-leg-test")
        layout.addWidget(self.remote_dir_edit)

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
        for index in range(4):
            button = QToolButton()
            button.setObjectName("LegButton")
            button.setText(f"腿 {index + 1}")
            button.setCheckable(True)
            button.setChecked(index == 0)
            button.setToolTip(f"选择腿 {index + 1}")
            self.leg_buttons.append(button)
            legs.addWidget(button)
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
            button.setText(
                f"关节 {index + 1}" if index < 3 else "关节 4（轮）"
            )
            button.setCheckable(True)
            button.setChecked(index == 0)
            button.setMinimumHeight(40)
            button.setToolTip(f"选择关节 {index + 1}")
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
            "关节支架：机身固定，J1-J3全行程净空", "body_joint_fixture"
        )
        self.test_environment_combo.addItem(
            "轮子支架：机身固定，所选J4全部悬空", "wheel_fixture"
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

        parameter_row = QHBoxLayout()
        self.parameter_summary = QLabel()
        self.parameter_summary.setProperty("muted", True)
        self.parameter_summary.setWordWrap(True)
        self.run_count_spin = QSpinBox()
        self.run_count_spin.setRange(1, 200_000)
        self.run_count_spin.setValue(1)
        self.run_count_spin.setMinimumWidth(80)
        # Visible J4 speed is a PC-side plan setting.  Its value is mirrored
        # to the hidden parameter dialog; no existing telemetry UI is changed.
        self.wheel_speed_control_spin = QDoubleSpinBox()
        self.wheel_speed_control_spin.setRange(0.01, 0.25)
        self.wheel_speed_control_spin.setDecimals(2)
        self.wheel_speed_control_spin.setSingleStep(0.01)
        self.wheel_speed_control_spin.setValue(0.05)
        self.wheel_speed_control_spin.setSuffix(" rad/s")
        self.wheel_speed_control_spin.setToolTip(
            "J4 planned low speed; a verified feedback-clamped route is still required."
        )
        self.parameter_button = QPushButton("安全参数…")
        self.parameter_button.clicked.connect(self._open_motion_parameters)
        parameter_row.addWidget(self.parameter_summary, 1)
        parameter_row.addWidget(QLabel("循环次数"))
        parameter_row.addWidget(self.run_count_spin)
        parameter_row.addWidget(QLabel("J4 低速"))
        parameter_row.addWidget(self.wheel_speed_control_spin)
        parameter_row.addWidget(self.parameter_button)
        layout.addLayout(parameter_row)

        self.parameter_dialog = MotionParameterDialog(self)
        self.run_count_spin.valueChanged.connect(self._run_count_changed)
        self.wheel_speed_control_spin.valueChanged.connect(self._wheel_speed_changed)

        for button in self.joint_buttons + self.leg_buttons:
            button.toggled.connect(self._motion_selection_changed)
        self._apply_motion_selection_rules()

        self.deploy_button = QPushButton("生成配置并部署")
        self.deploy_button.setProperty("role", "primary")
        self.deploy_button.clicked.connect(self._deploy)
        self.deploy_button.setVisible(False)
        layout.addWidget(self.deploy_button)
        return card

    def _open_motion_parameters(self) -> None:
        before = self.parameter_dialog.values()
        if self.parameter_dialog.exec_() == QDialog.Accepted:
            self.wheel_speed_control_spin.blockSignals(True)
            self.wheel_speed_control_spin.setValue(self.parameter_dialog.wheel_speed_spin.value())
            self.wheel_speed_control_spin.blockSignals(False)
            self._save_settings()
            self._refresh_motion_summary()
            self._update_controls()
        else:
            self.parameter_dialog.restore(before)

    def _run_count_changed(self, value: int) -> None:
        self.parameter_dialog.cycle_count_spin.setValue(value)
        self._save_settings()
        self._refresh_motion_summary()
        self._update_controls()

    def _wheel_speed_changed(self, value: float) -> None:
        """Keep the visible J4 plan speed and hidden parameter model identical."""
        self.parameter_dialog.wheel_speed_spin.setValue(value)
        self._save_settings()
        self._refresh_motion_summary()
        self._update_controls()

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
            QMessageBox.warning(self, "支架工况无效", str(exc))
            return
        if not policy.execution_allowed:
            QMessageBox.warning(
                self,
                "支架与所选轴不匹配",
                policy.blocked_reason,
            )
            return
        requirements = "\n".join(f"- {item}" for item in policy.requirements)
        answer = QMessageBox.question(
            self,
            "确认本次支架与净空",
            "本次确认仅适用于：\n"
            f"腿：{','.join(map(str, selection.legs))}\n"
            f"关节：{','.join(map(str, selection.joints))}\n\n"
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
            sender = self.sender()
            checked_legs = [button for button in self.leg_buttons if button.isChecked()]
            if not checked_legs:
                fallback_leg = (
                    sender if sender in self.leg_buttons else self.leg_buttons[0]
                )
                fallback_leg.setChecked(True)
                checked_legs = [fallback_leg]

            for button in self.joint_buttons:
                button.setEnabled(True)
            checked_joints = [
                button for button in self.joint_buttons if button.isChecked()
            ]
            if not checked_joints:
                fallback_joint = (
                    sender if sender in self.joint_buttons else self.joint_buttons[0]
                )
                fallback_joint.setChecked(True)
                checked_joints = [fallback_joint]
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
        selected_legs = [button.text().replace(" ", "") for button in self.leg_buttons if button.isChecked()]
        selected_joints = [
            button.text().replace(" ", "") for button in self.joint_buttons if button.isChecked()
        ]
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
            self.mode_notice.setText("保护锁定：" + block_reason)
        else:
            self.mode_notice.setObjectName("CardHint")
            if mode == "multi_leg":
                self.mode_notice.setText(
                    "多腿模式仍由操作者明确选择关节；J1/J2/J3按腿、按轴顺序触限往返，"
                    "只有明确勾选J4时才加入轮组低速疲劳。"
                )
            else:
                self.mode_notice.setText(
                    "单腿可直接选择一个或多个关节；J2或J3单选时，程序会在"
                    "底层主动保持其耦合伴随轴，但验收仍只计算操作者所选轴；"
                    "确认触限或障碍后立即反向卸载，反馈证明退让后才继续。"
                )
        _refresh_style(self.mode_notice)
        self.motion_summary.setText(f"当前选择：{selection_text}")

        self.parameter_summary.setText(
            f"J4 低速={self.wheel_speed_control_spin.value():.2f} rad/s（仅计划）· "
            f"J1-J3={self.parameter_dialog.limit_speed_spin.value():.2f} rad/s/"
            f"±{self.parameter_dialog.amplitude_spin.value():.3f} rad · "
            f"最长={self.parameter_dialog.maximum_hours_spin.value():.1f}h · "
            "力矩+低速+跟踪误差确认 · 接触后退让并反向继续 · "
            f"支架={self.test_environment_combo.currentText()}"
            f"（{'已确认当前选择' if self._test_environment_acknowledged() else '未确认'}）"
        )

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
        warning = QLabel("软件停止不是硬件急停，异常时先按实体急停。")
        warning.setObjectName("WarningBox")
        warning.setWordWrap(True)
        layout.addWidget(warning)

        self.start_gate_label = QLabel()
        self.start_gate_label.setWordWrap(True)
        layout.addWidget(self.start_gate_label)

        self.limit_status_label = QLabel(
            "限位：默认双向搜索；启动后先等待所选关节的真实反馈。"
        )
        self.limit_status_label.setProperty("muted", True)
        self.limit_status_label.setWordWrap(True)
        layout.addWidget(self.limit_status_label)

        run_row = QHBoxLayout()
        self.start_button = QPushButton("▶  启动测试")
        self.start_button.setProperty("role", "warning")
        self.start_button.clicked.connect(self._start_test)
        self.stop_button = QPushButton("■  停止进程")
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

    def _build_temperature_card(self) -> QFrame:
        card, layout = self._card(
            "04  关节温度",
            "只读实时监测：完整 16 路按 5 Hz 刷新；历史每 10 秒记录并限制为 4 MB。",
        )
        row = QHBoxLayout()
        self.temperature_status_label = QLabel("未启动")
        self.temperature_status_label.setProperty("muted", True)
        self.temperature_status_label.setWordWrap(True)
        row.addWidget(self.temperature_status_label, 1)
        self.temperature_monitor_button = QPushButton("启动温度监测")
        self.temperature_monitor_button.clicked.connect(self._toggle_temperature_monitor)
        row.addWidget(self.temperature_monitor_button)
        layout.addLayout(row)

        grid = QGridLayout()
        grid.setHorizontalSpacing(7)
        grid.setVerticalSpacing(5)
        self.temperature_labels: dict[tuple[int, int], QLabel] = {}
        for leg in range(1, 5):
            for joint in range(1, 5):
                label = QLabel(f"腿{leg} J{joint}\n-- / -- °C")
                label.setAlignment(Qt.AlignCenter)
                label.setProperty("muted", True)
                label.setMinimumWidth(82)
                self.temperature_labels[(leg, joint)] = label
                grid.addWidget(label, leg - 1, joint - 1)
        layout.addLayout(grid)
        return card

    def _toggle_temperature_monitor(self) -> None:
        if self._temperature_monitor_enabled:
            self._stop_temperature_monitor()
        else:
            self._start_temperature_monitor()

    def _start_temperature_monitor(self) -> None:
        if not TEMPERATURE_MONITORING_ENABLED:
            self._append_local_log(
                "温度",
                "温度监测已为关节/反馈恢复测试临时禁用",
            )
            return
        if self._temperature_worker is not None:
            return
        self._temperature_monitor_enabled = True
        self._temperature_error_count = 0
        self._temperature_last_error = ""
        self.temperature_monitor_button.setText("停止温度监测")
        self.temperature_status_label.setText("正在连接 10 Hz 只读反馈…")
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
        )
        worker = TemperatureMonitorWorker(client)
        self._temperature_worker = worker

        def received(snapshot: TemperatureSnapshot) -> None:
            if (
                self._temperature_worker is not worker
                or not self._temperature_monitor_enabled
            ):
                return
            self._temperature_error_count = 0
            self._temperature_last_error = ""
            self._apply_temperature_snapshot(snapshot)

        def state_changed(message: str) -> None:
            if (
                self._temperature_worker is worker
                and self._temperature_monitor_enabled
            ):
                self.temperature_status_label.setText(message)
                if message.startswith("等待设备温度反馈"):
                    self._clear_temperature_labels()

        def failed(exc: Exception) -> None:
            if (
                self._temperature_worker is not worker
                or not self._temperature_monitor_enabled
            ):
                return
            self._temperature_error_count += 1
            message = str(exc) or exc.__class__.__name__
            if (
                message != self._temperature_last_error
                or self._temperature_error_count in (1, 3, 6)
            ):
                self._append_local_log("温度", message)
            self._temperature_last_error = message

        def finished() -> None:
            if self._temperature_worker is worker:
                self._temperature_worker = None
            if self._temperature_monitor_enabled and self.robot.connected:
                self.temperature_status_label.setText("温度线程已停止，可重新启动")

        worker.signals.snapshot.connect(received)
        worker.signals.state.connect(state_changed)
        worker.signals.error.connect(failed)
        worker.signals.finished.connect(finished)
        self.thread_pool.start(worker)
        self._append_local_log(
            "温度",
            "实时温度监测已启动：自动兼容单机/分体节点，"
            "同一时刻仅1条只读采集，5 Hz完整16路刷新",
        )

    def _stop_temperature_monitor(self, silent: bool = False) -> None:
        worker = self._temperature_worker
        if not self._temperature_monitor_enabled and worker is None:
            return
        self._temperature_monitor_enabled = False
        if worker is not None:
            worker.stop()
        self.temperature_monitor_button.setText("启动温度监测")
        self.temperature_status_label.setText("已停止；历史记录已保留")
        self._clear_temperature_labels()
        if not silent:
            self._append_local_log("温度", "温度监测已停止；历史记录已保留")

    def _apply_temperature_snapshot(self, snapshot: TemperatureSnapshot) -> None:
        threshold = self.temperature_warning_celsius
        observed_temperatures: list[float] = []
        for key, label in self.temperature_labels.items():
            reading = snapshot.joints.get(key)
            if reading is None:
                label.setText(f"腿{key[0]} J{key[1]}\n-- / -- °C")
                label.setStyleSheet("")
                continue
            observed_temperatures.extend(
                (reading.motor_celsius, reading.driver_celsius)
            )
            label.setText(
                f"腿{key[0]} J{key[1]}\n"
                f"{reading.motor_celsius:.1f} / {reading.driver_celsius:.1f} °C"
            )
            hot = max(reading.motor_celsius, reading.driver_celsius) >= threshold
            label.setStyleSheet("color: #F3B65A; font-weight: 600;" if hot else "")
        if observed_temperatures:
            self.robot.update_reference_temperature(max(observed_temperatures))
        local_time = snapshot.captured_at.astimezone().strftime("%H:%M:%S")
        self.temperature_status_label.setText(
            f"{snapshot.control_host} · 16/16 · 5 Hz 实时 · {local_time}"
        )
        if time.monotonic() - self._temperature_last_history_write >= 10.0:
            self._temperature_last_history_write = time.monotonic()
            self._append_temperature_history(snapshot)

    def _clear_temperature_labels(self) -> None:
        for (leg, joint), label in self.temperature_labels.items():
            label.setText(f"腿{leg} J{joint}\n-- / -- °C")
            label.setStyleSheet("")

    def _append_temperature_history(self, snapshot: TemperatureSnapshot) -> None:
        try:
            append_temperature_history(self.temperature_history_path, snapshot)
            self._temperature_history_error_reported = False
        except OSError as exc:
            if not self._temperature_history_error_reported:
                self._append_local_log("温度", f"温度历史写入失败：{exc}")
                self._temperature_history_error_reported = True

    def _build_log_card(self) -> QFrame:
        card, layout = self._card("实时日志", "来自 SSH 会话的 UTF-8 输出；最多保留最近 4000 行。")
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
        try:
            info = inspect_archive(self.archive_path)
        except ArchiveError as exc:
            self.payload_label.setText(f"历史大包校验失败：{exc} · 直连控制程序仍可单独使用")
            return
        self.payload_label.setText(
            f"CD1 OneClick v0.9.0  ·  {info['architecture']}  ·  受保护参考运行时"
        )

        self.payload_label.setText(self.payload_label.text().replace(" AOS", ""))

    def _load_connection_defaults(self, settings_path: Path) -> None:
        try:
            defaults = load_cd1_connection_defaults(settings_path)
        except ConnectionDefaultsError:
            self.connection_source_label.setText("连接配置：未载入，请手动输入")
            return
        # The verified vendor-binary/ECAN path runs on the CD1 identity node
        # (.103).  The SDK companion (.106) does not provide libecanmaster.so.
        self.host_edit.setText(defaults["identity_host"])
        self.port_spin.setValue(defaults["port"])
        self.user_edit.setText(defaults["username"])
        password_index = self.auth_combo.findData("password")
        if password_index >= 0:
            self.auth_combo.setCurrentIndex(password_index)
        self.password_edit.setText(defaults["ssh_password"])
        self.sudo_edit.setText(defaults["sudo_password"])
        self.connection_source_label.setText("已载入 CD1 · 共享默认凭据（外部配置只读）")

    def _load_settings(self) -> None:
        self.host_edit.setText(self.settings.value("connection/host", "", type=str))
        self.port_spin.setValue(self.settings.value("connection/port", 22, type=int))
        self.user_edit.setText(self.settings.value("connection/user", "user", type=str))
        self.remote_dir_edit.setText(
            self.settings.value("connection/remote_dir", "/home/user/swing-leg-test", type=str)
        )
        self.key_edit.setText(self.settings.value("connection/key_path", "", type=str))
        auth_mode = self.settings.value("connection/auth", "password", type=str)
        index = self.auth_combo.findData(auth_mode)
        if index >= 0:
            self.auth_combo.setCurrentIndex(index)
        defaults = self.parameter_dialog.values()
        saved_count = self.settings.value(
            "motion/factory_cycle_count", 1, type=int
        )
        defaults["cycle_count"] = max(1, min(200_000, saved_count))
        saved_wheel_speed = self.settings.value("motion/wheel_speed", 0.05, type=float)
        defaults["wheel_speed"] = max(0.01, min(0.25, float(saved_wheel_speed)))
        self.parameter_dialog.restore(defaults)
        self.run_count_spin.blockSignals(True)
        self.run_count_spin.setValue(int(defaults["cycle_count"]))
        self.run_count_spin.blockSignals(False)
        self.wheel_speed_control_spin.blockSignals(True)
        self.wheel_speed_control_spin.setValue(float(defaults["wheel_speed"]))
        self.wheel_speed_control_spin.blockSignals(False)
        # A physical fixture acknowledgement is scoped to the current app
        # session and connected robot.  Never restore it from a previous run.
        self.settings.remove("motion/test_environment")
        self.test_environment_combo.blockSignals(True)
        self.test_environment_combo.setCurrentIndex(0)
        self.test_environment_combo.blockSignals(False)
        saved_legs = {
            int(value)
            for value in self.settings.value("motion/factory_legs", "1", type=str).split(",")
            if value.isdigit() and 1 <= int(value) <= 4
        }
        saved_joints = {
            int(value)
            for value in self.settings.value("motion/factory_joints", "1", type=str).split(",")
            if value.isdigit() and 1 <= int(value) <= 4
        }
        self._updating_motion_selection = True
        try:
            for index, button in enumerate(self.leg_buttons, 1):
                button.setChecked(index in (saved_legs or {1}))
            for index, button in enumerate(self.joint_buttons, 1):
                button.setChecked(index in (saved_joints or {1}))
        finally:
            self._updating_motion_selection = False
        self._apply_motion_selection_rules()
        self._fixture_selection_signature = (
            self._current_motion_selection_signature()
        )

    def _save_settings(self) -> None:
        self.settings.setValue("connection/host", self.host_edit.text().strip())
        self.settings.setValue("connection/port", self.port_spin.value())
        self.settings.setValue("connection/user", self.user_edit.text().strip())
        self.settings.setValue("connection/remote_dir", self.remote_dir_edit.text().strip())
        self.settings.setValue("connection/key_path", self.key_edit.text().strip())
        self.settings.setValue("connection/auth", self.auth_combo.currentData())
        self.settings.setValue("motion/factory_cycle_count", self.run_count_spin.value())
        self.settings.setValue("motion/wheel_speed", self.wheel_speed_control_spin.value())
        self.settings.remove("motion/test_environment")
        self.settings.setValue("motion/factory_mode", self.motion_mode_combo.currentData())
        self.settings.setValue("motion/factory_legs", ",".join(map(str, self._selected_legs())))
        self.settings.setValue("motion/factory_joints", ",".join(map(str, self._selected_joints())))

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
        self.thread_pool.start(worker)

    def _show_error(self, exc: Exception) -> None:
        message = str(exc) or exc.__class__.__name__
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
    ) -> None:
        self._reset_test_environment_acknowledgement("new_connection_attempt")
        args = self._connection_args(accept_host_key)
        remote_dir = self.remote_dir_edit.text().strip()

        def connect_read_only() -> dict[str, Any]:
            pc_network = discover_pc_network()
            identity_host, candidates = choose_identity_endpoint(
                str(args["host"]),
                pc_network,
                port=int(args["port"]),
            )
            connection_args = dict(args)
            connection_args["host"] = identity_host
            result: dict[str, Any] = self.robot.connect(**connection_args)
            result["pc_network"] = pc_network
            result["identity_candidates"] = candidates
            profile = self.robot.detect_compatibility(
                pc_network,
                remote_dir,
                accept_companion_host_key=accept_companion_host_key,
            )
            result["compatibility_profile"] = profile
            result["profile_paths"] = write_profile_bundle(
                profile,
                self.data_dir / "compatibility",
            )
            if not profile.motion_allowed:
                result["controller_ready"] = "0"
                result["controller_detail"] = profile.block_reason
            else:
                try:
                    controller = self.robot.select_existing_factory_controller(
                        remote_dir
                    )
                except RobotError as exc:
                    result["controller_ready"] = "0"
                    result["controller_detail"] = str(exc)
                else:
                    result["controller_ready"] = "1"
                    result["controller_detail"] = controller["verification"]
            return result

        def connected(result: dict[str, Any]) -> None:
            self.preflight_ok = False
            self.deployed = result.get("controller_ready") == "1"
            self.pc_network_profile = result["pc_network"]
            self.compatibility_profile = result["compatibility_profile"]
            profile = self.compatibility_profile
            self._save_settings()
            self.host_edit.setText(profile.identity_host)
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
            self._start_temperature_monitor()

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
                    )
                else:
                    self.robot.disconnect()
                    self.compatibility_profile = None
                    self.deployed = False
                    self._update_controls()
                return
            self.robot.disconnect()
            self.compatibility_profile = None
            self.deployed = False
            self._show_error(exc)

        self._run_task("正在只读检测入口、103/106与兼容能力…", connect_read_only, connected, failed)

    def _disconnect_robot(self) -> None:
        if self.robot.running:
            QMessageBox.warning(self, "无法断开", "测试仍在运行，请先停止测试进程。")
            return
        self._reset_test_environment_acknowledgement("disconnect")
        self._stop_temperature_monitor(silent=True)
        self.robot.disconnect()
        self.preflight_ok = False
        self.deployed = False
        self.compatibility_profile = None
        self.compatibility_label.setText("兼容性：尚未检测；运动入口默认锁定")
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
        values["cycle_count"] = self.run_count_spin.value()
        values["wheel_speed"] = self.wheel_speed_control_spin.value()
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
        try:
            if self.robot.connected:
                profile = self.compatibility_profile
                if profile is None:
                    return "尚未生成CompatibilityProfile，发送路线保持闭锁。"
                if not profile.motion_allowed:
                    return "CompatibilityProfile失败闭锁：" + profile.block_reason
                assessment = profile.route(profile.selected_motion_route)
                if assessment is None or assessment.status != "supported":
                    return "CompatibilityProfile未提供受支持的当前发送路线。"
                required_operations = {FATIGUE_RUNTIME_OPERATION}
                selected_joints = set(self._selected_joints())
                if selected_joints.intersection((1, 2, 3)):
                    required_operations.add(LIMIT_EXPLORATION_OPERATION)
                if 4 in selected_joints:
                    required_operations.add(WHEEL_LOW_SPEED_OPERATION)
                missing_operations = sorted(
                    required_operations - set(assessment.verified_operations)
                )
                if missing_operations:
                    operation_labels = {
                        FATIGUE_RUNTIME_OPERATION: "分段疲劳运行",
                        LIMIT_EXPLORATION_OPERATION: "力矩/限位反转",
                        WHEEL_LOW_SPEED_OPERATION: "J4低速轮动",
                    }
                    return (
                        "CompatibilityProfile尚未实机验证本次操作："
                        + "、".join(
                            operation_labels.get(operation, operation)
                            for operation in missing_operations
                        )
                        + "；发送入口保持闭锁。"
                    )
            if not self._selected_legs():
                return "至少选择一条腿。"
            if not self._selected_joints():
                return "至少选择一个关节。"
            fixture = create_test_environment_policy(
                mode=self.test_environment_combo.currentData(),
                selection=MotionSelection(
                    legs=tuple(self._selected_legs()),
                    joints=tuple(self._selected_joints()),
                ),
                acknowledged=(
                    self._test_environment_acknowledged()
                ),
            )
            if not fixture.execution_allowed:
                return "支架工况未通过：" + fixture.blocked_reason
            from controller.robot import build_factory_motion_settings

            build_factory_motion_settings(
                self._selected_legs(), self._selected_joints(), self._parameters()
            )
        except (ValueError, RobotError) as exc:
            return str(exc)
        return ""

    def _has_unsupported_joint_selection(self) -> bool:
        return bool(self._motion_block_reason())

    def _deploy(self) -> None:
        if not self.robot.connected:
            QMessageBox.warning(self, "尚未连接", "请先连接 CD1。")
            return
        remote_dir = self.remote_dir_edit.text()
        self._append_local_log("操作", "正在重新执行只读兼容检测与现有控制器核验…")

        def verify_read_only() -> dict[str, Any]:
            profile = self.robot.detect_compatibility(
                self.pc_network_profile,
                remote_dir,
            )
            paths = write_profile_bundle(
                profile,
                self.data_dir / "compatibility",
            )
            if not profile.motion_allowed:
                raise RobotError(
                    "CompatibilityProfile未选出安全发送路线：" + profile.block_reason
                )
            controller = self.robot.select_existing_factory_controller(remote_dir)
            return {
                "profile": profile,
                "paths": paths,
                "controller": controller,
            }

        def complete(payload: dict[str, Any]) -> None:
            self.compatibility_profile = payload["profile"]
            self.deployed = True
            result = payload["controller"]
            self._append_local_log(
                "核验",
                f"只读核验通过：{result['remote_dir']}；未上传或修改机器狗文件",
            )
            self._update_controls()

        self._run_task(
            "正在只读复核…",
            verify_read_only,
            complete,
        )

    def _start_test(self) -> None:
        if not self.robot.connected:
            QMessageBox.warning(self, "尚未连接", "请先连接 CD1。")
            return
        block_reason = self._motion_block_reason()
        if block_reason:
            QMessageBox.warning(self, "动作被保护锁定", block_reason)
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
            QMessageBox.warning(self, "疲劳计划未通过", str(exc))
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
            "操作", "正在启动J1及J2/J3成对组合保护控制…"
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
                sudo_password=self.sudo_edit.text(),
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

    def _stop_test(self) -> None:
        self._run_task(
            "正在停止…",
            lambda: self.robot.stop(self.remote_dir_edit.text(), self.sudo_edit.text()),
            lambda _: self._update_controls(),
        )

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
        self._run_task(
            "正在恢复服务…",
            lambda: self.robot.restore_services(self.sudo_edit.text()),
            lambda output: QMessageBox.information(self, "服务已恢复", str(output)),
        )

    def _append_local_log(self, category: str, message: str) -> None:
        safe = html.escape(f"[{category}] {message}")
        self.log_view.append(f"<span style='color:#7ED7C7'>{safe}</span>")

    def _poll_state(self) -> None:
        sequence, lines = self.robot.logs_after(self.log_sequence)
        self.log_sequence = sequence
        for line in lines:
            self.log_view.append(html.escape(line))
            self._update_limit_status_from_log(line)
        if lines:
            bar = self.log_view.verticalScrollBar()
            bar.setValue(bar.maximum())
        self._update_controls()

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
                f"限位：腿{leg} 关节{joint} 已确认第{hit}侧，正在回退并寻找另一侧。"
            )
            return
        match = _LIMIT_RETURN_RE.search(text)
        if match:
            leg, joint, _hits = match.groups()
            self.limit_status_label.setText(
                f"限位：腿{leg} 关节{joint} 两侧均已确认，正在回到中点。"
            )
            return
        match = _LIMIT_COMPLETE_RE.search(text)
        if match:
            leg, joint = match.groups()
            self.limit_status_label.setText(
                f"限位：腿{leg} 关节{joint} 已完成双侧限位并释放。"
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
            gate_text = "测试正在运行；需要中止时点击“停止进程”并使用实体急停。"
            gate_warning = True
        elif not connected:
            gate_text = (
                "连接后先自动生成CompatibilityProfile；通过后可直接点击启动，"
                "未验证时运动入口保持锁定。"
            )
            gate_warning = False
        elif not self.deployed:
            gate_text = "只读连接正常，但现有控制器版本未通过核验；运动入口已锁定。"
            gate_warning = True
        elif not motion_supported:
            gate_text = "当前动作选择被保护锁定，请查看中间栏说明。"
            gate_warning = True
        else:
            gate_text = "兼容路线已通过；启动前仍会复核哈希、反馈、休眠和冲突状态。"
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
        )
        self.deploy_button.setToolTip(
            "只读复核CompatibilityProfile和机器狗现有控制器；不上传文件"
        )
        self.start_button.setToolTip(
            "启动前复核CompatibilityProfile；任一关键证据失败即不发送"
            if motion_supported
            else gate_text
        )
        self.stop_button.setEnabled(connected and running and not busy)
        self.restore_button.setEnabled(connected and not running and not busy)
        self.temperature_monitor_button.setEnabled(True)
        selectors_enabled = not running and not busy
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

        if busy:
            return
        if running:
            self.status_pill.set_state("warn", "测试运行中")
        elif connected:
            self.status_pill.set_state("ok", self.robot.host_label)
        else:
            self.status_pill.set_state("idle", "未连接")

    def closeEvent(self, event: QCloseEvent) -> None:
        if self.robot.running or self.busy_count:
            reason = "motion_running" if self.robot.running else "background_task_running"
            log_runtime_event(
                "application.close_blocked",
                reason=reason,
                busy_count=self.busy_count,
            )
            message = (
                "为避免失去控制，请先停止测试进程再关闭窗口。"
                if self.robot.running
                else "连接、预检或部署任务仍在后台执行，请等待任务结束后再关闭窗口。"
            )
            QMessageBox.warning(self, "当前任务尚未安全结束", message)
            event.ignore()
            return
        self._stop_temperature_monitor(silent=True)
        self._save_settings()
        self.robot.disconnect()
        event.accept()
