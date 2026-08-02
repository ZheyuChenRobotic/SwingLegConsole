from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_AUTO_SCREEN_SCALE_FACTOR", "1")

from PyQt5.QtCore import QStandardPaths, Qt, QTimer
from PyQt5.QtGui import QFont, QIcon
from PyQt5.QtWidgets import QApplication

from ui.main_window import MainWindow
from ui.theme import APP_STYLE
from controller.connection_defaults import DEFAULT_CONNECTION_SETTINGS_PATH
from controller.runtime_debug import install_runtime_debug, log_runtime_event


OFFLINE_SMOKE_TEST_FLAG = "--offline-smoke-test"


def offline_smoke_test_requested(arguments: list[str]) -> bool:
    return OFFLINE_SMOKE_TEST_FLAG in arguments


def install_runtime_debug_safely(data_dir: Path) -> bool:
    """Keep a damaged/full diagnostics directory from preventing app startup."""
    try:
        install_runtime_debug(data_dir)
    except Exception as exc:
        # The per-fatigue audit trace remains fail-closed before motion.  This
        # best-effort process-lifecycle recorder must not make the whole GUI
        # unusable when AppData itself is read-only or out of space.
        try:
            sys.stderr.write(
                "SwingLegConsole runtime diagnostics unavailable: "
                f"{exc.__class__.__name__}\n"
            )
        except Exception:
            pass
        return False
    return True


def main() -> int:
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    app.setApplicationName("SwingLegConsole")
    app.setApplicationDisplayName("摆腿关节测试控制台")
    app.setApplicationVersion("0.9.0-reference-fatigue-candidate")
    app.setOrganizationName("SwingLegRobotTools")
    app.setFont(QFont("Microsoft YaHei UI", 9))
    app.setStyleSheet(APP_STYLE)
    base_dir = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    app.setWindowIcon(QIcon(str(base_dir / "resources" / "app.svg")))
    data_dir = Path(QStandardPaths.writableLocation(QStandardPaths.AppLocalDataLocation))
    runtime_debug_ready = install_runtime_debug_safely(data_dir)
    log_runtime_event(
        "application.start",
        version=app.applicationVersion(),
        data_dir=str(data_dir),
        bundle_dir=str(base_dir),
        runtime_debug_ready=runtime_debug_ready,
    )
    app.aboutToQuit.connect(lambda: log_runtime_event("application.about_to_quit"))
    window = MainWindow(
        archive_path=base_dir / "resources" / "swing-leg-test-260603.zip",
        data_dir=data_dir,
        connection_settings_path=Path(
            os.environ.get("SWING_LEG_CONNECTION_SETTINGS", str(DEFAULT_CONNECTION_SETTINGS_PATH))
        ),
        sdk_program_path=base_dir / "payload" / "cd1_joint_motion_test.txt",
        direct_base_source_path=base_dir / "payload" / "cd1_direct_controller.cpp",
        direct_cycle_source_path=base_dir / "payload" / "cd1_cycle_controller.cpp",
        factory_isolator_source_path=base_dir
        / "payload"
        / "cd1_factory_joint_isolator.cpp",
    )
    window.show()
    if offline_smoke_test_requested(sys.argv[1:]):
        log_runtime_event(
            "application.offline_smoke_test_armed",
            delay_ms=1500,
            remote_connection_attempted=0,
        )
        QTimer.singleShot(1500, app.quit)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
