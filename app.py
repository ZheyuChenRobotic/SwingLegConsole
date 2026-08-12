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
from controller.connection_defaults import (
    BUILTIN_CD1_CONNECTION_DEFAULTS,
    DEFAULT_CONNECTION_SETTINGS_PATH,
)
from controller.runtime_debug import install_runtime_debug, log_runtime_event
from controller.runtime_package import RuntimePackageError, inspect_runtime_package


OFFLINE_SMOKE_TEST_FLAG = "--offline-smoke-test"
ECAN_PACKAGE_NAME = "ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb"
CD1_DEFAULT_ROBOT_HOST = str(BUILTIN_CD1_CONNECTION_DEFAULTS["identity_host"])
CD1_DEFAULT_REMOTE_DIR = str(BUILTIN_CD1_CONNECTION_DEFAULTS["remote_dir"])
BUNDLED_APP_VERSION = os.environ.get("CD1_BUNDLED_APP_VERSION", "development")


def find_ecan_package(base_dir: Path) -> Path:
    """Find the operator-supplied ECAN package for source and bundled runs."""
    candidates = (
        base_dir / "resources" / ECAN_PACKAGE_NAME,
        base_dir.parent / ECAN_PACKAGE_NAME,
        Path(sys.executable).resolve().parent / ECAN_PACKAGE_NAME,
    )
    return next((path for path in candidates if path.is_file()), candidates[0])


def find_cd1_runtime_directory(base_dir: Path) -> Path:
    """Locate the operator-owned ``7`` folder without silently using a ZIP."""
    bundled = base_dir / "7"
    source_tree = base_dir.parent / "7"
    executable_sidecar = Path(sys.executable).resolve().parent / "7"
    candidates = (
        (bundled, executable_sidecar, source_tree)
        if getattr(sys, "frozen", False)
        else (source_tree, bundled, executable_sidecar)
    )
    for candidate in candidates:
        try:
            inspect_runtime_package(candidate)
        except RuntimePackageError:
            continue
        return candidate.resolve()
    # Return the intended source-tree location so the GUI can report one
    # precise, actionable path instead of falling back to an old archive.
    return candidates[0].resolve()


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
    app.setApplicationName("SwingLegConsoleCD1_Runtime7")
    app.setApplicationDisplayName("CD1关节测试控制台")
    app.setApplicationVersion(f"{BUNDLED_APP_VERSION}-cd1-runtime7")
    app.setOrganizationName("SwingLegRobotTools")
    app.setFont(QFont("Microsoft YaHei UI", 9))
    app.setStyleSheet(APP_STYLE)
    base_dir = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    application_directory = (
        Path(sys.executable).resolve().parent
        if getattr(sys, "frozen", False)
        else Path(__file__).resolve().parent
    )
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
        archive_path=base_dir / "resources" / "swing-leg-20260804.zip",
        runtime_package_dir=find_cd1_runtime_directory(base_dir),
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
        temperature_tap_source_path=base_dir
        / "payload"
        / "cd1_temperature_tap.cpp",
        process_temperature_source_path=base_dir
        / "payload"
        / "cd1_process_memory_temperature.py",
        ecan_package_path=find_ecan_package(base_dir),
        connection_host_override=os.environ.get(
            "CD1_ROBOT_HOST", CD1_DEFAULT_ROBOT_HOST
        ),
        remote_dir_override=os.environ.get(
            "CD1_REMOTE_DIR", CD1_DEFAULT_REMOTE_DIR
        ),
        application_directory=application_directory,
    )
    window.show()
    offline_smoke = offline_smoke_test_requested(sys.argv[1:])
    if offline_smoke:
        log_runtime_event(
            "application.offline_smoke_test_armed",
            delay_ms=1500,
            remote_connection_attempted=0,
        )
        QTimer.singleShot(1500, app.quit)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
