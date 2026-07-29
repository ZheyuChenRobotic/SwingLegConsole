from __future__ import annotations

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_AUTO_SCREEN_SCALE_FACTOR", "1")

from PyQt5.QtCore import QStandardPaths, Qt
from PyQt5.QtGui import QFont, QIcon
from PyQt5.QtWidgets import QApplication

from ui.main_window import MainWindow
from ui.theme import APP_STYLE
from controller.connection_defaults import DEFAULT_CONNECTION_SETTINGS_PATH


def main() -> int:
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    app.setApplicationName("SwingLegConsole")
    app.setApplicationDisplayName("摆腿关节测试控制台")
    app.setApplicationVersion("0.9.0-cd1-direct")
    app.setOrganizationName("SwingLegRobotTools")
    app.setFont(QFont("Microsoft YaHei UI", 9))
    app.setStyleSheet(APP_STYLE)
    base_dir = Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))
    app.setWindowIcon(QIcon(str(base_dir / "resources" / "app.svg")))
    data_dir = Path(QStandardPaths.writableLocation(QStandardPaths.AppLocalDataLocation))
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
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
