from __future__ import annotations

import sys
from pathlib import Path

from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import QApplication

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from ui.main_window import MainWindow
from ui.theme import APP_STYLE


def main() -> int:
    app = QApplication(sys.argv)
    app.setFont(QFont("Microsoft YaHei UI", 9))
    app.setStyleSheet(APP_STYLE)
    window = MainWindow(
        ROOT / "resources" / "swing-leg-test-260603.zip",
        ROOT / "test-data",
        runtime_package_dir=ROOT.parent / "7",
    )
    window.resize(1440, 900)
    window.show()

    def capture() -> None:
        target = ROOT / "ui-preview.png"
        window.grab().save(str(target), "PNG")
        app.quit()

    QTimer.singleShot(700, capture)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
